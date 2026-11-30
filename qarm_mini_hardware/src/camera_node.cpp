// Copyright 2026 Quanser Consulting Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Colour CSI camera node for the QArm Mini. Reads BGR frames with the Quanser
// video_capture API (video://localhost:<camera_num>) and publishes them as bgr8 images
// through image_transport.
//
// The Image message is filled directly from the captured frame, so the node does not
// depend on cv_bridge or OpenCV.
//
// The camera is independent of the qarm_mini_driver RT model; this node does not need
// the model to be running.

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "image_transport/image_transport.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

#include "quanser/quanser_messages.h"
#include "quanser/quanser_video.h"

class QArmMiniCamera : public rclcpp::Node
{
public:
  static constexpr t_uint kChannels = 3;  // BGR

  QArmMiniCamera()
  : Node("qarm_mini_camera")
  {
    declare_parameters();
    read_parameters();
    if (!validate_parameters() || !open_camera()) {
      return;
    }

    image_pub_ = image_transport::create_publisher(this, topic_, rmw_qos_profile_sensor_data);
    streaming_ = true;
    RCLCPP_INFO(
      get_logger(), "Camera ready: %s, %ux%u bgr8 at %.1f Hz, publishing on %s.",
      uri_.c_str(), frame_width_, frame_height_, frame_rate_,
      image_pub_.getTopic().c_str());
  }

  ~QArmMiniCamera() override
  {
    if (started_) {
      video_capture_stop(capture_);
    }
    if (opened_) {
      const t_error result = video_capture_close(capture_);
      if (result < 0) {
        RCLCPP_ERROR(get_logger(), "Closing the camera failed: %s", error_text(result).c_str());
      }
    }
  }

  bool streaming() const {return streaming_;}
  double frame_rate() const {return frame_rate_;}

  // Reads one frame and publishes it if it is new. video_capture_read returns 1 for a new
  // frame, 0 if none is available yet, and a negative error code otherwise. Must be called
  // from the thread that called video_capture_start.
  void capture_once()
  {
    const t_error result = video_capture_read(capture_, buffer_.data());
    if (result < 0) {
      if (result != -QERR_WOULD_BLOCK) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 2000, "Reading a frame failed: %s",
          error_text(result).c_str());
      }
      return;
    }
    if (result == 0) {
      return;  // No new frame; do not republish the old one.
    }

    sensor_msgs::msg::Image msg;
    msg.header.stamp = get_clock()->now();
    msg.header.frame_id = frame_id_;
    msg.height = frame_height_;
    msg.width = frame_width_;
    msg.encoding = "bgr8";
    msg.is_bigendian = 0;
    msg.step = frame_width_ * kChannels;
    msg.data.assign(buffer_.begin(), buffer_.end());
    image_pub_.publish(msg);
  }

private:
  void declare_parameters()
  {
    auto d = rcl_interfaces::msg::ParameterDescriptor{};
    d.read_only = true;
    const char * combos =
      "Combinations accepted by the camera: 640x400@210, 640x480@180, 1280x720@130, "
      "1280x800@120.";

    d.description = "Camera index; opens video://localhost:<camera_num>.";
    declare_parameter("camera_num", 0, d);

    d.description = "Frame width, px. Only some width/height/rate combinations are valid.";
    d.additional_constraints = combos;
    declare_parameter("frame_width", 640, d);

    d.description = "Frame height, px. Only some width/height/rate combinations are valid.";
    declare_parameter("frame_height", 400, d);

    d.description = "Capture and publish rate, Hz. Only some width/height/rate combinations "
      "are valid.";
    declare_parameter("frame_rate", 120.0, d);

    d.additional_constraints = "";
    d.description = "Image topic (image_transport base topic).";
    declare_parameter("image_topic", std::string("qarm_mini/camera/image"), d);

    d.description = "frame_id of the published images.";
    declare_parameter("frame_id", std::string("qarm_mini_camera"), d);
  }

  void read_parameters()
  {
    camera_num_ = get_parameter("camera_num").as_int();
    frame_width_ = static_cast<t_uint>(get_parameter("frame_width").as_int());
    frame_height_ = static_cast<t_uint>(get_parameter("frame_height").as_int());
    frame_rate_ = get_parameter("frame_rate").as_double();
    topic_ = get_parameter("image_topic").as_string();
    frame_id_ = get_parameter("frame_id").as_string();
  }

  bool validate_parameters()
  {
    if (camera_num_ < 0) {
      RCLCPP_ERROR(get_logger(), "camera_num must be >= 0, not %ld.", static_cast<long>(camera_num_));
      return false;
    }
    if (get_parameter("frame_width").as_int() <= 0 || get_parameter("frame_height").as_int() <= 0) {
      RCLCPP_ERROR(get_logger(), "frame_width and frame_height must be > 0.");
      return false;
    }
    if (!(frame_rate_ > 0.0)) {
      RCLCPP_ERROR(get_logger(), "frame_rate must be > 0, not %.3f.", frame_rate_);
      return false;
    }
    return true;
  }

  bool open_camera()
  {
    uri_ = "video://localhost:" + std::to_string(camera_num_);
    // Row-major interleaved BGR, one byte per channel. Must stay valid while the capture
    // is open.
    buffer_.assign(static_cast<std::size_t>(frame_width_) * frame_height_ * kChannels, 0);

    t_error result = video_capture_open(
      uri_.c_str(), frame_rate_, frame_width_, frame_height_,
      IMAGE_FORMAT_ROW_MAJOR_INTERLEAVED_BGR, IMAGE_DATA_TYPE_UINT8, &capture_, nullptr, 0);
    if (result < 0) {
      RCLCPP_ERROR(
        get_logger(), "Opening %s at %ux%u@%.1f failed: %s. Check that the camera is connected "
        "and that the size and rate are a supported combination.",
        uri_.c_str(), frame_width_, frame_height_, frame_rate_, error_text(result).c_str());
      return false;
    }
    opened_ = true;

    result = video_capture_start(capture_);
    if (result < 0) {
      RCLCPP_ERROR(get_logger(), "Starting capture failed: %s", error_text(result).c_str());
      return false;
    }
    started_ = true;
    return true;
  }

  std::string error_text(t_error result) const
  {
    char message[512];
    msg_get_error_messageA(nullptr, result, message, sizeof(message));
    return std::to_string(result) + " (" + message + ")";
  }

  int64_t camera_num_{0};
  t_uint frame_width_{640};
  t_uint frame_height_{400};
  double frame_rate_{120.0};
  std::string topic_;
  std::string frame_id_;
  std::string uri_;

  t_video_capture capture_{nullptr};
  bool opened_{false};
  bool started_{false};
  bool streaming_{false};
  std::vector<t_uint8> buffer_;

  image_transport::Publisher image_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<QArmMiniCamera>();

  if (!node->streaming()) {
    RCLCPP_ERROR(node->get_logger(), "The camera did not start; exiting.");
    node.reset();
    rclcpp::shutdown();
    return 1;
  }

  // video_capture_start and video_capture_read must run on the same thread, so the
  // capture loop stays on the main thread and spin_some services everything else.
  rclcpp::WallRate rate(node->frame_rate());
  while (rclcpp::ok()) {
    node->capture_once();
    try {
      rclcpp::spin_some(node);
      rate.sleep();
    } catch (const rclcpp::exceptions::RCLError &) {
      // Ctrl-C can invalidate the context mid-spin; we are shutting down anyway.
      break;
    }
  }

  node.reset();  // Stops and closes the capture on this thread.
  rclcpp::shutdown();
  return 0;
}
