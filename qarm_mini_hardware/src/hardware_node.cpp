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

// QArm Mini hardware interface: a lifecycle node that exchanges joint state and
// commands with the qarm_mini_driver QUARC RT model over a Quanser Persistent Stream.
//
// Structure: lifecycle node, stream opened on configure, communication timer
// (loop_period_ms, 10 ms default) started on activate.
//
// Safety: actuator commands are never sent until a client calls the
// ~/enable_commands service AND fresh commands arrive afterwards. See README.md.

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

#include "qarm_mini_hardware/stream_interface.hpp"
#include "qarm_mini_hardware/stream_protocol.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;
using std::placeholders::_2;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace proto = qarm_mini_hardware::protocol;
using qarm_mini_hardware::IoStatus;
using qarm_mini_hardware::StreamInterface;

class QArmMiniHardwareInterface : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit QArmMiniHardwareInterface(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp_lifecycle::LifecycleNode("qarm_mini_hardware_interface", options)
  {
    // Parameters only. Resources are allocated in on_configure().
    auto d = rcl_interfaces::msg::ParameterDescriptor{};

    d.description = "URI of the qarm_mini_driver RT model's Stream Server.";
    declare_parameter("driver_uri", "tcpip://localhost:18888", d);

    d.description = "Communication loop period, ms. The RT model runs at 1/30 s.";
    declare_parameter("loop_period_ms", 10, d);

    d.description = "Names of the four arm joints, in stream order.";
    declare_parameter(
      "joint_names", std::vector<std::string>{"joint_1", "joint_2", "joint_3", "joint_4"}, d);

    d.description = "Frame id for the end-effector position feedback.";
    declare_parameter("base_frame_id", "base_link", d);

    d.description = "Stop sending if no new command arrives within this time, s.";
    declare_parameter("command_timeout", 0.5, d);

    d.description = "Disable commands if no feedback arrives within this time, s.";
    declare_parameter("feedback_timeout", 0.5, d);

    d.description = "Lower joint limits, rad. Defaults match the RT model's Saturation blocks.";
    declare_parameter(
      "joint_lower_limits", std::vector<double>{-proto::PI / 2.0, 0.0, -3.0 * proto::PI / 4.0, 0.0},
      d);

    d.description = "Upper joint limits, rad. Defaults match the RT model's Saturation blocks.";
    declare_parameter(
      "joint_upper_limits", std::vector<double>{5.0 * proto::PI / 4.0, proto::PI, 0.0,
        3.0 * proto::PI / 4.0}, d);

    d.description =
      "Reject commands the RT model would silently replace with its home or safe pose.";
    declare_parameter("reject_rt_substituted_commands", true, d);
  }

  ~QArmMiniHardwareInterface() override
  {
    stream_.close();
  }

  // ------------------------------------------------------------------ lifecycle

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    RCLCPP_INFO(get_logger(), "Configuring...");

    if (!read_parameters()) {
      return CallbackReturn::FAILURE;
    }

    topic_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timer_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = topic_group_;
    rclcpp::PublisherOptions pub_opts;
    pub_opts.callback_group = topic_group_;

    const int result = stream_.open(driver_uri_);
    if (result != 0) {
      RCLCPP_ERROR(get_logger(), "pstream_connect to %s failed with %d.", driver_uri_.c_str(), result);
      return CallbackReturn::FAILURE;
    }

    joint_trajectory_sub_ = create_subscription<trajectory_msgs::msg::JointTrajectory>(
      "qarm_mini/joint_trajectory_command", 10,
      std::bind(&QArmMiniHardwareInterface::joint_trajectory_callback, this, _1), sub_opts);
    ee_position_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "qarm_mini/end_effector_position_command", 10,
      std::bind(&QArmMiniHardwareInterface::ee_position_callback, this, _1), sub_opts);
    gripper_sub_ = create_subscription<std_msgs::msg::Float64>(
      "qarm_mini/gripper_command", 10,
      std::bind(&QArmMiniHardwareInterface::gripper_callback, this, _1), sub_opts);

    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>(
      "qarm_mini/joint_states", 10, pub_opts);
    gripper_state_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "qarm_mini/gripper_state", 10, pub_opts);
    ee_position_pub_ = create_publisher<geometry_msgs::msg::PointStamped>(
      "qarm_mini/end_effector_position", 10, pub_opts);
    commands_enabled_pub_ = create_publisher<std_msgs::msg::Bool>(
      "qarm_mini/commands_enabled", rclcpp::QoS(1).transient_local(), pub_opts);

    enable_srv_ = create_service<std_srvs::srv::SetBool>(
      "~/enable_commands",
      std::bind(&QArmMiniHardwareInterface::enable_commands_callback, this, _1, _2),
      rmw_qos_profile_services_default, topic_group_);

    timer_ = create_wall_timer(
      std::chrono::milliseconds(loop_period_ms_),
      std::bind(&QArmMiniHardwareInterface::timer_callback, this), timer_group_);
    timer_->cancel();

    // A freshly opened stream means the RT model has received nothing from us.
    last_sent_ = proto::idle_command();

    RCLCPP_INFO(
      get_logger(), "Configured. Stream opened to %s. Actuator commands are DISABLED.",
      driver_uri_.c_str());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    RCLCPP_INFO(get_logger(), "Activating...");
    LifecycleNode::on_activate(state);
    publish_enabled(false);
    timer_->reset();
    RCLCPP_INFO(
      get_logger(),
      "Active: publishing feedback. Commands stay disabled until ~/enable_commands is called.");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    RCLCPP_INFO(get_logger(), "Deactivating...");
    disable_commands("node deactivated");
    timer_->cancel();
    LifecycleNode::on_deactivate(state);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    RCLCPP_INFO(get_logger(), "Cleaning up...");
    release_resources();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override
  {
    RCLCPP_INFO(get_logger(), "Shutting down from state %s...", state.label().c_str());
    if (timer_) {
      timer_->cancel();
    }
    release_resources();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_error(const rclcpp_lifecycle::State &) override
  {
    RCLCPP_ERROR(get_logger(), "Error occurred, releasing resources.");
    release_resources();
    return CallbackReturn::SUCCESS;
  }

private:
  // ----------------------------------------------------------------- helpers

  bool read_parameters()
  {
    driver_uri_ = get_parameter("driver_uri").as_string();
    loop_period_ms_ = get_parameter("loop_period_ms").as_int();
    joint_names_ = get_parameter("joint_names").as_string_array();
    base_frame_id_ = get_parameter("base_frame_id").as_string();
    command_timeout_ = get_parameter("command_timeout").as_double();
    feedback_timeout_ = get_parameter("feedback_timeout").as_double();
    reject_substituted_ = get_parameter("reject_rt_substituted_commands").as_bool();
    const auto lower = get_parameter("joint_lower_limits").as_double_array();
    const auto upper = get_parameter("joint_upper_limits").as_double_array();

    if (loop_period_ms_ <= 0) {
      RCLCPP_ERROR(get_logger(), "loop_period_ms must be > 0.");
      return false;
    }
    if (joint_names_.size() != proto::NUM_JOINTS) {
      RCLCPP_ERROR(get_logger(), "joint_names must have %zu entries.", proto::NUM_JOINTS);
      return false;
    }
    if (lower.size() != proto::NUM_JOINTS || upper.size() != proto::NUM_JOINTS) {
      RCLCPP_ERROR(get_logger(), "joint limit arrays must have %zu entries.", proto::NUM_JOINTS);
      return false;
    }
    for (std::size_t i = 0; i < proto::NUM_JOINTS; ++i) {
      if (!(lower[i] < upper[i])) {
        RCLCPP_ERROR(get_logger(), "joint %zu: lower limit must be below upper limit.", i + 1);
        return false;
      }
      lower_limits_[i] = lower[i];
      upper_limits_[i] = upper[i];
    }
    if (command_timeout_ <= 0.0 || feedback_timeout_ <= 0.0) {
      RCLCPP_ERROR(get_logger(), "command_timeout and feedback_timeout must be > 0.");
      return false;
    }
    RCLCPP_INFO(
      get_logger(), "driver_uri=%s loop=%ld ms command_timeout=%.3f s feedback_timeout=%.3f s",
      driver_uri_.c_str(), static_cast<long>(loop_period_ms_), command_timeout_, feedback_timeout_);
    return true;
  }

  void release_resources()
  {
    disable_commands("resources released");
    stream_.close();
    // Timer first, then the publishers it uses.
    timer_.reset();
    joint_trajectory_sub_.reset();
    ee_position_sub_.reset();
    gripper_sub_.reset();
    enable_srv_.reset();
    joint_state_pub_.reset();
    gripper_state_pub_.reset();
    ee_position_pub_.reset();
    commands_enabled_pub_.reset();
    have_feedback_ = false;
    receive_warned_ = false;
    send_warned_ = false;
  }

  bool is_active()
  {
    return get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  }

  void publish_enabled(bool enabled)
  {
    if (commands_enabled_pub_ && commands_enabled_pub_->is_activated()) {
      std_msgs::msg::Bool m;
      m.data = enabled;
      commands_enabled_pub_->publish(m);
    }
  }

  // Clears all stored commands so nothing stale is sent if commands are re-enabled.
  void clear_commands_locked()
  {
    arm_command_valid_ = false;
    gripper_command_valid_ = false;
    timeout_warned_ = false;
  }

  void disable_commands(const std::string & reason)
  {
    bool was_enabled = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      was_enabled = commands_enabled_;
      commands_enabled_ = false;
      clear_commands_locked();
    }
    if (was_enabled) {
      RCLCPP_WARN(get_logger(), "Actuator commands DISABLED: %s.", reason.c_str());
      publish_enabled(false);
    }
  }

  bool commands_enabled()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return commands_enabled_;
  }

  // ------------------------------------------------------------- service

  void enable_commands_callback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
  {
    if (!request->data) {
      disable_commands("requested via ~/enable_commands");
      response->success = true;
      response->message = "Commands disabled.";
      return;
    }
    if (!is_active()) {
      response->success = false;
      response->message = "Node must be active.";
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const double age = (now() - last_feedback_time_).seconds();
      if (!have_feedback_ || age > feedback_timeout_) {
        response->success = false;
        response->message = "No fresh feedback from the RT model; refusing to enable commands.";
        return;
      }
      commands_enabled_ = true;
      clear_commands_locked();
    }
    publish_enabled(true);
    RCLCPP_WARN(
      get_logger(), "Actuator commands ENABLED. Arm and gripper commands are independent; "
      "the part not commanded holds its last sent value.");
    response->success = true;
    response->message =
      "Commands enabled. Publish an arm command, a gripper command, or both.";
  }

  // -------------------------------------------------------- command topics

  bool accept_command(const char * topic)
  {
    if (!commands_enabled()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Ignoring %s: commands are disabled. Call ~/enable_commands first.", topic);
      return false;
    }
    return true;
  }

  void joint_trajectory_callback(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
  {
    if (!accept_command("joint_trajectory_command")) {
      return;
    }
    if (msg->points.empty()) {
      RCLCPP_WARN(get_logger(), "joint_trajectory_command has no points; ignored.");
      return;
    }
    if (msg->points.size() > 1) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "joint_trajectory_command: only the first point is used; there is no time interpolation.");
    }
    const auto & positions = msg->points[0].positions;

    proto::JointArray q{};
    if (msg->joint_names.empty()) {
      if (positions.size() != proto::NUM_JOINTS) {
        RCLCPP_WARN(get_logger(), "Expected %zu positions, got %zu; ignored.",
          proto::NUM_JOINTS, positions.size());
        return;
      }
      for (std::size_t i = 0; i < proto::NUM_JOINTS; ++i) {
        q[i] = positions[i];
      }
    } else {
      if (msg->joint_names.size() != positions.size()) {
        RCLCPP_WARN(get_logger(), "joint_names and positions differ in length; ignored.");
        return;
      }
      for (std::size_t i = 0; i < proto::NUM_JOINTS; ++i) {
        bool found = false;
        for (std::size_t j = 0; j < msg->joint_names.size(); ++j) {
          if (msg->joint_names[j] == joint_names_[i]) {
            q[i] = positions[j];
            found = true;
            break;
          }
        }
        if (!found) {
          RCLCPP_WARN(get_logger(), "Joint '%s' missing from command; ignored.",
            joint_names_[i].c_str());
          return;
        }
      }
    }

    if (!proto::all_finite(q.data(), q.size())) {
      RCLCPP_WARN(get_logger(), "Non-finite joint command; ignored.");
      return;
    }
    const std::string limit_error = proto::check_joint_limits(q, lower_limits_, upper_limits_);
    if (!limit_error.empty()) {
      RCLCPP_WARN(get_logger(), "Joint command rejected: %s.", limit_error.c_str());
      return;
    }
    if (reject_substituted_ && proto::joint_command_is_substituted(q)) {
      RCLCPP_WARN(
        get_logger(), "Joint command rejected: the sum of its absolute values is <= pi, so the RT "
        "model would replace it with the home pose [0, pi/2, -pi/2, pi/2]. See docs/stream_protocol.md.");
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (!commands_enabled_) {
      return;
    }
    arm_mode_ = proto::ControlMode::JOINT;
    joint_command_ = q;
    arm_command_valid_ = true;
    last_command_time_ = now();
    timeout_warned_ = false;
  }

  void ee_position_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    if (!accept_command("end_effector_position_command")) {
      return;
    }
    if (msg->data.size() != 4) {
      RCLCPP_WARN(get_logger(), "end_effector_position_command needs [x, y, z, gamma]; ignored.");
      return;
    }
    if (!proto::all_finite(msg->data.data(), 4)) {
      RCLCPP_WARN(get_logger(), "Non-finite end-effector command; ignored.");
      return;
    }
    proto::EndEffectorCommand c{msg->data[0], msg->data[1], msg->data[2], msg->data[3]};
    if (reject_substituted_ && proto::ee_command_is_substituted(c)) {
      RCLCPP_WARN(
        get_logger(), "End-effector command rejected: norm([x y z gamma]) <= 0.2, so the RT model "
        "would replace it with [0.2, 0, 0.2, 0]. See docs/stream_protocol.md.");
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (!commands_enabled_) {
      return;
    }
    arm_mode_ = proto::ControlMode::END_EFFECTOR;
    ee_command_ = c;
    arm_command_valid_ = true;
    last_command_time_ = now();
    timeout_warned_ = false;
  }

  void gripper_callback(const std_msgs::msg::Float64::SharedPtr msg)
  {
    if (!accept_command("gripper_command")) {
      return;
    }
    if (!std::isfinite(msg->data) || msg->data < 0.0 || msg->data > 1.0) {
      RCLCPP_WARN(get_logger(), "gripper_command must be in [0, 1]; got %f, ignored.", msg->data);
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!commands_enabled_) {
      return;
    }
    gripper_command_ = msg->data;
    gripper_command_valid_ = true;
    last_command_time_ = now();
    timeout_warned_ = false;
  }

  // ---------------------------------------------------------------- loop

  void timer_callback()
  {
    if (!is_active()) {
      return;
    }
    const rclcpp::Time t = now();

    // Receive and publish feedback.
    proto::FeedbackPacket packet{};
    const IoStatus rx = stream_.receive(packet);
    if (rx == IoStatus::OK) {
      proto::Feedback fb;
      if (proto::unpack_feedback(packet, fb)) {
        publish_feedback(fb, t);
        {
          std::lock_guard<std::mutex> lock(mutex_);
          have_feedback_ = true;
          last_feedback_time_ = t;
        }
        if (receive_warned_) {
          RCLCPP_INFO(get_logger(), "Receiving data from the qarm_mini_driver RT model again.");
          receive_warned_ = false;
        }
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Received a packet with non-finite values; discarded.");
      }
    } else if (rx == IoStatus::ERROR && !receive_warned_) {
      RCLCPP_WARN(
        get_logger(), "Error (%d) receiving from the qarm_mini_driver RT model at %s. "
        "Is the model running?", stream_.last_error(), driver_uri_.c_str());
      receive_warned_ = true;
    }

    // Decide whether to send.
    bool send_now = false;
    proto::CommandPacket out{};
    std::string disable_reason;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (commands_enabled_) {
        const double fb_age = (t - last_feedback_time_).seconds();
        if (!have_feedback_ || fb_age > feedback_timeout_) {
          disable_reason = "feedback older than feedback_timeout";
        } else if (arm_command_valid_ || gripper_command_valid_) {
          const double cmd_age = (t - last_command_time_).seconds();
          if (cmd_age <= command_timeout_) {
            // Every packet carries both arm and gripper fields. A part with no command
            // since enabling repeats the last value sent, which is what the RT model is
            // already commanding (idle_command() if nothing was sent), so it does not move.
            const double gripper =
              gripper_command_valid_ ? gripper_command_ : last_sent_[proto::CMD_GRIPPER];
            if (!arm_command_valid_) {
              out = last_sent_;
              out[proto::CMD_GRIPPER] = gripper;
            } else if (arm_mode_ == proto::ControlMode::JOINT) {
              out = proto::pack_joint_command(joint_command_, gripper);
            } else {
              out = proto::pack_end_effector_command(ee_command_, gripper);
            }
            send_now = true;
          } else if (!timeout_warned_) {
            timeout_warned_ = true;
            RCLCPP_WARN(
              get_logger(), "No command for %.3f s; stopped sending. The RT model keeps its last "
              "received command.", cmd_age);
          }
        }
      }
    }
    if (!disable_reason.empty()) {
      disable_commands(disable_reason);
      return;
    }
    if (!send_now) {
      return;
    }

    const IoStatus tx = stream_.send(out);
    if (tx != IoStatus::ERROR) {
      last_sent_ = out;
    }
    if (tx == IoStatus::ERROR) {
      if (!send_warned_) {
        RCLCPP_WARN(get_logger(), "Error (%d) sending to the qarm_mini_driver RT model.",
          stream_.last_error());
        send_warned_ = true;
      }
    } else if (send_warned_) {
      RCLCPP_INFO(get_logger(), "Sending to the qarm_mini_driver RT model again.");
      send_warned_ = false;
    }
  }

  void publish_feedback(const proto::Feedback & fb, const rclcpp::Time & stamp)
  {
    sensor_msgs::msg::JointState js;
    js.header.stamp = stamp;
    js.name = joint_names_;
    js.position.assign(fb.joint_position.begin(), fb.joint_position.end());
    js.velocity.assign(fb.joint_velocity.begin(), fb.joint_velocity.end());
    joint_state_pub_->publish(js);

    std_msgs::msg::Float64MultiArray gripper;
    gripper.data = {fb.gripper_position, fb.gripper_velocity};
    gripper_state_pub_->publish(gripper);

    geometry_msgs::msg::PointStamped ee;
    ee.header.stamp = stamp;
    ee.header.frame_id = base_frame_id_;
    ee.point.x = fb.ee_position[0];
    ee.point.y = fb.ee_position[1];
    ee.point.z = fb.ee_position[2];
    ee_position_pub_->publish(ee);
  }

  // ---------------------------------------------------------------- state

  StreamInterface stream_;

  // Parameters
  std::string driver_uri_{"tcpip://localhost:18888"};
  int64_t loop_period_ms_{10};
  std::vector<std::string> joint_names_;
  std::string base_frame_id_{"base_link"};
  double command_timeout_{0.5};
  double feedback_timeout_{0.5};
  bool reject_substituted_{true};
  proto::JointArray lower_limits_{};
  proto::JointArray upper_limits_{};

  // Shared between the timer and the topic/service callbacks.
  std::mutex mutex_;
  bool commands_enabled_{false};
  bool arm_command_valid_{false};
  bool gripper_command_valid_{false};
  bool timeout_warned_{false};
  proto::ControlMode arm_mode_{proto::ControlMode::JOINT};
  proto::JointArray joint_command_{};
  proto::EndEffectorCommand ee_command_{};
  double gripper_command_{0.0};
  rclcpp::Time last_command_time_{0, 0, RCL_ROS_TIME};
  bool have_feedback_{false};
  rclcpp::Time last_feedback_time_{0, 0, RCL_ROS_TIME};

  // Timer-only state (also reset in on_configure, before the timer exists).
  // Last packet handed to the stream. Kept across disable/enable because the RT model
  // keeps acting on it; reset to idle_command() when the stream is reopened.
  proto::CommandPacket last_sent_{proto::idle_command()};
  bool receive_warned_{false};
  bool send_warned_{false};

  rclcpp::CallbackGroup::SharedPtr topic_group_;
  rclcpp::CallbackGroup::SharedPtr timer_group_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr joint_trajectory_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr ee_position_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr gripper_sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_;

  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64MultiArray>::SharedPtr
    gripper_state_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PointStamped>::SharedPtr
    ee_position_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr commands_enabled_pub_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<QArmMiniHardwareInterface>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  RCLCPP_INFO(node->get_logger(), "qarm_mini_hardware_interface started (unconfigured).");
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
