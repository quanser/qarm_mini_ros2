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

// Wire layout of the qarm_mini_driver.slx Stream Server, and pure
// pack/unpack/validation helpers. This header has no Quanser or ROS
// dependency so it can be unit tested on any machine.
//
// Every index below matches a block in the qarm_mini_driver model.
// See docs/stream_protocol.md for the packet tables.

#ifndef QARM_MINI_HARDWARE__STREAM_PROTOCOL_HPP_
#define QARM_MINI_HARDWARE__STREAM_PROTOCOL_HPP_

#include <array>
#include <cmath>
#include <cstddef>
#include <string>

namespace qarm_mini_hardware
{
namespace protocol
{

constexpr std::size_t NUM_JOINTS = 4;
constexpr double PI = 3.14159265358979323846;

// ---------------------------------------------------------------------------
// ROS -> RT (the RT model's Stream Server "rcv" path, Demux [1,4,4,1])
// ---------------------------------------------------------------------------
constexpr std::size_t CMD_MODE = 0;            // Control mode: 0 joint, 1 end effector
constexpr std::size_t CMD_JOINT_BEGIN = 1;     // 4 joint angles, rad
constexpr std::size_t CMD_EE_X = 5;            // end-effector position x, m
constexpr std::size_t CMD_EE_Y = 6;            // end-effector position y, m
constexpr std::size_t CMD_EE_Z = 7;            // end-effector position z, m
constexpr std::size_t CMD_EE_GAMMA = 8;        // wrist rotation angle gamma, rad
constexpr std::size_t CMD_GRIPPER = 9;         // gripper position command, 0..1
constexpr std::size_t NUM_SEND_UNITS = 10;     // matches default_value zeros(10,1)

// ---------------------------------------------------------------------------
// RT -> ROS (the RT model's Stream Server "snd" path, Mux of [5],[3],[5])
// ---------------------------------------------------------------------------
constexpr std::size_t FB_JOINT_POS_BEGIN = 0;  // 4 joint angles, rad
constexpr std::size_t FB_GRIPPER_POS = 4;      // gripper position, model labels it "%"
constexpr std::size_t FB_EE_POS_BEGIN = 5;     // EE position x, y, z, m (base frame {0})
constexpr std::size_t FB_JOINT_VEL_BEGIN = 8;  // 4 joint speeds, rad/s
constexpr std::size_t FB_GRIPPER_VEL = 12;     // gripper speed, model labels it "%/s"
constexpr std::size_t NUM_RECEIVE_UNITS = 13;

using CommandPacket = std::array<double, NUM_SEND_UNITS>;
using FeedbackPacket = std::array<double, NUM_RECEIVE_UNITS>;
using JointArray = std::array<double, NUM_JOINTS>;

enum class ControlMode : int
{
  JOINT = 0,          // If block: u1 == 0
  END_EFFECTOR = 1,   // If block: u1 == 1
  // Any other value selects the "else" branch, which feeds Ground (zeros) to
  // the joint command. This driver never sends any other value.
};

// RT-side substitution rules observed in the model (QArm Mini/Control Mode Selector).
// Mode 0: if sum(|joint command|) <= pi the RT model replaces it with HOME_JOINTS
//         (Abs -> Sum of Elements -> Compare To Constant <= pi -> Switch).
// Mode 1: if Norm([x y z gamma]) <= 0.2 the RT model replaces it with SAFE_EE.
constexpr double JOINT_ABS_SUM_THRESHOLD = PI;
constexpr JointArray HOME_JOINTS = {0.0, PI / 2.0, -PI / 2.0, PI / 2.0};
constexpr double EE_NORM_THRESHOLD = 0.2;
constexpr std::array<double, 4> SAFE_EE = {0.2, 0.0, 0.2, 0.0};

struct EndEffectorCommand
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double gamma{0.0};
};

struct Feedback
{
  JointArray joint_position{};
  JointArray joint_velocity{};
  double gripper_position{0.0};
  double gripper_velocity{0.0};
  std::array<double, 3> ee_position{};
};

inline bool all_finite(const double * values, std::size_t count)
{
  for (std::size_t i = 0; i < count; ++i) {
    if (!std::isfinite(values[i])) {
      return false;
    }
  }
  return true;
}

// Sum of absolute values (the model's Abs -> Sum of Elements).
inline double abs_sum(const double * values, std::size_t count)
{
  double sum = 0.0;
  for (std::size_t i = 0; i < count; ++i) {
    sum += std::fabs(values[i]);
  }
  return sum;
}

inline double norm(const double * values, std::size_t count)
{
  double sum = 0.0;
  for (std::size_t i = 0; i < count; ++i) {
    sum += values[i] * values[i];
  }
  return std::sqrt(sum);
}

// Returns true if the RT model would replace this joint command with HOME_JOINTS.
// A command that already equals HOME_JOINTS (within tolerance) is not flagged.
inline bool joint_command_is_substituted(const JointArray & q, double tolerance = 1e-6)
{
  if (abs_sum(q.data(), q.size()) > JOINT_ABS_SUM_THRESHOLD) {
    return false;
  }
  for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
    if (std::fabs(q[i] - HOME_JOINTS[i]) > tolerance) {
      return true;
    }
  }
  return false;
}

// Returns true if the RT model would replace this EE command with SAFE_EE.
inline bool ee_command_is_substituted(const EndEffectorCommand & c, double tolerance = 1e-6)
{
  const double v[4] = {c.x, c.y, c.z, c.gamma};
  if (norm(v, 4) > EE_NORM_THRESHOLD) {
    return false;
  }
  for (std::size_t i = 0; i < 4; ++i) {
    if (std::fabs(v[i] - SAFE_EE[i]) > tolerance) {
      return true;
    }
  }
  return false;
}

// Returns an empty string if every joint lies within [lower, upper], otherwise a reason.
inline std::string check_joint_limits(
  const JointArray & q, const JointArray & lower, const JointArray & upper)
{
  for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
    if (q[i] < lower[i] || q[i] > upper[i]) {
      return "joint " + std::to_string(i + 1) + " = " + std::to_string(q[i]) +
             " outside [" + std::to_string(lower[i]) + ", " + std::to_string(upper[i]) + "]";
    }
  }
  return "";
}

// Joint-mode packet. EE fields are not read by the RT model in mode 0; they are zeroed.
inline CommandPacket pack_joint_command(const JointArray & q, double gripper)
{
  CommandPacket p{};
  p[CMD_MODE] = static_cast<double>(ControlMode::JOINT);
  for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
    p[CMD_JOINT_BEGIN + i] = q[i];
  }
  p[CMD_GRIPPER] = gripper;
  return p;
}

// EE-mode packet. Joint fields are not read by the RT model in mode 1; they are zeroed.
inline CommandPacket pack_end_effector_command(const EndEffectorCommand & c, double gripper)
{
  CommandPacket p{};
  p[CMD_MODE] = static_cast<double>(ControlMode::END_EFFECTOR);
  p[CMD_EE_X] = c.x;
  p[CMD_EE_Y] = c.y;
  p[CMD_EE_Z] = c.z;
  p[CMD_EE_GAMMA] = c.gamma;
  p[CMD_GRIPPER] = gripper;
  return p;
}

// What the RT model commands before any client packet arrives: the Stream Server
// default zeros(10,1) is mode 0 with a zero joint command, which the model replaces
// with HOME_JOINTS, and gripper 0. Sending this packet causes no motion change.
inline CommandPacket idle_command()
{
  return pack_joint_command(HOME_JOINTS, 0.0);
}

// Returns false (and leaves out untouched) if any value is non-finite.
inline bool unpack_feedback(const FeedbackPacket & p, Feedback & out)
{
  if (!all_finite(p.data(), p.size())) {
    return false;
  }
  for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
    out.joint_position[i] = p[FB_JOINT_POS_BEGIN + i];
    out.joint_velocity[i] = p[FB_JOINT_VEL_BEGIN + i];
  }
  out.gripper_position = p[FB_GRIPPER_POS];
  out.gripper_velocity = p[FB_GRIPPER_VEL];
  for (std::size_t i = 0; i < 3; ++i) {
    out.ee_position[i] = p[FB_EE_POS_BEGIN + i];
  }
  return true;
}

}  // namespace protocol
}  // namespace qarm_mini_hardware

#endif  // QARM_MINI_HARDWARE__STREAM_PROTOCOL_HPP_
