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

#include <gtest/gtest.h>

#include <limits>

#include "qarm_mini_hardware/stream_protocol.hpp"

namespace p = qarm_mini_hardware::protocol;

TEST(StreamProtocol, PacketSizesMatchModel)
{
  // Stream Server default_value zeros(10,1); Demux [1,4,4,1] sums to 10.
  EXPECT_EQ(p::NUM_SEND_UNITS, 10u);
  EXPECT_EQ(1u + 4u + 4u + 1u, p::NUM_SEND_UNITS);
  // Mux of [5] measured position, [3] EE position, [5] speeds.
  EXPECT_EQ(p::NUM_RECEIVE_UNITS, 13u);
  EXPECT_EQ(5u + 3u + 5u, p::NUM_RECEIVE_UNITS);
  EXPECT_EQ(p::NUM_SEND_UNITS * sizeof(double), 80u);
  EXPECT_EQ(p::NUM_RECEIVE_UNITS * sizeof(double), 104u);
}

TEST(StreamProtocol, PackJointCommand)
{
  const p::JointArray q = {1.0, 2.0, -1.5, 0.5};
  const auto pkt = p::pack_joint_command(q, 0.7);
  EXPECT_DOUBLE_EQ(pkt[0], 0.0);
  EXPECT_DOUBLE_EQ(pkt[1], 1.0);
  EXPECT_DOUBLE_EQ(pkt[2], 2.0);
  EXPECT_DOUBLE_EQ(pkt[3], -1.5);
  EXPECT_DOUBLE_EQ(pkt[4], 0.5);
  for (int i = 5; i <= 8; ++i) {
    EXPECT_DOUBLE_EQ(pkt[i], 0.0);
  }
  EXPECT_DOUBLE_EQ(pkt[9], 0.7);
}

TEST(StreamProtocol, IdleCommandMatchesRtDefault)
{
  // The RT model treats zeros(10,1) as mode 0 with joints replaced by HOME_JOINTS
  // and gripper 0. idle_command() must command the same thing.
  const auto pkt = p::idle_command();
  EXPECT_DOUBLE_EQ(pkt[p::CMD_MODE], 0.0);
  for (std::size_t i = 0; i < p::NUM_JOINTS; ++i) {
    EXPECT_DOUBLE_EQ(pkt[p::CMD_JOINT_BEGIN + i], p::HOME_JOINTS[i]);
  }
  EXPECT_DOUBLE_EQ(pkt[p::CMD_GRIPPER], 0.0);
  EXPECT_FALSE(p::joint_command_is_substituted(p::HOME_JOINTS));
}

TEST(StreamProtocol, PackEndEffectorCommand)
{
  const p::EndEffectorCommand c{0.25, -0.1, 0.15, 0.3};
  const auto pkt = p::pack_end_effector_command(c, 0.2);
  EXPECT_DOUBLE_EQ(pkt[0], 1.0);
  for (int i = 1; i <= 4; ++i) {
    EXPECT_DOUBLE_EQ(pkt[i], 0.0);
  }
  EXPECT_DOUBLE_EQ(pkt[5], 0.25);
  EXPECT_DOUBLE_EQ(pkt[6], -0.1);
  EXPECT_DOUBLE_EQ(pkt[7], 0.15);
  EXPECT_DOUBLE_EQ(pkt[8], 0.3);
  EXPECT_DOUBLE_EQ(pkt[9], 0.2);
}

TEST(StreamProtocol, UnpackFeedback)
{
  p::FeedbackPacket pkt{};
  for (std::size_t i = 0; i < pkt.size(); ++i) {
    pkt[i] = static_cast<double>(i) + 0.5;
  }
  p::Feedback fb;
  ASSERT_TRUE(p::unpack_feedback(pkt, fb));
  EXPECT_DOUBLE_EQ(fb.joint_position[0], 0.5);
  EXPECT_DOUBLE_EQ(fb.joint_position[3], 3.5);
  EXPECT_DOUBLE_EQ(fb.gripper_position, 4.5);
  EXPECT_DOUBLE_EQ(fb.ee_position[0], 5.5);
  EXPECT_DOUBLE_EQ(fb.ee_position[2], 7.5);
  EXPECT_DOUBLE_EQ(fb.joint_velocity[0], 8.5);
  EXPECT_DOUBLE_EQ(fb.joint_velocity[3], 11.5);
  EXPECT_DOUBLE_EQ(fb.gripper_velocity, 12.5);
}

TEST(StreamProtocol, UnpackRejectsNonFinite)
{
  p::FeedbackPacket pkt{};
  pkt[6] = std::numeric_limits<double>::quiet_NaN();
  p::Feedback fb;
  fb.ee_position[1] = 42.0;
  EXPECT_FALSE(p::unpack_feedback(pkt, fb));
  EXPECT_DOUBLE_EQ(fb.ee_position[1], 42.0);
}

TEST(StreamProtocol, JointSubstitutionRule)
{
  // The model checks sum(|q|) <= pi (Abs -> Sum of Elements), not the 2-norm.
  // All zeros: sum 0 <= pi, the RT model would send the arm home.
  EXPECT_TRUE(p::joint_command_is_substituted({0.0, 0.0, 0.0, 0.0}));
  // Sum 2.5 <= pi.
  EXPECT_TRUE(p::joint_command_is_substituted({0.5, 1.0, -0.5, 0.5}));
  // Negative values count by magnitude: sum 3.0 <= pi, although the plain sum is 0.
  EXPECT_TRUE(p::joint_command_is_substituted({-1.0, 1.0, -1.0, 0.0}));
  // Exactly pi is substituted (relop <=).
  EXPECT_TRUE(p::joint_command_is_substituted({p::PI / 2.0, p::PI / 2.0, 0.0, 0.0}));
  // Home itself is not a surprise (sum 3*pi/2 > pi, so it passes through anyway).
  EXPECT_FALSE(p::joint_command_is_substituted(p::HOME_JOINTS));
  // 2-norm below pi but sum above pi now passes through:
  // sqrt(1 + 4 + 2.25 + 2.25) = 3.08, sum = 6.0.
  EXPECT_FALSE(p::joint_command_is_substituted({1.0, 2.0, -1.5, 1.5}));
  // Just above pi passes: sum 3.2.
  EXPECT_FALSE(p::joint_command_is_substituted({0.0, 1.6, -1.6, 0.0}));
}

TEST(StreamProtocol, EndEffectorSubstitutionRule)
{
  EXPECT_TRUE(p::ee_command_is_substituted({0.1, 0.0, 0.1, 0.0}));
  EXPECT_FALSE(p::ee_command_is_substituted({0.2, 0.0, 0.2, 0.0}));
  EXPECT_FALSE(p::ee_command_is_substituted({0.25, 0.0, 0.2, 0.0}));
}

TEST(StreamProtocol, JointLimits)
{
  const p::JointArray lo = {-p::PI / 2, 0.0, -3 * p::PI / 4, 0.0};
  const p::JointArray hi = {5 * p::PI / 4, p::PI, 0.0, 3 * p::PI / 4};
  EXPECT_TRUE(p::check_joint_limits(p::HOME_JOINTS, lo, hi).empty());
  EXPECT_FALSE(p::check_joint_limits({0.0, -0.1, -0.5, 0.5}, lo, hi).empty());
  EXPECT_FALSE(p::check_joint_limits({0.0, 1.0, 0.1, 0.5}, lo, hi).empty());
}
