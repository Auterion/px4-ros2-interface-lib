/****************************************************************************
 * Copyright (c) 2023 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include <gtest/gtest.h>

#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/components/node_with_mode.hpp>
#include <px4_ros2/control/setpoint_types/experimental/rates.hpp>
#include <px4_ros2/odometry/global_position.hpp>
#include <px4_ros2/utils/message_version.hpp>
#include <rclcpp/rclcpp.hpp>

#include "fake_registration.hpp"

class TestMode : public px4_ros2::ModeBase {
 public:
  explicit TestMode(rclcpp::Node& node) : ModeBase(node, std::string("test"))
  {
    EXPECT_FALSE(modeRequirements().manual_control);
    EXPECT_FALSE(modeRequirements().angular_velocity);
    EXPECT_FALSE(modeRequirements().global_position);
    _manual_control_input = std::make_shared<px4_ros2::ManualControlInput>(*this);
    _rates_setpoint = std::make_shared<px4_ros2::RatesSetpointType>(*this);
    _global_position = std::make_shared<px4_ros2::OdometryGlobalPosition>(*this);
    EXPECT_TRUE(modeRequirements().manual_control);
    EXPECT_FALSE(modeRequirements()
                     .angular_velocity);  // Setpoint requirements are only set after registration
    EXPECT_TRUE(modeRequirements().global_position);

    setSkipMessageCompatibilityCheck();
    overrideRegistration(std::make_shared<FakeRegistration>(node));
    setSkipSetpointCheck();
  }

 private:
  std::shared_ptr<px4_ros2::ManualControlInput> _manual_control_input;
  std::shared_ptr<px4_ros2::RatesSetpointType> _rates_setpoint;
  std::shared_ptr<px4_ros2::OdometryGlobalPosition> _global_position;
};

TEST(modes, modeRequirements)
{
  rclcpp::Node node("test_node");
  auto mode = std::make_shared<TestMode>(node);
  EXPECT_TRUE(mode->doRegister());
  EXPECT_TRUE(mode->modeRequirements().manual_control);
  EXPECT_TRUE(mode->modeRequirements().global_position);
  // Requirements from the setpoint are not set as we do not simulate the setpoint reply
  // (setSkipSetpointCheck())

  mode->modeRequirements().clearAll();
  EXPECT_FALSE(mode->modeRequirements().manual_control);
  EXPECT_FALSE(mode->modeRequirements().global_position);
}

TEST(modes, nodeWithMode)
{
  auto node_with_mode = std::make_shared<px4_ros2::NodeWithMode<TestMode>>("test_node");
  EXPECT_TRUE(node_with_mode->getMode().modeRequirements().manual_control);

  node_with_mode->getMode().modeRequirements().clearAll();
  EXPECT_FALSE(node_with_mode->getMode().modeRequirements().manual_control);
}

TEST(modes, completedSendsHandoverMode)
{
  using ModeCompleted = px4_msgs::msg::ModeCompleted;

  // GIVEN: a registered mode and a subscriber to its completion
  auto node = std::make_shared<rclcpp::Node>("test_completed_handover");
  auto mode = std::make_shared<TestMode>(*node);
  ASSERT_TRUE(mode->doRegister());
  auto received = std::make_shared<ModeCompleted>();
  bool got_message = false;
  auto sub = node->create_subscription<ModeCompleted>(
      "fmu/in/mode_completed" + px4_ros2::getMessageNameVersion<ModeCompleted>(), 1,
      [received, &got_message](ModeCompleted::UniquePtr msg) {
        *received = *msg;
        got_message = true;
      });

  // WHEN: the mode completes with Hold as handover mode
  mode->completed(px4_ros2::Result::Success, px4_ros2::ModeBase::kModeIDLoiter);
  static constexpr auto kTimeout = std::chrono::seconds(3);
  const auto start = std::chrono::steady_clock::now();
  while (!got_message && std::chrono::steady_clock::now() - start < kTimeout) {
    rclcpp::spin_some(node);
  }

  // THEN: the completion carries the handover mode
  ASSERT_TRUE(got_message);
  EXPECT_EQ(received->nav_state, mode->id());
  EXPECT_TRUE(received->enable_handover_mode);
  EXPECT_EQ(received->handover_mode, px4_ros2::ModeBase::kModeIDLoiter);
}
