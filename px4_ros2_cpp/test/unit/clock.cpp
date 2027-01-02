/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include <gtest/gtest.h>

#include <mutex>
#include <px4_msgs/msg/manual_control_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vtol_vehicle_status.hpp>
#include <px4_ros2/components/manual_control_input.hpp>
#include <px4_ros2/control/peripheral_actuators.hpp>
#include <px4_ros2/control/setpoint_types/fixedwing/lateral_longitudinal.hpp>
#include <px4_ros2/control/vtol.hpp>
#include <px4_ros2/utils/message_version.hpp>
#include <px4_ros2/utils/subscription.hpp>

#include "utils/system_time.hpp"
#include "utils/wait_for.hpp"

using namespace std::chrono_literals;

TEST(Clock, readFromJumpCallback)
{
  // GIVEN: a copy of the clock that outlives its context
  rclcpp::Node node("test_node");
  const auto control = px4_ros2::Context(node).controlClock();
  const auto previous = control.sample();
  const auto clock = node.get_clock();
  rcl_jump_threshold_t threshold{};
  threshold.on_clock_change = true;
  bool before = false;
  bool after = false;
  const auto jump = clock->create_jump_callback(
      [&] { before = control.sample().clock != nullptr; },
      [&](const rcl_time_jump_t&) { after = control.sample().clock != nullptr; }, threshold);

  // WHEN: the source changes under the lock held by rclcpp::TimeSource
  {
    const std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
    ASSERT_EQ(rcl_enable_ros_time_override(clock->get_clock_handle()), RCL_RET_OK);
  }

  // THEN: both callbacks can read the clock and the earlier sample is stale
  EXPECT_TRUE(before);
  EXPECT_TRUE(after);
  EXPECT_FALSE(control.sample().follows(previous));
}

TEST(Clock, messageAge)
{
  // GIVEN: one input read through both subscription types
  using Message = px4_msgs::msg::ManualControlSetpoint;
  auto node = std::make_shared<rclcpp::Node>("test_node");
  px4_ros2::Context context(*node);
  const auto topic = "fmu/out/manual_control_setpoint" + px4_ros2::getMessageNameVersion<Message>();
  px4_ros2::Subscription<Message> subscription(context, topic);
  px4_ros2::ManualControlInput manual(context);
  const auto pub = node->create_publisher<Message>(topic, rclcpp::QoS(1).best_effort());
  ASSERT_TRUE(waitFor(node, [&] { return pub->get_subscription_count() >= 2; }));
  pub->publish(Message{}.set__valid(true));
  ASSERT_TRUE(waitFor(node, [&] { return subscription.lastValid() && manual.isValid(); }));

  // WHEN: system time jumps forward
  changeSystemTime<3600>(*node);

  // THEN: the input is still fresh, and its public timestamp is still in node time
  EXPECT_TRUE(subscription.lastValid());
  EXPECT_TRUE(manual.isValid());
  EXPECT_GT(node->now() - subscription.lastTime(), 3500s);
}

TEST(Clock, simulationReset)
{
  // GIVEN: a stick input at 10 s
  using Message = px4_msgs::msg::ManualControlSetpoint;
  rclcpp::NodeOptions options;
  options.append_parameter_override("use_sim_time", true);
  auto node = std::make_shared<rclcpp::Node>("test_node", options);
  setSimTime(*node, 10s);
  px4_ros2::Context context(*node);
  const auto topic = "fmu/out/manual_control_setpoint" + px4_ros2::getMessageNameVersion<Message>();
  px4_ros2::Subscription<Message> subscription(context, topic);
  px4_ros2::ManualControlInput manual(context);
  const auto pub = node->create_publisher<Message>(topic, rclcpp::QoS(1).best_effort());
  ASSERT_TRUE(waitFor(node, [&] { return pub->get_subscription_count() >= 2; }));
  pub->publish(Message{}.set__valid(true));
  ASSERT_TRUE(waitFor(node, [&] { return subscription.lastValid() && manual.isValid(); }));

  // WHEN: the simulator starts again and reaches the same time
  setSimTime(*node, 1s);
  setSimTime(*node, 10s);

  // THEN: the old input stays stale until a new one arrives
  EXPECT_FALSE(subscription.lastValid());
  EXPECT_FALSE(manual.isValid());
  pub->publish(Message{}.set__valid(true));
  ASSERT_TRUE(waitFor(node, [&] { return subscription.lastValid() && manual.isValid(); }));
  setSimTime(*node, 10500ms);
  EXPECT_FALSE(subscription.lastValid());
  EXPECT_FALSE(manual.isValid());
}

TEST(Clock, commandsAfterClockStep)
{
  // GIVEN: a vehicle in multicopter mode with fixed-wing configuration to resend
  using Status = px4_msgs::msg::VtolVehicleStatus;
  using Command = px4_msgs::msg::VehicleCommand;
  using Config = px4_msgs::msg::LateralControlConfiguration;
  auto node = std::make_shared<rclcpp::Node>("test_node");
  px4_ros2::Context context(*node);
  px4_ros2::VTOL vtol(context);
  px4_ros2::PeripheralActuatorControls actuators(context);
  px4_ros2::FwLateralLongitudinalSetpointType fixed_wing(context);
  const auto status = node->create_publisher<Status>(
      "fmu/out/vtol_vehicle_status" + px4_ros2::getMessageNameVersion<Status>(),
      rclcpp::QoS(1).best_effort());
  int transitions = 0;
  int controls = 0;
  int configs = 0;
  const auto command_sub = node->create_subscription<Command>(
      "fmu/in/vehicle_command" + px4_ros2::getMessageNameVersion<Command>(), 10,
      [&](Command::UniquePtr cmd) {
        transitions += cmd->command == Command::VEHICLE_CMD_DO_VTOL_TRANSITION;
        controls += cmd->command == Command::VEHICLE_CMD_DO_SET_ACTUATOR;
      });
  const auto config_sub = node->create_subscription<Config>(
      "fmu/in/lateral_control_configuration" + px4_ros2::getMessageNameVersion<Config>(), 10,
      [&](Config::UniquePtr) { ++configs; });
  ASSERT_TRUE(waitFor(node, [&] {
    return status->get_subscription_count() > 0 && config_sub->get_publisher_count() > 0 &&
           command_sub->get_publisher_count() >= 2;
  }));
  status->publish(Status{}.set__vehicle_vtol_state(Status::VEHICLE_VTOL_STATE_MC));
  fixed_wing.update({}, {});
  ASSERT_TRUE(waitFor(node, [&] {
    return vtol.getCurrentState() == px4_ros2::VTOL::State::Multicopter && configs == 1;
  }));

  // WHEN: the system clock is set back by an hour
  changeSystemTime<-3600>(*node);

  // THEN: the commands and configuration still reach the vehicle
  const auto send = node->create_wall_timer(20ms, [&] {
    actuators.set(0.5f);
    vtol.toFixedwing();
    fixed_wing.update({});
  });
  ASSERT_TRUE(waitFor(node, [&] { return controls > 0 && transitions > 0 && configs > 1; }));
}
