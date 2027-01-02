/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include <gtest/gtest.h>

#include <px4_ros2/components/node_with_mode.hpp>
#include <px4_ros2/utils/message_version.hpp>
#include <px4_ros2/utils/vehicle_command_sender.hpp>
#include <px4_ros2/vehicle_state/vehicle_status.hpp>
#include <thread>

#include "../src/server.hpp"

using px4_msgs::msg::VehicleCommand;
using px4_ros2_sdk_interfaces::action::GoTo;
using px4_ros2_sdk_interfaces::action::Land;
using px4_ros2_sdk_interfaces::action::Rtl;
using px4_ros2_sdk_interfaces::action::Takeoff;
using px4_ros2_sdk_interfaces::msg::Reason;

/**
 * The server, the application and the pilot run in one thread, so a test reads from top to bottom.
 * The test runner of PX4 only starts tests with the name ModesTest.
 */
class ModesTest : public testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    _executor.add_node(_server);
    _executor.add_node(_node);
    // Wait until PX4 can arm and the server offers its actions
    ASSERT_TRUE(waitFor([this] {
      return _position.lastValid() && _status.lastValid() &&
             _status.last().pre_flight_checks_pass &&
             _node->count_publishers("takeoff/_action/feedback") > 0;
    }));
  }

  bool waitFor(const std::function<bool()>& condition,
               const rclcpp::Duration& timeout = rclcpp::Duration(60s))
  {
    const auto end = _node->now() + timeout;
    while (_node->now() < end && !condition()) {
      _executor.spin_once(10ms);
    }
    return condition();
  }

  /**
   * @return reason of the result, 0 until the goal has ended
   */
  template <typename ActionT>
  std::shared_ptr<uint8_t> send(const std::string& action, const typename ActionT::Goal& goal)
  {
    using Client = rclcpp_action::Client<ActionT>;
    const auto client = rclcpp_action::create_client<ActionT>(_node, action);
    EXPECT_TRUE(client->wait_for_action_server(5s));
    const auto reason = std::make_shared<uint8_t>(0);
    typename Client::SendGoalOptions options;
    options.goal_response_callback = [reason](typename Client::GoalHandle::SharedPtr goal_handle) {
      if (!goal_handle) {
        *reason = Reason::NOT_ACTIVE;
      }
    };
    options.result_callback = [reason, client](const auto& result) {
      *reason = result.result->reason;
    };
    client->async_send_goal(goal, options);
    return reason;
  }

  auto takeoff(float height)
  {
    return send<Takeoff>("takeoff", Takeoff::Goal().set__height(height));
  }
  auto goTo(float north, float up)
  {
    return send<GoTo>("go_to", GoTo::Goal().set__north(north).set__up(up));
  }

  uint8_t result(const std::shared_ptr<uint8_t>& reason)
  {
    waitFor([&reason] { return *reason != 0; });
    return *reason;
  }

  void sendCommand(uint32_t command, float param1, float param2 = NAN)
  {
    VehicleCommand cmd{};
    cmd.command = command;
    cmd.param1 = param1;
    cmd.param2 = param2;
    EXPECT_EQ(_pilot.sendCommandSync(cmd), px4_ros2::Result::Success);
  }

  void selectMode(uint8_t mode_id)
  {
    sendCommand(VehicleCommand::VEHICLE_CMD_SET_NAV_STATE, mode_id);
    EXPECT_TRUE(waitFor([&] { return _status.navState() == mode_id; }));
  }

  bool isFast() const { return _position.velocityNed().norm() > 2.f; }

  void expectAt(float north, float up)
  {
    const Eigen::Vector3f target_ned_m = _start_ned_m + Eigen::Vector3f{north, 0.f, -up};
    EXPECT_TRUE(waitFor([&] { return (_position.positionNed() - target_ned_m).norm() < 0.5f; }));
    EXPECT_TRUE(waitFor([&] { return _position.velocityNed().norm() < 0.2f; }));
    EXPECT_LT((_position.positionNed() - target_ned_m).norm(), 0.5f);
  }

  using Server = px4_ros2::NodeWithModeExecutor<ServerExecutor, GoToMode>;
  std::shared_ptr<Server> _server{std::make_shared<Server>("server")};
  std::shared_ptr<rclcpp::Node> _node{std::make_shared<rclcpp::Node>("test_node")};
  rclcpp::executors::SingleThreadedExecutor _executor;

  px4_ros2::Context _context{*_node};
  px4_ros2::OdometryLocalPosition _position{_context};
  px4_ros2::VehicleStatus _status{_context};
  px4_ros2::VehicleCommandSender _pilot{*_node, ""};
  Eigen::Vector3f _start_ned_m{Eigen::Vector3f::Zero()};
};

TEST_F(ModesTest, runServerGoals)
{
  EXPECT_EQ(result(takeoff(5.f)), Reason::NOT_ACTIVE);  // The mode is not selected
  selectMode(_server->getMode().id());
  EXPECT_EQ(result(goTo(5.f, 5.f)), Reason::REFUSED);

  // Canceled before it leaves the ground
  const auto takeoff_goal = takeoff(5.f);
  ASSERT_TRUE(waitFor([this] { return _status.armed(); }));
  rclcpp_action::create_client<Takeoff>(_node, "takeoff")->async_cancel_all_goals();
  EXPECT_EQ(result(takeoff_goal), Reason::CANCELED);
  EXPECT_TRUE(waitFor([this] { return !_status.armed(); }, rclcpp::Duration(2s)));

  _start_ned_m = _position.positionNed();
  ASSERT_EQ(result(takeoff(5.f)), Reason::SUCCESS);
  expectAt(0.f, 5.f);
  EXPECT_EQ(result(goTo(200e3f, 5.f)), Reason::REFUSED);

  const auto replaced = goTo(100.f, 5.f);
  ASSERT_TRUE(waitFor([this] { return isFast(); }));
  const auto new_goal = goTo(0.f, 6.f);
  EXPECT_EQ(result(replaced), Reason::REPLACED);
  EXPECT_EQ(result(new_goal), Reason::SUCCESS);
  EXPECT_EQ(result(goTo(5.f, 5.f)), Reason::SUCCESS);
  expectAt(5.f, 5.f);

  const auto canceled = goTo(100.f, 5.f);
  ASSERT_TRUE(waitFor([this] { return isFast(); }));
  rclcpp_action::create_client<GoTo>(_node, "go_to")->async_cancel_all_goals();
  EXPECT_EQ(result(canceled), Reason::CANCELED);
  EXPECT_TRUE(waitFor([this] { return _position.velocityNed().norm() < 0.2f; }));

  EXPECT_EQ(result(send<Land>("land", Land::Goal())), Reason::SUCCESS);
  EXPECT_TRUE(waitFor([this] { return !_status.armed(); }));

  ASSERT_EQ(result(takeoff(5.f)), Reason::SUCCESS);
  EXPECT_EQ(result(send<Rtl>("rtl", Rtl::Goal())), Reason::SUCCESS);
  EXPECT_TRUE(waitFor([this] { return !_status.armed(); }));

  EXPECT_THROW(rclcpp::spin(std::make_shared<Server>("second_server")), px4_ros2::Exception);
}

TEST_F(ModesTest, runServerInterrupted)
{
  selectMode(_server->getMode().id());
  ASSERT_EQ(result(takeoff(10.f)), Reason::SUCCESS);

  auto goal = goTo(100.f, 10.f);
  ASSERT_TRUE(waitFor([this] { return isFast(); }));
  selectMode(px4_ros2::ModeBase::kModeIDLoiter);
  EXPECT_EQ(result(goal), Reason::PILOT);
  EXPECT_EQ(result(goTo(0.f, 5.f)), Reason::NOT_ACTIVE);

  selectMode(_server->getMode().id());
  goal = goTo(100.f, 10.f);
  ASSERT_TRUE(waitFor([this] { return isFast(); }));
  sendCommand(VehicleCommand::VEHICLE_CMD_INJECT_FAILURE, VehicleCommand::FAILURE_UNIT_SENSOR_GPS,
              VehicleCommand::FAILURE_TYPE_OFF);
  EXPECT_EQ(result(goal), Reason::FAILSAFE);
  EXPECT_TRUE(waitFor([this] { return !_status.armed(); }));
  sendCommand(VehicleCommand::VEHICLE_CMD_INJECT_FAILURE, VehicleCommand::FAILURE_UNIT_SENSOR_GPS,
              VehicleCommand::FAILURE_TYPE_OK);

  // PX4 goes back to the mode by itself, but somebody might walk up to the vehicle
  EXPECT_TRUE(waitFor([this] {
    return _status.last().pre_flight_checks_pass && _position.last().xy_global &&
           _position.last().z_global;
  }));
  EXPECT_EQ(result(takeoff(2.f)), Reason::PILOT);
}

TEST_F(ModesTest, runServerDisarm)
{
  selectMode(_server->getMode().id());
  ASSERT_EQ(result(takeoff(2.f)), Reason::SUCCESS);
  const auto goal = send<Land>("land", Land::Goal());
  waitFor([this] { return _status.navState() == px4_ros2::ModeBase::kModeIDLand; });
  sendCommand(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.f, 21196.f);  // By force
  EXPECT_EQ(result(goal), Reason::DISARMED);
  EXPECT_EQ(result(takeoff(2.f)), Reason::PILOT);

  // PX4 goes back to the mode after the landing, but the pilot has not selected it
  selectMode(px4_ros2::ModeBase::kModeIDLoiter);
  waitFor([] { return false; }, rclcpp::Duration(1s));
  selectMode(_server->getMode().id());
  ASSERT_EQ(result(takeoff(2.f)), Reason::SUCCESS);
  selectMode(px4_ros2::ModeBase::kModeIDLand);
  EXPECT_TRUE(waitFor(
      [this] { return !_status.armed() && _status.navState() == _server->getMode().id(); }));
  EXPECT_EQ(result(takeoff(2.f)), Reason::PILOT);
}

TEST_F(ModesTest, staleTakeoffDoesNotArm)
{
  int arm_commands = 0;
  const auto commands = _node->create_subscription<VehicleCommand>(
      "fmu/in/vehicle_command_mode_executor" + px4_ros2::getMessageNameVersion<VehicleCommand>(),
      rclcpp::QoS(10).best_effort(), [&arm_commands](const VehicleCommand& cmd) {
        if (cmd.command == VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM && cmd.param1 == 1.f) {
          ++arm_commands;
        }
      });
  ASSERT_TRUE(waitFor([&commands] { return commands->get_publisher_count() > 0; }));
  selectMode(_server->getMode().id());
  const auto client = rclcpp_action::create_client<Takeoff>(_node, "takeoff");
  ASSERT_TRUE(client->wait_for_action_server(5s));
  const auto handle = client->async_send_goal(Takeoff::Goal().set__height(5.f));
  ASSERT_EQ(_executor.spin_until_future_complete(handle, 5s), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(handle.get());
  ASSERT_FALSE(_status.armed());

  // Stop spinning after acceptance but before the timer can send the arm command.
  const auto result = client->async_get_result(handle.get());
  std::this_thread::sleep_for(3200ms);
  ASSERT_EQ(_executor.spin_until_future_complete(result, 5s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(result.get().result->reason, Reason::NO_CONNECTION);
  const auto timestamp = _status.last().timestamp;
  ASSERT_TRUE(waitFor([this, timestamp] { return _status.last().timestamp > timestamp; }));
  EXPECT_EQ(arm_commands, 0);
  EXPECT_FALSE(_status.armed());
}
