/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include <gtest/gtest.h>

#include <px4_ros2_sdk/vehicle.hpp>
#include <utility>

using namespace std::chrono_literals;  // NOLINT
using px4_ros2_sdk::Reason;
using px4_ros2_sdk_interfaces::action::GoTo;

/**
 * The server of this test only has go_to. A goal is done after up seconds, or it is canceled.
 */
class VehicleTest : public testing::Test {
 protected:
  using GoalHandlePtr = std::shared_ptr<rclcpp_action::ServerGoalHandle<GoTo>>;

  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    _server = rclcpp_action::create_server<GoTo>(
        _server_node, "go_to",
        [this](const auto&, const auto&) {
          std::this_thread::sleep_for(_answer_delay.load());
          return _response.load();
        },
        [](const auto&) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this](const auto& goal_handle) {
          _goal_handle = goal_handle;
          _end = std::chrono::steady_clock::now() +
                 std::chrono::seconds(static_cast<int>(goal_handle->get_goal()->up));
        });
    _timer = _server_node->create_wall_timer(10ms, [this] { update(); });
    _server_executor.add_node(_server_node);
    _server_thread = std::thread([this] { _server_executor.spin(); });
  }

  void TearDown() override
  {
    _server_executor.cancel();
    _server_thread.join();
  }

  void update()
  {
    if (!_goal_handle) {
      return;
    }
    const auto result = std::make_shared<GoTo::Result>();
    if (_goal_handle->is_canceling()) {
      result->reason = Reason::CANCELED;
      std::exchange(_goal_handle, nullptr)->canceled(result);
      _was_canceled = true;
    } else if (std::chrono::steady_clock::now() > _end) {
      result->reason = Reason::SUCCESS;
      result->message = std::to_string(_goal_handle->get_goal()->heading);
      std::exchange(_goal_handle, nullptr)->succeed(result);
    } else if (_send_feedback) {
      const auto feedback = std::make_shared<GoTo::Feedback>();
      feedback->distance_remaining = 12.5f;
      _goal_handle->publish_feedback(feedback);
    }
  }

  static bool waitFor(const std::function<bool()>& condition)
  {
    for (int i = 0; i < 300 && !condition(); ++i) {
      std::this_thread::sleep_for(10ms);
    }
    return condition();
  }

  std::atomic<rclcpp_action::GoalResponse> _response{
      rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE};
  std::atomic<std::chrono::seconds> _answer_delay{0s};
  std::atomic<bool> _send_feedback{true};
  std::atomic<bool> _was_canceled{false};

  rclcpp::Node::SharedPtr _server_node{std::make_shared<rclcpp::Node>("server")};
  rclcpp_action::Server<GoTo>::SharedPtr _server;
  GoalHandlePtr _goal_handle;
  std::chrono::steady_clock::time_point _end;
  rclcpp::TimerBase::SharedPtr _timer;
  rclcpp::executors::SingleThreadedExecutor _server_executor;
  std::thread _server_thread;

  rclcpp::Node::SharedPtr _node{std::make_shared<rclcpp::Node>("test_node")};
  px4_ros2_sdk::Vehicle _vehicle{*_node};
};

TEST_F(VehicleTest, waitInCallback)
{
  px4_ros2_sdk::Result result{};
  rclcpp::executors::SingleThreadedExecutor executor;
  const auto timer = _node->create_wall_timer(10ms, [this, &result, &executor] {
    result = _vehicle.goTo(1.f, 2.f, 0.f, 0.5f).wait();
    executor.cancel();
  });
  executor.add_node(_node);
  executor.spin();
  EXPECT_TRUE(result.success());
  EXPECT_EQ(result.message, "0.500000");
}

TEST_F(VehicleTest, cancel)
{
  const auto task = _vehicle.goTo(0.f, 0.f, 60.f);
  EXPECT_TRUE(waitFor([&task] { return task.distanceRemaining() == 12.5f; }));
  EXPECT_FALSE(task.done());
  task.cancel();
  EXPECT_EQ(task.wait().reason, Reason::CANCELED);
}

TEST_F(VehicleTest, rejected)
{
  _response = rclcpp_action::GoalResponse::REJECT;
  EXPECT_EQ(_vehicle.goTo(0.f, 0.f, 0.f).wait().reason, Reason::NOT_ACTIVE);
}

TEST_F(VehicleTest, lateAnswer)
{
  _answer_delay = 6s;
  const auto task = _vehicle.goTo(0.f, 0.f, 60.f);
  EXPECT_EQ(task.wait().reason, Reason::NO_CONNECTION);
  EXPECT_TRUE(waitFor([this] { return _was_canceled.load(); }));
  EXPECT_EQ(task.wait().reason, Reason::NO_CONNECTION);
}

TEST_F(VehicleTest, noFeedback)
{
  _send_feedback = false;
  const auto task = _vehicle.goTo(0.f, 0.f, 12.f);
  std::this_thread::sleep_for(8s);
  EXPECT_FALSE(task.done());
  EXPECT_EQ(task.wait().reason, Reason::NO_CONNECTION);
  std::this_thread::sleep_for(3s);  // The goal succeeds, but the application already knows a reason
  EXPECT_EQ(task.wait().reason, Reason::NO_CONNECTION);
}

TEST_F(VehicleTest, noServer)
{
  EXPECT_EQ(_vehicle.land().wait().reason, Reason::NO_CONNECTION);
}

TEST_F(VehicleTest, taskWithoutVehicle)
{
  px4_ros2_sdk::Task task;
  EXPECT_TRUE(task.done());
  task = px4_ros2_sdk::Vehicle(*_node).goTo(0.f, 0.f, 60.f);
  EXPECT_EQ(task.wait().reason, Reason::NO_CONNECTION);
  task.cancel();
}
