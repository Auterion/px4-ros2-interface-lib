/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#pragma once

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <px4_ros2_sdk_interfaces/action/go_to.hpp>
#include <px4_ros2_sdk_interfaces/action/land.hpp>
#include <px4_ros2_sdk_interfaces/action/rtl.hpp>
#include <px4_ros2_sdk_interfaces/action/takeoff.hpp>
#include <px4_ros2_sdk_interfaces/msg/reason.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <string>
#include <thread>

namespace px4_ros2_sdk {

using Reason = px4_ros2_sdk_interfaces::msg::Reason;

struct Result {
  uint8_t reason;       ///< Why the call has ended, a constant of Reason
  std::string message;  ///< The same for people

  bool success() const { return reason == Reason::SUCCESS; }
};

/**
 * @brief A running call. The vehicle also continues if this object is not kept.
 */
class Task {
 public:
  bool done() const
  {
    // The server sends the distance 5 times per second. PX4 also waits 10 s for a ground station.
    const auto silence = std::chrono::steady_clock::now() - _state->last_update.load();
    if (_client.expired() || !rclcpp::ok(_context) || silence > std::chrono::seconds(10)) {
      _state->end(Reason::NO_CONNECTION, "The connection to the server is lost");
    }
    return _result.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
  }

  /**
   * Block until the call has ended. This also works in a callback of the node.
   */
  Result wait() const
  {
    while (!done()) {
      _result.wait_for(std::chrono::milliseconds(100));
    }
    return _result.get();
  }

  /**
   * Stop and hold the position
   */
  void cancel() const
  {
    const auto client = _client.lock();
    if (client && rclcpp::ok(_context)) {
      _cancel();
    }
  }

  /**
   * @return distance [m], infinite until it is known. For land it is the height above home.
   */
  float distanceRemaining() const { return _state->distance_remaining; }

 private:
  friend class Vehicle;

  struct State {
    std::promise<Result> result;
    std::atomic<bool> has_ended{false};
    std::atomic<float> distance_remaining{INFINITY};
    std::atomic<std::chrono::steady_clock::time_point> last_update{
        std::chrono::steady_clock::now()};

    void end(uint8_t reason, const std::string& message)
    {
      if (!has_ended.exchange(true)) {
        result.set_value({reason, message});
      }
    }
  };

  std::weak_ptr<rclcpp_action::ClientBase> _client;  ///< Gone with the Vehicle
  rclcpp::Context::SharedPtr _context;
  std::shared_ptr<State> _state{std::make_shared<State>()};
  std::shared_future<Result> _result{_state->result.get_future()};
  std::function<void()> _cancel{[] {}};
};

/**
 * @brief Calls for an application to fly a vehicle. They need the server of this package.
 *
 * Each call returns as soon as the server has answered, and a new call replaces the running one.
 * The communication has its own thread, so it does not matter whether the node spins.
 */
class Vehicle {
 public:
  using GoTo = px4_ros2_sdk_interfaces::action::GoTo;
  using Land = px4_ros2_sdk_interfaces::action::Land;
  using Rtl = px4_ros2_sdk_interfaces::action::Rtl;
  using Takeoff = px4_ros2_sdk_interfaces::action::Takeoff;

  /**
   * @param node has to exist as long as this object
   */
  explicit Vehicle(rclcpp::Node& node)
      : _context(node.get_node_base_interface()->get_context()),
        _group(node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false)),
        _takeoff_client(rclcpp_action::create_client<Takeoff>(&node, "takeoff", _group)),
        _go_to_client(rclcpp_action::create_client<GoTo>(&node, "go_to", _group)),
        _land_client(rclcpp_action::create_client<Land>(&node, "land", _group)),
        _rtl_client(rclcpp_action::create_client<Rtl>(&node, "rtl", _group)),
        _executor(executorOptions(_context))
  {
    _executor.add_callback_group(_group, node.get_node_base_interface());
    // With spin(), a cancel() that comes before it would get lost
    _thread = std::thread([this] { _executor.spin_until_future_complete(_stop.get_future()); });
  }

  ~Vehicle()
  {
    _stop.set_value();
    _executor.cancel();
    _thread.join();
  }

  Vehicle(const Vehicle&) = delete;

  /**
   * Arm the vehicle if needed, take off and hold the position
   * @param height [m] above the current position
   */
  Task takeoff(float height)
  {
    return send<Takeoff>(_takeoff_client, Takeoff::Goal().set__height(height));
  }

  /**
   * Fly to a position and hold it
   * @param north [m] from home
   * @param east [m] from home
   * @param up [m] from home
   * @param heading [rad] from north, clockwise. If it is not set, the vehicle keeps its heading.
   */
  Task goTo(float north, float east, float up, const std::optional<float>& heading = {})
  {
    auto goal = GoTo::Goal().set__north(north).set__east(east).set__up(up);
    goal.set_heading = heading.has_value();
    goal.heading = heading.value_or(0.f);
    return send<GoTo>(_go_to_client, goal);
  }

  Task land() { return send<Land>(_land_client, Land::Goal()); }

  Task rtl() { return send<Rtl>(_rtl_client, Rtl::Goal()); }

 private:
  static rclcpp::ExecutorOptions executorOptions(const rclcpp::Context::SharedPtr& context)
  {
    rclcpp::ExecutorOptions options;
    options.context = context;
    return options;
  }

  template <typename ActionT>
  using ClientPtr = typename rclcpp_action::Client<ActionT>::SharedPtr;

  template <typename ActionT>
  Task send(const ClientPtr<ActionT>& client, const typename ActionT::Goal& goal)
  {
    using GoalHandlePtr = typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr;
    Task task;
    task._client = client;
    task._context = _context;
    const auto state = task._state;
    if (!client->wait_for_action_server(std::chrono::seconds(5))) {
      state->end(Reason::NO_CONNECTION, "The server is not running");
      return task;
    }

    typename rclcpp_action::Client<ActionT>::SendGoalOptions options;
    options.goal_response_callback = [state, client = client.get()](GoalHandlePtr goal_handle) {
      state->last_update = std::chrono::steady_clock::now();
      if (!goal_handle) {
        state->end(Reason::NOT_ACTIVE,
                   "The mode 'ROS 2 SDK' is not active in PX4. "
                   "If it is listed twice, select another mode first");
      } else if (state->has_ended) {
        client->async_cancel_goal(goal_handle);  // The application already knows that it failed
      }
    };
    options.feedback_callback = [state](const GoalHandlePtr&, const auto& feedback) {
      state->distance_remaining = feedback->distance_remaining;
      state->last_update = std::chrono::steady_clock::now();
    };
    options.result_callback = [state](const auto& result) {
      state->end(result.result->reason, result.result->message);
    };
    const auto goal_handle = client->async_send_goal(goal, options);
    task._cancel = [client = client.get(), goal_handle] {
      const bool has_answer =
          goal_handle.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
      if (has_answer && goal_handle.get()) {
        try {
          client->async_cancel_goal(goal_handle.get());
        } catch (const rclcpp_action::exceptions::UnknownGoalHandleError&) {
          return;  // It has already ended
        }
      }
    };
    // Otherwise the next call could overtake it, or the application could exit before it is sent
    if (goal_handle.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      state->end(Reason::NO_CONNECTION, "The server does not respond");
      task.cancel();  // The answer may have come just now
    }
    return task;
  }

  rclcpp::Context::SharedPtr _context;
  rclcpp::CallbackGroup::SharedPtr _group;
  ClientPtr<Takeoff> _takeoff_client;
  ClientPtr<GoTo> _go_to_client;
  ClientPtr<Land> _land_client;
  ClientPtr<Rtl> _rtl_client;
  rclcpp::executors::SingleThreadedExecutor _executor;
  std::promise<void> _stop;
  std::thread _thread;
};

}  // namespace px4_ros2_sdk
