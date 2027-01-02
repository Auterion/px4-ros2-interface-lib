/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <rclcpp/rclcpp.hpp>

namespace px4_ros2 {

namespace detail {

struct ClockSample {
  rclcpp::Clock::SharedPtr clock;
  rclcpp::Time time{};
  uint32_t epoch{0};

  bool follows(const ClockSample& start) const
  {
    return clock == start.clock && epoch == start.epoch && time >= start.time;
  }

  bool recent(const ClockSample& stamp, const rclcpp::Duration& max_age) const
  {
    return follows(stamp) && time - stamp.time < max_age;
  }

  // Start a new interval when the simulator resets or the clock changes.
  bool intervalPassed(ClockSample& start, const rclcpp::Duration& interval) const
  {
    if (!follows(start)) {
      start = *this;
    }
    return time - start.time > interval;
  }
};

inline rclcpp::Clock::SharedPtr steadyClock()
{
  static const auto kClock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  return kClock;
}

// Share one jump callback among a mode and the objects that use its context.
// A sample from before a rewind must stay stale even when /clock catches up.
class ControlClock {
 public:
  explicit ControlClock(rclcpp::Node& node) : _node_clock(node.get_clock())
  {
    if (_node_clock->get_clock_type() == RCL_ROS_TIME) {
      rcl_jump_threshold_t threshold{};
      threshold.on_clock_change = true;
      threshold.min_backward.nanoseconds = -1;
      _jump = _node_clock->create_jump_callback(
          [clock = _node_clock, state = _state] {
            const std::lock_guard<std::mutex> lock(state->mutex);
            state->before_jump = read(clock, state->epoch);
          },
          [state = _state](const rcl_time_jump_t&) {
            const std::lock_guard<std::mutex> lock(state->mutex);
            ++state->epoch;
            state->before_jump.reset();
          },
          threshold);
    }
  }

  ClockSample sample() const
  {
    // TimeSource already holds the ROS clock mutex in a jump callback. Readers, including
    // other jump callbacks, see the last sample until the clock has switched.
    const std::lock_guard<std::mutex> lock(_state->mutex);
    if (const auto& snapshot = _state->before_jump; snapshot.has_value()) {
      return *snapshot;
    }
    return read(_node_clock, _state->epoch);
  }

 private:
  static ClockSample read(const rclcpp::Clock::SharedPtr& node_clock, uint32_t epoch)
  {
    if (node_clock->get_clock_type() == RCL_ROS_TIME && node_clock->ros_time_is_active()) {
      return {node_clock, node_clock->now(), epoch};
    }
    const auto clock = steadyClock();
    return {clock, clock->now(), epoch};
  }

  struct State {
    std::mutex mutex;
    uint32_t epoch{0};
    std::optional<ClockSample> before_jump;
  };

  rclcpp::Clock::SharedPtr _node_clock;
  std::shared_ptr<State> _state{std::make_shared<State>()};
  rclcpp::JumpHandler::SharedPtr _jump;
};

}  // namespace detail

// Choose the clock when starting a hold or a configuration timeout. The parameter
// can be set before the node has processed the event that enables its ROS clock.
inline rclcpp::Clock::SharedPtr simOrSteadyClock(rclcpp::Node& node)
{
  return node.get_parameter("use_sim_time").as_bool() ? node.get_clock() : detail::steadyClock();
}

}  // namespace px4_ros2
