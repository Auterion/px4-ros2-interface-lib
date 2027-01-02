/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#pragma once
#include <gtest/gtest.h>
#include <rcutils/time.h>

#include <chrono>
#include <mutex>
#include <rclcpp/rclcpp.hpp>

/**
 * Change the system time by some seconds, but only for the clock of this node
 */
template <int kSeconds>
void changeSystemTime(rclcpp::Node& node)
{
  node.get_clock()->get_clock_handle()->get_now = [](void* /*data*/, rcl_time_point_value_t* now) {
    const rcl_ret_t ret = rcutils_system_time_now(now);
    if (ret == RCL_RET_OK) {
      *now += RCUTILS_S_TO_NS(kSeconds);
    }
    return ret;
  };
}

inline void setSimTime(rclcpp::Node& node, std::chrono::nanoseconds time)
{
  const auto clock = node.get_clock();
  const std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
  ASSERT_EQ(rcl_set_ros_time_override(clock->get_clock_handle(), time.count()), RCL_RET_OK);
}
