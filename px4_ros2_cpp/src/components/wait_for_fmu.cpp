/****************************************************************************
 * Copyright (c) 2023 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include <algorithm>
#include <chrono>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_ros2/components/wait_for_fmu.hpp>
#include <px4_ros2/utils/message_version.hpp>

namespace px4_ros2 {

bool waitForFMU(rclcpp::Node& node, const rclcpp::Duration& discovery_timeout,
                const rclcpp::Duration& heartbeat_timeout,
                const std::string& topic_namespace_prefix)
{
  RCLCPP_DEBUG(node.get_logger(), "Waiting for FMU...");
  const std::string topic = topic_namespace_prefix + "fmu/out/vehicle_status" +
                            px4_ros2::getMessageNameVersion<px4_msgs::msg::VehicleStatus>();
  rclcpp::SubscriptionOptions subscription_options;
  subscription_options.callback_group =
      node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  const rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub =
      node.create_subscription<px4_msgs::msg::VehicleStatus>(
          topic, rclcpp::QoS(1).best_effort(), [](px4_msgs::msg::VehicleStatus::UniquePtr msg) {},
          subscription_options);

  // Wait directly on the subscription with a single steady-clock deadline so a stale
  // publisher entry retained by a persistent MicroXRCEAgent cannot cut the wait short.
  // RCL_STEADY_TIME: DDS matching and heartbeats are wall time, independent of /clock.
  rclcpp::WaitSet wait_set;
  wait_set.add_subscription(vehicle_status_sub);

  bool got_message = false;
  const auto total_timeout = std::max(discovery_timeout, heartbeat_timeout);
  const auto start_time = rclcpp::Clock(RCL_STEADY_TIME).now();

  while (!got_message) {
    const auto now = rclcpp::Clock(RCL_STEADY_TIME).now();

    if (now >= start_time + total_timeout) {
      break;
    }

    const auto wait_ret = wait_set.wait(
        (total_timeout - (now - start_time)).to_chrono<std::chrono::microseconds>());

    if (wait_ret.kind() == rclcpp::WaitResultKind::Ready) {
      px4_msgs::msg::VehicleStatus msg;
      rclcpp::MessageInfo info;

      if (vehicle_status_sub->take(msg, info)) {
        got_message = true;

      } else {
        RCLCPP_DEBUG(node.get_logger(), "no VehicleStatus message received");
      }

    } else {
      const size_t publisher_count = node.count_publishers(topic);
      if (publisher_count == 0) {
        RCLCPP_DEBUG(node.get_logger(),
                     "timeout while waiting for FMU publisher discovery (0 publishers on %s)",
                     topic.c_str());
      } else {
        RCLCPP_DEBUG(node.get_logger(),
                     "timeout while waiting for FMU heartbeat (%zu publisher(s) on %s)",
                     publisher_count, topic.c_str());
      }
    }
  }

  wait_set.remove_subscription(vehicle_status_sub);
  return got_message;
}

bool waitForFMU(rclcpp::Node& node, const rclcpp::Duration& timeout,
                const std::string& topic_namespace_prefix)
{
  return waitForFMU(node, timeout, timeout, topic_namespace_prefix);
}

}  // namespace px4_ros2
