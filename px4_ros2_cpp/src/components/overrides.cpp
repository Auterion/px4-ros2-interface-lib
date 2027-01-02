/****************************************************************************
 * Copyright (c) 2023 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include "px4_ros2/components/overrides.hpp"

#include <cassert>

#include "px4_ros2/utils/clock.hpp"
#include "px4_ros2/utils/message_version.hpp"

namespace px4_ros2 {

ConfigOverrides::ConfigOverrides(rclcpp::Node& node, const std::string& topic_namespace_prefix)
    : _node(node)
{
  _config_overrides_pub = _node.create_publisher<px4_msgs::msg::ConfigOverrides>(
      topic_namespace_prefix + "fmu/in/config_overrides_request" +
          px4_ros2::getMessageNameVersion<px4_msgs::msg::ConfigOverrides>(),
      1);

  // Handle confirmations from PX4
  _config_overrides_confirm_sub = SharedSubscription<px4_msgs::msg::ConfigOverrides>::create(
      _node,
      topic_namespace_prefix + "fmu/out/config_overrides_confirm" +
          px4_ros2::getMessageNameVersion<px4_msgs::msg::ConfigOverrides>(),
      [this](const px4_msgs::msg::ConfigOverrides::UniquePtr& msg) {
        // Compare the whole struct without the timestamp field (which comes first)
        const auto offset_after_timestamp = offsetof(px4_msgs::msg::ConfigOverrides, timestamp) +
                                            sizeof(px4_msgs::msg::ConfigOverrides::timestamp);
        if (memcmp(reinterpret_cast<uint8_t*>(&_current_overrides) + offset_after_timestamp,
                   reinterpret_cast<uint8_t*>(msg.get()) + offset_after_timestamp,
                   sizeof(px4_msgs::msg::ConfigOverrides) - offset_after_timestamp) == 0) {
          _confirm_timer = nullptr;
        }
      });
}

void ConfigOverrides::controlAutoDisarm(bool enabled)
{
  _current_overrides.disable_auto_disarm = !enabled;
  update();
}

void ConfigOverrides::deferFailsafes(bool enabled, int timeout_s)
{
  _current_overrides.defer_failsafes = enabled;
  _current_overrides.defer_failsafes_timeout_s = timeout_s;
  update();
}

void ConfigOverrides::controlAutoSetHome(bool enabled)
{
  _current_overrides.disable_auto_set_home = !enabled;
  update();
}

void ConfigOverrides::update()
{
  if (_is_setup) {
    _current_overrides.timestamp = 0;  // Let PX4 set the timestamp
    _config_overrides_pub->publish(_current_overrides);

    // Start/reset confirmation timer: in case we do not get a confirmation until the timeout, it
    // will resend the topic
    _confirm_timer = rclcpp::create_timer(
        &_node, simOrSteadyClock(_node), rclcpp::Duration::from_seconds(0.1), [this]() {
          RCLCPP_WARN_ONCE(
              _node.get_logger(),
              "Config overrides confirmation timed out. Resending request (only printed once)");
          update();
        });

  } else {
    _require_update_after_setup = true;
  }
}

void ConfigOverrides::setup(uint8_t type, uint8_t id)
{
  assert(!_is_setup);
  _current_overrides.source_type = type;
  _current_overrides.source_id = id;
  _is_setup = true;

  if (_require_update_after_setup) {
    update();
    _require_update_after_setup = false;
  }
}
}  // namespace px4_ros2
