/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include <px4_ros2/components/node_with_mode.hpp>

#include "server.hpp"

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<px4_ros2::NodeWithModeExecutor<ServerExecutor, GoToMode>>(
        "px4_sdk_server"));
  } catch (const px4_ros2::Exception& exception) {
    RCLCPP_FATAL(rclcpp::get_logger("px4_sdk_server"), "%s", exception.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
