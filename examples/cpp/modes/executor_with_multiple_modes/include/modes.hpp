/****************************************************************************
 * Copyright (c) 2023 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once

#include <Eigen/Core>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/control/setpoint_types/experimental/rates.hpp>
#include <px4_ros2/control/setpoint_types/experimental/trajectory.hpp>
#include <rclcpp/rclcpp.hpp>

static const std::string kNameFirst = "Auto-Executor-Start";
static const std::string kNameSecond = "Auto-Executor-Segment";
static const std::string kNameThird = "Auto-Executor-End";

class FlightModeTestStart : public px4_ros2::ModeBase {
 public:
  explicit FlightModeTestStart(rclcpp::Node& node) : ModeBase(node, kNameFirst)
  {
    _trajectory_setpoint = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);
  }

  ~FlightModeTestStart() override = default;

  void onActivate() override { _elapsed_s = 0.f; }

  void updateSetpoint(float dt_s) override
  {
    if (_elapsed_s > 5.f) {
      completed(px4_ros2::Result::Success);
      return;
    }

    const Eigen::Vector3f velocity{10.f, _elapsed_s * 2.f, -2.f};
    _trajectory_setpoint->update(velocity);
    _elapsed_s += dt_s;
  }

 private:
  float _elapsed_s{0.f};
  std::shared_ptr<px4_ros2::TrajectorySetpointType> _trajectory_setpoint;
};

class FlightModeTestSegment : public px4_ros2::ModeBase {
 public:
  explicit FlightModeTestSegment(rclcpp::Node& node) : ModeBase(node, kNameSecond)
  {
    _rates_setpoint = std::make_shared<px4_ros2::RatesSetpointType>(*this);
  }

  ~FlightModeTestSegment() override = default;

  void onActivate() override { _elapsed_s = 0.f; }

  void updateSetpoint(float dt_s) override
  {
    if (_elapsed_s > 0.5f) {
      completed(px4_ros2::Result::Success);
      return;
    }

    const Eigen::Vector3f rate{10.f, 0.f, 0.f};
    const Eigen::Vector3f thrust{0.f, 0.f, -0.5f};
    _rates_setpoint->update(rate, thrust);
    _elapsed_s += dt_s;
  }

 private:
  float _elapsed_s{0.f};
  std::shared_ptr<px4_ros2::RatesSetpointType> _rates_setpoint;
};

class FlightModeTestEnd : public px4_ros2::ModeBase {
 public:
  explicit FlightModeTestEnd(rclcpp::Node& node) : ModeBase(node, kNameThird)
  {
    _trajectory_setpoint = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);
  }

  ~FlightModeTestEnd() override = default;

  void onActivate() override { _elapsed_s = 0.f; }

  void updateSetpoint(float dt_s) override
  {
    if (_elapsed_s > 10.f) {
      completed(px4_ros2::Result::Success);
      return;
    }

    const int elapsed_s = static_cast<int>(_elapsed_s);
    const Eigen::Vector3f velocity{-10.f, (elapsed_s % 3 - 1) * 2.f, 0.f};
    _trajectory_setpoint->update(velocity);
    _elapsed_s += dt_s;
  }

 private:
  float _elapsed_s{0.f};
  std::shared_ptr<px4_ros2::TrajectorySetpointType> _trajectory_setpoint;
};
