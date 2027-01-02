/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/
#pragma once

#include <Eigen/Core>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_ros2/common/exception.hpp>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/components/mode_executor.hpp>
#include <px4_ros2/control/setpoint_types/multicopter/goto.hpp>
#include <px4_ros2/odometry/local_position.hpp>
#include <px4_ros2/utils/geometry.hpp>
#include <px4_ros2/vehicle_state/home_position.hpp>
#include <px4_ros2/vehicle_state/land_detected.hpp>
#include <px4_ros2/vehicle_state/vehicle_status.hpp>
#include <px4_ros2_sdk_interfaces/action/go_to.hpp>
#include <px4_ros2_sdk_interfaces/action/land.hpp>
#include <px4_ros2_sdk_interfaces/action/rtl.hpp>
#include <px4_ros2_sdk_interfaces/action/takeoff.hpp>
#include <px4_ros2_sdk_interfaces/msg/reason.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <string>
#include <utility>

using namespace std::chrono_literals;  // NOLINT
using namespace px4_ros2::literals;    // NOLINT

static const std::string kName = "ROS 2 SDK";

/**
 * Flies to a target and holds it. Without a target it stops and holds the position.
 */
class GoToMode : public px4_ros2::ModeBase {
 public:
  using CompletedCallback = px4_ros2::ModeExecutorBase::CompletedCallback;

  explicit GoToMode(rclcpp::Node& node)
      : ModeBase(node, kName),
        _goto_setpoint(std::make_shared<px4_ros2::MulticopterGotoSetpointType>(*this)),
        _local_position(std::make_shared<px4_ros2::OdometryLocalPosition>(*this))
  {
  }

  void setTarget(const Eigen::Vector3f& position_ned_m, float heading_rad,
                 const CompletedCallback& on_reached)
  {
    _target_ned_m = position_ned_m;
    _heading_rad = heading_rad;
    _on_reached = on_reached;
    _is_stopping = false;
  }

  void stop()
  {
    _on_reached = nullptr;
    _is_stopping = true;
  }

  void updateSetpoint(float dt_s) override
  {
    const Eigen::Vector3f position_ned_m = position();
    if (!position_ned_m.allFinite()) {
      return;
    }
    if (_is_stopping) {
      // Follow the vehicle until it is slow. It would fly back to a fixed position.
      _target_ned_m = position_ned_m;
      _heading_rad = _local_position->heading();
      _is_stopping = !isSlow();
    }
    _goto_setpoint->update(_target_ned_m, _heading_rad);

    const float heading_error_rad = px4_ros2::wrapPi(_heading_rad - _local_position->heading());
    if (_on_reached && (_target_ned_m - position_ned_m).norm() < 0.5f && isSlow() &&
        fabsf(heading_error_rad) < 7.0_deg) {
      std::exchange(_on_reached, nullptr)(px4_ros2::Result::Success);
    }
  }

  /**
   * @return NED [m], NAN if it is not valid
   */
  Eigen::Vector3f position() const
  {
    if (!_local_position->positionXYValid() || !_local_position->positionZValid()) {
      return Eigen::Vector3f::Constant(NAN);
    }
    return _local_position->positionNed();
  }

  const px4_ros2::OdometryLocalPosition& localPosition() const { return *_local_position; }

 private:
  bool isSlow() const { return _local_position->velocityNed().norm() < 0.3f; }

  std::shared_ptr<px4_ros2::MulticopterGotoSetpointType> _goto_setpoint;
  std::shared_ptr<px4_ros2::OdometryLocalPosition> _local_position;

  Eigen::Vector3f _target_ned_m{Eigen::Vector3f::Zero()};
  float _heading_rad{0.f};
  CompletedCallback _on_reached;
  bool _is_stopping{true};
};

/**
 * Runs the goals of all actions, one at a time. GoToMode flies go_to and holds the position between
 * the goals. Takeoff, land and rtl are the PX4 modes.
 */
class ServerExecutor : public px4_ros2::ModeExecutorBase {
 public:
  using GoTo = px4_ros2_sdk_interfaces::action::GoTo;
  using Land = px4_ros2_sdk_interfaces::action::Land;
  using Rtl = px4_ros2_sdk_interfaces::action::Rtl;
  using Takeoff = px4_ros2_sdk_interfaces::action::Takeoff;
  using Reason = px4_ros2_sdk_interfaces::msg::Reason;

  explicit ServerExecutor(GoToMode& owned_mode)
      // A takeoff goal comes while the vehicle is disarmed
      : ModeExecutorBase(Settings{}.activate(Settings::Activation::ActivateAlways), owned_mode),
        _node(owned_mode.node()),
        _mode(owned_mode),
        _home_position(std::make_shared<px4_ros2::HomePosition>(owned_mode)),
        _land_detected(std::make_shared<px4_ros2::LandDetected>(owned_mode)),
        _vehicle_status(std::make_shared<px4_ros2::VehicleStatus>(owned_mode))
  {
    _update_timer = _node.create_wall_timer(200ms, [this] { update(); });
  }

  void onActivate() override
  {
    if (std::exchange(_can_pilot_select, false)) {  // See checkPilot()
      _needs_pilot = false;
    }
  }

  void onDeactivate(DeactivateReason reason) override
  {
    _is_own_landing = false;
    if (reason == DeactivateReason::FailsafeActivated) {
      _needs_pilot = true;
      end(Reason::FAILSAFE, "A failsafe took over");
    } else {
      end(Reason::PILOT, "The pilot switched the mode");
    }
  }

 private:
  /**
   * A goal of any of the actions
   */
  struct Goal {
    std::function<bool()> is_canceling;
    std::function<void(float distance_remaining)> publish_feedback;
    std::function<void(uint8_t reason, const std::string& message)> finish;
  };
  using GoalPtr = std::shared_ptr<Goal>;

  template <typename ActionT>
  typename rclcpp_action::Server<ActionT>::SharedPtr createServer(
      const std::string& name,
      void (ServerExecutor::*run)(const GoalPtr&, const typename ActionT::Goal&))
  {
    return rclcpp_action::create_server<ActionT>(
        &_node, name,
        [this, name](const auto&, const auto&) {
          if (!isInCharge()) {
            RCLCPP_WARN(_node.get_logger(), "Rejecting %s, the mode '%s' is not active",
                        name.c_str(), kName.c_str());
            return rclcpp_action::GoalResponse::REJECT;
          }
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        // The goal only changes to canceling after this callback, so update() handles it
        [](const auto&) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this, run](const auto& goal_handle) {
          const auto goal = std::make_shared<Goal>();
          goal->is_canceling = [goal_handle] { return goal_handle->is_canceling(); };
          goal->publish_feedback = [goal_handle](float distance_remaining) {
            const auto feedback = std::make_shared<typename ActionT::Feedback>();
            feedback->distance_remaining = distance_remaining;
            goal_handle->publish_feedback(feedback);
          };
          goal->finish = [goal_handle](uint8_t reason, const std::string& message) {
            const auto result = std::make_shared<typename ActionT::Result>();
            result->reason = reason;
            result->message = message;
            if (reason == Reason::SUCCESS) {
              goal_handle->succeed(result);
            } else if (goal_handle->is_canceling()) {
              goal_handle->canceled(result);
            } else {
              goal_handle->abort(result);
            }
          };
          (this->*run)(goal, *goal_handle->get_goal());
        });
  }

  void runTakeoff(const GoalPtr& goal, const Takeoff::Goal& request)
  {
    if (hasStoodStill()) {
      goal->finish(Reason::NO_CONNECTION, "The server did not answer in time");
      return;
    }
    if (!std::isfinite(request.height) || request.height <= 0.f) {
      goal->finish(Reason::REFUSED, "The height has to be positive");
      return;
    }
    // Without a global position, PX4 would fly to the origin of the local frame during the takeoff
    // (https://github.com/PX4/PX4-Autopilot/issues/21524)
    Eigen::Vector3f target_ned_m = _mode.position();
    if (!target_ned_m.allFinite() || !_mode.localPosition().last().xy_global ||
        !_mode.localPosition().last().z_global) {
      goal->finish(Reason::REFUSED, "Takeoff needs a global position");
      return;
    }
    if (_is_arming) {  // arm() must not be called again before it is done
      goal->finish(Reason::REFUSED, "Another takeoff is already arming");
      return;
    }
    target_ned_m.z() -= request.height;
    const float altitude_amsl_m = _mode.localPosition().last().ref_alt - target_ned_m.z();
    start(goal, target_ned_m);
    // PX4 is done a bit below the height
    const auto on_takeoff_done = whenDone(
        "take off", [this, target_ned_m] { flyTo(target_ned_m, _mode.localPosition().heading()); });
    const auto on_armed = whenDone("arm", [this, on_takeoff_done, altitude_amsl_m] {
      if (!isInCharge() || hasStoodStill()) {
        end(Reason::NO_CONNECTION, "The server lost contact while arming");
        return;
      }
      takeoff(on_takeoff_done, altitude_amsl_m);
    });
    // An application that has given up cancels the goal as soon as it is accepted. So wait a moment
    // before the motors start, update() calls this.
    _start_takeoff = [this, on_armed] {
      _is_arming = true;
      arm([this, on_armed](px4_ros2::Result result) {
        _is_arming = false;
        if (!_goal) {
          disarmBeforeTakeoff();  // The goal ended in the meantime
        } else if (!_goal->is_canceling()) {
          on_armed(result);
        }
      });
    };
  }

  void runGoTo(const GoalPtr& goal, const GoTo::Goal& request)
  {
    if (hasStoodStill()) {
      goal->finish(Reason::NO_CONNECTION, "The server did not answer in time");
      return;
    }
    const Eigen::Vector3f from_home_ned_m{request.north, request.east, -request.up};
    if (request.up <= 0.f) {  // It is not set, or it has the wrong sign
      goal->finish(Reason::REFUSED, "The height has to be positive");
      return;
    }
    if (isOnGround()) {
      goal->finish(Reason::REFUSED, "The vehicle has not taken off");
      return;
    }
    if (!from_home_ned_m.allFinite() || !std::isfinite(request.heading)) {
      goal->finish(Reason::REFUSED, "The position and the heading have to be finite");
      return;
    }
    if (from_home_ned_m.norm() > 100e3f) {  // Not in meters from home, for example UTM coordinates
      goal->finish(Reason::REFUSED, "The position is more than 100 km from home");
      return;
    }
    const Eigen::Vector3f target_ned_m = homePosition() + from_home_ned_m;
    if (!target_ned_m.allFinite() || !_mode.position().allFinite()) {
      goal->finish(Reason::REFUSED, "PX4 has no valid position or home position");
      return;
    }
    start(goal, target_ned_m);
    const float heading_rad = std::remainder(request.heading, 2. * M_PI);
    flyTo(target_ned_m, request.set_heading ? heading_rad : _mode.localPosition().heading());
  }

  void runLand(const GoalPtr& goal, const Land::Goal&)
  {
    Eigen::Vector3f target_ned_m = _mode.position();
    target_ned_m.z() = homePosition().z();
    start(goal, target_ned_m);
    scheduleLanding(px4_ros2::ModeBase::kModeIDLand, whenDone("land", [this] { onLanded(); }));
  }

  void runRtl(const GoalPtr& goal, const Rtl::Goal&)
  {
    start(goal, homePosition());
    scheduleLanding(px4_ros2::ModeBase::kModeIDRtl, whenDone("return", [this] { onLanded(); }));
  }

  void onLanded()
  {
    _landed_time = _node.now();
    _is_own_landing = true;
  }

  /**
   * Schedule Land or Return. If the vehicle has not taken off yet, it is disarmed: Return would
   * stay just above the ground (https://github.com/PX4/PX4-Autopilot/issues/30476), and after Land
   * the motors would run for 10 s more.
   */
  void scheduleLanding(px4_ros2::ModeBase::ModeID mode_id, const CompletedCallback& on_completed)
  {
    if (disarmBeforeTakeoff()) {
      on_completed(px4_ros2::Result::Success);
    } else {
      scheduleMode(mode_id, on_completed);
    }
  }

  /**
   * Disarm the vehicle if it has not taken off since it was armed
   * @return true if PX4 has disarmed it
   */
  bool disarmBeforeTakeoff()
  {
    // The land detector could be wrong for a moment in flight. PX4 also refuses it in the air.
    // Not with disarm(), it must not be called again before PX4 reports the disarm.
    const bool is_before_takeoff =
        isArmed() && _vehicle_status->lastValid(1s) && _vehicle_status->last().takeoff_time == 0;
    if (!is_before_takeoff ||
        sendCommandSync(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.f) !=
            px4_ros2::Result::Success) {
      return false;
    }
    _is_own_landing = true;
    return true;
  }

  void flyTo(const Eigen::Vector3f& position_ned_m, float heading_rad)
  {
    const auto on_done = whenDone("fly there", [this] { end(Reason::SUCCESS, "Success"); });
    _mode.setTarget(position_ned_m, heading_rad, on_done);
    scheduleMode(_mode.id(), on_done);
  }

  void update()
  {
    const auto now = std::chrono::steady_clock::now();
    if (now - _last_update_time > kMaxUpdateGap) {
      _last_stop_time = now;
    }
    _last_update_time = now;
    checkOtherServers();
    if (!_takeoff_server) {
      return;
    }
    if (_vehicle_status->lastValid(1s)) {
      checkPilot(_vehicle_status->last());
    }
    if (!_goal) {
      return;
    }
    if (_goal->is_canceling()) {
      // On the ground, or after a takeoff that is still low
      const bool is_low = isOnGround() || _ground_down_m - _mode.position().z() < 1.f;
      if (_is_arming || (is_low && disarmBeforeTakeoff())) {
        return;  // It ends when the vehicle is disarmed, so that a new takeoff can arm it again
      }
      end(Reason::CANCELED, "Canceled");
      // Hold the position, or land close to the ground
      scheduleMode(is_low ? px4_ros2::ModeBase::kModeIDLand : _mode.id(),
                   [this, is_low](px4_ros2::Result result) {
                     _is_own_landing |= is_low && result == px4_ros2::Result::Success;
                   });
    } else if (_start_takeoff) {
      if (_needs_pilot) {
        end(Reason::PILOT,
            "The pilot or PX4 has landed or disarmed the vehicle. Select another mode and then '" +
                kName + "' again");
      } else if (!isInCharge() || hasStoodStill()) {
        end(Reason::NO_CONNECTION, "The server did not answer in time");
      } else if (now - _start_time_of_goal > 200ms) {
        _is_own_landing = false;
        std::exchange(_start_takeoff, nullptr)();
      }
    } else if (_landed_time && (!isArmed() || _node.now() - *_landed_time > 10s)) {
      // Not before PX4 disarms, as that would stop the next takeoff. waitUntilDisarmed() would wait
      // forever if the automatic disarm is off, then the pilot has to do it.
      _is_own_landing &= !isArmed();
      end(Reason::SUCCESS, isArmed() ? "Landed, the motors still run" : "Success");
    } else if (_refused_time) {
      if (_node.now() - *_refused_time > 400ms) {
        end(Reason::REFUSED, "PX4 refused to " + _refused_request);
      }
    } else if (!isArmed() && !_is_arming) {
      _needs_pilot = true;
      end(Reason::DISARMED, "The vehicle was disarmed");
    } else {
      _goal->publish_feedback((_target_ned_m - _mode.position()).norm());
    }
  }

  /**
   * If the computer was suspended or the process was stopped, goals have waited in the meantime.
   * The applications have given up on them, or have even ended, so a takeoff or go_to must not fly
   * anymore. An old land or rtl does: if the application has ended, nobody else brings the vehicle
   * down. The watchdog of the library does not end the process then: it looks every 4 s, and one
   * request of PX4 from before the stop is enough for it.
   */
  bool hasStoodStill() const
  {
    const auto now = std::chrono::steady_clock::now();
    return now - _last_update_time > kMaxUpdateGap || now - _last_stop_time < 1s;
  }

  /**
   * If the pilot or a failsafe has landed the vehicle, somebody might walk up to it. So after a
   * disarm that the server did not cause, no application may start the motors until the pilot has
   * selected this mode again, or has armed the vehicle.
   *
   * PX4 goes back to this mode by itself, within 0.2 s after the disarm
   * (https://github.com/PX4/PX4-Autopilot/pull/25453). So an activation is only the pilot's if PX4
   * has been disarmed in another mode for longer than that. The timestamps are from PX4, as
   * messages can be late or get lost.
   */
  void checkPilot(const px4_msgs::msg::VehicleStatus& status)
  {
    const bool was_armed = std::exchange(_was_armed, _vehicle_status->armed());
    if (_was_armed) {
      // The server does not arm if it needs the pilot, so the pilot did
      const bool is_flying = _land_detected->lastValid(3s) && !_land_detected->landed();
      if (!was_armed || (is_flying && !status.failsafe)) {
        _needs_pilot = false;
      }
      _can_pilot_select = false;
      _other_mode_start_us = 0;
      return;
    }
    const bool is_own_landing = std::exchange(_is_own_landing, false);
    if (was_armed && !is_own_landing) {
      _needs_pilot = true;
    }
    if (status.executor_in_charge != id()) {
      if (_other_mode_start_us == 0) {
        _other_mode_start_us = status.timestamp;
      } else if (status.timestamp - _other_mode_start_us > 400'000) {
        _can_pilot_select = true;
      }
    } else if (!_goal) {
      // PX4 accepts a takeoff command that comes just after a disarm, and stays in the Takeoff
      // mode. Then it would fly when the pilot arms the vehicle by hand.
      if (status.nav_state != _mode.id()) {
        scheduleMode(_mode.id(), [](px4_ros2::Result) {}, true);
      }
    }
  }

  /**
   * Two servers would both get each goal. One rejects the takeoff, so the application is told that
   * it failed, and the other one flies it. So a new server looks for others before it offers the
   * actions. DDS repeats its announcement every 3 s, so it can take that long to find them. If two
   * servers find each other later, the one that is not in charge ends.
   */
  void checkOtherServers()
  {
    const auto now = std::chrono::steady_clock::now();
    const size_t num_own = _takeoff_server ? 1 : 0;
    if (_node.count_publishers("takeoff/_action/feedback") <= num_own) {
      _last_time_alone = now;
    } else if (!_takeoff_server || (!isInCharge() && now - _last_time_alone > 5s)) {
      throw px4_ros2::Exception("Another server is already running");
    }
    if (!_takeoff_server && now - _start_time > 4s) {
      _takeoff_server = createServer<Takeoff>("takeoff", &ServerExecutor::runTakeoff);
      _go_to_server = createServer<GoTo>("go_to", &ServerExecutor::runGoTo);
      _land_server = createServer<Land>("land", &ServerExecutor::runLand);
      _rtl_server = createServer<Rtl>("rtl", &ServerExecutor::runRtl);
      RCLCPP_INFO(_node.get_logger(), "Ready, select the mode '%s'", kName.c_str());
    }
  }

  /**
   * @param target_ned_m for the distance in the feedback
   */
  void start(const GoalPtr& goal, const Eigen::Vector3f& target_ned_m)
  {
    end(Reason::REPLACED, "Replaced by a new goal");
    _goal = goal;
    _target_ned_m = target_ned_m;
    _ground_down_m = isOnGround() ? _mode.position().z() : NAN;
    _start_time_of_goal = std::chrono::steady_clock::now();
    _start_takeoff = nullptr;
    _landed_time.reset();
    _refused_time.reset();
  }

  /**
   * End the running goal, if there is one
   */
  void end(uint8_t reason, const std::string& message)
  {
    if (reason != Reason::SUCCESS) {
      _mode.stop();
    }
    if (_goal) {
      std::exchange(_goal, nullptr)->finish(reason, message);
    }
  }

  /**
   * @param request what PX4 is asked to do, for the message if it fails
   */
  CompletedCallback whenDone(const std::string& request, const std::function<void()>& on_success)
  {
    return [this, goal = _goal, request, on_success](px4_ros2::Result result) {
      if (goal != _goal) {
        return;  // The goal has already ended
      }
      if (result == px4_ros2::Result::Success) {
        on_success();
      } else if (result == px4_ros2::Result::Timeout) {
        end(Reason::NO_CONNECTION, "PX4 did not answer");
      } else if (result == px4_ros2::Result::Rejected && !isArmed() && request != "arm") {
        end(Reason::REFUSED, "The vehicle is not armed");
      } else if (result != px4_ros2::Result::Deactivated) {
        // Maybe the pilot or a failsafe has just taken over. Then onDeactivate() ends the goal.
        _refused_time = _node.now();
        _refused_request = request;
      }  // If it was deactivated, onDeactivate() or a disarm ends the goal
    };
  }

  bool isOnGround() const { return _land_detected->lastValid(3s) && _land_detected->landed(); }

  /**
   * @return NED [m], NAN if PX4 has no home position
   */
  Eigen::Vector3f homePosition() const
  {
    // PX4 only sends it when it changes, so it does not matter how old it is
    if (_home_position->lastTime().nanoseconds() == 0 || !_home_position->last().valid_lpos) {
      return Eigen::Vector3f::Constant(NAN);
    }
    return _home_position->localPosition();
  }

  /// Longer than the server waits for the answers of PX4 to its commands
  static constexpr std::chrono::seconds kMaxUpdateGap = 3s;

  rclcpp::Node& _node;
  GoToMode& _mode;
  std::shared_ptr<px4_ros2::HomePosition> _home_position;
  std::shared_ptr<px4_ros2::LandDetected> _land_detected;
  std::shared_ptr<px4_ros2::VehicleStatus> _vehicle_status;

  GoalPtr _goal;
  Eigen::Vector3f _target_ned_m{Eigen::Vector3f::Zero()};
  float _ground_down_m{NAN};  ///< If the goal has started on the ground
  std::chrono::steady_clock::time_point _start_time_of_goal;
  std::function<void()> _start_takeoff;
  std::optional<rclcpp::Time> _landed_time;
  std::optional<rclcpp::Time> _refused_time;
  std::string _refused_request;
  bool _is_arming{false};
  bool _needs_pilot{false};  ///< Before an application may start the motors
  bool _was_armed{false};
  bool _is_own_landing{false};    ///< Until PX4 reports the disarm that follows
  bool _can_pilot_select{false};  ///< The next activation is not the one of PX4 after a landing
  uint64_t _other_mode_start_us{0};
  rclcpp::TimerBase::SharedPtr _update_timer;
  const std::chrono::steady_clock::time_point _start_time{std::chrono::steady_clock::now()};
  std::chrono::steady_clock::time_point _last_time_alone{_start_time};
  std::chrono::steady_clock::time_point _last_update_time{_start_time};
  std::chrono::steady_clock::time_point _last_stop_time;

  rclcpp_action::Server<Takeoff>::SharedPtr _takeoff_server;
  rclcpp_action::Server<GoTo>::SharedPtr _go_to_server;
  rclcpp_action::Server<Land>::SharedPtr _land_server;
  rclcpp_action::Server<Rtl>::SharedPtr _rtl_server;
};
