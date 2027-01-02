/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include <gtest/gtest.h>

#include <functional>
#include <optional>
#include <px4_ros2/components/mode_executor.hpp>
#include <px4_ros2/control/setpoint_types/multicopter/goto.hpp>

#include "fake_autopilot.hpp"
#include "fake_registration.hpp"
#include "utils/wait_for.hpp"

using px4_ros2::ModeBase;
using px4_ros2::ModeExecutorBase;
using px4_ros2::Result;

namespace {

class OwnedMode : public ModeBase {
 public:
  explicit OwnedMode(rclcpp::Node& node)
      : ModeBase(node, Settings{"test"}),
        _goto_setpoint(std::make_shared<px4_ros2::MulticopterGotoSetpointType>(*this))
  {
    setSkipMessageCompatibilityCheck();
    setSkipSetpointCheck();
  }

 private:
  std::shared_ptr<px4_ros2::MulticopterGotoSetpointType> _goto_setpoint;
};

/**
 * Stays in charge when the vehicle disarms. All its commands are accepted.
 */
class AlwaysActiveExecutor : public ModeExecutorBase {
 public:
  explicit AlwaysActiveExecutor(OwnedMode& mode)
      : ModeExecutorBase(Settings{}.activate(Settings::Activation::ActivateAlways), mode)
  {
    setSkipMessageCompatibilityCheck();
    overrideRegistration(std::make_shared<FakeRegistration>(node()));
  }

  std::function<void()> on_activation = [] {};
  void onActivate() override { on_activation(); }
  void onDeactivate(DeactivateReason reason) override {}
  Result sendCommandSync(uint32_t command, float param1, float param2, float param3, float param4,
                         float param5, float param6, float param7) override
  {
    return Result::Success;
  }
};

}  // namespace

class ModeExecutor : public testing::Test {
 protected:
  void SetUp() override
  {
    ASSERT_TRUE(_executor.doRegister());
    _autopilot.setModeAndArm(_mode.id(), _executor.id());
    ASSERT_TRUE(waitFor(_node, [this] { return _executor.isInCharge() && _mode.isActive(); }));
  }

  std::shared_ptr<rclcpp::Node> _node{std::make_shared<rclcpp::Node>("test_node")};
  FakeAutopilot _autopilot{_node, ""};
  OwnedMode _mode{*_node};
  AlwaysActiveExecutor _executor{_mode};
  std::optional<Result> _result;
};

TEST_F(ModeExecutor, disarmEndsScheduledMode)
{
  // Also with forced: PX4 leaves the scheduled mode on a disarm
  for (const bool forced : {false, true}) {
    _autopilot.setModeAndArm(_mode.id(), _executor.id());
    ASSERT_TRUE(waitFor(_node, [this] { return _executor.isArmed() && _mode.isActive(); }));

    _result.reset();
    _executor.scheduleMode(
        ModeBase::kModeIDLand, [this](Result result) { _result = result; }, forced);
    _autopilot.setModeAndArm(ModeBase::kModeIDLand, _executor.id());
    ASSERT_TRUE(waitFor(_node, [this] { return !_mode.isActive(); }));

    _autopilot.disarm(_mode.id(), _executor.id());
    ASSERT_TRUE(waitFor(_node, [this] { return _result.has_value(); }));
    EXPECT_EQ(_result, Result::Deactivated);
    EXPECT_TRUE(_executor.isInCharge());
  }
}

TEST_F(ModeExecutor, disarmKeepsModeScheduledOnActivation)
{
  _autopilot.setModeAndArm(ModeBase::kModeIDLand);
  ASSERT_TRUE(waitFor(_node, [this] { return !_executor.isInCharge(); }));

  // One status reports both the disarm and the activation of the executor.
  _executor.on_activation = [this] {
    _executor.scheduleMode(
        ModeBase::kModeIDLand, [this](Result result) { _result = result; }, true);
  };
  _autopilot.disarm(_mode.id(), _executor.id());
  ASSERT_TRUE(waitFor(_node, [this] { return _executor.isInCharge(); }));
  EXPECT_FALSE(_result.has_value());

  _autopilot.setModeAndArm(ModeBase::kModeIDLand, _executor.id());
  ASSERT_TRUE(waitFor(_node, [this] { return _executor.isArmed(); }));
  _autopilot.sendModeCompleted();
  ASSERT_TRUE(waitFor(_node, [this] { return _result.has_value(); }));
  EXPECT_EQ(_result, Result::Success);
}

TEST_F(ModeExecutor, disarmKeepsOwnedMode)
{
  _executor.scheduleMode(_mode.id(), [this](Result result) { _result = result; });

  _autopilot.disarm(_mode.id(), _executor.id());
  ASSERT_TRUE(waitFor(_node, [this] { return !_mode.isActive(); }));
  EXPECT_FALSE(_result.has_value());

  // It is still selected and runs again when the vehicle is armed
  _autopilot.setArmed(true);
  ASSERT_TRUE(waitFor(_node, [this] { return _mode.isActive(); }));
  _autopilot.sendModeCompleted();
  ASSERT_TRUE(waitFor(_node, [this] { return _result.has_value(); }));
  EXPECT_EQ(_result, Result::Success);
}

TEST_F(ModeExecutor, armIgnoresOldStatus)
{
  _autopilot.setArmed(false);
  ASSERT_TRUE(waitFor(_node, [this] { return !_executor.isArmed(); }));

  // More than one status can be from before the arming: arm() might be called while one is
  // processed, and the next one arrives while the command is repeated
  _executor.arm([this](Result result) { _result = result; });
  int num_sent = 0;
  const auto timer = _node->create_wall_timer(50ms, [this, &num_sent] {
    _autopilot.setArmed(false);
    ++num_sent;
  });
  ASSERT_TRUE(waitFor(_node, [&num_sent] { return num_sent == 4; }));
  EXPECT_FALSE(_result.has_value());

  timer->cancel();
  _autopilot.setArmed(true);
  ASSERT_TRUE(waitFor(_node, [this] { return _result.has_value(); }));
  EXPECT_EQ(_result, Result::Success);
}

TEST_F(ModeExecutor, armEndsIfVehicleDisarmsAtOnce)
{
  _autopilot.setArmed(false);
  ASSERT_TRUE(waitFor(_node, [this] { return !_executor.isArmed(); }));

  int num_calls = 0;
  const auto timer = _node->create_wall_timer(200ms, [this] { _autopilot.setArmed(false); });
  _executor.arm([this, &num_calls](Result result) {
    _result = result;
    ++num_calls;
  });
  ASSERT_TRUE(waitFor(_node, [this] { return _result.has_value(); }));
  EXPECT_EQ(_result, Result::Deactivated);

  // Later the pilot arms, that has nothing to do with it
  timer->cancel();
  _autopilot.setArmed(true);
  ASSERT_TRUE(waitFor(_node, [this] { return _executor.isArmed(); }));
  EXPECT_EQ(num_calls, 1);
}

TEST_F(ModeExecutor, armTimesOutAfterStatusGap)
{
  _autopilot.setArmed(false);
  ASSERT_TRUE(waitFor(_node, [this] { return !_executor.isArmed(); }));

  // No status arrives until the pilot arms after the deadline.
  _executor.arm([this](Result result) { _result = result; });
  const auto timer = _node->create_wall_timer(1200ms, [this] { _autopilot.setArmed(true); });
  ASSERT_TRUE(waitFor(_node, [this] { return _result.has_value(); }));
  EXPECT_TRUE(_executor.isArmed());
  EXPECT_EQ(_result, Result::Timeout);
}
