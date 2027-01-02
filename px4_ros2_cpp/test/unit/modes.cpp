/****************************************************************************
 * Copyright (c) 2023 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#include <gtest/gtest.h>

#include <functional>
#include <optional>
#include <px4_msgs/msg/config_overrides.hpp>
#include <px4_msgs/msg/setpoint_config.hpp>
#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/components/node_with_mode.hpp>
#include <px4_ros2/control/setpoint_types/experimental/attitude.hpp>
#include <px4_ros2/control/setpoint_types/experimental/rates.hpp>
#include <px4_ros2/odometry/global_position.hpp>
#include <px4_ros2/utils/clock.hpp>
#include <px4_ros2/utils/message_version.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

#include "fake_autopilot.hpp"
#include "fake_registration.hpp"
#include "utils/system_time.hpp"
#include "utils/wait_for.hpp"

class TestMode : public px4_ros2::ModeBase {
 public:
  explicit TestMode(rclcpp::Node& node) : ModeBase(node, std::string("test"))
  {
    EXPECT_FALSE(modeRequirements().manual_control);
    EXPECT_FALSE(modeRequirements().angular_velocity);
    EXPECT_FALSE(modeRequirements().global_position);
    _manual_control_input = std::make_shared<px4_ros2::ManualControlInput>(*this);
    _rates_setpoint = std::make_shared<px4_ros2::RatesSetpointType>(*this);
    _global_position = std::make_shared<px4_ros2::OdometryGlobalPosition>(*this);
    EXPECT_TRUE(modeRequirements().manual_control);
    EXPECT_FALSE(modeRequirements()
                     .angular_velocity);  // Setpoint requirements are only set after registration
    EXPECT_TRUE(modeRequirements().global_position);

    setSkipMessageCompatibilityCheck();
    overrideRegistration(std::make_shared<FakeRegistration>(node));
    setSkipSetpointCheck();
  }

 private:
  std::shared_ptr<px4_ros2::ManualControlInput> _manual_control_input;
  std::shared_ptr<px4_ros2::RatesSetpointType> _rates_setpoint;
  std::shared_ptr<px4_ros2::OdometryGlobalPosition> _global_position;
};

TEST(modes, modeRequirements)
{
  rclcpp::Node node("test_node");
  auto mode = std::make_shared<TestMode>(node);
  EXPECT_TRUE(mode->doRegister());
  EXPECT_TRUE(mode->modeRequirements().manual_control);
  EXPECT_TRUE(mode->modeRequirements().global_position);
  // Requirements from the setpoint are not set as we do not simulate the setpoint reply
  // (setSkipSetpointCheck())

  mode->modeRequirements().clearAll();
  EXPECT_FALSE(mode->modeRequirements().manual_control);
  EXPECT_FALSE(mode->modeRequirements().global_position);
}

TEST(modes, nodeWithMode)
{
  auto node_with_mode = std::make_shared<px4_ros2::NodeWithMode<TestMode>>("test_node");
  EXPECT_TRUE(node_with_mode->getMode().modeRequirements().manual_control);

  node_with_mode->getMode().modeRequirements().clearAll();
  EXPECT_FALSE(node_with_mode->getMode().modeRequirements().manual_control);
}

namespace {

/**
 * Mode with two setpoint types. It sends rates setpoints, or attitude setpoints after
 * useAttitude(true).
 */
class SetpointTestMode : public px4_ros2::ModeBase {
 public:
  explicit SetpointTestMode(rclcpp::Node& node) : ModeBase(node, Settings{"test"})
  {
    _rates_setpoint = std::make_shared<px4_ros2::RatesSetpointType>(*this);
    _attitude_setpoint = std::make_shared<px4_ros2::AttitudeSetpointType>(*this);

    setSkipMessageCompatibilityCheck();
    overrideRegistration(std::make_shared<FakeRegistration>(node));
    setSkipSetpointCheck();
  }

  void updateSetpoint(float dt_s) override
  {
    ++_num_updates;
    _last_dt_s = dt_s;
    if (!_send_setpoints) {
      return;
    }
    if (_use_attitude) {
      _attitude_setpoint->update(Eigen::Quaternionf::Identity(), Eigen::Vector3f{0.f, 0.f, -0.5f});
    } else {
      _rates_setpoint->update(Eigen::Vector3f::Zero(), Eigen::Vector3f{0.f, 0.f, -0.5f});
    }
  }

  px4_ros2::RatesSetpointType& rates() { return *_rates_setpoint; }
  px4_ros2::AttitudeSetpointType& attitude() { return *_attitude_setpoint; }
  void setSendSetpoints(bool send_setpoints) { _send_setpoints = send_setpoints; }
  void useAttitude(bool use_attitude) { _use_attitude = use_attitude; }
  int numUpdates() const { return _num_updates; }
  float lastDt() const { return _last_dt_s; }

 private:
  std::shared_ptr<px4_ros2::RatesSetpointType> _rates_setpoint;
  std::shared_ptr<px4_ros2::AttitudeSetpointType> _attitude_setpoint;
  bool _send_setpoints{true};
  bool _use_attitude{false};
  int _num_updates{0};
  float _last_dt_s{0.f};
};

constexpr auto kTypeRates = px4_msgs::msg::SetpointConfig::TYPE_RATES;
constexpr auto kTypeAttitude = px4_msgs::msg::SetpointConfig::TYPE_ATTITUDE;

/**
 * Wait for a number of setpoint updates of the mode, sent or not
 */
bool waitForUpdates(const std::shared_ptr<rclcpp::Node>& node, const SetpointTestMode& mode,
                    int num_updates)
{
  const int end = mode.numUpdates() + num_updates;
  return waitFor(node, [&mode, end] { return mode.numUpdates() >= end; });
}

/**
 * Wait until the FMU received a setpoint configuration, then for the reply to take effect
 */
bool waitForConfig(const std::shared_ptr<rclcpp::Node>& node,
                   const SetpointConfigResponder& responder, const SetpointTestMode& mode)
{
  return waitFor(node, [&responder] { return !responder.configs.empty(); }) &&
         waitForUpdates(node, mode, 10);
}

/**
 * Check that the setpoint configurations the FMU received are all of one setpoint type and
 * timeout, and clear them
 */
void expectConfigs(SetpointConfigResponder& responder, uint16_t type, uint16_t timeout_ms)
{
  EXPECT_FALSE(responder.configs.empty());
  for (const auto& setpoint_config : responder.configs) {
    EXPECT_EQ(setpoint_config.type, type);
    EXPECT_EQ(setpoint_config.timeout_ms, timeout_ms);
  }
  responder.configs.clear();
}

px4_msgs::msg::SetpointConfig setpointConfigOnActivation(
    const std::function<void(SetpointTestMode&)>& setup)
{
  auto node = std::make_shared<rclcpp::Node>("test_node");
  FakeAutopilot fake_autopilot(node, "");
  const SetpointConfigResponder& responder = fake_autopilot.setpointConfigResponder();
  auto mode = std::make_shared<SetpointTestMode>(*node);
  setup(*mode);
  EXPECT_TRUE(mode->doRegister());

  fake_autopilot.setModeAndArm(mode->id());
  EXPECT_TRUE(waitFor(node, [&responder] { return !responder.configs.empty(); }));
  return responder.configs.empty() ? px4_msgs::msg::SetpointConfig{} : responder.configs.front();
}

}  // namespace

TEST(modes, setpointConfigReplyAfterDeactivation)
{
  // A reply to a setpoint configuration that only arrives after the mode got deactivated must not
  // keep the next activation from sending the configuration again
  auto node = std::make_shared<rclcpp::Node>("test_node");
  FakeAutopilot fake_autopilot(node, "");
  SetpointConfigResponder& responder = fake_autopilot.setpointConfigResponder();
  auto mode = std::make_shared<SetpointTestMode>(*node);
  ASSERT_TRUE(mode->doRegister());

  responder.reply = false;
  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitFor(node, [&responder] { return !responder.configs.empty(); }));
  fake_autopilot.setModeAndArm(0);
  ASSERT_TRUE(waitFor(node, [&mode] { return !mode->isActive(); }));
  responder.sendReply(mode->id(), kTypeRates);
  const auto reply_sent = std::chrono::steady_clock::now();
  waitFor(node, [reply_sent] { return std::chrono::steady_clock::now() > reply_sent + 100ms; });

  responder.configs.clear();
  responder.reply = true;
  fake_autopilot.setModeAndArm(mode->id());
  EXPECT_TRUE(waitFor(node, [&responder] { return !responder.configs.empty(); }));
}

TEST(modes, setpointConfigWithoutTimeout)
{
  // Without a setpoint timeout: a setpoint configuration is sent for a setpoint type activation and
  // with every setpoint update until the FMU replied, always with timeout 0, and completed() sends
  // none
  auto node = std::make_shared<rclcpp::Node>("test_node");
  FakeAutopilot fake_autopilot(node, "");
  SetpointConfigResponder& responder = fake_autopilot.setpointConfigResponder();
  auto mode = std::make_shared<SetpointTestMode>(*node);
  ASSERT_TRUE(mode->doRegister());

  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeRates, 0);

  // completed() with and without setpoints after it
  mode->completed(px4_ros2::Result::Success);
  ASSERT_TRUE(waitForUpdates(node, *mode, 10));
  mode->setSendSetpoints(false);
  mode->completed(px4_ros2::Result::Success);
  ASSERT_TRUE(waitForUpdates(node, *mode, 10));
  EXPECT_TRUE(responder.configs.empty());

  // Another setpoint type
  mode->setSendSetpoints(true);
  mode->useAttitude(true);
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeAttitude, 0);
  ASSERT_TRUE(waitForUpdates(node, *mode, 10));
  EXPECT_TRUE(responder.configs.empty());

  // Activated again without a reply from the FMU: resent with every setpoint update. Once the mode
  // completed it is resent until the FMU replied, also if the mode sends no setpoints anymore.
  fake_autopilot.setModeAndArm(0);
  ASSERT_TRUE(waitFor(node, [&mode] { return !mode->isActive(); }));
  responder.reply = false;
  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitFor(node, [&responder] { return responder.configs.size() >= 3; }));
  mode->setSendSetpoints(false);
  mode->completed(px4_ros2::Result::Success);
  ASSERT_TRUE(waitForUpdates(node, *mode, 5));  // Configurations still on their way
  expectConfigs(responder, kTypeAttitude, 0);
  ASSERT_TRUE(waitFor(node, [&responder] { return responder.configs.size() >= 3; }));
  expectConfigs(responder, kTypeAttitude, 0);
  responder.reply = true;
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeAttitude, 0);
  ASSERT_TRUE(waitForUpdates(node, *mode, 10));
  EXPECT_TRUE(responder.configs.empty());
}

TEST(modes, setpointTimeoutDefault)
{
  const auto setpoint_config = setpointConfigOnActivation([](SetpointTestMode&) {});
  EXPECT_EQ(setpoint_config.type, kTypeRates);
  EXPECT_EQ(setpoint_config.timeout_ms, 0);
}

TEST(modes, setpointTimeout)
{
  const auto setpoint_config = setpointConfigOnActivation(
      [](SetpointTestMode& mode) { mode.rates().setTimeout(std::chrono::milliseconds(150)); });
  EXPECT_EQ(setpoint_config.type, kTypeRates);
  EXPECT_EQ(setpoint_config.timeout_ms, 150);
}

TEST(modes, setpointTimeoutLimited)
{
  EXPECT_EQ(setpointConfigOnActivation([](SetpointTestMode& mode) {
              mode.rates().setTimeout(std::chrono::minutes(2));
            }).timeout_ms,
            65535);
  EXPECT_EQ(setpointConfigOnActivation([](SetpointTestMode& mode) {
              mode.rates().setTimeout(std::chrono::milliseconds(-5));
            }).timeout_ms,
            0);
}

TEST(modes, setpointTimeoutPerSetpointType)
{
  // Each setpoint type sends its own timeout when it gets activated
  auto node = std::make_shared<rclcpp::Node>("test_node");
  FakeAutopilot fake_autopilot(node, "");
  SetpointConfigResponder& responder = fake_autopilot.setpointConfigResponder();
  auto mode = std::make_shared<SetpointTestMode>(*node);
  mode->rates().setTimeout(std::chrono::milliseconds(100));
  mode->attitude().setTimeout(std::chrono::milliseconds(300));
  ASSERT_TRUE(mode->doRegister());

  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeRates, 100);
  mode->useAttitude(true);
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeAttitude, 300);
  mode->useAttitude(false);
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeRates, 100);
}

TEST(modes, setpointTimeoutChanged)
{
  // A changed timeout of the setpoint type in use is sent, and no more once the FMU replied
  auto node = std::make_shared<rclcpp::Node>("test_node");
  FakeAutopilot fake_autopilot(node, "");
  SetpointConfigResponder& responder = fake_autopilot.setpointConfigResponder();
  auto mode = std::make_shared<SetpointTestMode>(*node);
  mode->rates().setTimeout(std::chrono::milliseconds(100));
  ASSERT_TRUE(mode->doRegister());

  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeRates, 100);

  // The same value
  mode->rates().setTimeout(std::chrono::milliseconds(100));
  ASSERT_TRUE(waitForUpdates(node, *mode, 10));
  EXPECT_TRUE(responder.configs.empty());

  // A new value, and nothing more once the FMU replied
  mode->rates().setTimeout(std::chrono::milliseconds(250));
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeRates, 250);
  ASSERT_TRUE(waitForUpdates(node, *mode, 10));
  EXPECT_TRUE(responder.configs.empty());

  // A setpoint type that is not in use: sent when it gets activated
  mode->attitude().setTimeout(std::chrono::milliseconds(300));
  ASSERT_TRUE(waitForUpdates(node, *mode, 10));
  EXPECT_TRUE(responder.configs.empty());
  mode->useAttitude(true);
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeAttitude, 300);
}

TEST(modes, setpointTimeoutCompleted)
{
  auto node = std::make_shared<rclcpp::Node>("test_node");
  FakeAutopilot fake_autopilot(node, "");
  SetpointConfigResponder& responder = fake_autopilot.setpointConfigResponder();
  auto mode = std::make_shared<SetpointTestMode>(*node);
  mode->rates().setTimeout(std::chrono::milliseconds(150));
  ASSERT_TRUE(mode->doRegister());

  // Activated: the timeout, sent until the FMU replied
  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeRates, 150);
  ASSERT_TRUE(waitForUpdates(node, *mode, 10));
  EXPECT_TRUE(responder.configs.empty());

  // Completed, and no setpoints anymore: the same setpoint type with timeout 0, resent until the
  // FMU replied
  responder.reply = false;
  mode->setSendSetpoints(false);
  mode->completed(px4_ros2::Result::Success);
  ASSERT_TRUE(waitFor(node, [&responder] { return responder.configs.size() >= 3; }));
  for (const auto& setpoint_config : responder.configs) {
    EXPECT_EQ(setpoint_config.source_id, mode->id());
  }
  expectConfigs(responder, kTypeRates, 0);
  responder.reply = true;
  ASSERT_TRUE(waitForUpdates(node, *mode, 10));
  responder.configs.clear();
  mode->completed(px4_ros2::Result::Success);  // modes may call it repeatedly
  ASSERT_TRUE(waitForUpdates(node, *mode, 10));
  EXPECT_TRUE(responder.configs.empty());

  // Activated again: the timeout again
  fake_autopilot.setModeAndArm(0);
  ASSERT_TRUE(waitFor(node, [&mode] { return !mode->isActive(); }));
  mode->setSendSetpoints(true);
  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeRates, 150);
}

TEST(modes, setpointTimeoutCompletedBeforeReply)
{
  // completed() while the FMU has not replied to the setpoint configuration yet: timeout 0 is sent
  // right away. A reply to the earlier configuration must not keep it from going out.
  auto node = std::make_shared<rclcpp::Node>("test_node");
  FakeAutopilot fake_autopilot(node, "");
  SetpointConfigResponder& responder = fake_autopilot.setpointConfigResponder();
  auto mode = std::make_shared<SetpointTestMode>(*node);
  mode->rates().setTimeout(std::chrono::milliseconds(150));
  ASSERT_TRUE(mode->doRegister());

  responder.reply = false;
  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitFor(node, [&responder] { return !responder.configs.empty(); }));
  mode->setSendSetpoints(false);
  ASSERT_TRUE(waitForUpdates(node, *mode, 2));
  expectConfigs(responder, kTypeRates, 150);

  mode->completed(px4_ros2::Result::Success);
  responder.sendReply(mode->id(), kTypeRates);
  ASSERT_TRUE(waitForUpdates(node, *mode, 10));
  expectConfigs(responder, kTypeRates, 0);
}

TEST(modes, setpointTimeoutChangedBeforeCompleted)
{
  // A timeout changed right before completed(), with no setpoint update in between and none after
  // it: the FMU still ends up with timeout 0 for the setpoint type in use
  for (const int new_timeout_ms : {0, 300}) {
    auto node = std::make_shared<rclcpp::Node>("test_node");
    FakeAutopilot fake_autopilot(node, "");
    SetpointConfigResponder& responder = fake_autopilot.setpointConfigResponder();
    auto mode = std::make_shared<SetpointTestMode>(*node);
    mode->rates().setTimeout(std::chrono::milliseconds(150));
    ASSERT_TRUE(mode->doRegister());

    fake_autopilot.setModeAndArm(mode->id());
    ASSERT_TRUE(waitForConfig(node, responder, *mode));
    expectConfigs(responder, kTypeRates, 150);

    mode->setSendSetpoints(false);
    ASSERT_TRUE(waitForUpdates(node, *mode, 2));
    mode->rates().setTimeout(std::chrono::milliseconds(new_timeout_ms));
    mode->completed(px4_ros2::Result::Success);
    ASSERT_TRUE(waitForUpdates(node, *mode, 10));
    ASSERT_FALSE(responder.configs.empty()) << "new timeout " << new_timeout_ms << " ms";
    EXPECT_EQ(responder.configs.back().type, kTypeRates);
    EXPECT_EQ(responder.configs.back().timeout_ms, 0) << "new timeout " << new_timeout_ms << " ms";
  }
}

TEST(modes, setpointTimeoutAfterCompleted)
{
  // After completed() every setpoint configuration of the activation has timeout 0, also for a
  // changed timeout and for another setpoint type. The next activation sends the timeouts again.
  auto node = std::make_shared<rclcpp::Node>("test_node");
  FakeAutopilot fake_autopilot(node, "");
  SetpointConfigResponder& responder = fake_autopilot.setpointConfigResponder();
  auto mode = std::make_shared<SetpointTestMode>(*node);
  mode->rates().setTimeout(std::chrono::milliseconds(100));
  mode->attitude().setTimeout(std::chrono::milliseconds(300));
  ASSERT_TRUE(mode->doRegister());

  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeRates, 100);

  mode->completed(px4_ros2::Result::Success);  // keeps sending setpoints
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeRates, 0);
  mode->rates().setTimeout(std::chrono::milliseconds(250));
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeRates, 0);
  mode->useAttitude(true);
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeAttitude, 0);

  fake_autopilot.setModeAndArm(0);
  ASSERT_TRUE(waitFor(node, [&mode] { return !mode->isActive(); }));
  responder.configs.clear();
  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeAttitude, 300);
  mode->useAttitude(false);
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeRates, 250);
}

TEST(modes, setpointTimeoutOtherTypeAfterCompleted)
{
  // completed() while the setpoint type in use has no timeout: another setpoint type with a
  // timeout still sends 0 for the rest of the activation
  auto node = std::make_shared<rclcpp::Node>("test_node");
  FakeAutopilot fake_autopilot(node, "");
  SetpointConfigResponder& responder = fake_autopilot.setpointConfigResponder();
  auto mode = std::make_shared<SetpointTestMode>(*node);
  mode->attitude().setTimeout(std::chrono::milliseconds(300));
  ASSERT_TRUE(mode->doRegister());

  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeRates, 0);

  mode->completed(px4_ros2::Result::Success);  // keeps sending setpoints
  ASSERT_TRUE(waitForUpdates(node, *mode, 10));
  EXPECT_TRUE(responder.configs.empty());
  mode->useAttitude(true);
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeAttitude, 0);

  fake_autopilot.setModeAndArm(0);
  ASSERT_TRUE(waitFor(node, [&mode] { return !mode->isActive(); }));
  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeAttitude, 300);
}

TEST(modes, setpointTimeoutSetAfterCompleted)
{
  // A timeout set after completed() in a mode that had none applies from the next activation on
  auto node = std::make_shared<rclcpp::Node>("test_node");
  FakeAutopilot fake_autopilot(node, "");
  SetpointConfigResponder& responder = fake_autopilot.setpointConfigResponder();
  auto mode = std::make_shared<SetpointTestMode>(*node);
  ASSERT_TRUE(mode->doRegister());

  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeRates, 0);

  mode->completed(px4_ros2::Result::Success);  // keeps sending setpoints
  ASSERT_TRUE(waitForUpdates(node, *mode, 10));
  EXPECT_TRUE(responder.configs.empty());
  mode->rates().setTimeout(std::chrono::milliseconds(100));
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeRates, 0);
  mode->attitude().setTimeout(std::chrono::milliseconds(300));
  mode->useAttitude(true);
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeAttitude, 0);

  fake_autopilot.setModeAndArm(0);
  ASSERT_TRUE(waitFor(node, [&mode] { return !mode->isActive(); }));
  mode->useAttitude(false);
  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitForConfig(node, responder, *mode));
  expectConfigs(responder, kTypeRates, 100);
}

TEST(modes, setpointTimeoutWarning)
{
  // A timeout shorter than the setpoint update interval is reported once per activation. The node
  // has its own name: other tests set the log level of "test_node" to FATAL.
  auto node = std::make_shared<rclcpp::Node>("setpoint_timeout_warning_test_node");
  std::vector<std::string> warnings;
  const auto log_sub = node->create_subscription<rcl_interfaces::msg::Log>(
      "/rosout", rclcpp::QoS(100), [&warnings](const rcl_interfaces::msg::Log& msg) {
        if (msg.level == rcl_interfaces::msg::Log::WARN &&
            msg.name == "setpoint_timeout_warning_test_node") {
          warnings.push_back(msg.msg);
        }
      });
  FakeAutopilot fake_autopilot(node, "");
  SetpointConfigResponder& responder = fake_autopilot.setpointConfigResponder();
  responder.reply = false;  // The configuration is resent with every setpoint update
  auto mode = std::make_shared<SetpointTestMode>(*node);
  mode->setSetpointUpdateRate(50.f);
  mode->rates().setTimeout(std::chrono::milliseconds(10));
  mode->attitude().setTimeout(std::chrono::milliseconds(30));
  ASSERT_TRUE(mode->doRegister());

  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitFor(node, [&responder] { return responder.configs.size() >= 5; }));
  ASSERT_TRUE(waitFor(node, [&warnings] { return !warnings.empty(); }));
  ASSERT_TRUE(waitForUpdates(node, *mode, 5));
  ASSERT_EQ(warnings.size(), 1U);
  EXPECT_NE(warnings.front().find("10 ms"), std::string::npos) << warnings.front();
  EXPECT_NE(warnings.front().find("20 ms"), std::string::npos) << warnings.front();

  // Activated again: reported again
  fake_autopilot.setModeAndArm(0);
  ASSERT_TRUE(waitFor(node, [&mode] { return !mode->isActive(); }));
  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitFor(node, [&warnings] { return warnings.size() >= 2; }));

  // Longer than the update interval, or 0: nothing
  fake_autopilot.setModeAndArm(0);
  ASSERT_TRUE(waitFor(node, [&mode] { return !mode->isActive(); }));
  mode->useAttitude(true);
  responder.configs.clear();
  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitFor(node, [&responder] { return responder.configs.size() >= 5; }));
  mode->attitude().setTimeout(std::chrono::milliseconds(0));
  ASSERT_TRUE(waitForUpdates(node, *mode, 5));
  responder.configs.clear();
  ASSERT_TRUE(waitFor(node, [&responder] { return responder.configs.size() >= 5; }));
  expectConfigs(responder, kTypeAttitude, 0);
  EXPECT_EQ(warnings.size(), 2U);
}

TEST(modes, setpointUpdateSystemTimeChange)
{
  // GIVEN: an active mode
  auto node = std::make_shared<rclcpp::Node>("test_node");
  FakeAutopilot fake_autopilot(node, "");
  auto mode = std::make_shared<SetpointTestMode>(*node);
  ASSERT_TRUE(mode->doRegister());
  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitForUpdates(node, *mode, 2));

  EXPECT_EQ(px4_ros2::simOrSteadyClock(*node)->get_clock_type(), RCL_STEADY_TIME);

  // WHEN: the system time is set ahead by an hour
  changeSystemTime<3600>(*node);

  // THEN: the hour is not in the time step
  ASSERT_TRUE(waitForUpdates(node, *mode, 1));
  EXPECT_LT(mode->lastDt(), 1800.f);

  // WHEN: the system time is set back
  changeSystemTime<-3600>(*node);

  // THEN: the setpoint updates go on
  ASSERT_TRUE(waitForUpdates(node, *mode, 1));
  EXPECT_GE(mode->lastDt(), 0.f);
}

TEST(modes, setpointUpdateSimTime)
{
  // GIVEN: an active mode with use_sim_time, before the simulation starts
  rclcpp::NodeOptions options;
  options.append_parameter_override("use_sim_time", true);
  auto node = std::make_shared<rclcpp::Node>("test_node", options);
  FakeAutopilot fake_autopilot(node, "");
  auto mode = std::make_shared<SetpointTestMode>(*node);
  mode->setSetpointUpdateRate(50.f);
  ASSERT_TRUE(mode->doRegister());
  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitFor(node, [&mode] { return mode->isActive(); }));
  const auto activated = std::chrono::steady_clock::now();
  waitFor(node, [activated] { return std::chrono::steady_clock::now() > activated + 100ms; });
  EXPECT_EQ(mode->numUpdates(), 1);  // On activation

  // WHEN: the simulation starts, and later starts again with an earlier time
  for (const auto start : {100s, 50s}) {
    setSimTime(*node, start);
    for (int i = 1; i <= 5; ++i) {
      const int num_updates = mode->numUpdates();
      setSimTime(*node, start + i * 20ms);

      // THEN: there is one setpoint update per 20 ms of sim time
      ASSERT_TRUE(waitForUpdates(node, *mode, 1));
      EXPECT_EQ(mode->numUpdates(), num_updates + 1);
      EXPECT_FLOAT_EQ(mode->lastDt(), 0.02f);
    }
  }
}

TEST(modes, switchClockWhileActive)
{
  // GIVEN: setpoints at 50 Hz without simulated time
  auto node = std::make_shared<rclcpp::Node>("test_node");
  FakeAutopilot fake_autopilot(node, "");
  auto mode = std::make_shared<SetpointTestMode>(*node);
  mode->setSetpointUpdateRate(50.f);
  ASSERT_TRUE(mode->doRegister());
  fake_autopilot.setModeAndArm(mode->id());
  ASSERT_TRUE(waitForUpdates(node, *mode, 2));

  // WHEN: the simulator takes over the clock, but has not started yet
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("use_sim_time", true)).successful);
  ASSERT_TRUE(waitFor(node, [&node] { return node->get_clock()->ros_time_is_active(); }));

  // THEN: the timer follows the simulator, starting with a single time step
  const int before = mode->numUpdates();
  const auto end = std::chrono::steady_clock::now() + 100ms;
  ASSERT_TRUE(waitFor(node, [end] { return std::chrono::steady_clock::now() >= end; }));
  EXPECT_EQ(mode->numUpdates(), before);
  setSimTime(*node, 100s);
  ASSERT_TRUE(waitForUpdates(node, *mode, 1));
  EXPECT_FLOAT_EQ(mode->lastDt(), 0.02f);

  // WHEN: the simulation stops and the node goes back to system time
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("use_sim_time", false)).successful);

  // THEN: setpoint updates resume without including the time between the two epochs
  ASSERT_TRUE(waitForUpdates(node, *mode, 1));
  EXPECT_GE(mode->lastDt(), 0.f);
  EXPECT_LT(mode->lastDt(), 100.f);
}

TEST(modes, configOverridesSystemTimeChange)
{
  // GIVEN: a mode that waits for the FMU to confirm its config overrides
  auto node = std::make_shared<rclcpp::Node>("test_node");
  auto mode = std::make_shared<SetpointTestMode>(*node);
  ASSERT_TRUE(mode->doRegister());
  int num_requests = 0;
  const auto request_sub = node->create_subscription<px4_msgs::msg::ConfigOverrides>(
      "fmu/in/config_overrides_request" +
          px4_ros2::getMessageNameVersion<px4_msgs::msg::ConfigOverrides>(),
      1, [&num_requests](px4_msgs::msg::ConfigOverrides::UniquePtr) { ++num_requests; });
  mode->configOverrides().controlAutoDisarm(false);
  ASSERT_TRUE(waitFor(node, [&num_requests] { return num_requests >= 1; }));

  // WHEN: the system time is set back
  changeSystemTime<-3600>(*node);

  // THEN: the request is still sent again
  EXPECT_TRUE(waitFor(node, [&num_requests] { return num_requests >= 3; }));
}

TEST(modes, configOverridesSimTime)
{
  // GIVEN: one unconfirmed request while the simulator stands still
  rclcpp::NodeOptions options;
  options.append_parameter_override("use_sim_time", true);
  auto node = std::make_shared<rclcpp::Node>("test_node", options);
  setSimTime(*node, 10s);
  auto mode = std::make_shared<SetpointTestMode>(*node);
  ASSERT_TRUE(mode->doRegister());
  int requests = 0;
  const auto sub = node->create_subscription<px4_msgs::msg::ConfigOverrides>(
      "fmu/in/config_overrides_request" +
          px4_ros2::getMessageNameVersion<px4_msgs::msg::ConfigOverrides>(),
      1, [&requests](px4_msgs::msg::ConfigOverrides::UniquePtr) { ++requests; });
  mode->configOverrides().controlAutoDisarm(false);
  ASSERT_TRUE(waitFor(node, [&requests] { return requests == 1; }));

  // WHEN: 200 ms pass on the computer
  const auto end = std::chrono::steady_clock::now() + 200ms;
  ASSERT_TRUE(waitFor(node, [end] { return std::chrono::steady_clock::now() >= end; }));

  // THEN: only a step of the simulation causes a retry
  EXPECT_EQ(requests, 1);
  setSimTime(*node, 10101ms);
  EXPECT_TRUE(waitFor(node, [&requests] { return requests == 2; }));
}

TEST(modes, completedSendsHandoverMode)
{
  using ModeCompleted = px4_msgs::msg::ModeCompleted;

  // GIVEN: a registered mode and a subscriber to its completion
  auto node = std::make_shared<rclcpp::Node>("test_completed_handover");
  auto mode = std::make_shared<TestMode>(*node);
  ASSERT_TRUE(mode->doRegister());
  std::optional<ModeCompleted> received;
  auto sub = node->create_subscription<ModeCompleted>(
      "fmu/in/mode_completed" + px4_ros2::getMessageNameVersion<ModeCompleted>(), 1,
      [&received](ModeCompleted::UniquePtr msg) { received = *msg; });

  // WHEN: the mode completes with Hold as handover mode
  mode->completed(px4_ros2::Result::Success, px4_ros2::ModeBase::kModeIDLoiter);

  // THEN: the completion carries the handover mode
  ASSERT_TRUE(waitFor(node, [&received] { return received.has_value(); }));
  // clang-tidy cannot see the has_value() check inside the lambda (nor through ASSERT_TRUE)
  if (!received) {
    FAIL() << "No ModeCompleted message received";
  }
  EXPECT_EQ(received->nav_state, mode->id());
  EXPECT_TRUE(received->enable_handover_mode);
  EXPECT_EQ(received->handover_mode, px4_ros2::ModeBase::kModeIDLoiter);
}
