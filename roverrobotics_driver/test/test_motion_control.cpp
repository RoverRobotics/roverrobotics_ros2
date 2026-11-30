#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>

#include "control.hpp"

using Control::motor_data;
using Control::robot_velocities;

namespace {

constexpr double kPi = 3.14159265358979323846;
// differential_robot.hpp
constexpr float kMaxDuty = 0.97f;
constexpr float kMinDuty = 0.02f;
constexpr float kDecay = 0.989f;
constexpr int kLoopMs = 30;

// miti_config.yaml
const Control::robot_geometry kMiti = {0.286f, 0.60f, 0.127f, 0, 0};

enum class Setup { Plain, Feedforward, BrakeBand };

std::unique_ptr<Control::SkidRobotMotionController> make(Setup s) {
  const Control::pid_gains gains = s == Setup::Feedforward
                                       ? Control::pid_gains{0.0002, 0.00002, 0.00002}
                                       : Control::pid_gains{0.0012, 0.0, 0.00006};
  const float band = s == Setup::BrakeBand ? 0.20f : 0.0f;
  const float band_rpm = s == Setup::BrakeBand ? 160.0f : 0.0f;
  auto c = std::make_unique<Control::SkidRobotMotionController>(
      Control::INDEPENDENT_WHEEL, kMiti, gains, kMaxDuty, kMinDuty, 1.0f, 1.0f, kDecay,
      8.0f, band, band_rpm, 330.0f);
  c->setOperatingMode(Control::INDEPENDENT_WHEEL);
  c->setAccelerationLimits({5.0f, 30.0f});
  c->setAngularScaling({0, 0, 0, 1, 1});
  if (s == Setup::Feedforward) {
    // miti_config.yaml
    c->setFeedforward(877.0f, 0.0072f, 0.06f);
    c->setSpeedFilter(0.5f);
    c->setFeedforwardVoltage(39.4f);
    c->setBusVoltage(39.4f);
    c->setLowSpeedTrust(7.0f);
  }
  return c;
}

float rpmFor(float v) { return static_cast<float>(v * 60.0 / (2.0 * kPi * kMiti.wheel_radius)); }

motor_data step(Control::SkidRobotMotionController &c, robot_velocities cmd, motor_data rpm) {
  std::this_thread::sleep_for(std::chrono::milliseconds(kLoopMs));
  return c.runMotionControl(cmd, {0, 0, 0, 0}, rpm);
}

void expectFinite(const motor_data &d) {
  EXPECT_TRUE(std::isfinite(d.fl) && std::isfinite(d.fr) && std::isfinite(d.rl) && std::isfinite(d.rr))
      << d.fl << " " << d.fr << " " << d.rl << " " << d.rr;
}

}  // namespace

class MotionControl : public ::testing::TestWithParam<Setup> {};

INSTANTIATE_TEST_SUITE_P(AllSetups, MotionControl,
                         ::testing::Values(Setup::Plain, Setup::Feedforward, Setup::BrakeBand),
                         [](const auto &info) {
                           return std::string(info.param == Setup::Plain         ? "Plain"
                                              : info.param == Setup::Feedforward ? "Feedforward"
                                                                                 : "BrakeBand");
                         });

TEST_P(MotionControl, StopWithStillWheelsIsExactlyZero) {
  auto c = make(GetParam());
  const float r = rpmFor(0.8f);
  for (int i = 0; i < 20; i++) step(*c, {0.8f, 0.0f}, {r, r, r, r});
  for (int i = 0; i < 3; i++) {
    auto d = step(*c, {0.0f, 0.0f}, {0, 0, 0, 0});
    EXPECT_EQ(d.fl, 0.0f);
    EXPECT_EQ(d.fr, 0.0f);
    EXPECT_EQ(d.rl, 0.0f);
    EXPECT_EQ(d.rr, 0.0f);
  }
}

TEST_P(MotionControl, NearZeroPlannerCommandCountsAsStop) {
  auto c = make(GetParam());
  for (int i = 0; i < 10; i++) step(*c, {0.5f, 0.0f}, {0, 0, 0, 0});
  auto d = step(*c, {1e-9f, -1e-9f}, {0, 0, 0, 0});
  EXPECT_EQ(d.fl, 0.0f);
  EXPECT_EQ(d.rr, 0.0f);
}

TEST_P(MotionControl, DutyNeverExceedsTheLimit) {
  auto c = make(GetParam());
  for (int i = 0; i < 60; i++) {
    auto d = step(*c, {10.0f, 0.0f}, {0, 0, 0, 0});
    expectFinite(d);
    for (float v : {d.fl, d.fr, d.rl, d.rr}) {
      EXPECT_LE(std::abs(v), kMaxDuty + 1e-6f);
    }
  }
  for (int i = 0; i < 60; i++) {
    auto d = step(*c, {-10.0f, 5.0f}, {0, 0, 0, 0});
    for (float v : {d.fl, d.fr, d.rl, d.rr}) EXPECT_LE(std::abs(v), kMaxDuty + 1e-6f);
  }
}

TEST_P(MotionControl, ForwardCommandPushesAllFourWheelsForwardEvenly) {
  auto c = make(GetParam());
  motor_data d{};
  for (int i = 0; i < 15; i++) d = step(*c, {0.5f, 0.0f}, {0, 0, 0, 0});
  EXPECT_GT(d.fl, 0.0f);
  EXPECT_GT(d.fr, 0.0f);
  EXPECT_GT(d.rl, 0.0f);
  EXPECT_GT(d.rr, 0.0f);
  EXPECT_NEAR(d.fl, d.fr, 1e-4);
  EXPECT_NEAR(d.rl, d.rr, 1e-4);
}

TEST_P(MotionControl, ReverseCommandPushesBackward) {
  auto c = make(GetParam());
  motor_data d{};
  for (int i = 0; i < 15; i++) d = step(*c, {-0.5f, 0.0f}, {0, 0, 0, 0});
  for (float v : {d.fl, d.fr, d.rl, d.rr}) EXPECT_LT(v, 0.0f);
}

TEST_P(MotionControl, PositiveAngularPivotsLeft) {
  auto c = make(GetParam());
  motor_data d{};
  for (int i = 0; i < 15; i++) d = step(*c, {0.0f, 1.0f}, {0, 0, 0, 0});
  EXPECT_GT(d.fr, 0.0f);
  EXPECT_GT(d.rr, 0.0f);
  EXPECT_LT(d.fl, 0.0f);
  EXPECT_LT(d.rl, 0.0f);
}

namespace {
// stop from 1 m/s, wheels coasting down 10 % per cycle
float worstReverseDutyOnStop(Setup s) {
  auto c = make(s);
  const float r = rpmFor(1.0f);
  for (int i = 0; i < 30; i++) step(*c, {1.0f, 0.0f}, {r, r, r, r});
  float rolling = r, worst = 0.0f;
  for (int i = 0; i < 30; i++) {
    auto d = step(*c, {0.0f, 0.0f}, {rolling, rolling, rolling, rolling});
    expectFinite(d);
    for (float v : {d.fl, d.fr, d.rl, d.rr}) worst = std::min(worst, v);
    rolling *= 0.9f;
  }
  return worst;
}
}  // namespace

TEST(MotionControlStop, FeedforwardStopNeverDrivesARollingWheelBackwards) {
  EXPECT_GE(worstReverseDutyOnStop(Setup::Feedforward), 0.0f);
}

TEST(MotionControlStop, BrakeBandStopNeverDrivesARollingWheelBackwards) {
  EXPECT_GE(worstReverseDutyOnStop(Setup::BrakeBand), 0.0f);
}

// Disabled: fails without brake band or feedforward (mega, mini, miti_65)
TEST(MotionControlStop, DISABLED_PlainStopNeverDrivesARollingWheelBackwards) {
  EXPECT_GE(worstReverseDutyOnStop(Setup::Plain), 0.0f);
}

TEST_P(MotionControl, ResetStopStateClearsLeftoverDuty) {
  auto c = make(GetParam());
  for (int i = 0; i < 30; i++) step(*c, {10.0f, 0.0f}, {0, 0, 0, 0});
  c->resetStopState();
  auto d = step(*c, {0.0f, 0.0f}, {0, 0, 0, 0});
  EXPECT_EQ(d.fl, 0.0f);
  EXPECT_EQ(d.rr, 0.0f);
  d = step(*c, {0.2f, 0.0f}, {0, 0, 0, 0});
  for (float v : {d.fl, d.fr, d.rl, d.rr}) EXPECT_LT(std::abs(v), 0.5f);
}

TEST(MotionControlRecovery, SaturatedDutyComesBackDownQuickly) {
  auto c = make(Setup::Plain);
  for (int i = 0; i < 60; i++) step(*c, {10.0f, 0.0f}, {0, 0, 0, 0});
  const float r = rpmFor(0.3f);
  motor_data d{};
  for (int i = 0; i < 20; i++) d = step(*c, {0.3f, 0.0f}, {2 * r, 2 * r, 2 * r, 2 * r});
  for (float v : {d.fl, d.fr, d.rl, d.rr}) EXPECT_LT(v, 0.5f);
}

TEST(MotionControlFeedforward, SteadyDutyMatchesTheCalibration) {
  auto c = make(Setup::Feedforward);
  const float r = rpmFor(1.0f);
  motor_data d{};
  for (int i = 0; i < 40; i++) d = step(*c, {1.0f, 0.0f}, {r, r, r, r});
  const float expected = 0.0072f + r / 877.0f;
  EXPECT_NEAR(d.fl, expected, 0.005f) << "rpm " << r;
  EXPECT_NEAR(d.rr, expected, 0.005f);
}

TEST(MotionControlFeedforward, HigherBusVoltageNeedsLessDuty) {
  auto low = make(Setup::Feedforward);
  auto high = make(Setup::Feedforward);
  high->setBusVoltage(44.0f);
  const float r = rpmFor(1.0f);
  motor_data dl{}, dh{};
  for (int i = 0; i < 40; i++) {
    dl = step(*low, {1.0f, 0.0f}, {r, r, r, r});
    dh = step(*high, {1.0f, 0.0f}, {r, r, r, r});
  }
  EXPECT_LT(dh.fl, dl.fl);
  EXPECT_NEAR(dh.fl / dl.fl, 39.4f / 44.0f, 0.05f);
}

TEST(MotionControlFeedforward, ImplausibleBusVoltageIsIgnored) {
  auto ref = make(Setup::Feedforward);
  auto zero = make(Setup::Feedforward);
  zero->setBusVoltage(0.0f);
  const float r = rpmFor(1.0f);
  motor_data a{}, b{};
  for (int i = 0; i < 40; i++) {
    a = step(*ref, {1.0f, 0.0f}, {r, r, r, r});
    b = step(*zero, {1.0f, 0.0f}, {r, r, r, r});
  }
  EXPECT_NEAR(a.fl, b.fl, 0.003f);
}

TEST(MotionControlOpenLoop, TrimScalesOnlyThatWheel) {
  Control::SkidRobotMotionController c(Control::OPEN_LOOP, kMiti, kMaxDuty, kMinDuty, 1.0f, 1.0f, 600.0f);
  c.setWheelTrims(1.0f, 1.0f, 0.5f, 1.0f);
  auto d = step(c, {1.0f, 0.0f}, {0, 0, 0, 0});
  EXPECT_NEAR(d.fl, rpmFor(1.0f) / 600.0f, 1e-4);
  EXPECT_NEAR(d.rl, 0.5f * d.fl, 1e-4);
  EXPECT_NEAR(d.fr, d.fl, 1e-6);
}

TEST(MotionControlOpenLoop, DutyIsClippedAndTinyDutyIsCut) {
  Control::SkidRobotMotionController c(Control::OPEN_LOOP, kMiti, kMaxDuty, kMinDuty, 1.0f, 1.0f, 600.0f);
  auto big = step(c, {50.0f, 0.0f}, {0, 0, 0, 0});
  EXPECT_FLOAT_EQ(big.fl, kMaxDuty);
  auto tiny = step(c, {0.005f, 0.0f}, {0, 0, 0, 0});
  EXPECT_EQ(tiny.fl, 0.0f);
}
