#include <gtest/gtest.h>

#include <chrono>
#include <thread>

#include "control.hpp"

namespace {
void tick(int ms = 5) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
}  // namespace

TEST(Pid, ProportionalOnly) {
  Control::PidController pid({.kp = 0.5, .ki = 0.0, .kd = 0.0}, "p");
  tick();
  EXPECT_NEAR(pid.runControl(10.0f, 4.0f).pid_output, 3.0f, 1e-5);
  tick();
  EXPECT_NEAR(pid.runControl(-10.0f, 4.0f).pid_output, -7.0f, 1e-5);
}

TEST(Pid, OutputLimitsHold) {
  Control::PidController pid({.kp = 100.0, .ki = 0.0, .kd = 0.0}, {.posmax = 0.5f, .negmax = -0.25f}, "lim");
  tick();
  EXPECT_FLOAT_EQ(pid.runControl(100.0f, 0.0f).pid_output, 0.5f);
  tick();
  EXPECT_FLOAT_EQ(pid.runControl(-100.0f, 0.0f).pid_output, -0.25f);
}

TEST(Pid, IntegralIsClampedSoItCannotWindUp) {
  Control::PidController pid({.kp = 0.0, .ki = 1.0, .kd = 0.0}, "i");
  pid.setIntegralErrorLimit(0.2f);
  for (int i = 0; i < 20; i++) {
    tick();
    pid.runControl(100.0f, 0.0f);
  }
  tick();
  auto out = pid.runControl(100.0f, 0.0f);
  EXPECT_LE(out.integral_error, 0.2f + 1e-6);
  EXPECT_LE(out.pid_output, 0.2f + 1e-6);
  for (int i = 0; i < 3; i++) {
    tick();
    out = pid.runControl(0.0f, 100.0f);
  }
  EXPECT_LT(out.pid_output, 0.0f);
}

TEST(Pid, ResetClearsAccumulatedState) {
  Control::PidController pid({.kp = 0.0, .ki = 1.0, .kd = 0.0}, "reset");
  for (int i = 0; i < 10; i++) {
    tick();
    pid.runControl(50.0f, 0.0f);
  }
  pid.reset();
  tick();
  auto out = pid.runControl(0.0f, 0.0f);
  EXPECT_NEAR(out.integral_error, 0.0f, 1e-6);
  EXPECT_NEAR(out.pid_output, 0.0f, 1e-6);
}

TEST(Pid, DerivativeUsesElapsedTime) {
  Control::PidController pid({.kp = 0.0, .ki = 0.0, .kd = 1.0}, "d");
  tick(20);
  pid.runControl(0.0f, 0.0f);
  tick(20);
  auto out = pid.runControl(1.0f, 0.0f);
  EXPECT_GT(out.pid_output, 5.0f);
  EXPECT_LT(out.pid_output, 60.0f);
  EXPECT_GT(out.dt, 0.0f);
}

TEST(Pid, GainsAndLimitsRoundTrip) {
  Control::PidController pid({.kp = 1.0, .ki = 2.0, .kd = 3.0}, "rt");
  pid.setGains({.kp = 0.1, .ki = 0.2, .kd = 0.3});
  auto g = pid.getGains();
  EXPECT_DOUBLE_EQ(g.kp, 0.1);
  EXPECT_DOUBLE_EQ(g.ki, 0.2);
  EXPECT_DOUBLE_EQ(g.kd, 0.3);
  pid.setOutputLimits({.posmax = 0.9f, .negmax = -0.8f});
  EXPECT_FLOAT_EQ(pid.getOutputLimits().posmax, 0.9f);
  EXPECT_FLOAT_EQ(pid.getOutputLimits().negmax, -0.8f);
}
