#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "control.hpp"

#ifndef CONFIG_DIR
#error "CONFIG_DIR must point at roverrobotics_driver/config"
#endif

namespace {

constexpr double kPi = 3.14159265358979323846;

// flat "key: value" reader, avoids yaml-cpp
std::map<std::string, double> readNumbers(const std::string &path) {
  std::map<std::string, double> out;
  std::ifstream in(path);
  std::string line;
  while (std::getline(in, line)) {
    const auto hash = line.find('#');
    if (hash != std::string::npos) line = line.substr(0, hash);
    const auto colon = line.find(':');
    if (colon == std::string::npos) continue;
    std::string key = line.substr(0, colon);
    key.erase(0, key.find_first_not_of(" \t"));
    key.erase(key.find_last_not_of(" \t") + 1);
    try {
      size_t used = 0;
      const std::string rest = line.substr(colon + 1);
      const double v = std::stod(rest, &used);
      out.emplace(key, v);  // first occurrence wins
    } catch (...) {
    }
  }
  return out;
}

struct RobotGeometry {
  std::string name;
  Control::robot_geometry geometry;
};

std::vector<RobotGeometry> canRobots() {
  std::vector<RobotGeometry> robots;
  for (const char *name : {"max_130", "max_150", "mega", "mini", "miti", "miti_65"}) {
    const std::string path = std::string(CONFIG_DIR) + "/" + name + "_config.yaml";
    auto n = readNumbers(path);
    if (!n.count("wheel_radius") || !n.count("wheel_base")) {
      ADD_FAILURE() << path << " has no wheel_radius / wheel_base";
      continue;
    }
    robots.push_back({name,
                      {.intra_axle_distance = static_cast<float>(n["robot_length"]),
                       .wheel_base = static_cast<float>(n["wheel_base"]),
                       .wheel_radius = static_cast<float>(n["wheel_radius"]),
                       .center_of_mass_x_offset = 0,
                       .center_of_mass_y_offset = 0}});
  }
  return robots;
}

}  // namespace

TEST(Kinematics, AllCanRobotConfigsFound) { EXPECT_EQ(canRobots().size(), 6u); }

TEST(Kinematics, StraightLineRpmMatchesWheelCircumference) {
  for (const auto &r : canRobots()) {
    SCOPED_TRACE(r.name);
    const auto w = Control::computeSkidSteerWheelSpeeds({1.0f, 0.0f}, r.geometry);
    // 60 / (2 pi R) rpm per m/s
    const double expected = 60.0 / (2.0 * kPi * r.geometry.wheel_radius);
    EXPECT_NEAR(w.fl, expected, expected * 1e-4);
    EXPECT_NEAR(w.fr, expected, expected * 1e-4);
    EXPECT_FLOAT_EQ(w.fl, w.rl);
    EXPECT_FLOAT_EQ(w.fr, w.rr);
  }
}

TEST(Kinematics, PositiveAngularTurnsLeft) {
  // REP-103: +z turns left
  for (const auto &r : canRobots()) {
    SCOPED_TRACE(r.name);
    const auto w = Control::computeSkidSteerWheelSpeeds({0.5f, 1.0f}, r.geometry);
    EXPECT_GT(w.fr, w.fl);
    EXPECT_GT(w.rr, w.rl);
  }
}

TEST(Kinematics, PivotIsSymmetric) {
  for (const auto &r : canRobots()) {
    SCOPED_TRACE(r.name);
    const auto w = Control::computeSkidSteerWheelSpeeds({0.0f, 1.0f}, r.geometry);
    EXPECT_NEAR(w.fl, -w.fr, 1e-3);
    EXPECT_LT(w.fl, 0.0f);
    const double side_rpm = (0.5 * r.geometry.wheel_base / r.geometry.wheel_radius) * 60.0 / (2.0 * kPi);
    EXPECT_NEAR(w.fr, side_rpm, side_rpm * 1e-4);
  }
}

TEST(Kinematics, WheelSpeedsRoundTripToCommandedVelocity) {
  for (const auto &r : canRobots()) {
    SCOPED_TRACE(r.name);
    for (float v : {-2.0f, -0.5f, 0.0f, 0.1f, 1.0f, 2.5f}) {
      for (float wz : {-3.0f, -0.5f, 0.0f, 0.4f, 2.0f}) {
        const auto wheels = Control::computeSkidSteerWheelSpeeds({v, wz}, r.geometry);
        const auto back = Control::computeVelocitiesFromWheelspeeds(wheels, r.geometry);
        EXPECT_NEAR(back.linear_velocity, v, 1e-4) << "v=" << v << " w=" << wz;
        EXPECT_NEAR(back.angular_velocity, wz, 1e-4) << "v=" << v << " w=" << wz;
      }
    }
  }
}

TEST(Kinematics, OneMetreOfWheelTurnsIsOneMetreOfOdometry) {
  // 15 Hz for 4 s
  for (const auto &r : canRobots()) {
    SCOPED_TRACE(r.name);
    const float rpm = static_cast<float>(0.25 * 60.0 / (2.0 * kPi * r.geometry.wheel_radius));
    const Control::motor_data wheels = {rpm, rpm, rpm, rpm};
    double x = 0.0;
    const double dt = 1.0 / 15.0;
    for (int i = 0; i < 60; i++)
      x += Control::computeVelocitiesFromWheelspeeds(wheels, r.geometry).linear_velocity * dt;
    EXPECT_NEAR(x, 1.0, 1e-3);
  }
}

TEST(Kinematics, FrontRearDisagreementIsAveraged) {
  const Control::robot_geometry g = {0.3f, 0.5f, 0.1f, 0, 0};
  const auto v = Control::computeVelocitiesFromWheelspeeds({100, 100, 0, 0}, g);
  const auto ref = Control::computeVelocitiesFromWheelspeeds({50, 50, 50, 50}, g);
  EXPECT_NEAR(v.linear_velocity, ref.linear_velocity, 1e-6);
  EXPECT_NEAR(v.angular_velocity, 0.0, 1e-6);
}

TEST(Kinematics, LimitAccelerationClipsBothDirections) {
  const Control::robot_velocities lim = {5.0f, 30.0f};
  const float dt = 0.03f;
  auto up = Control::limitAcceleration({2.0f, 0.0f}, {0.0f, 0.0f}, lim, dt);
  EXPECT_NEAR(up.linear_velocity, 5.0f * dt, 1e-5);
  auto down = Control::limitAcceleration({0.0f, 0.0f}, {2.0f, 0.0f}, lim, dt);
  EXPECT_NEAR(down.linear_velocity, 2.0f - 5.0f * dt, 1e-5);
  auto turn = Control::limitAcceleration({0.0f, -3.0f}, {0.0f, 0.0f}, lim, dt);
  EXPECT_NEAR(turn.angular_velocity, -30.0f * dt, 1e-5);
  auto small = Control::limitAcceleration({0.1f, 0.2f}, {0.0f, 0.0f}, lim, dt);
  EXPECT_NEAR(small.linear_velocity, 0.1f, 1e-6);
  EXPECT_NEAR(small.angular_velocity, 0.2f, 1e-6);
}

TEST(Kinematics, AngularScalingIsClamped) {
  const Control::angular_scaling_params p = {.a_coef = 0, .b_coef = 1, .c_coef = 1,
                                             .min_scale_val = 1.0, .max_scale_val = 1.5};
  auto slow = Control::scaleAngularCommand({0, 1.0f}, {0.1f, 0}, p);
  EXPECT_NEAR(slow.angular_velocity, 1.1f, 1e-5);
  auto fast = Control::scaleAngularCommand({0, 1.0f}, {3.0f, 0}, p);
  EXPECT_NEAR(fast.angular_velocity, 1.5f, 1e-5);
  const Control::angular_scaling_params identity = {0, 0, 1, 1, 1};
  auto same = Control::scaleAngularCommand({0.7f, -2.0f}, {1.0f, 0}, identity);
  EXPECT_FLOAT_EQ(same.linear_velocity, 0.7f);
  EXPECT_FLOAT_EQ(same.angular_velocity, -2.0f);
}
