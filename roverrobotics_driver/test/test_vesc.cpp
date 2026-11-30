#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "vesc.hpp"

namespace {

std::vector<uint8_t> frame(uint8_t command, uint8_t vesc_id, std::vector<uint8_t> data) {
  // CAN_EFF_FLAG kept in the id
  const uint32_t id = 0x80000000u | (static_cast<uint32_t>(command) << 8) | vesc_id;
  std::vector<uint8_t> m = {static_cast<uint8_t>(id >> 24), static_cast<uint8_t>(id >> 16),
                            static_cast<uint8_t>(id >> 8), static_cast<uint8_t>(id),
                            static_cast<uint8_t>(data.size())};
  data.resize(8, 0);
  m.insert(m.end(), data.begin(), data.end());
  return m;
}

void be32(std::vector<uint8_t> &v, int32_t x) {
  const auto u = static_cast<uint32_t>(x);
  v.push_back(u >> 24);
  v.push_back(u >> 16);
  v.push_back(u >> 8);
  v.push_back(u);
}

void be16(std::vector<uint8_t> &v, int16_t x) {
  const auto u = static_cast<uint16_t>(x);
  v.push_back(u >> 8);
  v.push_back(u);
}

int32_t payloadValue(const std::vector<uint8_t> &m) {
  return static_cast<int32_t>((static_cast<uint32_t>(m[5]) << 24) | (static_cast<uint32_t>(m[6]) << 16) |
                              (static_cast<uint32_t>(m[7]) << 8) | static_cast<uint32_t>(m[8]));
}

uint32_t canId(const std::vector<uint8_t> &m) {
  return (static_cast<uint32_t>(m[0]) << 24) | (static_cast<uint32_t>(m[1]) << 16) |
         (static_cast<uint32_t>(m[2]) << 8) | static_cast<uint32_t>(m[3]);
}

}  // namespace

TEST(VescCommand, DutyFrameLayout) {
  vesc::BridgedVescArray a({1, 2, 3, 4});
  auto m = a.buildCommandMessage({.vescId = 2, .commandType = vesc::DUTY, .commandValue = 0.5f});
  ASSERT_EQ(m.size(), 9u);
  // SET_DUTY, VESC 2
  EXPECT_EQ(canId(m), 0x80000002u);
  EXPECT_EQ(m[4], 4);
  // duty * 100000
  EXPECT_EQ(payloadValue(m), 50000);
}

TEST(VescCommand, NegativeDutyIsTwosComplement) {
  vesc::BridgedVescArray a;
  auto m = a.buildCommandMessage({.vescId = 4, .commandType = vesc::DUTY, .commandValue = -0.25f});
  EXPECT_EQ(payloadValue(m), -25000);
}

TEST(VescCommand, ZeroDutyIsAllZeroPayload) {
  vesc::BridgedVescArray a;
  auto m = a.buildCommandMessage({.vescId = 1, .commandType = vesc::DUTY, .commandValue = 0.0f});
  EXPECT_EQ(payloadValue(m), 0);
  EXPECT_EQ(canId(m), 0x80000001u);
}

TEST(VescCommand, CurrentFrameIsMilliamps) {
  vesc::BridgedVescArray a;
  auto m = a.buildCommandMessage({.vescId = 3, .commandType = vesc::CURRENT, .commandValue = 2.5f});
  // SET_CURRENT
  EXPECT_EQ(canId(m), 0x80000103u);
  EXPECT_EQ(payloadValue(m), 2500);
  auto z = a.buildCommandMessage({.vescId = 3, .commandType = vesc::CURRENT, .commandValue = 0.0f});
  EXPECT_EQ(payloadValue(z), 0);
}

TEST(VescStatus, Status1RpmAndCurrent) {
  vesc::BridgedVescArray a({1, 2, 3, 4});
  std::vector<uint8_t> d;
  be32(d, -1500);  // eRPM
  be16(d, 123);    // motor current * 10
  be16(d, 456);    // duty * 1000
  auto s = a.parseReceivedMessage(frame(9, 2, d));
  EXPECT_TRUE(s.dataValid);
  EXPECT_FALSE(s.tachValid);
  EXPECT_EQ(s.vescId, 2);
  EXPECT_FLOAT_EQ(s.erpm, -1500.0f);
  EXPECT_NEAR(s.current, 12.3f, 1e-4);
}

TEST(VescStatus, Status1NegativeCurrent) {
  vesc::BridgedVescArray a;
  std::vector<uint8_t> d;
  be32(d, 300);
  be16(d, -57);
  be16(d, 0);
  auto s = a.parseReceivedMessage(frame(9, 1, d));
  EXPECT_NEAR(s.current, -5.7f, 1e-4);
}

TEST(VescStatus, Status4InputCurrentIsSignedAndCarriedIntoStatus1) {
  vesc::BridgedVescArray a;
  std::vector<uint8_t> d4;
  be16(d4, 312);   // FET temp * 10
  be16(d4, 285);   // motor temp * 10
  be16(d4, -32);   // input current * 10
  be16(d4, 0);     // pid pos
  auto s4 = a.parseReceivedMessage(frame(16, 1, d4));
  EXPECT_FALSE(s4.dataValid);

  std::vector<uint8_t> d1;
  be32(d1, 0);
  be16(d1, 0);
  be16(d1, 0);
  auto s1 = a.parseReceivedMessage(frame(9, 1, d1));
  EXPECT_NEAR(s1.current_in, -3.2f, 1e-4);
}

TEST(VescStatus, Status5TachometerAndVoltage) {
  vesc::BridgedVescArray a;
  std::vector<uint8_t> d5;
  be32(d5, -123456);  // tachometer
  be16(d5, 394);      // input voltage * 10
  auto s5 = a.parseReceivedMessage(frame(27, 3, d5));
  EXPECT_TRUE(s5.tachValid);
  EXPECT_FALSE(s5.dataValid);
  EXPECT_EQ(s5.vescId, 3);
  EXPECT_EQ(s5.tachometer, -123456);

  std::vector<uint8_t> d1;
  be32(d1, 0);
  be16(d1, 0);
  be16(d1, 0);
  auto s1 = a.parseReceivedMessage(frame(9, 3, d1));
  EXPECT_NEAR(s1.voltage, 39.4f, 1e-4);
}

TEST(VescStatus, UnknownPacketIsIgnored) {
  vesc::BridgedVescArray a;
  auto s = a.parseReceivedMessage(frame(14, 2, {1, 2, 3, 4, 5, 6, 7, 8}));
  EXPECT_FALSE(s.dataValid);
  EXPECT_FALSE(s.tachValid);
}

TEST(VescStatus, IdOutsideTheFourMotorsIsReportedAsIs) {
  vesc::BridgedVescArray a({1, 2, 3, 4});
  std::vector<uint8_t> d;
  be32(d, 100);
  be16(d, 0);
  be16(d, 0);
  EXPECT_EQ(a.parseReceivedMessage(frame(9, 77, d)).vescId, 77);
  EXPECT_EQ(a.parseReceivedMessage(frame(9, 0, d)).vescId, 0);
}

// Disabled: known decoder defects, fail against the current code

TEST(VescFindings, DISABLED_Status1DutyIsPerMille) {
  vesc::BridgedVescArray a;
  std::vector<uint8_t> d;
  be32(d, 0);
  be16(d, 0);
  be16(d, 456);
  EXPECT_NEAR(a.parseReceivedMessage(frame(9, 1, d)).duty, 0.456f, 1e-4);
}

TEST(VescFindings, DISABLED_SetRpmIsCanCommand3) {
  EXPECT_EQ(static_cast<uint32_t>(vesc::RPM), 0x300u);
}
