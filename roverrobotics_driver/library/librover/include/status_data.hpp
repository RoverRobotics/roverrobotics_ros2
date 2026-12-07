#include <chrono>
#pragma once
namespace RoverRobotics {

/* Why the control loop will not move the robot. SOFT_ESTOP is the software
   e-stop only; the hardware e-stops are invisible to this driver. */
enum MotionBlocked {
  MOTION_OK = 0,
  MOTION_SOFT_ESTOP = 1,
  MOTION_VESC_STALE = 2,
  MOTION_CMD_TIMEOUT = 3,
  // Rover Pro: firmware not identified yet, or an unknown build
  MOTION_FIRMWARE = 4,
};
struct robotData {
  // Motor Infos
  signed short int motor1_id;
  float motor1_rpm;
  float motor1_current;
  signed short int motor1_temp;
  signed short int motor1_mos_temp;
  signed short int motor2_id;
  float motor2_rpm;
  float motor2_current;
  signed short int motor2_temp;
  signed short int motor2_mos_temp;
  signed short int motor3_id;
  float motor3_rpm;
  float motor3_current;
  signed short int motor3_temp;
  signed short int motor3_mos_temp;
  signed short int motor4_id;
  float motor4_rpm;
  float motor4_current;
  signed short int motor4_temp;
  signed short int motor4_mos_temp;

  // Battery Infos
  float battery1_voltage;
  float battery2_voltage;
  signed short int battery1_temp;
  signed short int battery2_temp;
  float battery1_current;
  float battery2_current;
  float battery1_SOC;
  float battery2_SOC;
  unsigned short int battery1_fault_flag;
  unsigned short int battery2_fault_flag;

  // Robot FEEDBACK Infos
  unsigned short int robot_guid;
  unsigned short int robot_firmware;
  unsigned short int robot_fault_flag;
  unsigned short int robot_fan_speed;
  unsigned short int robot_speed_limit;

  // Flipper Infos
  unsigned short int motor3_angle;
  unsigned short int motor3_sensor1;
  unsigned short int motor3_sensor2;

  // Robot Info
  double linear_vel;
  double angular_vel;

  // Velocity Info
  double cmd_linear_vel;
  double cmd_angular_vel;
  std::chrono::milliseconds cmd_ts;

  // CAN feedback age per VESC, indexed by VESC_IDS 1..4; [0] unused. Capped at
  // 100000 ms, which the driver reports as "none received". 0 on a serial robot.
  float vesc_age_ms[5] = {0, 0, 0, 0, 0};
  // 0 = every VESC fresh, else the id of the stalest one. The robot holds all
  // motors stopped while this is non-zero, so it must be visible outside.
  unsigned short int stale_vesc = 0;
  // why the control loop is refusing to move, see MotionBlocked. SOFT e-stop
  // only: the driver cannot see the hardware e-stops at all.
  unsigned short int motion_blocked = 0;
  // age of the last velocity command when the loop last looked, ms
  float cmd_age_ms = 0;
  // serial link health (Rover Pro): age of the last checksummed reply, ms
  // (-1 = none yet), and the count of good and bad-checksum replies
  float link_age_ms = -1;
  unsigned long rx_valid_frames = 0;
  unsigned long rx_bad_frames = 0;
  // frames sent to the board (Rover Pro), each one motor bytes + one request
  unsigned long tx_frames = 0;
  // Rover Pro register freshness, ms since the last reply carrying data
  // (-1 = never): the older of regs 2/4, of the flipper angle and pots, and
  // of the battery register the firmware profile reads
  float rpm_age_ms = -1;
  float flipper_age_ms = -1;
  float battery_age_ms = -1;
  // rpm_age_ms is within rpm_stale_ms and the link is up; when false the
  // RPM and linear/angular_vel are not a measurement of the current motion
  bool rpm_fresh = false;
  float rpm_stale_ms = 0;
  // Rover Pro: regs 24/26, battery section A/B voltage in ADC counts, and
  // their age in ms (-1 = never read); fresh = read within a few slow-poll
  // periods, link up
  long pro_battery_counts[2] = {-1, -1};
  float pro_battery_age_ms[2] = {-1, -1};
  bool pro_battery_fresh[2] = {false, false};
  // Rover Pro: reg 38, the dock's charger state (0xDADA = on the dock);
  // -1 = never read. Fresh = read within a few slow-poll periods, link up
  long pro_charger_state = -1;
  float pro_charger_age_ms = -1;
  bool pro_charger_fresh = false;
};
}  // namespace RoverRobotics
