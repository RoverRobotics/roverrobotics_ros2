#pragma once

#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/transform_stamped.hpp>


#include "protocol_pro.hpp"
#include "pro_monitors.hpp"
#include "pro_diagnostics.hpp"
#include "command_holds.hpp"
#include "protocol_zero_2.hpp"
#include "protocol_mini_2wd_serial.hpp"
#include "differential_robot.hpp"
#include "global_error_constants.hpp"

#include "eigen3/Eigen/Dense"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/node_options.hpp"
#include <rclcpp/rclcpp.hpp>
#include "rclcpp/time.hpp"
// rcpputils from Jazzy on; Humble only has the rcppmath name
#if __has_include("rcpputils/rolling_mean_accumulator.hpp")
#include "rcpputils/rolling_mean_accumulator.hpp"
namespace rover_rolling_mean = rcpputils;
#else
#include "rcppmath/rolling_mean_accumulator.hpp"
namespace rover_rolling_mean = rcppmath;
#endif
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"

// #include <librover/status_data.hpp>
using namespace std::chrono_literals;

using duration = std::chrono::nanoseconds;
namespace RoverRobotics {
/// This node supervises a Connection node and translates between low-level
/// commands and high-level commands.
class RobotDriver : public rclcpp::Node {
 public:
  RobotDriver();
  ~RobotDriver() override;

 private:
  // Default Values
  using RollingMeanAccumulator = rover_rolling_mean::RollingMeanAccumulator<double>;
  RollingMeanAccumulator linear_accumulator_;
  RollingMeanAccumulator angular_accumulator_;
  const std::string ROBOT_STATUS_TOPIC_DEFAULT_ = "/robot_status";
  const std::string DIAGNOSTICS_TOPIC_DEFAULT_ = "/diagnostics";
  const double DIAGNOSTICS_HZ_ = 5.0;
  const float ROBOT_STATUS_FREQUENCY_DEFAULT_ = 60.0;
  const std::string ROBOT_INFO_REQUEST_TOPIC_DEFAULT_ = "/robot_info/request";
  const std::string ROBOT_INFO_TOPIC_DEFAULT_ = "/robot_info";
  const std::string ROBOT_TYPE_DEFAULT_ = "NONE";
  const std::string DEVICE_PORT_DEFAULT_ = "NONE";
  const std::string COMM_TYPE_DEFAULT_ = "NONE";
  const std::string SPEED_TOPIC_DEFAULT_ = "/cmd_vel/managed";
  const std::string ESTOP_TRIGGER_TOPIC_DEFAULT_ = "/soft_estop/trigger";
  const std::string ESTOP_RESET_TOPIC_DEFAULT_ = "/soft_estop/reset";
  const std::string ESTOP_STATUS_TOPIC_DEFAULT_ = "/soft_estop/status";
  const std::string TRIM_TOPIC_DEFAULT_ = "/trim_event";
  const bool ESTOP_STATE_DEFAULT_ = false;
  const std::string CONTROL_MODE_DEFAULT_ = "INDEPENDENT_WHEEL";
  const float LINEAR_TOP_SPEED_DEFAULT_ = 0;   // 0 = no bound
  const float ANGULAR_TOP_SPEED_DEFAULT_ = 0;  // 0 = no bound
  /* Rover Pro: 2.5 m/s is the published top speed and also where the motor
   * byte saturates (125 + 2.5 * 50 = 250), so linear_top_speed is capped here */
  const double PRO_MAX_LINEAR_SPEED_ = 2.5;
  const double PRO_DEFAULT_ANGULAR_TOP_SPEED_ = 4.84;  // the pad's ceiling
  const double VELOCITY_PERIOD_S_ = 0.05;  // velocity_timer_
  const bool PUB_ODOM_TF_DEFAULT_ = false;
  const float GEAR_RATIO_DEFAULT_ = 1;
  const float MOTOR_POLE_PAIRS_DEFAULT_ = 15;
  const std::string SERIAL_NUMBER_DEFAULT_ = "";
  const float MAX_VELOCITY_STEP_DEFAULT_ = 0.75;
  const float CMD_VEL_TIMEOUT_DEFAULT_ = 0.3f;  // 300 ms
  // the VESCs need a few seconds after power-up before they put a frame on the bus
  const float BOOT_GRACE_DEFAULT_ = 5.0f;
  // below any deliberate stick input, above noise: the operator has let go
  const float ESTOP_RELEASE_DEADBAND_DEFAULT_ = 0.1f;
  const double REST_WHEEL_RPM_DEFAULT_ = 8.0;
  const double BRAKE_BAND_DUTY_DEFAULT_ = 0.0;
  const double BRAKE_BAND_RPM_DEFAULT_ = 0.0;
  const double RPM_PER_DUTY_DEFAULT_ = 330.0;
  const double RPM_PER_DUTY_MIN_ = 300.0;  // with the band on, outside this range = typo, band off
  const double RPM_PER_DUTY_MAX_ = 340.0;
  const double RELEASE_HOLD_S_DEFAULT_ = 0.0;
  const float WHEEL_TRIM_FL_DEFAULT_ = 1.0f;
  const float WHEEL_TRIM_FR_DEFAULT_ = 1.0f;
  const float WHEEL_TRIM_RL_DEFAULT_ = 1.0f;
  const float WHEEL_TRIM_RR_DEFAULT_ = 1.0f;
  const float PID_P_DEFAULT_ = 0;
  const float PID_I_DEFAULT_ = 0;
  const float PID_D_DEFAULT_ = 0;
  const float LIN_COVAR_DEFAULT = 0.05;
  const float YAW_COVAR_DEFAULT = 0.4;
  const float POSE_LIN_COVAR_DEFAULT = 0.1;
  const float POSE_YAW_COVAR_DEFAULT = 0.5;
  /* z, roll and pitch are not observable on a planar drive; a large value
   * tells a fusion node to ignore them rather than trust a zero */
  const double UNOBSERVED_COVARIANCE = 1e6;
  const float ROBOT_ODOM_FREQUENCY_DEFAULT_ = 30;
  Control::angular_scaling_params angular_scaling_params_ = {0, 0, 0, 0, 0};
  const float ANGULAR_SCALING_A_DEFAULT_ = 0;
  const float ANGULAR_SCALING_B_DEFAULT_ = 0;
  const float ANGULAR_SCALING_C_DEFAULT_ = 0;
  const float ANGULAR_SCALING_MIN_DEFAULT_ = 1;
  const float ANGULAR_SCALING_MAX_DEFAULT_ = 1;
  const float WHEEL_RADIUS_DEFAULT_ = 0.08255;
  const float WHEEL_BASE_DEFAULT_ = 0.28575;
  const float ROBOT_LENGTH_DEFAULT_ = 0.2159;
  // Battery calibration defaults
  const int BATTERY_CELLS_DEFAULT_ = 10;
  const float BATTERY_VOLTAGE_MULTIPLIER_DEFAULT_ = 1.0;
  const float BATTERY_MAX_CELL_VOLTAGE_DEFAULT_ = 4.2;
  const float BATTERY_MIN_CELL_VOLTAGE_DEFAULT_ = 3.4;
  // robot protocol pointer
  std::unique_ptr<BaseProtocolObject> robot_;
  // universal robot data structure
  robotData robot_data_ = {};
  Control::pid_gains pid_gains_ = {0, 0, 0};
  // ROS 2 PUB SUB (5,3)
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr
      speed_command_subscriber_;  // listen to cmd_vel inputs
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr
      trim_event_subscriber_;  // listen to trim event
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr
      estop_trigger_subscriber_;  // listen to estop trigger inputs
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr
      estop_reset_subscriber_;  // listen to estop reset inputs
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr
      robot_info__request_subscriber_;  // listen to robot_info request

  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr
      robot_info_publisher;  // publish robot_unique info
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr
      robot_status_publisher_;  // publish robot state
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      diagnostics_publisher_;   // why the robot will or will not move, for people
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  void publish_diagnostics();
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr
      odometry_publisher_;  // Odom Publisher
   rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr
      battery_soc_publisher_;  // Battery Status Publisher
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr
      joint_state_publisher_;  // per-wheel position and velocity
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr
      serial_number_publisher_;  // latched, published once at startup
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr
      estop_status_publisher_;  // latched, true while the estop is engaged
  /* Rover Pro firmware identification (see ProFirmwareInfo) */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr
      firmware_info_publisher_;  // latched, on resolve and on change
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr get_robot_info_service_;
  rclcpp::TimerBase::SharedPtr firmware_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      firmware_param_guard_;
  bool allow_unknown_firmware_ = false;
  bool updating_firmware_param_ = false;
  bool have_resolved_firmware_ = false;
  bool firmware_overdue_logged_ = false;
  unsigned long firmware_generation_seen_ = 0;
  unsigned long firmware_changes_seen_ = 0;
  ProFirmwareInfo last_firmware_;
  std::string poll_plan_logged_;  // the last poll plan written to the log
  unsigned long odom_stale_rpm_skips_ = 0;  // odometry ticks with an old RPM
  unsigned int odom_stale_rpm_run_ = 0;     // ... in a row
  /* FW 20004+: parameter bridge, firmware closed loop, telemetry */
  ProControlMode pro_control_mode_ = PRO_OPEN_LOOP;
  bool pro_control_mode_auto_ = false;  // control_mode auto (by firmware layout)
  bool allow_firmware_param_save_ = false;
  bool allow_firmware_protection_params_ = false;
  ProHostFeedforward host_ff_;
  double host_pid_[3] = {0, 0, 0};  // motor_control_p/i/d_gain
  bool updating_fw_params_ = false;  // the driver is setting fw.* itself
  bool fw_ranges_from_board_ = false;
  std::array<long, PRO_FW_PARAM_COUNT> fw_declared_min_{};
  std::array<long, PRO_FW_PARAM_COUNT> fw_declared_max_{};
  unsigned long board_ready_seen_ = 0;
  unsigned long board_gate_closures_seen_ = 0;  // ProBoardInfo::gate_closures
  bool board_was_ready_ = false;
  std::string board_reason_logged_;
  std::string board_sync_error_logged_;
  std::string board_mode_error_logged_;
  std::string board_mode_source_logged_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_fw_params_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr factory_reset_fw_params_service_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr
      controller_state_publisher_;  // ~/controller_state, layout in the .cpp
  rclcpp::TimerBase::SharedPtr controller_state_timer_;
  rclcpp::TimerBase::SharedPtr controller_diagnostics_timer_;
  const double CONTROLLER_STATE_HZ_ = 20.0;
  const double CONTROLLER_DIAGNOSTICS_HZ_ = 1.0;
  /* firmware_closed_loop | host_closed_loop | open_loop, plus the legacy
   * OPEN_LOOP / INDEPENDENT_WHEEL / closed_loop / TRACTION_CONTROL names */
  static bool parse_pro_control_mode(const std::string &name, ProControlMode &mode);
  void setup_pro_fw_params();
  void setup_fw_layout_params(const std::map<std::string, rclcpp::ParameterValue> &given,
                              const std::array<long, PRO_FW_PARAM_COUNT> &default_012e,
                              const std::array<long, PRO_FW_PARAM_COUNT> &default_0130);
  void reflect_fw_targets(const ProBoardInfo &b);
  static std::string fw_profile_text(const rclcpp::ParameterValue &v);
  bool fw_reflect_pending_ = false;  // fw.* to be set from the board's targets
  void declare_fw_param(int id, long value, long lo, long hi, bool redeclare);
  rcl_interfaces::msg::SetParametersResult on_pro_parameters(
      const std::vector<rclcpp::Parameter> &params);
  void board_tick(ProProtocolObject *pro);
  void publish_controller_state();
  void publish_controller_diagnostics();
  ProProtocolObject *pro_robot();
  /* Rover Pro open-loop honesty: tracking/stall monitor (every mode, report
   * only unless stall_action is "stop"), open-loop kS, Nav2 guard */
  ProTrackingMonitor tracking_monitor_;
  rclcpp::TimerBase::SharedPtr monitor_timer_;
  rclcpp::TimerBase::SharedPtr nav2_timer_;
  const double MONITOR_HZ_ = 20.0;
  bool stall_stop_ = false;      // stall_action "stop"
  bool open_loop_ff_ = false;    // open_loop_ff
  std::vector<std::string> nav2_node_patterns_;
  std::vector<std::string> nav2_check_topics_;
  std::vector<std::string> nav2_publishers_;  // matching publishers, last check
  std::string nav2_warned_;                   // the set last logged
  double monitor_logged_s_[2][2] = {{-1e9, -1e9}, {-1e9, -1e9}};  // [kind][side]
  const double MONITOR_LOG_PERIOD_S_ = 5.0;
  /* FW 20007 (reg 100 bits 9/10): fan chip, battery-trip back-off, I2C2 jobs;
   * each its own /diagnostics status at 1 Hz */
  ProThermalMonitor thermal_monitor_;
  ProBatteryTripMonitor battery_trip_monitor_;
  ProI2c2Monitor i2c2_monitor_;
  /* BatteryState.percentage: SMBus SOC when valid, else the reg 24 map */
  ProBatterySoc battery_soc_;
  /* regs 24/26 V per count (battery_volts_per_count_a/_b) */
  ProBatteryCalibration battery_calibration_;
  std::string battery_pct_source_;  // the source last logged
  /* firmware_closed_loop bytes per m/s, 0 = 50 with fw.sp_scale as configured */
  double pro_bytes_per_mps_ = 0.0;
  bool param_migrated_logged_ = false;
  void publish_board_20007_diagnostics(const ProBoardInfo &b,
                                       diagnostic_msgs::msg::DiagnosticArray &array);
  void setup_pro_monitors();
  /* Rover Pro split /diagnostics ("rover_pro: link" ... "rover_pro: polling"),
   * see pro_diagnostics.hpp; the legacy "roverrobotics_driver: drivetrain" /
   * "firmware controller" / thermal / battery protection / i2c2 statuses stay
   * while diagnostics_legacy is true */
  ProDiagnostics pro_diag_;
  rclcpp::TimerBase::SharedPtr pro_diag_timer_;
  bool diagnostics_legacy_ = true;
  double pro_diag_port_check_s_ = 5.0;
  double pro_diag_port_checked_s_ = -1e9;
  std::vector<ProPortUser> pro_port_users_;
  bool pro_port_users_checked_ = false;
  double pro_diag_teleop_checked_s_ = -1e9;
  ProTeleopInfo pro_teleop_;
  unsigned long odom_published_ = 0;
  void setup_pro_diagnostics();
  void publish_pro_diagnostics();
  void monitor_tick();
  void nav2_tick();
  /* the board runs open loop (resolved firmware) */
  bool pro_open_loop_active();
  void setup_pro_firmware_interface();
  void firmware_tick();
  void publish_firmware_info(const ProFirmwareInfo &info);
  std::unique_ptr<tf2_ros::TransformBroadcaster> odom_tf_pub; // Odom TF Broadcaster

  // Timepoint / Timer
  rclcpp::Time odom_prev_time_;
  rclcpp::TimerBase::SharedPtr odometry_timer_;
  rclcpp::TimerBase::SharedPtr robot_status_timer_;

  // configurable variables
  std::string speed_topic_;
  std::string estop_trigger_topic_;
  std::string estop_reset_topic_;
  std::string estop_status_topic_;
  std::string robot_status_topic_;
  std::string diagnostics_topic_;
  float robot_status_frequency_;
  std::string robot_info_request_topic_;
  std::string robot_info_topic_;
  std::string robot_type_;
  std::string trim_topic_;
  std::string device_port_;
  std::string comm_type_;
  float wheel_radius_;
  float wheel_base_;
  float robot_length_;
  float gear_ratio_;
  float motor_pole_pairs_;
  std::string serial_number_;

  /* per-wheel joint state. Only the four-driven-wheel robots have the
   * fl/fr/rl/rr_wheel_to_chassis joints, so this stays off elsewhere. */
  /* integrated pose. Members rather than function statics so they can be
   * reset at runtime and are not shared between composed instances. */
  double pos_x_ = 0.0;
  double pos_y_ = 0.0;
  double theta_ = 0.0;
  double last_odom_time_ = 0.0;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_odometry_subscriber_;

  bool publish_joint_states_ = false;
  double wheel_angle_[4] = {0.0, 0.0, 0.0, 0.0};
  void publish_joint_states(double dt);
  float wheel_trim_fl_;
  float wheel_trim_fr_;
  float wheel_trim_rl_;
  float wheel_trim_rr_;
  float max_velocity_step_;
  std::string odom_topic_;

  // odom
  double odometry_frequency_;
  bool pub_odom_tf_;
  std::string odom_frame_id_;
  std::string odom_child_frame_id_;

  // others
  int motors_id_[4] = {1, 2, 3, 4};
  bool estop_state_;
  std::string control_mode_name_;
  Control::robot_motion_mode_t control_mode_;
  float linear_covariance;
  float yaw_covariance;
  float pose_linear_covariance;
  float pose_yaw_covariance;
  double linear_top_speed_;
  double angular_top_speed_;
  // Battery calibration
  int battery_cells_;
  float battery_voltage_multiplier_;
  float battery_max_cell_voltage_;
  float battery_min_cell_voltage_;

  double target_linear_velocity_  = 0.0;
  double last_linear_velocity_ = 0.0;
  double last_incoming_angular_z_ = 0.0;
  /* Rover Pro flipper, cmd_vel angular.y; see velocity_event_callback() */
  double target_flipper_ = 0.0;
  double last_angular_velocity_ = 0.0;  // Rover Pro, after the ramp
  /* Rover Pro: the board has stopped answering after having answered */
  bool link_down_ = false;
  /* Rover Pro: set by librover's link monitor thread (on_pro_link_change),
   * so a link loss is logged and gated even while this executor is busy */
  std::atomic<bool> pro_link_down_{false};
  /* set by the link monitor on every loss, taken by the next control tick, so
   * a loss shorter than the tick still closes the resume gate */
  std::atomic<bool> pro_link_drop_seen_{false};
  /* the resume gate (after a link loss or board restart: commands ignored
   * until a zero one), the stall hold (stall_action "stop": until the command
   * returns to 0) and the e-stop hold (until the control is centred); every
   * one also clears after cmd_vel_timeout_sec without a command */
  CommandHolds holds_;
  rclcpp::Time link_reminder_time_{0, 0, RCL_STEADY_TIME};
  void on_pro_link_change(bool up, long age_ms);

  double cmd_vel_timeout_sec_;
  double boot_grace_sec_;
  double estop_release_deadband_;
  bool first_data_seen_ = false;
  rclcpp::Time node_start_time_;
  /* steady clock so a wall-clock jump (NTP at boot) can't defeat the timeout */
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  float rest_wheel_rpm_;
  float brake_band_duty_;
  float brake_band_rpm_;
  float rpm_per_duty_;
  float release_hold_s_;
  float ff_rpm_per_duty_;
  float ff_static_duty_;
  float ff_turn_duty_;
  float wheel_speed_filter_;
  bool use_tachometer_speed_;
  float low_speed_trust_rpm_;
  float ff_calibration_voltage_;
  float ff_correction_decay_;
  bool ff_correction_release_;
  float max_linear_acceleration_;
  float max_angular_acceleration_;
  double max_angular_deceleration_ = 0.0;  // Pro: rad/s^2 when a turn slows or reverses, 0 = unlimited
  double turn_traction_factor_ = 0.61;  // Pro: real yaw / track-speed yaw (4WD 0.61, tracks ~0.98)
  bool turn_compensation_ = false;      // Pro: divide angular.z by turn_traction_factor_
  double max_turn_side_speed_ = 0.0;    // Pro: cap of the turning part per side, m/s (0 = off)
  double turn_compensation_fade_speed_ = 0.0;  // Pro: compensation fades out by this |linear|, m/s
  double side_accel_limit_ = 0.0;       // Pro: turn-first side ramp, m/s^2 (0 = off)
  double side_decel_limit_ = 0.0;
  bool brake_momentum_carry_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  rclcpp::TimerBase::SharedPtr velocity_timer_;

  void watchdog_tick();

  /**
   * @brief True when the robot has sent data. Before the first frame it waits out
   * boot_grace_sec instead of treating silence as fatal; after that, and after any
   * later loss, it reports the fault as before.
   */
  bool robot_data_ready();

  void publish_ramped_velocity();

  /**
   * @brief Ros2 Velocity Callback
   *
   * @param msg Twist Msg containing linear x y z and angular x y z
   */
  void velocity_event_callback(geometry_msgs::msg::Twist::ConstSharedPtr msg);
  /**
   * @brief Trim Topic Event Callback
   *
   * @param msg Float value of trim delta to update
   */
  void trim_event_callback(std_msgs::msg::Float32::ConstSharedPtr &msg);
  /**
   * @brief Estop Trigger Topic Event Callback
   *
   * @param msg Bool msg to turn on Estop only (True = Estop On; False DO
   * NOTHING)
   */
  void estop_trigger_event_callback(std_msgs::msg::Bool::ConstSharedPtr &msg);
  /**
   * @brief Estop Reset Topic Event Callback
   *
   * @param msg Bool msg to turn off Estop Only (True = Estop Off; False DO
   * NOTHING)
   */
  void estop_reset_event_callback(std_msgs::msg::Bool::ConstSharedPtr &msg);
  void publish_estop_status();
  /* float/double parameter that also accepts an integer in the YAML (8 as well as 8.0) */
  double declare_number_(const std::string &name, double default_value);
  bool halted_ = true;
  /**
   * @brief Robot Unique Info Request Topic Event Callback
   *
   * @param msg Bool msg if you want robot unique informations (True= send msg;
   * False Do nothing)
   */
  void robot_info_request_callback(std_msgs::msg::Bool::ConstSharedPtr &msg);
  /**
   * @brief Publish robot status at an interval
   *
   */
  void publish_robot_status();
  /**
   * @brief Publish robot info when robot_info_request contains the correct msg
   *
   */
  void publish_robot_info();
  /**
   * @brief Publish odom at an interval
   *
   */
  void update_odom();
};
}  // namespace RoverRobotics
