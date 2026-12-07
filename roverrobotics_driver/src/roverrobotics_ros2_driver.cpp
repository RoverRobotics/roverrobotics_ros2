#include <cmath>
#include <limits>
#include "roverrobotics_ros2_driver.hpp"
using namespace RoverRobotics;
#include <iostream>

double inMin = 750.0;
double inMax = 970.0;
double outMin = 0.0;
double outMax = 100.0;
/* 0 or less leaves the axis unbounded */
static double clamp_top_speed(double v, double limit)
{
  if (limit <= 0.0) return v;
  return std::max(-limit, std::min(limit, v));
}
/* One step from current toward target. A step away from zero is at most up, a
 * step toward zero at most down (0 or less = unlimited), and a reversal stops
 * at zero first so it accelerates again from rest. */
static double ramp_toward(double current, double target, double up, double down)
{
  const bool speeding_up = (current >= 0.0 && target > current) ||
                           (current <= 0.0 && target < current);
  const double limit = speeding_up ? up : down;
  double next = target;
  if (limit > 0.0) next = current + std::max(-limit, std::min(limit, target - current));
  if (!speeding_up && current != 0.0 && (next > 0.0) != (current > 0.0)) next = 0.0;
  return next;
}

double mapValue(double x, double inMin, double inMax, double outMin, double outMax)
{
  if (x<inMin){
    return 0.0;
  }
  else
  {
    return outMin + (x-inMin)*(outMax-outMin)/(inMax-inMin);
  }
}

RobotDriver::RobotDriver() : Node("roverrobotics", rclcpp::NodeOptions().use_intra_process_comms(false)), linear_accumulator_(10),
  angular_accumulator_(10){
  RCLCPP_INFO(get_logger(), "Starting Rover Driver node");
  // Robot
  robot_status_topic_ =
      declare_parameter("robot_status_topic", ROBOT_STATUS_TOPIC_DEFAULT_);
  diagnostics_topic_ =
      declare_parameter("diagnostics_topic", DIAGNOSTICS_TOPIC_DEFAULT_);
  robot_status_frequency_ = declare_number_("robot_status_frequency",
                                              ROBOT_STATUS_FREQUENCY_DEFAULT_);
  robot_info_request_topic_ = declare_parameter(
      "robot_info_request_topic", ROBOT_INFO_REQUEST_TOPIC_DEFAULT_);
  robot_info_topic_ =
      declare_parameter("robot_info_topic", ROBOT_INFO_TOPIC_DEFAULT_);
  robot_type_ = declare_parameter("robot_type", ROBOT_TYPE_DEFAULT_);
  device_port_ = declare_parameter("device_port", DEVICE_PORT_DEFAULT_);
  comm_type_ = declare_parameter("comm_type", COMM_TYPE_DEFAULT_);
  wheel_radius_ = declare_number_("wheel_radius", WHEEL_RADIUS_DEFAULT_);
  wheel_base_ = declare_number_("wheel_base", WHEEL_BASE_DEFAULT_);
  robot_length_ = declare_number_("robot_length", ROBOT_LENGTH_DEFAULT_);
  gear_ratio_ = declare_number_("gear_ratio", GEAR_RATIO_DEFAULT_);
  motor_pole_pairs_ = declare_number_("motor_pole_pairs", MOTOR_POLE_PAIRS_DEFAULT_);
  serial_number_ = declare_parameter("serial_number", SERIAL_NUMBER_DEFAULT_);
  wheel_trim_fl_ = declare_number_("wheel_trim_fl", WHEEL_TRIM_FL_DEFAULT_);
  wheel_trim_fr_ = declare_number_("wheel_trim_fr", WHEEL_TRIM_FR_DEFAULT_);
  wheel_trim_rl_ = declare_number_("wheel_trim_rl", WHEEL_TRIM_RL_DEFAULT_);
  wheel_trim_rr_ = declare_number_("wheel_trim_rr", WHEEL_TRIM_RR_DEFAULT_);

  speed_topic_ = declare_parameter("speed_topic", SPEED_TOPIC_DEFAULT_);
  estop_trigger_topic_ =
      declare_parameter("estop_trigger_topic", ESTOP_TRIGGER_TOPIC_DEFAULT_);
  estop_reset_topic_ =
      declare_parameter("estop_reset_topic", ESTOP_RESET_TOPIC_DEFAULT_);
  estop_status_topic_ =
      declare_parameter("estop_status_topic", ESTOP_STATUS_TOPIC_DEFAULT_);
  trim_topic_ = declare_parameter("trim_topic", TRIM_TOPIC_DEFAULT_);
  estop_state_ = declare_parameter("estop_state", ESTOP_STATE_DEFAULT_);
  control_mode_name_ = declare_parameter("control_mode", CONTROL_MODE_DEFAULT_);
  linear_top_speed_ =
      declare_number_("linear_top_speed", LINEAR_TOP_SPEED_DEFAULT_);
  angular_top_speed_ =
      declare_number_("angular_top_speed", ANGULAR_TOP_SPEED_DEFAULT_);
  /* Pro only: false lifts both top-speed ceilings (for tuning runs); the motor bytes
   * still saturate at full duty in librover */
  const bool speed_ceiling_enabled =
      robot_type_ != "pro" || declare_parameter("speed_ceiling_enabled", true);
  if (!speed_ceiling_enabled) {
    linear_top_speed_ = 0.0;
    angular_top_speed_ = 0.0;
    RCLCPP_WARN(get_logger(), "speed_ceiling_enabled is false: no linear or angular "
                              "top speed, only full motor duty limits the command");
  } else if (robot_type_ == "pro") {
    /* unset must not mean unbounded on the Pro */
    if (!(linear_top_speed_ > 0.0) || linear_top_speed_ > PRO_MAX_LINEAR_SPEED_) {
      RCLCPP_WARN(get_logger(), "linear_top_speed %.2f out of (0, %.1f], using %.1f",
                  linear_top_speed_, PRO_MAX_LINEAR_SPEED_, PRO_MAX_LINEAR_SPEED_);
      linear_top_speed_ = PRO_MAX_LINEAR_SPEED_;
    }
    if (!(angular_top_speed_ > 0.0)) {
      RCLCPP_WARN(get_logger(), "angular_top_speed %.2f not set, using %.2f",
                  angular_top_speed_, PRO_DEFAULT_ANGULAR_TOP_SPEED_);
      angular_top_speed_ = PRO_DEFAULT_ANGULAR_TOP_SPEED_;
    }
  }
  double gains[3] = {declare_number_("motor_control_p_gain", PID_P_DEFAULT_),
                     declare_number_("motor_control_i_gain", PID_I_DEFAULT_),
                     declare_number_("motor_control_d_gain", PID_D_DEFAULT_)};
  /* the same check as a run-time set: finite and >= 0, else the default */
  const float gain_defaults[3] = {PID_P_DEFAULT_, PID_I_DEFAULT_, PID_D_DEFAULT_};
  for (int k = 0; k < 3; k++) {
    if (!std::isfinite(gains[k]) || gains[k] < 0.0) {
      RCLCPP_ERROR(get_logger(), "motor_control_%c_gain %f must be a finite number >= 0, "
                   "using %.4f", "pid"[k], gains[k], gain_defaults[k]);
      gains[k] = gain_defaults[k];
    }
  }
  float pi_p_ = static_cast<float>(gains[0]);
  float pi_i_ = static_cast<float>(gains[1]);
  float pi_d_ = static_cast<float>(gains[2]);
  linear_covariance = declare_number_("linear_covariance", LIN_COVAR_DEFAULT);
  yaw_covariance = declare_number_("yaw_covariance", YAW_COVAR_DEFAULT);
  pose_linear_covariance =
      declare_number_("pose_linear_covariance", POSE_LIN_COVAR_DEFAULT);
  pose_yaw_covariance =
      declare_number_("pose_yaw_covariance", POSE_YAW_COVAR_DEFAULT);

  max_velocity_step_ = declare_number_("max_velocity_step", MAX_VELOCITY_STEP_DEFAULT_);
  /* the stop on silence, and the release of the resume gate, the stall hold
   * and the e-stop hold, depend on these two: a NaN or too short timeout would
   * let a continuous stream look like silence, a deadband of 0 or a large one
   * would make no command, or every command, count as zero */
  cmd_vel_timeout_sec_ = declare_number_("cmd_vel_timeout_sec", CMD_VEL_TIMEOUT_DEFAULT_);
  if (!cmd_timeout_valid(cmd_vel_timeout_sec_)) {
    RCLCPP_ERROR(get_logger(), "cmd_vel_timeout_sec %f out of [%.1f, %.1f] s, using %.1f",
                 cmd_vel_timeout_sec_, CMD_TIMEOUT_MIN_S, CMD_TIMEOUT_MAX_S,
                 CMD_VEL_TIMEOUT_DEFAULT_);
    cmd_vel_timeout_sec_ = CMD_VEL_TIMEOUT_DEFAULT_;
  }
  boot_grace_sec_ = declare_number_("boot_grace_sec", BOOT_GRACE_DEFAULT_);
  estop_release_deadband_ =
      declare_number_("estop_release_deadband", ESTOP_RELEASE_DEADBAND_DEFAULT_);
  if (!release_deadband_valid(estop_release_deadband_)) {
    RCLCPP_ERROR(get_logger(), "estop_release_deadband %f out of [%.3f, %.1f], using %.1f",
                 estop_release_deadband_, RELEASE_DEADBAND_MIN, RELEASE_DEADBAND_MAX,
                 ESTOP_RELEASE_DEADBAND_DEFAULT_);
    estop_release_deadband_ = ESTOP_RELEASE_DEADBAND_DEFAULT_;
  }
  holds_ = CommandHolds(estop_release_deadband_, steady_clock_.now().seconds());
  node_start_time_ = steady_clock_.now();
  double rest_wheel_rpm = declare_number_("rest_wheel_rpm", REST_WHEEL_RPM_DEFAULT_);
  if (!std::isfinite(rest_wheel_rpm) || rest_wheel_rpm <= 0.0 || rest_wheel_rpm > 30.0) {
    RCLCPP_ERROR(get_logger(), "rest_wheel_rpm %f out of (0, 30], using %.1f",
                 rest_wheel_rpm, REST_WHEEL_RPM_DEFAULT_);
    rest_wheel_rpm = REST_WHEEL_RPM_DEFAULT_;
  }
  rest_wheel_rpm_ = static_cast<float>(rest_wheel_rpm);
  double brake_band_duty = declare_number_("brake_band_duty", BRAKE_BAND_DUTY_DEFAULT_);
  double brake_band_rpm = declare_number_("brake_band_rpm", BRAKE_BAND_RPM_DEFAULT_);
  double rpm_per_duty = declare_number_("rpm_per_duty", RPM_PER_DUTY_DEFAULT_);
  if (!std::isfinite(brake_band_duty) || brake_band_duty < 0.0 || brake_band_duty > 0.5 ||
      !std::isfinite(brake_band_rpm) || brake_band_rpm < 0.0 ||
      !std::isfinite(rpm_per_duty) || rpm_per_duty <= 0.0 ||
      (brake_band_duty > 0.0 &&
       (rpm_per_duty < RPM_PER_DUTY_MIN_ || rpm_per_duty > RPM_PER_DUTY_MAX_))) {
    RCLCPP_ERROR(get_logger(), "brake band %f/%f/%f invalid, braking band off",
                 brake_band_duty, brake_band_rpm, rpm_per_duty);
    brake_band_duty = BRAKE_BAND_DUTY_DEFAULT_;
    brake_band_rpm = BRAKE_BAND_RPM_DEFAULT_;
    rpm_per_duty = RPM_PER_DUTY_DEFAULT_;
  }
  brake_band_duty_ = static_cast<float>(brake_band_duty);
  brake_band_rpm_ = static_cast<float>(brake_band_rpm);
  rpm_per_duty_ = static_cast<float>(rpm_per_duty);
  double release_hold_s = declare_number_("release_hold_s", RELEASE_HOLD_S_DEFAULT_);
  if (!std::isfinite(release_hold_s) || release_hold_s < 0.0 || release_hold_s > 1.0) {
    RCLCPP_ERROR(get_logger(), "release_hold_s %f out of [0, 1], using %.1f",
                 release_hold_s, RELEASE_HOLD_S_DEFAULT_);
    release_hold_s = RELEASE_HOLD_S_DEFAULT_;
  }
  release_hold_s_ = static_cast<float>(release_hold_s);
  double ff_rpm_per_duty = declare_number_("ff_rpm_per_duty", 0.0);
  double ff_static_duty = declare_number_("ff_static_duty", 0.0);
  double ff_turn_duty = declare_number_("ff_turn_duty", 0.0);
  double wheel_speed_filter = declare_number_("wheel_speed_filter", 0.0);
  if (!std::isfinite(ff_rpm_per_duty) || ff_rpm_per_duty < 0.0 ||
      !std::isfinite(ff_static_duty) || ff_static_duty < 0.0 || ff_static_duty > 0.2 ||
      !std::isfinite(ff_turn_duty) || ff_turn_duty < 0.0 || ff_turn_duty > 0.3) {
    RCLCPP_ERROR(get_logger(), "feedforward %f/%f/%f invalid, feedforward off",
                 ff_rpm_per_duty, ff_static_duty, ff_turn_duty);
    ff_rpm_per_duty = ff_static_duty = ff_turn_duty = 0.0;
  }
  if (!std::isfinite(wheel_speed_filter) || wheel_speed_filter < 0.0 || wheel_speed_filter > 0.95) {
    RCLCPP_ERROR(get_logger(), "wheel_speed_filter %f out of [0, 0.95], filter off", wheel_speed_filter);
    wheel_speed_filter = 0.0;
  }
  ff_rpm_per_duty_ = static_cast<float>(ff_rpm_per_duty);
  ff_static_duty_ = static_cast<float>(ff_static_duty);
  ff_turn_duty_ = static_cast<float>(ff_turn_duty);
  wheel_speed_filter_ = static_cast<float>(wheel_speed_filter);
  use_tachometer_speed_ = declare_parameter("use_tachometer_speed", false);
  double low_speed_trust_rpm = declare_number_("low_speed_trust_rpm", 0.0);
  if (!std::isfinite(low_speed_trust_rpm) || low_speed_trust_rpm < 0.0 || low_speed_trust_rpm > 50.0) {
    RCLCPP_ERROR(get_logger(), "low_speed_trust_rpm %f out of [0, 50], off", low_speed_trust_rpm);
    low_speed_trust_rpm = 0.0;
  }
  low_speed_trust_rpm_ = static_cast<float>(low_speed_trust_rpm);
  double ff_calibration_voltage = declare_number_("ff_calibration_voltage", 0.0);
  if (!std::isfinite(ff_calibration_voltage) || ff_calibration_voltage < 0.0 ||
      (ff_calibration_voltage > 0.0 && (ff_calibration_voltage < 20.0 || ff_calibration_voltage > 60.0))) {
    RCLCPP_ERROR(get_logger(), "ff_calibration_voltage %f invalid (0 or 20-60), compensation off", ff_calibration_voltage);
    ff_calibration_voltage = 0.0;
  }
  ff_calibration_voltage_ = static_cast<float>(ff_calibration_voltage);
  double ff_correction_decay = declare_number_("ff_correction_decay", 0.0);
  if (!std::isfinite(ff_correction_decay) || ff_correction_decay < 0.0 ||
      (ff_correction_decay > 0.0 && (ff_correction_decay < 0.9 || ff_correction_decay > 1.0))) {
    RCLCPP_ERROR(get_logger(), "ff_correction_decay %f invalid (0 or 0.9-1.0), using the standard decay", ff_correction_decay);
    ff_correction_decay = 0.0;
  }
  ff_correction_decay_ = static_cast<float>(ff_correction_decay);
  ff_correction_release_ = declare_parameter("ff_correction_release", false);
  double max_linear_acceleration = declare_number_("max_linear_acceleration", 0.0);
  if (!std::isfinite(max_linear_acceleration) || max_linear_acceleration < 0.0) {
    RCLCPP_ERROR(get_logger(), "max_linear_acceleration %f invalid, using the built-in limit", max_linear_acceleration);
    max_linear_acceleration = 0.0;
  }
  max_linear_acceleration_ = static_cast<float>(max_linear_acceleration);
  double max_angular_acceleration = declare_number_("max_angular_acceleration", 0.0);
  if (!std::isfinite(max_angular_acceleration) || max_angular_acceleration < 0.0) {
    RCLCPP_ERROR(get_logger(), "max_angular_acceleration %f invalid, using the built-in limit", max_angular_acceleration);
    max_angular_acceleration = 0.0;
  }
  max_angular_acceleration_ = static_cast<float>(max_angular_acceleration);
  max_angular_deceleration_ = declare_number_("max_angular_deceleration", 0.0);
  if (!std::isfinite(max_angular_deceleration_) || max_angular_deceleration_ < 0.0) max_angular_deceleration_ = 0.0;
  brake_momentum_carry_ = declare_parameter("brake_momentum_carry", false);
  
  linear_accumulator_ = RollingMeanAccumulator(10);
  angular_accumulator_ = RollingMeanAccumulator(10);
  // Odom
  pub_odom_tf_ = declare_parameter("publish_tf", PUB_ODOM_TF_DEFAULT_);
  odom_topic_ = declare_parameter("odom_topic", "/odom_raw");
  odometry_frequency_ =
      declare_number_("odometry_frequency", ROBOT_ODOM_FREQUENCY_DEFAULT_);
  odom_frame_id_ = declare_parameter("odom_frame_id", "odom");
  odom_child_frame_id_ =
      declare_parameter("odom_child_frame_id", "base_link");
  // Angular Scaling params
  angular_scaling_params_.a_coef =
      declare_number_("angular_a_coef", ANGULAR_SCALING_A_DEFAULT_);
  angular_scaling_params_.b_coef =
      declare_number_("angular_b_coef", ANGULAR_SCALING_B_DEFAULT_);
  angular_scaling_params_.c_coef =
      declare_number_("angular_c_coef", ANGULAR_SCALING_C_DEFAULT_);
  angular_scaling_params_.min_scale_val =
      declare_number_("angular_min_scale", ANGULAR_SCALING_MIN_DEFAULT_);
  angular_scaling_params_.max_scale_val =
      declare_number_("angular_max_scale", ANGULAR_SCALING_MAX_DEFAULT_);
  // Battery calibration
  battery_cells_ = declare_parameter("battery_cells", BATTERY_CELLS_DEFAULT_);
  battery_voltage_multiplier_ = declare_parameter("battery_voltage_multiplier", BATTERY_VOLTAGE_MULTIPLIER_DEFAULT_);
  battery_max_cell_voltage_ = declare_parameter("battery_max_cell_voltage", BATTERY_MAX_CELL_VOLTAGE_DEFAULT_);
  battery_min_cell_voltage_ = declare_parameter("battery_min_cell_voltage", BATTERY_MIN_CELL_VOLTAGE_DEFAULT_);
  // Finished getting all parameters
  RCLCPP_INFO(get_logger(),
              "Robot type is Rover %s over %s", robot_type_.c_str(), comm_type_.c_str());
  RCLCPP_INFO(get_logger(), "Receiving velocity command from %s", speed_topic_.c_str());
  if (estop_state_)
    RCLCPP_INFO(get_logger(), "Estop state is currently active");
  else
    RCLCPP_INFO(get_logger(), "Estop state is currently inactive");

  RCLCPP_INFO(get_logger(), "Receiving Estop activation at %s", estop_trigger_topic_.c_str());
  RCLCPP_INFO(get_logger(), "Receiving Estop deactivation at %s", estop_reset_topic_.c_str());
  RCLCPP_INFO(get_logger(), "Publishing Estop status at %s", estop_status_topic_.c_str());
 
  
  // Init Sub
  speed_command_subscriber_ = create_subscription<geometry_msgs::msg::Twist>(
      speed_topic_, rclcpp::QoS(1),
      [=](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        velocity_event_callback(msg);
      });
  trim_event_subscriber_ = create_subscription<std_msgs::msg::Float32>(
      trim_topic_, rclcpp::QoS(3),
      [=](std_msgs::msg::Float32::ConstSharedPtr msg) {
        trim_event_callback(msg);
      });
  estop_trigger_subscriber_ = create_subscription<std_msgs::msg::Bool>(
      estop_trigger_topic_, rclcpp::QoS(2),
      [=](std_msgs::msg::Bool::ConstSharedPtr msg) {
        estop_trigger_event_callback(msg);
      });
  estop_reset_subscriber_ = create_subscription<std_msgs::msg::Bool>(
      estop_reset_topic_, rclcpp::QoS(2),
      [=](std_msgs::msg::Bool::ConstSharedPtr msg) {
        estop_reset_event_callback(msg);
      });
  reset_odometry_subscriber_ = create_subscription<std_msgs::msg::Empty>(
      "~/reset_odometry", rclcpp::QoS(1),
      [=](std_msgs::msg::Empty::ConstSharedPtr) {
        pos_x_ = 0.0;
        pos_y_ = 0.0;
        theta_ = 0.0;
        RCLCPP_INFO(get_logger(), "Odometry pose reset to zero");
      });

  robot_info__request_subscriber_ = create_subscription<std_msgs::msg::Bool>(
      robot_info_request_topic_, rclcpp::QoS(2),
      [=](std_msgs::msg::Bool::ConstSharedPtr msg) {
        robot_info_request_callback(msg);
      });

  // Init Pub

  /* latched: the Pro re-publishes it once the firmware is identified, and a
   * subscriber that starts later still gets the last one */
  robot_info_publisher = create_publisher<std_msgs::msg::Float32MultiArray>(
      robot_info_topic_, rclcpp::QoS(1).transient_local());
  robot_status_publisher_ = create_publisher<std_msgs::msg::Float32MultiArray>(
      robot_status_topic_, rclcpp::QoS(31));
  diagnostics_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      diagnostics_topic_, rclcpp::QoS(10));
  diagnostics_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / DIAGNOSTICS_HZ_),
      [=]() { publish_diagnostics(); });
  battery_soc_publisher_ = create_publisher<sensor_msgs::msg::BatteryState>(
      "rover_" + robot_type_ + "/battery_status", rclcpp::QoS(10));
  if (pub_odom_tf_) {
     RCLCPP_INFO(get_logger(),
                "Publishing Robot TF on %s at %.2Fhz", odom_topic_.c_str(),
                odometry_frequency_);
  }
  odom_tf_pub = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  joint_state_publisher_ =
      create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
  /* transient_local so a subscriber that starts later still receives it */
  estop_status_publisher_ = create_publisher<std_msgs::msg::Bool>(
      estop_status_topic_, rclcpp::QoS(1).transient_local());
  serial_number_publisher_ = create_publisher<std_msgs::msg::String>(
      "rover_" + robot_type_ + "/serial_number",
      rclcpp::QoS(1).transient_local());
  {
    std_msgs::msg::String serial_msg;
    serial_msg.data = serial_number_;
    serial_number_publisher_->publish(serial_msg);
    if (serial_number_.empty()) {
      RCLCPP_WARN(get_logger(),
                  "serial_number is not set; publishing an empty string on "
                  "rover_%s/serial_number. Set it in the robot config.",
                  robot_type_.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Serial number: %s", serial_number_.c_str());
    }
  }
  odometry_publisher_ =
        create_publisher<nav_msgs::msg::Odometry>(odom_topic_, rclcpp::QoS(4));

  odometry_timer_ =
        create_wall_timer(1s / odometry_frequency_, [=]() { update_odom(); });
  robot_status_timer_ = create_wall_timer(1s / robot_status_frequency_,
                                          [=]() { publish_robot_status(); });
  RCLCPP_INFO(
      get_logger(),
      "Publishing Robot status on %s at %.2Fhz",
      robot_status_topic_.c_str(), robot_status_frequency_);


  // Init Pid
  if (robot_type_ == "pro") {
    /* the Pro has three modes; the board's own controller needs FW 20004+.
     * "auto" (the shipped value): firmware_closed_loop on FW 20009, open_loop
     * on older firmware, decided when the board's parameter layout is read */
    pro_control_mode_auto_ = control_mode_name_ == "auto";
    if (pro_control_mode_auto_) {
      pro_control_mode_ = PRO_OPEN_LOOP;
    } else if (!parse_pro_control_mode(control_mode_name_, pro_control_mode_)) {
      RCLCPP_ERROR(get_logger(),
                   "control_mode '%s' is not auto, firmware_closed_loop, host_closed_loop "
                   "or open_loop: using open_loop", control_mode_name_.c_str());
      pro_control_mode_ = PRO_OPEN_LOOP;
    }
    control_mode_ = pro_control_mode_ == PRO_HOST_CLOSED_LOOP ? Control::INDEPENDENT_WHEEL
                                                              : Control::OPEN_LOOP;
    if (pro_control_mode_auto_) {
      RCLCPP_INFO(get_logger(), "Rover Pro control mode auto: firmware_closed_loop on FW "
                                "20009 (layout 0x0130), open_loop on older firmware; "
                                "decided when the board is identified");
    } else {
      RCLCPP_INFO(get_logger(), "Rover Pro control mode %s (configured)",
                  pro_control_mode_name(pro_control_mode_));
    }
    if (pro_control_mode_ == PRO_HOST_CLOSED_LOOP) {
      RCLCPP_INFO(get_logger(), "PID is at P:%.4f I:%.4f D:%.4f", pi_p_, pi_i_, pi_d_);
    } else if (pro_control_mode_ == PRO_FIRMWARE_CLOSED_LOOP) {
      RCLCPP_INFO(get_logger(),
                  "firmware_closed_loop: the board tracks (byte - 125) * SP_SCALE / 10 "
                  "ERPM per side; the driver keeps 50 bytes per m/s, so at SP_SCALE "
                  "2817 a command of v m/s is tracked as v m/s");
    }
  } else if (control_mode_name_ == "TRACTION_CONTROL") {
    control_mode_ = Control::TRACTION_CONTROL;
    RCLCPP_INFO(get_logger(),
                "Control Mode is in TRACTION CONTROL; Drive with CAUTION");
  } else if (control_mode_name_ == "INDEPENDENT_WHEEL" || control_mode_name_ == "closed_loop") {
    control_mode_ = Control::INDEPENDENT_WHEEL;
    RCLCPP_INFO(get_logger(), "Robot is in closed loop mode.");
    RCLCPP_INFO(get_logger(), "PID is at P:%.4f I:%.4f D:%.4f", pi_p_, pi_i_, pi_d_);
  } else {
    control_mode_ = Control::OPEN_LOOP;
    RCLCPP_INFO(get_logger(), "Closed Loop Control is Disabled and Control Mode is in OPEN LOOP");
  }
  pid_gains_ = {pi_p_, pi_i_, pi_d_};
  host_pid_[0] = pi_p_;
  host_pid_[1] = pi_i_;
  host_pid_[2] = pi_d_;
  // initialize connection to robot
  RCLCPP_INFO(get_logger(), "Connecting to robot at %s", device_port_.c_str());
  if (robot_type_ == "pro") {
    try {
      robot_ = std::make_unique<ProProtocolObject>(
          device_port_.c_str(), comm_type_, control_mode_, pid_gains_);
    } catch (int i) {
      RCLCPP_FATAL(get_logger(), "Error when connecting to robot.");
      if (i == SOCKET_CREATION_ERROR) {
        RCLCPP_FATAL(get_logger(), "Robot at %s is not available. Check that port is available and permissions allow access.", device_port_.c_str());
      } else if (i == -2) {
        RCLCPP_FATAL(get_logger(),
                     "This communication method is not supported on this robot. Please check the config files.");
      } else {
        RCLCPP_FATAL(get_logger(), "Unknown Error Occurred. Please try power cycling.");
      }
      rclcpp::shutdown();
      return;
    }
    RCLCPP_INFO(get_logger(), "Connected to robot at %s", device_port_.c_str());
    RCLCPP_INFO(get_logger(), "top speed %.2f m/s %.2f rad/s, acceleration %.2f m/s^2 %.2f rad/s^2 (0 = unlimited)",
                linear_top_speed_, angular_top_speed_, max_linear_acceleration_, max_angular_acceleration_);
    setup_pro_firmware_interface();
  } else if (robot_type_ == "zero2") {
    try {
      robot_ = std::make_unique<Zero2ProtocolObject>(
          device_port_.c_str(), comm_type_, control_mode_, pid_gains_,
          angular_scaling_params_);
    } catch (int i) {
      RCLCPP_FATAL(get_logger(), "Error when connecting to robot.");
      if (i == SOCKET_CREATION_ERROR) {
        RCLCPP_FATAL(get_logger(), "Robot at %s is not available. Check that port is available and permissions allow access.", device_port_.c_str());
      } else if (i == -2) {
        RCLCPP_FATAL(get_logger(),
                     "This communication method is not supported on this robot. Please check the config files.");
      } else {
        RCLCPP_FATAL(get_logger(), "Unknown Error Occurred. Please try power cycling.");
      }
      rclcpp::shutdown();
      return;
    }
    RCLCPP_INFO(get_logger(), "Connected to robot at %s", device_port_.c_str());
  } else if (robot_type_ == "mini_2wd") {
    try {
      robot_ = std::make_unique<Mini2WDProtocolObject>(
          device_port_.c_str(),
          comm_type_,
          control_mode_,
          pid_gains_,
          angular_scaling_params_
      );
    } catch (int i) {
      RCLCPP_FATAL(get_logger(), "Error when connecting to Mini 2WD.");
      if (i == SOCKET_CREATION_ERROR) {
        RCLCPP_FATAL(get_logger(), "Device %s unavailable or permission denied.", device_port_.c_str());
      } else if (i == -2) {
        RCLCPP_FATAL(get_logger(), "mini_2wd requires comm_type=serial.");
      } else {
        RCLCPP_FATAL(get_logger(), "Unknown error.");
      }
      rclcpp::shutdown();
      return;
    }
    RCLCPP_INFO(get_logger(), "Connected to Mini 2WD at %s", device_port_.c_str());
  } else if (robot_type_ == "mini" || robot_type_ == "miti" || robot_type_ == "max" || robot_type_ == "mega") {
    try {
      robot_ = std::make_unique<DifferentialRobot>(
          device_port_.c_str(), comm_type_, wheel_radius_, wheel_base_, robot_length_, pid_gains_, angular_scaling_params_, gear_ratio_, motor_pole_pairs_,
          control_mode_, rest_wheel_rpm_, brake_band_duty_, brake_band_rpm_,
          rpm_per_duty_, release_hold_s_);
      static_cast<DifferentialRobot *>(robot_.get())->setDriveTuning(
          ff_rpm_per_duty_, ff_static_duty_, ff_turn_duty_, wheel_speed_filter_);
      static_cast<DifferentialRobot *>(robot_.get())->setUseTachometer(use_tachometer_speed_);
      static_cast<DifferentialRobot *>(robot_.get())->setLowSpeedTrust(low_speed_trust_rpm_);
      static_cast<DifferentialRobot *>(robot_.get())->setFeedforwardVoltage(ff_calibration_voltage_);
      static_cast<DifferentialRobot *>(robot_.get())->setFeedforwardCorrectionDecay(ff_correction_decay_);
      static_cast<DifferentialRobot *>(robot_.get())->setFeedforwardCorrectionRelease(ff_correction_release_);
      static_cast<DifferentialRobot *>(robot_.get())->setLinearAccelerationUp(max_linear_acceleration_);
      static_cast<DifferentialRobot *>(robot_.get())->setAngularAccelerationUp(max_angular_acceleration_);
      static_cast<DifferentialRobot *>(robot_.get())->setBrakeMomentumCarry(brake_momentum_carry_);
    } catch (int i) {
      RCLCPP_FATAL(get_logger(), "Error when connecting to robot.");
      if (i == SOCKET_CREATION_ERROR) {
        RCLCPP_FATAL(get_logger(), "Robot at %s is not available. Check that port is available and permissions allow access.", device_port_.c_str());
      } else if (i == -2) {
        RCLCPP_FATAL(get_logger(),
                     "Error in the socket bind. Either could not find or access %s. Please check the device exists and has correct permissions.", device_port_.c_str());
      } else {
        RCLCPP_FATAL(get_logger(), "Unknown Error Occurred. Please try power cycling.");
      }
      rclcpp::shutdown();
      return;
    }
    RCLCPP_INFO(get_logger(), "Connected to robot at %s", device_port_.c_str());
    RCLCPP_INFO(get_logger(), "Gear Ratio: %f", gear_ratio_);
    RCLCPP_INFO(get_logger(), "Motor pole pairs: %.0f", motor_pole_pairs_);
    RCLCPP_INFO(get_logger(), "feedforward rpm_per_duty %.0f static %.3f turn %.3f, wheel_speed_filter %.2f",
                ff_rpm_per_duty_, ff_static_duty_, ff_turn_duty_, wheel_speed_filter_);
    RCLCPP_INFO(get_logger(), "wheel speed source: %s", use_tachometer_speed_ ? "tachometer (status 5)" : "eRPM (status 1)");
    RCLCPP_INFO(get_logger(), "low_speed_trust_rpm %.1f", low_speed_trust_rpm_);
    RCLCPP_INFO(get_logger(), "ff_calibration_voltage %.1f V (%s)", ff_calibration_voltage_, ff_calibration_voltage_ > 0.0f ? "feedforward scaled by bus voltage" : "no voltage compensation");
    RCLCPP_INFO(get_logger(), "ff_correction_decay %.3f (%s)", ff_correction_decay_, ff_correction_decay_ > 0.0f ? "custom decay of the PID correction" : "standard decay");
    RCLCPP_INFO(get_logger(), "ff_correction_release %s", ff_correction_release_ ? "on" : "off");
    RCLCPP_INFO(get_logger(), "max_linear_acceleration %.2f m/s^2 (%s)", max_linear_acceleration_, max_linear_acceleration_ > 0.0f ? "speeding up only" : "built-in limit");
    RCLCPP_INFO(get_logger(), "max_angular_acceleration %.2f rad/s^2 (%s)", max_angular_acceleration_, max_angular_acceleration_ > 0.0f ? "turning up only" : "built-in limit");
    RCLCPP_INFO(get_logger(), "brake_momentum_carry %s", brake_momentum_carry_ ? "on" : "off");
    RCLCPP_INFO(get_logger(), "rest_wheel_rpm %.1f control_mode %d",
                rest_wheel_rpm_, static_cast<int>(control_mode_));
    RCLCPP_INFO(get_logger(), "brake_band_duty %.3f brake_band_rpm %.1f rpm_per_duty %.1f release_hold_s %.2f",
                brake_band_duty_, brake_band_rpm_, rpm_per_duty_, release_hold_s_);
    if (brake_band_duty_ > 0.0f && control_mode_ == Control::TRACTION_CONTROL) {
      RCLCPP_WARN(get_logger(), "brake_band_duty is ignored in TRACTION_CONTROL");
    }
    if (control_mode_ == Control::OPEN_LOOP) {
      RCLCPP_WARN(get_logger(),
                  "OPEN_LOOP is not supported on %s; using INDEPENDENT_WHEEL",
                  robot_type_.c_str());
    }
    publish_joint_states_ = true;
    if (auto diff_robot = dynamic_cast<DifferentialRobot*>(robot_.get())) {
      diff_robot->set_wheel_trims(wheel_trim_fl_,
                                  wheel_trim_fr_,
                                  wheel_trim_rl_,
                                  wheel_trim_rr_);
      RCLCPP_INFO(get_logger(),
                  "Wheel trims set to FL=%.3f FR=%.3f RL=%.3f RR=%.3f",
                  wheel_trim_fl_, wheel_trim_fr_, wheel_trim_rl_, wheel_trim_rr_);
    }
  } else {
    RCLCPP_WARN(get_logger(),
                "Robot Type is currently not suppported. Stopping this Node");
    rclcpp::shutdown();
    return;
  }

  /* start in the configured estop state; a reset on estop_reset_topic releases it */
  if (robot_) robot_->send_estop(estop_state_);
  publish_estop_status();

  velocity_timer_ = create_wall_timer(
        50ms,
        std::bind(&RobotDriver::publish_ramped_velocity, this)
      );

  watchdog_timer_ = create_wall_timer(
    std::chrono::milliseconds(50),
    std::bind(&RobotDriver::watchdog_tick, this));
}

RobotDriver::~RobotDriver() {
  /* the callback runs on librover's thread; stop it before members go */
  if (ProProtocolObject *pro = pro_robot()) pro->set_link_callback(nullptr);
}

void RobotDriver::on_pro_link_change(bool up, long age_ms) {
  /* librover's link monitor thread: only atomics and the logger here */
  if (up) {
    if (pro_link_down_.exchange(false)) {
      RCLCPP_INFO(get_logger(), "link to the robot restored");
    }
    return;
  }
  pro_link_down_ = true;
  pro_link_drop_seen_ = true;
  RCLCPP_ERROR(get_logger(),
               "link to the robot lost: no valid reply for %ld ms. "
               "Motors held neutral and odometry paused until it returns",
               age_ms);
}

bool RobotDriver::robot_data_ready() {
  if (!robot_) return false;
  const bool pro = robot_type_ == "pro";
  /* Rover Pro: is_connected() only compares a timestamp (no lock, no port);
   * pro_link_down_ is the monitor thread's verdict, which may come first */
  if (robot_->is_connected() && !(pro && pro_link_down_)) {
    if (!first_data_seen_) {
      first_data_seen_ = true;
      RCLCPP_INFO(get_logger(), "First data from the robot after %.1f s",
                  (steady_clock_.now() - node_start_time_).seconds());
    }
    if (link_down_) {
      link_down_ = false;
      /* the Pro's link monitor logs its own recovery */
      if (!pro) RCLCPP_INFO(get_logger(), "link to the robot restored");
    }
    return true;
  }
  /* Rover Pro: is_connected() is false once no checksummed reply has arrived
   * for 250 ms. librover keeps polling the board, which is the reconnect, and
   * holds every motor at neutral meanwhile; the port itself is reopened if it
   * disappears. Shutting down here would turn a short glitch into a restart. */
  if (first_data_seen_ && robot_type_ == "pro") {
    if (!link_down_) {
      link_down_ = true;
      target_linear_velocity_ = 0.0;
      last_linear_velocity_ = 0.0;
      last_incoming_angular_z_ = 0.0;
      last_angular_velocity_ = 0.0;
      target_flipper_ = 0.0;
      /* logged by on_pro_link_change() the moment the monitor sees it */
      link_reminder_time_ = steady_clock_.now();
    } else if ((steady_clock_.now() - link_reminder_time_).seconds() >= 5.0) {
      link_reminder_time_ = steady_clock_.now();
      RCLCPP_ERROR(get_logger(), "still no valid reply from the robot (%ld ms)",
                   static_cast<long>(robot_->status_request().link_age_ms));
    }
    return false;
  }
  /* Before the first frame this is a cold start, not a fault: the driver comes up
   * with the machine while the VESCs are still powering on, and failing here used
   * to shut the whole launch down and cost a restart cycle. A later loss is still
   * reported immediately, because by then the robot has proven it can talk. */
  const double waited = (steady_clock_.now() - node_start_time_).seconds();
  if (!first_data_seen_ && waited < boot_grace_sec_) {
    RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 1000,
                         "Waiting for the first data from the robot (%.1f of %.1f s)",
                         waited, boot_grace_sec_);
    return false;
  }
  RCLCPP_FATAL(
      get_logger(),
      "Did not receive any data from the robot or the data is stale. Check that the robot is connected to the computer and that permissions are set correctly.");
  rclcpp::shutdown();
  return false;
}

void RobotDriver::publish_robot_info() {
  /* cached data only: a request must never be able to shut the driver down,
   * which robot_data_ready() does once the link has gone stale */
  if (!robot_) return;
  if (robot_type_ != "pro" && !robot_->is_connected()) return;
  robot_data_ = robot_->info_request();
  std_msgs::msg::Float32MultiArray robot_info;
  robot_info.data.clear();
  robot_info.data.push_back(robot_data_.robot_guid);
  robot_info.data.push_back(robot_data_.robot_firmware);
  robot_info.data.push_back(robot_data_.robot_speed_limit);
  robot_info.data.push_back(robot_data_.robot_fan_speed);
  robot_info.data.push_back(robot_data_.robot_fault_flag);

  robot_info_publisher->publish(robot_info);
}

static diagnostic_msgs::msg::KeyValue kv(const std::string &key,
                                         const std::string &value) {
  diagnostic_msgs::msg::KeyValue pair;
  pair.key = key;
  pair.value = value;
  return pair;
}

static std::string hex_or_empty(long value, int digits) {
  if (value < 0) return "";
  char buf[24];
  std::snprintf(buf, sizeof(buf), "0x%0*lx", digits, value);
  return buf;
}

/* the same keys on firmware_info, /diagnostics and ~/get_robot_info */
static std::vector<diagnostic_msgs::msg::KeyValue> firmware_values(
    const ProFirmwareInfo &info) {
  std::vector<diagnostic_msgs::msg::KeyValue> v;
  for (const auto &pair : pro_firmware_values(info)) v.push_back(kv(pair.first, pair.second));
  return v;
}

static unsigned char firmware_level(const ProFirmwareInfo &info) {
  return static_cast<unsigned char>(pro_firmware_level(info));
}

static std::string firmware_problem(const ProFirmwareInfo &info) {
  return pro_firmware_problem(info);
}

ProProtocolObject *RobotDriver::pro_robot() {
  if (robot_type_ != "pro") return nullptr;
  return dynamic_cast<ProProtocolObject *>(robot_.get());
}

void RobotDriver::setup_pro_firmware_interface() {
  ProProtocolObject *pro = pro_robot();
  if (!pro) return;
  /* register poll: one request per frame, the board answers each one */
  /* link loss is detected on librover's own thread and reported here, so a
   * busy executor cannot delay the log or the gate */
  pro->set_link_callback([this](bool up, long age_ms) { on_pro_link_change(up, age_ms); });
  ProPollRates rates;
  rates.frame_hz = declare_number_("pro_poll_rate_hz", rates.frame_hz);
  rates.rpm_hz = declare_number_("pro_poll_rpm_hz", rates.rpm_hz);
  rates.flipper_hz = declare_number_("pro_poll_flipper_hz", rates.flipper_hz);
  rates.current_hz = declare_number_("pro_poll_current_hz", rates.current_hz);
  rates.slow_hz = declare_number_("pro_poll_slow_hz", rates.slow_hz);
  rates.telemetry_min_share =
      declare_number_("pro_poll_telemetry_min_share", rates.telemetry_min_share);
  for (const auto &line : pro->set_poll_rates(rates)) {
    RCLCPP_WARN(get_logger(), "%s", line.c_str());
  }
  allow_unknown_firmware_ = declare_parameter("allow_unknown_firmware", false);
  pro->set_allow_unknown_firmware(allow_unknown_firmware_);
  if (allow_unknown_firmware_) {
    RCLCPP_WARN(get_logger(), "allow_unknown_firmware is set: an unidentified "
                              "firmware build drives on the conservative profile");
  }
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description =
      "BuildNO (reg 40) of the identified firmware, 0 until identified. "
      "Read-only: the driver sets it.";
  declare_parameter("firmware_build", 0, descriptor, true);
  descriptor.description =
      "Version of the identified firmware (\"2.0.9\" for BuildNO 20009), empty "
      "until identified. Read-only: the driver sets it.";
  declare_parameter("firmware_version", std::string(), descriptor, true);
  /* declared before the set callback, which then only sees later changes */
  setup_pro_fw_params();
  setup_pro_monitors();
  setup_pro_diagnostics();
  firmware_param_guard_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> &params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto &p : params) {
          if ((p.get_name() == "firmware_build" || p.get_name() == "firmware_version") &&
              !updating_firmware_param_) {
            result.successful = false;
            result.reason = p.get_name() + " is read-only";
          }
        }
        if (!result.successful) return result;
        return on_pro_parameters(params);
      });
  firmware_info_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
      "firmware_info", rclcpp::QoS(1).transient_local());
  /* answers from the cached handshake result; never touches the serial link */
  get_robot_info_service_ = create_service<std_srvs::srv::Trigger>(
      "~/get_robot_info",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        ProProtocolObject *p = pro_robot();
        if (!p) {
          response->success = false;
          response->message = "{}";
          return;
        }
        const ProFirmwareInfo info = p->firmware_info();
        response->success = info.state == ProFirmwareInfo::RESOLVED;
        std::string json = "{\"summary\": \"" + info.summary() + "\"";
        json += ", \"serial_number\": \"" + serial_number_ + "\"";
        for (const auto &pair : firmware_values(info)) {
          std::string value;
          for (char c : pair.value) {
            if (c == '"' || c == '\\') value += '\\';
            value += c;
          }
          json += ", \"" + pair.key + "\": \"" + value + "\"";
        }
        response->message = json + "}";
      });
  firmware_timer_ = create_wall_timer(100ms, [this]() { firmware_tick(); });
}

void RobotDriver::publish_firmware_info(const ProFirmwareInfo &info) {
  diagnostic_msgs::msg::DiagnosticStatus msg;
  msg.level = firmware_level(info);
  msg.name = "rover_pro_firmware";
  msg.hardware_id = serial_number_;
  msg.message = info.summary();
  msg.values = firmware_values(info);
  firmware_info_publisher_->publish(msg);
}

void RobotDriver::firmware_tick() {
  ProProtocolObject *pro = pro_robot();
  if (!pro) return;
  board_tick(pro);
  const ProFirmwareInfo info = pro->firmware_info();
  if (info.build_changes != firmware_changes_seen_) {
    firmware_changes_seen_ = info.build_changes;
    RCLCPP_WARN(get_logger(),
                "firmware BuildNO changed from %u while running (board reset "
                "or reflashed): motion blocked, identifying it again",
                static_cast<unsigned>(info.previous_build_no));
    publish_firmware_info(info);
  }
  if (info.state == ProFirmwareInfo::RESOLVED &&
      info.generation != firmware_generation_seen_) {
    firmware_generation_seen_ = info.generation;
    firmware_overdue_logged_ = false;
    const bool changed =
        have_resolved_firmware_ &&
        (last_firmware_.build_no != info.build_no ||
         last_firmware_.family != info.family ||
         last_firmware_.source_hash != info.source_hash ||
         last_firmware_.profile != info.profile);
    if (!have_resolved_firmware_ || changed) {
      const std::string text =
          info.summary() + ", profile " + info.profile + ", identified by " +
          (info.resolved_by_registers ? "registers" : "probe");
      if (changed) {
        RCLCPP_WARN(get_logger(), "Firmware changed: was %s, now %s",
                    last_firmware_.summary().c_str(), text.c_str());
      } else {
        RCLCPP_INFO(get_logger(), "Firmware: %s", text.c_str());
      }
      if (!info.motion_allowed) {
        RCLCPP_ERROR(get_logger(), "%s. Set allow_unknown_firmware: true to "
                                   "drive on the conservative profile",
                     firmware_problem(info).c_str());
      } else if (info.override_used) {
        RCLCPP_WARN(get_logger(), "%s", firmware_problem(info).c_str());
      }
    }
    /* the register set depends on the profile, so the plan is known now */
    const std::string plan = pro->poll_plan_summary();
    if (plan != poll_plan_logged_) {
      poll_plan_logged_ = plan;
      RCLCPP_INFO(get_logger(), "Register poll: %s", plan.c_str());
    }
    have_resolved_firmware_ = true;
    last_firmware_ = info;
    updating_firmware_param_ = true;
    set_parameter(rclcpp::Parameter("firmware_build", static_cast<int64_t>(info.build_no)));
    set_parameter(rclcpp::Parameter("firmware_version", pro_firmware_version_param(info)));
    updating_firmware_param_ = false;
    publish_firmware_info(info);
    publish_robot_info();
  }
  if (info.state != ProFirmwareInfo::RESOLVED && info.overdue &&
      !firmware_overdue_logged_ && robot_->is_connected()) {
    firmware_overdue_logged_ = true;
    RCLCPP_ERROR(get_logger(), "%s", firmware_problem(info).c_str());
  }
}

void RobotDriver::publish_diagnostics() {
  /* Deliberately does NOT call robot_data_ready(): that FATALs once the robot has
     gone quiet, and this is exactly when someone wants to know what is wrong. */
  if (!robot_) return;
  const bool is_pro = (robot_type_ == "pro");
  /* Rover Pro: the split "rover_pro: *" statuses replace this one unless
   * diagnostics_legacy is set; every other robot always publishes it */
  if (is_pro && !diagnostics_legacy_) return;
  robotData data = robot_->status_request();
  const bool connected = robot_->is_connected();

  const char *blocked = "none";
  switch (data.motion_blocked) {
    case MOTION_SOFT_ESTOP:  blocked = "soft_estop";  break;
    case MOTION_VESC_STALE:  blocked = "stale_vesc";  break;
    case MOTION_CMD_TIMEOUT: blocked = "cmd_timeout"; break;
    case MOTION_FIRMWARE:    blocked = "firmware";    break;
    default: break;
  }

  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "roverrobotics_driver: drivetrain";
  status.hardware_id = serial_number_.empty() ? robot_type_ : serial_number_;

  /* ERROR is reserved for faults nobody can clear from the pad: a soft e-stop is
     an operator action and an idle robot has no recent command, so neither is one.
     Only the SOFT e-stop is visible here; the hardware e-stops are not wired to
     this computer and nothing in this message speaks for them. */
  if (!connected) {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    status.message = "no data from the robot";
    if (is_pro && first_data_seen_) {
      status.message = "link down: no valid reply for " +
                       std::to_string(static_cast<long>(data.link_age_ms)) +
                       " ms, motors held neutral";
    }
  } else if (data.stale_vesc) {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    status.message = "VESC " + std::to_string(data.stale_vesc) +
                     " feedback stale: holding all motors stopped";
  } else if (data.motion_blocked == MOTION_SOFT_ESTOP) {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message = "soft e-stop engaged";
  } else {
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = (data.motion_blocked == MOTION_CMD_TIMEOUT)
                         ? "ready, no recent velocity command"
                         : "ready";
  }

  status.values.push_back(kv("motion_blocked_by", blocked));
  status.values.push_back(kv("soft_estop", estop_state_ ? "true" : "false"));
  status.values.push_back(kv("stale_vesc", std::to_string(data.stale_vesc)));
  for (int vid = 1; vid <= 4; vid++) {
    status.values.push_back(kv("vesc" + std::to_string(vid) + "_age_ms",
                               std::to_string(static_cast<long>(data.vesc_age_ms[vid]))));
  }
  status.values.push_back(
      kv("cmd_age_ms", std::to_string(static_cast<long>(data.cmd_age_ms))));
  if (is_pro) {
    status.values.push_back(
        kv("link_age_ms", std::to_string(static_cast<long>(data.link_age_ms))));
    status.values.push_back(kv("rx_valid_frames", std::to_string(data.rx_valid_frames)));
    status.values.push_back(kv("rx_bad_frames", std::to_string(data.rx_bad_frames)));
    status.values.push_back(kv("tx_frames", std::to_string(data.tx_frames)));
    status.values.push_back(
        kv("rpm_age_ms", std::to_string(static_cast<long>(data.rpm_age_ms))));
    status.values.push_back(
        kv("flipper_age_ms", std::to_string(static_cast<long>(data.flipper_age_ms))));
    status.values.push_back(
        kv("battery_age_ms", std::to_string(static_cast<long>(data.battery_age_ms))));
    status.values.push_back(kv("rpm_fresh", data.rpm_fresh ? "true" : "false"));
    status.values.push_back(kv("odom_stale_rpm_skips", std::to_string(odom_stale_rpm_skips_)));
    if (ProProtocolObject *pro = pro_robot()) {
      const ProFirmwareInfo info = pro->firmware_info();
      /* a link fault outranks the firmware state, which cannot progress
       * without replies */
      const unsigned char level = firmware_level(info);
      if (connected && !data.stale_vesc && level > status.level) {
        status.level = level;
        status.message = firmware_problem(info);
      } else if (connected && level == status.level &&
                 level != diagnostic_msgs::msg::DiagnosticStatus::OK) {
        status.message += "; " + firmware_problem(info);
      }
      for (const auto &pair : firmware_values(info)) status.values.push_back(pair);
      /* FW 20004+: the board gate holds the motors until it is ready */
      const ProBoardInfo board = pro->board_info();
      status.values.push_back(kv("control_mode", pro_control_mode_name(board.mode_requested)));
      status.values.push_back(kv("control_mode_active", pro_control_mode_name(board.mode_active)));
      status.values.push_back(kv("control_mode_source", board.mode_source));
      if (board.applicable) {
        status.values.push_back(kv("board_phase", ProBoardInfo::phase_name(board.phase)));
        status.values.push_back(kv("board_ready", board.ready ? "true" : "false"));
        status.values.push_back(kv("param_status", hex_or_empty(board.param_status, 4)));
      }
      std::string board_problem;
      unsigned char board_level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      if (board.applicable && info.state == ProFirmwareInfo::RESOLVED && !board.ready) {
        board_level = board.phase == ProBoardInfo::PHASE_JOB
                          ? diagnostic_msgs::msg::DiagnosticStatus::WARN
                          : diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        board_problem = board.phase == ProBoardInfo::PHASE_JOB
                            ? "firmware busy (" + board.reason + "), motors held neutral"
                            : "board not ready (" +
                                  std::string(ProBoardInfo::phase_name(board.phase)) +
                                  "): " + board.reason;
      } else if (!board.mode_error.empty()) {
        board_level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        board_problem = board.mode_error;
      } else if (!board.layout_error.empty()) {
        board_level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        board_problem = board.layout_error;
      } else if (!board.sync_error.empty()) {
        board_level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        board_problem = "firmware parameters not as configured: " + board.sync_error;
      }
      if (connected && !data.stale_vesc && board_level > status.level) {
        status.level = board_level;
        status.message = board_problem;
      } else if (connected && board_level == status.level &&
                 board_level != diagnostic_msgs::msg::DiagnosticStatus::OK) {
        status.message += "; " + board_problem;
      }
      /* open-loop honesty: warnings only, they never outrank a fault */
      auto warn = [&](const std::string &text) {
        if (!connected || data.stale_vesc) return;
        if (status.level < diagnostic_msgs::msg::DiagnosticStatus::WARN) {
          status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
          status.message = text;
        } else if (status.level == diagnostic_msgs::msg::DiagnosticStatus::WARN) {
          status.message += "; " + text;
        }
      };
      const bool open_loop =
          info.state == ProFirmwareInfo::RESOLVED && board.mode_active == PRO_OPEN_LOOP;
      status.values.push_back(kv("speed_regulated", open_loop ? "false" : "true"));
      status.values.push_back(kv("open_loop_ff", open_loop_ff_ ? "true" : "false"));
      if (open_loop) warn("speed not regulated: commanded and actual speed can differ");
      static const char *const side_name[2] = {"left", "right"};
      char text[160];
      status.values.push_back(kv("tracking_monitor_active",
                                 tracking_monitor_.active() ? "true" : "false"));
      for (int i = 0; i < 2; i++) {
        const ProSideMonitor &m = tracking_monitor_.side(i);
        const std::string side = side_name[i];
        std::snprintf(text, sizeof(text), "%.3f", m.tracking_s);
        status.values.push_back(kv("tracking_" + side, m.tracking ? "true" : "false"));
        status.values.push_back(kv("tracking_" + side + "_s", text));
        std::snprintf(text, sizeof(text), "%.3f", m.error);
        status.values.push_back(kv("tracking_" + side + "_error_mps", text));
        std::snprintf(text, sizeof(text), "%.3f", m.stall_s);
        status.values.push_back(kv("stall_" + side, m.stall ? "true" : "false"));
        status.values.push_back(kv("stall_" + side + "_s", text));
      }
      for (int i = 0; i < 2; i++) {
        const ProSideMonitor &m = tracking_monitor_.side(i);
        if (m.stall) {
          std::snprintf(text, sizeof(text),
                        "%s track stalled: commanded %.2f m/s, measured %.2f m/s for %.1f s",
                        side_name[i], m.commanded, m.measured, m.stall_s);
          warn(text);
        } else if (m.tracking) {
          std::snprintf(text, sizeof(text),
                        "%s track not following the command: commanded %.2f m/s, "
                        "measured %.2f m/s for %.1f s",
                        side_name[i], m.commanded, m.measured, m.tracking_s);
          warn(text);
        }
      }
      status.values.push_back(kv("stall_action", stall_stop_ ? "stop" : "warn"));
      status.values.push_back(kv("stall_hold", holds_.stall_hold() ? "true" : "false"));
      if (holds_.stall_hold()) {
        warn("stopped after a stall: waiting for the command to return to 0");
      }
      std::string nav2;
      for (const auto &n : nav2_publishers_) nav2 += (nav2.empty() ? "" : ",") + n;
      status.values.push_back(kv("nav2_publishers", nav2));
      if (open_loop && !nav2.empty()) {
        warn("Nav2 (" + nav2 + ") drives in open_loop: use firmware_closed_loop or "
             "host_closed_loop");
      }
    }
  }

  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = get_clock()->now();
  array.status.push_back(status);
  diagnostics_publisher_->publish(array);
}

void RobotDriver::publish_robot_status() {
  // std::cerr << robot_->is_connected() << std::endl;
  if (!robot_data_ready()) return;
  // RCLCPP_INFO(get_logger(), "Updating Robot Status");
  robot_data_ = robot_->status_request();
  std_msgs::msg::Float32MultiArray robot_status;
  robot_status.data.clear();
  // Motor Infos
  robot_status.data.push_back(robot_data_.motor1_id);
  robot_status.data.push_back(robot_data_.motor1_rpm);
  robot_status.data.push_back(robot_data_.motor1_current);
  robot_status.data.push_back(robot_data_.motor1_temp);
  robot_status.data.push_back(robot_data_.motor1_mos_temp);
  robot_status.data.push_back(robot_data_.motor2_id);
  robot_status.data.push_back(robot_data_.motor2_rpm);
  robot_status.data.push_back(robot_data_.motor2_current);
  robot_status.data.push_back(robot_data_.motor2_temp);
  robot_status.data.push_back(robot_data_.motor2_mos_temp);
  robot_status.data.push_back(robot_data_.motor3_id);
  robot_status.data.push_back(robot_data_.motor3_rpm);
  robot_status.data.push_back(robot_data_.motor3_current);
  robot_status.data.push_back(robot_data_.motor3_temp);
  robot_status.data.push_back(robot_data_.motor3_mos_temp);
  robot_status.data.push_back(robot_data_.motor4_id);
  robot_status.data.push_back(robot_data_.motor4_rpm);
  robot_status.data.push_back(robot_data_.motor4_current);
  robot_status.data.push_back(robot_data_.motor4_temp);
  robot_status.data.push_back(robot_data_.motor4_mos_temp);
  // Battery Infos
  robot_status.data.push_back(robot_data_.battery1_voltage);
  robot_status.data.push_back(robot_data_.battery2_voltage);
  robot_status.data.push_back(robot_data_.battery1_temp);
  robot_status.data.push_back(robot_data_.battery2_temp);
  robot_status.data.push_back(robot_data_.battery1_current);
  robot_status.data.push_back(robot_data_.battery2_current);
  robot_status.data.push_back(robot_data_.battery1_SOC);
  robot_status.data.push_back(robot_data_.battery2_SOC);
  robot_status.data.push_back(robot_data_.battery1_fault_flag);
  robot_status.data.push_back(robot_data_.battery2_fault_flag);

  // Flipper Infos
  robot_status.data.push_back(robot_data_.motor3_angle);
  robot_status.data.push_back(robot_data_.motor3_sensor1);
  robot_status.data.push_back(robot_data_.motor3_sensor2);
  robot_status_publisher_->publish(robot_status);


  // Battery Status Topic
  auto battery_msg = sensor_msgs::msg::BatteryState();
  battery_msg.header.stamp = get_clock()->now();
  /* we only get here with a live connection, so a battery is reporting */
  battery_msg.present = true;
  if (robot_type_ != "pro"){
    float corrected_voltage = robot_data_.battery1_voltage * battery_voltage_multiplier_;
    float max_voltage = battery_max_cell_voltage_ * battery_cells_;
    float min_voltage = battery_min_cell_voltage_ * battery_cells_;
    float soc;
    if (corrected_voltage >= max_voltage) {
      soc = 100.0f;
    } else if (corrected_voltage <= min_voltage) {
      soc = 0.0f;
    } else {
      soc = (corrected_voltage - min_voltage) / (max_voltage - min_voltage) * 100.0f;
    }
    battery_msg.percentage = soc;
    battery_msg.voltage = corrected_voltage;
    battery_msg.current = robot_data_.battery1_current;
    // no pack current sensor: VESC input current is one motor's draw or regen, so charging cannot be detected
    battery_msg.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
  } else {
    /* reg 24 (section A) counts x battery_volts_per_count_a (calibrated per
     * robot, nominal 17.08 mV).  The two sections are in parallel on one bus,
     * so this is the bus voltage; section B is in /diagnostics.  NaN
     * (BatteryState: unknown) on an unknown build, before reg 24 answers, when
     * its reading is stale, while the board boots and while it reads 0 (the
     * firmware's value before its first sample), never a stale or 0 V value. */
    ProProtocolObject *pro = pro_robot();
    const ProBoardInfo board = pro ? pro->board_info() : ProBoardInfo{};
    const bool booting = pro_board_booting(board);
    const double volts = pro_battery_volts(
        robot_data_, battery_calibration_,
        pro && pro->firmware_info().battery != ProFirmwareInfo::BATTERY_NONE, booting);
    battery_msg.voltage = static_cast<float>(volts);
    /* SMBus SOC (regs 34/36, FW 20007+) when valid; the reg 24 voltage map
     * (which swings with load) only without one, and unknown (NaN) when the
     * voltage is */
    const double voltage_pct =
        std::isnan(volts) ? std::nan("")
                          : mapValue(robot_data_.battery1_SOC, inMin, inMax, outMin, outMax);
    battery_msg.percentage = static_cast<float>(voltage_pct);
    if (pro) {
      const ProBatteryPercent p =
          battery_soc_.update(steady_clock_.now().seconds(), board, voltage_pct);
      battery_msg.percentage = static_cast<float>(p.percent);
      if (p.source != battery_pct_source_) {
        RCLCPP_INFO(get_logger(), "battery percentage source: %s (%s)", p.source.c_str(),
                    p.detail.c_str());
        battery_pct_source_ = p.source;
      }
    }
    battery_msg.current = robot_data_.battery2_current;

    /* reg 38 = 0xDADA: on the dock, charging (FULL from 100 %); 0xFFFF (off
     * the dock) or any other non-zero value means the packs supply the robot:
     * DISCHARGING. UNKNOWN without a fresh reg 38, while the board boots or
     * while reg 38 reads 0 (not read from the dock's charger yet). No current
     * register is used: the board's battery currents do not change while
     * charging on the dock. */
    static_assert(PRO_SUPPLY_CHARGING ==
                      sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING &&
                  PRO_SUPPLY_DISCHARGING ==
                      sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING &&
                  PRO_SUPPLY_FULL == sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_FULL &&
                  PRO_SUPPLY_UNKNOWN == sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN,
                  "ProPowerSupplyStatus follows sensor_msgs/BatteryState");
    battery_msg.power_supply_status = static_cast<uint8_t>(
        pro_battery_supply_status(robot_data_, booting, battery_msg.percentage));
  }

  battery_soc_publisher_->publish(battery_msg);
}

void RobotDriver::update_odom() {
  if (!robot_data_ready()) {
    /* restart dt on recovery so the gap is not integrated */
    last_odom_time_ = 0.0;
    return;
  }
  /* Rover Pro: no odometry until the firmware's RPM scale is known */
  if (ProProtocolObject *pro = pro_robot()) {
    if (!pro->firmware_motion_allowed()) {
      last_odom_time_ = 0.0;
      return;
    }
  }
  robot_data_ = robot_->status_request();
  /* Rover Pro: an RPM reading older than a few poll periods says nothing
   * about the current motion; leave the gap out rather than integrate it */
  if (robot_type_ == "pro" && !robot_data_.rpm_fresh) {
    odom_stale_rpm_skips_++;
    /* a single late reading (re-identification) is not worth a warning */
    if (++odom_stale_rpm_run_ >= 3) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "wheel RPM is %.0f ms old (limit %.0f ms): odometry paused",
                           robot_data_.rpm_age_ms, robot_data_.rpm_stale_ms);
    }
    last_odom_time_ = 0.0;
    return;
  }
  odom_stale_rpm_run_ = 0;
  
  // RCLCPP_INFO(get_logger(), "Updating Robot Odom");
  nav_msgs::msg::Odometry odom;
  geometry_msgs::msg::TransformStamped odom_trans;

  
  // odom pose stuff
  double now_time = 0;
  double dt = 0;
  double mean_linear = 0;
  double mean_angular = 0;
  tf2::Quaternion q_new;
  
  odom.header.frame_id = odom_frame_id_;
  odom.child_frame_id = odom_child_frame_id_;
  odom.header.stamp = get_clock()->now();
  
  // Set up odom->base_link transform
  odom_trans.header.stamp = get_clock()->now();
  odom_trans.header.frame_id = odom_frame_id_;
  odom_trans.child_frame_id = odom_child_frame_id_;
  
  // Calculate time
  rclcpp::Time ros_now_time = get_clock()->now();
  now_time = ros_now_time.seconds();
  
  const bool first_sample = (last_odom_time_ == 0.0);
  dt = now_time - last_odom_time_;
  last_odom_time_ = now_time;

  /* the accumulators smooth what we publish as the current twist */
  linear_accumulator_.accumulate(robot_data_.linear_vel);
  angular_accumulator_.accumulate(robot_data_.angular_vel);
  
  mean_linear = linear_accumulator_.getRollingMean();
  mean_angular = angular_accumulator_.getRollingMean();

  // Calculate position
  if (!first_sample)
  {
    /* integrate the instantaneous velocity, not the rolling mean: the mean
     * lags the robot by half the window and that lag becomes position error
     * on every acceleration and deceleration */
    pos_x_ += robot_data_.linear_vel * cos(theta_) * dt;
    pos_y_ += robot_data_.linear_vel * sin(theta_) * dt;
    theta_ += robot_data_.angular_vel * dt;
    /* keep theta in [-pi, pi] so it does not grow without bound */
    theta_ = std::atan2(std::sin(theta_), std::cos(theta_));
  }

  q_new.setRPY(0, 0, theta_);
  tf2::convert(q_new, odom_trans.transform.rotation);
  tf2::convert(q_new, odom.pose.pose.orientation);
  
  
  odom_trans.transform.translation.x = pos_x_;
  odom_trans.transform.translation.y = pos_y_;
  odom_trans.transform.translation.z = 0.0;
  //odom_trans.transform.rotation = q_new;
  

  odom.pose.pose.position.x = pos_x_;
  odom.pose.pose.position.y = pos_y_;
  odom.pose.pose.position.z = 0.0;
    
  odom.twist.twist.linear.x = mean_linear;
  odom.twist.twist.angular.z = mean_angular;
  
  /* Covariance. Row-major 6x6 over (x, y, z, roll, pitch, yaw), so the
   * diagonal is 0, 7, 14, 21, 28, 35. Pose is dead reckoned and drifts, so it
   * must not be left at zero: a fusion node reads all-zero as "no uncertainty"
   * and will trust wheel odometry over every other sensor. */
  odom.pose.covariance[0] = pose_linear_covariance;   // x
  odom.pose.covariance[7] = pose_linear_covariance;   // y
  odom.pose.covariance[35] = pose_yaw_covariance;     // yaw
  odom.pose.covariance[14] = UNOBSERVED_COVARIANCE;   // z
  odom.pose.covariance[21] = UNOBSERVED_COVARIANCE;   // roll
  odom.pose.covariance[28] = UNOBSERVED_COVARIANCE;   // pitch

  odom.twist.covariance[0] = linear_covariance;       // vx
  /* vy is structurally zero on a differential drive, so it is known, not
   * uncertain. Giving it the forward-velocity covariance tells a fusion node
   * the robot might be sliding sideways as fast as it drives. */
  odom.twist.covariance[7] = 1e-9;                    // vy
  odom.twist.covariance[35] = yaw_covariance;         // vyaw
  odom.twist.covariance[14] = UNOBSERVED_COVARIANCE;  // vz
  odom.twist.covariance[21] = UNOBSERVED_COVARIANCE;  // vroll
  odom.twist.covariance[28] = UNOBSERVED_COVARIANCE;  // vpitch
  	
  
  if (publish_joint_states_ && !first_sample) {
    publish_joint_states(dt);
  }

  // Publish odometry and odom->base_link transform
  odometry_publisher_->publish(odom);
  odom_published_++;
  
  if(pub_odom_tf_){
    odom_tf_pub->sendTransform(odom_trans);
  }
}

void RobotDriver::publish_joint_states(double dt) {
  /* VESC ids 1..4 are FL, FR, BL, BR; the URDF joints are fl/fr/rl/rr.
   * Units follow the sensor_msgs/JointState convention for a revolute joint:
   *   position -> radians, cumulative wheel angle since this node started
   *   velocity -> radians/second
   * Multiply either by wheel_radius to get metres / metres per second. */
  const double rpm[4] = {robot_data_.motor1_rpm, robot_data_.motor2_rpm,
                         robot_data_.motor3_rpm, robot_data_.motor4_rpm};

  sensor_msgs::msg::JointState js;
  js.header.stamp = get_clock()->now();
  js.name = {"fl_wheel_to_chassis", "fr_wheel_to_chassis",
             "rl_wheel_to_chassis", "rr_wheel_to_chassis"};
  js.position.resize(4);
  js.velocity.resize(4);
  for (int i = 0; i < 4; i++) {
    const double rads = rpm[i] * 2.0 * M_PI / 60.0;
    wheel_angle_[i] += rads * dt;
    js.position[i] = wheel_angle_[i];
    js.velocity[i] = rads;
  }
  joint_state_publisher_->publish(js);
}

void RobotDriver::velocity_event_callback(
    geometry_msgs::msg::Twist::ConstSharedPtr msg) {
  const bool finite = std::isfinite(msg->linear.x) && std::isfinite(msg->angular.z) &&
                      (robot_type_ != "pro" || std::isfinite(msg->angular.y));
  if (!robot_data_ready()) {
    /* no board data yet (still booting) or the link is down: the command is
     * dropped, but the operator is still commanding, so it is not the silence
     * that releases the holds (an e-stop released before the first reply
     * keeps its hold while the stick is held) */
    holds_.rejected(steady_clock_.now().seconds());
    return;
  }

  if (!finite) {
    /* a broken publisher: stop (ramped) rather than keep the last command. The
     * publisher is alive, so the message keeps every hold (it is not silence),
     * but it is never a zero: it does not centre the control */
    holds_.rejected(steady_clock_.now().seconds());
    target_linear_velocity_ = 0.0;
    last_incoming_angular_z_ = 0.0;
    target_flipper_ = 0.0;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "non-finite cmd_vel: treated as a stop");
    return;
  }
  /* Rover Pro flipper: angular.y is a raw offset from the neutral byte 125,
   * clamped here to +-125 (full power). Positive lowers the flipper,
   * negative raises it; about +-26..35 moves it, below ~25 it stalls. It is
   * only applied while cmd_vel keeps arriving (send it at 10 Hz or more) and
   * is neutral on e-stop, cmd_vel timeout and link loss. Other robots ignore it. */
  const double flipper = robot_type_ == "pro" ? pro_flipper_command(msg->angular.y) : 0.0;
  if (flipper != msg->angular.y && robot_type_ == "pro") {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "cmd_vel angular.y %g clamped to +-%.0f", msg->angular.y,
                         PRO_FLIPPER_COMMAND_MAX);
  }
  /* after a link loss or a board restart the robot does not drive off on the
   * command that is still arriving: it waits for a zero (centred) one (the
   * resume gate is only ever closed on a Rover Pro). After a stall stop the
   * command must return to 0, after an e-stop release the control must be
   * centred. A command any of them rejects still counts as activity, so only
   * real silence releases them early. */
  const CommandHolds::Verdict v =
      holds_.command(msg->linear.x, msg->angular.z, flipper, steady_clock_.now().seconds());
  if (v.resume_released) {
    RCLCPP_INFO(get_logger(), "zero command after the link recovery: resume gate cleared");
  }
  if (v.stall_released) {
    RCLCPP_INFO(get_logger(), "command back at 0 after the stall stop: stall hold cleared");
  }
  if (v.estop_released) {
    RCLCPP_INFO(get_logger(), "control centred: e-stop hold cleared");
  }
  switch (v.held_by) {
    case CommandHolds::RESUME:
      RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 2000,
                           "waiting for a zero command after link recovery "
                           "(link loss or board restart): commands ignored");
      return;
    case CommandHolds::STALL:
      RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 1000,
                           "stalled track: waiting for the command to return to 0");
      return;
    case CommandHolds::ESTOP:
      RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 1000,
                           "waiting for the control to be centred before driving");
      return;
    case CommandHolds::NONE:
      break;
  }
  if (v.resume_released || v.stall_released || v.estop_released) {
    RCLCPP_INFO(get_logger(), "driving re-enabled");
  }
  halted_ = false;
  target_linear_velocity_  = clamp_top_speed(msg->linear.x,  linear_top_speed_);
  last_incoming_angular_z_ = clamp_top_speed(msg->angular.z, angular_top_speed_);
  target_flipper_ = flipper;
  if (target_linear_velocity_ != msg->linear.x ||
      last_incoming_angular_z_ != msg->angular.z) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                         "cmd_vel clamped to top speed (%.2f m/s, %.2f rad/s)",
                         linear_top_speed_, angular_top_speed_);
  }
}

void RobotDriver::publish_ramped_velocity()
{
  if (!robot_) return;
  double speeddata[3];
  if (robot_type_ == "pro") {
    /* firmware not identified (or a blocked build): librover holds the motors
     * neutral; keep the ramp at rest too so motion starts from zero once it
     * is identified */
    ProProtocolObject *pro = pro_robot();
    const bool motion_allowed = !pro || pro->firmware_motion_allowed();
    {
      const double now = steady_clock_.now().seconds();
      const bool link_dropped = pro_link_drop_seen_.exchange(false);
      ProResumeGate &resume_gate = holds_.resume_gate();
      const bool was_waiting = resume_gate.awaiting_zero();
      /* a firmware job or control-mode step closes the board gate inside a
       * parameter or service callback, between two ticks of this timer: the
       * board's closure count shows it */
      const unsigned long closures = pro ? pro->motion_gate_closures() : 0;
      if (closures != board_gate_closures_seen_) {
        board_gate_closures_seen_ = closures;
        resume_gate.update(false, now);
      }
      resume_gate.update(motion_allowed && !link_dropped && !pro_link_down_ &&
                              robot_->is_connected(), now);
      if (!was_waiting && resume_gate.awaiting_zero()) {
        target_linear_velocity_ = 0.0;
        last_incoming_angular_z_ = 0.0;
        target_flipper_ = 0.0;
        RCLCPP_WARN(get_logger(), "motion gate closed (link loss, board restart, firmware write or "
                                  "mode step): once it reopens, commands are ignored until a zero "
                                  "command");
      }
      if (resume_gate.tick(now, cmd_vel_timeout_sec_)) {
        RCLCPP_INFO(get_logger(), "no command since the link recovery: resume gate cleared%s",
                    holds_.stall_hold() || holds_.estop_hold()
                        ? " (the stall or e-stop hold still applies)" : "");
      }
    }
    if (!motion_allowed) {
      target_linear_velocity_ = 0.0;
      last_linear_velocity_ = 0.0;
      last_incoming_angular_z_ = 0.0;
      last_angular_velocity_ = 0.0;
      target_flipper_ = 0.0;
      speeddata[0] = speeddata[1] = speeddata[2] = 0.0;
      robot_->set_robot_velocity(speeddata);
      return;
    }
    /* the Pro is open loop, so nothing downstream limits acceleration: speed
     * up at max_*_acceleration, slow down by max_velocity_step per cycle */
    last_linear_velocity_ = ramp_toward(
        last_linear_velocity_, target_linear_velocity_,
        max_linear_acceleration_ * VELOCITY_PERIOD_S_, max_velocity_step_);
    last_angular_velocity_ = ramp_toward(
        last_angular_velocity_, last_incoming_angular_z_,
        max_angular_acceleration_ * VELOCITY_PERIOD_S_,
        max_angular_deceleration_ * VELOCITY_PERIOD_S_);
    speeddata[0] = last_linear_velocity_;
    speeddata[1] = last_angular_velocity_;
    speeddata[2] = target_flipper_;
    robot_->set_robot_velocity(speeddata);
    return;
  }
  /* ramp linear down only; acceleration is left to the PID */
  if (target_linear_velocity_ < last_linear_velocity_) {
    last_linear_velocity_ =
      std::max(target_linear_velocity_,
               last_linear_velocity_ - max_velocity_step_);
  } else {
    last_linear_velocity_ = target_linear_velocity_;
  }
  speeddata[0] = last_linear_velocity_;
  speeddata[1] = last_incoming_angular_z_;
  speeddata[2] = 0.0;  /* pass msg->angular.y here for mecanum */

  robot_->set_robot_velocity(speeddata);
}

void RobotDriver::trim_event_callback(
    std_msgs::msg::Float32::ConstSharedPtr &msg) {
  RCLCPP_INFO(get_logger(), "Trim Event triggered");
  robot_->update_drivetrim(msg->data);
}

void RobotDriver::estop_trigger_event_callback(
    std_msgs::msg::Bool::ConstSharedPtr &msg) {
  if (msg->data == true) {
    RCLCPP_INFO(get_logger(), "Software Estop activated");
    estop_state_ = true;
    target_flipper_ = 0.0;
    robot_->send_estop(estop_state_);
    publish_estop_status();
  }
}

double RobotDriver::declare_number_(const std::string &name, double default_value) {
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  auto value = declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor);
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) return value.get<double>();
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
    return static_cast<double>(value.get<int64_t>());
  RCLCPP_ERROR(get_logger(), "parameter %s must be a number, using %f", name.c_str(), default_value);
  return default_value;
}

void RobotDriver::publish_estop_status() {
  std_msgs::msg::Bool msg;
  msg.data = estop_state_;
  estop_status_publisher_->publish(msg);
}

void RobotDriver::estop_reset_event_callback(
    std_msgs::msg::Bool::ConstSharedPtr &msg) {
  if (msg->data == true) {
    RCLCPP_INFO(get_logger(), "Software Estop deactivated");
    /* Drop whatever was commanded before the stop: without this the next control pass
     * re-applies it at full torque, and an estop does not make an operator let go of
     * the stick. Then wait for them to let go, which every input device shows either as
     * a centred command or as the command stream stopping. */
    target_linear_velocity_  = 0.0;
    last_linear_velocity_    = 0.0;
    last_incoming_angular_z_ = 0.0;
    last_angular_velocity_   = 0.0;
    target_flipper_          = 0.0;
    double stop_command[3] = {0.0, 0.0, 0.0};
    robot_->set_robot_velocity(stop_command);  /* before the release, or the loop applies the held command */
    estop_state_ = false;
    robot_->send_estop(estop_state_);
    publish_estop_status();
    holds_.hold_after_estop();
    RCLCPP_WARN(get_logger(),
                "estop released: ignoring commands until the control is centred or released");
  }
}

void RobotDriver::robot_info_request_callback(
    std_msgs::msg::Bool::ConstSharedPtr &msg) {
  if (msg->data == true) {
    publish_robot_info();
  }
}

void RobotDriver::watchdog_tick() {
  const double now = steady_clock_.now().seconds();
  const double dt = now - holds_.last_activity();
  const CommandHolds::Silence silence = holds_.watchdog(now, cmd_vel_timeout_sec_);
  if (silence.timed_out) {
    /* zero the targets and let publish_ramped_velocity(), the single writer,
     * ramp down; calling set_robot_velocity() here would race the ramp timer */
    target_linear_velocity_  = 0.0;
    last_incoming_angular_z_ = 0.0;
    target_flipper_          = 0.0;
    if (!halted_) {
      RCLCPP_WARN(get_logger(), "cmd_vel timeout (%.2fs > %.2fs). HALT.", dt, cmd_vel_timeout_sec_);
      halted_ = true;
    }
    /* an event-driven teleop publishes nothing when the operator lets go, so silence
     * counts as release too; without this the holds could never clear. Commands a
     * hold rejects are not silence (CommandHolds). */
    if (silence.stall_released || silence.estop_released) {
      const char *what = silence.stall_released && silence.estop_released
                             ? "stall and e-stop holds"
                             : silence.stall_released ? "stall hold" : "e-stop hold";
      if (holds_.awaiting_zero()) {
        RCLCPP_INFO(get_logger(), "no command for %.2f s: %s cleared; still waiting for a "
                                  "zero command after the link recovery", dt, what);
      } else {
        RCLCPP_INFO(get_logger(), "no command for %.2f s: %s cleared, commands are no longer held",
                    dt, what);
      }
    }
  }
}

/* ---- Rover Pro FW 20004+: parameter bridge, firmware closed loop, telemetry ---- */

/* 1 m/s of track speed in ERPM (192 ERPM per wheel rev, 0.8179 m per rev) */
static constexpr double PRO_ERPM_PER_MPS = 14085.0;
/* reg 134 unit */
static constexpr double PRO_LOOP_TICK_MS = 0.253;

bool RobotDriver::parse_pro_control_mode(const std::string &name, ProControlMode &mode) {
  if (name == "firmware_closed_loop") {
    mode = PRO_FIRMWARE_CLOSED_LOOP;
  } else if (name == "host_closed_loop" || name == "INDEPENDENT_WHEEL" ||
             name == "closed_loop" || name == "TRACTION_CONTROL") {
    mode = PRO_HOST_CLOSED_LOOP;
  } else if (name == "open_loop" || name == "OPEN_LOOP") {
    mode = PRO_OPEN_LOOP;
  } else {
    return false;
  }
  return true;
}

void RobotDriver::declare_fw_param(int id, long value, long lo, long hi, bool redeclare) {
  const ProFwParamSpec &spec = PRO_FW_PARAMS[id];
  const std::string name = pro_fw_param_ros_name(id);
  rcl_interfaces::msg::ParameterDescriptor d;
  const long first = pro_fw_param_first_layout(id);
  /* the default of every layout that has the id, where they differ */
  std::string defaults = std::to_string(spec.def) + " (20009)";
  if (id < PRO_FW_PARAM_COUNT_012E && PRO_FW_PARAMS_012E[id].def != spec.def) {
    defaults += ", " + std::to_string(PRO_FW_PARAMS_012E[id].def) + " (20008-cl)";
  }
  if (id < PRO_FW_PARAM_COUNT_0120 &&
      PRO_FW_PARAMS_0120[id].def !=
          (id < PRO_FW_PARAM_COUNT_012E ? PRO_FW_PARAMS_012E[id].def : spec.def)) {
    defaults += ", " + std::to_string(PRO_FW_PARAMS_0120[id].def) + " (20007)";
  }
  if (id < PRO_FW_PARAM_COUNT_0117 &&
      PRO_FW_PARAMS_0117[id].def != (id < PRO_FW_PARAM_COUNT_0120 ? PRO_FW_PARAMS_0120[id].def
                                                                   : spec.def)) {
    defaults += ", " + std::to_string(PRO_FW_PARAMS_0117[id].def) + " (20004..20006)";
  }
  char text[520];
  std::snprintf(text, sizeof(text),
                "Since %s (layout 0x%04lx): %s (id %d, readback reg %d) in %s; firmware default %s. "
                "Written to the board's RAM whenever the board becomes ready%s, unless "
                "fw_layout_<layout>.%s replaces it for that board's layout; a live set is "
                "applied only while the robot is stopped.",
                pro_fw_layout_firmware(first), first, spec.fw_name, id, 160 + 2 * id, spec.unit,
                defaults.c_str(),
                spec.protection ? " (only with allow_firmware_protection_params: true)" : "",
                spec.name);
  d.description = text;
  /* dynamic so the range can be re-declared from the board's own bounds */
  d.dynamic_typing = true;
  rcl_interfaces::msg::IntegerRange range;
  range.from_value = lo;
  range.to_value = hi;
  range.step = 1;
  d.integer_range.push_back(range);
  fw_declared_min_[id] = lo;
  fw_declared_max_[id] = hi;
  updating_fw_params_ = true;
  if (redeclare) {
    undeclare_parameter(name);
    declare_parameter(name, rclcpp::ParameterValue(static_cast<int64_t>(value)), d, true);
  } else {
    declare_parameter(name, rclcpp::ParameterValue(static_cast<int64_t>(value)), d);
  }
  updating_fw_params_ = false;
}

/* fw_profile as text: a string, or 20007 / 20008 given as an integer */
std::string RobotDriver::fw_profile_text(const rclcpp::ParameterValue &v) {
  if (v.get_type() == rclcpp::ParameterType::PARAMETER_STRING) return v.get<std::string>();
  if (v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
    return std::to_string(v.get<int64_t>());
  }
  return "?";
}

/*
 * fw_layout_<layout>.<name>: per-firmware replacements of fw.* /
 * fw_protection.* (name without the prefix), read at start. Only the keys in
 * the YAML are declared. A value is checked against that layout's compiled
 * range, so nothing outside a firmware's bounds is ever configured for it.
 */
void RobotDriver::setup_fw_layout_params(
    const std::map<std::string, rclcpp::ParameterValue> &given,
    const std::array<long, PRO_FW_PARAM_COUNT> &default_012e,
    const std::array<long, PRO_FW_PARAM_COUNT> &default_0130) {
  ProProtocolObject *pro = pro_robot();
  if (!pro) return;
  std::map<long, std::array<long, PRO_FW_PARAM_COUNT>> layouts;
  for (long l : {static_cast<long>(PRO_FW_PARAM_LAYOUT), static_cast<long>(PRO_FW_PARAM_LAYOUT_0120),
                 static_cast<long>(PRO_FW_PARAM_LAYOUT_012E),
                 static_cast<long>(PRO_FW_PARAM_LAYOUT_0130)}) {
    layouts[l].fill(-1);
  }
  layouts[PRO_FW_PARAM_LAYOUT_012E] = default_012e;
  layouts[PRO_FW_PARAM_LAYOUT_0130] = default_0130;
  const std::string prefix = "fw_layout_";
  for (const auto &entry : given) {
    const std::string &key = entry.first;
    if (key.rfind(prefix, 0) != 0) continue;
    const size_t dot = key.find('.', prefix.size());
    const std::string hex = key.substr(prefix.size(), dot == std::string::npos
                                                          ? std::string::npos
                                                          : dot - prefix.size());
    char *end = nullptr;
    const long layout = std::strtol(hex.c_str(), &end, 16);
    const int count = pro_fw_param_count(layout);
    if (dot == std::string::npos || hex.size() != 4 || *end != '\0' || count == 0) {
      RCLCPP_ERROR(get_logger(), "%s ignored: use fw_layout_0117 (FW 20004..20006), "
                                 "fw_layout_0120 (FW 20007), fw_layout_012e (FW 20008-cl) or "
                                 "fw_layout_0130 (FW 20009) followed by .<fw parameter name>",
                   key.c_str());
      continue;
    }
    const std::string pname = key.substr(dot + 1);
    const int id = pro_fw_param_id(pname);
    const ProFwParamSpec *table = pro_fw_param_table(layout);
    if (id < 0 || id >= count) {
      RCLCPP_ERROR(get_logger(), "%s ignored: %s is not a parameter of layout 0x%04lx (%s)",
                   key.c_str(), pname.c_str(), layout, pro_fw_layout_firmware(layout));
      continue;
    }
    const ProFwParamSpec &spec = table[id];
    rcl_interfaces::msg::ParameterDescriptor d;
    d.read_only = true;
    char text[320];
    std::snprintf(text, sizeof(text),
                  "Start-up. Replaces %s on a %s board (layout 0x%04lx): %s %s in %s, "
                  "[%u, %u] on that firmware, default %u.",
                  pro_fw_param_ros_name(id).c_str(), pro_fw_layout_firmware(layout), layout,
                  spec.fw_name, pname.c_str(), spec.unit, spec.min, spec.max, spec.def);
    d.description = text;
    long value = -1;
    try {
      const rclcpp::ParameterValue pv = declare_parameter(key, entry.second, d);
      if (pv.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) value = pv.get<int64_t>();
    } catch (const std::exception &e) {
      RCLCPP_ERROR(get_logger(), "%s ignored: %s", key.c_str(), e.what());
      continue;
    }
    if (value < 0) {
      RCLCPP_ERROR(get_logger(), "%s ignored: takes an integer in firmware units", key.c_str());
      continue;
    }
    if (value < spec.min || value > spec.max) {
      RCLCPP_ERROR(get_logger(), "%s = %ld ignored: outside [%u, %u] of %s", key.c_str(), value,
                   spec.min, spec.max, pro_fw_layout_firmware(layout));
      continue;
    }
    if (spec.protection && !allow_firmware_protection_params_) {
      RCLCPP_WARN(get_logger(), "%s not used: protection limits are written only with "
                                "allow_firmware_protection_params: true", key.c_str());
      continue;
    }
    layouts[layout][id] = value;
  }
  for (const auto &l : layouts) {
    std::string list;
    for (int id = 0; id < PRO_FW_PARAM_COUNT; id++) {
      if (l.second[id] < 0) continue;
      list += (list.empty() ? "" : ", ") + pro_fw_param_ros_name(id) + " " +
              std::to_string(l.second[id]);
    }
    if (!list.empty()) {
      RCLCPP_INFO(get_logger(), "on a %s board (layout 0x%04lx): %s", pro_fw_layout_firmware(l.first),
                  l.first, list.c_str());
    }
    pro->set_fw_param_layout_targets(l.first, l.second);
  }
}

void RobotDriver::setup_pro_fw_params() {
  ProProtocolObject *pro = pro_robot();
  if (!pro) return;
  allow_firmware_param_save_ = declare_parameter("allow_firmware_param_save", false);
  pro->set_allow_firmware_param_save(allow_firmware_param_save_);
  if (allow_firmware_param_save_) {
    RCLCPP_WARN(get_logger(), "allow_firmware_param_save is true: "
                              "~/save_firmware_params writes the board's flash");
  }
  allow_firmware_protection_params_ =
      declare_parameter("allow_firmware_protection_params", false);
  pro->set_allow_firmware_protection_params(allow_firmware_protection_params_);
  if (allow_firmware_protection_params_) {
    RCLCPP_WARN(get_logger(), "allow_firmware_protection_params is true: "
                              "fw_protection.* are written to the board");
  }
  /* firmware_closed_loop byte mapping: 0 = 50 bytes per m/s and fw.sp_scale as
   * configured (the tracked speed is command x sp_scale / 2817); > 0 = this
   * many bytes per m/s, fw.sp_scale = 140850 / it, and the driver follows the
   * board's SP_SCALE readback so the tracked speed is the command */
  {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description =
        "firmware_closed_loop bytes per m/s (start-up). 0 = 50 bytes per m/s with fw.sp_scale "
        "as configured. > 0: fw.sp_scale is derived as 140850 / value and the setpoint "
        "follows the board's SP_SCALE, so a value below 50 raises the closed-loop range to "
        "125 / value m/s (40 = 3.1 m/s). SP_SCALE max 5000 on FW 20007 (value >= 28.2), "
        "3000 on 20004..20006 (value >= 47). Open loop and host_closed_loop keep 50.";
    d.read_only = true;
    pro_bytes_per_mps_ = declare_parameter("pro_bytes_per_mps", 0.0, d);
    const double lo = PRO_SP_SCALE_PER_BYTES_PER_MPS / 5000.0;
    const double hi = PRO_SP_SCALE_PER_BYTES_PER_MPS / 100.0;
    if (!std::isfinite(pro_bytes_per_mps_) || pro_bytes_per_mps_ < 0.0 ||
        (pro_bytes_per_mps_ > 0.0 && (pro_bytes_per_mps_ < lo || pro_bytes_per_mps_ > hi))) {
      RCLCPP_ERROR(get_logger(), "pro_bytes_per_mps %g gives an SP_SCALE outside [100, 5000] "
                                 "(needs 0 or %.2f..%.1f): using 0 (50 bytes per m/s)",
                   pro_bytes_per_mps_, lo, hi);
      pro_bytes_per_mps_ = 0.0;
    }
  }
  /* fw.*: the fleet tuning in pro_config.yaml is the source of truth;
   * fw_protection.*: only with allow_firmware_protection_params. Before the
   * board's layout is known a value is checked against the widest range of the
   * supported layouts; the board's own bounds decide once it is read. */
  std::array<long, PRO_FW_PARAM_COUNT> targets{};
  const auto &given = get_node_parameters_interface()->get_parameter_overrides();
  /* a fw.* left out of the YAML means each firmware's own default: the 20007
   * one (as before) everywhere, the 20008-cl one on a 0x012E board where it
   * differs (KP 250), and the 20009 one on a 0x0130 board where that differs
   * from 20008-cl (TACH_FAULT_U 400). A 0x0130 board gets the 0x012E
   * replacements first, then its own. */
  std::array<long, PRO_FW_PARAM_COUNT> default_012e{};
  std::array<long, PRO_FW_PARAM_COUNT> default_0130{};
  default_012e.fill(-1);
  default_0130.fill(-1);
  for (int id = 0; id < PRO_FW_PARAM_COUNT; id++) {
    const ProFwParamSpec &spec = PRO_FW_PARAMS[id];
    const std::string name = pro_fw_param_ros_name(id);
    long lo = 0, hi = 0;
    pro_fw_param_range(id, lo, hi);
    const long def012e = id < PRO_FW_PARAM_COUNT_012E ? PRO_FW_PARAMS_012E[id].def : spec.def;
    const long def = id < PRO_FW_PARAM_COUNT_0120 ? PRO_FW_PARAMS_0120[id].def : def012e;
    if (!given.count(name) && def != def012e) default_012e[id] = def012e;
    if (!given.count(name) && def012e != spec.def) default_0130[id] = spec.def;
    long value = def;
    try {
      declare_fw_param(id, def, lo, hi, false);
      const rclcpp::Parameter p = get_parameter(name);
      if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        value = p.as_int();
      } else if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE &&
                 std::isfinite(p.as_double())) {
        value = std::lround(p.as_double());
        RCLCPP_WARN(get_logger(), "%s %g is not an integer, using %ld",
                    name.c_str(), p.as_double(), value);
      } else {
        RCLCPP_ERROR(get_logger(), "%s must be an integer, using the firmware default %ld",
                     name.c_str(), def);
      }
      if (id == 11 && pro_bytes_per_mps_ > 0.0) {
        /* the pair: fw.sp_scale follows pro_bytes_per_mps */
        const long derived = std::lround(PRO_SP_SCALE_PER_BYTES_PER_MPS / pro_bytes_per_mps_);
        if (derived != value) {
          RCLCPP_WARN(get_logger(), "fw.sp_scale %ld replaced by %ld = 140850 / "
                                    "pro_bytes_per_mps %.2f", value, derived, pro_bytes_per_mps_);
        }
        value = derived;
      }
      if (value < lo || value > hi) {
        RCLCPP_ERROR(get_logger(), "%s %ld is outside [%ld, %ld], using the firmware default %ld",
                     name.c_str(), value, lo, hi, def);
        value = def;
      }
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER || p.as_int() != value) {
        updating_fw_params_ = true;
        set_parameter(rclcpp::Parameter(name, static_cast<int64_t>(value)));
        updating_fw_params_ = false;
      }
    } catch (const rclcpp::exceptions::InvalidParameterValueException &e) {
      updating_fw_params_ = false;
      RCLCPP_ERROR(get_logger(), "%s: %s; using the firmware default %ld", name.c_str(),
                   e.what(), def);
      value = def;
      declare_fw_param(id, value, lo, hi, true);
    }
    targets[id] = (spec.protection && !allow_firmware_protection_params_) ? -1 : value;
  }
  pro->set_fw_param_targets(targets);
  setup_fw_layout_params(given, default_012e, default_0130);
  {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description =
        "FW 20008-cl / 20009 (layout 0x012E / 0x0130) only. configured = fw.* with the "
        "fw_layout_012e.* (and on 20009 fw_layout_0130.*) "
        "replacements. 20007 = what a FW 20007 board gets (fw.* with fw_layout_0120.*, so "
        "KP 150 and its meas_alpha) with est_edges, ks_run_*, v_break, ka, kv_hi, kp_lo and "
        "cl_flags at 0: the 20007 controller on the same flash, for A/B runs. A live set "
        "writes every value that changes (robot stopped; all range-checked first) and "
        "fw.* follow. Refused on other layouts. 20008 is the same as configured; the "
        "numbers may be given as integers (ros2 param set ... fw_profile 20007).";
    d.dynamic_typing = true;
    const std::string name = fw_profile_text(
        declare_parameter("fw_profile", rclcpp::ParameterValue(std::string("configured")), d));
    ProFwProfile profile = PRO_FW_PROFILE_CONFIGURED;
    if (!pro_fw_profile_parse(name, profile)) {
      RCLCPP_ERROR(get_logger(), "fw_profile '%s' is not configured or 20007: using configured",
                   name.c_str());
    }
    if (profile != PRO_FW_PROFILE_CONFIGURED) {
      const ProFwResult r = pro->set_fw_profile(profile);
      RCLCPP_WARN(get_logger(), "%s", r.message.c_str());
    }
  }
  pro->set_closed_loop_matched(pro_bytes_per_mps_ > 0.0);
  {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description =
        "firmware_closed_loop: carry each side's rounding remainder to the next frame so the "
        "average setpoint is the commanded speed instead of the nearest 0.020 m/s step "
        "(0.1 rad/s in place otherwise asks for 0.020 m/s per side, not 0.030). Start-up only.";
    d.read_only = true;
    const bool dither = declare_parameter("pro_setpoint_dither", false, d);
    pro->set_setpoint_dither(dither);
    if (dither) {
      RCLCPP_INFO(get_logger(), "firmware_closed_loop: setpoint dither on (average = command)");
    }
  }
  if (pro_bytes_per_mps_ > 0.0) {
    RCLCPP_INFO(get_logger(), "firmware_closed_loop: %.2f bytes per m/s (fw.sp_scale %ld), "
                              "range +-%.2f m/s; the setpoint follows the board's SP_SCALE",
                pro_bytes_per_mps_, targets[11], 125.0 / pro_bytes_per_mps_);
  }
  /* FW 20007 fan chip thresholds, settable at run time */
  {
    ProThermalConfig c;
    c.warn_c = declare_number_("thermal_warn_c", c.warn_c);
    c.error_c = declare_number_("thermal_error_c", c.error_c);
    c.fan_fault_s = declare_number_("fan_fault_s", c.fan_fault_s);
    for (const auto &line : c.validate()) RCLCPP_WARN(get_logger(), "%s", line.c_str());
    thermal_monitor_.set_config(c);
  }
  {
    /* FW 20006 flipper offset: per chassis, so -1 (leave the board's) by default */
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description =
        "FW 20006 flipper angle offset in degrees (id 64, readback reg 156), -1 = leave "
        "the board's value. The firmware stores it to flash at once, so it is written "
        "only when it differs.";
    rcl_interfaces::msg::IntegerRange range;
    range.from_value = -1;
    range.to_value = 359;
    range.step = 1;
    d.integer_range.push_back(range);
    long offset = -1;
    try {
      offset = declare_parameter("fw.flipper_offset", -1, d);
    } catch (const rclcpp::exceptions::InvalidParameterValueException &e) {
      RCLCPP_ERROR(get_logger(), "fw.flipper_offset: %s; leaving the board's value", e.what());
      declare_parameter("fw.flipper_offset", -1, d, true);
    }
    pro->set_flipper_offset_target(offset);
  }
  /* host_closed_loop feedforward, firmware units; all 0 = legacy feed-through */
  host_ff_.ks_l = declare_number_("host_ff.ks_l", 0.0);
  host_ff_.ks_r = declare_number_("host_ff.ks_r", 0.0);
  host_ff_.ks_l_rev = declare_number_("host_ff.ks_l_rev", 0.0);
  host_ff_.ks_r_rev = declare_number_("host_ff.ks_r_rev", 0.0);
  host_ff_.kv_l = declare_number_("host_ff.kv_l", 0.0);
  host_ff_.kv_r = declare_number_("host_ff.kv_r", 0.0);
  /* the same check as a run-time set: kS 0..3000 (the firmware's KS range), kV 0..20000 */
  for (auto &f : {std::make_pair("ks_l", &host_ff_.ks_l), std::make_pair("ks_r", &host_ff_.ks_r),
                  std::make_pair("ks_l_rev", &host_ff_.ks_l_rev),
                  std::make_pair("ks_r_rev", &host_ff_.ks_r_rev),
                  std::make_pair("kv_l", &host_ff_.kv_l), std::make_pair("kv_r", &host_ff_.kv_r)}) {
    if (!pro_host_ff_value_ok(f.first, *f.second)) {
      RCLCPP_ERROR(get_logger(), "host_ff.%s %f outside [0, %.0f], using 0", f.first, *f.second,
                   f.first[1] == 's' ? PRO_HOST_KS_MAX : PRO_HOST_KV_MAX);
      *f.second = 0.0;
    }
  }
  pro->set_host_feedforward(host_ff_);
  /* turn shaping: real yaw / track-speed yaw (4WD 0.61, tracks ~0.98), command compensation
   * and the spin cap per side (m/s, 0 = off); all settable at run time */
  turn_traction_factor_ = declare_number_("turn_traction_factor", 0.61);
  if (!std::isfinite(turn_traction_factor_) || turn_traction_factor_ < 0.2 || turn_traction_factor_ > 1.0) {
    RCLCPP_ERROR(get_logger(), "turn_traction_factor %f outside 0.2..1, using 0.61", turn_traction_factor_);
    turn_traction_factor_ = 0.61;
  }
  turn_compensation_ = declare_parameter("turn_compensation", false);
  /* per-robot battery voltage calibration (regs 24/26), V per ADC count; start-up only */
  {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.read_only = true;
    d.dynamic_typing = true;
    d.description =
        "Battery section voltage per ADC count (reg 24 = A, reg 26 = B), from a meter at the "
        "battery terminals. Range 0.0160..0.0185. Start-up only.";
    const rclcpp::ParameterValue values[2] = {
        declare_parameter("battery_volts_per_count_a",
                          rclcpp::ParameterValue(PRO_BATTERY_V_PER_COUNT_A_DEFAULT), d),
        declare_parameter("battery_volts_per_count_b",
                          rclcpp::ParameterValue(PRO_BATTERY_V_PER_COUNT_B_DEFAULT), d)};
    for (int i = 0; i < 2; i++) {
      const auto &v = values[i];
      if (v.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        battery_calibration_.volts_per_count[i] = v.get<double>();
      } else if (v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        battery_calibration_.volts_per_count[i] = static_cast<double>(v.get<int64_t>());
      } else {
        battery_calibration_.volts_per_count[i] = std::nan("");  // replaced below
      }
    }
    for (const auto &line : battery_calibration_.validate()) {
      RCLCPP_ERROR(get_logger(), "%s", line.c_str());
    }
    RCLCPP_INFO(get_logger(), "battery voltage scale: A %.2f mV/count, B %.2f mV/count",
                battery_calibration_.volts_per_count[0] * 1000.0,
                battery_calibration_.volts_per_count[1] * 1000.0);
  }
  max_turn_side_speed_ = declare_number_("max_turn_side_speed", 0.0);
  if (!std::isfinite(max_turn_side_speed_) || max_turn_side_speed_ < 0.0) max_turn_side_speed_ = 0.0;
  turn_compensation_fade_speed_ = declare_number_("turn_compensation_fade_speed", 0.0);
  if (!std::isfinite(turn_compensation_fade_speed_) || turn_compensation_fade_speed_ < 0.0)
    turn_compensation_fade_speed_ = 0.0;
  pro->set_turn_shaping(turn_traction_factor_, turn_compensation_, max_turn_side_speed_,
                        turn_compensation_fade_speed_);
  /* turn-first side ramp, m/s^2 per side (0 = off); keep at or below fw.sp_accel / sp_decel */
  side_accel_limit_ = declare_number_("side_accel_limit", 0.0);
  side_decel_limit_ = declare_number_("side_decel_limit", 0.0);
  if (!std::isfinite(side_accel_limit_) || side_accel_limit_ < 0.0) side_accel_limit_ = 0.0;
  if (!std::isfinite(side_decel_limit_) || side_decel_limit_ < 0.0) side_decel_limit_ = 0.0;
  pro->set_side_ramp(side_accel_limit_, side_decel_limit_);
  RCLCPP_INFO(get_logger(), "turn-first side ramp: accel %.2f, decel %.2f m/s^2%s", side_accel_limit_,
              side_decel_limit_, side_accel_limit_ > 0.0 && side_decel_limit_ > 0.0 ? "" : " (off)");
  RCLCPP_INFO(get_logger(), "turn shaping: traction factor %.3f, compensation %s (fades out by %.2f m/s), "
              "spin cap %.2f m/s per side%s",
              turn_traction_factor_, turn_compensation_ ? "on" : "off", turn_compensation_fade_speed_,
              max_turn_side_speed_, max_turn_side_speed_ > 0.0 ? "" : " (off)");
  if (host_ff_.enabled()) {
    RCLCPP_INFO(get_logger(), "host_closed_loop feedforward kS %.0f/%.0f fwd %.0f/%.0f rev "
                              "(0.1 duty), kV %.0f/%.0f (1e-5 duty/ERPM)",
                host_ff_.ks_l, host_ff_.ks_r, host_ff_.ks_l_rev, host_ff_.ks_r_rev,
                host_ff_.kv_l, host_ff_.kv_r);
  }
  /* before identification this only records the choice */
  if (pro_control_mode_auto_) {
    pro->set_control_mode_auto();
  } else {
    pro->set_control_mode(pro_control_mode_);
  }

  save_fw_params_service_ = create_service<std_srvs::srv::Trigger>(
      "~/save_firmware_params",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        ProProtocolObject *p = pro_robot();
        response->success = false;
        if (!p) {
          response->message = "not a Rover Pro";
          return;
        }
        if (!allow_firmware_param_save_) {
          response->message =
              "refused: allow_firmware_param_save is false, so the board's flash is "
              "not written. The parameters stay in the board's RAM and the driver "
              "writes them again at every start";
          RCLCPP_WARN(get_logger(), "save_firmware_params %s", response->message.c_str());
          return;
        }
        const ProFwResult r = p->fw_save();
        response->success = r.ok;
        response->message = r.message;
        if (r.ok) {
          RCLCPP_INFO(get_logger(), "firmware parameters %s", r.message.c_str());
        } else {
          RCLCPP_ERROR(get_logger(), "save_firmware_params: %s", r.message.c_str());
        }
      });
  factory_reset_fw_params_service_ = create_service<std_srvs::srv::Trigger>(
      "~/factory_reset_firmware_params",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        ProProtocolObject *p = pro_robot();
        response->success = false;
        if (!p) {
          response->message = "not a Rover Pro";
          return;
        }
        const ProFwResult r = p->fw_factory_reset();
        response->success = r.ok;
        response->message = r.message;
        /* the fw.* parameters follow what the board now holds; a refused reset
         * changed nothing, so they keep the driver's targets */
        if (r.ok) {
          const ProBoardInfo board = p->board_info();
          updating_fw_params_ = true;
          for (int id = 0; id < board.param_count; id++) {
            if (board.value[id] < 0) continue;
            if (PRO_FW_PARAMS[id].protection && !allow_firmware_protection_params_) continue;
            set_parameter(rclcpp::Parameter(pro_fw_param_ros_name(id),
                                            static_cast<int64_t>(board.value[id])));
          }
          updating_fw_params_ = false;
        }
        if (r.ok) {
          RCLCPP_WARN(get_logger(), "factory_reset_firmware_params: %s; fw.* now hold "
                                    "the defaults until the next restart", r.message.c_str());
        } else {
          RCLCPP_ERROR(get_logger(), "factory_reset_firmware_params: %s", r.message.c_str());
        }
      });
  controller_state_publisher_ =
      create_publisher<std_msgs::msg::Float32MultiArray>("~/controller_state", rclcpp::QoS(10));
  controller_state_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / CONTROLLER_STATE_HZ_),
      [this]() { publish_controller_state(); });
  controller_diagnostics_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / CONTROLLER_DIAGNOSTICS_HZ_),
      [this]() { publish_controller_diagnostics(); });
}

rcl_interfaces::msg::SetParametersResult RobotDriver::on_pro_parameters(
    const std::vector<rclcpp::Parameter> &params) {
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  if (updating_fw_params_) return result;
  ProProtocolObject *pro = pro_robot();
  auto fail = [&result](const std::string &why) {
    result.successful = false;
    result.reason = why;
  };
  for (const auto &p : params) {
    const std::string &name = p.get_name();
    if (name == "allow_firmware_param_save") {
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
        fail("allow_firmware_param_save takes true or false");
        break;
      }
      allow_firmware_param_save_ = p.as_bool();
      if (pro) pro->set_allow_firmware_param_save(allow_firmware_param_save_);
      RCLCPP_WARN(get_logger(), "allow_firmware_param_save is now %s",
                  allow_firmware_param_save_ ? "true" : "false");
    } else if (name == "control_mode") {
      ProControlMode mode = PRO_OPEN_LOOP;
      const bool automatic = p.get_type() == rclcpp::ParameterType::PARAMETER_STRING &&
                             p.as_string() == "auto";
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_STRING ||
          (!automatic && !parse_pro_control_mode(p.as_string(), mode))) {
        fail("control_mode is auto, firmware_closed_loop, host_closed_loop or open_loop");
        break;
      }
      if (!pro) {
        fail("control_mode can only change at run time on the Rover Pro");
        break;
      }
      const ProFwResult r = automatic ? pro->set_control_mode_auto() : pro->set_control_mode(mode);
      if (!r.ok) {
        fail(r.message);
        break;
      }
      pro_control_mode_auto_ = automatic;
      pro_control_mode_ = pro->board_info().mode_requested;
      RCLCPP_INFO(get_logger(), "control_mode: %s", r.message.c_str());
    } else if (name == "allow_firmware_protection_params") {
      fail("allow_firmware_protection_params is read at start only; restart to change it");
      break;
    } else if (name == "fw_profile") {
      ProFwProfile profile;
      if (!pro_fw_profile_parse(fw_profile_text(p.get_parameter_value()), profile)) {
        fail("fw_profile is configured (or 20008) or 20007");
        break;
      }
      if (!pro) {
        fail("fw_profile exists on the Rover Pro only");
        break;
      }
      const ProFwResult r = pro->set_fw_profile(profile);
      if (!r.ok) {
        fail(r.message);
        RCLCPP_WARN(get_logger(), "fw_profile rejected: %s", r.message.c_str());
        break;
      }
      /* fw.* follow the new targets on the next board tick (a parameter
       * cannot be set from inside this callback) */
      fw_reflect_pending_ = true;
      RCLCPP_INFO(get_logger(), "%s", r.message.c_str());
    } else if (name == "motor_control_p_gain" || name == "motor_control_i_gain" ||
               name == "motor_control_d_gain") {
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE &&
          p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
        fail(name + " takes a number");
        break;
      }
      const double v = p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE
                           ? p.as_double() : static_cast<double>(p.as_int());
      if (!std::isfinite(v) || v < 0.0) {
        fail(name + " must be a finite number >= 0");
        break;
      }
      host_pid_[name == "motor_control_p_gain" ? 0 : name == "motor_control_i_gain" ? 1 : 2] = v;
      if (pro) pro->set_host_pid(host_pid_[0], host_pid_[1], host_pid_[2]);
      RCLCPP_INFO(get_logger(), "host PID now P %.4f I %.4f D %.4f (integrators restarted)",
                  host_pid_[0], host_pid_[1], host_pid_[2]);
    } else if (name == "max_linear_acceleration" || name == "max_angular_acceleration" ||
               name == "max_angular_deceleration" || name == "max_velocity_step") {
      /* Pro: the ramp limits apply on the next velocity cycle (0 = unlimited), so a
       * tuning run can switch them off for clean steps and teleop can turn them back on */
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE &&
          p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
        fail(name + " takes a number");
        break;
      }
      const double v = p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE
                           ? p.as_double() : static_cast<double>(p.as_int());
      if (!std::isfinite(v) || v < 0.0) {
        fail(name + " must be a finite number >= 0 (0 = unlimited)");
        break;
      }
      if (name == "max_linear_acceleration") {
        max_linear_acceleration_ = static_cast<float>(v);
      } else if (name == "max_angular_acceleration") {
        max_angular_acceleration_ = static_cast<float>(v);
      } else if (name == "max_angular_deceleration") {
        max_angular_deceleration_ = v;
      } else {
        max_velocity_step_ = v;
      }
      RCLCPP_INFO(get_logger(), "%s = %.3f (0 = unlimited)", name.c_str(), v);
    } else if (name == "turn_traction_factor" || name == "max_turn_side_speed" ||
               name == "turn_compensation_fade_speed") {
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE &&
          p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
        fail(name + " takes a number");
        break;
      }
      const double v = p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE
                           ? p.as_double() : static_cast<double>(p.as_int());
      if (name == "turn_traction_factor") {
        if (!std::isfinite(v) || v < 0.2 || v > 1.0) {
          fail("turn_traction_factor must be 0.2..1");
          break;
        }
        turn_traction_factor_ = v;
      } else {
        if (!std::isfinite(v) || v < 0.0) {
          fail(name + " must be >= 0 (0 = off)");
          break;
        }
        (name == "max_turn_side_speed" ? max_turn_side_speed_ : turn_compensation_fade_speed_) = v;
      }
      if (pro) pro->set_turn_shaping(turn_traction_factor_, turn_compensation_, max_turn_side_speed_,
                                     turn_compensation_fade_speed_);
      RCLCPP_INFO(get_logger(), "%s = %.3f", name.c_str(), v);
    } else if (name == "side_accel_limit" || name == "side_decel_limit") {
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE &&
          p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
        fail(name + " takes a number");
        break;
      }
      const double v = p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE
                           ? p.as_double() : static_cast<double>(p.as_int());
      if (!std::isfinite(v) || v < 0.0) {
        fail(name + " must be >= 0 (0 = off)");
        break;
      }
      (name == "side_accel_limit" ? side_accel_limit_ : side_decel_limit_) = v;
      if (pro) pro->set_side_ramp(side_accel_limit_, side_decel_limit_);
      RCLCPP_INFO(get_logger(), "%s = %.3f m/s^2", name.c_str(), v);
    } else if (name == "turn_compensation") {
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
        fail("turn_compensation takes true/false");
        break;
      }
      turn_compensation_ = p.as_bool();
      if (pro) pro->set_turn_shaping(turn_traction_factor_, turn_compensation_, max_turn_side_speed_,
                                     turn_compensation_fade_speed_);
      RCLCPP_INFO(get_logger(), "turn_compensation = %s", turn_compensation_ ? "true" : "false");
    } else if (name == "tracking_abs_mps" || name == "tracking_rel" ||
               name == "tracking_time_s" || name == "stall_min_cmd_mps" ||
               name == "stall_max_meas_mps" || name == "stall_time_s" ||
               name == "monitor_settle_s") {
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE &&
          p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
        fail(name + " takes a number");
        break;
      }
      const double v = p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE
                           ? p.as_double() : static_cast<double>(p.as_int());
      if (!std::isfinite(v) || v < 0.0) {
        fail(name + " must be a finite number >= 0");
        break;
      }
      ProMonitorConfig c = tracking_monitor_.config();
      double *field = name == "tracking_abs_mps" ? &c.tracking_abs_mps
                    : name == "tracking_rel" ? &c.tracking_rel
                    : name == "tracking_time_s" ? &c.tracking_time_s
                    : name == "stall_min_cmd_mps" ? &c.stall_min_cmd_mps
                    : name == "stall_max_meas_mps" ? &c.stall_max_meas_mps
                    : name == "stall_time_s" ? &c.stall_time_s : &c.settle_s;
      *field = v;
      tracking_monitor_.set_config(c);
      RCLCPP_INFO(get_logger(), "%s = %.3f", name.c_str(), v);
    } else if (name == "thermal_warn_c" || name == "thermal_error_c" || name == "fan_fault_s") {
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE &&
          p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
        fail(name + " takes a number");
        break;
      }
      const double v = p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE
                           ? p.as_double() : static_cast<double>(p.as_int());
      ProThermalConfig c = thermal_monitor_.config();
      (name == "thermal_warn_c" ? c.warn_c : name == "thermal_error_c" ? c.error_c
                                                                        : c.fan_fault_s) = v;
      if (!std::isfinite(v) || v < 0.0 || c.error_c < c.warn_c) {
        fail(name + " must be a finite number >= 0, with thermal_error_c >= thermal_warn_c");
        break;
      }
      thermal_monitor_.set_config(c);
      pro_diag_.set_thermal_config(c);
      RCLCPP_INFO(get_logger(), "%s = %.1f", name.c_str(), v);
    } else if (name == "stall_action") {
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_STRING ||
          (p.as_string() != "warn" && p.as_string() != "stop")) {
        fail("stall_action is warn or stop");
        break;
      }
      stall_stop_ = p.as_string() == "stop";
      RCLCPP_INFO(get_logger(), "stall_action = %s", p.as_string().c_str());
    } else if (name == "open_loop_ff") {
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
        fail("open_loop_ff takes true or false");
        break;
      }
      open_loop_ff_ = p.as_bool();
      if (pro) pro->set_open_loop_feedforward(open_loop_ff_);
      RCLCPP_INFO(get_logger(), "open_loop_ff = %s", open_loop_ff_ ? "true" : "false");
      if (open_loop_ff_ && host_ff_.ks_l == 0 && host_ff_.ks_r == 0 &&
          host_ff_.ks_l_rev == 0 && host_ff_.ks_r_rev == 0) {
        RCLCPP_WARN(get_logger(), "open_loop_ff is on but host_ff.ks_* are all 0: no effect");
      }
    } else if (name == "nav2_node_patterns" || name == "nav2_check_topics") {
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
        fail(name + " takes a list of strings");
        break;
      }
      (name == "nav2_node_patterns" ? nav2_node_patterns_ : nav2_check_topics_) =
          p.as_string_array();
      nav2_warned_.clear();
    } else if (name.rfind("host_ff.", 0) == 0) {
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE &&
          p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
        fail(name + " takes a number in firmware units");
        break;
      }
      const double v = p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE
                           ? p.as_double() : static_cast<double>(p.as_int());
      const std::string k = name.substr(8);
      if (!pro_host_ff_value_ok(k, v)) {
        fail(name + (k.rfind("ks", 0) == 0 ? " must be in [0, 3000]" : " must be in [0, 20000]"));
        break;
      }
      double *field = k == "ks_l" ? &host_ff_.ks_l : k == "ks_r" ? &host_ff_.ks_r
                    : k == "ks_l_rev" ? &host_ff_.ks_l_rev : k == "ks_r_rev" ? &host_ff_.ks_r_rev
                    : k == "kv_l" ? &host_ff_.kv_l : k == "kv_r" ? &host_ff_.kv_r : nullptr;
      if (!field) {
        fail(name + " is not a host feedforward parameter");
        break;
      }
      *field = v;
      if (pro) pro->set_host_feedforward(host_ff_);
      RCLCPP_INFO(get_logger(), "%s = %.1f", name.c_str(), v);
    } else if (name.rfind("fw.", 0) == 0 || name.rfind("fw_protection.", 0) == 0) {
      const int id = pro_fw_param_from_ros_name(name);
      if (id < 0) {
        fail(name + " is not a firmware parameter");
        break;
      }
      if (id < PRO_FW_PARAM_COUNT && PRO_FW_PARAMS[id].protection &&
          !allow_firmware_protection_params_) {
        fail(name + " is a protection limit: written only with "
                    "allow_firmware_protection_params: true (start-up setting)");
        break;
      }
      if (id == PRO_FW_FLIPPER_OFFSET_ID && p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER &&
          p.as_int() == -1) {
        if (pro) pro->set_flipper_offset_target(-1);
        continue;
      }
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
        fail(name + " takes an integer in firmware units (see its description)");
        break;
      }
      if (!pro) {
        fail("firmware parameters exist on the Rover Pro only");
        break;
      }
      const ProFwResult r = pro->fw_param_set(id, p.as_int());
      if (!r.ok) {
        fail(r.message);
        RCLCPP_WARN(get_logger(), "%s rejected: %s", name.c_str(), r.message.c_str());
        break;
      }
      RCLCPP_INFO(get_logger(), "%s", r.message.c_str());
    }
  }
  return result;
}

/* ---- Rover Pro open-loop honesty: tracking/stall monitor, Nav2 guard ---- */

void RobotDriver::setup_pro_monitors() {
  ProProtocolObject *pro = pro_robot();
  if (!pro) return;
  ProMonitorConfig c;
  c.tracking_abs_mps = declare_number_("tracking_abs_mps", c.tracking_abs_mps);
  c.tracking_rel = declare_number_("tracking_rel", c.tracking_rel);
  c.tracking_time_s = declare_number_("tracking_time_s", c.tracking_time_s);
  c.stall_min_cmd_mps = declare_number_("stall_min_cmd_mps", c.stall_min_cmd_mps);
  c.stall_max_meas_mps = declare_number_("stall_max_meas_mps", c.stall_max_meas_mps);
  c.stall_time_s = declare_number_("stall_time_s", c.stall_time_s);
  c.settle_s = declare_number_("monitor_settle_s", c.settle_s);
  for (const auto &line : c.validate()) RCLCPP_WARN(get_logger(), "%s", line.c_str());
  tracking_monitor_.set_config(c);
  const std::string action = declare_parameter("stall_action", std::string("warn"));
  if (action != "warn" && action != "stop") {
    RCLCPP_WARN(get_logger(), "stall_action '%s' is not warn or stop: using warn",
                action.c_str());
  }
  stall_stop_ = action == "stop";
  open_loop_ff_ = declare_parameter("open_loop_ff", false);
  pro->set_open_loop_feedforward(open_loop_ff_);
  if (open_loop_ff_) {
    RCLCPP_INFO(get_logger(), "open_loop_ff: open_loop adds host_ff kS %.0f/%.0f fwd "
                              "%.0f/%.0f rev (0.1 duty) to non-zero commands",
                host_ff_.ks_l, host_ff_.ks_r, host_ff_.ks_l_rev, host_ff_.ks_r_rev);
  }
  nav2_node_patterns_ = declare_parameter(
      "nav2_node_patterns",
      std::vector<std::string>{"controller_server", "velocity_smoother", "bt_navigator"});
  nav2_check_topics_ =
      declare_parameter("nav2_check_topics", std::vector<std::string>{});
  monitor_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / MONITOR_HZ_),
                                     [this]() { monitor_tick(); });
  nav2_timer_ = create_wall_timer(1s, [this]() { nav2_tick(); });
}

bool RobotDriver::pro_open_loop_active() {
  ProProtocolObject *pro = pro_robot();
  if (!pro) return false;
  return pro->firmware_info().state == ProFirmwareInfo::RESOLVED &&
         pro->board_info().mode_active == PRO_OPEN_LOOP;
}

void RobotDriver::monitor_tick() {
  ProProtocolObject *pro = pro_robot();
  if (!pro) return;
  const ProSideSpeeds s = pro->side_speeds();
  const bool valid = s.valid && !pro_link_down_ && !estop_state_;
  const double now = steady_clock_.now().seconds();
  const ProTrackingMonitor::Events ev =
      tracking_monitor_.update(now, s.commanded, s.measured, valid);
  static const char *const side_name[2] = {"left", "right"};
  /* one WARN per event, at most one per side and kind every 5 s */
  auto due = [&](int kind, int side) {
    if (now - monitor_logged_s_[kind][side] < MONITOR_LOG_PERIOD_S_) return false;
    monitor_logged_s_[kind][side] = now;
    return true;
  };
  for (int i = 0; i < 2; i++) {
    const ProSideMonitor &m = tracking_monitor_.side(i);
    if (ev.tracking_started[i] && due(0, i)) {
      RCLCPP_WARN(get_logger(),
                  "%s track not following the command (%s): commanded %.2f m/s, "
                  "measured %.2f m/s for %.1f s", side_name[i],
                  pro_control_mode_name(pro->board_info().mode_active),
                  m.commanded, m.measured, m.tracking_s);
    }
    if (ev.stall_started[i] && due(1, i)) {
      RCLCPP_WARN(get_logger(),
                  "%s track stalled (%s): commanded %.2f m/s, measured %.2f m/s "
                  "for %.1f s (blocked track or open-loop dead band)%s",
                  side_name[i], pro_control_mode_name(pro->board_info().mode_active),
                  m.commanded, m.measured, m.stall_s,
                  stall_stop_ ? ": command zeroed until it returns to 0" : "");
    }
  }
  if (stall_stop_ && (ev.stall_started[0] || ev.stall_started[1])) {
    /* like an e-stop release: the ramp brings the command to 0 and nothing
     * drives again until the command is back at 0 or the stream stops */
    target_linear_velocity_ = 0.0;
    last_incoming_angular_z_ = 0.0;
    target_flipper_ = 0.0;
    holds_.hold_after_stall();
  }
}

void RobotDriver::nav2_tick() {
  if (!pro_robot()) return;
  std::vector<std::string> topics = {speed_topic_};
  for (const auto &t : nav2_check_topics_) {
    if (!t.empty() && std::find(topics.begin(), topics.end(), t) == topics.end()) {
      topics.push_back(t);
    }
  }
  std::vector<std::string> nodes;
  for (const auto &t : topics) {
    std::vector<rclcpp::TopicEndpointInfo> infos;
    try {
      infos = get_publishers_info_by_topic(t);
    } catch (const std::exception &e) {
      RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 60000,
                           "Nav2 guard: cannot list publishers of %s: %s", t.c_str(), e.what());
      continue;
    }
    for (const auto &info : infos) {
      const std::string ns = info.node_namespace();
      nodes.push_back((ns.empty() || ns == "/" ? "/" : ns + "/") + info.node_name());
    }
  }
  nav2_publishers_ = pro_nav2_publishers(nodes, nav2_node_patterns_);
  std::string joined;
  for (const auto &n : nav2_publishers_) joined += (joined.empty() ? "" : ",") + n;
  const bool warn = pro_open_loop_active() && !nav2_publishers_.empty();
  const std::string key = warn ? joined : std::string();
  if (key != nav2_warned_) {
    if (warn) {
      RCLCPP_WARN(get_logger(), "Nav2 (%s) publishes on the velocity input while the "
                                "Rover Pro runs open_loop: speed is not regulated; use "
                                "firmware_closed_loop or host_closed_loop", joined.c_str());
    }
    nav2_warned_ = key;
  }
}

/* fw.* / fw_protection.* show what the driver wants on the connected board:
 * the per-layout replacements and fw_profile included */
void RobotDriver::reflect_fw_targets(const ProBoardInfo &b) {
  std::string changed;
  updating_fw_params_ = true;
  for (int id = 0; id < b.param_count; id++) {
    const long t = b.target[id];
    if (t < 0) continue;
    const std::string name = pro_fw_param_ros_name(id);
    if (!has_parameter(name)) continue;
    const rclcpp::Parameter p = get_parameter(name);
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER && p.as_int() == t) continue;
    try {
      set_parameter(rclcpp::Parameter(name, static_cast<int64_t>(t)));
      changed += (changed.empty() ? "" : ", ") + name + " " + std::to_string(t) + " (" +
                 ProBoardInfo::target_source_name(b.target_source[id]) + ")";
    } catch (const std::exception &e) {
      RCLCPP_WARN(get_logger(), "%s not updated to %ld: %s", name.c_str(), t, e.what());
    }
  }
  updating_fw_params_ = false;
  if (!changed.empty()) {
    RCLCPP_INFO(get_logger(), "%s board (layout 0x%04lx, fw_profile %s): %s",
                pro_fw_layout_firmware(b.layout), b.layout & 0xFFFF,
                pro_fw_profile_name(b.fw_profile), changed.c_str());
  }
}

void RobotDriver::board_tick(ProProtocolObject *pro) {
  const ProBoardInfo b = pro->board_info();
  if (!b.mode_error.empty() && b.mode_error != board_mode_error_logged_) {
    RCLCPP_ERROR(get_logger(), "%s", b.mode_error.c_str());
  }
  board_mode_error_logged_ = b.mode_error;
  if (b.mode_source != board_mode_source_logged_) {
    board_mode_source_logged_ = b.mode_source;
    RCLCPP_INFO(get_logger(), "control mode %s: %s", pro_control_mode_name(b.mode_requested),
                b.mode_source.c_str());
  }
  if (!b.applicable) return;
  /* the board's own bounds replace the compiled table where they differ */
  if (b.bounds_from_board && !fw_ranges_from_board_) {
    fw_ranges_from_board_ = true;
    for (int id = 0; id < b.param_count; id++) {
      if (b.min[id] == fw_declared_min_[id] && b.max[id] == fw_declared_max_[id]) continue;
      const std::string name = pro_fw_param_ros_name(id);
      const long value = get_parameter(name).as_int();
      RCLCPP_WARN(get_logger(), "%s: board bounds [%ld, %ld] differ from the firmware "
                                "table [%ld, %ld]; using the board's", name.c_str(),
                  b.min[id], b.max[id], fw_declared_min_[id], fw_declared_max_[id]);
      declare_fw_param(id, std::max(b.min[id], std::min(b.max[id], value)), b.min[id],
                       b.max[id], true);
    }
  }
  if (b.ready && b.ready_count != board_ready_seen_) {
    board_ready_seen_ = b.ready_count;
    std::string extra;
    if (b.mode_active == PRO_FIRMWARE_CLOSED_LOOP) {
      char text[200];
      if (b.cl_matched) {
        std::snprintf(text, sizeof(text),
                      ", closed loop confirmed (reg 110 = 2), SP_SCALE %ld: %.2f bytes per "
                      "m/s, tracked speed = command, range +-%.2f m/s", b.value[11],
                      b.cl_bytes_per_mps, 125.0 / b.cl_bytes_per_mps);
      } else {
        std::snprintf(text, sizeof(text),
                      ", closed loop confirmed (reg 110 = 2), SP_SCALE %ld: tracked speed "
                      "= %.3f x command", b.value[11], b.value[11] / 2817.0);
      }
      extra = text;
    }
    if (b.speed_shift > 0) {
      extra += ", speed telemetry x" + std::to_string(1L << b.speed_shift) + " (reg 245 = " +
               std::to_string(b.speed_shift) + ")";
    }
    RCLCPP_INFO(get_logger(),
                "Rover Pro board ready: parameter layout 0x%04lx, param status 0x%04lx (%s), "
                "%lu writes ok, %lu failed, control mode %s%s", b.layout & 0xFFFF,
                b.param_status & 0xFFFF,
                ProBoardInfo::param_status_names(b.param_status).c_str(), b.writes_ok,
                b.writes_failed, pro_control_mode_name(b.mode_active), extra.c_str());
    if (b.param_status >= 0 && (b.param_status & ProBoardInfo::PS_MIGRATED) &&
        !param_migrated_logged_) {
      param_migrated_logged_ = true;
      if (b.layout == PRO_FW_PARAM_LAYOUT_0130) {
        RCLCPP_INFO(get_logger(), "the board converted a stored older parameter table to "
                                  "0x0130 (FW 20009, reg 104 MIGRATED); new ids hold their "
                                  "defaults until saved (a stored 0x012E table keeps its KP)");
      } else if (b.layout == PRO_FW_PARAM_LAYOUT_012E) {
        RCLCPP_INFO(get_logger(), "the board converted a stored 0x0117 or 0x0120 parameter "
                                  "table (FW 20004..20007) to 0x012E (reg 104 MIGRATED); ids "
                                  "32..45 hold their defaults and a stored KP 150 became 250 "
                                  "until saved");
      } else {
        RCLCPP_INFO(get_logger(), "the board converted a stored 0x0117 parameter table (FW "
                                  "20004..20006) to 0x0120 (reg 104 MIGRATED); ids 23..31 hold "
                                  "their defaults until saved");
      }
    }
    board_reason_logged_.clear();
    fw_reflect_pending_ = true;
  }
  if (b.ready && fw_reflect_pending_) {
    fw_reflect_pending_ = false;
    reflect_fw_targets(b);
  }
  if (!b.ready && b.phase != ProBoardInfo::PHASE_JOB && !b.reason.empty() &&
      b.reason != board_reason_logged_) {
    board_reason_logged_ = b.reason;
    if (board_was_ready_) {
      RCLCPP_ERROR(get_logger(), "Rover Pro board gate closed: %s", b.reason.c_str());
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 5000, "Rover Pro board: %s",
                           b.reason.c_str());
    }
  }
  board_was_ready_ = b.ready || b.phase == ProBoardInfo::PHASE_JOB;
  if (b.sync_error != board_sync_error_logged_) {
    board_sync_error_logged_ = b.sync_error;
    if (!b.sync_error.empty()) {
      RCLCPP_ERROR(get_logger(), "firmware parameters not as configured: %s",
                   b.sync_error.c_str());
    }
  }
}

/*
 * ~/controller_state (std_msgs/Float32MultiArray), 20 Hz, the same layout in
 * every control mode so one analyzer compares them (also in
 * layout.dim[0].label):
 *   0 control mode (0 open_loop, 1 host_closed_loop, 2 firmware_closed_loop)
 *   1 board drive mode, reg 110 (0 open, 1 to closed, 2 closed, 3 to open;
 *     -1 = no such register)
 *   2,3 setpoint left/right, ERPM (firmware: 116/118; host/open: commanded)
 *   4,5 measured left/right, ERPM (firmware: 120/122; host/open: regs 2/4)
 *   6,7 effort left/right, duty 0..1000 = 0..100 % (firmware: 124/126;
 *       host/open: 8 x (byte - 125))
 *   8,9 integral left/right, duty (firmware: 128/130; host: Ki x integrated
 *       error; open loop: 0)
 *   10..13 setpoint left/right, measured left/right, m/s (ERPM / 14085)
 *   14,15 loop faults live/sticky, regs 112/114 (-1 = none)
 *   16 longest firmware loop interval, ms (reg 134; -1 = none)
 *   17 firmware controller loop rate, Hz (from reg 132; 0 = none)
 *   18 age of the record's inputs, ms (-1 = none yet). While the link is down
 *      it keeps counting: from the last telemetry reply (firmware mode) or
 *      the last valid frame (host/open loop)
 *   19 valid: 1 = fields 2..13 are current, 0 = they are NaN
 *   FW 20007 (reg 100 bit 9 / bit 10; NaN without the bit, while the link is
 *   down, or while the board reports the value as not readable):
 *   20,21 fan chip temperature inputs 1/2, deg C (regs 217/219)
 *   22 fan duty, % (reg 215)
 *   23 fan floor, %: the duty the board holds the fan at or above (reg 221
 *      manual duty, or an active host / motion floor; 0 = chip automatic)
 *   24 battery-overcurrent trips since the board started (reg 225)
 *   25 battery-trip back-off state (reg 243 lo: 0 normal, 1 trip active,
 *      2 hold-off, 3 latched, 4 ramp-back)
 *   FW 20008-cl (reg 100 bit 13; NaN without it or while the link is down):
 *   26,27 edge intervals the speed estimate averaged in the last 10 ms
 *      sample, left/right (reg 247; 0 = no reading or est_edges 0; up to 6)
 *   28 fw_profile on a 0x012E board: 0 configured, 1 20007 (NaN otherwise)
 * On FW 20007 the firmware sends regs 116..122 as ERPM >> reg 245 (= 2);
 * fields 2..5 and 10..13 are always in ERPM / m/s.
 * Validity rule: fields 2..13 are only published as numbers while the link is
 * up (a checksummed reply within 250 ms) and the inputs are current
 * (firmware: oldest of regs 116..130 within 3 of its poll periods; host/open:
 * control loop record within 3 x 30 ms). Otherwise they are NaN and field 19
 * is 0. While the link is down 14..17 are NaN too; 0, 1 and 18 always keep
 * their meaning.
 */
void RobotDriver::publish_controller_state() {
  ProProtocolObject *pro = pro_robot();
  if (!pro || !controller_state_publisher_) return;
  if (!pro->firmware_info().motion_allowed) return;
  const ProControllerState c = pro->controller_state();
  const ProBoardInfo b = pro->board_info();
  const bool tel = b.applicable && b.caps2 > 0 && (b.caps2 & ProBoardInfo::CAP2_LOOP_TELEMETRY);
  std_msgs::msg::Float32MultiArray msg;
  std_msgs::msg::MultiArrayDimension dim;
  dim.label =
      "control_mode,drive_mode,setpoint_l_erpm,setpoint_r_erpm,measured_l_erpm,"
      "measured_r_erpm,effort_l_duty,effort_r_duty,integral_l_duty,integral_r_duty,"
      "setpoint_l_mps,setpoint_r_mps,measured_l_mps,measured_r_mps,faults_live,"
      "faults_sticky,max_loop_ms,loop_hz,age_ms,valid,temp_1_c,temp_2_c,fan_duty_pct,"
      "fan_floor_pct,battery_oc_trips,battery_oc_state,est_intervals_l,est_intervals_r,"
      "fw_profile";
  dim.size = 29;
  dim.stride = 29;
  msg.layout.dim.push_back(dim);
  auto f = [](double v) { return static_cast<float>(v); };
  /* with the link down the board's loop figures (14..17) are as stale as
   * 2..13; only the mode ids and the age stay */
  const float nan = std::numeric_limits<float>::quiet_NaN();
  auto live = [&](double v) { return c.link_up ? f(v) : nan; };
  msg.data = {f(static_cast<int>(c.mode)),
              f(tel ? b.drive_mode : -1),
              f(c.setpoint[0]), f(c.setpoint[1]),
              f(c.measured[0]), f(c.measured[1]),
              f(c.effort[0]), f(c.effort[1]),
              f(c.integral[0]), f(c.integral[1]),
              f(c.setpoint[0] / PRO_ERPM_PER_MPS), f(c.setpoint[1] / PRO_ERPM_PER_MPS),
              f(c.measured[0] / PRO_ERPM_PER_MPS), f(c.measured[1] / PRO_ERPM_PER_MPS),
              live(tel ? b.faults_live : -1), live(tel ? b.faults_sticky : -1),
              live(tel && b.max_loop_ticks >= 0 ? b.max_loop_ticks * PRO_LOOP_TICK_MS : -1),
              live(tel ? b.loop_hz : 0),
              f(c.age_ms),
              f(c.valid ? 1 : 0)};
  /* FW 20007 fan chip and battery-trip state */
  const bool fan = c.link_up && b.applicable && b.caps2 > 0 &&
                   (b.caps2 & ProBoardInfo::CAP2_I2C2_FAN);
  const bool oc = c.link_up && b.applicable && b.caps2 > 0 &&
                  (b.caps2 & ProBoardInfo::CAP2_BAT_OC_LOG);
  for (int i = 0; i < 2; i++) {
    msg.data.push_back(fan && ProThermalMonitor::temp_valid(b, i) ? f(b.temp[i]) : nan);
  }
  msg.data.push_back(fan && ProThermalMonitor::duty_valid(b)
                         ? f(100.0 * b.fan_duty / ProBoardInfo::FAN_DUTY_FULL) : nan);
  msg.data.push_back(fan && b.fan_status >= 0
                         ? f(100.0 * ProThermalMonitor::commanded_duty(b) /
                             ProBoardInfo::FAN_DUTY_FULL)
                         : nan);
  msg.data.push_back(oc && b.oc_trips >= 0 ? f(b.oc_trips) : nan);
  msg.data.push_back(oc && b.oc_backoff >= 0 ? f(b.oc_backoff & 0xFF) : nan);
  /* FW 20008-cl: intervals the speed estimate averaged, and the profile */
  const bool clp = c.link_up && b.applicable && b.caps2 > 0 &&
                   (b.caps2 & ProBoardInfo::CAP2_CL_PRECISION);
  const bool est = clp && b.est_used >= 0 && b.est_used != 0x8000;
  msg.data.push_back(est ? f(b.est_used & 0xFF) : nan);
  msg.data.push_back(est ? f((b.est_used >> 8) & 0xFF) : nan);
  msg.data.push_back(clp && pro_fw_layout_has_cl(b.layout)
                         ? f(static_cast<int>(b.fw_profile)) : nan);
  controller_state_publisher_->publish(msg);
}

void RobotDriver::publish_controller_diagnostics() {
  ProProtocolObject *pro = pro_robot();
  if (!pro || !diagnostics_publisher_ || !diagnostics_legacy_) return;
  const ProBoardInfo b = pro->board_info();
  if (!b.applicable) return;
  using diagnostic_msgs::msg::DiagnosticStatus;
  DiagnosticStatus status;
  status.name = "roverrobotics_driver: firmware controller";
  status.hardware_id = serial_number_.empty() ? robot_type_ : serial_number_;
  unsigned char level = DiagnosticStatus::OK;
  std::vector<std::string> problems;
  auto raise = [&](unsigned char l, const std::string &what) {
    level = std::max(level, l);
    problems.push_back(what);
  };
  auto num = [](long v) { return v < 0 ? std::string("") : std::to_string(v); };
  const long ps = b.param_status;
  const long live = b.faults_live;
  const bool tel = b.caps2 > 0 && (b.caps2 & ProBoardInfo::CAP2_LOOP_TELEMETRY);
  if (!b.ready) {
    raise(b.phase == ProBoardInfo::PHASE_JOB ? DiagnosticStatus::WARN : DiagnosticStatus::ERROR,
          "not ready (" + std::string(ProBoardInfo::phase_name(b.phase)) + "): " + b.reason);
  }
  if (!b.mode_error.empty()) raise(DiagnosticStatus::ERROR, b.mode_error);
  if (!b.layout_error.empty()) raise(DiagnosticStatus::ERROR, b.layout_error);
  if (!b.sync_error.empty()) raise(DiagnosticStatus::ERROR, "parameters: " + b.sync_error);
  if (ps >= 0 && ps != 0x8000) {
    const long fallback = ProBoardInfo::PS_CRC_FAIL | ProBoardInfo::PS_LAYOUT_FAIL |
                          ProBoardInfo::PS_RANGE_FAIL | ProBoardInfo::PS_EE_FAIL |
                          ProBoardInfo::PS_GUARD;
    if (ps & fallback) {
      raise(DiagnosticStatus::ERROR,
            "parameter table fell back to defaults (" +
                ProBoardInfo::param_status_names(ps & fallback) + ")");
    }
    if (ps & ProBoardInfo::PS_SAVE_FAIL) raise(DiagnosticStatus::WARN, "last save failed");
  }
  if (tel && live >= 0 && live != 0x8000) {
    if (live & ProBoardInfo::LF_PARAM_FALLBACK) {
      raise(DiagnosticStatus::ERROR, "loop fault PARAM_FALLBACK (bit 11)");
    }
    const long warn_bits = ProBoardInfo::LF_TACH_L | ProBoardInfo::LF_TACH_R |
                           ProBoardInfo::LF_ILIM_L | ProBoardInfo::LF_ILIM_R |
                           ProBoardInfo::LF_LOOP_SLOW;
    if (live & warn_bits) {
      raise(DiagnosticStatus::WARN,
            "loop faults " + ProBoardInfo::loop_fault_names(live & warn_bits));
    }
  }
  if (b.abnormal_resets > 0 && b.abnormal_resets != 0x8000) {
    raise(DiagnosticStatus::WARN, "board had " + std::to_string(b.abnormal_resets) +
                                      " watchdog/trap resets since power-up (reg 150)");
  }
  if (b.ready && b.speed_shift < 0) {
    raise(DiagnosticStatus::WARN, "speed telemetry scale unknown (reg 245 not read or not "
                                  "0..4): regs 116..122 not shown");
  }
  /* 20007: a 0x0117 table converted at boot is information, not a fault */
  const bool migrated = ps >= 0 && ps != 0x8000 && (ps & ProBoardInfo::PS_MIGRATED);
  status.level = level;
  if (problems.empty()) {
    status.message = std::string("ready, ") + pro_control_mode_name(b.mode_active);
    if (migrated && b.layout == PRO_FW_PARAM_LAYOUT_0130) {
      status.message += "; settings migrated from an older table (new ids at their defaults; "
                        "~/save_firmware_params stores layout 0x0130)";
    } else if (migrated && b.layout == PRO_FW_PARAM_LAYOUT_012E) {
      status.message += "; settings migrated from a FW 20004..20007 table (ids 32..45 at "
                        "their defaults, a stored KP 150 as 250; ~/save_firmware_params "
                        "stores layout 0x012E)";
    } else if (migrated) {
      status.message += "; settings migrated from a FW 20004..20006 table (ids 23..31 at "
                        "their defaults; ~/save_firmware_params stores layout 0x0120)";
    }
    if (pro_fw_layout_has_cl(b.layout) && b.fw_profile == PRO_FW_PROFILE_20007) {
      status.message += "; fw_profile 20007: the 20008-cl / 20009 features are off";
    }
  } else {
    for (const auto &p : problems) {
      status.message += (status.message.empty() ? "" : "; ") + p;
    }
  }
  auto &v = status.values;
  v.push_back(kv("board_phase", ProBoardInfo::phase_name(b.phase)));
  v.push_back(kv("board_ready", b.ready ? "true" : "false"));
  v.push_back(kv("board_reason", b.reason));
  v.push_back(kv("ready_count", std::to_string(b.ready_count)));
  v.push_back(kv("capabilities2", hex_or_empty(b.caps2, 4)));
  v.push_back(kv("param_layout", hex_or_empty(b.layout, 4)));
  v.push_back(kv("param_count", b.param_count > 0 ? std::to_string(b.param_count) : ""));
  v.push_back(kv("param_status", hex_or_empty(ps, 4)));
  v.push_back(kv("param_status_bits", ProBoardInfo::param_status_names(ps)));
  static const char *const ps_keys[] = {
      "param_loaded", "param_no_table", "param_crc_fail", "param_layout_fail",
      "param_range_fail", "param_dirty", "param_save_fail", "param_dee_fail",
      "param_guard", "param_migrated"};
  for (int bit = 0; bit < 10; bit++) {
    v.push_back(kv(ps_keys[bit], ps < 0 ? "" : ((ps >> bit) & 1) ? "true" : "false"));
  }
  v.push_back(kv("control_mode", pro_control_mode_name(b.mode_requested)));
  v.push_back(kv("control_mode_active", pro_control_mode_name(b.mode_active)));
  v.push_back(kv("control_mode_source", b.mode_source));
  v.push_back(kv("closed_loop_confirmed", b.closed_loop_confirmed ? "true" : "false"));
  v.push_back(kv("drive_mode", num(b.drive_mode)));
  v.push_back(kv("reg50_closed_loop_request", num(b.reg50)));
  v.push_back(kv("loop_faults_live", hex_or_empty(live, 4)));
  v.push_back(kv("loop_faults_live_bits", ProBoardInfo::loop_fault_names(live)));
  v.push_back(kv("loop_faults_sticky", hex_or_empty(b.faults_sticky, 4)));
  v.push_back(kv("loop_faults_sticky_bits", ProBoardInfo::loop_fault_names(b.faults_sticky)));
  const char *side[2] = {"left", "right"};
  /* last received values are not shown once stale or with the link down */
  auto tel_value = [&b](long x) { return b.telemetry_valid ? std::to_string(x) : std::string(""); };
  for (int i = 0; i < 2; i++) {
    const std::string s(side[i]);
    v.push_back(kv("setpoint_" + s + "_erpm", tel_value(b.setpoint[i])));
    v.push_back(kv("measured_" + s + "_erpm", tel_value(b.measured[i])));
    v.push_back(kv("effort_" + s + "_duty", tel_value(b.effort[i])));
    v.push_back(kv("integral_" + s + "_duty", tel_value(b.integral[i])));
  }
  v.push_back(kv("telemetry_valid", b.telemetry_valid ? "true" : "false"));
  v.push_back(kv("speed_shift", b.speed_shift < 0 ? "unknown" : std::to_string(b.speed_shift)));
  /* 20008-cl (reg 100 bit 13): estimator and the configuration in use */
  const bool clp = b.caps2 > 0 && (b.caps2 & ProBoardInfo::CAP2_CL_PRECISION);
  v.push_back(kv("cl_precision", b.caps2 < 0 ? "" : clp ? "true" : "false"));
  v.push_back(kv("firmware_param_family", pro_fw_layout_firmware(b.layout)));
  v.push_back(kv("fw_profile", pro_fw_layout_has_cl(b.layout)
                                   ? pro_fw_profile_name(b.fw_profile) : "configured"));
  for (int i = 0; i < 2; i++) {
    const bool est = clp && b.link_up && b.est_used >= 0 && b.est_used != 0x8000;
    v.push_back(kv(std::string("est_intervals_") + side[i],
                   est ? std::to_string((b.est_used >> (8 * i)) & 0xFF) : ""));
    /* FW 20009 3d: readings held by the speed plausibility check since boot (wraps at 32) */
    if (b.est_rejects[i] >= 0)
      v.push_back(kv(std::string("speed_plausibility_rejects_") + side[i], std::to_string(b.est_rejects[i])));
  }
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.2f", b.max_loop_ticks * PRO_LOOP_TICK_MS);
  v.push_back(kv("max_loop_interval_ms", b.max_loop_ticks < 0 ? "" : buf));
  std::snprintf(buf, sizeof(buf), "%.1f", b.loop_hz);
  v.push_back(kv("loop_hz", buf));
  v.push_back(kv("loop_count", num(b.loop_count)));
  v.push_back(kv("telemetry_age_ms", std::to_string(b.telemetry_age_ms)));
  v.push_back(kv("boot_stage", hex_or_empty(b.boot_stage, 4)));
  v.push_back(kv("flipper_offset", b.flipper_offset == 0x8000 ? "never calibrated"
                                                               : num(b.flipper_offset)));
  v.push_back(kv("flipper_offset_target", b.flipper_offset_target < 0
                                              ? "leave" : std::to_string(b.flipper_offset_target)));
  v.push_back(kv("layout_error", b.layout_error));
  v.push_back(kv("allow_firmware_protection_params",
                 allow_firmware_protection_params_ ? "true" : "false"));
  v.push_back(kv("boot_rcon", hex_or_empty(b.boot_rcon, 4)));
  v.push_back(kv("abnormal_resets", num(b.abnormal_resets)));
  v.push_back(kv("last_trap", hex_or_empty(b.last_trap, 4)));
  v.push_back(kv("param_write_count", num(b.write_count)));
  v.push_back(kv("param_last_write",
                 b.last_write < 0 ? ""
                                  : "id " + std::to_string((b.last_write >> 8) & 0xFF) + " " +
                                        ProBoardInfo::write_result_name(b.last_write & 0xFF)));
  v.push_back(kv("save_status", b.save_status < 0 ? ""
                                                  : "count " + std::to_string(b.save_status >> 8) +
                                                        " result " +
                                                        std::to_string(b.save_status & 0xFF)));
  v.push_back(kv("writes_ok", std::to_string(b.writes_ok)));
  v.push_back(kv("writes_failed", std::to_string(b.writes_failed)));
  v.push_back(kv("allow_firmware_param_save", allow_firmware_param_save_ ? "true" : "false"));
  v.push_back(kv("bounds_source", b.bounds_from_board ? "board (regs 140..146)" : "firmware table"));
  v.push_back(kv("sync_error", b.sync_error));
  v.push_back(kv("mode_error", b.mode_error));
  if (b.value[11] > 0) {
    /* tracked speed / commanded speed in firmware_closed_loop */
    std::snprintf(buf, sizeof(buf), "%.4f",
                  b.cl_matched ? 1.0 : b.value[11] / 2817.0);
    v.push_back(kv("closed_loop_speed_scale", buf));
  }
  std::snprintf(buf, sizeof(buf), "%.2f", b.cl_bytes_per_mps);
  v.push_back(kv("closed_loop_bytes_per_mps", buf));
  /* the parameters of the board's layout (0x0117 before it is known) */
  const int shown = b.param_count > 0 ? b.param_count : PRO_FW_PARAM_COUNT_0117;
  for (int id = 0; id < shown; id++) {
    char text[160];
    const int src = b.target_source[id];
    std::snprintf(text, sizeof(text), "%s [%ld..%ld] default %ld target %s%s%s",
                  num(b.value[id]).c_str(), b.min[id], b.max[id], b.def[id],
                  b.target[id] >= 0 ? std::to_string(b.target[id]).c_str()
                  : PRO_FW_PARAMS[id].protection ? "board value (protection params not allowed)"
                                                 : "-",
                  b.target[id] >= 0 && src != ProBoardInfo::TARGET_BASE ? " from " : "",
                  b.target[id] >= 0 && src != ProBoardInfo::TARGET_BASE
                      ? ProBoardInfo::target_source_name(src) : "");
    v.push_back(kv(pro_fw_param_ros_name(id), text));
  }
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = get_clock()->now();
  array.status.push_back(status);
  publish_board_20007_diagnostics(b, array);
  diagnostics_publisher_->publish(array);
}

/*
 * FW 20007 statuses, 1 Hz, each only when reg 100 says the registers exist:
 *  "roverrobotics_driver: thermal" (bit 9): fan chip temperatures and fan duty;
 *  "roverrobotics_driver: battery protection" (bit 10): battery-overcurrent
 *    trips, last-trip context, peaks, back-off and latch;
 *  "roverrobotics_driver: i2c2" (bit 9): I2C2 job counters.
 * Levels come from the monitors in pro_monitors.hpp. The raw battery-side
 * currents are ADC counts (about 34 per A by the firmware's comment).
 */
void RobotDriver::publish_board_20007_diagnostics(const ProBoardInfo &b,
                                                  diagnostic_msgs::msg::DiagnosticArray &array) {
  using diagnostic_msgs::msg::DiagnosticStatus;
  const double now = steady_clock_.now().seconds();
  const std::string hw = serial_number_.empty() ? robot_type_ : serial_number_;
  auto num = [](long x) { return x < 0 ? std::string("") : std::to_string(x); };
  auto fixed = [](double x, const char *format) {
    char text[32];
    std::snprintf(text, sizeof(text), format, x);
    return std::string(text);
  };
  auto finish = [&](DiagnosticStatus &st, const ProDiagReport &r, const std::string &ok) {
    st.hardware_id = hw;
    st.level = static_cast<unsigned char>(r.level);
    st.message = r.problems.empty() ? ok : r.message();
    array.status.push_back(st);
  };
  if (pro_cap2(b, ProBoardInfo::CAP2_I2C2_FAN)) {
    const ProDiagReport r = thermal_monitor_.update(now, b);
    DiagnosticStatus st;
    st.name = "roverrobotics_driver: thermal";
    auto &v = st.values;
    const ProThermalConfig &c = thermal_monitor_.config();
    for (int i = 0; i < 2; i++) {
      const std::string key = "temperature_" + std::to_string(i + 1) + "_c";
      v.push_back(kv(key, b.temp[i] < 0 ? ""
                          : ProThermalMonitor::temp_valid(b, i) ? std::to_string(b.temp[i])
                                                                : "not readable"));
    }
    v.push_back(kv("temperature_unit_note", "raw chip byte, 1 deg C per LSB (unverified)"));
    v.push_back(kv("fan_duty_pct", ProThermalMonitor::duty_valid(b)
                                       ? fixed(100.0 * b.fan_duty / ProBoardInfo::FAN_DUTY_FULL, "%.0f")
                                       : (b.fan_duty < 0 ? "" : "not readable")));
    v.push_back(kv("fan_duty_raw", num(b.fan_duty)));
    v.push_back(kv("fan_floor_pct",
                   b.fan_status < 0 ? ""
                   : fixed(100.0 * ProThermalMonitor::commanded_duty(b) / ProBoardInfo::FAN_DUTY_FULL,
                           "%.0f")));
    v.push_back(kv("fan_status", hex_or_empty(b.fan_status, 4)));
    const long fs = b.fan_status;
    v.push_back(kv("fan_mode", fs < 0 ? "" : (fs & ProBoardInfo::FAN_MANUAL) ? "manual"
                                         : (fs & ProBoardInfo::FAN_AUTO) ? "automatic" : "unknown"));
    v.push_back(kv("fan_host_floor_active",
                   fs < 0 ? "" : (fs & ProBoardInfo::FAN_HOST_FLOOR) ? "true" : "false"));
    v.push_back(kv("fan_motion_floor_active",
                   fs < 0 ? "" : (fs & ProBoardInfo::FAN_MOTION_FLOOR) ? "true" : "false"));
    v.push_back(kv("fan_host_cmd_reg48", num(b.fan_host_floor)));
    v.push_back(kv("fan_below_floor_s", fixed(thermal_monitor_.fan_low_s(), "%.1f")));
    v.push_back(kv("thermal_warn_c", fixed(c.warn_c, "%.1f")));
    v.push_back(kv("thermal_error_c", fixed(c.error_c, "%.1f")));
    finish(st, r, "ok");
  }
  if (pro_cap2(b, ProBoardInfo::CAP2_BAT_OC_LOG)) {
    const ProDiagReport r = battery_trip_monitor_.update(now, b);
    DiagnosticStatus st;
    st.name = "roverrobotics_driver: battery protection";
    auto &v = st.values;
    const long state = b.oc_backoff >= 0 ? (b.oc_backoff & 0xFF) : -1;
    v.push_back(kv("latched", ProBatteryTripMonitor::latched(b) ? "true" : "false"));
    v.push_back(kv("backoff_state", state < 0 ? "" : ProBoardInfo::oc_state_name(state)));
    v.push_back(kv("trips_in_window", b.oc_backoff < 0 ? "" : std::to_string((b.oc_backoff >> 8) & 0xFF)));
    v.push_back(kv("trips_since_board_start", num(b.oc_trips)));
    v.push_back(kv("trips_seen_by_driver", std::to_string(battery_trip_monitor_.new_trips())));
    v.push_back(kv("time_since_last_trip_s", b.oc_since_s < 0 ? "" : fixed(b.oc_since_s, "%.1f")));
    const bool ctx = b.oc_context_valid;
    v.push_back(kv("last_trip_drive_mode", ctx && b.oc_last >= 0 ? std::to_string(b.oc_last & 0xFF) : ""));
    v.push_back(kv("last_trip_side_a", ctx && b.oc_last >= 0 ? ((b.oc_last & 0x100) ? "true" : "false") : ""));
    v.push_back(kv("last_trip_side_b", ctx && b.oc_last >= 0 ? ((b.oc_last & 0x200) ? "true" : "false") : ""));
    v.push_back(kv("last_trip_loop_count", ctx ? num(b.oc_loop) : ""));
    v.push_back(kv("last_trip_current_a_raw", ctx ? num(b.oc_current[0]) : ""));
    v.push_back(kv("last_trip_current_b_raw", ctx ? num(b.oc_current[1]) : ""));
    v.push_back(kv("last_trip_effort_l_duty", ctx ? std::to_string(b.oc_effort[0]) : ""));
    v.push_back(kv("last_trip_effort_r_duty", ctx ? std::to_string(b.oc_effort[1]) : ""));
    v.push_back(kv("peak_current_a_raw", num(b.oc_peak[0])));
    v.push_back(kv("peak_current_b_raw", num(b.oc_peak[1])));
    v.push_back(kv("peak_current_a_max_raw", num(b.oc_peak_max[0])));
    v.push_back(kv("peak_current_b_max_raw", num(b.oc_peak_max[1])));
    v.push_back(kv("current_unit_note", "battery-side ADC counts, about 34 per A (firmware comment)"));
    v.push_back(kv("bat_oc_trip", num(b.value[18])));
    // agrees with the counts above (it said "no trip" with 4 trips counted)
    finish(st, r, battery_trip_monitor_.ok_message(b));
  }
  if (pro_cap2(b, ProBoardInfo::CAP2_I2C2_FAN)) {
    const ProDiagReport r = i2c2_monitor_.update(now, b);
    DiagnosticStatus st;
    st.name = "roverrobotics_driver: i2c2";
    auto &v = st.values;
    v.push_back(kv("status", hex_or_empty(b.i2c2_status, 4)));
    v.push_back(kv("transactions", num(b.i2c2_transactions)));
    static const char *const keys[ProBoardInfo::I2C2_JOBS] = {"temp1", "temp2", "fan_duty",
                                                              "battery_a", "fan_ctrl"};
    for (int j = 0; j < ProBoardInfo::I2C2_JOBS; j++) {
      const std::string k = keys[j];
      v.push_back(kv(k + "_timeouts", num(ProI2c2Monitor::timeouts(b.i2c2_job[j]))));
      v.push_back(kv(k + "_errors", num(ProI2c2Monitor::errors(b.i2c2_job[j]))));
    }
    v.push_back(kv("bus_stuck", i2c2_monitor_.stuck() ? "true" : "false"));
    v.push_back(kv("tx_frozen_s", fixed(i2c2_monitor_.frozen_s(), "%.1f")));
    v.push_back(kv("action", i2c2_monitor_.stuck() ? ProI2c2Monitor::STUCK_ACTION : ""));
    finish(st, r, "ok");
    if (i2c2_monitor_.stuck()) {
      array.status.back().message += std::string(" -> ") + ProI2c2Monitor::STUCK_ACTION;
    }
  }
}

/* ---- Rover Pro split /diagnostics (see pro_diagnostics.hpp) ---- */

void RobotDriver::setup_pro_diagnostics() {
  diagnostics_legacy_ = declare_parameter("diagnostics_legacy", true);
  const double hz = declare_number_("diagnostics_pro_hz", 2.0);
  ProDiagConfig c;
  c.bad_frames_warn_per_s = declare_number_("diag_bad_frames_warn_per_s", c.bad_frames_warn_per_s);
  c.poll_min_ratio = declare_number_("diag_poll_min_ratio", c.poll_min_ratio);
  c.poll_window_s = declare_number_("diag_poll_window_s", c.poll_window_s);
  c.saturation_warn_s = declare_number_("diag_saturation_warn_s", c.saturation_warn_s);
  c.flipper_stall_s = declare_number_("diag_flipper_stall_s", c.flipper_stall_s);
  c.flipper_stall_min_cmd = declare_number_("diag_flipper_stall_min_cmd", c.flipper_stall_min_cmd);
  c.flipper_stall_min_deg = declare_number_("diag_flipper_stall_min_deg", c.flipper_stall_min_deg);
  c.flipper_pot_disagree_deg =
      declare_number_("diag_flipper_pot_disagree_deg", c.flipper_pot_disagree_deg);
  c.clock_jump_s = declare_number_("diag_clock_jump_s", c.clock_jump_s);
  c.clock_jump_hold_s = declare_number_("diag_clock_jump_hold_s", c.clock_jump_hold_s);
  c.fw9_diro_warn_hz = declare_number_("diag_fw9_diro_warn_hz", c.fw9_diro_warn_hz);
  c.fw9_i2c2_clears_warn_per_min =
      declare_number_("diag_fw9_i2c2_clears_warn_per_min", c.fw9_i2c2_clears_warn_per_min);
  c.pad_battery_warn_pct = static_cast<int>(
      declare_number_("teleop_pad_battery_warn_pct", c.pad_battery_warn_pct));
  for (const auto &line : c.validate()) RCLCPP_WARN(get_logger(), "%s", line.c_str());
  pro_diag_.set_config(c);
  pro_diag_.set_thermal_config(thermal_monitor_.config());
  pro_teleop_.joy_topic = declare_parameter("teleop_joy_topic", std::string("/joy"));
  pro_diag_port_check_s_ = declare_number_("diag_port_check_s", pro_diag_port_check_s_);
  const double rate = std::isfinite(hz) && hz > 0.1 && hz <= 20.0 ? hz : 2.0;
  pro_diag_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate),
                                      [this]() { publish_pro_diagnostics(); });
  RCLCPP_INFO(get_logger(), "/diagnostics: rover_pro: link .. polling at %.1f Hz%s", rate,
              diagnostics_legacy_ ? ", plus the legacy roverrobotics_driver: * statuses" : "");
}

void RobotDriver::publish_pro_diagnostics() {
  ProProtocolObject *pro = pro_robot();
  if (!pro || !diagnostics_publisher_) return;
  ProDiagInput in;
  in.now_s = steady_clock_.now().seconds();
  in.wall_s = std::chrono::duration<double>(
                  std::chrono::system_clock::now().time_since_epoch()).count();
  in.device = device_port_;
  in.device_exists = access(device_port_.c_str(), F_OK) == 0;
  in.port_open = pro->port_open();
  in.port_losses = pro->port_losses();
  in.tx_dropped = pro->tx_dropped_frames();
  in.tx_write_errors = pro->tx_write_errors();
  /* row 34: a /proc scan every few seconds, not on every publish */
  if (pro_diag_port_check_s_ > 0 && in.now_s - pro_diag_port_checked_s_ >= pro_diag_port_check_s_) {
    pro_diag_port_checked_s_ = in.now_s;
    pro_port_users_ = pro_port_users(device_port_, static_cast<long>(getpid()));
    pro_port_users_checked_ = true;
    for (const auto &u : pro_port_users_) {
      RCLCPP_ERROR_THROTTLE(get_logger(), steady_clock_, 30000,
                            "%s is also open in pid %ld (%s): stop the other program",
                            device_port_.c_str(), u.pid, u.comm.c_str());
    }
  }
  in.port_users = pro_port_users_;
  in.port_users_checked = pro_port_users_checked_;
  in.data = robot_->status_request();
  in.battery_calibration = battery_calibration_;
  in.connected = robot_->is_connected() && !pro_link_down_;
  in.first_data_seen = first_data_seen_ || (in.data.link_age_ms >= 0);
  in.since_start_s = (steady_clock_.now() - node_start_time_).seconds();
  in.boot_grace_s = boot_grace_sec_;
  in.fw = pro->firmware_info();
  in.board = pro->board_info();
  in.estop = estop_state_;
  in.awaiting_release = holds_.estop_hold();
  in.awaiting_zero_after_recovery = holds_.awaiting_zero();
  in.stall_hold = holds_.stall_hold();
  in.stall_stop = stall_stop_;
  in.halted = halted_;
  in.cmd_age_s = steady_clock_.now().seconds() - holds_.last_activity();
  in.cmd_timeout_s = cmd_vel_timeout_sec_;
  in.open_loop_ff = open_loop_ff_;
  in.nav2_publishers = nav2_publishers_;
  in.tracking_active = tracking_monitor_.active();
  in.side[0] = tracking_monitor_.side(0);
  in.side[1] = tracking_monitor_.side(1);
  in.flipper_cmd = target_flipper_;
  in.odom_stale_rpm_skips = odom_stale_rpm_skips_;
  in.odom_stale_rpm_run = odom_stale_rpm_run_;
  in.odom_published = odom_published_;
  in.odom_target_hz = odometry_frequency_;
  in.poll = pro->poll_stats();
  in.frame_hz_target = pro->poll_frame_hz();
  /* row 31: sysfs and the graph, once a second is plenty */
  if (in.now_s - pro_diag_teleop_checked_s_ >= 1.0) {
    pro_diag_teleop_checked_s_ = in.now_s;
    pro_read_pad(pro_teleop_);
    try {
      pro_teleop_.joy_publishers = static_cast<int>(count_publishers(pro_teleop_.joy_topic));
    } catch (const std::exception &) {
      pro_teleop_.joy_publishers = 0;
    }
    pro_teleop_.checked = true;
  }
  in.teleop = pro_teleop_;

  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = get_clock()->now();
  const std::string hw = serial_number_.empty() ? robot_type_ : serial_number_;
  for (const auto &e : pro_diag_.update(in)) {
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = e.name;
    st.hardware_id = hw;
    st.level = static_cast<unsigned char>(e.level);
    st.message = e.message;
    for (const auto &pair : e.values) st.values.push_back(kv(pair.first, pair.second));
    array.status.push_back(st);
  }
  diagnostics_publisher_->publish(array);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  // one callback group runs one callback at a time anyway; Jazzy's MultiThreadedExecutor can drop it for good (ros2/rclcpp#3240)
  rclcpp::executors::SingleThreadedExecutor executor;

  auto rover_node = std::make_shared<RobotDriver>();
  executor.add_node(rover_node);

  executor.spin();
  return 0;
}
