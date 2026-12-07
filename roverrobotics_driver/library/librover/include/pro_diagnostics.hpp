#pragma once
/*
 * Rover Pro /diagnostics, split into one status per subsystem:
 *
 *   rover_pro: link        serial port, replies, bad frames, other programs on the port
 *   rover_pro: board       readiness gate, resets, system clock jumps
 *   rover_pro: firmware    identity, settings table, YAML sync
 *   rover_pro: controller  control mode, open loop, Nav2 guard, loop faults
 *   rover_pro: drive_left / drive_right
 *                          tracking, stall, saturation, tach, current limit
 *   rover_pro: flipper     angle validity, pots, stall, calibration
 *   rover_pro: battery     overcurrent trips, low voltage, pack SMBus
 *   rover_pro: thermal     fan chip temperatures, fan, sensors
 *   rover_pro: safety      soft e-stop, release gate, command timeout
 *   rover_pro: teleop      pad connected, pad battery
 *   rover_pro: odometry    paused / stale RPM, publish rate
 *   rover_pro: polling     per-group register rates against their targets
 *
 * Every status always carries its key values, so a bag shows the trend
 * before a fault, plus "action": what to check first for the worst problem.
 *
 * No ROS and no I/O in ProDiagnostics: the driver fills a ProDiagInput and
 * converts the entries to diagnostic_msgs, so every row can be unit-tested
 * by injecting the fault. pro_port_users() and pro_read_pad() read /proc and
 * /sys (with a configurable root, for tests).
 */
#include <dirent.h>
#include <limits.h>
#include <stdlib.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <iterator>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "pro_monitors.hpp"
#include "protocol_pro.hpp"
#include "status_data.hpp"

namespace RoverRobotics {

constexpr const char *PRO_DIAG_PREFIX = "rover_pro: ";

/* one problem of a status: level, what happened, what to do */
struct ProDiagItem {
  int level = PRO_DIAG_OK;
  std::string text;
  std::string action;
};

/* one DiagnosticStatus, without ROS types */
struct ProDiagEntry {
  std::string name;  // full name, "rover_pro: link"
  int level = PRO_DIAG_OK;
  std::string message;
  std::vector<std::pair<std::string, std::string>> values;
  std::vector<ProDiagItem> items;

  void raise(int l, const std::string &text, const std::string &action = "") {
    items.push_back({l, text, action});
  }
  void add(const std::string &key, const std::string &value) { values.push_back({key, value}); }
  const std::string *value(const std::string &key) const {
    for (const auto &kv : values) {
      if (kv.first == key) return &kv.second;
    }
    return nullptr;
  }
  bool has(int l, const std::string &fragment) const {
    for (const auto &i : items) {
      if (i.level == l && i.text.find(fragment) != std::string::npos) return true;
    }
    return false;
  }
  /* level = worst item; message = items worst first, or ok_message; the
   * "action" key = the actions of the worst items (always present) */
  void finish(const std::string &ok_message) {
    level = PRO_DIAG_OK;
    for (const auto &i : items) level = std::max(level, i.level);
    message.clear();
    std::string action;
    for (int l = PRO_DIAG_STALE; l >= PRO_DIAG_OK; l--) {
      for (const auto &i : items) {
        if (i.level != l) continue;
        message += (message.empty() ? "" : "; ") + i.text;
        if (l == level && !i.action.empty() && action.find(i.action) == std::string::npos) {
          action += (action.empty() ? "" : "; ") + i.action;
        }
      }
    }
    if (message.empty()) message = ok_message;
    else if (level == PRO_DIAG_OK && !ok_message.empty()) message = ok_message + "; " + message;
    values.insert(values.begin(), {"action", action});
  }
};

/* ---- small helpers ---- */

inline std::string pro_fmt(const char *format, double x) {
  char text[48];
  std::snprintf(text, sizeof(text), format, x);
  return text;
}
inline std::string pro_num(long v) { return v < 0 ? std::string("") : std::to_string(v); }
inline std::string pro_hex(long value, int digits) {
  if (value < 0) return "";
  char buf[24];
  std::snprintf(buf, sizeof(buf), "0x%0*lx", digits, value);
  return buf;
}
inline std::string pro_bool(bool b) { return b ? "true" : "false"; }

/* a counter turned into a rate over a sliding window */
class ProRateMeter {
 public:
  explicit ProRateMeter(double window_s = 5.0) : window_s_(window_s) {}
  void add(double t_s, double count) {
    if (!samples_.empty() && (count < samples_.back().second || t_s < samples_.back().first)) {
      samples_.clear();  // counter reset or time went back
    }
    samples_.push_back({t_s, count});
    while (samples_.size() > 2 && t_s - samples_[1].first >= window_s_) samples_.pop_front();
  }
  /* -1 until the window holds at least min_span_s */
  double rate(double min_span_s = 1.0) const {
    if (samples_.size() < 2) return -1.0;
    const double dt = samples_.back().first - samples_.front().first;
    if (dt < min_span_s) return -1.0;
    return (samples_.back().second - samples_.front().second) / dt;
  }
  double span() const {
    return samples_.size() < 2 ? 0.0 : samples_.back().first - samples_.front().first;
  }
  void reset() { samples_.clear(); }

 private:
  double window_s_;
  std::deque<std::pair<double, double>> samples_;
};

/* how long a condition has held */
class ProHoldTimer {
 public:
  double update(double t_s, bool cond) {
    if (!cond) {
      since_ = -1;
      return 0.0;
    }
    if (since_ < 0) since_ = t_s;
    return t_s - since_;
  }
  double held(double t_s) const { return since_ < 0 ? 0.0 : t_s - since_; }

 private:
  double since_ = -1;
};

/* ---- firmware identity (shared with ~/firmware_info and ~/get_robot_info) ---- */

/* the driver's read-only firmware_version parameter: "2.0.9" for BuildNO
 * 20009, "1.0.9" / "2.0.0" / "2.0.2" for the older families; empty until the
 * build is identified or when the board reports no version */
inline std::string pro_firmware_version_param(const ProFirmwareInfo &info) {
  return info.state == ProFirmwareInfo::RESOLVED ? info.version() : std::string();
}

inline std::vector<std::pair<std::string, std::string>> pro_firmware_values(
    const ProFirmwareInfo &info) {
  const bool resolved = info.state == ProFirmwareInfo::RESOLVED;
  std::vector<std::pair<std::string, std::string>> v;
  v.push_back({"build_no", info.build_no ? std::to_string(info.build_no) : ""});
  v.push_back({"family", resolved ? info.family_name() : ""});
  v.push_back({"version", info.version()});
  v.push_back({"source_hash", info.source_hash_hex()});
  v.push_back({"build_date", info.build_date()});
  v.push_back({"capabilities", pro_hex(info.capabilities, 4)});
  v.push_back({"profile", resolved ? info.profile : ""});
  v.push_back({"resolved_by", !resolved ? "" : info.resolved_by_registers ? "registers" : "probe"});
  v.push_back({"firmware_state", resolved ? "resolved" : "identifying"});
  v.push_back({"motion_allowed", info.motion_allowed ? "true" : "false"});
  v.push_back({"rpm_scale", resolved ? std::to_string(info.rpm_scale) : ""});
  v.push_back({"battery_source", info.battery == ProFirmwareInfo::BATTERY_REG24   ? "reg24"
                                 : info.battery == ProFirmwareInfo::BATTERY_SOC_A ? "reg34"
                                                                                  : "none"});
  v.push_back({"probe", info.probe});
  if (info.build_flags >= 0) {
    /* the same fields as the firmware release manifest */
    v.push_back({"source_hash_kind", (info.build_flags & 0x2) ? "sha256-of-sources" : "git"});
    v.push_back({"git_dirty", (info.build_flags & 0x1) ? "1" : "0"});
    v.push_back({"uncontrolled_build", (info.build_flags & 0x4) ? "1" : "0"});
  }
  v.push_back({"build_flags", pro_hex(info.build_flags, 4)});
  v.push_back({"bootloader_id", pro_hex(info.bootloader_id, 4)});
  v.push_back({"protocol_version",
               info.protocol_version >= 0 ? std::to_string(info.protocol_version) : ""});
  if (info.capabilities >= 0 && (info.capabilities & ProFirmwareInfo::CAP_ARMED_COMMANDS)) {
    v.push_back({"armed_commands", "230/240/250 need 3 identical frames, motors 125"});
  }
  if (info.uart_errors >= 0) v.push_back({"fw_uart_errors", std::to_string(info.uart_errors)});
  if (info.frame_rejects >= 0) v.push_back({"fw_frame_rejects", std::to_string(info.frame_rejects)});
  v.push_back({"unsupported_replies", std::to_string(info.unsupported_replies)});
  v.push_back({"build_disagreements", std::to_string(info.build_disagreements)});
  v.push_back({"build_changes", std::to_string(info.build_changes)});
  return v;
}

inline int pro_firmware_level(const ProFirmwareInfo &info) {
  if (info.state != ProFirmwareInfo::RESOLVED) return info.overdue ? PRO_DIAG_ERROR : PRO_DIAG_WARN;
  if (!info.motion_allowed) return PRO_DIAG_ERROR;
  if (info.override_used) return PRO_DIAG_WARN;
  return PRO_DIAG_OK;
}

inline std::string pro_firmware_problem(const ProFirmwareInfo &info) {
  const std::string build = std::to_string(info.build_no);
  if (info.state != ProFirmwareInfo::RESOLVED) {
    if (!info.overdue) return "identifying the firmware, motors held neutral";
    std::string why = info.build_no == 0
                          ? (info.build_disagreements ? "reg 40 replies disagree" : "no reply to reg 40")
                          : "BuildNO " + build + ", probe " + (info.probe.empty() ? "pending" : info.probe);
    return "firmware not identified (" + why + "): motors held neutral, still trying";
  }
  if (!info.motion_allowed) {
    return "unknown firmware build " + build + ": motion blocked (allow_unknown_firmware is false)";
  }
  if (info.override_used) {
    return "unknown firmware build " + build + " on the conservative profile (allow_unknown_firmware)";
  }
  return "";
}

/* ---- flipper pots (firmware return_calibrated_pot_angle) ---- */

struct ProFlipperPots {
  bool valid[2] = {false, false};
  double angle[2] = {0, 0};  // angle each pot alone gives, deg 0..360
  double disagreement = -1;  // deg, -1 unless both are valid
  static constexpr int POT_MIN = 33, POT_MAX = 990;
  static constexpr unsigned ANGLE_INVALID = 65535;
};
inline ProFlipperPots pro_flipper_pots(long pot1, long pot2) {
  ProFlipperPots p;
  const long p2 = 1023 - pot2;  // pot 2 is mounted inverted
  p.valid[0] = pot1 >= ProFlipperPots::POT_MIN && pot1 <= ProFlipperPots::POT_MAX;
  p.valid[1] = p2 >= ProFlipperPots::POT_MIN && p2 <= ProFlipperPots::POT_MAX;
  auto wrap = [](double a) { a = std::fmod(a, 360.0); return a < 0 ? a + 360.0 : a; };
  p.angle[0] = wrap((pot1 - 168.8) * 0.326 + 13.35);
  p.angle[1] = wrap(p2 * 0.326 + 13.35);
  if (p.valid[0] && p.valid[1]) {
    double d = std::fabs(p.angle[0] - p.angle[1]);
    p.disagreement = std::min(d, 360.0 - d);
  }
  return p;
}

/* ---- inputs ---- */

struct ProPortUser {
  long pid = 0;
  std::string comm;
  std::string cmdline;
};

struct ProTeleopInfo {
  bool checked = false;     // false: not looked at (status shows that)
  std::string joy_topic = "/joy";
  int joy_publishers = 0;   // publishers on joy_topic (joy_linux running)
  int joystick_devices = 0; // /sys/class/input/js*
  int pad_battery_pct = -1; // -1 = not reported
  std::string pad_battery_status;  // "Charging", "Discharging", "Full", ...
};

struct ProDiagInput {
  double now_s = 0.0;   // steady clock, s
  double wall_s = 0.0;  // system clock, s (the clock-jump check)
  /* link */
  std::string device;
  bool device_exists = true;
  int port_open = -1;  // -1 unknown, 0 closed, 1 open
  unsigned long port_losses = 0;
  /* frames the serial port did not send while open (totals since start) */
  unsigned long tx_dropped = 0;
  unsigned long tx_write_errors = 0;
  bool port_users_checked = false;
  std::vector<ProPortUser> port_users;  // other processes with the port open
  bool connected = false;
  bool first_data_seen = false;
  double since_start_s = 0.0;
  double boot_grace_s = 5.0;
  robotData data{};
  ProBatteryCalibration battery_calibration;  // regs 24/26 V per count
  ProFirmwareInfo fw;
  ProBoardInfo board;
  /* driver state */
  bool estop = false;
  bool awaiting_release = false;
  bool awaiting_zero_after_recovery = false;  // ProResumeGate
  bool stall_hold = false;
  bool stall_stop = false;
  bool halted = true;
  double cmd_age_s = -1.0;
  double cmd_timeout_s = 0.3;
  bool open_loop_ff = false;
  std::vector<std::string> nav2_publishers;
  bool tracking_active = false;
  ProSideMonitor side[2];
  double flipper_cmd = 0.0;  // raw flipper offset being sent (0 = neutral)
  /* odometry */
  unsigned long odom_stale_rpm_skips = 0;
  unsigned int odom_stale_rpm_run = 0;
  unsigned long odom_published = 0;
  double odom_target_hz = 30.0;
  /* polling */
  std::vector<ProProtocolObject::PollStat> poll;
  double frame_hz_target = 0.0;
  /* teleop */
  ProTeleopInfo teleop;
};

struct ProDiagConfig {
  double bad_frames_warn_per_s = 2.0;   // checksum failures or board-side UART errors
  double poll_min_ratio = 0.5;          // measured / target below this: WARN
  double poll_window_s = 5.0;
  double saturation_warn_s = 0.5;       // effort at its limit for longer: WARN
  double flipper_stall_s = 2.0;         // commanded, angle unchanged this long: WARN
  double flipper_stall_min_cmd = 25.0;  // |offset| that should move the flipper
  double flipper_stall_min_deg = 2.0;   // less movement than this = not moving
  double flipper_pot_disagree_deg = 40.0;
  double clock_jump_s = 2.0;            // wall vs steady step larger than this: a jump
  double clock_jump_hold_s = 60.0;      // shown as WARN this long
  int pad_battery_warn_pct = 20;
  unsigned odom_stale_run_warn = 3;     // odometry ticks skipped in a row
  /* FW 20009: DIRO direction changes per second on one side above this:
   * WARN (0 = off until the bench sets a value) */
  double fw9_diro_warn_hz = 0.0;
  /* FW 20009: I2C2 bus clears per minute above this: WARN */
  double fw9_i2c2_clears_warn_per_min = 1.0;
  /* non-finite or negative values fall back to the default; one line each */
  std::vector<std::string> validate() {
    std::vector<std::string> out;
    const ProDiagConfig d;
    auto fix = [&out](double &v, double def, const char *name) {
      if (!std::isfinite(v) || v < 0.0) {
        out.push_back(std::string(name) + " must be a finite number >= 0: using " +
                      std::to_string(def));
        v = def;
      }
    };
    fix(bad_frames_warn_per_s, d.bad_frames_warn_per_s, "diag_bad_frames_warn_per_s");
    fix(poll_min_ratio, d.poll_min_ratio, "diag_poll_min_ratio");
    fix(poll_window_s, d.poll_window_s, "diag_poll_window_s");
    fix(saturation_warn_s, d.saturation_warn_s, "diag_saturation_warn_s");
    fix(flipper_stall_s, d.flipper_stall_s, "diag_flipper_stall_s");
    fix(flipper_stall_min_cmd, d.flipper_stall_min_cmd, "diag_flipper_stall_min_cmd");
    fix(flipper_stall_min_deg, d.flipper_stall_min_deg, "diag_flipper_stall_min_deg");
    fix(flipper_pot_disagree_deg, d.flipper_pot_disagree_deg, "diag_flipper_pot_disagree_deg");
    fix(clock_jump_s, d.clock_jump_s, "diag_clock_jump_s");
    fix(clock_jump_hold_s, d.clock_jump_hold_s, "diag_clock_jump_hold_s");
    fix(fw9_diro_warn_hz, d.fw9_diro_warn_hz, "diag_fw9_diro_warn_hz");
    fix(fw9_i2c2_clears_warn_per_min, d.fw9_i2c2_clears_warn_per_min,
        "diag_fw9_i2c2_clears_warn_per_min");
    if (poll_window_s < 1.0) poll_window_s = 1.0;
    return out;
  }
};

/* ---- the diagnostics ---- */

class ProDiagnostics {
 public:
  static constexpr int STATUS_COUNT = 13;
  /* the status names without the prefix, in publishing order */
  static const std::vector<std::string> &names() {
    static const std::vector<std::string> n = {
        "link",   "board",    "firmware", "controller", "drive_left", "drive_right", "flipper",
        "battery", "thermal", "safety",   "teleop",     "odometry",   "polling"};
    return n;
  }

  void set_config(const ProDiagConfig &c) {
    config_ = c;
    rx_bad_ = ProRateMeter(c.poll_window_s);
    rx_valid_ = ProRateMeter(c.poll_window_s);
    tx_ = ProRateMeter(c.poll_window_s);
    uart_err_ = ProRateMeter(c.poll_window_s);
    frame_rej_ = ProRateMeter(c.poll_window_s);
    odom_ = ProRateMeter(c.poll_window_s);
    tx_drop_ = ProRateMeter(c.poll_window_s);
    reg_rates_.clear();
  }
  const ProDiagConfig &config() const { return config_; }
  void set_thermal_config(const ProThermalConfig &c) { thermal_.set_config(c); }
  /* the FW 20007 monitors these statuses use (separate from the legacy statuses') */
  const ProThermalMonitor &thermal_monitor() const { return thermal_; }
  const ProBatteryTripMonitor &battery_monitor() const { return battery_; }

  std::vector<ProDiagEntry> update(const ProDiagInput &in) {
    measure(in);
    std::vector<ProDiagEntry> out;
    out.push_back(link(in));
    out.push_back(board(in));
    out.push_back(firmware(in));
    out.push_back(controller(in));
    out.push_back(drive(in, 0));
    out.push_back(drive(in, 1));
    out.push_back(flipper(in));
    // battery and thermal share the I2C2 job report
    i2c2_report_ = i2c2_.update(in.now_s, in.board);
    out.push_back(battery(in));
    out.push_back(thermal(in));
    out.push_back(safety(in));
    out.push_back(teleop(in));
    out.push_back(odometry(in));
    out.push_back(polling(in));
    return out;
  }

 private:
  /* replies flow and the firmware is known: the board data means something */
  static bool live(const ProDiagInput &in) { return in.first_data_seen && in.connected; }
  static bool link_lost(const ProDiagInput &in) { return in.first_data_seen && !in.connected; }
  /* STALE for a status whose data comes from the board; true if raised */
  static bool stale(const ProDiagInput &in, ProDiagEntry &e, const std::string &what) {
    if (link_lost(in)) {
      e.raise(PRO_DIAG_STALE, "no " + what + " data: link down", "see rover_pro: link");
      return true;
    }
    if (!in.first_data_seen) {
      e.raise(PRO_DIAG_STALE, "no " + what + " data yet: waiting for the first reply",
              "see rover_pro: link");
      return true;
    }
    return false;
  }
  static bool telemetry_bits(const ProDiagInput &in) {
    const ProBoardInfo &b = in.board;
    return b.applicable && b.caps2 > 0 && (b.caps2 & ProBoardInfo::CAP2_LOOP_TELEMETRY) &&
           b.faults_live >= 0 && b.faults_live != 0x8000 && in.connected;
  }
  static std::string entry_name(const std::string &n) { return std::string(PRO_DIAG_PREFIX) + n; }

  void measure(const ProDiagInput &in) {
    rx_bad_.add(in.now_s, static_cast<double>(in.data.rx_bad_frames));
    rx_valid_.add(in.now_s, static_cast<double>(in.data.rx_valid_frames));
    tx_.add(in.now_s, static_cast<double>(in.data.tx_frames));
    if (in.fw.uart_errors >= 0) uart_err_.add(in.now_s, static_cast<double>(in.fw.uart_errors));
    if (in.fw.frame_rejects >= 0) frame_rej_.add(in.now_s, static_cast<double>(in.fw.frame_rejects));
    odom_.add(in.now_s, static_cast<double>(in.odom_published));
    tx_drop_.add(in.now_s, static_cast<double>(in.tx_dropped));
    /* the time of the last dropped frame (a count from before the first
     * update counts as just now); a smaller total is a new port object */
    if (in.tx_dropped < tx_dropped_seen_) tx_dropped_seen_ = 0;
    if (in.tx_dropped > tx_dropped_seen_) tx_drop_last_s_ = in.now_s;
    tx_dropped_seen_ = in.tx_dropped;
    if (in.tx_write_errors < tx_errors_seen_) tx_errors_seen_ = 0;
    if (in.tx_write_errors > tx_errors_seen_) tx_error_last_s_ = in.now_s;
    tx_errors_seen_ = in.tx_write_errors;
    /* the poll rates only mean something while the link is up and the plan
     * is the resolved firmware's */
    const bool steady = live(in) && in.fw.state == ProFirmwareInfo::RESOLVED;
    if (!steady || in.fw.generation != poll_generation_) {
      reg_rates_.clear();
      poll_generation_ = in.fw.generation;
    }
    if (steady) {
      for (const auto &p : in.poll) {
        auto it = reg_rates_.find(p.reg);
        if (it == reg_rates_.end()) {
          it = reg_rates_.emplace(p.reg, ProRateMeter(config_.poll_window_s)).first;
        }
        it->second.add(in.now_s, static_cast<double>(p.replies));
      }
    }
    /* system clock against the steady clock */
    const double offset = in.wall_s - in.now_s;
    if (have_offset_ && std::isfinite(offset) && std::fabs(offset - clock_offset_) > config_.clock_jump_s) {
      clock_jumps_++;
      last_jump_s_ = offset - clock_offset_;
      last_jump_at_ = in.now_s;
    }
    if (std::isfinite(offset)) {
      clock_offset_ = offset;
      have_offset_ = true;
    }
  }

  ProDiagEntry link(const ProDiagInput &in) {
    ProDiagEntry e;
    e.name = entry_name("link");
    const robotData &d = in.data;
    const double bad = rx_bad_.rate();
    const double valid = rx_valid_.rate();
    const double tx = tx_.rate();
    const double uart = uart_err_.rate();
    const double rej = frame_rej_.rate();
    e.add("device", in.device);
    e.add("device_exists", pro_bool(in.device_exists));
    e.add("port_open", in.port_open < 0 ? "" : pro_bool(in.port_open == 1));
    e.add("port_losses", std::to_string(in.port_losses));
    e.add("link_up", pro_bool(in.connected));
    e.add("first_reply_seen", pro_bool(in.first_data_seen));
    e.add("link_age_ms", std::to_string(static_cast<long>(d.link_age_ms)));
    e.add("rx_valid_frames", std::to_string(d.rx_valid_frames));
    e.add("rx_bad_frames", std::to_string(d.rx_bad_frames));
    e.add("tx_frames", std::to_string(d.tx_frames));
    e.add("rx_valid_per_s", valid < 0 ? "" : pro_fmt("%.1f", valid));
    e.add("rx_bad_per_s", bad < 0 ? "" : pro_fmt("%.2f", bad));
    e.add("tx_per_s", tx < 0 ? "" : pro_fmt("%.1f", tx));
    const double drop = tx_drop_.rate();
    const bool dropped_recently = tx_drop_last_s_ >= 0 && in.now_s - tx_drop_last_s_ <= config_.poll_window_s;
    e.add("tx_dropped_frames", std::to_string(in.tx_dropped));
    e.add("tx_write_errors", std::to_string(in.tx_write_errors));
    e.add("tx_dropped_per_s", drop < 0 ? "" : pro_fmt("%.2f", drop));
    e.add("tx_last_drop_s_ago", tx_drop_last_s_ < 0 ? "" : pro_fmt("%.1f", in.now_s - tx_drop_last_s_));
    e.add("fw_uart_errors", pro_num(in.fw.uart_errors));
    e.add("fw_uart_errors_per_s", uart < 0 ? "" : pro_fmt("%.2f", uart));
    e.add("fw_frame_rejects", pro_num(in.fw.frame_rejects));
    e.add("fw_frame_rejects_per_s", rej < 0 ? "" : pro_fmt("%.2f", rej));
    e.add("bad_frames_warn_per_s", pro_fmt("%.1f", config_.bad_frames_warn_per_s));
    std::string users;
    for (const auto &u : in.port_users) {
      users += (users.empty() ? "" : ", ") + std::to_string(u.pid) + " " + u.comm;
    }
    e.add("other_port_users", in.port_users_checked ? users : "not checked");
    const std::string dev = in.device.empty() ? std::string("the serial port") : in.device;
    /* row 34 */
    if (!in.port_users.empty()) {
      const ProPortUser &u = in.port_users.front();
      std::string who = u.cmdline.empty() ? u.comm : u.cmdline;
      if (who.size() > 60) who = who.substr(0, 60) + "...";
      e.raise(PRO_DIAG_ERROR,
              dev + " also opened by pid " + std::to_string(u.pid) + " (" + who + ")" +
                  (in.port_users.size() > 1
                       ? " and " + std::to_string(in.port_users.size() - 1) + " more"
                       : "") +
                  ": replies are split between the programs",
              "stop the other program (kill " + std::to_string(u.pid) +
                  " or stop its service), then check the link recovers");
    }
    /* row 2 */
    if (!in.device_exists) {
      e.raise(PRO_DIAG_ERROR, dev + " missing (udev rule? USB cable unplugged? board off?)",
              "ls -l " + dev + "; replug the USB cable; check the udev rule");
    } else if (in.port_open == 0) {
      e.raise(PRO_DIAG_ERROR, dev + " closed after a hang-up (" + std::to_string(in.port_losses) +
                                  " losses); reopening every 0.5 s",
              "check the USB cable and the board power");
    }
    /* row 1 */
    if (link_lost(in)) {
      e.raise(PRO_DIAG_ERROR,
              "no valid reply for " + std::to_string(static_cast<long>(d.link_age_ms)) +
                  " ms; motors held neutral, odometry paused",
              "check the USB cable and the board power (is the board on?)");
    } else if (!in.first_data_seen) {
      if (in.since_start_s < in.boot_grace_s) {
        e.raise(PRO_DIAG_WARN, "waiting for the first reply from the board (" +
                                   pro_fmt("%.1f", in.since_start_s) + " s)",
                "wait; the board needs a few seconds after power-up");
      } else {
        e.raise(PRO_DIAG_ERROR, "no reply from the board since start (" +
                                    pro_fmt("%.0f", in.since_start_s) + " s): board off, wrong port or wrong cable?",
                "check the board power, the USB cable and device_port");
      }
    }
    /* row 3 */
    if (in.connected && bad >= 0 && bad > config_.bad_frames_warn_per_s) {
      e.raise(PRO_DIAG_WARN, pro_fmt("%.1f", bad) + " bad frames/s (checksum)",
              "check the cable, grounding and EMI (motor wiring near the USB cable)");
    }
    if (in.connected && uart >= 0 && uart > config_.bad_frames_warn_per_s) {
      e.raise(PRO_DIAG_WARN, "board sees " + pro_fmt("%.1f", uart) + " UART errors/s (reg 94)",
              "check the cable, grounding and EMI");
    }
    if (in.connected && rej >= 0 && rej > config_.bad_frames_warn_per_s) {
      e.raise(PRO_DIAG_WARN, "board rejects " + pro_fmt("%.1f", rej) + " frames/s (reg 96)",
              "check the cable; is another program writing to the port?");
    }
    /* frames the host could not send: the board missed commands or requests */
    if (dropped_recently) {
      e.raise(PRO_DIAG_WARN,
              "serial frames dropped in the last " + pro_fmt("%.0f", config_.poll_window_s) + " s (" +
                  std::to_string(in.tx_dropped) + " in total, " + std::to_string(in.tx_write_errors) +
                  " failed writes): " +
                  (tx_error_last_s_ >= 0 && in.now_s - tx_error_last_s_ <= config_.poll_window_s
                       ? "writing to the port failed"
                       : "the port's output buffer stayed full"),
              "check the USB cable and the board power; is another program on the port? check the computer's load");
    }
    e.finish(in.connected ? "ok, " + (valid < 0 ? std::string("link up") : pro_fmt("%.0f", valid) + " replies/s")
                          : "ok");
    return e;
  }

  ProDiagEntry board(const ProDiagInput &in) {
    ProDiagEntry e;
    e.name = entry_name("board");
    const ProBoardInfo &b = in.board;
    e.add("board_status_registers", pro_bool(b.applicable));
    e.add("board_phase", ProBoardInfo::phase_name(b.phase));
    e.add("board_ready", pro_bool(b.ready));
    e.add("board_reason", b.reason);
    e.add("ready_count", std::to_string(b.ready_count));
    e.add("boot_stage", pro_hex(b.boot_stage, 4));
    e.add("loop_count", pro_num(b.loop_count));
    e.add("loop_hz", pro_fmt("%.1f", b.loop_hz));
    e.add("max_loop_interval_ms", b.max_loop_ticks < 0 ? "" : pro_fmt("%.2f", b.max_loop_ticks * 0.253));
    e.add("boot_rcon", pro_hex(b.boot_rcon, 4));
    e.add("abnormal_resets", b.abnormal_resets == 0x8000 ? "" : pro_num(b.abnormal_resets));
    e.add("last_trap", pro_hex(b.last_trap, 4));
    e.add("clock_offset_s", have_offset_ ? pro_fmt("%.3f", clock_offset_) : "");
    e.add("clock_jumps", std::to_string(clock_jumps_));
    e.add("last_clock_jump_s", clock_jumps_ ? pro_fmt("%.1f", last_jump_s_) : "");
    /* row 35: independent of the link */
    if (clock_jumps_ && in.now_s - last_jump_at_ < config_.clock_jump_hold_s) {
      const double a = std::fabs(last_jump_s_);
      const std::string size = a >= 120 ? pro_fmt("%.0f min", a / 60.0) : pro_fmt("%.1f s", a);
      e.raise(PRO_DIAG_WARN,
              std::string("system clock jumped ") + (last_jump_s_ > 0 ? "forward " : "back ") + size +
                  " (no RTC: NTP sync after boot?)",
              "wait for NTP; timestamps in bags across the jump are off");
    }
    if (!stale(in, e, "board")) {
      if (in.fw.state != ProFirmwareInfo::RESOLVED) {
        e.raise(PRO_DIAG_WARN, "firmware not identified yet: board state unknown",
                "see rover_pro: firmware");
      } else if (b.applicable) {
        /* row 4 */
        if (!b.ready) {
          if (b.phase == ProBoardInfo::PHASE_JOB) {
            e.raise(PRO_DIAG_WARN, "firmware busy (" + b.reason + "), motors held neutral",
                    "wait for the parameter write / save to finish");
          } else {
            e.raise(PRO_DIAG_ERROR,
                    "board not ready (" + std::string(ProBoardInfo::phase_name(b.phase)) + ": " +
                        b.reason + "), robot will not move",
                    "wait (cold boot takes about 18-25 s); if it stays, power-cycle the board");
          }
        }
        /* row 5 */
        const long resets = b.abnormal_resets;
        if (resets >= 0 && resets != 0x8000) {
          if (first_resets_ < 0 || resets < first_resets_) first_resets_ = resets;
          if (resets > 0) {
            const bool during_run = resets > first_resets_;
            e.raise(during_run ? PRO_DIAG_ERROR : PRO_DIAG_WARN,
                    std::to_string(resets) + " watchdog/trap resets since power-up" +
                        (b.last_trap > 0 && b.last_trap != 0x8000
                             ? " (last trap " + pro_hex(b.last_trap, 4) + ")" : "") +
                        (during_run ? ", one while the driver was running" : ""),
                    "report it: capture a bag of /diagnostics and the driver log");
          }
        }
      }
    }
    std::string ok = "ok";
    if (in.fw.state == ProFirmwareInfo::RESOLVED && !b.applicable) {
      ok = "ok (no board status registers on this firmware)";
    } else if (b.ready) {
      ok = "ready";
    }
    e.finish(ok);
    return e;
  }

  ProDiagEntry firmware(const ProDiagInput &in) {
    ProDiagEntry e;
    e.name = entry_name("firmware");
    const ProFirmwareInfo &fw = in.fw;
    const ProBoardInfo &b = in.board;
    e.add("summary", fw.summary());
    for (const auto &kv : pro_firmware_values(fw)) e.add(kv.first, kv.second);
    const long ps = b.param_status;
    e.add("param_layout", pro_hex(b.layout, 4));
    e.add("param_family", pro_fw_layout_firmware(b.layout));
    e.add("param_count", b.param_count > 0 ? std::to_string(b.param_count) : "");
    e.add("param_status", pro_hex(ps, 4));
    e.add("param_status_bits", ProBoardInfo::param_status_names(ps));
    e.add("layout_error", b.layout_error);
    e.add("sync_error", b.sync_error);
    e.add("param_last_write", b.last_write < 0 ? ""
                              : "id " + std::to_string((b.last_write >> 8) & 0xFF) + " " +
                                    ProBoardInfo::write_result_name(b.last_write & 0xFF));
    e.add("writes_ok", std::to_string(b.writes_ok));
    e.add("writes_failed", std::to_string(b.writes_failed));
    /* row 6: an unresolved build cannot progress without replies */
    if (!stale(in, e, "firmware")) {
      const int l = pro_firmware_level(fw);
      if (l != PRO_DIAG_OK) {
        std::string action = "wait; the driver keeps trying";
        if (fw.state == ProFirmwareInfo::RESOLVED && !fw.motion_allowed) {
          action = "flash a supported firmware (or allow_unknown_firmware: true for the conservative profile)";
        } else if (fw.state == ProFirmwareInfo::RESOLVED) {
          action = "flash a supported firmware";
        } else if (fw.overdue) {
          action = "power-cycle the board; if it stays, check the firmware build";
        }
        e.raise(l, pro_firmware_problem(fw), action);
      }
    }
    if (!b.layout_error.empty()) {
      e.raise(PRO_DIAG_ERROR, b.layout_error, "flash a supported firmware; no parameter writes meanwhile");
    }
    /* row 7 */
    if (ps >= 0 && ps != 0x8000) {
      const long fallback = ProBoardInfo::PS_CRC_FAIL | ProBoardInfo::PS_LAYOUT_FAIL |
                            ProBoardInfo::PS_RANGE_FAIL | ProBoardInfo::PS_EE_FAIL | ProBoardInfo::PS_GUARD;
      if (ps & fallback) {
        e.raise(PRO_DIAG_ERROR,
                "stored settings " + ProBoardInfo::param_status_names(ps & fallback) +
                    " -> firmware defaults loaded",
                "the driver re-syncs fw.* from the YAML; then ~/save_firmware_params "
                "(allow_firmware_param_save) to store a good table");
      }
      if (ps & ProBoardInfo::PS_SAVE_FAIL) {
        e.raise(PRO_DIAG_WARN, "last settings save failed (reg 104 SAVE_FAIL)",
                "retry ~/save_firmware_params with the robot stopped");
      }
      if (ps & ProBoardInfo::PS_MIGRATED) {
        e.raise(PRO_DIAG_OK, "settings migrated from an older table at boot",
                "~/save_firmware_params stores the new layout");
      }
    }
    if (telemetry_bits(in) && (b.faults_live & ProBoardInfo::LF_PARAM_FALLBACK)) {
      e.raise(PRO_DIAG_ERROR, "loop fault PARAM_FALLBACK: the controller runs on default settings",
              "re-sync from the YAML and save");
    }
    /* row 8 */
    if (!b.sync_error.empty()) {
      e.raise(PRO_DIAG_ERROR, "settings not as configured: " + b.sync_error,
              "fix the fw.* value in the YAML (range shown in rover_pro: firmware / the log)");
    }
    e.finish(fw.state == ProFirmwareInfo::RESOLVED ? "ok, " + fw.summary() : "ok");
    return e;
  }

  ProDiagEntry controller(const ProDiagInput &in) {
    ProDiagEntry e;
    e.name = entry_name("controller");
    const ProBoardInfo &b = in.board;
    const bool resolved = in.fw.state == ProFirmwareInfo::RESOLVED;
    const bool open_loop = resolved && b.mode_active == PRO_OPEN_LOOP;
    std::string nav2;
    for (const auto &n : in.nav2_publishers) nav2 += (nav2.empty() ? "" : ",") + n;
    e.add("control_mode", pro_control_mode_name(b.mode_requested));
    e.add("control_mode_active", pro_control_mode_name(b.mode_active));
    e.add("closed_loop_confirmed", pro_bool(b.closed_loop_confirmed));
    e.add("drive_mode", pro_num(b.drive_mode));
    e.add("reg50_closed_loop_request", pro_num(b.reg50));
    e.add("speed_regulated", pro_bool(resolved && !open_loop));
    e.add("open_loop_ff", pro_bool(in.open_loop_ff));
    e.add("nav2_publishers", nav2);
    e.add("stall_action", in.stall_stop ? "stop" : "warn");
    e.add("stall_hold", pro_bool(in.stall_hold));
    e.add("mode_error", b.mode_error);
    e.add("loop_faults_live", pro_hex(b.faults_live, 4));
    e.add("loop_faults_live_bits", ProBoardInfo::loop_fault_names(b.faults_live));
    e.add("loop_faults_sticky", pro_hex(b.faults_sticky, 4));
    e.add("loop_faults_sticky_bits", ProBoardInfo::loop_fault_names(b.faults_sticky));
    e.add("telemetry_valid", pro_bool(b.telemetry_valid));
    e.add("fw_profile", pro_fw_layout_has_cl(b.layout) ? pro_fw_profile_name(b.fw_profile) : "configured");
    /* row 9 */
    if (!b.mode_error.empty()) {
      e.raise(PRO_DIAG_ERROR, b.mode_error,
              "check the firmware capabilities (rover_pro: firmware) or set control_mode: open_loop");
    }
    if (!stale(in, e, "controller")) {
      /* row 10 */
      if (open_loop) {
        e.raise(PRO_DIAG_WARN, "open_loop: speed not regulated (commanded and actual speed can differ)",
                "intended? firmware_closed_loop regulates the track speed");
      }
      /* row 36 */
      if (open_loop && !nav2.empty()) {
        e.raise(PRO_DIAG_WARN, "Nav2 (" + nav2 + ") commanding in open_loop",
                "switch control_mode to firmware_closed_loop or host_closed_loop");
      }
      if (telemetry_bits(in) && (b.faults_live & ProBoardInfo::LF_LOOP_SLOW)) {
        e.raise(PRO_DIAG_WARN, "board control loop running slow (loop fault LOOP_SLOW)",
                "report it with a bag; check the board CPU load (I2C2 errors?)");
      }
    }
    fw9_controller(in, e);
    if (in.stall_hold) {
      e.raise(PRO_DIAG_WARN, "stopped after a track stall (stall_action stop): waiting for zero velocity",
              "clear the obstacle, then send zero velocity (let go of the sticks)");
    }
    e.finish(resolved ? std::string("ok, ") + pro_control_mode_name(b.mode_active) : "ok");
    return e;
  }

  ProDiagEntry drive(const ProDiagInput &in, int side) {
    static const char *const sname[2] = {"left", "right"};
    const std::string s = sname[side];
    ProDiagEntry e;
    e.name = entry_name("drive_" + s);
    const ProBoardInfo &b = in.board;
    const ProSideMonitor &m = in.side[side];
    const robotData &d = in.data;
    const bool tel = b.telemetry_valid;
    e.add("commanded_mps", pro_fmt("%.3f", m.commanded));
    e.add("measured_mps", pro_fmt("%.3f", m.measured));
    e.add("error_mps", pro_fmt("%.3f", m.error));
    e.add("monitor_active", pro_bool(in.tracking_active));
    e.add("tracking", pro_bool(m.tracking));
    e.add("tracking_s", pro_fmt("%.2f", m.tracking_s));
    e.add("stall", pro_bool(m.stall));
    e.add("stall_s", pro_fmt("%.2f", m.stall_s));
    e.add("rpm_reg", pro_fmt("%.0f", side ? d.motor2_rpm : d.motor1_rpm));
    e.add("current_raw", pro_fmt("%.0f", side ? d.motor2_current : d.motor1_current));
    e.add("current_unit_note", "ADC counts (regs 10/12, not calibrated to A yet)");
    e.add("setpoint_erpm", tel ? std::to_string(b.setpoint[side]) : "");
    e.add("measured_erpm", tel ? std::to_string(b.measured[side]) : "");
    e.add("effort_duty", tel ? std::to_string(b.effort[side]) : "");
    e.add("integral_duty", tel ? std::to_string(b.integral[side]) : "");
    const bool bits = telemetry_bits(in);
    const long f = bits ? b.faults_live : 0;
    const long tach = side ? ProBoardInfo::LF_TACH_R : ProBoardInfo::LF_TACH_L;
    const long period = side ? ProBoardInfo::LF_BAD_PERIOD_R : ProBoardInfo::LF_BAD_PERIOD_L;
    const long sat = side ? ProBoardInfo::LF_SAT_R : ProBoardInfo::LF_SAT_L;
    const long ilim = side ? ProBoardInfo::LF_ILIM_R : ProBoardInfo::LF_ILIM_L;
    const double sat_s = sat_timer_[side].update(in.now_s, (f & sat) != 0);
    e.add("tach_fault", bits ? pro_bool(f & tach) : "");
    e.add("tach_bad_period", bits ? pro_bool(f & period) : "");
    e.add("saturated", bits ? pro_bool(f & sat) : "");
    e.add("saturated_s", pro_fmt("%.2f", sat_s));
    e.add("current_limit", bits ? pro_bool(f & ilim) : "");
    e.add("motor_driver_fault", in.board.fw9.present ? "see rover_pro: controller (FW 20009 A3930 flags)"
                                                       : "not reported by this firmware (FF pins: FW 20009)");
    fw9_drive(in, side, e);
    if (!stale(in, e, "drive")) {
      /* row 12 */
      if (m.stall) {
        e.raise(in.stall_stop ? PRO_DIAG_ERROR : PRO_DIAG_WARN,
                s + " track not moving for " + pro_fmt("%.1f", m.stall_s) + " s at " +
                    pro_fmt("%.2f", m.commanded) + " m/s commanded" +
                    (in.stall_stop ? ": stopped (stall_action stop)" : ""),
                "check for an obstacle or a jammed track; in open_loop a small command can sit in the dead band");
      } else if (m.tracking) {
        /* row 11 */
        const double pct = std::fabs(m.commanded) > 1e-6 ? 100.0 * std::fabs(m.error) / std::fabs(m.commanded) : 0.0;
        const bool below = std::fabs(m.measured) < std::fabs(m.commanded);
        e.raise(PRO_DIAG_WARN,
                s + " " + pro_fmt("%.0f", pct) + " % " + (below ? "below" : "above") +
                    " command for " + pro_fmt("%.1f", m.tracking_s) + " s (commanded " +
                    pro_fmt("%.2f", m.commanded) + ", measured " + pro_fmt("%.2f", m.measured) + " m/s)",
                "load, slope or tuning; open_loop does not regulate speed");
      }
      /* row 14 */
      if (f & tach) {
        e.raise(PRO_DIAG_ERROR, s + " tach lost, running on feedforward",
                "check the " + s + " motor connector (tach / hall wires)");
      }
      if (f & period) {
        e.raise(PRO_DIAG_ERROR, s + " tach period invalid (noisy speed sensor)",
                "check the " + s + " motor connector and the tach wiring for noise");
      }
      /* row 13 */
      if ((f & sat) && sat_s >= config_.saturation_warn_s) {
        e.raise(PRO_DIAG_WARN, s + " effort at limit for " + pro_fmt("%.1f", sat_s) + " s",
                "lower the top speed or the load");
      }
      /* row 15 */
      if (f & ilim) {
        e.raise(PRO_DIAG_WARN,
                s + " motor current limit active (raw current " +
                    pro_fmt("%.0f", side ? d.motor2_current : d.motor1_current) + ")",
                "reduce the load; check for a stall or a jammed track");
      }
    }
    e.finish(in.tracking_active && std::fabs(m.commanded) > 0.01 ? "ok, driving" : "ok");
    return e;
  }

  ProDiagEntry flipper(const ProDiagInput &in) {
    ProDiagEntry e;
    e.name = entry_name("flipper");
    const robotData &d = in.data;
    const ProBoardInfo &b = in.board;
    const bool have = d.flipper_age_ms >= 0;
    const unsigned angle = d.motor3_angle;
    const bool angle_valid = have && angle != ProFlipperPots::ANGLE_INVALID && angle < 360;
    const ProFlipperPots pots = pro_flipper_pots(d.motor3_sensor1, d.motor3_sensor2);
    e.add("angle_deg", !have ? "" : angle_valid ? std::to_string(angle) : "invalid (" + std::to_string(angle) + ")");
    e.add("pot1", have ? std::to_string(d.motor3_sensor1) : "");
    e.add("pot2", have ? std::to_string(d.motor3_sensor2) : "");
    e.add("pot1_valid", have ? pro_bool(pots.valid[0]) : "");
    e.add("pot2_valid", have ? pro_bool(pots.valid[1]) : "");
    e.add("pot_disagreement_deg", have && pots.disagreement >= 0 ? pro_fmt("%.0f", pots.disagreement) : "");
    e.add("flipper_age_ms", std::to_string(static_cast<long>(d.flipper_age_ms)));
    e.add("command_offset", pro_fmt("%.0f", in.flipper_cmd));
    const bool offset_known = b.flipper_offset >= 0;
    e.add("offset_deg", !offset_known ? "" : b.flipper_offset == 0x8000 ? "not calibrated"
                                                                         : std::to_string(b.flipper_offset));
    /* row 26: commanded, angle valid and fresh, not moving */
    const bool commanded = std::fabs(in.flipper_cmd) >= config_.flipper_stall_min_cmd && !in.estop;
    const bool watch = commanded && angle_valid && live(in) && d.flipper_age_ms <= 1000;
    if (!watch) {
      flip_ref_t_ = -1;
    } else if (flip_ref_t_ < 0 || std::fabs(angle_diff(angle, flip_ref_angle_)) >= config_.flipper_stall_min_deg ||
               (in.flipper_cmd > 0) != (flip_ref_cmd_ > 0)) {
      flip_ref_t_ = in.now_s;
      flip_ref_angle_ = angle;
      flip_ref_cmd_ = in.flipper_cmd;
    }
    const double still_s = flip_ref_t_ < 0 ? 0.0 : in.now_s - flip_ref_t_;
    e.add("unchanged_while_commanded_s", pro_fmt("%.1f", still_s));
    if (!stale(in, e, "flipper")) {
      if (!have) {
        e.raise(PRO_DIAG_WARN, "no flipper angle reading yet", "wait; if it stays, check the poll (rover_pro: polling)");
      } else if (!angle_valid) {
        /* row 25 */
        e.raise(PRO_DIAG_ERROR,
                "flipper angle invalid (POT1 " + std::to_string(d.motor3_sensor1) + ", POT2 " +
                    std::to_string(d.motor3_sensor2) + "): both pots out of range, pot supply or connector?",
                "with the power off, check the flipper pot connector and its supply wire");
      } else {
        if (!pots.valid[0] || !pots.valid[1]) {
          const int bad = pots.valid[0] ? 2 : 1;
          e.raise(PRO_DIAG_WARN,
                  "flipper POT" + std::to_string(bad) + " out of range (" +
                      std::to_string(bad == 1 ? d.motor3_sensor1 : d.motor3_sensor2) +
                      "): angle from one pot only",
                  "check the POT" + std::to_string(bad) + " wiring at the next stop");
        } else if (pots.disagreement > config_.flipper_pot_disagree_deg) {
          e.raise(PRO_DIAG_WARN,
                  "flipper pots disagree by " + pro_fmt("%.0f", pots.disagreement) + " deg (POT1 " +
                      pro_fmt("%.0f", pots.angle[0]) + ", POT2 " + pro_fmt("%.0f", pots.angle[1]) + ")",
                  "check the pot couplings (a loose coupler slips one pot)");
        }
        if (watch && still_s >= config_.flipper_stall_s) {
          e.raise(PRO_DIAG_WARN,
                  "flipper commanded " + pro_fmt("%.0f", in.flipper_cmd) + " but angle unchanged at " +
                      std::to_string(angle) + " deg for " + pro_fmt("%.1f", still_s) + " s (coupler? end stop? effort too low?)",
                  "check the flipper coupler and for a blocked arm; a command below ~26 may stall");
        }
      }
    }
    /* row 27 */
    if (offset_known && b.flipper_offset == 0x8000) {
      e.raise(PRO_DIAG_OK, "flipper offset not calibrated (raw angle)", "calibrate the flipper offset");
    }
    e.finish(angle_valid ? "ok, " + std::to_string(angle) + " deg" : "ok");
    return e;
  }

  static double angle_diff(double a, double b) {
    double d = std::fmod(a - b, 360.0);
    if (d > 180) d -= 360;
    if (d < -180) d += 360;
    return d;
  }

  /* the problems of the I2C2 report that belong to job j */
  void i2c2_items(int job, ProDiagEntry &e) const {
    const std::string name = ProBoardInfo::i2c2_job_name(job);
    for (const auto &p : i2c2_report_.problems) {
      if (p.first == PRO_DIAG_STALE) continue;
      if (p.second.rfind(name, 0) == 0) {
        e.raise(p.first, p.second,
                job == 3 ? "check the battery pack seating and its contacts"
                         : "check the fan chip connector; report with a bag if it keeps rising");
      }
    }
  }

  ProDiagEntry battery(const ProDiagInput &in) {
    ProDiagEntry e;
    e.name = entry_name("battery");
    const ProBoardInfo &b = in.board;
    const robotData &d = in.data;
    const bool oc = pro_cap2(b, ProBoardInfo::CAP2_BAT_OC_LOG);
    const ProDiagReport r = battery_.update(in.now_s, b);
    const long state = b.oc_backoff >= 0 ? (b.oc_backoff & 0xFF) : -1;
    e.add("battery_source", in.fw.battery == ProFirmwareInfo::BATTERY_REG24   ? "reg24"
                            : in.fw.battery == ProFirmwareInfo::BATTERY_SOC_A ? "reg34" : "none");
    e.add("soc_raw", pro_fmt("%.0f", d.battery1_SOC));
    e.add("battery_age_ms", std::to_string(static_cast<long>(d.battery_age_ms)));
    /* regs 24/26 with the per-robot scales BatteryState.voltage uses (A) */
    const ProBatteryCalibration &cal = in.battery_calibration;
    for (int i = 0; i < 2; i++) {
      const std::string side = i == 0 ? "a" : "b";
      const long counts = d.pro_battery_counts[i];
      e.add("battery_" + side + "_volts", counts < 0 ? "" : pro_fmt("%.2f", cal.volts(i, counts)));
      e.add("battery_" + side + "_counts", pro_num(counts));
      e.add("battery_volts_per_count_" + side, pro_fmt("%.5f", cal.volts_per_count[i]));
    }
    /* reg 38: the dock's charger (0xDADA = on the dock, charging). Unknown
     * (empty) while it reads 0, the board has not read the charger yet: the
     * same rule as BatteryState's power_supply_status */
    const long charger = d.pro_charger_state;
    e.add("on_dock_charging", !d.pro_charger_fresh || charger <= 0
                                  ? ""
                                  : pro_bool(charger == PRO_CHARGER_ON_DOCK));
    char raw[24] = "";
    if (charger >= 0) std::snprintf(raw, sizeof(raw), "0x%04lx", charger);
    e.add("charger_state_raw", raw);
    const bool bits = telemetry_bits(in);
    e.add("low_voltage_flag", bits ? pro_bool(b.faults_live & ProBoardInfo::LF_LOW_VOLTAGE) : "");
    e.add("overcurrent_flag", bits ? pro_bool(b.faults_live & ProBoardInfo::LF_BAT_OC) : "");
    e.add("oc_latched", oc ? pro_bool(ProBatteryTripMonitor::latched(b)) : "");
    e.add("oc_backoff_state", state < 0 ? "" : ProBoardInfo::oc_state_name(state));
    e.add("oc_trips_since_board_start", pro_num(b.oc_trips));
    e.add("oc_trips_seen_by_driver", std::to_string(battery_.new_trips()));
    e.add("oc_time_since_last_trip_s", b.oc_since_s < 0 ? "" : pro_fmt("%.1f", b.oc_since_s));
    e.add("oc_peak_current_a_raw", pro_num(b.oc_peak[0]));
    e.add("oc_peak_current_b_raw", pro_num(b.oc_peak[1]));
    e.add("battery_a_smbus_timeouts", pro_num(ProI2c2Monitor::timeouts(b.i2c2_job[3])));
    e.add("battery_a_smbus_errors", pro_num(ProI2c2Monitor::errors(b.i2c2_job[3])));
    /* BatteryState.percentage: SMBus SOC (20007+) when valid, else the reg 24 map */
    const ProBatteryPercent pct = soc_.update(in.now_s, b, std::nan(""));
    e.add("percentage_source", pct.source);
    e.add("percentage_detail", pct.detail);
    e.add("soc_a_pct", pro_num(ProBatterySoc::soc_valid(b.soc[0]) ? b.soc[0] : -1));
    e.add("soc_b_pct", pro_num(ProBatterySoc::soc_valid(b.soc[1]) ? b.soc[1] : -1));
    if (!stale(in, e, "battery")) {
      /* row 17 */
      for (const auto &p : r.problems) {
        if (p.first == PRO_DIAG_STALE) continue;
        const bool latch = p.second.find("latched") != std::string::npos;
        e.raise(p.first, p.second,
                latch ? "send zero velocity (let go of the sticks) to clear the latch"
                      : "reduce acceleration (fw.sp_accel / max_linear_acceleration) or the load");
      }
      if (bits && (b.faults_live & ProBoardInfo::LF_BAT_OC) && !oc) {
        e.raise(PRO_DIAG_WARN, "battery overcurrent trip active (reg 112 bit 8)",
                "reduce acceleration or the load");
      }
      if (bits && (b.faults_live & ProBoardInfo::LF_LOW_VOLTAGE)) {
        e.raise(PRO_DIAG_WARN, "board reports low battery voltage (reg 112 bit 9)", "charge the battery");
      }
      /* row 20 */
      i2c2_items(3, e);
    }
    fw9_battery(in, e);
    const std::string pct_text =
        std::string("; percentage from ") +
        (pct.from_soc ? "SMBus SOC" : "the voltage map (swings with load)") +
        (d.pro_charger_fresh && charger == PRO_CHARGER_ON_DOCK ? "; on the dock, charging" : "");
    e.finish(oc ? battery_.ok_message(b) + pct_text
                : "ok (no battery protection registers on this firmware" + pct_text + ")");
    return e;
  }

  ProDiagEntry thermal(const ProDiagInput &in) {
    ProDiagEntry e;
    e.name = entry_name("thermal");
    const ProBoardInfo &b = in.board;
    const bool cap = pro_cap2(b, ProBoardInfo::CAP2_I2C2_FAN);
    const ProDiagReport r = thermal_.update(in.now_s, b);
    const ProThermalConfig &c = thermal_.config();
    for (int i = 0; i < 2; i++) {
      e.add("temperature_" + std::to_string(i + 1) + "_c",
            b.temp[i] < 0 ? "" : ProThermalMonitor::temp_valid(b, i) ? std::to_string(b.temp[i]) : "not readable");
    }
    e.add("fan_duty_pct", ProThermalMonitor::duty_valid(b)
                              ? pro_fmt("%.0f", 100.0 * b.fan_duty / ProBoardInfo::FAN_DUTY_FULL)
                              : (b.fan_duty < 0 ? "" : "not readable"));
    e.add("fan_commanded_pct", b.fan_status < 0 ? ""
                               : pro_fmt("%.0f", 100.0 * ProThermalMonitor::commanded_duty(b) / ProBoardInfo::FAN_DUTY_FULL));
    e.add("fan_status", pro_hex(b.fan_status, 4));
    e.add("fan_below_command_s", pro_fmt("%.1f", thermal_.fan_low_s()));
    e.add("thermal_warn_c", pro_fmt("%.1f", c.warn_c));
    e.add("thermal_error_c", pro_fmt("%.1f", c.error_c));
    e.add("temperature_unit_note", "raw chip byte, 1 deg C per LSB (unverified)");
    for (int j : {0, 1, 2, 4}) {
      const std::string k = j == 0 ? "temp1" : j == 1 ? "temp2" : j == 2 ? "fan_duty" : "fan_ctrl";
      e.add("i2c2_" + k + "_timeouts", pro_num(ProI2c2Monitor::timeouts(b.i2c2_job[j])));
      e.add("i2c2_" + k + "_errors", pro_num(ProI2c2Monitor::errors(b.i2c2_job[j])));
    }
    e.add("i2c2_transactions", pro_num(b.i2c2_transactions));
    e.add("i2c2_tx_frozen_s", pro_fmt("%.1f", i2c2_.frozen_s()));
    e.add("i2c2_bus_stuck", cap ? pro_bool(i2c2_.stuck()) : "");
    if (!stale(in, e, "thermal")) {
      /* I2C2 bus stuck (heat test 2026-11-24): the fan chip and battery A share it */
      for (const auto &p : i2c2_report_.problems) {
        if (p.second.rfind("I2C2 bus stuck", 0) == 0) {
          e.raise(p.first, p.second, ProI2c2Monitor::STUCK_ACTION);
        }
      }
      /* rows 22, 23, 24 */
      for (const auto &p : r.problems) {
        if (p.first == PRO_DIAG_STALE) continue;
        std::string action = "stop, let it cool, check the ventilation";
        if (p.second.find("not readable") != std::string::npos) action = "check the board revision (sensor not fitted?)";
        if (p.second.find("fan commanded") != std::string::npos) action = "check the fan connector and that the fan turns";
        e.raise(p.first, p.second, action);
      }
      for (int j : {0, 1, 2, 4}) i2c2_items(j, e);
    }
    fw9_thermal(in, e);
    e.finish(cap ? "ok" : "ok (no temperature sensors on this firmware; FW 20007+)");
    return e;
  }

  ProDiagEntry safety(const ProDiagInput &in) {
    ProDiagEntry e;
    e.name = entry_name("safety");
    const robotData &d = in.data;
    const char *blocked = "none";
    switch (d.motion_blocked) {
      case MOTION_SOFT_ESTOP: blocked = "soft_estop"; break;
      case MOTION_VESC_STALE: blocked = "stale_vesc"; break;
      case MOTION_CMD_TIMEOUT: blocked = "cmd_timeout"; break;
      case MOTION_FIRMWARE: blocked = "firmware"; break;
      default: break;
    }
    e.add("soft_estop", pro_bool(in.estop));
    e.add("awaiting_release", pro_bool(in.awaiting_release));
    e.add("awaiting_zero_after_recovery", pro_bool(in.awaiting_zero_after_recovery));
    e.add("stall_hold", pro_bool(in.stall_hold));
    e.add("halted", pro_bool(in.halted));
    e.add("motion_blocked_by", blocked);
    e.add("cmd_age_ms", in.cmd_age_s < 0 ? "" : std::to_string(static_cast<long>(in.cmd_age_s * 1000.0)));
    e.add("cmd_vel_timeout_s", pro_fmt("%.2f", in.cmd_timeout_s));
    e.add("hardware_estop", "not visible to the driver");
    /* row 28 */
    if (in.estop) {
      e.raise(PRO_DIAG_WARN, "soft e-stop active (Cross); release with Circle, sticks centred",
              "release the soft e-stop when it is safe");
    }
    /* row 30 */
    if (in.awaiting_release) {
      e.raise(PRO_DIAG_WARN, "release refused: centre the sticks (commands ignored until then)",
              "centre the sticks or let go of the pad");
    }
    if (in.awaiting_zero_after_recovery) {
      e.raise(PRO_DIAG_WARN,
              "waiting for a zero command after link recovery (link loss or board restart): "
              "commands ignored until then",
              "centre the sticks or let go of the pad (a zero cmd_vel)");
    }
    /* row 29 */
    if (!in.estop && in.halted && in.cmd_age_s >= 0) {
      e.raise(PRO_DIAG_OK,
              "no velocity command for " + pro_fmt("%.1f", in.cmd_age_s) + " s -> halted (timeout " +
                  pro_fmt("%.1f", in.cmd_timeout_s) + " s)",
              "is the velocity publisher (teleop, Nav2) alive?");
    }
    e.finish(in.halted ? "idle" : "ok, driving");
    return e;
  }

  ProDiagEntry teleop(const ProDiagInput &in) {
    ProDiagEntry e;
    e.name = entry_name("teleop");
    const ProTeleopInfo &t = in.teleop;
    e.add("joy_topic", t.joy_topic);
    e.add("joy_publishers", t.checked ? std::to_string(t.joy_publishers) : "");
    e.add("joystick_devices", t.checked ? std::to_string(t.joystick_devices) : "");
    e.add("pad_battery_pct", t.pad_battery_pct < 0 ? "" : std::to_string(t.pad_battery_pct));
    e.add("pad_battery_status", t.pad_battery_status);
    e.add("pad_battery_warn_pct", std::to_string(config_.pad_battery_warn_pct));
    std::string ok = "ok";
    if (!t.checked) {
      ok = "not checked";
    } else if (t.joy_publishers == 0) {
      ok = "no teleop node on " + t.joy_topic + " (pad not in use)";
    } else {
      /* row 31 */
      if (t.joystick_devices == 0) {
        e.raise(PRO_DIAG_WARN, "pad not connected (no joystick device on this computer)",
                "turn the pad on (PS button) or pair it again");
      } else if (t.pad_battery_pct >= 0 && t.pad_battery_pct <= config_.pad_battery_warn_pct &&
                 t.pad_battery_status != "Charging" && t.pad_battery_status != "Full") {
        e.raise(PRO_DIAG_WARN, "pad battery " + std::to_string(t.pad_battery_pct) + " %",
                "charge the pad; a flat pad stops the robot");
      }
      ok = t.pad_battery_pct >= 0 ? "ok, pad connected, battery " + std::to_string(t.pad_battery_pct) + " %"
                                  : "ok, pad connected";
    }
    e.finish(ok);
    return e;
  }

  ProDiagEntry odometry(const ProDiagInput &in) {
    ProDiagEntry e;
    e.name = entry_name("odometry");
    const robotData &d = in.data;
    const double hz = odom_.rate();
    e.add("publish_hz", hz < 0 ? "" : pro_fmt("%.1f", hz));
    e.add("target_hz", pro_fmt("%.1f", in.odom_target_hz));
    e.add("rpm_age_ms", std::to_string(static_cast<long>(d.rpm_age_ms)));
    e.add("rpm_stale_ms", pro_fmt("%.0f", d.rpm_stale_ms));
    e.add("rpm_fresh", pro_bool(d.rpm_fresh));
    e.add("stale_rpm_skips", std::to_string(in.odom_stale_rpm_skips));
    e.add("stale_rpm_run", std::to_string(in.odom_stale_rpm_run));
    /* row 32 */
    if (link_lost(in)) {
      e.raise(PRO_DIAG_WARN, "odometry paused (link down)", "see rover_pro: link");
    } else if (!in.first_data_seen) {
      e.raise(PRO_DIAG_WARN, "odometry not started: no reply from the board yet", "see rover_pro: link");
    } else if (!in.fw.motion_allowed) {
      e.raise(PRO_DIAG_WARN, "odometry paused (firmware not identified or not supported)",
              "see rover_pro: firmware");
    } else if (in.odom_stale_rpm_run >= config_.odom_stale_run_warn) {
      e.raise(PRO_DIAG_WARN,
              "odometry paused: wheel RPM " + std::to_string(static_cast<long>(d.rpm_age_ms)) +
                  " ms old (limit " + pro_fmt("%.0f", d.rpm_stale_ms) + " ms)",
              "see rover_pro: polling (serial load, CPU)");
    }
    e.finish(hz < 0 ? "ok" : "ok, " + pro_fmt("%.0f", hz) + " Hz");
    return e;
  }

  ProDiagEntry polling(const ProDiagInput &in) {
    ProDiagEntry e;
    e.name = entry_name("polling");
    const double tx = tx_.rate();
    e.add("frame_hz_target", pro_fmt("%.1f", in.frame_hz_target));
    e.add("frame_hz", tx < 0 ? "" : pro_fmt("%.1f", tx));
    e.add("min_ratio", pro_fmt("%.2f", config_.poll_min_ratio));
    /* per group: the register furthest below its target */
    struct Worst {
      bool have = false;
      int reg = -1;
      double hz = 0, target = 0, ratio = 1e9;
    };
    std::map<int, Worst> worst;
    for (const auto &p : in.poll) {
      if (p.target_hz <= 0) continue;
      auto it = reg_rates_.find(p.reg);
      if (it == reg_rates_.end()) continue;
      /* a register needs a few target periods in the window to be judged */
      const double need = std::max(1.0, std::min(config_.poll_window_s, 3.0 / p.target_hz));
      if (it->second.span() + 1e-9 < need) continue;
      const double hz = it->second.rate(need);
      if (hz < 0) continue;
      Worst &w = worst[p.group];
      const double ratio = hz / p.target_hz;
      if (!w.have || ratio < w.ratio) w = {true, p.reg, hz, p.target_hz, ratio};
    }
    static const char *const label[] = {"RPM", "flipper", "current", "slow", "monitor", "telemetry"};
    for (int g = 0; g < ProPollScheduler::GROUP_COUNT; g++) {
      const std::string key = std::string("poll_") + ProPollScheduler::group_name(static_cast<ProPollScheduler::Group>(g));
      auto it = worst.find(g);
      if (it == worst.end()) {
        e.add(key + "_hz", "");
        e.add(key + "_target_hz", "");
        continue;
      }
      const Worst &w = it->second;
      e.add(key + "_hz", pro_fmt("%.1f", w.hz));
      e.add(key + "_target_hz", pro_fmt("%.1f", w.target));
      /* row 33 */
      if (w.ratio < config_.poll_min_ratio) {
        e.raise(PRO_DIAG_WARN,
                std::string(label[g]) + " " + pro_fmt("%.1f", w.hz) + " Hz (target " +
                    pro_fmt("%.1f", w.target) + ", reg " + std::to_string(w.reg) + ")",
                "serial load or CPU: check rover_pro: link for bad frames and the computer's load");
      }
    }
    if (!stale(in, e, "poll") && in.fw.state != ProFirmwareInfo::RESOLVED) {
      e.raise(PRO_DIAG_OK, "identifying the firmware: the poll plan starts after that", "");
    }
    e.finish(worst.empty() ? "ok (measuring)" : "ok");
    return e;
  }

  /* ---- FW 20009; values only on a 20009 board ---- */
  static std::string fw9_num(long v) { return v < 0 || v == 0x8000 ? std::string("") : std::to_string(v); }
  static bool fw9_ok(long v) { return v >= 0 && v != 0x8000; }

  void fw9_drive(const ProDiagInput &in, int side, ProDiagEntry &e) {
    const ProFw20009 &f = in.board.fw9;
    if (!f.present) return;
    const double t = in.now_s;
    if (fw9_ok(f.dir[side])) {
      diro_rate_[side].add(t, static_cast<double>(f.dir_changes[side]));
      glitch_rate_[side].add(t, static_cast<double>(f.dir_glitches[side]));
    }
    if (fw9_ok(f.kicks)) kick_rate_[side].add(t, static_cast<double>(f.kicks_total[side]));
    const double dr = diro_rate_[side].rate(2.0), gr = glitch_rate_[side].rate(2.0);
    e.add("diro_changes", std::to_string(f.dir_changes[side]));
    e.add("diro_changes_per_s", dr < 0 ? "" : pro_fmt("%.1f", dr));
    e.add("diro_glitches_forgiven", std::to_string(f.dir_glitches[side]));
    e.add("diro_glitches_per_s", gr < 0 ? "" : pro_fmt("%.1f", gr));
    e.add("breakaway_kicks", std::to_string(f.kicks_total[side]));
    e.add("tach_interval_probe", fw9_num(f.probe[side]));
    if (!live(in)) return;
    if (config_.fw9_diro_warn_hz > 0.0 && dr > config_.fw9_diro_warn_hz) {
      e.raise(PRO_DIAG_WARN,
              pro_fmt("%.1f", dr) + " speed-sensor direction changes per second (DIRO flicker: the "
                                    "speed reading can drop to 0 at low speed)",
              "FW 20009: CL_FLAGS bit 3 (dir_glitch) filters one-edge flicker; check the motor connector");
    }
  }

  void fw9_controller(const ProDiagInput &in, ProDiagEntry &e) {
    const ProBoardInfo &b = in.board;
    const ProFw20009 &f = b.fw9;
    if (!f.present) return;
    const long flags = b.param_count > 45 ? b.value[45] : -1;
    e.add("cl_flags", fw9_num(flags));
    e.add("cl_flags_bits", pro_cl_flag_names(flags));
    e.add("ff_voltage_scale", fw9_ok(f.ff_scale) && (f.ff_scale & (1 << 12))
                                  ? pro_fmt("%.3f", (f.ff_scale & 0xFFF) / 1000.0) : "");
    e.add("loop_samples_per_s", fw9_num(f.loop_samples));
    e.add("flipper_reversals_zero_first", fw9_num(f.flip_reversals));
    e.add("a3930_flags", pro_hex(fw9_ok(f.a3930) ? f.a3930 : -1, 4));
    e.add("a3930_flag_changes", fw9_num(f.a3930_changes));
    if (!live(in)) return;
    if (fw9_ok(f.ff_scale) && (f.ff_scale & (1 << 12)) && (f.ff_scale & ((1 << 13) | (1 << 14)))) {
      e.raise(PRO_DIAG_WARN,
              (f.ff_scale & (1 << 14)) ? "voltage feedforward: no valid battery voltage (scale held)"
                                       : "voltage feedforward scale clamped (battery voltage out of range)",
              "check the battery voltage reading (regs 24/26)");
    }
    if (flags >= 0 && (flags & PRO_CL_TIMER4_SCHED) && fw9_ok(f.loop_samples) && f.loop_samples < 95) {
      e.raise(PRO_DIAG_WARN, "control loop ran " + std::to_string(f.loop_samples) +
                                 " of 100 samples in the last second (Timer4 scheduling on)",
              "report it with a bag");
    }
    if (fw9_ok(f.a3930) && (f.a3930 & 0x0F00)) {
      e.raise(PRO_DIAG_WARN, "motor driver fault flag changed (" +
                                 std::string((f.a3930 & 0x0300) ? "M1" : "") +
                                 ((f.a3930 & 0x0300) && (f.a3930 & 0x0C00) ? "/" : "") +
                                 ((f.a3930 & 0x0C00) ? "M2" : "") + "), decoding pending",
              "note when it happened; check the motor wiring; report it with a bag");
    }
  }

  void fw9_battery(const ProDiagInput &in, ProDiagEntry &e) {
    const ProBoardInfo &b = in.board;
    const ProFw20009 &f = b.fw9;
    if (!f.present) return;
    const long path = fw9_ok(f.power_bus) ? (f.power_bus & 0x0F) : -1;
    e.add("boot_power_bus_path", path < 0 ? "" : ProFw20009::power_bus_path_name(path));
    e.add("boot_battery_name_a", ProFw20009::name_text(f.name_a));
    e.add("boot_battery_name_b", ProFw20009::name_text(f.name_b));
    e.add("soft_limit", fw9_ok(f.bil) ? ((f.bil & (1 << 11)) ? ((f.bil & (1 << 12)) ? "limiting" : "armed") : "off") : "");
    e.add("soft_limit_cap_duty", fw9_ok(f.bil) && (f.bil & (1 << 11)) ? std::to_string(f.bil & 0x7FF) : "");
    e.add("soft_limit_engagements", fw9_num(f.bil_count));
    // low-voltage derate, reg 131
    const bool lv = fw9_ok(f.lowv);
    e.add("lowv_derate", lv ? ((f.lowv & (1 << 10)) ? ((f.lowv & (1 << 11)) ? "derating" : "armed") : "off") : "");
    e.add("lowv_cap_duty", lv && (f.lowv & (1 << 10)) ? std::to_string(f.lowv & 0x3FF) : "");
    e.add("lowv_state", !lv ? "" : (f.lowv & (1 << 12)) ? "no_voltage" : (f.lowv & (1 << 13)) ? "below_floor"
                                 : (f.lowv & (1 << 14)) ? "below_start" : "ok");
    e.add("oc_counter_now", fw9_ok(f.oc_trace) ? std::to_string((f.oc_trace >> 8) & 0xFF) : "");
    e.add("oc_counter_max_seen", fw9_num(f.oc_trace_max));
    const long inj = fw9_ok(f.hook) ? (f.hook >> 2) & 0x3F : -1;
    e.add("test_hook", fw9_ok(f.hook) ? ((f.hook & 1) ? "UNLOCKED" : "locked") : "");
    e.add("test_hook_injections", fw9_num(inj));
    const bool injected = b.oc_trips > 0 && b.oc_context_valid && b.oc_last >= 0 &&
                          !(b.oc_last & 0x0300);
    e.add("last_trip_injected", b.oc_trips > 0 && b.oc_context_valid ? pro_bool(injected) : "");
    if (!live(in)) return;
    if (path == 7) {
      e.raise(PRO_DIAG_WARN, "battery not recognised at boot (power bus came up through the ~15 s "
                             "hybrid soft start)",
              "check the pack and its SMBus connection; boot_battery_name_* show what was read");
    }
    if (fw9_ok(f.bil) && (f.bil & (1 << 12))) {
      e.raise(PRO_DIAG_WARN, "battery soft limit active (drive capped at " + std::to_string(f.bil & 0x7FF) + ")",
              "reduce acceleration or the load");
    }
    if (f.oc_trace_max >= 8) {
      e.raise(PRO_DIAG_WARN, "close to a battery trip (overcurrent counter reached " +
                                 std::to_string(f.oc_trace_max) + " of 11)",
              "reduce acceleration or the load");
    }
    if (lv && (f.lowv & (1 << 11))) {
      e.raise(PRO_DIAG_WARN, "low battery: drive capped at " + std::to_string(f.lowv & 0x3FF) + " (low-voltage derate)",
              "charge or swap the battery");
    } else if (lv && (f.lowv & ((1 << 13) | (1 << 14)))) {
      e.raise(PRO_DIAG_WARN, std::string("low battery (") + ((f.lowv & (1 << 13)) ? "below 12.4 V" : "below 13.2 V") +
                                 " per section)", "charge or swap the battery");
    }
    if (fw9_ok(f.hook) && (f.hook & 1)) {
      e.raise(PRO_DIAG_WARN, "battery-trip test hook UNLOCKED (bench test; injections possible)",
              "only for bench tests; it locks itself after 60 s");
    }
    if (injected) {
      e.raise(PRO_DIAG_WARN, "the last battery trip was injected by the test hook (bench test)",
              "nothing to fix if this was a bench test; otherwise report it");
    }
  }

  void fw9_thermal(const ProDiagInput &in, ProDiagEntry &e) {
    const ProFw20009 &f = in.board.fw9;
    if (!f.present) return;
    e.add("fan_startup_status", pro_hex(fw9_ok(f.fan_boot) ? f.fan_boot : -1, 4));
    e.add("fan_startup", ProFw20009::fan_boot_names(fw9_ok(f.fan_boot) ? f.fan_boot : -1));
    e.add("fan_startup_retries", fw9_ok(f.fan_boot) ? std::to_string((f.fan_boot >> 8) & 0x07) : "");
    e.add("fan_late_burst", fw9_ok(f.fan_boot) ? ((f.fan_boot & ProFw20009::FB_LATE) ? "ran" : "not run") : "");
    e.add("fan_startup_wait_ms", fw9_ok(f.fan_boot) ? std::to_string(100 * ((f.fan_boot >> 12) & 0x07)) : "");
    // fan rotation from the tach, reg 159
    const bool ft = fw9_ok(f.fan_tach);
    e.add("fan_tach", ft ? std::to_string(f.fan_tach & 0xFF) : "");
    e.add("fan_rotation", !ft ? "" : (f.fan_tach & (1 << 13)) ? "NOT_SPINNING" : (f.fan_tach & (1 << 14)) ? "tach_unavailable"
                                   : (f.fan_tach & 0xFF) == 0 ? "unknown" : (f.fan_tach & 0xFF) == 0xFF ? "stopped" : "spinning");
    e.add("fan_boot_rotation_s", ft && ((f.fan_tach >> 8) & 0x0F) != 15 ? std::to_string((f.fan_tach >> 8) & 0x0F) : "");
    // MAX6615 reg 0x1C (D0..D5) read once at boot, for diagnosis only (meaning unconfirmed)
    e.add("fan_chip_reg1c", f.fan_reg1c >= 0 ? pro_hex(f.fan_reg1c, 2) : "");
    e.add("i2c2_bus_clears", fw9_num(f.i2c2_clears));
    e.add("i2c2_errors_total", fw9_num(f.i2c2_errors));
    e.add("i2c2_timeouts_total", fw9_num(f.i2c2_timeouts));
    e.add("i2c2_bus_state", pro_hex(fw9_ok(f.i2c2_bus) ? f.i2c2_bus : -1, 4));
    const bool th = fw9_ok(f.thermal);
    e.add("thermal_derate", th ? ((f.thermal & (1 << 11)) ? ((f.thermal & (1 << 12)) ? "derating" : "armed") : "off") : "");
    e.add("thermal_cap_duty", th && (f.thermal & (1 << 11)) ? std::to_string(f.thermal & 0x7FF) : "");
    e.add("thermal_effective_c", fw9_ok(f.thermal_t) && (f.thermal_t & 0xFF) != 0xFF ? std::to_string(f.thermal_t & 0xFF) : "");
    if (fw9_ok(f.i2c2_clears)) clears_rate_.add(in.now_s, static_cast<double>(f.i2c2_clears));
    if (!live(in)) return;
    if (fw9_ok(f.fan_boot) && (f.fan_boot & ProFw20009::FB_FAILED)) {
      e.raise(PRO_DIAG_ERROR, "fan start-up failed (reg 255): the fan chip did not take the start-up commands",
              "check the fan and its connector; power-cycle the main switch; report it");
    } else if (fw9_ok(f.fan_boot) && (f.fan_boot & ProFw20009::FB_MISMATCH)) {
      e.raise(PRO_DIAG_WARN, "fan start-up: a fan register read back differently (reg 255 MISMATCH)",
              "check that the fan turns; report it");
    }
    if (ft && (f.fan_tach & (1 << 13))) {
      e.raise(PRO_DIAG_ERROR, "fan NOT spinning: commanded >= 50 % for 10 s, tach stalled",
              "stop and let it cool; check the fan, its connector and its +12 V");
    }
    // reg 159 bit 14 = tach unavailable (stuck 0xFF at high duty, never a valid reading):
    // the fan's speed cannot be checked on this robot; that is not a fault, so the status stays OK
    // (shown as fan_rotation = tach_unavailable)
    if (ft && (f.fan_tach & (1 << 14)) && !(f.fan_tach & (1 << 13))) {
      e.raise(PRO_DIAG_OK, "fan speed reading unavailable (the fan's tach does not report; fan not monitored)",
              "nothing to do; listen for the fan at power-on");
    }
    if (fw9_ok(f.i2c2_bus) && (f.i2c2_bus & ProFw20009::BUS_FAN_LOST)) {
      e.raise(PRO_DIAG_ERROR, "fan controller unreachable (no cooling control)",
              "stop, let it cool, power-cycle the main switch; check the I2C2 wiring");
    }
    if (fw9_ok(f.i2c2_bus) && (f.i2c2_bus & (ProFw20009::BUS_SDA_STUCK | ProFw20009::BUS_SCL_STUCK))) {
      e.raise(PRO_DIAG_WARN, std::string("I2C2 ") + ((f.i2c2_bus & ProFw20009::BUS_SDA_STUCK) ? "SDA" : "SCL") +
                                 " line still low after a bus clear",
              "power-cycle the main switch; check the fan and battery-A connectors");
    }
    const double cr = clears_rate_.rate(30.0);
    if (cr > 0 && cr * 60.0 > config_.fw9_i2c2_clears_warn_per_min) {
      e.raise(PRO_DIAG_WARN, "I2C2 bus cleared " + pro_fmt("%.1f", cr * 60.0) + " times per minute",
              "check the fan and battery-A connectors");
    }
    if (th && (f.thermal & (1 << 13))) {
      e.raise(PRO_DIAG_ERROR, "thermal derate blind: no valid temperature, drive capped",
              "check the temperature sensors (rover_pro: thermal values)");
    } else if (th && (f.thermal & (1 << 12))) {
      e.raise(PRO_DIAG_WARN, "drive power limited to " + pro_fmt("%.0f", (f.thermal & 0x7FF) / 10.0) +
                                 " % (board " + (fw9_ok(f.thermal_t) ? std::to_string(f.thermal_t & 0xFF) : std::string("?")) + " deg C)",
              "stop, let it cool, check the ventilation");
    }
  }
  ProRateMeter diro_rate_[2] = {ProRateMeter(10.0), ProRateMeter(10.0)};
  ProRateMeter glitch_rate_[2] = {ProRateMeter(10.0), ProRateMeter(10.0)};
  ProRateMeter kick_rate_[2] = {ProRateMeter(10.0), ProRateMeter(10.0)};
  ProRateMeter clears_rate_{300.0};

  ProDiagConfig config_;
  ProRateMeter rx_bad_, rx_valid_, tx_, uart_err_, frame_rej_, odom_, tx_drop_;
  unsigned long tx_dropped_seen_ = 0, tx_errors_seen_ = 0;
  double tx_drop_last_s_ = -1, tx_error_last_s_ = -1;
  std::map<int, ProRateMeter> reg_rates_;
  unsigned long poll_generation_ = 0;
  ProHoldTimer sat_timer_[2];
  double flip_ref_t_ = -1;
  double flip_ref_angle_ = 0;
  double flip_ref_cmd_ = 0;
  long first_resets_ = -1;
  bool have_offset_ = false;
  double clock_offset_ = 0;
  unsigned long clock_jumps_ = 0;
  double last_jump_s_ = 0;
  double last_jump_at_ = -1e9;
  ProThermalMonitor thermal_;
  ProBatteryTripMonitor battery_;
  ProI2c2Monitor i2c2_;
  ProDiagReport i2c2_report_;
  ProBatterySoc soc_;
};

/* ---- host checks ---- */

/*
 * Other processes that have device open (row 34). device may be a symlink
 * (/dev/rover-pro); exclude_pid is left out (the driver itself). Processes
 * of other users are only visible to root.
 */
inline std::vector<ProPortUser> pro_port_users(const std::string &device, long exclude_pid,
                                               const std::string &proc_root = "/proc") {
  std::vector<ProPortUser> out;
  char resolved[PATH_MAX];
  if (device.empty() || !realpath(device.c_str(), resolved)) return out;
  const std::string target = resolved;
  DIR *proc = opendir(proc_root.c_str());
  if (!proc) return out;
  while (dirent *p = readdir(proc)) {
    const std::string name = p->d_name;
    if (name.empty() || name.find_first_not_of("0123456789") != std::string::npos) continue;
    const long pid = std::stol(name);
    if (pid == exclude_pid) continue;
    const std::string fd_dir = proc_root + "/" + name + "/fd";
    DIR *fds = opendir(fd_dir.c_str());
    if (!fds) continue;  // gone, or another user's
    bool found = false;
    while (dirent *f = readdir(fds)) {
      if (f->d_name[0] == '.') continue;
      char link[PATH_MAX];
      const std::string path = fd_dir + "/" + f->d_name;
      const ssize_t n = readlink(path.c_str(), link, sizeof(link) - 1);
      if (n <= 0) continue;
      link[n] = 0;
      if (target == link) {
        found = true;
        break;
      }
    }
    closedir(fds);
    if (!found) continue;
    ProPortUser u;
    u.pid = pid;
    std::ifstream comm(proc_root + "/" + name + "/comm");
    std::getline(comm, u.comm);
    std::ifstream cmd(proc_root + "/" + name + "/cmdline", std::ios::binary);
    std::string line((std::istreambuf_iterator<char>(cmd)), std::istreambuf_iterator<char>());
    for (auto &c : line) {
      if (c == '\0') c = ' ';
    }
    while (!line.empty() && line.back() == ' ') line.pop_back();
    u.cmdline = line;
    out.push_back(u);
  }
  closedir(proc);
  std::sort(out.begin(), out.end(), [](const ProPortUser &a, const ProPortUser &b) { return a.pid < b.pid; });
  return out;
}

/*
 * Pad state from sysfs (row 31): joystick devices (class/input/js*) and the
 * PlayStation pad battery (hid-playstation: class/power_supply/
 * ps-controller-battery-*). joy_publishers is filled by the caller.
 */
inline void pro_read_pad(ProTeleopInfo &t, const std::string &sys_root = "/sys") {
  t.joystick_devices = 0;
  t.pad_battery_pct = -1;
  t.pad_battery_status.clear();
  if (DIR *d = opendir((sys_root + "/class/input").c_str())) {
    while (dirent *e = readdir(d)) {
      if (std::string(e->d_name).rfind("js", 0) == 0) t.joystick_devices++;
    }
    closedir(d);
  }
  const std::string ps = sys_root + "/class/power_supply";
  if (DIR *d = opendir(ps.c_str())) {
    std::vector<std::string> names;
    while (dirent *e = readdir(d)) {
      const std::string n = e->d_name;
      if (n.rfind("ps-controller-battery-", 0) == 0) names.push_back(n);
    }
    closedir(d);
    std::sort(names.begin(), names.end());
    if (!names.empty()) {
      std::ifstream cap(ps + "/" + names[0] + "/capacity");
      int pct = -1;
      if (cap >> pct) t.pad_battery_pct = pct;
      std::ifstream st(ps + "/" + names[0] + "/status");
      std::getline(st, t.pad_battery_status);
    }
  }
}

}  // namespace RoverRobotics
