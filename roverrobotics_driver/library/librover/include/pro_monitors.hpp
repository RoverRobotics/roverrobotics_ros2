#pragma once
/*
 * Rover Pro drivetrain monitors with no I/O, so they can be unit-tested:
 *  - ProTrackingMonitor: per side, does the measured track speed follow the
 *    commanded one (tracking), and does a track that is told to move move at
 *    all (stall: blocked track, or the open-loop dead band)?
 *  - pro_nav2_publishers(): which publishers of a velocity topic look like
 *    Nav2 nodes.
 *  - FW 20007 board monitors on ProBoardInfo: ProThermalMonitor (fan chip
 *    temperatures and fan duty), ProBatteryTripMonitor (battery-overcurrent
 *    back-off and log), ProI2c2Monitor (I2C2 job counters).
 * All only report; the driver decides what to do with the result.
 */
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "protocol_pro.hpp"

namespace RoverRobotics {

struct ProMonitorConfig {
  /* tracking: |measured - commanded| > max(abs, rel x |commanded|) for > time */
  double tracking_abs_mps = 0.1;
  double tracking_rel = 0.3;
  double tracking_time_s = 1.0;
  /* stall: |commanded| > min_cmd and |measured| < max_meas for > time */
  double stall_min_cmd_mps = 0.05;
  double stall_max_meas_mps = 0.02;
  double stall_time_s = 1.5;
  /* after a command change the track needs time to get there: the timers do
   * not count (a condition that still holds is kept, one that no longer holds
   * clears) until the command has stayed within half the tracking band of its
   * new value for this long */
  double settle_s = 0.5;

  /* non-finite or negative values fall back to the default; one line each */
  std::vector<std::string> validate() {
    std::vector<std::string> out;
    const ProMonitorConfig d;
    auto fix = [&out](double &v, double def, const char *name) {
      if (!std::isfinite(v) || v < 0.0) {
        out.push_back(std::string(name) + " must be a finite number >= 0: using " +
                      std::to_string(def));
        v = def;
      }
    };
    fix(tracking_abs_mps, d.tracking_abs_mps, "tracking_abs_mps");
    fix(tracking_rel, d.tracking_rel, "tracking_rel");
    fix(tracking_time_s, d.tracking_time_s, "tracking_time_s");
    fix(stall_min_cmd_mps, d.stall_min_cmd_mps, "stall_min_cmd_mps");
    fix(stall_max_meas_mps, d.stall_max_meas_mps, "stall_max_meas_mps");
    fix(stall_time_s, d.stall_time_s, "stall_time_s");
    fix(settle_s, d.settle_s, "monitor_settle_s");
    return out;
  }
  double band(double commanded) const {
    return std::max(tracking_abs_mps, tracking_rel * std::fabs(commanded));
  }
};

struct ProSideMonitor {
  bool tracking = false;    // tracking error held for longer than tracking_time_s
  double tracking_s = 0.0;  // how long the error has been over the band
  bool stall = false;       // stall held for longer than stall_time_s
  double stall_s = 0.0;
  bool settling = false;    // within settle_s of a command change
  double commanded = 0.0;   // last sample, m/s
  double measured = 0.0;
  double error = 0.0;       // measured - commanded
};

class ProTrackingMonitor {
 public:
  struct Events {
    bool tracking_started[2] = {false, false};
    bool stall_started[2] = {false, false};
    bool any() const {
      return tracking_started[0] || tracking_started[1] || stall_started[0] ||
             stall_started[1];
    }
  };

  void set_config(const ProMonitorConfig &config) { config_ = config; }
  const ProMonitorConfig &config() const { return config_; }

  /*
   * One sample. t_s: monotonic time in seconds. commanded/measured: per side
   * (0 left, 1 right) in m/s, the command after the driver's ramps. valid:
   * the sample means something (link up, board ready, not e-stopped, command
   * stream alive, fresh RPM); an invalid sample clears everything.
   */
  Events update(double t_s, const double commanded[2], const double measured[2],
                bool valid) {
    Events ev;
    if (!valid || !std::isfinite(t_s)) {
      reset();
      return ev;
    }
    const double dt = have_t_ ? std::min(std::max(t_s - last_t_, 0.0), MAX_STEP_S_) : 0.0;
    have_t_ = true;
    last_t_ = t_s;
    active_ = true;
    for (int i = 0; i < 2; i++) {
      ProSideMonitor &s = side_[i];
      const double cmd = commanded[i];
      const double meas = measured[i];
      if (!std::isfinite(cmd) || !std::isfinite(meas)) {
        s = ProSideMonitor{};
        have_anchor_[i] = false;
        continue;
      }
      s.commanded = cmd;
      s.measured = meas;
      s.error = meas - cmd;
      if (!have_anchor_[i] || std::fabs(cmd - anchor_[i]) > 0.5 * config_.band(anchor_[i])) {
        // the first sample counts as a change: the track may still be getting there
        have_anchor_[i] = true;
        anchor_[i] = cmd;
        changed_t_[i] = t_s;
      }
      s.settling = t_s - changed_t_[i] < config_.settle_s;
      // while settling a condition that still holds is held (not counted);
      // one that no longer holds clears as usual
      const double step = s.settling ? 0.0 : dt;
      if (std::fabs(s.error) > config_.band(cmd)) {
        s.tracking_s += step;
      } else {
        s.tracking_s = 0.0;
      }
      const bool tracking = s.tracking_s > config_.tracking_time_s;
      ev.tracking_started[i] = tracking && !s.tracking;
      s.tracking = tracking;
      if (std::fabs(cmd) > config_.stall_min_cmd_mps &&
          std::fabs(meas) < config_.stall_max_meas_mps) {
        s.stall_s += step;
      } else {
        s.stall_s = 0.0;
      }
      const bool stall = s.stall_s > config_.stall_time_s;
      ev.stall_started[i] = stall && !s.stall;
      s.stall = stall;
    }
    return ev;
  }

  void reset() {
    side_[0] = side_[1] = ProSideMonitor{};
    have_anchor_[0] = have_anchor_[1] = false;
    have_t_ = false;
    active_ = false;
  }

  const ProSideMonitor &side(int i) const { return side_[i ? 1 : 0]; }
  /* false while the samples are not valid (stopped, link down, ...) */
  bool active() const { return active_; }

 private:
  /* a late sample (busy executor) never counts as more than this */
  static constexpr double MAX_STEP_S_ = 0.25;
  ProMonitorConfig config_;
  ProSideMonitor side_[2];
  double anchor_[2] = {0.0, 0.0};
  double changed_t_[2] = {0.0, 0.0};
  bool have_anchor_[2] = {false, false};
  double last_t_ = 0.0;
  bool have_t_ = false;
  bool active_ = false;
};

/*
 * The publishers in node_names (fully qualified, "/ns/name" or "/name") whose
 * node name contains one of the patterns. Empty patterns are skipped; the
 * result keeps the input order with duplicates removed.
 */
inline std::vector<std::string> pro_nav2_publishers(
    const std::vector<std::string> &node_names, const std::vector<std::string> &patterns) {
  std::vector<std::string> out;
  for (const auto &node : node_names) {
    const size_t slash = node.find_last_of('/');
    const std::string base = slash == std::string::npos ? node : node.substr(slash + 1);
    for (const auto &p : patterns) {
      if (p.empty() || base.find(p) == std::string::npos) continue;
      if (std::find(out.begin(), out.end(), node) == out.end()) out.push_back(node);
      break;
    }
  }
  return out;
}

/* ---- FW 20007 board monitors (reg 100 bits 9 and 10) ---- */

/* levels as in diagnostic_msgs/DiagnosticStatus */
enum ProDiagLevel { PRO_DIAG_OK = 0, PRO_DIAG_WARN = 1, PRO_DIAG_ERROR = 2, PRO_DIAG_STALE = 3 };

/* a status level and its problems, the worst first */
struct ProDiagReport {
  int level = PRO_DIAG_OK;
  std::vector<std::pair<int, std::string>> problems;
  void raise(int l, const std::string &what) {
    level = std::max(level, l);
    problems.push_back({l, what});
  }
  /* "; "-joined, ERROR items before WARN items; "" when there is none */
  std::string message() const {
    std::string out;
    for (int l = PRO_DIAG_STALE; l >= PRO_DIAG_WARN; l--) {
      for (const auto &p : problems) {
        if (p.first != l) continue;
        out += (out.empty() ? "" : "; ") + p.second;
      }
    }
    return out;
  }
};

inline bool pro_cap2(const ProBoardInfo &b, long bit) {
  return b.applicable && b.caps2 > 0 && b.caps2 != 0x8000 && (b.caps2 & bit);
}

struct ProThermalConfig {
  double warn_c = 45.0;        // hottest valid temperature input at or above: WARN
  double error_c = 55.0;       // ... ERROR
  double fan_fault_s = 10.0;   // fan below its commanded duty and not rising for longer: ERROR
                               // (the fan chip ramps its duty: 29 -> 35 % in 3-4 s seen on the bench)
  double fan_tolerance = 24;   // duty steps (240 = 100 %) the fan may be below it
  /* non-finite, negative or error_c < warn_c fall back to the defaults */
  std::vector<std::string> validate() {
    std::vector<std::string> out;
    const ProThermalConfig d;
    auto fix = [&out](double &v, double def, const char *name) {
      if (!std::isfinite(v) || v < 0.0) {
        out.push_back(std::string(name) + " must be a finite number >= 0: using " +
                      std::to_string(def));
        v = def;
      }
    };
    fix(warn_c, d.warn_c, "thermal_warn_c");
    fix(error_c, d.error_c, "thermal_error_c");
    fix(fan_fault_s, d.fan_fault_s, "fan_fault_s");
    if (error_c < warn_c) {
      out.push_back("thermal_error_c is below thermal_warn_c: using 45 / 55");
      warn_c = d.warn_c;
      error_c = d.error_c;
    }
    return out;
  }
};

/*
 * Fan chip (MAX6615) temperatures and fan, regs 215..221 and 48:
 *  - a temperature input that does not read (0x00FF or its reg 221 valid bit
 *    clear) is WARN "not readable (not fitted?)";
 *  - the hottest readable input >= error_c is ERROR, >= warn_c WARN;
 *  - the fan below its commanded duty (manual mode: reg 221 bits 8..14; a host
 *    or motion floor that is active while the chip is still automatic: the
 *    floor) by more than fan_tolerance for fan_fault_s is ERROR.
 * The temperatures are the chip's raw bytes, 1 deg C per LSB as the firmware
 * uses them (not yet checked against a thermometer).
 */
class ProThermalMonitor {
 public:
  void set_config(const ProThermalConfig &c) { config_ = c; }
  const ProThermalConfig &config() const { return config_; }

  static bool temp_valid(const ProBoardInfo &b, int i) {
    const long t = b.temp[i];
    if (t < 0 || t == ProBoardInfo::REG_INVALID_BYTE || t > 0xFF) return false;
    const long flags = b.fan_status;
    if (flags >= 0 && !(flags & (i ? ProBoardInfo::FAN_T2_VALID : ProBoardInfo::FAN_T1_VALID))) {
      return false;
    }
    return true;
  }
  static bool duty_valid(const ProBoardInfo &b) {
    return b.fan_duty >= 0 && b.fan_duty <= ProBoardInfo::FAN_DUTY_FULL &&
           (b.fan_status < 0 || (b.fan_status & ProBoardInfo::FAN_DUTY_VALID));
  }
  /* the duty the fan should be at least at, 0..240; 0 = automatic, no floor */
  static long commanded_duty(const ProBoardInfo &b) {
    const long flags = b.fan_status;
    if (flags < 0) return 0;
    if (flags & ProBoardInfo::FAN_MANUAL) return ((flags >> 8) & 0x7F) * 2;
    long floor = 0;
    if ((flags & ProBoardInfo::FAN_HOST_FLOOR) && b.fan_host_floor > 0) {
      floor = std::min(b.fan_host_floor, ProBoardInfo::FAN_DUTY_FULL);
    }
    if ((flags & ProBoardInfo::FAN_MOTION_FLOOR) && b.param_count > 31 && b.value[31] > 0) {
      floor = std::max(floor, std::min(b.value[31], ProBoardInfo::FAN_DUTY_FULL));
    }
    return floor;
  }

  ProDiagReport update(double t_s, const ProBoardInfo &b) {
    ProDiagReport r;
    if (!pro_cap2(b, ProBoardInfo::CAP2_I2C2_FAN)) {
      reset();
      return r;
    }
    if (!b.link_up) {
      reset();
      r.raise(PRO_DIAG_STALE, "no thermal data: link down");
      return r;
    }
    char text[160];
    long hottest = -1;
    for (int i = 0; i < 2; i++) {
      if (b.temp[i] < 0) continue;  // not read yet
      if (!temp_valid(b, i)) {
        std::snprintf(text, sizeof(text), "temperature %d not readable (not fitted?)", i + 1);
        r.raise(PRO_DIAG_WARN, text);
        continue;
      }
      hottest = std::max(hottest, b.temp[i]);
    }
    const double duty_pct =
        duty_valid(b) ? 100.0 * b.fan_duty / ProBoardInfo::FAN_DUTY_FULL : -1.0;
    if (hottest >= 0 && (hottest >= config_.error_c || hottest >= config_.warn_c)) {
      const bool error = hottest >= config_.error_c;
      if (duty_pct >= 0) {
        std::snprintf(text, sizeof(text), "board %ld deg C (%s at %.0f), fan %.0f %%", hottest,
                      error ? "ERROR" : "WARN", error ? config_.error_c : config_.warn_c,
                      duty_pct);
      } else {
        std::snprintf(text, sizeof(text), "board %ld deg C (%s at %.0f), fan duty unknown",
                      hottest, error ? "ERROR" : "WARN",
                      error ? config_.error_c : config_.warn_c);
      }
      r.raise(error ? PRO_DIAG_ERROR : PRO_DIAG_WARN, text);
    }
    const long want = commanded_duty(b);
    if (want > 0 && duty_valid(b) && b.fan_duty + config_.fan_tolerance < want) {
      // a fan that is still ramping up toward the command is working: restart the clock
      // every time the chip duty has risen by a few steps since the last reference
      if (fan_low_since_ < 0 || b.fan_duty >= fan_low_ref_duty_ + 3) {
        fan_low_since_ = t_s;
        fan_low_ref_duty_ = b.fan_duty;
      }
    } else {
      fan_low_since_ = -1;
    }
    fan_low_s_ = fan_low_since_ < 0 ? 0.0 : t_s - fan_low_since_;
    if (fan_low_since_ >= 0 && fan_low_s_ >= config_.fan_fault_s) {
      std::snprintf(text, sizeof(text),
                    "fan commanded %.0f %%, chip stuck at %.0f %% for %.0f s (fan connector?)",
                    100.0 * want / ProBoardInfo::FAN_DUTY_FULL, duty_pct, fan_low_s_);
      r.raise(PRO_DIAG_ERROR, text);
    }
    return r;
  }
  void reset() {
    fan_low_since_ = -1;
    fan_low_ref_duty_ = 0;
    fan_low_s_ = 0.0;
  }
  /* how long the fan has been below its commanded duty, s */
  double fan_low_s() const { return fan_low_s_; }

 private:
  ProThermalConfig config_;
  double fan_low_since_ = -1;
  long fan_low_ref_duty_ = 0;
  double fan_low_s_ = 0.0;
};

/*
 * Battery-overcurrent back-off (regs 225, 243, 112 bit 14) and its log:
 *  - latched (reg 243 state 3 or reg 112 bit 14) is ERROR "battery overcurrent
 *    latched - send zero velocity to clear";
 *  - a trip the driver saw happen (reg 225 went up) is WARN for warn_hold_s,
 *    with the last-trip context; so is a back-off in progress (trip active,
 *    hold-off, ramp-back).
 * Trips counted before the first sample are shown, not warned about.
 */
class ProBatteryTripMonitor {
 public:
  static constexpr const char *LATCHED_MESSAGE =
      "battery overcurrent latched — send zero velocity to clear";
  double warn_hold_s = 30.0;

  static bool latched(const ProBoardInfo &b) {
    const bool state = b.oc_backoff >= 0 && (b.oc_backoff & 0xFF) == ProBoardInfo::OC_LATCHED;
    const bool bit = b.faults_live >= 0 && b.faults_live != 0x8000 &&
                     (b.faults_live & ProBoardInfo::LF_OC_LATCH);
    return state || bit;
  }

  ProDiagReport update(double t_s, const ProBoardInfo &b) {
    ProDiagReport r;
    if (!pro_cap2(b, ProBoardInfo::CAP2_BAT_OC_LOG)) {
      reset();
      return r;
    }
    if (!b.link_up) {
      r.raise(PRO_DIAG_STALE, "no battery protection data: link down");
      return r;
    }
    if (b.oc_trips >= 0) {
      if (last_ < 0 || b.oc_trips < last_) {
        last_ = b.oc_trips;  // first sample, or the board restarted
      } else if (b.oc_trips > last_) {
        new_trips_ += b.oc_trips - last_;
        last_ = b.oc_trips;
        last_new_s_ = t_s;
      }
    }
    if (latched(b)) r.raise(PRO_DIAG_ERROR, LATCHED_MESSAGE);
    const long state = b.oc_backoff >= 0 ? (b.oc_backoff & 0xFF) : -1;
    const long window = b.oc_backoff >= 0 ? ((b.oc_backoff >> 8) & 0xFF) : 0;
    char text[200];
    if (state == ProBoardInfo::OC_TRIP || state == ProBoardInfo::OC_HOLDOFF ||
        state == ProBoardInfo::OC_RAMP_BACK) {
      std::snprintf(text, sizeof(text), "battery overcurrent back-off: %s (%ld trips in window)",
                    ProBoardInfo::oc_state_name(state), window);
      r.raise(PRO_DIAG_WARN, text);
    }
    if (last_new_s_ >= 0 && t_s - last_new_s_ < warn_hold_s) {
      std::string side;
      if (b.oc_context_valid && b.oc_last >= 0) {
        if (b.oc_last & 0x100) side += "A";
        if (b.oc_last & 0x200) side += side.empty() ? "B" : "+B";
      }
      if (b.oc_context_valid) {
        std::snprintf(text, sizeof(text),
                      "battery overcurrent trip #%ld (side %s, drive mode %ld, effort %ld/%ld); "
                      "reduce acceleration or load",
                      b.oc_trips, side.empty() ? "?" : side.c_str(), b.oc_last & 0xFF,
                      b.oc_effort[0], b.oc_effort[1]);
      } else {
        std::snprintf(text, sizeof(text),
                      "battery overcurrent trip #%ld; reduce acceleration or load", b.oc_trips);
      }
      r.raise(PRO_DIAG_WARN, text);
    }
    return r;
  }
  void reset() {
    last_ = -1;
    last_new_s_ = -1;
  }
  /* trips counted while this monitor watched (since the driver started) */
  long new_trips() const { return new_trips_; }
  /* the OK-level message: agrees with the trip counts (the driver's and the
   * board's reg 225) instead of always claiming "no trip" */
  std::string ok_message(const ProBoardInfo &b) const {
    char text[200];
    const long board = b.oc_trips;
    if (new_trips_ > 0) {
      char ago[48] = "";
      if (b.oc_since_s >= 0) std::snprintf(ago, sizeof(ago), ", last %.0f s ago", b.oc_since_s);
      std::snprintf(text, sizeof(text),
                    "ok now; %ld overcurrent trip%s since the driver started (%ld since the board "
                    "started%s)",
                    new_trips_, new_trips_ == 1 ? "" : "s", std::max(board, new_trips_), ago);
    } else if (board > 0) {
      char ago[48] = "";
      if (b.oc_since_s >= 0) std::snprintf(ago, sizeof(ago), ", last %.0f s ago", b.oc_since_s);
      std::snprintf(text, sizeof(text),
                    "ok now; no overcurrent trip since the driver started, but %ld since the board "
                    "started%s",
                    board, ago);
    } else {
      std::snprintf(text, sizeof(text), "ok, no overcurrent trip%s",
                    board == 0 ? " since the board started" : " since the driver started");
    }
    return text;
  }

 private:
  long last_ = -1;
  long new_trips_ = 0;
  double last_new_s_ = -1;
};

/*
 * I2C2 job counters (regs 205..213: hi timeouts, saturating at 127; lo
 * NACK/collision errors, saturating at 255): WARN for rise_hold_s after a
 * job's counters went up. Counts from before the first sample are shown,
 * not warned about.
 *
 * Bus stuck (seen in a heat test, 2026-11-24): the completed
 * transaction counter (reg 203) reads the same value over fresh reads for
 * stuck_s or longer while the job counters keep rising (or sit saturated):
 * ERROR "I2C2 bus stuck". A slave holding SDA low; temperatures, fan duty and
 * battery A SOC are then unreadable, and only a power cycle of the main switch
 * clears it (a soft reset, cmd 230, does not). A healthy bus completes
 * 33-39 transactions/s, so reg 203 moves between any two 1 Hz reads.
 */
class ProI2c2Monitor {
 public:
  static constexpr const char *STUCK_ACTION =
      "power cycle the main switch; a soft reset does not clear it";
  double rise_hold_s = 30.0;
  double stuck_s = 5.0;
  static long timeouts(long v) { return v < 0 ? -1 : (v >> 8) & 0x7F; }
  static long errors(long v) { return v < 0 ? -1 : v & 0xFF; }

  ProDiagReport update(double t_s, const ProBoardInfo &b) {
    ProDiagReport r;
    if (!pro_cap2(b, ProBoardInfo::CAP2_I2C2_FAN)) {
      reset();
      return r;
    }
    if (!b.link_up) {
      r.raise(PRO_DIAG_STALE, "no I2C2 data: link down");
      return r;
    }
    update_stuck(t_s, b);
    if (stuck_) {
      char text[220];
      std::snprintf(text, sizeof(text),
                    "I2C2 bus stuck: transaction counter frozen at %ld for %.0f s while the "
                    "device errors climb (temperatures, fan duty and battery A SOC unreadable)",
                    tx_, frozen_s_);
      r.raise(PRO_DIAG_ERROR, text);
    }
    for (int j = 0; j < ProBoardInfo::I2C2_JOBS; j++) {
      Job &s = job_[j];
      const long v = b.i2c2_job[j];
      if (v < 0) continue;
      const long t = timeouts(v);
      const long e = errors(v);
      if (s.t < 0 || t < s.t || e < s.e) {
        s.t = t;  // first sample, or the board restarted
        s.e = e;
        s.rise_s = -1;
        s.dt = s.de = 0;
      } else if (t > s.t || e > s.e) {
        if (s.rise_s < 0 || t_s - s.rise_s >= rise_hold_s) s.dt = s.de = 0;
        s.dt += t - s.t;
        s.de += e - s.e;
        s.t = t;
        s.e = e;
        s.rise_s = t_s;
      }
      if (s.rise_s >= 0 && t_s - s.rise_s < rise_hold_s) {
        char text[200];
        std::snprintf(text, sizeof(text), "%s: %ld timeouts, %ld NACK/collision errors (+%ld/+%ld)%s",
                      ProBoardInfo::i2c2_job_name(j), t, e, s.dt, s.de,
                      (t >= 127 || e >= 255) ? " (counter saturated)" : "");
        r.raise(PRO_DIAG_WARN, text);
      }
    }
    return r;
  }
  void reset() {
    for (auto &s : job_) s = Job{};
    clear_stuck();
  }
  /* the bus-stuck state of the last update */
  bool stuck() const { return stuck_; }
  /* how long reg 203 has read the same value, s (0 while it moves) */
  double frozen_s() const { return frozen_s_; }

 private:
  void clear_stuck() {
    tx_ = -1;
    tx_reads_ = 0;
    frozen_reads_ = 0;
    frozen_since_ = -1;
    fail_at_freeze_ = 0;
    frozen_s_ = 0.0;
    stuck_ = false;
  }
  void update_stuck(double t_s, const ProBoardInfo &b) {
    long fail = 0;
    bool saturated = false;
    for (long v : b.i2c2_job) {
      if (v < 0) continue;
      fail += timeouts(v) + errors(v);
      if (timeouts(v) >= 127 || errors(v) >= 255) saturated = true;
    }
    if (!b.ready || b.i2c2_transactions < 0) {
      // a restarting board, or no counter: nothing to judge
      clear_stuck();
      return;
    }
    if (b.i2c2_tx_reads != tx_reads_) {  // a fresh reg 203 sample
      tx_reads_ = b.i2c2_tx_reads;
      if (b.i2c2_transactions != tx_) {
        tx_ = b.i2c2_transactions;
        frozen_since_ = t_s;
        frozen_reads_ = 0;
        fail_at_freeze_ = fail;
      } else {
        frozen_reads_++;
      }
    }
    if (fail < fail_at_freeze_) fail_at_freeze_ = fail;  // counters reset (board restart)
    frozen_s_ = (frozen_reads_ >= 2 && frozen_since_ >= 0) ? t_s - frozen_since_ : 0.0;
    stuck_ = frozen_reads_ >= 2 && frozen_s_ >= stuck_s &&
             (fail > fail_at_freeze_ || saturated);
  }

  long tx_ = -1;                // reg 203 value being watched
  unsigned long tx_reads_ = 0;  // b.i2c2_tx_reads of the last sample
  int frozen_reads_ = 0;        // fresh samples since it last changed
  double frozen_since_ = -1;    // when it took this value
  long fail_at_freeze_ = 0;     // sum of the job counters then
  double frozen_s_ = 0.0;
  bool stuck_ = false;
  struct Job {
    long t = -1, e = -1;  // last counts
    double rise_s = -1;   // last time they went up
    long dt = 0, de = 0;  // increases within the hold
  };
  Job job_[ProBoardInfo::I2C2_JOBS];
};

/*
 * Battery percentage for BatteryState: the packs' own SMBus
 * RelativeStateOfCharge (regs 34 / 36, polled from FW 20007) when valid, the
 * reg 24 voltage map only when neither is. The voltage map swings with load
 * (6-89 % in the 2026-11-24 heat test against SOC 97/100 at rest).
 *  - a SOC is valid at 0..100 % and read within max_age_ms;
 *  - battery A (I2C2) keeps its last good value while that bus fails, so it
 *    is not used while ProI2c2Monitor reports the bus stuck;
 *  - both valid: their mean (two packs in parallel); one valid: that one.
 */
struct ProBatteryPercent {
  double percent = 0.0;
  bool from_soc = false;
  long soc[2] = {-1, -1};       // the valid SOCs used, % (-1 = not used)
  std::string source;           // "smbus_soc_a+b", "smbus_soc_a", "smbus_soc_b", "voltage_reg24"
  std::string detail;           // one line for diagnostics and the log
};

class ProBatterySoc {
 public:
  long max_age_ms = 10000;
  static bool soc_valid(long v) { return v >= 0 && v <= 100; }

  /* voltage_percent: the reg 24 map, used when no SOC is valid */
  ProBatteryPercent update(double t_s, const ProBoardInfo &b, double voltage_percent) {
    ProBatteryPercent p;
    const bool cap = pro_cap2(b, ProBoardInfo::CAP2_I2C2_FAN);
    bus_.update(t_s, b);
    bool ok[2] = {false, false};
    std::string why[2];
    for (int i = 0; i < 2; i++) {
      const long v = b.soc[i];
      const long age = b.soc_age_ms[i];
      if (!cap) {
        why[i] = "not on this firmware (FW 20007+)";
      } else if (v < 0 || age < 0) {
        why[i] = "not read yet";
      } else if (!soc_valid(v)) {
        why[i] = "no valid read (" + std::to_string(v) + ")";
      } else if (age > max_age_ms) {
        why[i] = "stale (" + std::to_string(age / 1000) + " s old)";
      } else if (i == 0 && bus_.stuck()) {
        why[i] = "I2C2 bus stuck, last value kept";
      } else {
        ok[i] = true;
      }
    }
    char text[200];
    if (ok[0] || ok[1]) {
      p.from_soc = true;
      double sum = 0;
      int n = 0;
      for (int i = 0; i < 2; i++) {
        if (!ok[i]) continue;
        p.soc[i] = b.soc[i];
        sum += b.soc[i];
        n++;
      }
      p.percent = sum / n;
      p.source = ok[0] && ok[1] ? "smbus_soc_a+b" : ok[0] ? "smbus_soc_a" : "smbus_soc_b";
      if (ok[0] && ok[1]) {
        std::snprintf(text, sizeof(text), "SMBus SOC: A %ld %%, B %ld %% (mean %.0f %%)",
                      b.soc[0], b.soc[1], p.percent);
      } else {
        const int u = ok[0] ? 0 : 1;
        std::snprintf(text, sizeof(text), "SMBus SOC: %c %ld %% (%c %s)", "AB"[u], b.soc[u],
                      "AB"[1 - u], why[1 - u].c_str());
      }
    } else {
      p.percent = voltage_percent;
      p.source = "voltage_reg24";
      if (cap) {
        std::snprintf(text, sizeof(text),
                      "reg 24 voltage map, swings with load (SOC A %s, B %s)", why[0].c_str(),
                      why[1].c_str());
      } else {
        std::snprintf(text, sizeof(text),
                      "reg 24 voltage map, swings with load (no SMBus SOC before FW 20007)");
      }
    }
    p.detail = text;
    return p;
  }
  const ProI2c2Monitor &bus() const { return bus_; }

 private:
  ProI2c2Monitor bus_;
};

}  // namespace RoverRobotics
