#pragma once

#include <cmath>
#include <limits>

#include "pro_resume_gate.hpp"

namespace RoverRobotics {

/*
 * The holds a velocity command has to pass before it drives, and the
 * start-up limits of the parameters they depend on.
 *
 *  - the resume gate (Rover Pro): after a link loss or a board restart,
 *    commands are ignored until a zero one arrives (ProResumeGate);
 *  - the stall hold (Rover Pro, stall_action "stop"): after a stall stop the
 *    command itself must return to 0 (below stall_zero);
 *  - the e-stop hold: after the soft e-stop is released, commands are ignored
 *    until the control is centred (inside the release deadband).
 *
 * Each hold has its own release rule, and each also clears after
 * cmd_vel_timeout_sec of silence: an event-driven teleop publishes nothing
 * once the operator lets go. Every command that reaches the driver counts as
 * activity, also one a hold (or the resume gate) rejects, one that arrives
 * before the first board reply or while the link is down, and a non-finite
 * one (which stops the robot), so a stream the driver is ignoring is never
 * mistaken for silence. Only a finite command can be a zero. Times are
 * seconds on a steady clock.
 */

/* cmd_vel_timeout_sec: at least two periods of a 10 Hz publisher (the
 * slowest rate the driver supports), so a continuous stream never looks like
 * silence; at most 5 s */
constexpr double CMD_TIMEOUT_MIN_S = 0.2;
constexpr double CMD_TIMEOUT_MAX_S = 5.0;
/* estop_release_deadband (m/s and rad/s): above 0 so a centred control
 * counts as zero, at most 0.3 so a deliberate slow command does not */
constexpr double RELEASE_DEADBAND_MIN = 0.001;
constexpr double RELEASE_DEADBAND_MAX = 0.3;
/* the flipper part of a zero command (cmd_vel angular.y, a raw byte offset
 * from neutral; a held stick reads well above it) */
constexpr double FLIPPER_RELEASE_DEADBAND = 1.0;
/* after a stall stop: "0" for the release, m/s and rad/s */
constexpr double STALL_RELEASE_ZERO = 0.01;

inline bool cmd_timeout_valid(double s) {
  return std::isfinite(s) && s >= CMD_TIMEOUT_MIN_S && s <= CMD_TIMEOUT_MAX_S;
}
inline bool release_deadband_valid(double d) {
  return std::isfinite(d) && d >= RELEASE_DEADBAND_MIN && d <= RELEASE_DEADBAND_MAX;
}
static_assert(FLIPPER_RELEASE_DEADBAND > 0.0 && FLIPPER_RELEASE_DEADBAND < 26.0,
              "inside the flipper's dead zone (about +-25 does not move it)");

class CommandHolds {
 public:
  enum Hold { NONE, RESUME, STALL, ESTOP };
  struct Verdict {
    Hold held_by = NONE;  // NONE: the command drives
    /* holds this command released */
    bool resume_released = false;
    bool stall_released = false;
    bool estop_released = false;
  };
  struct Silence {
    bool timed_out = false;  // no command for longer than the timeout
    /* holds the silence released */
    bool stall_released = false;
    bool estop_released = false;
  };

  /* release_deadband must pass release_deadband_valid() */
  explicit CommandHolds(double release_deadband = 0.1, double now = 0.0)
      : deadband_(release_deadband), last_activity_(now) {}

  ProResumeGate &resume_gate() { return gate_; }
  const ProResumeGate &resume_gate() const { return gate_; }

  void hold_after_stall() { stall_hold_ = true; }
  void hold_after_estop() { estop_hold_ = true; }
  bool stall_hold() const { return stall_hold_; }
  bool estop_hold() const { return estop_hold_; }
  bool awaiting_zero() const { return gate_.awaiting_zero(); }
  double last_activity() const { return last_activity_; }

  /* a command reached the driver but is not applied: no board data yet (before
   * the first reply or during a link loss) or a non-finite part (a stop). The
   * publisher is alive, so it is activity for the silence release of every
   * hold, including the resume gate's; it is never a zero, so it releases
   * nothing */
  void rejected(double now) {
    last_activity_ = now;
    gate_.command(false, now);
  }

  /* a finite command (flipper already clamped): which hold keeps it from
   * driving, and which holds it released */
  Verdict command(double linear, double angular, double flipper, double now) {
    Verdict v;
    last_activity_ = now;
    const bool zero = std::abs(linear) < deadband_ && std::abs(angular) < deadband_ &&
                      std::abs(flipper) < FLIPPER_RELEASE_DEADBAND;
    const bool was_waiting = gate_.awaiting_zero();
    if (!gate_.command(zero, now)) {
      v.held_by = RESUME;
      return v;
    }
    v.resume_released = was_waiting;
    if (stall_hold_) {
      /* the command itself must return to 0: a stall command is small, often
       * inside the e-stop release deadband */
      if (std::abs(linear) >= STALL_RELEASE_ZERO || std::abs(angular) >= STALL_RELEASE_ZERO) {
        v.held_by = STALL;
        return v;
      }
      stall_hold_ = false;
      v.stall_released = true;
    }
    if (estop_hold_) {
      if (!zero) {
        v.held_by = ESTOP;
        return v;
      }
      estop_hold_ = false;
      v.estop_released = true;
    }
    return v;
  }

  /* the command watchdog: silence longer than timeout_s also releases the
   * stall and e-stop holds (the resume gate has its own, ProResumeGate::tick) */
  Silence watchdog(double now, double timeout_s) {
    Silence s;
    if (!(now - last_activity_ > timeout_s)) return s;
    s.timed_out = true;
    s.stall_released = stall_hold_;
    s.estop_released = estop_hold_;
    stall_hold_ = false;
    estop_hold_ = false;
    return s;
  }

 private:
  ProResumeGate gate_;
  double deadband_;
  double last_activity_;
  bool stall_hold_ = false;
  bool estop_hold_ = false;
};

}  // namespace RoverRobotics
