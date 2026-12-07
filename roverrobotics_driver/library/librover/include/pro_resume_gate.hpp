#pragma once

#include <algorithm>

namespace RoverRobotics {

/*
 * Rover Pro: no drive-off after a link loss or a board reboot.
 *
 * The motion gate is open while the link is up and the board is ready. Once
 * it has been open and then closes (link loss, board reboot, a firmware job),
 * commands are ignored after it reopens until one is zero (sticks centred)
 * or the command stream has been silent for the command timeout, the same
 * rule as the release after a soft e-stop. The first opening at start-up is
 * not held. Times are seconds on any steady clock.
 */
class ProResumeGate {
 public:
  /* the motion gate, every control tick */
  void update(bool open, double now) {
    if (!open) {
      if (opened_once_) awaiting_zero_ = true;
      open_ = false;
      return;
    }
    if (!open_) {
      open_ = true;
      opened_once_ = true;
      opened_at_ = now;
    }
  }
  /* a command arrived (zero: every part inside its deadband); true if it may
   * drive. A zero clears the hold only while the gate is open. */
  bool command(bool zero, double now) {
    last_command_ = now;
    if (!awaiting_zero_) return true;
    if (open_ && zero) {
      awaiting_zero_ = false;
      return true;
    }
    return false;
  }
  /* silence for timeout_s since the gate reopened and since the last command
   * also clears the hold; true when it did */
  bool tick(double now, double timeout_s) {
    if (!awaiting_zero_ || !open_) return false;
    if (now - std::max(opened_at_, last_command_) <= timeout_s) return false;
    awaiting_zero_ = false;
    return true;
  }
  bool awaiting_zero() const { return awaiting_zero_; }
  bool open() const { return open_; }

 private:
  bool open_ = false;
  bool opened_once_ = false;
  bool awaiting_zero_ = false;
  double opened_at_ = 0.0;
  double last_command_ = -1e300;
};

}  // namespace RoverRobotics
