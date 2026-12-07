// Rover Pro protocol tests: the reply parser on byte streams, and
// ProProtocolObject against a fake board on a pseudo-terminal.
#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <signal.h>
#include <pty.h>
#include <time.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <mutex>
#include <set>
#include <random>
#include <thread>
#include <vector>

#include "comm_serial.hpp"
#include "protocol_pro.hpp"
#include "pro_monitors.hpp"
#include "pro_diagnostics.hpp"
#include "pro_resume_gate.hpp"
#include "command_holds.hpp"

using RoverRobotics::PRO_FW_PARAM_COUNT;
using RoverRobotics::PRO_FW_PARAM_COUNT_0117;
using RoverRobotics::PRO_FW_PARAMS_0117;
using RoverRobotics::PRO_FW_PARAM_COUNT_0120;
using RoverRobotics::PRO_FW_PARAMS_0120;  // the 20007 table
using RoverRobotics::PRO_FW_PARAMS_012E;   // the 20008-cl table (layout 0x012E)
using RoverRobotics::PRO_FW_PARAM_COUNT_012E;
// the newest spec of an id (0x012E for ids 0..45, 0x0130 above)
const RoverRobotics::ProFwParamSpec &newest_012e(int id);
// the 20009 table (layout 0x0130), the newest
const RoverRobotics::ProFwParamSpec *const PRO_FW_PARAMS_0130 = RoverRobotics::PRO_FW_PARAMS;
using RoverRobotics::ProBoardInfo;
using RoverRobotics::ProControlMode;
using RoverRobotics::ProFwResult;
using RoverRobotics::ProFirmwareInfo;
using RoverRobotics::ProFrameParser;
using RoverRobotics::ProPollRates;
using RoverRobotics::ProPollScheduler;
using RoverRobotics::ProProtocolObject;
using namespace std::chrono_literals;

namespace {

std::vector<uint8_t> reply(uint8_t reg, uint16_t value) {
  uint8_t hi = value >> 8, lo = value & 0xFF;
  return {253, reg, hi, lo, static_cast<uint8_t>(255 - (reg + hi + lo) % 255)};
}

std::vector<uint8_t> cat(std::initializer_list<std::vector<uint8_t>> parts) {
  std::vector<uint8_t> out;
  for (const auto &p : parts) out.insert(out.end(), p.begin(), p.end());
  return out;
}

}  // namespace

TEST(ProFrameParser, SingleFrame) {
  ProFrameParser p;
  auto f = p.feed(reply(2, 1234));
  ASSERT_EQ(f.size(), 1u);
  EXPECT_EQ(f[0].reg, 2);
  EXPECT_EQ(f[0].value, 1234);
  EXPECT_EQ(p.buffered(), 0u);
}

TEST(ProFrameParser, SignedValue) {
  ProFrameParser p;
  auto f = p.feed(reply(4, 0xFFFE));
  ASSERT_EQ(f.size(), 1u);
  EXPECT_EQ(f[0].value, -2);
}

TEST(ProFrameParser, AllFramesInOneChunk) {
  ProFrameParser p;
  auto f = p.feed(cat({reply(2, 1), reply(4, 2), reply(40, 10009)}));
  ASSERT_EQ(f.size(), 3u);
  EXPECT_EQ(f[2].reg, 40);
  EXPECT_EQ(f[2].value, 10009);
  EXPECT_EQ(p.valid_frames(), 3u);
}

TEST(ProFrameParser, SplitFrames) {
  ProFrameParser p;
  auto bytes = cat({reply(2, 300), reply(4, 301)});
  std::vector<ProFrameParser::Frame> got;
  for (uint8_t b : bytes) {
    auto f = p.feed({b});
    got.insert(got.end(), f.begin(), f.end());
    EXPECT_LT(p.buffered(), ProFrameParser::FRAME_LEN);
  }
  ASSERT_EQ(got.size(), 2u);
  EXPECT_EQ(got[0].value, 300);
  EXPECT_EQ(got[1].value, 301);
}

TEST(ProFrameParser, GarbageBeforeAndBetween) {
  ProFrameParser p;
  auto f = p.feed(cat({{1, 2, 3, 0, 250}, reply(2, 7), {9, 9}, reply(4, 8)}));
  ASSERT_EQ(f.size(), 2u);
  EXPECT_EQ(f[0].value, 7);
  EXPECT_EQ(f[1].value, 8);
}

TEST(ProFrameParser, BadChecksumResyncs) {
  ProFrameParser p;
  auto bad = reply(2, 5);
  bad[4] ^= 0x55;
  auto f = p.feed(cat({bad, reply(4, 6)}));
  ASSERT_EQ(f.size(), 1u);
  EXPECT_EQ(f[0].reg, 4);
  EXPECT_EQ(p.bad_frames(), 1u);
  EXPECT_EQ(p.valid_frames(), 1u);
}

TEST(ProFrameParser, FalseStartByteInsideGarbage) {
  ProFrameParser p;
  // a 0xFD that does not start a frame, overlapping a real one
  auto f = p.feed(cat({{253, 1}, reply(2, 9)}));
  ASSERT_EQ(f.size(), 1u);
  EXPECT_EQ(f[0].value, 9);
}

TEST(ProFrameParser, BadChecksumOnlyIsNeverValid) {
  ProFrameParser p;
  for (int i = 0; i < 100; i++) {
    auto bad = reply(2, i);
    bad[4] ^= 0x55;
    EXPECT_TRUE(p.feed(bad).empty());
  }
  EXPECT_EQ(p.valid_frames(), 0u);
  EXPECT_GE(p.bad_frames(), 100u);  // a corrupted byte can itself be 0xFD
}

TEST(ProFrameParser, BufferStaysBounded) {
  ProFrameParser p;
  std::mt19937 rng(1);
  for (int i = 0; i < 2000; i++) {
    std::vector<uint8_t> chunk(1 + rng() % 64);
    for (auto &b : chunk) b = rng() % 256;
    p.feed(chunk);
    ASSERT_LT(p.buffered(), ProFrameParser::FRAME_LEN);
  }
  // and it still finds a frame afterwards
  p.feed(std::vector<uint8_t>(ProFrameParser::FRAME_LEN, 0));
  auto f = p.feed(reply(46, 512));
  ASSERT_EQ(f.size(), 1u);
  EXPECT_EQ(f[0].value, 512);
}

namespace {

// The reply switch of each firmware family, as in the firmware sources:
// MOD60 is 1.0.9 / 20002 (switch on reg % 60, no default: an unknown register
// repeats the previous reply's data), V200 is 2.0.0 (no % 60, case 88 =
// REG_FW_VERSION 211, no default), ID_REGS is 20003 (identity registers
// 72..98, default answers 0x8000).
struct FakeFirmware {
  enum Kind { MOD60, V200, ID_REGS };
  Kind kind = MOD60;
  uint16_t build = 10009;
  std::vector<uint16_t> build_cycle;     // reg 40 answers these in turn
  std::set<uint8_t> silent_regs;         // never answered
  std::map<uint8_t, uint16_t> overrides; // fixed answers
  uint16_t caps = 0x1DFF;                // reg 84 (ID_REGS)
  // FW 20004/20005 model (ID_REGS with caps2 != 0): parameter table with
  // bounds and result codes, armed 240/244/245/230, drive mode, telemetry
  uint16_t caps2 = 0;                    // reg 100; 0 = 20003
  int boot_ms = 0;                       // answers zeros this long after power-up
  uint16_t status = 0x0022;              // reg 104 after a boot without a table
  std::map<int, uint16_t> stored;        // a saved table (LOADED at boot)
  std::set<int> refuse_ids;              // writes answer OUT_OF_RANGE
  bool ignore_mode = false;              // 240 frames do nothing
  uint16_t abnormal_resets = 0;          // reg 150
  // FW 20006: reg 100 bit 7 init gate (0x8000 for all but 40, 72..92, 100,
  // 154 until reg 154 = 0x00FF), bit 8 flipper offset (id 64, reg 156)
  uint16_t flipper_offset = 0x8000;      // never calibrated
  // FW 20007: layout 0x0120 (ids 23..31, SP_ACCEL 2000..32000, SP_SCALE up to
  // 5000), reg 100 bits 9..12: I2C2/fan 201..221, battery-trip log 223..243,
  // regs 116..122 = ERPM >> reg 245
  uint16_t layout = 0x0117;
  uint16_t speed_shift = 2;              // reg 245 (with reg 100 bit 12)
  // FW 20008-cl: layout 0x012E (ids 32..45, KP default 250), reg 100 bit 13:
  // reg 247 = intervals averaged (lo L, hi R). The layout `stored` was saved
  // with (0 = this one); a 0x0117 / 0x0120 table loads as MIGRATED with the
  // new ids at their defaults and a stored KP 150 as 250
  uint16_t stored_layout = 0;
  // FW 20009 (build >= 20009, layout 0x0130): odd regs 101..157 and 249..255,
  // served once booted; 145 lo clears when read
  std::map<uint8_t, uint16_t> regs9;
  // FW 20007+: regs 34/36, the battery A (I2C2) / B (I2C3) SMBus SOC, %
  uint16_t soc_a = 97;
  uint16_t soc_b = 100;
};

// what a stationary board reports in each implemented register
bool board_register(const FakeFirmware &fw, uint8_t reg, uint16_t &value) {
  if (reg <= 50 && reg % 2 == 0) {
    switch (reg) {
      case 2:
      case 4:
        value = 1000;
        break;
      case 20:
        value = 30;
        break;
      case 22:
      case 34:
        value = 255;
        break;
      case 24:
        value = 900;
        break;
      case 26:
        value = 905;
        break;
      case 28:
      case 30:
        value = 65534;  // EncoderInterval, stopped
        break;
      case 40:
        value = fw.build;
        break;
      case 46:
        value = 90;
        break;
      default:
        value = 0;
        break;
    }
    return true;
  }
  if (fw.kind == FakeFirmware::V200 && reg == 88) {
    value = 211;
    return true;
  }
  if (fw.kind != FakeFirmware::ID_REGS) return false;
  switch (reg) {
    case 72: value = 0x0200; return true;  // 2.0
    case 74: value = 3; return true;
    case 76: value = 0x601f; return true;
    case 78: value = 0x05e6; return true;
    case 80: value = 2026; return true;
    case 82: value = 1119; return true;
    case 84: value = fw.caps; return true;
    case 86: value = 0x4CFE; return true;
    case 88: value = fw.build; return true;
    case 90: value = 1; return true;
    case 92: value = 0x0002; return true;
    case 94: value = 4; return true;
    case 96: value = 7; return true;
    case 98: value = 0; return true;
    default: return false;
  }
}

// A fake Rover Pro on the master side of a pty. Records every 7-byte frame
// the driver sends and answers according to mode.
class FakeBoard {
 public:
  enum Mode { SILENT, VALID, GARBAGE, BAD_CHECKSUM, FIRMWARE };
  struct HostFrame {
    uint8_t l, r, f, reg;  // reg is the value byte of any command
    bool checksum_ok;
    uint8_t cmd;
    bool neutral() const { return l == 125 && r == 125 && f == 125; }
  };

  FakeBoard() {
    if (openpty(&master_, &slave_, name_, nullptr, nullptr) != 0) {
      throw std::runtime_error("openpty");
    }
    thread_ = std::thread([this] { run(); });
  }
  ~FakeBoard() {
    running_ = false;
    if (thread_.joinable()) thread_.join();
    if (master_ >= 0) close(master_);
    if (slave_ >= 0) close(slave_);
  }
  const char *device() const { return name_; }
  void set_mode(Mode m) { mode_ = m; }
  // stops reading the host's frames (and so answering them), like a USB
  // device that is going away: the host's output queue fills up
  void stall(bool on) { stalled_ = on; }
  // time the board takes to answer a request (one request at a time)
  void set_reply_delay(std::chrono::microseconds d) { reply_delay_us_ = d.count(); }
  void set_firmware(const FakeFirmware &fw) {
    std::lock_guard<std::mutex> lock(mutex_);
    firmware_ = fw;
    cycle_ = 0;
    mode_ = FIRMWARE;
    if (fw.caps2) power_up();
  }
  // back to FIRMWARE replies without touching the board state (after SILENT)
  void resume() { mode_ = FIRMWARE; }
  // what a board reset (cmd 230, watchdog, power cycle) does: zeros for
  // boot_ms, open loop, RAM from the saved table
  void reset_board(int boot_ms) {
    std::lock_guard<std::mutex> lock(mutex_);
    firmware_.boot_ms = boot_ms;
    power_up();
  }
  void freeze_loop(bool frozen) {
    std::lock_guard<std::mutex> lock(mutex_);
    loop_frozen_ = frozen;
    frozen_count_ = loop_count();
  }
  uint16_t param(int id) {
    std::lock_guard<std::mutex> lock(mutex_);
    return pv_[id];
  }
  void set_param(int id, uint16_t v) {
    std::lock_guard<std::mutex> lock(mutex_);
    pv_[id] = v;
  }
  int drive_mode() {
    std::lock_guard<std::mutex> lock(mutex_);
    return mode_now();
  }
  uint16_t param_status() {
    std::lock_guard<std::mutex> lock(mutex_);
    return pstatus_;
  }
  int saves() {
    std::lock_guard<std::mutex> lock(mutex_);
    return save_count_;
  }
  uint16_t flipper_offset() {
    std::lock_guard<std::mutex> lock(mutex_);
    return flipper_offset_;
  }
  int flipper_offset_writes() {
    std::lock_guard<std::mutex> lock(mutex_);
    return flipper_offset_writes_;
  }
  // FW 20007+: regs 34/36 (battery A / B SOC)
  void set_soc(uint16_t a, uint16_t b) {
    std::lock_guard<std::mutex> lock(mutex_);
    soc_[0] = a;
    soc_[1] = b;
  }
  // a fixed answer for reg (FakeFirmware::overrides) from now on
  void set_override(uint8_t reg, uint16_t v) {
    std::lock_guard<std::mutex> lock(mutex_);
    firmware_.overrides[reg] = v;
  }
  // FW 20009 registers (101..157, 249..255)
  void set_reg9(uint8_t reg, uint16_t v) {
    std::lock_guard<std::mutex> lock(mutex_);
    regs9_[reg] = v;
  }
  // FW 20007 registers 201..243 (239/241 clear when read)
  void set_reg7(uint8_t reg, uint16_t v) {
    std::lock_guard<std::mutex> lock(mutex_);
    regs7_[reg] = v;
  }
  // requests of a register (cmd 10) seen so far
  int requests(uint8_t reg) {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<int>(std::count_if(frames_.begin(), frames_.end(), [reg](const HostFrame &h) {
      return h.cmd == 10 && h.reg == reg;
    }));
  }
  void hang_up() {
    // what a USB unplug looks like to the reader: the far end goes away
    running_ = false;
    thread_.join();
    close(master_);
    master_ = -1;
    close(slave_);
    slave_ = -1;
  }
  std::vector<HostFrame> frames() {
    std::lock_guard<std::mutex> lock(mutex_);
    return frames_;
  }
  void clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    frames_.clear();
  }

 private:
  void run() {
    std::vector<uint8_t> buf;
    std::mt19937 rng(2);
    while (running_) {
      if (stalled_) {
        std::this_thread::sleep_for(2ms);
        continue;
      }
      struct pollfd pfd = {master_, POLLIN, 0};
      if (poll(&pfd, 1, 10) <= 0 || !(pfd.revents & POLLIN)) continue;
      uint8_t tmp[256];
      ssize_t n = read(master_, tmp, sizeof(tmp));
      if (n <= 0) continue;
      buf.insert(buf.end(), tmp, tmp + n);
      while (buf.size() >= 7) {
        if (buf[0] != 253) {
          buf.erase(buf.begin());
          continue;
        }
        HostFrame h{buf[1], buf[2], buf[3], buf[5],
                    buf[6] == 255 - (buf[1] + buf[2] + buf[3] + buf[4] + buf[5]) % 255,
                    buf[4]};
        buf.erase(buf.begin(), buf.begin() + 7);
        {
          std::lock_guard<std::mutex> lock(mutex_);
          frames_.push_back(h);
        }
        std::vector<uint8_t> out;
        switch (mode_.load()) {
          case VALID:
            out = reply(h.reg, h.reg == 2 ? 1000 : h.reg == 40 ? 10009 : 0);
            break;
          case BAD_CHECKSUM:
            out = reply(h.reg, 1000);
            out[4] ^= 0x55;
            break;
          case GARBAGE:
            out.resize(8);
            for (auto &b : out) b = rng() % 253;
            break;
          case SILENT:
            break;
          case FIRMWARE:
            out = firmware_frame(h);
            break;
        }
        if (!out.empty() && reply_delay_us_ > 0) {
          std::this_thread::sleep_for(std::chrono::microseconds(reply_delay_us_.load()));
        }
        if (!out.empty() && write(master_, out.data(), out.size()) < 0) {
          // the reader is gone; nothing to do
        }
      }
    }
  }

  // ---- FW 20004/20005 model; the caller holds mutex_ ----
  const RoverRobotics::ProFwParamSpec &spec(int id) const {
    return firmware_.layout == 0x0130   ? PRO_FW_PARAMS_0130[id]
           : firmware_.layout == 0x012E ? PRO_FW_PARAMS_012E[id]
           : firmware_.layout == 0x0120 ? PRO_FW_PARAMS_0120[id]
                                        : PRO_FW_PARAMS_0117[id];
  }
  int count() const {
    return firmware_.layout == 0x0130   ? PRO_FW_PARAM_COUNT
           : firmware_.layout == 0x012E ? PRO_FW_PARAM_COUNT_012E
           : firmware_.layout == 0x0120 ? PRO_FW_PARAM_COUNT_0120
                                        : PRO_FW_PARAM_COUNT_0117;
  }
  bool booted() const {
    return std::chrono::steady_clock::now() - boot_t0_ >=
           std::chrono::milliseconds(firmware_.boot_ms);
  }
  void power_up() {
    boot_t0_ = std::chrono::steady_clock::now();
    for (int i = 0; i < count(); i++) pv_[i] = spec(i).def;
    regs7_.clear();
    for (int r = 201; r <= 243; r += 2) regs7_[static_cast<uint8_t>(r)] = 0;
    regs7_[203] = 1234;
    regs7_[217] = 30;       // deg C
    regs7_[219] = 31;
    regs7_[221] = 0x001D;   // automatic, both temperatures and the duty valid
    regs7_[227] = 0x7FFF;   // no trip yet
    regs9_ = firmware_.regs9;
    soc_[0] = firmware_.soc_a;
    soc_[1] = firmware_.soc_b;
    pstatus_ = firmware_.status;
    if (!firmware_.stored.empty()) {
      for (const auto &kv : firmware_.stored) pv_[kv.first] = kv.second;
      pstatus_ = 0x0001;  // LOADED
      const bool cl = firmware_.layout == 0x012E || firmware_.layout == 0x0130;
      const bool migrated = cl && firmware_.stored_layout != 0 &&
                            firmware_.stored_layout != firmware_.layout;
      if (migrated) {
        // the old KP default goes with the old estimate (a 0x012E table keeps its KP)
        if (pv_[0] == 150 && firmware_.stored_layout != 0x012E) pv_[0] = 250;
        pstatus_ = 0x0221;                // LOADED | DIRTY | MIGRATED
      }
    }
    mode_ = FIRMWARE;
    flipper_offset_ = firmware_.flipper_offset;
    cl_mode_ = 0;
    reg50_ = 0;
    seq_ = 0;
    last_write_ = 0xFF00;
    writes_ = 0;
    arm_count_ = 0;
    loop_frozen_ = false;
  }
  long loop_count() const {
    if (!booted()) return 0;
    if (loop_frozen_) return frozen_count_;
    const auto since = std::chrono::steady_clock::now() - boot_t0_ -
                       std::chrono::milliseconds(firmware_.boot_ms);
    return (std::chrono::duration_cast<std::chrono::milliseconds>(since).count() / 10 + 1) &
           0x7FFF;
  }
  int mode_now() {
    // 1 -> 2 and 3 -> 0 take 50 ms (the decel states)
    if ((cl_mode_ == 1 || cl_mode_ == 3) &&
        std::chrono::steady_clock::now() - mode_t_ > 50ms) {
      cl_mode_ = cl_mode_ == 1 ? 2 : 0;
    }
    return cl_mode_;
  }
  void post_write(uint8_t id, uint8_t result) {
    last_write_ = static_cast<uint16_t>((id << 8) | result);
    writes_ = (writes_ + 1) & 0x7FFF;
  }
  void update_dirty() {
    bool differs = false;
    for (int i = 0; i < count(); i++) {
      const uint16_t saved = firmware_.stored.count(i) ? firmware_.stored.at(i)
                                                       : spec(i).def;
      if (pv_[i] != saved || firmware_.stored.empty()) differs = true;
    }
    pstatus_ = differs ? (pstatus_ | 0x20) : (pstatus_ & ~0x20);
  }
  void param_frame(const HostFrame &h) {
    const uint8_t cmd = h.cmd;
    const uint8_t val = h.reg;
    const bool neutral = h.neutral();
    // 241/242/243: three consecutive neutral frames; anything else cancels
    if (cmd == 241 || cmd == 242 || cmd == 243) {
      if (!neutral) {
        post_write(seq_ ? sel_ : val, 5);  // NOT_NEUTRAL
        seq_ = 0;
      } else if (cmd == 241) {
        sel_ = val;
        seq_ = 1;
      } else if (cmd == 242 && seq_ == 1) {
        hi_ = val;
        seq_ = 2;
      } else if (cmd == 243 && seq_ == 2) {
        const uint16_t v = static_cast<uint16_t>((hi_ << 8) | val);
        seq_ = 0;
        if (!booted()) {
          // the main loop is not running yet: nothing is applied
        } else if (sel_ == 64 && (firmware_.caps2 & 0x100)) {
          if (v > 359) {
            post_write(sel_, 3);
          } else {
            flipper_offset_ = v;  // stored to flash at once
            firmware_.flipper_offset = v;
            flipper_offset_writes_++;
            post_write(sel_, 1);
          }
        } else if (sel_ >= count()) {
          post_write(sel_, 2);
        } else if (v < spec(sel_).min || v > spec(sel_).max ||
                   firmware_.refuse_ids.count(sel_)) {
          post_write(sel_, 3);
        } else {
          pv_[sel_] = v;
          post_write(sel_, 1);
          update_dirty();
        }
      } else {
        seq_ = 0;
      }
    } else {
      if (seq_ == 2) post_write(sel_, 4);  // ABORTED
      seq_ = 0;
    }
    // armed commands: 3 identical consecutive neutral frames, fire once
    const bool armable = cmd == 240 || cmd == 230 || (cmd == 244 && val == 0xA5) ||
                         (cmd == 245 && val == 0x5A);
    if (!armable || !neutral) {
      arm_count_ = 0;
    } else if (cmd == arm_cmd_ && val == arm_val_) {
      if (arm_count_ < 3) arm_count_++;
      else if (arm_count_ == 3) arm_count_ = 4;  // spent
    } else {
      arm_cmd_ = cmd;
      arm_val_ = val;
      arm_count_ = 1;
    }
    if (arm_count_ != 3) return;
    if (!booted()) return;
    switch (cmd) {
      case 240:
        if (firmware_.ignore_mode) break;
        reg50_ = val;
        mode_now();
        if (val == 1 && cl_mode_ == 0) {
          cl_mode_ = 1;
          mode_t_ = std::chrono::steady_clock::now();
        } else if (val == 0 && cl_mode_ == 2) {
          cl_mode_ = 3;
          mode_t_ = std::chrono::steady_clock::now();
        }
        break;
      case 244:
        for (int i = 0; i < count(); i++) firmware_.stored[i] = pv_[i];
        save_count_++;
        save_status_ = static_cast<uint16_t>((save_count_ << 8) | 1);
        update_dirty();
        break;
      case 245:
        for (int i = 0; i < count(); i++) pv_[i] = spec(i).def;
        update_dirty();
        break;
      case 230:
        power_up();
        break;
      default:
        break;
    }
  }
  bool param_register(uint8_t reg, uint16_t &value) {
    const bool up = booted();
    const bool gate = firmware_.caps2 & 0x80;
    if (gate && reg == 154) {
      value = up ? 0x00FF : 4;  // 4 = fan init done, params not loaded yet
      return true;
    }
    if (gate && !up && reg != 40 && !(reg >= 72 && reg <= 92) && reg != 100) {
      value = 0x8000;
      return true;
    }
    if ((firmware_.caps2 & 0x100) && reg == 156) {
      value = flipper_offset_;
      return true;
    }
    if ((firmware_.caps2 & 0x100) && sel_ == 64 && reg >= 142 && reg <= 146) {
      value = reg == 142 ? 0 : reg == 144 ? 359 : 0x8000;
      return true;
    }
    const int sp_scale = pv_[11];
    const int m = mode_now();
    const int dl = last_l_ - 125;
    const int dr = last_r_ - 125;
    const long sp_l = m == 2 ? dl * sp_scale / 10 : 0;
    const long sp_r = m == 2 ? dr * sp_scale / 10 : 0;
    const long meas_l = m == 2 ? sp_l : dl * 434;
    const long meas_r = m == 2 ? sp_r : dr * 434;
    auto s16 = [](long v) { return static_cast<uint16_t>(static_cast<int16_t>(
                                std::max(-32767L, std::min(32767L, v)))); };
    // 20007: regs 116..122 carry ERPM >> reg 245
    const int shift = (firmware_.caps2 & 0x1000) ? firmware_.speed_shift : 0;
    const bool v7 = firmware_.caps2 & 0x0600;
    if (v7 && reg >= 201 && reg <= 243 && reg % 2 == 1 &&
        (reg <= 221 ? (firmware_.caps2 & 0x0200) : (firmware_.caps2 & 0x0400))) {
      value = regs7_[reg];
      if (reg == 239 || reg == 241) regs7_[reg] = 0;  // read clears
      return true;
    }
    if ((firmware_.caps2 & 0x0200) && (reg == 34 || reg == 36)) {
      value = soc_[reg == 36];
      return true;
    }
    const bool r9 = reg % 2 == 1 && ((reg >= 101 && reg <= 159) || reg >= 249);   // 3b: 131, 159
    if (firmware_.build >= 20009 && r9) {
      const auto it = regs9_.find(reg);
      value = it == regs9_.end() ? 0 : it->second;
      if (reg == 145 && it != regs9_.end()) it->second &= 0xFF00;  // lo clears
      return true;
    }
    const uint16_t latch = (regs7_[243] & 0xFF) == 3 ? 0x4000 : 0;
    switch (reg) {
      case 2: value = s16(meas_l / 2); return true;  // regs 2/4 = ERPM / 2
      case 4: value = s16(meas_r / 2); return true;
      case 50: value = reg50_; return true;
      case 100: value = firmware_.caps2; return true;
      case 102: value = firmware_.layout; return true;
      case 104: value = up ? pstatus_ : 0; return true;
      case 106: value = last_write_; return true;
      case 108: value = writes_; return true;
      case 110: value = static_cast<uint16_t>(m); return true;
      case 112: value = up ? ((m == 2 ? 0x2000 : 0) | latch) : 0; return true;
      case 114: value = up ? (0x1000 | latch) : 0; return true;
      case 116: value = s16(sp_l >> shift); return true;
      case 118: value = s16(sp_r >> shift); return true;
      case 120: value = s16(meas_l >> shift); return true;
      case 122: value = s16(meas_r >> shift); return true;
      case 124: value = s16(dl * 8); return true;
      case 126: value = s16(dr * 8); return true;
      case 128: case 130: value = 0; return true;
      case 132: value = static_cast<uint16_t>(loop_count()); return true;
      case 134: value = up ? 40 : 0; return true;
      case 136: value = 0; return true;
      case 138: value = save_status_; return true;
      case 140: value = sel_; return true;
      case 142: value = sel_ < count() ? spec(sel_).min : 0x8000; return true;
      case 144: value = sel_ < count() ? spec(sel_).max : 0x8000; return true;
      case 146: value = sel_ < count() ? spec(sel_).def : 0x8000; return true;
      case 148: value = 3; return true;
      case 150: value = firmware_.abnormal_resets; return true;
      case 152: value = 0; return true;
      case 245:
        if (!(firmware_.caps2 & 0x1000)) break;
        value = firmware_.speed_shift;
        return true;
      case 247: {
        // 20008-cl: intervals averaged per side while a track turns in closed loop
        if (!(firmware_.caps2 & 0x2000)) break;
        const uint16_t k = static_cast<uint16_t>(std::min<int>(pv_[32], 6));
        const uint16_t ul = (m == 2 && dl != 0) ? k : 0;
        const uint16_t ur = (m == 2 && dr != 0) ? k : 0;
        value = static_cast<uint16_t>((ur << 8) | ul);
        return true;
      }
      default: break;
    }
    if (reg >= 160 && reg % 2 == 0 && (reg - 160) / 2 < count()) {
      value = up ? pv_[(reg - 160) / 2] : 0;
      return true;
    }
    return false;
  }
  std::vector<uint8_t> firmware_frame(const HostFrame &h) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (firmware_.caps2) {
        param_frame(h);
        // the real board answers cmd 10 only
        if (h.cmd != 10) return {};
        last_l_ = h.l;
        last_r_ = h.r;
      }
    }
    return firmware_reply(h.reg);
  }

  std::vector<uint8_t> firmware_reply(uint8_t reg) {
    std::lock_guard<std::mutex> lock(mutex_);
    const FakeFirmware &fw = firmware_;
    if (fw.silent_regs.count(reg)) return {};
    if (fw.caps2 && !fw.overrides.count(reg)) {
      uint16_t v = 0;
      if (param_register(reg, v)) return reply(reg, v);
    }
    uint16_t value = last_value_;
    const uint8_t r = fw.kind == FakeFirmware::MOD60 ? reg % 60 : reg;
    if (fw.overrides.count(reg)) {
      value = fw.overrides.at(reg);
    } else if (r == 40 && !fw.build_cycle.empty()) {
      value = fw.build_cycle[cycle_++ % fw.build_cycle.size()];
    } else if (!board_register(fw, r, value)) {
      value = fw.kind == FakeFirmware::ID_REGS ? 0x8000 : last_value_;
    }
    last_value_ = value;
    // the echoed register is the requested one, not the aliased one
    return reply(reg, value);
  }

  FakeFirmware firmware_;
  // FW 20004/20005 board state
  std::array<uint16_t, PRO_FW_PARAM_COUNT> pv_{};
  std::map<uint8_t, uint16_t> regs7_;
  std::map<uint8_t, uint16_t> regs9_;
  uint16_t soc_[2] = {0, 0};
  uint16_t pstatus_ = 0;
  uint8_t sel_ = 0, hi_ = 0, seq_ = 0;
  uint16_t last_write_ = 0xFF00, writes_ = 0, save_status_ = 0;
  int save_count_ = 0;
  int cl_mode_ = 0;
  uint16_t reg50_ = 0;
  uint8_t arm_cmd_ = 0, arm_val_ = 0;
  int arm_count_ = 0;
  int last_l_ = 125, last_r_ = 125;
  bool loop_frozen_ = false;
  long frozen_count_ = 0;
  uint16_t flipper_offset_ = 0x8000;
  int flipper_offset_writes_ = 0;
  std::chrono::steady_clock::time_point boot_t0_{}, mode_t_{};
  uint16_t last_value_ = 0;
  size_t cycle_ = 0;
  int master_ = -1, slave_ = -1;
  char name_[64] = {};
  std::atomic<bool> running_{true};
  std::atomic<bool> stalled_{false};
  std::atomic<Mode> mode_{VALID};
  std::atomic<long> reply_delay_us_{0};
  std::mutex mutex_;
  std::vector<HostFrame> frames_;
  std::thread thread_;
};

std::unique_ptr<ProProtocolObject> make_pro(FakeBoard &board) {
  return std::make_unique<ProProtocolObject>(board.device(), "serial",
                                             Control::OPEN_LOOP,
                                             Control::pid_gains{0, 0, 0});
}

// keep a command fresh for the given time, the way the driver's timer does
void drive(ProProtocolObject &pro, double lin, double ang, double flip,
           std::chrono::milliseconds how_long) {
  auto end = std::chrono::steady_clock::now() + how_long;
  while (std::chrono::steady_clock::now() < end) {
    double cmd[3] = {lin, ang, flip};
    pro.set_robot_velocity(cmd);
    std::this_thread::sleep_for(50ms);
  }
}

// waits for the handshake; false on timeout
bool wait_resolved(ProProtocolObject &pro, std::chrono::milliseconds timeout,
                   unsigned long after_generation = 0) {
  auto end = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < end) {
    auto info = pro.firmware_info();
    if (info.state == ProFirmwareInfo::RESOLVED &&
        info.generation > after_generation) {
      return true;
    }
    std::this_thread::sleep_for(5ms);
  }
  return false;
}

// motor RPM -> m/s, as in protocol_pro.hpp
const double RPM_TO_MPS = (1.0 / 192.0) * 0.8179 / 60.0;

double cpu_seconds() {
  struct timespec ts;
  clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
  return ts.tv_sec + ts.tv_nsec * 1e-9;
}

}  // namespace

TEST(ProProtocolPty, ValidRepliesKeepTheLinkUp) {
  FakeBoard board;
  auto pro = make_pro(board);
  drive(*pro, 1.0, 0.0, 0.0, 500ms);
  EXPECT_TRUE(pro->is_connected());
  auto st = pro->status_request();
  EXPECT_EQ(st.motor1_rpm, 1000);
  EXPECT_EQ(st.robot_firmware, 10009);
  EXPECT_GT(st.rx_valid_frames, 5u);
  auto f = board.frames();
  ASSERT_FALSE(f.empty());
  EXPECT_TRUE(f.back().checksum_ok);
  EXPECT_EQ(f.back().l, 175);  // 1 m/s open loop
  EXPECT_EQ(f.back().r, 175);
}

TEST(ProProtocolPty, SilenceAfterDataIsLinkDown) {
  FakeBoard board;
  auto pro = make_pro(board);
  drive(*pro, 1.0, 0.0, 0.0, 400ms);
  ASSERT_TRUE(pro->is_connected());
  board.set_mode(FakeBoard::SILENT);
  drive(*pro, 1.0, 0.0, 0.0, 400ms);
  EXPECT_FALSE(pro->is_connected());
  auto st = pro->status_request();
  EXPECT_EQ(st.linear_vel, 0.0);  // no stale speed for odometry
  EXPECT_GE(st.link_age_ms, 250);
  board.clear();
  drive(*pro, 1.0, 0.0, 30.0, 200ms);
  auto f = board.frames();
  ASSERT_FALSE(f.empty());
  for (const auto &h : f) {
    EXPECT_EQ(h.l, 125);
    EXPECT_EQ(h.r, 125);
    EXPECT_EQ(h.f, 125);
  }
  // and it comes back by itself
  board.set_mode(FakeBoard::VALID);
  drive(*pro, 1.0, 0.0, 0.0, 300ms);
  EXPECT_TRUE(pro->is_connected());
}

TEST(ProProtocolPty, GarbageDoesNotLockUpAndIsNotALink) {
  FakeBoard board;
  board.set_mode(FakeBoard::GARBAGE);
  auto pro = make_pro(board);
  auto t0 = std::chrono::steady_clock::now();
  drive(*pro, 0.5, 0.0, 0.0, 1000ms);
  // each set_robot_velocity() returned, so nothing holds the mutex
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 1500ms);
  EXPECT_FALSE(pro->is_connected());
  EXPECT_GT(board.frames().size(), 20u);  // still transmitting
  board.set_mode(FakeBoard::VALID);
  drive(*pro, 0.5, 0.0, 0.0, 300ms);
  EXPECT_TRUE(pro->is_connected());
}

TEST(ProProtocolPty, BadChecksumIsNotALink) {
  FakeBoard board;
  board.set_mode(FakeBoard::BAD_CHECKSUM);
  auto pro = make_pro(board);
  drive(*pro, 0.5, 0.0, 0.0, 600ms);
  EXPECT_FALSE(pro->is_connected());
  auto st = pro->status_request();
  EXPECT_GT(st.rx_bad_frames, 5u);
  EXPECT_EQ(st.rx_valid_frames, 0u);
}

TEST(ProProtocolPty, FlipperClampsAndNeutralises) {
  FakeBoard board;
  auto pro = make_pro(board);
  drive(*pro, 0.0, 0.0, 0.0, 300ms);
  struct Case {
    double in;
    int byte;
  } cases[] = {{30, 155}, {-30, 95}, {125, 250}, {500, 250}, {-500, 0}};
  for (const auto &c : cases) {
    drive(*pro, 0.0, 0.0, c.in, 200ms);
    board.clear();
    drive(*pro, 0.0, 0.0, c.in, 150ms);
    auto f = board.frames();
    ASSERT_FALSE(f.empty());
    EXPECT_EQ(f.back().f, c.byte) << "angular.y " << c.in;
  }
  // e-stop neutralises at once and holds it
  pro->send_estop(true);
  std::this_thread::sleep_for(40ms);  // let a frame already in flight land
  board.clear();
  drive(*pro, 1.0, 0.0, 60.0, 200ms);
  for (const auto &h : board.frames()) {
    EXPECT_EQ(h.f, 125);
    EXPECT_EQ(h.l, 125);
  }
  pro->send_estop(false);
  // no new command: the stale-command guard neutralises the flipper
  drive(*pro, 0.0, 0.0, 60.0, 200ms);
  std::this_thread::sleep_for(350ms);
  board.clear();
  std::this_thread::sleep_for(150ms);
  for (const auto &h : board.frames()) EXPECT_EQ(h.f, 125);
}

TEST(ProProtocolPty, FlipperReversalPassesThroughNeutral) {
  // bench 2026-11-23: a direct +55 -> -55 kept the flipper moving the old way ~29 deg
  FakeBoard board;
  auto pro = make_pro(board);
  drive(*pro, 0.0, 0.0, 55.0, 300ms);
  board.clear();
  drive(*pro, 0.0, 0.0, -55.0, 300ms);
  auto f = board.frames();
  ASSERT_FALSE(f.empty());
  int neutral = 0;
  bool forward_after_reverse = false;
  bool seen_reverse = false;
  for (const auto &h : f) {
    if (h.f == 125) neutral++;
    if (h.f == 70) seen_reverse = true;
    if (seen_reverse && h.f == 180) forward_after_reverse = true;
  }
  EXPECT_GE(neutral, 2) << "no neutral frames between the two directions";
  EXPECT_TRUE(seen_reverse);
  EXPECT_FALSE(forward_after_reverse);
  EXPECT_EQ(f.back().f, 70);
  // the first frames after the change are neutral or still the old byte (in flight), never a jump
  // straight from +55 to -55 without neutral in between
  bool jumped = false;
  for (size_t i = 1; i < f.size(); i++)
    if (f[i - 1].f == 180 && f[i].f == 70) jumped = true;
  EXPECT_FALSE(jumped);
  // same direction changes in effort are not delayed
  board.clear();
  drive(*pro, 0.0, 0.0, -30.0, 100ms);
  for (const auto &h : board.frames()) EXPECT_NE(h.f, 125) << "neutral inserted without a reversal";
}

TEST(ProProtocolPty, TrimIsClamped) {
  FakeBoard board;
  auto pro = make_pro(board);
  for (int i = 0; i < 100; i++) pro->update_drivetrim(0.1);
  drive(*pro, 1.0, 0.0, 0.0, 300ms);
  board.clear();
  drive(*pro, 1.0, 0.0, 0.0, 150ms);
  auto f = board.frames();
  ASSERT_FALSE(f.empty());
  // trim 0.2 rad/s at most: 0.5 * 0.365 * 0.2 * 50 = 1.8 bytes per side
  EXPECT_NEAR(f.back().l, 173, 1);
  EXPECT_NEAR(f.back().r, 177, 1);
}

TEST(ProProtocolPty, ShutdownSendsNeutralFramesAndJoins) {
  FakeBoard board;
  auto pro = make_pro(board);
  drive(*pro, 1.0, 0.0, 40.0, 400ms);
  ASSERT_EQ(board.frames().back().l, 175);
  auto t0 = std::chrono::steady_clock::now();
  pro.reset();
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 500ms);
  std::this_thread::sleep_for(50ms);
  auto f = board.frames();
  ASSERT_GE(f.size(), 3u);
  for (size_t i = f.size() - 3; i < f.size(); i++) {
    EXPECT_TRUE(f[i].checksum_ok);
    EXPECT_EQ(f[i].l, 125);
    EXPECT_EQ(f[i].r, 125);
    EXPECT_EQ(f[i].f, 125);
  }
}

TEST(ProProtocolPty, PortLossDoesNotSpin) {
  FakeBoard board;
  auto pro = make_pro(board);
  drive(*pro, 0.0, 0.0, 0.0, 300ms);
  ASSERT_TRUE(pro->is_connected());
  board.hang_up();
  std::this_thread::sleep_for(200ms);
  const double c0 = cpu_seconds();
  std::this_thread::sleep_for(1000ms);
  const double used = cpu_seconds() - c0;
  EXPECT_FALSE(pro->is_connected());
  EXPECT_LT(used, 0.15) << "CPU seconds used in 1 s after the port went away";
  auto t0 = std::chrono::steady_clock::now();
  pro.reset();
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 500ms);
}

// ---- firmware identification (R7) ----

TEST(ProFirmwarePty, Legacy109IsIdentifiedByTheAliasProbe) {
  FakeBoard board;
  FakeFirmware fw;
  fw.kind = FakeFirmware::MOD60;
  fw.build = 10009;
  board.set_firmware(fw);
  auto pro = make_pro(board);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  auto info = pro->firmware_info();
  EXPECT_EQ(info.build_no, 10009);
  EXPECT_EQ(info.family, ProFirmwareInfo::FAMILY_1_0_9);
  EXPECT_FALSE(info.resolved_by_registers);
  EXPECT_EQ(info.probe, "reg 88 mirrors reg 28");
  EXPECT_EQ(info.rpm_scale, 2.0);
  EXPECT_EQ(info.battery, ProFirmwareInfo::BATTERY_REG24);
  EXPECT_EQ(info.summary(), "10009 (1.0.9 family)");
  EXPECT_EQ(info.version(), "1.0.9");
  EXPECT_TRUE(info.motion_allowed);
  // reg 64 is no longer polled; reg 40 only by the 10 s re-read
  for (const auto &h : board.frames()) EXPECT_NE(h.reg, 64);
  drive(*pro, 1.0, 0.0, 0.0, 600ms);
  auto st = pro->status_request();
  EXPECT_EQ(st.robot_firmware, 10009);
  EXPECT_EQ(st.battery1_SOC, 900);
  EXPECT_NEAR(st.linear_vel, 1000 * 2 * RPM_TO_MPS, 1e-4);
  EXPECT_EQ(board.frames().back().l, 175);
  // a link loss is followed by a fresh handshake
  const auto generation = info.generation;
  board.set_mode(FakeBoard::SILENT);
  std::this_thread::sleep_for(400ms);
  ASSERT_FALSE(pro->is_connected());
  board.set_firmware(fw);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms, generation));
  EXPECT_EQ(pro->firmware_info().family, ProFirmwareInfo::FAMILY_1_0_9);
}

TEST(ProFirmwarePty, Legacy200IsIdentifiedByReg88) {
  FakeBoard board;
  FakeFirmware fw;
  fw.kind = FakeFirmware::V200;
  fw.build = 10009;
  board.set_firmware(fw);
  auto pro = make_pro(board);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  auto info = pro->firmware_info();
  EXPECT_EQ(info.family, ProFirmwareInfo::FAMILY_2_0_0);
  EXPECT_EQ(info.probe, "reg 88 = 211, reg 28 differs");
  EXPECT_EQ(info.rpm_scale, 4.0);
  EXPECT_EQ(info.summary(), "10009 (2.0.0 family, version reg 211)");
  drive(*pro, 1.0, 0.0, 0.0, 400ms);
  auto st = pro->status_request();
  EXPECT_NEAR(st.linear_vel, 1000 * 4 * RPM_TO_MPS, 1e-4);
  EXPECT_EQ(st.battery1_SOC, 900);
  EXPECT_EQ(board.frames().back().l, 175);
}

TEST(ProFirmwarePty, Build20002) {
  FakeBoard board;
  FakeFirmware fw;
  fw.kind = FakeFirmware::MOD60;
  fw.build = 20002;
  board.set_firmware(fw);
  auto pro = make_pro(board);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  auto info = pro->firmware_info();
  EXPECT_EQ(info.family, ProFirmwareInfo::FAMILY_20002);
  EXPECT_EQ(info.rpm_scale, 2.0);
  EXPECT_EQ(info.version(), "2.0.2");
  drive(*pro, 1.0, 0.0, 0.0, 400ms);
  EXPECT_NEAR(pro->status_request().linear_vel, 1000 * 2 * RPM_TO_MPS, 1e-4);
  EXPECT_EQ(board.frames().back().l, 175);
}

TEST(ProFirmwarePty, Build20003ReadsCapabilitiesAndIgnores8000) {
  FakeBoard board;
  FakeFirmware fw;
  fw.kind = FakeFirmware::ID_REGS;
  fw.build = 20003;
  fw.overrides[20] = 0x8000;  // as if reg 20 were not implemented
  board.set_firmware(fw);
  auto pro = make_pro(board);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  auto info = pro->firmware_info();
  EXPECT_EQ(info.family, ProFirmwareInfo::FAMILY_ID_REGS);
  EXPECT_TRUE(info.resolved_by_registers);
  EXPECT_EQ(info.capabilities, 0x1DFF);
  EXPECT_EQ(info.version(), "2.0.3");
  EXPECT_EQ(info.source_hash_hex(), "601f05e6");
  EXPECT_EQ(info.build_date(), "2026-11-19");
  EXPECT_EQ(info.bootloader_id, 0x4CFE);
  EXPECT_EQ(info.protocol_version, 1);
  EXPECT_EQ(info.build_flags, 2);
  EXPECT_EQ(info.profile, "caps_0x1dff");
  EXPECT_EQ(info.rpm_scale, 2.0);  // CAP_RPM_HALF_SCALE, all edges
  EXPECT_EQ(info.battery, ProFirmwareInfo::BATTERY_REG24);
  EXPECT_EQ(info.summary(), "20003 (fw 2.0.3, src 601f05e6, 2026-11-19)");
  drive(*pro, 1.0, 0.0, 0.0, 1200ms);
  auto st = pro->status_request();
  EXPECT_NEAR(st.linear_vel, 1000 * 2 * RPM_TO_MPS, 1e-4);
  EXPECT_EQ(st.battery1_SOC, 900);
  EXPECT_EQ(st.motor1_temp, 0);  // 0x8000 is not data
  info = pro->firmware_info();
  EXPECT_GE(info.unsupported_replies, 1u);
  EXPECT_EQ(info.uart_errors, 4);
  EXPECT_EQ(info.frame_rejects, 7);
  // reg 20 asked about once, then dropped; 22 and 64 never polled
  auto frames = board.frames();
  EXPECT_EQ(std::count_if(frames.begin(), frames.end(),
                          [](const FakeBoard::HostFrame &h) { return h.reg == 20; }),
            1);
  for (const auto &h : frames) {
    EXPECT_NE(h.reg, 22);
    EXPECT_NE(h.reg, 64);
  }
  EXPECT_EQ(frames.back().l, 175);
}

TEST(ProFirmwarePty, UnknownBuildIsBlocked) {
  FakeBoard board;
  FakeFirmware fw;
  fw.kind = FakeFirmware::MOD60;
  fw.build = 10008;
  board.set_firmware(fw);
  auto pro = make_pro(board);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  auto info = pro->firmware_info();
  EXPECT_EQ(info.family, ProFirmwareInfo::FAMILY_UNKNOWN);
  EXPECT_FALSE(info.motion_allowed);
  EXPECT_EQ(info.profile, "blocked");
  EXPECT_EQ(info.summary(), "10008 (unknown build, no profile)");
  board.clear();
  drive(*pro, 1.0, 0.0, 40.0, 500ms);
  for (const auto &h : board.frames()) {
    EXPECT_EQ(h.l, 125);
    EXPECT_EQ(h.r, 125);
    EXPECT_EQ(h.f, 125);
  }
  auto st = pro->status_request();
  EXPECT_EQ(st.motion_blocked, RoverRobotics::MOTION_FIRMWARE);
  EXPECT_EQ(st.linear_vel, 0.0);
  EXPECT_TRUE(pro->is_connected());
}

TEST(ProFirmwarePty, UnknownBuildWithOverrideDrives) {
  FakeBoard board;
  FakeFirmware fw;
  fw.kind = FakeFirmware::MOD60;
  fw.build = 40621;  // a 2018 dev build; int16 on the wire is negative
  board.set_firmware(fw);
  auto pro = make_pro(board);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  EXPECT_FALSE(pro->firmware_info().motion_allowed);
  const auto generation = pro->firmware_info().generation;
  pro->set_allow_unknown_firmware(true);
  auto info = pro->firmware_info();
  EXPECT_GT(info.generation, generation);
  EXPECT_EQ(info.build_no, 40621);
  EXPECT_TRUE(info.motion_allowed);
  EXPECT_TRUE(info.override_used);
  EXPECT_EQ(info.profile, "conservative");
  EXPECT_EQ(info.rpm_scale, 2.0);
  for (int reg : {26, 38}) {
    EXPECT_EQ(std::count(info.poll_registers.begin(), info.poll_registers.end(), reg), 0)
        << "reg " << reg << " polled on a build of unknown meaning";
  }
  drive(*pro, 1.0, 0.0, 0.0, 400ms);
  EXPECT_EQ(board.frames().back().l, 175);
  EXPECT_NEAR(pro->status_request().linear_vel, 1000 * 2 * RPM_TO_MPS, 1e-4);
}

TEST(ProFirmwarePty, Reg40DisagreementStaysUnresolved) {
  FakeBoard board;
  FakeFirmware fw;
  fw.kind = FakeFirmware::MOD60;
  fw.build_cycle = {10009, 20002};
  board.set_firmware(fw);
  auto pro = make_pro(board);
  drive(*pro, 1.0, 0.0, 0.0, 1800ms);
  auto info = pro->firmware_info();
  EXPECT_EQ(info.state, ProFirmwareInfo::IDENTIFYING);
  EXPECT_EQ(info.build_no, 0);
  EXPECT_GT(info.build_disagreements, 10u);
  EXPECT_TRUE(info.overdue);
  EXPECT_TRUE(pro->is_connected());  // reg 2 is answered meanwhile
  board.clear();
  drive(*pro, 1.0, 0.0, 0.0, 200ms);
  auto frames = board.frames();
  ASSERT_FALSE(frames.empty());
  for (const auto &h : frames) EXPECT_EQ(h.l, 125);
  EXPECT_EQ(pro->status_request().motion_blocked, RoverRobotics::MOTION_FIRMWARE);
  // still retrying, and settles as soon as the answers agree
  fw.build_cycle.clear();
  fw.build = 20002;
  board.set_firmware(fw);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  EXPECT_EQ(pro->firmware_info().family, ProFirmwareInfo::FAMILY_20002);
}

TEST(ProFirmwarePty, NoReplyToReg40IsUnresolved) {
  FakeBoard board;
  FakeFirmware fw;
  fw.kind = FakeFirmware::MOD60;
  fw.silent_regs = {40};
  board.set_firmware(fw);
  auto pro = make_pro(board);
  drive(*pro, 1.0, 0.0, 0.0, 1800ms);
  auto info = pro->firmware_info();
  EXPECT_EQ(info.state, ProFirmwareInfo::IDENTIFYING);
  EXPECT_EQ(info.build_no, 0);
  EXPECT_EQ(info.build_disagreements, 0u);
  EXPECT_TRUE(info.overdue);
  EXPECT_TRUE(pro->is_connected());
  auto frames = board.frames();
  ASSERT_FALSE(frames.empty());
  for (const auto &h : frames) EXPECT_EQ(h.l, 125);
  // still asking for reg 40 at the end
  EXPECT_TRUE(std::any_of(frames.end() - 10, frames.end(),
                          [](const FakeBoard::HostFrame &h) { return h.reg == 40; }));
}

TEST(ProFirmwarePty, Reg40ChangeMidRunBlocksAndReidentifies) {
  FakeBoard board;
  FakeFirmware fw;
  fw.kind = FakeFirmware::MOD60;
  fw.build = 20002;
  board.set_firmware(fw);
  auto pro = make_pro(board);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  const auto generation = pro->firmware_info().generation;
  drive(*pro, 1.0, 0.0, 0.0, 300ms);
  ASSERT_EQ(board.frames().back().l, 175);
  // reflashed without the link dropping
  fw.kind = FakeFirmware::ID_REGS;
  fw.build = 20003;
  board.set_firmware(fw);
  board.clear();
  bool changed = false;
  auto end = std::chrono::steady_clock::now() + 11000ms;
  while (std::chrono::steady_clock::now() < end) {
    drive(*pro, 1.0, 0.0, 0.0, 50ms);
    auto info = pro->firmware_info();
    if (info.build_changes == 1 && info.state == ProFirmwareInfo::RESOLVED) {
      changed = true;
      break;
    }
  }
  ASSERT_TRUE(changed) << "reg 40 re-read did not notice the new build";
  auto info = pro->firmware_info();
  EXPECT_GT(info.generation, generation);
  EXPECT_EQ(info.previous_build_no, 20002);
  EXPECT_EQ(info.build_no, 20003);
  EXPECT_EQ(info.family, ProFirmwareInfo::FAMILY_ID_REGS);
  // every request of the second handshake went out with the motors neutral
  auto frames = board.frames();
  int handshake_frames = 0;
  for (const auto &h : frames) {
    if (h.reg == 1 || (h.reg >= 72 && h.reg <= 92)) {
      handshake_frames++;
      EXPECT_EQ(h.l, 125) << "reg " << int(h.reg);
    }
  }
  EXPECT_GE(handshake_frames, 10);
  drive(*pro, 1.0, 0.0, 0.0, 300ms);
  EXPECT_EQ(board.frames().back().l, 175);
}

// ---- weighted register poll ----

namespace {

// what the scheduler asks for in a simulated run of `seconds` at its frame
// rate; the frame at tick k is sent at k / frame_hz
std::map<int, int> simulate(ProPollScheduler &sched, double seconds,
                            double start_s = 0.0) {
  std::map<int, int> counts;
  const double hz = sched.rates().frame_hz;
  const int ticks = static_cast<int>(std::lround(seconds * hz));
  for (int k = 1; k <= ticks; k++) counts[sched.next(start_s + k / hz)]++;
  return counts;
}

// the poll list of a resolved fake board
std::vector<uint8_t> profile_registers(const FakeFirmware &fw) {
  FakeBoard board;
  board.set_firmware(fw);
  auto pro = make_pro(board);
  EXPECT_TRUE(wait_resolved(*pro, 1000ms));
  return pro->firmware_info().poll_registers;
}

FakeFirmware firmware_20002() {
  FakeFirmware fw;
  fw.kind = FakeFirmware::MOD60;
  fw.build = 20002;
  return fw;
}

FakeFirmware firmware_20003() {
  FakeFirmware fw;
  fw.kind = FakeFirmware::ID_REGS;
  fw.build = 20003;
  return fw;
}

double target_hz(const ProPollRates &r, uint8_t reg) {
  switch (ProPollScheduler::group_of(reg)) {
    case ProPollScheduler::GROUP_RPM: return r.rpm_hz;
    case ProPollScheduler::GROUP_FLIPPER: return r.flipper_hz;
    case ProPollScheduler::GROUP_CURRENT: return r.current_hz;
    default: return r.slow_hz;
  }
}

void expect_rates_within_10_percent(const std::vector<uint8_t> &regs) {
  ProPollScheduler sched;
  ProPollRates rates;  // defaults: 100 frames/s, rpm 30, flipper 10, current 5, slow 1
  sched.set_rates(rates);
  sched.set_registers(regs, 0.0);
  const auto counts = simulate(sched, 10.0);
  int total = 0;
  for (const auto &c : counts) total += c.second;
  EXPECT_EQ(total, 1000);  // one request per frame, never more
  EXPECT_EQ(counts.count(40) ? counts.at(40) : 0, 1);  // BuildNO at t = 10 s
  for (uint8_t reg : regs) {
    const double want = target_hz(rates, reg) * 10.0;
    const int got = counts.count(reg) ? counts.at(reg) : 0;
    EXPECT_GE(got, want * 0.9) << "reg " << int(reg);
    EXPECT_LE(got, want * 1.1) << "reg " << int(reg);
  }
  for (const auto &c : counts) {
    if (c.first == 40) continue;
    EXPECT_TRUE(std::find(regs.begin(), regs.end(), c.first) != regs.end())
        << "polled reg " << c.first << " is not in the profile";
  }
}

}  // namespace

TEST(ProPollScheduler, Profile20003RatesWithinTenPercent) {
  const auto regs = profile_registers(firmware_20003());
  // caps 0x1DFF: no SOC_A, diag counters; 22, 28, 30, 64 are not read
  const std::set<uint8_t> want = {2, 4, 10, 12, 20, 24, 26, 38, 46, 6, 8, 48, 94, 96};
  EXPECT_EQ(std::set<uint8_t>(regs.begin(), regs.end()), want);
  expect_rates_within_10_percent(regs);
}

TEST(ProPollScheduler, Profile20002RatesWithinTenPercent) {
  const auto regs = profile_registers(firmware_20002());
  const std::set<uint8_t> want = {2, 4, 10, 12, 20, 22, 24, 26, 38, 46, 6, 8};
  EXPECT_EQ(std::set<uint8_t>(regs.begin(), regs.end()), want);
  expect_rates_within_10_percent(regs);
}

TEST(ProPollScheduler, OverBudgetScalesEveryoneAndNeverExceedsTheFrameRate) {
  ProPollScheduler sched;
  ProPollRates rates;
  rates.frame_hz = 40;
  sched.set_rates(rates);
  const std::vector<uint8_t> regs = {2, 4, 46, 6, 8, 10, 12, 20, 24};
  sched.set_registers(regs, 0.0);
  // targets 60 + 30 + 10 + 2 = 102/s into 40 frames/s
  double sum = 0.0;
  for (const auto &e : sched.entries()) sum += e.rate_hz;
  EXPECT_NEAR(sum, 40.0, 1e-9);
  EXPECT_NEAR(sched.rate_of(2), 30.0 * 40 / 102, 1e-9);
  EXPECT_NEAR(sched.rate_of(20), 1.0 * 40 / 102, 1e-9);
  sched.build_recheck_s = 0;  // just the rotation
  const auto counts = simulate(sched, 100.0);
  int total = 0;
  for (const auto &c : counts) total += c.second;
  EXPECT_EQ(total, 4000);
  for (uint8_t reg : regs) {
    EXPECT_NEAR(counts.at(reg), sched.rate_of(reg) * 100, 0.05 * sched.rate_of(reg) * 100 + 1)
        << "reg " << int(reg);
  }
}

TEST(ProPollScheduler, SpareFramesGoToRpmAndRequestsAreSpreadEvenly) {
  ProPollScheduler sched;
  ProPollRates rates;
  rates.frame_hz = 150;
  sched.set_rates(rates);
  sched.set_registers({2, 4, 46, 6, 8, 10, 12, 20, 24}, 0.0);
  // 60 + 30 + 10 + 2 = 102 requested; 48 spare split over regs 2 and 4
  EXPECT_NEAR(sched.rate_of(2), 30 + 24, 1e-9);
  EXPECT_NEAR(sched.rate_of(4), 30 + 24, 1e-9);
  EXPECT_NEAR(sched.rate_of(46), 10, 1e-9);
  EXPECT_NEAR(sched.rate_of(24), 1, 1e-9);
  // the gap between two reads of the flipper angle stays near its period
  sched.build_recheck_s = 0;
  int last = -1, max_gap = 0;
  for (int k = 0; k < 3000; k++) {
    // after the first pass
    if (sched.next(k / 150.0) == 46 && k > 20) {
      if (last >= 0) max_gap = std::max(max_gap, k - last);
      last = k;
    }
  }
  EXPECT_LE(max_gap, 15 + 2);  // 150 / 10 frames, plus a little jitter
}

TEST(ProPollScheduler, DroppedRegisterIsNeverRequestedAndRpmIsKept) {
  ProPollScheduler sched;
  sched.set_rates(ProPollRates{});
  sched.set_registers({2, 4, 20, 24}, 0.0);
  sched.remove_register(20);
  sched.remove_register(2);  // the RPM registers keep the link alive
  EXPECT_EQ(sched.rate_of(20), 0.0);
  EXPECT_GT(sched.rate_of(2), 0.0);
  const auto counts = simulate(sched, 5.0);
  EXPECT_EQ(counts.count(20), 0u);
  EXPECT_GT(counts.at(24), 0);
}

TEST(ProPollScheduler, FirstPassReadsEveryRegisterOnce) {
  ProPollScheduler sched;
  sched.set_rates(ProPollRates{});
  const std::vector<uint8_t> regs = {2, 4, 10, 12, 20, 24, 46, 6, 8};
  sched.set_registers(regs, 0.0);
  // every other frame of the first 2 x 7 is the first pass, in list order;
  // the rotation keeps reading RPM in between
  std::vector<uint8_t> pass;
  std::map<int, int> rotation;
  for (int i = 0; i < 14; i++) {
    const int reg = sched.next(0.01 * i);
    if (i % 2 == 0) {
      pass.push_back(reg);
    } else {
      rotation[reg]++;
    }
  }
  EXPECT_EQ(pass, std::vector<uint8_t>({10, 12, 20, 24, 46, 6, 8}));
  EXPECT_GE(rotation[2], 2);
  EXPECT_GE(rotation[4], 2);
}

TEST(ProPollScheduler, RatesAreValidated) {
  ProPollRates r;
  r.frame_hz = 300;  // above the 150 ceiling
  r.rpm_hz = std::nan("");
  r.flipper_hz = 12;
  r.slow_hz = 0;
  const auto replaced = r.validate();
  EXPECT_EQ(replaced.size(), 3u);
  EXPECT_EQ(r.frame_hz, 100);
  EXPECT_EQ(r.rpm_hz, 30);
  EXPECT_EQ(r.flipper_hz, 12);
  EXPECT_EQ(r.slow_hz, 1);
  ProPollRates low;
  low.frame_hz = 10;
  low.validate();
  EXPECT_EQ(low.frame_hz, 100);
  ProPollRates edge;
  edge.frame_hz = 150;
  EXPECT_TRUE(edge.validate().empty());
}

TEST(ProPollPty, WireRateFollowsTheFrameBudget) {
  for (double hz : {50.0, 100.0, 150.0}) {
    FakeBoard board;
    board.set_reply_delay(4000us);  // the real board: ~4 ms per reply
    board.set_firmware(firmware_20003());
    auto pro = make_pro(board);
    ProPollRates rates;
    rates.frame_hz = hz;
    EXPECT_TRUE(pro->set_poll_rates(rates).empty());
    ASSERT_TRUE(wait_resolved(*pro, 1000ms));
    drive(*pro, 1.0, 0.0, 0.0, 300ms);
    board.clear();
    const auto st0 = pro->status_request();
    drive(*pro, 1.0, 0.0, 0.0, 2000ms);
    const auto st1 = pro->status_request();
    const auto frames = board.frames();
    const double sent = st1.tx_frames - st0.tx_frames;
    EXPECT_LE(frames.size(), 2 * hz + 12) << hz << " frames/s";
    EXPECT_GE(frames.size(), 2 * hz * 0.9) << hz << " frames/s";
    EXPECT_NEAR(sent, frames.size(), 12);
    // the replies kept up: one per frame
    EXPECT_GE(st1.rx_valid_frames - st0.rx_valid_frames, frames.size() * 0.95);
    EXPECT_TRUE(pro->is_connected());
    // every frame carries the current motor bytes
    int driving = 0;
    for (const auto &h : frames) driving += (h.l == 175 && h.r == 175);
    EXPECT_GE(driving, static_cast<int>(frames.size()) - 3);
  }
}

TEST(ProPollPty, ProfileDecidesWhatIsPolled) {
  for (const auto &fw : {firmware_20002(), firmware_20003()}) {
    FakeBoard board;
    board.set_firmware(fw);
    auto pro = make_pro(board);
    ASSERT_TRUE(wait_resolved(*pro, 1000ms));
    board.clear();
    drive(*pro, 0.0, 0.0, 0.0, 2500ms);
    std::map<int, int> counts;
    for (const auto &h : board.frames()) counts[h.reg]++;
    const auto info = pro->firmware_info();
    for (const auto &c : counts) {
      EXPECT_TRUE(std::find(info.poll_registers.begin(), info.poll_registers.end(),
                            c.first) != info.poll_registers.end() || c.first == 40)
          << fw.build << ": reg " << c.first << " polled";
    }
    for (int reg : {28, 30, 64}) EXPECT_EQ(counts.count(reg), 0u) << reg;
    // section B voltage and the dock's charger state, slow group
    for (int reg : {24, 26, 38}) EXPECT_GT(counts[reg], 0) << fw.build << ": reg " << reg;
    // 20002 reads both temperatures; 20003 drops 22 and reads fan + counters
    if (fw.build == 20002) {
      EXPECT_GT(counts[22], 0);
      EXPECT_EQ(counts.count(94), 0u);
    } else {
      EXPECT_EQ(counts.count(22), 0u);
      EXPECT_GT(counts[48], 0);
      EXPECT_GT(counts[94], 0);
    }
    // about 2.5 s of 30 Hz RPM and 10 Hz flipper (scaled by 100/107 or 100/105)
    EXPECT_NEAR(counts[2], 2.5 * 30 * 0.96, 2.5 * 30 * 0.12);
    EXPECT_NEAR(counts[46], 2.5 * 10 * 0.96, 2.5 * 10 * 0.15);
  }
}

TEST(ProPollPty, FreshnessAgesAndStaleRpm) {
  FakeBoard board;
  auto fw = firmware_20003();
  board.set_firmware(fw);
  auto pro = make_pro(board);
  auto st = pro->status_request();
  EXPECT_EQ(st.battery_age_ms, -1);  // nothing known before the handshake
  EXPECT_FALSE(st.rpm_fresh);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  drive(*pro, 1.0, 0.0, 0.0, 1500ms);
  st = pro->status_request();
  EXPECT_TRUE(st.rpm_fresh);
  EXPECT_NEAR(st.rpm_stale_ms, 3 * 1000 / (30 * 100.0 / 107), 1.0);
  EXPECT_GE(st.rpm_age_ms, 0);
  EXPECT_LT(st.rpm_age_ms, 60);       // 30 Hz: about 35 ms at worst
  EXPECT_GE(st.flipper_age_ms, 0);
  EXPECT_LT(st.flipper_age_ms, 160);  // 10 Hz
  EXPECT_GE(st.battery_age_ms, 0);
  EXPECT_LT(st.battery_age_ms, 1200); // 1 Hz
  EXPECT_NEAR(st.linear_vel, 1000 * 2 * RPM_TO_MPS, 1e-4);
  // the board stops answering the RPM registers but the link stays up
  fw.silent_regs = {2, 4};
  board.set_firmware(fw);
  drive(*pro, 1.0, 0.0, 0.0, 400ms);
  st = pro->status_request();
  EXPECT_TRUE(pro->is_connected());
  EXPECT_GT(st.rpm_age_ms, st.rpm_stale_ms);
  // odometry must not integrate this: linear_vel is the last reading, not now
  EXPECT_FALSE(st.rpm_fresh);
  fw.silent_regs.clear();
  board.set_firmware(fw);
  drive(*pro, 1.0, 0.0, 0.0, 200ms);
  st = pro->status_request();
  EXPECT_TRUE(st.rpm_fresh);
  EXPECT_LT(st.rpm_age_ms, 60);
}

TEST(ProPollPty, HandshakeKeepsItsPaceAndNeutralMotorsAtAnyFrameRate) {
  for (double hz : {20.0, 150.0}) {
    FakeBoard board;
    board.set_firmware(firmware_20003());
    auto pro = make_pro(board);
    ProPollRates rates;
    rates.frame_hz = hz;
    pro->set_poll_rates(rates);
    const auto t0 = std::chrono::steady_clock::now();
    // a command is already waiting while the board is identified
    std::atomic<bool> done{false};
    std::thread cmd([&] { while (!done) drive(*pro, 1.0, 0.0, 30.0, 50ms); });
    const bool resolved = wait_resolved(*pro, 1500ms);
    const auto took = std::chrono::steady_clock::now() - t0;
    auto frames = board.frames();
    done = true;
    cmd.join();
    ASSERT_TRUE(resolved) << hz;
    EXPECT_EQ(pro->firmware_info().family, ProFirmwareInfo::FAMILY_ID_REGS);
    // 3 x reg 40 (+ reg 2 between), reg 1, reg 84, 9 identity registers
    ASSERT_GE(frames.size(), 15u);
    for (const auto &h : frames) {
      if (h.reg == 1 || h.reg == 40 || (h.reg >= 72 && h.reg <= 92)) {
        EXPECT_EQ(h.l, 125) << hz << " reg " << int(h.reg);
        EXPECT_EQ(h.f, 125) << hz << " reg " << int(h.reg);
      }
    }
    // no faster than the R7 10 ms spacing, and no faster than the budget
    const double spacing_ms = std::max(10.0, 1000.0 / hz);
    const double took_ms = std::chrono::duration<double, std::milli>(took).count();
    EXPECT_GE(took_ms, 14 * spacing_ms * 0.9) << hz;
  }
}

// ---- FW 20004/20005: board gate, parameter bridge, firmware closed loop ----

namespace {

FakeFirmware firmware_2000x(uint16_t build, int boot_ms = 0) {
  FakeFirmware fw;
  fw.kind = FakeFirmware::ID_REGS;
  fw.build = build;
  fw.caps = 0x5DFF;                             // bit 14: reg 100 implemented
  fw.caps2 = build >= 20005 ? 0x007F : 0x003F;  // 20005 adds boot diagnostics
  fw.boot_ms = boot_ms;
  fw.status = 0x0022;  // NO_TABLE | DIRTY: first boot after flashing
  return fw;
}

bool wait_board_ready(ProProtocolObject &pro, std::chrono::milliseconds timeout,
                      unsigned long after = 0) {
  auto end = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < end) {
    const auto b = pro.board_info();
    if (b.ready && b.ready_count > after) return true;
    std::this_thread::sleep_for(5ms);
  }
  return false;
}

// the firmware defaults of a 20004..20006 board (ids 23..45: the 20007 and
// 20008-cl defaults, which such a board never sees)
const RoverRobotics::ProFwParamSpec &newest_012e(int id) {
  return id < PRO_FW_PARAM_COUNT_012E ? PRO_FW_PARAMS_012E[id] : PRO_FW_PARAMS_0130[id];
}

std::array<long, PRO_FW_PARAM_COUNT> default_targets() {
  std::array<long, PRO_FW_PARAM_COUNT> t{};
  for (int i = 0; i < PRO_FW_PARAM_COUNT; i++) {
    t[i] = i < PRO_FW_PARAM_COUNT_0117   ? PRO_FW_PARAMS_0117[i].def
           : i < PRO_FW_PARAM_COUNT_0120 ? PRO_FW_PARAMS_0120[i].def
                                         : newest_012e(i).def;
  }
  return t;
}

int count_cmd(const std::vector<FakeBoard::HostFrame> &frames, uint8_t cmd, int val = -1) {
  return static_cast<int>(std::count_if(
      frames.begin(), frames.end(), [cmd, val](const FakeBoard::HostFrame &h) {
        return h.cmd == cmd && (val < 0 || h.reg == val);
      }));
}

// every run of an armed command: true if each appears as exactly 3
// consecutive neutral frames
bool armed_runs_of_three(const std::vector<FakeBoard::HostFrame> &frames, uint8_t cmd) {
  for (size_t i = 0; i < frames.size();) {
    if (frames[i].cmd != cmd) {
      i++;
      continue;
    }
    size_t j = i;
    while (j < frames.size() && frames[j].cmd == cmd && frames[j].reg == frames[i].reg) {
      if (!frames[j].neutral()) return false;
      j++;
    }
    if (j - i != 3) return false;
    i = j;
  }
  return true;
}

std::unique_ptr<ProProtocolObject> ready_board(FakeBoard &board, const FakeFirmware &fw,
                                               ProControlMode mode = RoverRobotics::PRO_OPEN_LOOP) {
  board.set_firmware(fw);
  auto pro = make_pro(board);
  pro->set_fw_param_targets(default_targets());
  pro->set_control_mode(mode);
  return pro;
}

}  // namespace

TEST(ProFwBoardPty, BootWindowOfZerosBlocksMotionUntilTheBoardIsReady) {
  // FW 20005 after power-up: about 25 s of zeros for status, parameters and
  // loop counter before the main loop runs (bench 2026-11-20)
  FakeBoard board;
  const auto boot = std::chrono::steady_clock::now();
  auto pro = ready_board(board, firmware_2000x(20005, 25000));
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  drive(*pro, 1.0, 0.0, 30.0, 2000ms);
  auto b = pro->board_info();
  EXPECT_TRUE(b.applicable);
  EXPECT_FALSE(b.ready);
  EXPECT_EQ(b.caps2, 0x007F);
  EXPECT_EQ(b.phase, ProBoardInfo::PHASE_BOOT);
  EXPECT_NE(b.reason.find("param status 0x0000"), std::string::npos) << b.reason;
  EXPECT_NE(b.reason.find("loop counter 0 not advancing"), std::string::npos) << b.reason;
  EXPECT_FALSE(pro->firmware_motion_allowed());
  EXPECT_EQ(pro->status_request().motion_blocked, RoverRobotics::MOTION_FIRMWARE);
  EXPECT_TRUE(pro->is_connected());  // zeros are valid replies: link up, not ready
  while (std::chrono::steady_clock::now() - boot < 24500ms) {
    drive(*pro, 1.0, 0.0, 30.0, 500ms);
  }
  EXPECT_FALSE(pro->board_info().ready);
  auto frames = board.frames();
  ASSERT_GT(frames.size(), 2000u);
  for (const auto &h : frames) {
    ASSERT_TRUE(h.neutral()) << "motion during the boot window";
    ASSERT_EQ(h.cmd, 10) << "no parameter traffic before the board is up";
  }
  board.clear();
  bool ready = false;
  while (!ready && std::chrono::steady_clock::now() - boot < 32000ms) {
    drive(*pro, 1.0, 0.0, 30.0, 100ms);
    ready = pro->board_info().ready;
  }
  ASSERT_TRUE(ready);
  const double waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - boot).count();
  EXPECT_GE(waited, 25.0);
  EXPECT_LT(waited, 29.0);
  drive(*pro, 1.0, 0.0, 30.0, 400ms);
  EXPECT_EQ(board.frames().back().l, 175);
  EXPECT_EQ(board.frames().back().f, 155);
  b = pro->board_info();
  EXPECT_EQ(b.param_status, 0x0022);  // NO_TABLE | DIRTY is a normal first boot
  EXPECT_EQ(b.value[11], 2817);
  EXPECT_TRUE(b.bounds_from_board);
  EXPECT_EQ(b.writes_ok + b.writes_failed, 0u);  // configured = defaults
}

TEST(ProFwBoardPty, StartupWritesOnlyTheValuesThatDifferAndVerifiesThem) {
  FakeBoard board;
  board.set_firmware(firmware_2000x(20005));
  auto pro = make_pro(board);
  auto t = default_targets();
  t[4] = 1868;  // KV_L, KV_R from a measured sweep
  t[5] = 1879;
  pro->set_fw_param_targets(t);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  const auto f = board.frames();
  EXPECT_EQ(count_cmd(f, 243), 2);
  EXPECT_EQ(count_cmd(f, 242), 2);
  std::set<int> ids;
  for (size_t i = 0; i < f.size(); i++) {
    if (f[i].cmd != 243) continue;
    ASSERT_GE(i, 2u);
    // 241 id, 242 hi, 243 lo back to back, motors neutral, nothing between
    EXPECT_EQ(f[i - 1].cmd, 242);
    EXPECT_EQ(f[i - 2].cmd, 241);
    EXPECT_TRUE(f[i].neutral() && f[i - 1].neutral() && f[i - 2].neutral());
    ids.insert(f[i - 2].reg);
    const int value = (f[i - 1].reg << 8) | f[i].reg;
    EXPECT_EQ(value, t[f[i - 2].reg]);
  }
  EXPECT_EQ(ids, std::set<int>({4, 5}));
  for (const auto &h : f) {
    if (h.cmd != 10) {
      EXPECT_TRUE(h.neutral());
    }
  }
  EXPECT_EQ(count_cmd(f, 240), 0);  // open loop: the board is already there
  EXPECT_EQ(count_cmd(f, 244), 0);
  EXPECT_EQ(count_cmd(f, 245), 0);
  EXPECT_EQ(board.param(4), 1868);
  EXPECT_EQ(board.param(5), 1879);
  const auto b = pro->board_info();
  EXPECT_EQ(b.writes_ok, 2u);
  EXPECT_EQ(b.writes_failed, 0u);
  EXPECT_TRUE(b.sync_error.empty()) << b.sync_error;
  EXPECT_EQ(b.value[4], 1868);
  EXPECT_EQ(b.value[5], 1879);
  EXPECT_EQ(b.last_write, (5 << 8) | 1);  // id 5, OK
  // a restart of the driver against the same board writes nothing
  pro.reset();
  board.clear();
  pro = make_pro(board);
  pro->set_fw_param_targets(t);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  EXPECT_EQ(count_cmd(board.frames(), 243), 0);
}

TEST(ProFwBoardPty, OutOfRangeIsRejectedWithTheReason) {
  FakeBoard board;
  auto fw = firmware_2000x(20004);
  fw.refuse_ids = {0};  // the board answers OUT_OF_RANGE for KP
  auto pro = ready_board(board, fw);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  board.clear();
  ProFwResult r = pro->fw_param_set(12, 50);  // WATCHDOG_MS min is 100
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("fw_protection.watchdog_ms = 50 is outside [100, 1000]"), std::string::npos)
      << r.message;
  r = pro->fw_param_set(18, 600);  // BAT_OC_TRIP can only be lowered
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("outside [200, 512]"), std::string::npos) << r.message;
  EXPECT_EQ(count_cmd(board.frames(), 241), 0);  // rejected without traffic
  // the board's own result code comes back as the reason
  r = pro->fw_param_set(0, 200);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("OUT_OF_RANGE"), std::string::npos) << r.message;
  EXPECT_EQ(board.param(0), 150);
  EXPECT_EQ(pro->board_info().value[0], 150);
  EXPECT_EQ(pro->board_info().target[0], 150);
  // a good one goes through and becomes the target
  r = pro->fw_param_set(1, 80);
  EXPECT_TRUE(r.ok) << r.message;
  EXPECT_EQ(board.param(1), 80);
  EXPECT_EQ(pro->board_info().target[1], 80);
  EXPECT_TRUE(pro->board_info().ready);
}

TEST(ProFwBoardPty, LiveSetWhileMovingIsRejected) {
  FakeBoard board;
  auto pro = ready_board(board, firmware_2000x(20005));
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  std::atomic<bool> done{false};
  std::thread cmd([&] { while (!done) drive(*pro, 0.5, 0.0, 0.0, 50ms); });
  std::this_thread::sleep_for(400ms);
  board.clear();
  ProFwResult r = pro->fw_param_set(0, 160);
  const ProFwResult m = pro->set_control_mode(RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  done = true;
  cmd.join();
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("only runs while the robot is stopped"), std::string::npos)
      << r.message;
  EXPECT_FALSE(m.ok);
  EXPECT_NE(m.message.find("only while the robot is stopped"), std::string::npos)
      << m.message;
  EXPECT_EQ(count_cmd(board.frames(), 241), 0);
  EXPECT_EQ(count_cmd(board.frames(), 240), 0);
  EXPECT_EQ(board.param(0), 150);
  // stopped: the same set is applied, motors neutral while it runs
  std::this_thread::sleep_for(500ms);
  board.clear();
  r = pro->fw_param_set(0, 160);
  EXPECT_TRUE(r.ok) << r.message;
  EXPECT_EQ(board.param(0), 160);
  for (const auto &h : board.frames()) EXPECT_TRUE(h.neutral());
}

TEST(ProFwBoardPty, SaveIsRefusedUntilAllowedThenArmedAndConfirmed) {
  FakeBoard board;
  auto pro = ready_board(board, firmware_2000x(20005));
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  ASSERT_TRUE(pro->fw_param_set(4, 1868).ok);
  EXPECT_TRUE(board.param_status() & 0x20);  // DIRTY
  board.clear();
  ProFwResult r = pro->fw_save();  // allow_firmware_param_save defaults to false
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("allow_firmware_param_save is false"), std::string::npos)
      << r.message;
  EXPECT_EQ(count_cmd(board.frames(), 244), 0);
  EXPECT_EQ(board.saves(), 0);
  pro->set_allow_firmware_param_save(true);
  r = pro->fw_save();
  EXPECT_TRUE(r.ok) << r.message;
  EXPECT_NE(r.message.find("save count 1"), std::string::npos) << r.message;
  EXPECT_EQ(board.saves(), 1);
  EXPECT_EQ(count_cmd(board.frames(), 244, 0xA5), 3);
  EXPECT_TRUE(armed_runs_of_three(board.frames(), 244));
  EXPECT_FALSE(pro->board_info().param_status & 0x20);  // DIRTY cleared
  // factory defaults: RAM only, and they become the targets (the protection
  // limits too, so only with permission)
  board.clear();
  pro->set_allow_firmware_protection_params(true);
  r = pro->fw_factory_reset();
  EXPECT_TRUE(r.ok) << r.message;
  EXPECT_EQ(count_cmd(board.frames(), 245, 0x5A), 3);
  EXPECT_TRUE(armed_runs_of_three(board.frames(), 245));
  EXPECT_EQ(board.param(4), 1843);
  EXPECT_EQ(pro->board_info().target[4], 1843);
  EXPECT_EQ(board.saves(), 1);  // not saved
  EXPECT_TRUE(pro->board_info().ready);
}

TEST(ProFwBoardPty, FirmwareClosedLoopIsEnteredAndLeftWithThreeFramesAndConfirmed) {
  FakeBoard board;
  auto pro = ready_board(board, firmware_2000x(20005),
                         RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  std::atomic<bool> done{false};
  std::thread cmd([&] { while (!done) drive(*pro, 0.5, 0.0, 0.0, 50ms); });
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  done = true;
  cmd.join();
  auto f = board.frames();
  EXPECT_EQ(count_cmd(f, 240, 1), 3);
  EXPECT_EQ(count_cmd(f, 240, 0), 0);
  EXPECT_TRUE(armed_runs_of_three(f, 240));
  // nothing moved before the board confirmed closed loop (reg 110 = 2)
  size_t entry = 0;
  for (size_t i = 0; i < f.size(); i++) {
    if (f[i].cmd == 240) entry = i;
  }
  bool read_110_after = false;
  for (size_t i = 0; i < f.size(); i++) {
    if (i <= entry + 3) {
      EXPECT_TRUE(f[i].neutral()) << i;
    }
    if (i > entry && f[i].cmd == 10 && f[i].reg == 110) read_110_after = true;
  }
  EXPECT_TRUE(read_110_after);
  EXPECT_EQ(board.drive_mode(), 2);
  auto b = pro->board_info();
  EXPECT_TRUE(b.closed_loop_confirmed);
  EXPECT_EQ(b.mode_active, RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  EXPECT_EQ(b.drive_mode, 2);
  EXPECT_EQ(b.reg50, 1);
  // the bytes are setpoints: 0.5 m/s = 25 steps = 7042 ERPM at SP_SCALE 2817
  drive(*pro, 0.5, 0.0, 0.0, 800ms);
  EXPECT_EQ(board.frames().back().l, 150);
  b = pro->board_info();
  EXPECT_EQ(b.setpoint[0], 25 * 2817 / 10);
  EXPECT_NEAR(b.measured[0] / 14085.0, 0.5, 0.01);
  EXPECT_GE(b.telemetry_age_ms, 0);
  // leave (stopped)
  std::this_thread::sleep_for(400ms);
  board.clear();
  ProFwResult r = pro->set_control_mode(RoverRobotics::PRO_OPEN_LOOP);
  EXPECT_TRUE(r.ok) << r.message;
  EXPECT_EQ(count_cmd(board.frames(), 240, 0), 3);
  EXPECT_TRUE(armed_runs_of_three(board.frames(), 240));
  EXPECT_EQ(board.drive_mode(), 0);
  EXPECT_FALSE(pro->board_info().closed_loop_confirmed);
  drive(*pro, 0.5, 0.0, 0.0, 300ms);
  EXPECT_EQ(board.frames().back().l, 150);
  // back in, then the driver exits while in closed loop
  std::this_thread::sleep_for(400ms);
  r = pro->set_control_mode(RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  EXPECT_TRUE(r.ok) << r.message;
  EXPECT_EQ(board.drive_mode(), 2);
  board.clear();
  pro.reset();
  f = board.frames();
  ASSERT_GE(f.size(), 6u);
  // neutral stop frames first, then 3x 240/0, confirmed through reg 110
  size_t first_exit = f.size();
  for (size_t i = 0; i < f.size(); i++) {
    if (f[i].cmd == 240) {
      first_exit = i;
      break;
    }
  }
  ASSERT_LT(first_exit, f.size());
  ASSERT_GE(first_exit, 3u);
  for (size_t i = first_exit - 3; i < first_exit; i++) {
    EXPECT_EQ(f[i].cmd, 10);
    EXPECT_TRUE(f[i].neutral());
  }
  EXPECT_EQ(count_cmd(f, 240, 0), 3);
  EXPECT_TRUE(armed_runs_of_three(f, 240));
  EXPECT_EQ(f.back().cmd, 10);
  EXPECT_EQ(f.back().reg, 110);
  EXPECT_EQ(board.drive_mode(), 0);
}

TEST(ProFwBoardPty, LinkLossRecoveryReentersClosedLoop) {
  FakeBoard board;
  auto pro = ready_board(board, firmware_2000x(20005),
                         RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  ASSERT_EQ(board.drive_mode(), 2);
  // a short link loss: the board stayed in closed loop, nothing to re-arm
  auto n = pro->board_info().ready_count;
  board.set_mode(FakeBoard::SILENT);
  drive(*pro, 0.5, 0.0, 0.0, 400ms);
  ASSERT_FALSE(pro->is_connected());
  EXPECT_FALSE(pro->board_info().ready);
  board.clear();
  board.resume();
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms, n));
  EXPECT_EQ(count_cmd(board.frames(), 240), 0);
  EXPECT_TRUE(pro->board_info().closed_loop_confirmed);
  // the board lost power while the link was down: open loop again, so the
  // driver re-enters with 3 frames before anything moves
  n = pro->board_info().ready_count;
  board.set_mode(FakeBoard::SILENT);
  drive(*pro, 0.5, 0.0, 0.0, 400ms);
  ASSERT_FALSE(pro->is_connected());
  board.clear();
  board.reset_board(0);
  std::atomic<bool> done{false};
  std::thread cmd([&] { while (!done) drive(*pro, 0.5, 0.0, 0.0, 50ms); });
  const bool ready = wait_board_ready(*pro, 5000ms, n);
  done = true;
  cmd.join();
  ASSERT_TRUE(ready);
  const auto f = board.frames();
  EXPECT_EQ(count_cmd(f, 240, 1), 3);
  EXPECT_TRUE(armed_runs_of_three(f, 240));
  size_t entry = 0;
  for (size_t i = 0; i < f.size(); i++) {
    if (f[i].cmd == 240) entry = i;
  }
  for (size_t i = 0; i <= entry; i++) EXPECT_TRUE(f[i].neutral()) << i;
  EXPECT_EQ(board.drive_mode(), 2);
  drive(*pro, 0.5, 0.0, 0.0, 300ms);
  EXPECT_EQ(board.frames().back().l, 150);
}

TEST(ProFwBoardPty, BoardResetWithoutLinkLossClosesTheGateAndResyncs) {
  FakeBoard board;
  board.set_firmware(firmware_2000x(20005));
  auto pro = make_pro(board);
  auto t = default_targets();
  t[4] = 1868;
  pro->set_fw_param_targets(t);
  pro->set_control_mode(RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  ASSERT_EQ(board.param(4), 1868);
  const auto n = pro->board_info().ready_count;
  // a reset by cmd 230 or the watchdog: replies continue (zeros), RAM back to
  // the stored table (defaults), open loop
  board.reset_board(1500);
  const auto t0 = std::chrono::steady_clock::now();
  while (pro->board_info().ready && std::chrono::steady_clock::now() - t0 < 1500ms) {
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_FALSE(pro->board_info().ready);
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 1000ms);
  board.clear();
  drive(*pro, 0.5, 0.0, 0.0, 300ms);
  for (const auto &h : board.frames()) EXPECT_TRUE(h.neutral());
  ASSERT_TRUE(wait_board_ready(*pro, 6000ms, n));
  EXPECT_EQ(board.param(4), 1868);  // written again
  EXPECT_EQ(board.drive_mode(), 2);  // and closed loop re-entered
  EXPECT_EQ(count_cmd(board.frames(), 240, 1), 3);
}

TEST(ProFwBoardPty, ParameterOutsideItsBoundsKeepsTheGateClosed) {
  FakeBoard board;
  auto fw = firmware_2000x(20005);
  fw.stored = {{11, 60000}};  // what a broken table would look like
  auto pro = ready_board(board, fw);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  drive(*pro, 1.0, 0.0, 0.0, 2000ms);
  const auto b = pro->board_info();
  EXPECT_FALSE(b.ready);
  EXPECT_NE(b.reason.find("SP_SCALE = 60000 outside [100, 3000]"), std::string::npos) << b.reason;
  for (const auto &h : board.frames()) EXPECT_TRUE(h.neutral());
  board.set_param(11, 2817);
  ASSERT_TRUE(wait_board_ready(*pro, 3000ms));
}

TEST(ProFwBoardPty, StoppedLoopCounterClosesTheGate) {
  FakeBoard board;
  auto pro = ready_board(board, firmware_2000x(20005));
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  const auto n = pro->board_info().ready_count;
  board.freeze_loop(true);
  const auto t0 = std::chrono::steady_clock::now();
  while (pro->board_info().ready && std::chrono::steady_clock::now() - t0 < 6000ms) {
    std::this_thread::sleep_for(10ms);
  }
  const auto b = pro->board_info();
  EXPECT_FALSE(b.ready);
  EXPECT_NE(b.reason.find("loop counter"), std::string::npos) << b.reason;
  board.freeze_loop(false);
  ASSERT_TRUE(wait_board_ready(*pro, 3000ms, n));
}

TEST(ProFwBoardPty, Board20003HasNoParameterOrClosedLoopTraffic) {
  FakeBoard board;
  auto fw = firmware_20003();
  fw.overrides[2] = 0;  // tracks at rest, so a mode change is allowed
  fw.overrides[4] = 0;
  board.set_firmware(fw);
  auto pro = make_pro(board);
  pro->set_fw_param_targets(default_targets());
  pro->set_allow_firmware_param_save(true);
  EXPECT_TRUE(pro->set_control_mode(RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP).ok);  // recorded
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  drive(*pro, 1.0, 0.0, 0.0, 1200ms);
  const auto b = pro->board_info();
  EXPECT_FALSE(b.applicable);
  EXPECT_EQ(b.phase, ProBoardInfo::PHASE_NONE);
  EXPECT_EQ(b.mode_active, RoverRobotics::PRO_OPEN_LOOP);
  EXPECT_NE(b.mode_error.find("needs FW 20004"), std::string::npos) << b.mode_error;
  const auto f = board.frames();
  for (const auto &h : f) {
    ASSERT_EQ(h.cmd, 10);
    ASSERT_LT(h.reg, 100) << "reg " << int(h.reg);
  }
  EXPECT_EQ(f.back().l, 175);  // open loop, unchanged
  EXPECT_TRUE(pro->firmware_motion_allowed());
  std::this_thread::sleep_for(400ms);
  EXPECT_FALSE(pro->fw_param_set(0, 100).ok);
  EXPECT_FALSE(pro->fw_save().ok);
  EXPECT_FALSE(pro->fw_factory_reset().ok);
  const ProFwResult m = pro->set_control_mode(RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  EXPECT_FALSE(m.ok);
  EXPECT_NE(m.message.find("needs FW 20004"), std::string::npos) << m.message;
  EXPECT_TRUE(pro->set_control_mode(RoverRobotics::PRO_HOST_CLOSED_LOOP).ok);
  for (const auto &h : board.frames()) ASSERT_EQ(h.cmd, 10);
}

TEST(ProPollScheduler, TelemetryShareIsConfigurableForTuning) {
  // pro_poll_telemetry_min_share 0.7 at 150 frames/s: telemetry gets 105/s, the rest 45/s
  const std::vector<uint8_t> regs = {2, 4, 10, 12, 20, 24, 46, 6, 8, 48, 94, 96,
                                     116, 118, 120, 122, 124, 126, 128, 130, 112, 114};
  for (double share : {0.3, 0.7}) {
    ProPollScheduler sched;
    ProPollRates rates;
    rates.frame_hz = 150.0;
    rates.telemetry_min_share = share;
    sched.set_rates(rates);
    sched.set_registers(regs, 0.0);
    for (uint8_t r : {116, 118, 120, 122, 124, 126}) sched.set_register_rate(r, 20);
    for (uint8_t r : {128, 130, 112, 114}) sched.set_register_rate(r, 5);
    double tel = 0.0, total = 0.0;
    for (const auto &e : sched.entries()) {
      total += e.rate_hz;
      if (e.group == ProPollScheduler::GROUP_TELEMETRY) tel += e.rate_hz;
    }
    EXPECT_NEAR(total, 150.0, 1e-9);
    // targets: base 105/s, telemetry 140/s; budget = max(150 - 105, share * 150), capped at 140
    EXPECT_NEAR(tel, std::min(140.0, std::max(45.0, share * 150.0)), 1e-9) << share;
  }
  ProPollRates bad;
  bad.telemetry_min_share = 1.5;
  EXPECT_FALSE(bad.validate().empty());
  EXPECT_DOUBLE_EQ(bad.telemetry_min_share, 0.3);
}

TEST(ProPollScheduler, TelemetryTakesTheFramesTheOthersLeave) {
  const std::vector<uint8_t> base = {2, 4, 10, 12, 20, 24, 46, 6, 8, 48, 94, 96};
  const std::vector<uint8_t> monitor = {104, 110, 132};
  const std::vector<uint8_t> telemetry = {116, 118, 120, 122, 124, 126, 128, 130, 112, 114, 134};
  auto plan = [&](double frame_hz) {
    ProPollScheduler sched;
    ProPollRates rates;
    rates.frame_hz = frame_hz;
    sched.set_rates(rates);
    std::vector<uint8_t> regs = base;
    regs.insert(regs.end(), monitor.begin(), monitor.end());
    regs.insert(regs.end(), telemetry.begin(), telemetry.end());
    sched.set_registers(regs, 0.0);
    sched.set_register_rate(104, 2);
    sched.set_register_rate(132, 2);
    sched.set_register_rate(110, 5);
    for (uint8_t r : {116, 118, 120, 122, 124, 126}) sched.set_register_rate(r, 20);
    for (uint8_t r : {128, 130, 112, 114}) sched.set_register_rate(r, 5);
    sched.set_register_rate(134, 1);
    return sched;
  };
  for (double hz : {110.0, 150.0}) {
    auto sched = plan(hz);
    double total = 0.0, tel = 0.0;
    for (const auto &e : sched.entries()) {
      total += e.rate_hz;
      if (e.group == ProPollScheduler::GROUP_TELEMETRY) tel += e.rate_hz;
    }
    EXPECT_NEAR(total, hz, 1e-9);
    // base 105 + monitor 9 = 114/s of targets; telemetry 141/s
    const double tel_budget = std::max(hz - 114.0, 0.3 * hz);
    EXPECT_NEAR(tel, tel_budget, 1e-9) << hz;
    EXPECT_NEAR(sched.rate_of(116), 20.0 * tel_budget / 141.0, 1e-9);
    EXPECT_NEAR(sched.rate_of(2), 30.0 * (hz - tel_budget) / 114.0, 1e-9);
    EXPECT_NEAR(sched.rate_of(110), 5.0 * (hz - tel_budget) / 114.0, 1e-9);
    sched.build_recheck_s = 0;
    const auto counts = simulate(sched, 20.0);
    for (const auto &e : sched.entries()) {
      EXPECT_NEAR(counts.at(e.reg), e.rate_hz * 20.0, 0.1 * e.rate_hz * 20.0 + 2)
          << "reg " << int(e.reg) << " at " << hz;
    }
  }
  // with room to spare telemetry gets its full rate and the base keeps its own
  ProPollScheduler roomy;
  ProPollRates rates;
  rates.frame_hz = 150;
  roomy.set_rates(rates);
  roomy.set_registers({2, 4, 46, 104, 116}, 0.0);
  roomy.set_register_rate(104, 2);
  roomy.set_register_rate(116, 20);
  EXPECT_NEAR(roomy.rate_of(116), 20.0, 1e-9);
  EXPECT_NEAR(roomy.rate_of(46), 10.0, 1e-9);
  EXPECT_NEAR(roomy.rate_of(104), 2.0, 1e-9);
  EXPECT_NEAR(roomy.rate_of(2) + roomy.rate_of(4), 150.0 - 32.0, 1e-9);
}

// ---- coordinator additions: 20006 gate, layout check, tiers, host mode, one record ----

namespace {

FakeFirmware firmware_20006(int boot_ms = 0) {
  FakeFirmware fw = firmware_2000x(20006, boot_ms);
  fw.caps2 = 0x01FF;
  return fw;
}

std::unique_ptr<ProProtocolObject> make_pro_host(FakeBoard &board, double kp, double ki) {
  return std::make_unique<ProProtocolObject>(board.device(), "serial",
                                             Control::INDEPENDENT_WHEEL,
                                             Control::pid_gains{static_cast<float>(kp),
                                                                static_cast<float>(ki), 0});
}

}  // namespace

TEST(ProFwBoardPty, InitGateOf20006UsesBootStage) {
  FakeBoard board;
  const auto boot = std::chrono::steady_clock::now();
  auto pro = ready_board(board, firmware_20006(3000));
  ASSERT_TRUE(wait_resolved(*pro, 1500ms));  // 40, 72..92 answer through the gate
  drive(*pro, 1.0, 0.0, 0.0, 1000ms);
  auto b = pro->board_info();
  EXPECT_FALSE(b.ready);
  EXPECT_EQ(b.caps2, 0x01FF);
  EXPECT_NE(b.reason.find("boot stage 0x0004"), std::string::npos) << b.reason;
  for (const auto &h : board.frames()) {
    ASSERT_TRUE(h.neutral());
    ASSERT_EQ(h.cmd, 10);
  }
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  EXPECT_GE(std::chrono::steady_clock::now() - boot, 3000ms);
  b = pro->board_info();
  EXPECT_EQ(b.boot_stage, 0x00FF);
  EXPECT_EQ(b.flipper_offset, 0x8000);  // never calibrated, left alone
  EXPECT_EQ(board.flipper_offset_writes(), 0);
  // reg 154 is monitored: a reset drops the stage and closes the gate
  const auto n = b.ready_count;
  board.reset_board(800);
  const auto t0 = std::chrono::steady_clock::now();
  while (pro->board_info().ready && std::chrono::steady_clock::now() - t0 < 1500ms) {
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_FALSE(pro->board_info().ready);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms, n));
}

TEST(ProFwBoardPty, FlipperOffsetOf20006IsWrittenOnlyWhenItDiffers) {
  FakeBoard board;
  auto fw = firmware_20006();
  fw.flipper_offset = 120;
  board.set_firmware(fw);
  auto pro = make_pro(board);
  pro->set_fw_param_targets(default_targets());
  pro->set_flipper_offset_target(120);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  EXPECT_EQ(board.flipper_offset_writes(), 0);
  EXPECT_EQ(pro->board_info().flipper_offset, 120);
  ProFwResult r = pro->fw_param_set(RoverRobotics::PRO_FW_FLIPPER_OFFSET_ID, 400);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("outside [0, 359]"), std::string::npos) << r.message;
  board.clear();
  r = pro->fw_param_set(RoverRobotics::PRO_FW_FLIPPER_OFFSET_ID, 95);
  EXPECT_TRUE(r.ok) << r.message;
  EXPECT_EQ(board.flipper_offset(), 95);
  EXPECT_EQ(pro->board_info().flipper_offset_target, 95);
  const auto f = board.frames();
  ASSERT_EQ(count_cmd(f, 243), 1);
  for (size_t i = 0; i < f.size(); i++) {
    if (f[i].cmd == 243) {
      EXPECT_EQ(f[i - 2].reg, 64);
    }
  }
  // a 20005 has no id 64
  FakeBoard old;
  auto pro5 = ready_board(old, firmware_2000x(20005));
  ASSERT_TRUE(wait_board_ready(*pro5, 5000ms));
  EXPECT_FALSE(pro5->fw_param_set(RoverRobotics::PRO_FW_FLIPPER_OFFSET_ID, 95).ok);
}

TEST(ProFwBoardPty, UnknownLayoutRefusesWritesButOpenLoopDrives) {
  FakeBoard board;
  auto fw = firmware_2000x(20005);
  fw.overrides[102] = 0x0118;  // a newer table
  board.set_firmware(fw);
  auto pro = make_pro(board);
  auto t = default_targets();
  t[4] = 1868;
  pro->set_fw_param_targets(t);
  pro->set_control_mode(RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  auto b = pro->board_info();
  EXPECT_NE(b.layout_error.find("0x0118"), std::string::npos) << b.layout_error;
  EXPECT_EQ(b.mode_active, RoverRobotics::PRO_OPEN_LOOP);
  EXPECT_NE(b.mode_error.find("layout"), std::string::npos) << b.mode_error;
  EXPECT_EQ(count_cmd(board.frames(), 241), 0);  // not even the bounds
  EXPECT_EQ(count_cmd(board.frames(), 240), 0);
  EXPECT_EQ(board.param(4), 1843);
  EXPECT_FALSE(pro->fw_param_set(0, 160).ok);
  pro->set_allow_firmware_param_save(true);
  EXPECT_FALSE(pro->fw_save().ok);
  EXPECT_FALSE(pro->fw_factory_reset().ok);
  drive(*pro, 1.0, 0.0, 0.0, 400ms);
  EXPECT_EQ(board.frames().back().l, 175);
}

TEST(ProFwBoardPty, ProtectionTargetLeftAloneIsNotWritten) {
  FakeBoard board;
  auto fw = firmware_2000x(20005);
  fw.stored = {{12, 500}};  // WATCHDOG_MS 500 on the board
  board.set_firmware(fw);
  auto pro = make_pro(board);
  auto t = default_targets();
  t[12] = -1;  // what the driver sends without allow_firmware_protection_params
  pro->set_fw_param_targets(t);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  EXPECT_EQ(count_cmd(board.frames(), 243), 0);
  EXPECT_EQ(board.param(12), 500);
  EXPECT_EQ(pro->board_info().value[12], 500);
}

TEST(ProControlModes, ControllerRecordInOpenLoop) {
  FakeBoard board;
  board.set_firmware(firmware_20003());
  auto pro = make_pro(board);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  drive(*pro, 0.5, 0.0, 0.0, 400ms);
  const auto c = pro->controller_state();
  EXPECT_EQ(c.mode, RoverRobotics::PRO_OPEN_LOOP);
  EXPECT_TRUE(c.valid);
  EXPECT_NEAR(c.setpoint[0], 0.5 * 14085, 1);
  EXPECT_NEAR(c.measured[0], 2000, 1);  // reg 2 = 1000, x2
  EXPECT_NEAR(c.effort[0], 25 * 8, 1e-9);
  EXPECT_EQ(c.integral[0], 0);
  EXPECT_GE(c.age_ms, 0);
  EXPECT_LT(c.age_ms, 100);
}

TEST(ProControlModes, HostFeedforwardAndAntiWindup) {
  FakeBoard board;
  board.set_firmware(firmware_20003());  // regs 2/4 = 1000: 0.14 m/s, always
  auto pro = make_pro_host(board, 0.0, 1.0);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  // saturated far above the measured speed: the integral must not build up
  drive(*pro, 2.5, 0.0, 0.0, 1000ms);
  EXPECT_EQ(board.frames().back().l, 250);
  auto c = pro->controller_state();
  EXPECT_EQ(c.mode, RoverRobotics::PRO_HOST_CLOSED_LOOP);
  EXPECT_NEAR(c.integral[0], 0.0, 1e-6);
  EXPECT_NEAR(c.effort[0], 125 * 8, 1e-9);
  // feedforward in firmware units: kS 640 = 64 duty = 8 bytes, no PID
  pro->set_host_pid(0.0, 0.0, 0.0);
  RoverRobotics::ProHostFeedforward ff;
  ff.ks_l = 640;
  ff.ks_r = 720;
  ff.ks_l_rev = 720;
  ff.ks_r_rev = 720;
  pro->set_host_feedforward(ff);
  drive(*pro, 0.1, 0.0, 0.0, 400ms);
  auto h = board.frames().back();
  EXPECT_EQ(h.l, 125 + 8);  // 64 duty
  EXPECT_EQ(h.r, 125 + 9);  // 72 duty
  drive(*pro, -0.1, 0.0, 0.0, 400ms);
  h = board.frames().back();
  EXPECT_EQ(h.l, 125 - 9);
  // kV 1843 at 0.1 m/s = 1408.5 ERPM: 26 duty more = 3.2 bytes
  ff.kv_l = 1843;
  pro->set_host_feedforward(ff);
  drive(*pro, 0.1, 0.0, 0.0, 400ms);
  EXPECT_EQ(board.frames().back().l, 125 + 11);
  c = pro->controller_state();
  EXPECT_NEAR(c.effort[0], 11 * 8, 1e-9);
  EXPECT_NEAR(c.setpoint[0], 1408.5, 0.5);
  // all zero: legacy feed-through
  pro->set_host_feedforward(RoverRobotics::ProHostFeedforward{});
  drive(*pro, 0.1, 0.0, 0.0, 400ms);
  EXPECT_EQ(board.frames().back().l, 130);
}

TEST(ProControlModes, ModeChangesOnlyWhileStoppedAndAllThreeRun) {
  FakeBoard board;
  auto pro = ready_board(board, firmware_2000x(20005));
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  std::atomic<bool> done{false};
  std::thread cmd([&] { while (!done) drive(*pro, 0.5, 0.0, 0.0, 50ms); });
  std::this_thread::sleep_for(300ms);
  const ProFwResult r = pro->set_control_mode(RoverRobotics::PRO_HOST_CLOSED_LOOP);
  done = true;
  cmd.join();
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("only while the robot is stopped"), std::string::npos) << r.message;
  for (ProControlMode m : {RoverRobotics::PRO_HOST_CLOSED_LOOP,
                           RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP,
                           RoverRobotics::PRO_OPEN_LOOP}) {
    std::this_thread::sleep_for(400ms);
    const ProFwResult ok = pro->set_control_mode(m);
    ASSERT_TRUE(ok.ok) << ok.message;
    drive(*pro, 0.5, 0.0, 0.0, 600ms);
    EXPECT_EQ(pro->controller_state().mode, m);
    EXPECT_GT(board.frames().back().l, 125) << RoverRobotics::pro_control_mode_name(m);
    EXPECT_EQ(board.drive_mode(), m == RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP ? 2 : 0);
    const auto c = pro->controller_state();
    EXPECT_GT(c.setpoint[0], 6000) << RoverRobotics::pro_control_mode_name(m);
    EXPECT_GT(c.measured[0], 3000) << RoverRobotics::pro_control_mode_name(m);
  }
}

// ---- link loss with a stuck port (USB unplug, 2026-11-23) ----

namespace {

// Fills the host -> board queue of the pty until a write would block, so the
// driver's own writes find no room, as on a USB serial port whose device has
// stopped taking data. Returns the bytes queued.
size_t fill_host_output(const char *device) {
  const int fd = open(device, O_WRONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) return 0;
  std::vector<uint8_t> junk(4096, 0);
  size_t total = 0;
  for (;;) {
    const ssize_t n = write(fd, junk.data(), junk.size());
    if (n <= 0) break;
    total += static_cast<size_t>(n);
  }
  close(fd);
  return total;
}

struct LinkEvents {
  std::mutex m;
  std::vector<std::pair<bool, long>> events;  // up, age_ms at the call
  void attach(ProProtocolObject &pro) {
    pro.set_link_callback([this](bool up, long age) {
      std::lock_guard<std::mutex> lock(m);
      events.emplace_back(up, age);
    });
  }
  std::vector<std::pair<bool, long>> get() {
    std::lock_guard<std::mutex> lock(m);
    return events;
  }
};

// stalls the board, fills the port and returns the link age at the moment
// is_connected() first reads false (-1 if it never did within 1 s)
long stall_and_time_link_down(FakeBoard &board, ProProtocolObject &pro) {
  board.stall(true);
  EXPECT_GT(fill_host_output(board.device()), 0u);
  const auto end = std::chrono::steady_clock::now() + 1000ms;
  while (std::chrono::steady_clock::now() < end) {
    if (!pro.is_connected()) return pro.link_age_ms();
    std::this_thread::sleep_for(1ms);
  }
  return -1;
}

bool all_nan(const RoverRobotics::ProControllerState &c) {
  for (int i = 0; i < 2; i++) {
    if (!std::isnan(c.setpoint[i]) || !std::isnan(c.measured[i]) ||
        !std::isnan(c.effort[i]) || !std::isnan(c.integral[i])) {
      return false;
    }
  }
  return true;
}

}  // namespace

TEST(ProLinkLoss, StuckPortIsLinkDownWithin300msAndNothingStaleIsShown) {
  FakeBoard board;
  auto pro = make_pro(board);
  LinkEvents ev;
  ev.attach(*pro);
  std::atomic<bool> done{false};
  std::thread cmd([&] { while (!done) drive(*pro, 1.0, 0.0, 0.0, 50ms); });
  ASSERT_TRUE(wait_resolved(*pro, 2000ms));
  std::this_thread::sleep_for(300ms);
  ASSERT_TRUE(pro->is_connected());
  auto st = pro->status_request();
  ASSERT_NE(st.linear_vel, 0.0);
  auto c = pro->controller_state();
  ASSERT_TRUE(c.valid);
  ASSERT_TRUE(c.link_up);
  ASSERT_NEAR(c.setpoint[0], 14085, 1);
  ASSERT_EQ(ev.get().size(), 1u);  // first contact
  EXPECT_TRUE(ev.get()[0].first);

  const auto tx_before = pro->status_request().tx_frames;
  const long age_at_down = stall_and_time_link_down(board, *pro);
  RecordProperty("link_age_at_down_ms", static_cast<int>(age_at_down));
  EXPECT_GE(age_at_down, 250);
  EXPECT_LE(age_at_down, 300);
  // the monitor thread reports it without help from any caller
  std::this_thread::sleep_for(50ms);
  auto events = ev.get();
  ASSERT_EQ(events.size(), 2u);
  EXPECT_FALSE(events[1].first);
  RecordProperty("monitor_age_at_down_ms", static_cast<int>(events[1].second));
  EXPECT_GE(events[1].second, 250);
  EXPECT_LE(events[1].second, 300);

  // telemetry: NaN, age keeps counting, mode kept
  c = pro->controller_state();
  EXPECT_FALSE(c.valid);
  EXPECT_FALSE(c.link_up);
  EXPECT_EQ(c.mode, RoverRobotics::PRO_OPEN_LOOP);
  EXPECT_TRUE(all_nan(c));
  const long age1 = c.age_ms;
  EXPECT_GE(age1, 250);
  std::this_thread::sleep_for(200ms);
  c = pro->controller_state();
  EXPECT_TRUE(all_nan(c));
  EXPECT_GE(c.age_ms, age1 + 150);
  // nothing stale for odometry
  st = pro->status_request();
  EXPECT_EQ(st.linear_vel, 0.0);
  EXPECT_EQ(st.angular_vel, 0.0);
  EXPECT_EQ(st.motor1_rpm, 0);
  EXPECT_FALSE(st.rpm_fresh);
  EXPECT_GE(st.link_age_ms, 450);
  // the poll thread is not stuck behind the full port
  EXPECT_GT(pro->status_request().tx_frames, tx_before + 5);

  // the board takes data again: back by itself, fresh values
  board.stall(false);
  const auto end = std::chrono::steady_clock::now() + 3000ms;
  while (!pro->is_connected() && std::chrono::steady_clock::now() < end) {
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_TRUE(pro->is_connected());
  ASSERT_TRUE(wait_resolved(*pro, 3000ms, 1));
  std::this_thread::sleep_for(300ms);
  c = pro->controller_state();
  EXPECT_TRUE(c.valid);
  EXPECT_NEAR(c.setpoint[0], 14085, 1);
  done = true;
  cmd.join();
  events = ev.get();
  ASSERT_GE(events.size(), 3u);
  EXPECT_TRUE(events.back().first);
}

TEST(ProLinkLoss, FirmwareTelemetryIsNaNWhileTheLinkIsDown) {
  FakeBoard board;
  auto pro = ready_board(board, firmware_2000x(20005),
                         RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  std::atomic<bool> done{false};
  std::thread cmd([&] { while (!done) drive(*pro, 0.5, 0.0, 0.0, 50ms); });
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  std::this_thread::sleep_for(800ms);
  auto c = pro->controller_state();
  ASSERT_EQ(c.mode, RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  ASSERT_TRUE(c.valid);
  EXPECT_GT(c.measured[0], 1000);  // the fake board's loop tracks 0.5 m/s
  EXPECT_TRUE(pro->board_info().telemetry_valid);

  const long age_at_down = stall_and_time_link_down(board, *pro);
  RecordProperty("link_age_at_down_ms", static_cast<int>(age_at_down));
  EXPECT_GE(age_at_down, 250);
  EXPECT_LE(age_at_down, 300);
  c = pro->controller_state();
  EXPECT_EQ(c.mode, RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);  // mode id kept
  EXPECT_FALSE(c.valid);
  EXPECT_TRUE(all_nan(c));
  const long age1 = c.age_ms;
  EXPECT_GE(age1, 250);
  std::this_thread::sleep_for(300ms);
  c = pro->controller_state();
  EXPECT_TRUE(all_nan(c));
  EXPECT_GE(c.age_ms, age1 + 250);
  const auto b = pro->board_info();
  EXPECT_FALSE(b.telemetry_valid);
  EXPECT_FALSE(b.ready);

  board.stall(false);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms, b.ready_count));
  std::this_thread::sleep_for(800ms);
  c = pro->controller_state();
  EXPECT_TRUE(c.valid);
  EXPECT_FALSE(std::isnan(c.measured[0]));
  done = true;
  cmd.join();
}

// ---- open-loop honesty: tracking/stall monitor, open-loop kS, Nav2 guard ----

namespace {

using RoverRobotics::ProMonitorConfig;
using RoverRobotics::ProTrackingMonitor;

// feeds the monitor a constant sample at 20 Hz from t0 for the given time;
// returns how many tracking / stall events started on side 0
struct MonitorRun {
  int tracking_events = 0;
  int stall_events = 0;
  double first_tracking_t = -1;
  double first_stall_t = -1;
};
MonitorRun feed(ProTrackingMonitor &m, double t0, double seconds, double cmd_l,
                double meas_l, bool valid = true, double cmd_r = 0.0, double meas_r = 0.0) {
  MonitorRun r;
  const double cmd[2] = {cmd_l, cmd_r};
  const double meas[2] = {meas_l, meas_r};
  for (double t = t0; t < t0 + seconds - 1e-9; t += 0.05) {
    const auto ev = m.update(t, cmd, meas, valid);
    if (ev.tracking_started[0]) {
      if (r.first_tracking_t < 0) r.first_tracking_t = t - t0;
      r.tracking_events++;
    }
    if (ev.stall_started[0]) {
      if (r.first_stall_t < 0) r.first_stall_t = t - t0;
      r.stall_events++;
    }
  }
  return r;
}

}  // namespace

TEST(ProMonitors, TrackingNeedsTheErrorOverTheBandForLongerThanTheTime) {
  ProTrackingMonitor m;  // abs 0.1, rel 0.3, 1.0 s, settle 0.5 s
  // 0.5 m/s commanded, 0.3 measured: error 0.2 > max(0.1, 0.15)
  MonitorRun r = feed(m, 0.0, 3.0, 0.5, 0.3);
  EXPECT_EQ(r.tracking_events, 1);  // once per event
  // settle 0.5 s, then more than 1.0 s over the band
  EXPECT_NEAR(r.first_tracking_t, 1.55, 0.051);
  EXPECT_TRUE(m.side(0).tracking);
  EXPECT_NEAR(m.side(0).error, -0.2, 1e-9);
  EXPECT_FALSE(m.side(1).tracking);  // right: 0 commanded, 0 measured
  EXPECT_FALSE(m.side(0).stall);     // it moves
  // back within the band: cleared at once
  feed(m, 3.0, 0.1, 0.5, 0.45);
  EXPECT_FALSE(m.side(0).tracking);
  EXPECT_EQ(m.side(0).tracking_s, 0.0);
}

TEST(ProMonitors, TrackingBandIsRelativeAtSpeedAndAbsoluteWhenSlow) {
  ProTrackingMonitor m;
  // 2.0 m/s: band 0.6, so 1.5 measured (0.5 off) is fine
  EXPECT_EQ(feed(m, 0.0, 5.0, 2.0, 1.5).tracking_events, 0);
  m.reset();
  // 2.0 m/s and 1.3 measured (0.7 off): tracking
  EXPECT_EQ(feed(m, 0.0, 5.0, 2.0, 1.3).tracking_events, 1);
  m.reset();
  // 0.1 m/s: band 0.1 (abs), 0.15 measured is fine, 0.25 is not
  EXPECT_EQ(feed(m, 0.0, 5.0, 0.1, 0.15).tracking_events, 0);
  m.reset();
  EXPECT_EQ(feed(m, 0.0, 5.0, 0.1, 0.25).tracking_events, 1);
  // thresholds are settable
  ProMonitorConfig c;
  c.tracking_abs_mps = 0.2;
  m.set_config(c);
  m.reset();
  EXPECT_EQ(feed(m, 0.0, 5.0, 0.1, 0.25).tracking_events, 0);
}

TEST(ProMonitors, StallIsACommandWithATrackThatDoesNotMove) {
  ProTrackingMonitor m;  // cmd > 0.05, meas < 0.02, 1.5 s
  // open-loop dead band: 0.06 m/s commanded, nothing moves
  MonitorRun r = feed(m, 0.0, 3.0, 0.06, 0.0);
  EXPECT_EQ(r.stall_events, 1);
  EXPECT_NEAR(r.first_stall_t, 2.05, 0.051);  // settle 0.5 + > 1.5 s
  EXPECT_TRUE(m.side(0).stall);
  EXPECT_EQ(r.tracking_events, 0);  // 0.06 off is inside the 0.1 band
  // blocked track at speed: stall and tracking both
  m.reset();
  r = feed(m, 0.0, 3.0, -0.8, 0.01);
  EXPECT_EQ(r.stall_events, 1);
  EXPECT_EQ(r.tracking_events, 1);
  // below the command threshold, or moving: no stall
  m.reset();
  EXPECT_EQ(feed(m, 0.0, 5.0, 0.04, 0.0).stall_events, 0);
  m.reset();
  EXPECT_EQ(feed(m, 0.0, 5.0, 0.06, 0.03).stall_events, 0);
}

TEST(ProMonitors, CommandChangesAndInvalidSamplesAreNotCounted) {
  ProTrackingMonitor m;
  // a ramp: the command changes by 0.075 m/s every sample, the track lags by
  // 0.3 m/s; never counted while the command keeps changing
  int events = 0;
  for (int i = 0; i < 40; i++) {
    const double t = i * 0.05;
    const double cmd[2] = {0.075 * i, 0.0};
    const double meas[2] = {std::max(0.0, 0.075 * i - 0.3), 0.0};
    const auto ev = m.update(t, cmd, meas, true);
    events += ev.tracking_started[0] + ev.stall_started[0];
    EXPECT_TRUE(m.side(0).settling) << i;
  }
  EXPECT_EQ(events, 0);
  // a stall in progress is held (not cleared) through a small step...
  m.reset();
  feed(m, 0.0, 1.5, 0.1, 0.0);  // 1.0 s counted
  EXPECT_NEAR(m.side(0).stall_s, 1.0, 0.051);
  feed(m, 1.5, 0.3, 0.2, 0.0);  // a step: settling, held
  EXPECT_TRUE(m.side(0).settling);
  EXPECT_NEAR(m.side(0).stall_s, 1.0, 0.051);
  // a step to a command that is no stall clears it at once, settling or not
  feed(m, 1.8, 0.05, 0.0, 0.0);
  EXPECT_TRUE(m.side(0).settling);
  EXPECT_EQ(m.side(0).stall_s, 0.0);
  feed(m, 1.85, 0.3, 0.2, 0.0);
  EXPECT_EQ(m.side(0).stall_s, 0.0);  // new step, settling again
  // ...and cleared by an invalid sample (stop, e-stop, link down, not ready)
  feed(m, 2.15, 0.1, 0.2, 0.0, false);
  EXPECT_FALSE(m.active());
  EXPECT_EQ(m.side(0).stall_s, 0.0);
  EXPECT_FALSE(m.side(0).stall);
  // after an invalid stretch the time gap is not counted
  const MonitorRun r = feed(m, 100.0, 1.9, 0.2, 0.0);
  EXPECT_EQ(r.stall_events, 0);
  // NaN measurements reset that side only
  m.reset();
  const double cmd[2] = {0.5, 0.5};
  const double meas[2] = {std::numeric_limits<double>::quiet_NaN(), 0.5};
  m.update(0.0, cmd, meas, true);
  EXPECT_TRUE(m.active());
  EXPECT_EQ(m.side(0).commanded, 0.0);
  EXPECT_EQ(m.side(1).commanded, 0.5);
}

TEST(ProMonitors, ConfigValidation) {
  ProMonitorConfig c;
  c.tracking_rel = -1;
  c.stall_time_s = std::numeric_limits<double>::infinity();
  const auto lines = c.validate();
  EXPECT_EQ(lines.size(), 2u);
  EXPECT_EQ(c.tracking_rel, 0.3);
  EXPECT_EQ(c.stall_time_s, 1.5);
}

TEST(ProMonitors, Nav2PublishersAreMatchedByNodeName) {
  const std::vector<std::string> patterns = {"controller_server", "velocity_smoother",
                                             "bt_navigator"};
  using RoverRobotics::pro_nav2_publishers;
  EXPECT_TRUE(pro_nav2_publishers({"/joy_manager", "/teleop_twist_keyboard"}, patterns).empty());
  EXPECT_EQ(pro_nav2_publishers({"/joy_manager", "/controller_server"}, patterns),
            (std::vector<std::string>{"/controller_server"}));
  // namespaced, and a pattern inside a longer name
  EXPECT_EQ(pro_nav2_publishers({"/robot1/velocity_smoother", "/robot1/my_controller_server_2"},
                                patterns),
            (std::vector<std::string>{"/robot1/velocity_smoother",
                                      "/robot1/my_controller_server_2"}));
  // the namespace alone does not match
  EXPECT_TRUE(pro_nav2_publishers({"/controller_server/joy"}, patterns).empty());
  // duplicates (one node, two topics) once; empty patterns disable the guard
  EXPECT_EQ(pro_nav2_publishers({"/bt_navigator", "/bt_navigator"}, patterns).size(), 1u);
  EXPECT_TRUE(pro_nav2_publishers({"/controller_server"}, {}).empty());
  EXPECT_TRUE(pro_nav2_publishers({"/controller_server"}, {""}).empty());
}

TEST(ProControlModes, SideSpeedsForTheMonitor) {
  FakeBoard board;
  board.set_firmware(firmware_20003());  // regs 2/4 = 1000: 2000 RPM = 0.142 m/s
  auto pro = make_pro(board);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  drive(*pro, 0.0, 0.0, 0.0, 200ms);
  // stopped (command 0 is still driving): valid, commanded 0
  auto s = pro->side_speeds();
  EXPECT_TRUE(s.valid);
  drive(*pro, 0.5, 0.0, 0.0, 400ms);
  s = pro->side_speeds();
  EXPECT_TRUE(s.valid);
  EXPECT_NEAR(s.commanded[0], 0.5, 1e-9);
  EXPECT_NEAR(s.commanded[1], 0.5, 1e-9);
  EXPECT_NEAR(s.measured[0], 2000.0 / 14085.0, 1e-4);
  // e-stop: invalid
  pro->send_estop(true);
  std::this_thread::sleep_for(100ms);
  EXPECT_FALSE(pro->side_speeds().valid);
  pro->send_estop(false);
  drive(*pro, 0.5, 0.0, 0.0, 200ms);
  EXPECT_TRUE(pro->side_speeds().valid);
  // command stream stopped (stale command): invalid
  std::this_thread::sleep_for(400ms);
  EXPECT_FALSE(pro->side_speeds().valid);
}

TEST(ProControlModes, OpenLoopFeedforwardAddsKsOnlyInOpenLoop) {
  FakeBoard board;
  board.set_firmware(firmware_20003());
  auto pro = make_pro(board);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  RoverRobotics::ProHostFeedforward ff;
  ff.ks_l = 640;      // 8 bytes
  ff.ks_r = 720;      // 9 bytes
  ff.ks_l_rev = 720;
  ff.ks_r_rev = 560;  // 7 bytes
  ff.kv_l = 1843;     // not used in open loop
  pro->set_host_feedforward(ff);
  // off (default): legacy 50 bytes per m/s
  drive(*pro, 0.1, 0.0, 0.0, 300ms);
  EXPECT_EQ(board.frames().back().l, 130);
  EXPECT_EQ(board.frames().back().r, 130);
  pro->set_open_loop_feedforward(true);
  drive(*pro, 0.1, 0.0, 0.0, 300ms);
  auto h = board.frames().back();
  EXPECT_EQ(h.l, 125 + 5 + 8);
  EXPECT_EQ(h.r, 125 + 5 + 9);
  auto c = pro->controller_state();
  EXPECT_EQ(c.mode, RoverRobotics::PRO_OPEN_LOOP);
  EXPECT_NEAR(c.effort[0], 13 * 8, 1e-9);
  EXPECT_NEAR(c.setpoint[0], 0.1 * 14085, 0.5);  // the command, not the byte
  drive(*pro, -0.1, 0.0, 0.0, 300ms);
  h = board.frames().back();
  EXPECT_EQ(h.l, 125 - 5 - 9);
  EXPECT_EQ(h.r, 125 - 5 - 7);
  // the scale is unchanged: kS on top of 50 bytes per m/s
  drive(*pro, 1.0, 0.0, 0.0, 300ms);
  EXPECT_EQ(board.frames().back().l, 125 + 50 + 8);
  // zero command: neutral, no kS
  drive(*pro, 0.0, 0.0, 0.0, 300ms);
  EXPECT_EQ(board.frames().back().l, 125);
  EXPECT_EQ(board.frames().back().r, 125);
  // turning in place: each side gets its own direction's kS
  drive(*pro, 0.0, 1.0, 0.0, 300ms);
  h = board.frames().back();
  EXPECT_LT(h.l, 125 - 9 + 1);
  EXPECT_GT(h.r, 125 + 9 - 1);
}

TEST(ProControlModes, OpenLoopFeedforwardIsNeverUsedInFirmwareClosedLoop) {
  FakeBoard board;
  auto pro = ready_board(board, firmware_2000x(20005), RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  RoverRobotics::ProHostFeedforward ff;
  ff.ks_l = ff.ks_r = ff.ks_l_rev = ff.ks_r_rev = 640;
  pro->set_host_feedforward(ff);
  pro->set_open_loop_feedforward(true);
  drive(*pro, 0.1, 0.0, 0.0, 400ms);
  EXPECT_EQ(pro->controller_state().mode, RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  EXPECT_EQ(board.frames().back().l, 130);  // setpoint byte, no kS
  EXPECT_EQ(board.frames().back().r, 130);
  // back in open loop (stopped) the same setting applies
  drive(*pro, 0.0, 0.0, 0.0, 300ms);
  std::this_thread::sleep_for(300ms);
  const ProFwResult r = pro->set_control_mode(RoverRobotics::PRO_OPEN_LOOP);
  ASSERT_TRUE(r.ok) << r.message;
  drive(*pro, 0.1, 0.0, 0.0, 400ms);
  EXPECT_EQ(board.frames().back().l, 138);
}

// ---- FW 20007: layout 0x0120, ids 23..31, x4 speed registers, fan / trip / I2C2 ----

namespace {

using RoverRobotics::PRO_DIAG_ERROR;
using RoverRobotics::PRO_DIAG_OK;
using RoverRobotics::PRO_DIAG_STALE;
using RoverRobotics::PRO_DIAG_WARN;

FakeFirmware firmware_20007(int boot_ms = 0) {
  FakeFirmware fw = firmware_2000x(20007, boot_ms);
  fw.caps2 = 0x1FFF;
  fw.layout = 0x0120;
  fw.speed_shift = 2;
  return fw;
}

// the 20007 firmware defaults for every id (ids 32..45: the 20008-cl ones,
// which a 20007 board never sees)
std::array<long, PRO_FW_PARAM_COUNT> targets_20007() {
  std::array<long, PRO_FW_PARAM_COUNT> t{};
  for (int i = 0; i < PRO_FW_PARAM_COUNT; i++) {
    t[i] = i < PRO_FW_PARAM_COUNT_0120 ? PRO_FW_PARAMS_0120[i].def : newest_012e(i).def;
  }
  return t;
}

// what the driver sends without allow_firmware_protection_params
std::array<long, PRO_FW_PARAM_COUNT> without_protection(std::array<long, PRO_FW_PARAM_COUNT> t) {
  for (int i = 0; i < PRO_FW_PARAM_COUNT; i++) {
    if (newest_012e(i).protection) t[i] = -1;
  }
  return t;
}

std::set<int> written_ids(const std::vector<FakeBoard::HostFrame> &f) {
  std::set<int> ids;
  for (size_t i = 2; i < f.size(); i++) {
    if (f[i].cmd == 243 && f[i - 1].cmd == 242 && f[i - 2].cmd == 241) ids.insert(f[i - 2].reg);
  }
  return ids;
}

// a board record for the pure monitor tests: 20007, ready, link up
ProBoardInfo board_7() {
  ProBoardInfo b;
  b.applicable = true;
  b.ready = true;
  b.link_up = true;
  b.caps2 = 0x1FFF;
  b.layout = 0x0120;
  b.param_count = 32;
  for (int i = 0; i < PRO_FW_PARAM_COUNT_0120; i++) b.value[i] = PRO_FW_PARAMS_0120[i].def;
  b.temp[0] = 30;
  b.temp[1] = 31;
  b.fan_duty = 0;
  b.fan_status = 0x001D;
  b.oc_trips = 0;
  b.oc_backoff = 0;
  b.faults_live = 0;
  for (auto &j : b.i2c2_job) j = 0;
  return b;
}

}  // namespace

TEST(ProFw20007, LayoutAcceptedNewParamsSyncedAndVerified) {
  FakeBoard board;
  board.set_firmware(firmware_20007());
  auto pro = make_pro(board);
  auto t = without_protection(targets_20007());
  t[23] = 1320;  // OL_RAMP: half the open-loop ramp time
  t[24] = 800;   // U_SLEW
  pro->set_fw_param_targets(t);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  const auto b = pro->board_info();
  EXPECT_EQ(b.layout, 0x0120);
  EXPECT_EQ(b.param_count, 32);
  EXPECT_TRUE(b.layout_error.empty()) << b.layout_error;
  EXPECT_TRUE(b.bounds_from_board);
  EXPECT_TRUE(b.sync_error.empty()) << b.sync_error;
  // the board's 20007 bounds and defaults
  EXPECT_EQ(b.min[9], 2000);
  EXPECT_EQ(b.def[9], 20000);
  EXPECT_EQ(b.def[10], 28000);
  EXPECT_EQ(b.max[11], 5000);
  EXPECT_EQ(b.min[23], 100);
  EXPECT_EQ(b.max[24], 10000);
  EXPECT_EQ(b.max[31], 240);
  // only the two that differ, each verified
  EXPECT_EQ(written_ids(board.frames()), std::set<int>({23, 24}));
  EXPECT_EQ(b.writes_ok, 2u);
  EXPECT_EQ(board.param(23), 1320);
  EXPECT_EQ(board.param(24), 800);
  EXPECT_EQ(b.value[23], 1320);
  EXPECT_EQ(b.value[24], 800);
  for (int id = 25; id < 32; id++) EXPECT_EQ(b.value[id], PRO_FW_PARAMS_0120[id].def) << id;
  // every 20007 readback register 160..222 was read
  EXPECT_GE(board.requests(222), 1);
  // a live set of a new id: range-checked against the board, written, verified
  ProFwResult r = pro->fw_param_set(23, 50);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("fw.ol_ramp = 50 is outside [100, 2000]"), std::string::npos) << r.message;
  r = pro->fw_param_set(23, 660);
  EXPECT_TRUE(r.ok) << r.message;
  EXPECT_EQ(board.param(23), 660);
  // SP_SCALE up to 5000 on 20007
  r = pro->fw_param_set(11, 3521);
  EXPECT_TRUE(r.ok) << r.message;
  EXPECT_EQ(board.param(11), 3521);
}

TEST(ProFw20007, ProtectionParamsAreWrittenOnlyAsTargets) {
  // the driver passes -1 for fw_protection.* unless allow_firmware_protection_params
  FakeBoard board;
  auto fw = firmware_20007();
  fw.stored = {{27, 5}, {31, 60}};  // OC_LATCH_N 5, FAN_MOTION_MIN 60 on the board
  board.set_firmware(fw);
  auto pro = make_pro(board);
  pro->set_fw_param_targets(without_protection(targets_20007()));
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  EXPECT_EQ(count_cmd(board.frames(), 243), 0);
  EXPECT_EQ(board.param(27), 5);
  EXPECT_EQ(board.param(31), 60);
  EXPECT_EQ(pro->board_info().target[27], -1);
  // allowed: the configured values are written at the next ready
  pro.reset();
  board.clear();
  pro = make_pro(board);
  auto t = targets_20007();
  t[25] = 800;  // OC_HOLDOFF_MS
  pro->set_fw_param_targets(t);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  EXPECT_EQ(written_ids(board.frames()), std::set<int>({25, 27, 31}));
  EXPECT_EQ(board.param(25), 800);
  EXPECT_EQ(board.param(27), 3);
  EXPECT_EQ(board.param(31), 120);
  // ids 23..31 do not exist on a 20006 board: no traffic, a clear refusal
  FakeBoard old;
  auto pro6 = ready_board(old, firmware_20006());
  ASSERT_TRUE(wait_board_ready(*pro6, 5000ms));
  const auto b6 = pro6->board_info();
  EXPECT_EQ(b6.param_count, 23);
  {
    const ProFwResult r = pro6->fw_param_set(23, 1320);
    EXPECT_FALSE(r.ok);
    EXPECT_NE(r.message.find("needs parameter layout 0x0120"), std::string::npos) << r.message;
  }
  for (const auto &h : old.frames()) {
    if (h.cmd == 241) {
      EXPECT_LT(h.reg, 23);
    }
    if (h.cmd == 10) {
      EXPECT_LT(h.reg, 205) << "reg " << int(h.reg);  // 160..204 at most
    }
  }
}

TEST(ProFw20007, SpAccelZeroIsRejectedWithAClearError) {
  // the pre-20007 configuration (slews 0 = off) against a 20007 board
  FakeBoard board;
  board.set_firmware(firmware_20007());
  auto pro = make_pro(board);
  auto t = without_protection(targets_20007());
  t[9] = 0;
  t[10] = 0;
  pro->set_fw_param_targets(t);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  auto b = pro->board_info();
  EXPECT_NE(b.sync_error.find("fw.sp_accel = 0 outside the board's [2000, 32000], not written"),
            std::string::npos) << b.sync_error;
  EXPECT_NE(b.sync_error.find("FW 20007 no longer accepts 0 = off"), std::string::npos)
      << b.sync_error;
  EXPECT_EQ(board.param(9), 20000);  // the board keeps its default
  EXPECT_EQ(board.param(10), 0);     // SP_DECEL 0 (unlimited) is still legal
  EXPECT_EQ(written_ids(board.frames()), std::set<int>({10}));
  EXPECT_TRUE(b.ready);  // a refused value does not block motion
  board.clear();
  const ProFwResult r = pro->fw_param_set(9, 0);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("fw.sp_accel = 0 is outside [2000, 32000]"), std::string::npos)
      << r.message;
  EXPECT_NE(r.message.find("no longer accepts 0"), std::string::npos) << r.message;
  EXPECT_EQ(count_cmd(board.frames(), 241), 0);
  // the YAML values (20000 / 28000) are legal on 20005 too and are written there
  FakeBoard old;
  old.set_firmware(firmware_2000x(20005));
  auto pro5 = make_pro(old);
  auto t5 = default_targets();
  t5[9] = 20000;
  t5[10] = 28000;
  pro5->set_fw_param_targets(t5);
  ASSERT_TRUE(wait_board_ready(*pro5, 5000ms));
  EXPECT_TRUE(pro5->board_info().sync_error.empty()) << pro5->board_info().sync_error;
  EXPECT_EQ(old.param(9), 20000);
  EXPECT_EQ(old.param(10), 28000);
}

TEST(ProFw20007, SpeedRegistersAreScaledByFourEndToEnd) {
  FakeBoard board;
  board.set_firmware(firmware_20007());
  auto pro = make_pro(board);
  pro->set_fw_param_targets(without_protection(targets_20007()));
  pro->set_control_mode(RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  EXPECT_EQ(pro->board_info().speed_shift, 2);
  drive(*pro, 0.5, 0.0, 0.0, 800ms);
  EXPECT_EQ(board.frames().back().l, 150);
  auto b = pro->board_info();
  // 25 steps x 281.7 = 7042 ERPM; the wire carries 7042 >> 2 = 1760
  EXPECT_EQ(b.setpoint[0], 1760 * 4);
  EXPECT_EQ(b.measured[1], 1760 * 4);
  EXPECT_TRUE(b.telemetry_valid);
  auto c = pro->controller_state();
  EXPECT_TRUE(c.valid);
  EXPECT_NEAR(c.setpoint[0] / 14085.0, 0.5, 0.01);
  EXPECT_NEAR(c.measured[0] / 14085.0, 0.5, 0.01);
  // above the old 16-bit limit: SP_SCALE 3521 with the matched mapping,
  // 3 m/s = 120 steps = 42252 ERPM (10563 on the wire)
  drive(*pro, 0.0, 0.0, 0.0, 300ms);
  std::this_thread::sleep_for(300ms);
  ASSERT_TRUE(pro->fw_param_set(11, 3521).ok);
  pro->set_closed_loop_matched(true);
  drive(*pro, 0.5, 0.0, 0.0, 600ms);
  EXPECT_EQ(board.frames().back().l, 145);  // 40 bytes per m/s
  EXPECT_NEAR(pro->board_info().cl_bytes_per_mps, 40.0, 0.01);
  EXPECT_NEAR(pro->controller_state().setpoint[0] / 14085.0, 0.5, 0.01);
  drive(*pro, 3.0, 0.0, 0.0, 600ms);
  EXPECT_EQ(board.frames().back().l, 245);
  b = pro->board_info();
  EXPECT_EQ(b.setpoint[0], (120L * 3521 / 10) / 4 * 4);
  EXPECT_NEAR(b.setpoint[0] / 14085.0, 3.0, 0.01);
  // without the matched mapping the bytes stay at 50 per m/s
  pro->set_closed_loop_matched(false);
  drive(*pro, 0.5, 0.0, 0.0, 400ms);
  EXPECT_EQ(board.frames().back().l, 150);
  // a 20005 board has no shift: the registers are taken as they come
  FakeBoard old;
  auto pro5 = ready_board(old, firmware_2000x(20005), RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  ASSERT_TRUE(wait_board_ready(*pro5, 5000ms));
  drive(*pro5, 0.5, 0.0, 0.0, 800ms);
  EXPECT_EQ(pro5->board_info().speed_shift, 0);
  EXPECT_EQ(pro5->board_info().setpoint[0], 25 * 2817 / 10);
  EXPECT_EQ(old.requests(245), 0);
}

TEST(ProFw20007, BoardTelemetryReachesTheBoardRecord) {
  FakeBoard board;
  board.set_firmware(firmware_20007());
  auto pro = make_pro(board);
  pro->set_fw_param_targets(without_protection(targets_20007()));
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  board.set_reg7(217, 47);
  board.set_reg7(209, (2 << 8) | 5);  // FAN_DUTY job: 2 timeouts, 5 errors
  board.set_reg7(239, 300);           // a peak that did not trip
  std::this_thread::sleep_for(2500ms);
  auto b = pro->board_info();
  EXPECT_EQ(b.temp[0], 47);
  EXPECT_EQ(b.temp[1], 31);
  EXPECT_EQ(b.fan_status, 0x001D);
  EXPECT_EQ(b.i2c2_transactions, 1234);
  EXPECT_EQ(b.i2c2_job[2], (2 << 8) | 5);
  EXPECT_EQ(b.oc_peak_max[0], 300);  // read once, kept while the register clears
  EXPECT_EQ(b.oc_peak[0], 0);
  EXPECT_EQ(b.oc_trips, 0);
  EXPECT_FALSE(b.oc_context_valid);
  EXPECT_EQ(board.requests(235), 0);  // context only after a trip
  RoverRobotics::ProThermalMonitor thermal;
  EXPECT_EQ(thermal.update(0.0, b).level, PRO_DIAG_WARN);
  // a trip: the count changes, the context is read once
  board.set_reg7(223, 0x0102);  // side A, drive mode 2
  board.set_reg7(227, 12);
  board.set_reg7(231, 520);
  board.set_reg7(235, 640);
  board.set_reg7(237, static_cast<uint16_t>(-610));
  board.set_reg7(243, 0x0102);  // hold-off, 1 trip in the window
  board.set_reg7(225, 1);
  std::this_thread::sleep_for(2500ms);
  b = pro->board_info();
  EXPECT_EQ(b.oc_trips, 1);
  EXPECT_TRUE(b.oc_context_valid);
  EXPECT_EQ(b.oc_last, 0x0102);
  EXPECT_EQ(b.oc_current[0], 520);
  EXPECT_EQ(b.oc_effort[0], 640);
  EXPECT_EQ(b.oc_effort[1], -610);
  EXPECT_GE(b.oc_since_s, 1.2);
  const int context_reads = board.requests(235);
  EXPECT_GE(context_reads, 1);
  EXPECT_LE(context_reads, 2);
  // latched: reg 243 state 3 and reg 112 bit 14
  board.set_reg7(243, 0x0303);
  std::this_thread::sleep_for(1000ms);
  b = pro->board_info();
  EXPECT_EQ(b.oc_backoff & 0xFF, 3);
  EXPECT_TRUE(b.faults_live & ProBoardInfo::LF_OC_LATCH);
  EXPECT_NE(ProBoardInfo::loop_fault_names(b.faults_live).find("OC_LATCH"), std::string::npos);
  RoverRobotics::ProBatteryTripMonitor trips;
  const auto r = trips.update(0.0, b);
  EXPECT_EQ(r.level, PRO_DIAG_ERROR);
  EXPECT_EQ(r.message().rfind("battery overcurrent latched — send zero velocity to clear", 0), 0u)
      << r.message();
  EXPECT_EQ(board.requests(235), context_reads);  // no new trip, no new read
}

TEST(ProFw20007, PollStaysWithinTheFrameBudget) {
  FakeBoard board;
  board.set_firmware(firmware_20007());
  auto pro = make_pro(board);
  ProPollRates rates;
  rates.frame_hz = 150;
  pro->set_poll_rates(rates);
  pro->set_fw_param_targets(without_protection(targets_20007()));
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  std::this_thread::sleep_for(500ms);
  board.clear();
  std::this_thread::sleep_for(8000ms);
  const auto f = board.frames();
  EXPECT_NEAR(f.size() / 8.0, 150.0, 15.0);
  // the 1 Hz targets share the telemetry part (45 of 150 frames/s here, so
  // about 0.66 Hz each); 243 is a monitor register at 5 Hz, scaled like the base
  EXPECT_GE(board.requests(217), 3);
  EXPECT_LE(board.requests(217), 9);
  EXPECT_GE(board.requests(213), 3);
  EXPECT_LE(board.requests(225), 9);
  EXPECT_GE(board.requests(243), 25);
  EXPECT_LE(board.requests(243), 45);
  EXPECT_GE(board.requests(2), 8 * 20);  // RPM keeps most of its 30 Hz
  EXPECT_EQ(board.requests(223), 0);     // context only after a trip
}

TEST(ProFw20007, MigratedTableIsReadyAndNamed) {
  FakeBoard board;
  auto fw = firmware_20007();
  fw.status = 0x0221;  // LOADED | DIRTY | MIGRATED: a 20006 table converted at boot
  board.set_firmware(fw);
  auto pro = make_pro(board);
  pro->set_fw_param_targets(without_protection(targets_20007()));
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  const auto b = pro->board_info();
  EXPECT_EQ(b.param_status, 0x0221);
  EXPECT_EQ(ProBoardInfo::param_status_names(b.param_status), "LOADED|DIRTY|MIGRATED");
  EXPECT_TRUE(b.ready);
}

TEST(ProBoardMonitors, ThermalLevels) {
  RoverRobotics::ProThermalMonitor m;
  ProBoardInfo b = board_7();
  EXPECT_EQ(m.update(0.0, b).level, PRO_DIAG_OK);
  b.temp[1] = 45;
  auto r = m.update(1.0, b);
  EXPECT_EQ(r.level, PRO_DIAG_WARN);
  EXPECT_NE(r.message().find("board 45 deg C"), std::string::npos) << r.message();
  b.temp[0] = 55;
  b.fan_duty = 240;
  r = m.update(2.0, b);
  EXPECT_EQ(r.level, PRO_DIAG_ERROR);
  EXPECT_NE(r.message().find("board 55 deg C (ERROR at 55), fan 100 %"), std::string::npos)
      << r.message();
  // configurable
  RoverRobotics::ProThermalConfig c;
  c.warn_c = 60;
  c.error_c = 70;
  m.set_config(c);
  EXPECT_EQ(m.update(3.0, b).level, PRO_DIAG_OK);
  m.set_config(RoverRobotics::ProThermalConfig{});
  // an input that does not read
  b = board_7();
  b.temp[1] = 0x00FF;
  b.fan_status = 0x0015;  // T2 valid bit clear
  r = m.update(4.0, b);
  EXPECT_EQ(r.level, PRO_DIAG_WARN);
  EXPECT_NE(r.message().find("temperature 2 not readable"), std::string::npos) << r.message();
  // fan manual at 120 (bits 8..14 = 60), chip stuck at 0: ERROR only after 10 s without a rise
  b = board_7();
  b.fan_status = 0x001E | (60 << 8);
  b.fan_duty = 0;
  EXPECT_EQ(m.update(10.0, b).level, PRO_DIAG_OK);
  EXPECT_EQ(m.update(15.0, b).level, PRO_DIAG_OK);
  EXPECT_EQ(m.update(19.5, b).level, PRO_DIAG_OK);
  r = m.update(20.0, b);
  EXPECT_EQ(r.level, PRO_DIAG_ERROR);
  EXPECT_NE(r.message().find("fan commanded 50 %, chip stuck at 0 %"), std::string::npos)
      << r.message();
  b.fan_duty = 110;  // within 10 %
  EXPECT_EQ(m.update(21.0, b).level, PRO_DIAG_OK);
  // bench 2026-11-23: chip ramping 29 -> 35 % under a 50 % motion floor is a working fan, never an ERROR
  m.reset();
  b = board_7();
  b.fan_status = 0x001D | ProBoardInfo::FAN_MOTION_FLOOR;
  for (int i = 0; i <= 30; ++i) {
    b.fan_duty = std::min(70 + 4 * i, 120);  // +4 steps (1.7 %) per second, like the chip's ramp
    EXPECT_EQ(m.update(30.0 + i, b).level, PRO_DIAG_OK) << "ramping fan flagged at step " << i;
  }
  // a motion floor while the chip is still automatic counts too (stuck low)
  m.reset();
  b = board_7();
  b.fan_status = 0x001D | ProBoardInfo::FAN_MOTION_FLOOR;
  b.fan_duty = 10;
  m.update(70.0, b);
  EXPECT_EQ(m.update(75.0, b).level, PRO_DIAG_OK);
  EXPECT_EQ(m.update(80.5, b).level, PRO_DIAG_ERROR);
  // link down: stale, not a stale OK
  b.link_up = false;
  EXPECT_EQ(m.update(24.0, b).level, PRO_DIAG_STALE);
  // no reg 100 bit 9: nothing to say
  b = board_7();
  b.caps2 = 0x01FF;
  b.temp[0] = 90;
  EXPECT_EQ(m.update(25.0, b).level, PRO_DIAG_OK);
  EXPECT_TRUE(m.update(25.0, b).problems.empty());
}

TEST(ProBoardMonitors, BatteryProtectionLevels) {
  RoverRobotics::ProBatteryTripMonitor m;
  ProBoardInfo b = board_7();
  b.oc_trips = 2;  // before the driver started: shown, not warned about
  EXPECT_EQ(m.update(0.0, b).level, PRO_DIAG_OK);
  b.oc_trips = 3;
  b.oc_context_valid = true;
  b.oc_last = 0x0302;
  b.oc_effort[0] = 700;
  b.oc_effort[1] = 690;
  auto r = m.update(1.0, b);
  EXPECT_EQ(r.level, PRO_DIAG_WARN);
  EXPECT_NE(r.message().find("battery overcurrent trip #3 (side A+B, drive mode 2, effort 700/690)"),
            std::string::npos) << r.message();
  EXPECT_EQ(m.new_trips(), 1);
  EXPECT_EQ(m.update(20.0, b).level, PRO_DIAG_WARN);
  EXPECT_EQ(m.update(32.0, b).level, PRO_DIAG_OK);  // 30 s later
  b.oc_backoff = 0x0104;  // ramp-back
  r = m.update(33.0, b);
  EXPECT_EQ(r.level, PRO_DIAG_WARN);
  EXPECT_NE(r.message().find("ramp-back"), std::string::npos) << r.message();
  b.oc_backoff = 0x0303;
  r = m.update(34.0, b);
  EXPECT_EQ(r.level, PRO_DIAG_ERROR);
  EXPECT_EQ(r.message().rfind("battery overcurrent latched — send zero velocity to clear", 0), 0u)
      << r.message();
  // the latch bit alone is enough
  b.oc_backoff = 0;
  b.faults_live = ProBoardInfo::LF_OC_LATCH;
  EXPECT_EQ(m.update(35.0, b).level, PRO_DIAG_ERROR);
  b.faults_live = 0;
  EXPECT_EQ(m.update(36.0, b).level, PRO_DIAG_OK);
  // a board restart lowers the count: new baseline, no warning
  b.oc_trips = 0;
  EXPECT_EQ(m.update(37.0, b).level, PRO_DIAG_OK);
  b.link_up = false;
  EXPECT_EQ(m.update(38.0, b).level, PRO_DIAG_STALE);
}

TEST(ProBoardMonitors, I2c2Levels) {
  RoverRobotics::ProI2c2Monitor m;
  ProBoardInfo b = board_7();
  b.i2c2_job[3] = (1 << 8) | 4;  // counts from before: no warning
  EXPECT_EQ(m.update(0.0, b).level, PRO_DIAG_OK);
  EXPECT_EQ(m.update(1.0, b).level, PRO_DIAG_OK);
  b.i2c2_job[3] = (1 << 8) | 14;  // battery A: 10 more NACKs
  auto r = m.update(2.0, b);
  EXPECT_EQ(r.level, PRO_DIAG_WARN);
  EXPECT_NE(r.message().find("battery A SMBus: 1 timeouts, 14 NACK/collision errors (+0/+10)"),
            std::string::npos) << r.message();
  b.i2c2_job[0] = 3 << 8;  // temperature 1 timeouts
  r = m.update(3.0, b);
  EXPECT_NE(r.message().find("temperature 1: 3 timeouts"), std::string::npos) << r.message();
  EXPECT_EQ(m.update(40.0, b).level, PRO_DIAG_OK);  // nothing new for 30 s
  b.i2c2_job[4] = 0xFF;  // saturated
  r = m.update(41.0, b);
  EXPECT_NE(r.message().find("fan control: 0 timeouts, 255 NACK/collision errors (+0/+255) (counter saturated)"),
            std::string::npos) << r.message();
  b.link_up = false;
  EXPECT_EQ(m.update(42.0, b).level, PRO_DIAG_STALE);
}

TEST(ProFw20007, LayoutTablesAndRanges) {
  EXPECT_EQ(RoverRobotics::pro_fw_param_count(0x0117), 23);
  EXPECT_EQ(RoverRobotics::pro_fw_param_count(0x0120), 32);
  EXPECT_EQ(RoverRobotics::pro_fw_param_count(0x0118), 0);
  EXPECT_EQ(RoverRobotics::pro_fw_param_ros_name(23), "fw.ol_ramp");
  EXPECT_EQ(RoverRobotics::pro_fw_param_ros_name(24), "fw.u_slew");
  EXPECT_EQ(RoverRobotics::pro_fw_param_ros_name(25), "fw_protection.oc_holdoff_ms");
  EXPECT_EQ(RoverRobotics::pro_fw_param_ros_name(31), "fw_protection.fan_motion_min");
  for (int id = 0; id < PRO_FW_PARAM_COUNT_0117; id++) {
    EXPECT_STREQ(PRO_FW_PARAMS_0117[id].name, PRO_FW_PARAMS_0120[id].name);
    EXPECT_EQ(PRO_FW_PARAMS_0117[id].protection, PRO_FW_PARAMS_0120[id].protection);
  }
  long lo = 0, hi = 0;
  RoverRobotics::pro_fw_param_range(9, lo, hi);  // SP_ACCEL: 0 on 0x0117, 2000 on 0x0120
  EXPECT_EQ(lo, 0);
  EXPECT_EQ(hi, 32000);
  RoverRobotics::pro_fw_param_range(11, lo, hi);
  EXPECT_EQ(lo, 100);
  EXPECT_EQ(hi, 5000);
  RoverRobotics::pro_fw_param_range(26, lo, hi);
  EXPECT_EQ(lo, 50);
  EXPECT_EQ(hi, 2000);
}

// ---- FW 20008-cl: layout 0x012E, ids 32..45, per-layout values, fw_profile ----

namespace {

FakeFirmware firmware_20008(int boot_ms = 0) {
  FakeFirmware fw = firmware_2000x(20008, boot_ms);
  fw.caps2 = 0x3FFF;  // bit 13: closed-loop precision, reg 247
  fw.layout = 0x012E;
  fw.speed_shift = 2;
  return fw;
}

// pro_config.yaml as shipped: fw.* = the 20007 values (meas_alpha 800), ids
// 32..45 = the 20008-cl defaults, protection limits left to the board
std::array<long, PRO_FW_PARAM_COUNT> yaml_targets() {
  auto t = without_protection(targets_20007());
  t[8] = 800;
  return t;
}

std::array<long, PRO_FW_PARAM_COUNT> no_layout_values() {
  std::array<long, PRO_FW_PARAM_COUNT> t{};
  t.fill(-1);
  return t;
}

// fw_layout_0117 {meas_alpha 0}, fw_layout_012e {meas_alpha 0, kp 250}
void set_yaml_layout_values(ProProtocolObject &pro) {
  auto l17 = no_layout_values();
  l17[8] = 0;
  pro.set_fw_param_layout_targets(0x0117, l17);
  auto l2e = no_layout_values();
  l2e[8] = 0;
  l2e[0] = 250;
  pro.set_fw_param_layout_targets(0x012E, l2e);
}

std::unique_ptr<ProProtocolObject> yaml_board(FakeBoard &board, const FakeFirmware &fw,
                                              ProControlMode mode = RoverRobotics::PRO_OPEN_LOOP) {
  board.set_firmware(fw);
  auto pro = make_pro(board);
  pro->set_fw_param_targets(yaml_targets());
  set_yaml_layout_values(*pro);
  pro->set_control_mode(mode);
  return pro;
}

void stop(ProProtocolObject &pro) {
  drive(pro, 0.0, 0.0, 0.0, 300ms);
  std::this_thread::sleep_for(300ms);
}

// keeps the command fresh until reg 247 reads one of the values (it is a
// 2 Hz register inside the telemetry share)
long wait_est_used(ProProtocolObject &pro, double lin, double ang, std::set<long> want,
                   std::chrono::milliseconds timeout = 8000ms) {
  const auto end = std::chrono::steady_clock::now() + timeout;
  long v = -1;
  while (std::chrono::steady_clock::now() < end) {
    drive(pro, lin, ang, 0.0, 100ms);
    v = pro.board_info().est_used;
    if (want.count(v)) break;
  }
  return v;
}

}  // namespace

TEST(ProFw20008, LayoutAcceptedNewParamsSyncedAndVerified) {
  FakeBoard board;
  board.set_firmware(firmware_20008());
  auto pro = make_pro(board);
  auto t = yaml_targets();
  t[33] = 80;    // EST_WIN_MS
  t[40] = 1200;  // KA
  pro->set_fw_param_targets(t);
  set_yaml_layout_values(*pro);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  const auto b = pro->board_info();
  EXPECT_EQ(b.layout, 0x012E);
  EXPECT_EQ(b.param_count, 46);
  EXPECT_EQ(b.caps2, 0x3FFF);
  EXPECT_TRUE(b.layout_error.empty()) << b.layout_error;
  EXPECT_TRUE(b.sync_error.empty()) << b.sync_error;
  EXPECT_TRUE(b.bounds_from_board);
  // the board's 20008-cl bounds and defaults
  EXPECT_EQ(b.def[0], 250);
  EXPECT_EQ(b.max[32], 7);
  EXPECT_EQ(b.min[33], 5);
  EXPECT_EQ(b.max[33], 200);
  EXPECT_EQ(b.min[34], 100);
  EXPECT_EQ(b.def[35], 606);
  EXPECT_EQ(b.def[38], 625);
  EXPECT_EQ(b.max[39], 5000);
  EXPECT_EQ(b.def[40], 900);
  EXPECT_EQ(b.max[41], 2000);
  EXPECT_EQ(b.min[42], 1000);
  EXPECT_EQ(b.max[42], 32000);
  EXPECT_EQ(b.def[45], 3);
  EXPECT_EQ(b.max[45], 3);
  // KP 250 and MEAS_ALPHA 0 are the board's defaults: only the two changed ids
  EXPECT_EQ(b.target[0], 250);
  EXPECT_EQ(b.target_source[0], ProBoardInfo::TARGET_LAYOUT);
  EXPECT_EQ(b.target[8], 0);
  EXPECT_EQ(b.target_source[8], ProBoardInfo::TARGET_LAYOUT);
  EXPECT_EQ(b.target_source[33], ProBoardInfo::TARGET_BASE);
  EXPECT_EQ(written_ids(board.frames()), std::set<int>({33, 40}));
  EXPECT_EQ(b.writes_ok, 2u);
  EXPECT_EQ(board.param(33), 80);
  EXPECT_EQ(board.param(40), 1200);
  EXPECT_EQ(b.value[33], 80);
  EXPECT_EQ(b.value[40], 1200);
  for (int id = 32; id < 46; id++) {
    if (id != 33 && id != 40) {
      EXPECT_EQ(b.value[id], PRO_FW_PARAMS_012E[id].def) << id;
    }
  }
  // every readback register up to 250 was read; 247 is polled
  EXPECT_GE(board.requests(250), 1);
  EXPECT_GE(board.requests(224), 1);
  // live sets of the new ids: range-checked against the board, written, verified
  board.clear();
  ProFwResult r = pro->fw_param_set(32, 8);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("fw.est_edges = 8 is outside [0, 7]"), std::string::npos) << r.message;
  r = pro->fw_param_set(42, 500);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("fw.v_knee = 500 is outside [1000, 32000]"), std::string::npos)
      << r.message;
  EXPECT_EQ(count_cmd(board.frames(), 241), 0);
  r = pro->fw_param_set(45, 1);
  EXPECT_TRUE(r.ok) << r.message;
  EXPECT_NE(r.message.find("fw.cl_flags = 1 written and read back"), std::string::npos)
      << r.message;
  EXPECT_EQ(board.param(45), 1);
  EXPECT_EQ(pro->board_info().target_source[45], ProBoardInfo::TARGET_LIVE);
  // SP_ACCEL 0 is refused here as on 20007
  r = pro->fw_param_set(9, 0);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("no longer accepts 0"), std::string::npos) << r.message;
}

TEST(ProFw20008, OneConfigurationGivesEachFirmwareItsValues) {
  // the same targets and per-layout values against 20005, 20007 and 20008-cl
  struct Case {
    FakeFirmware fw;
    long kp, meas_alpha;
    int count;
  };
  const Case cases[] = {{firmware_2000x(20005), 150, 0, 23},
                        {firmware_20007(), 150, 800, 32},
                        {firmware_20008(), 250, 0, 46}};
  for (const auto &c : cases) {
    FakeBoard board;
    auto pro = yaml_board(board, c.fw);
    ASSERT_TRUE(wait_board_ready(*pro, 5000ms)) << c.fw.layout;
    const auto b = pro->board_info();
    EXPECT_EQ(b.param_count, c.count);
    EXPECT_TRUE(b.sync_error.empty()) << b.sync_error;
    EXPECT_EQ(board.param(0), c.kp) << c.fw.layout;
    EXPECT_EQ(board.param(8), c.meas_alpha) << c.fw.layout;
    EXPECT_EQ(b.target[0], c.kp);
    EXPECT_EQ(b.target[8], c.meas_alpha);
    // what the driver works out without a board says the same
    const auto t = pro->fw_param_configured_targets(c.fw.layout, RoverRobotics::PRO_FW_PROFILE_CONFIGURED);
    EXPECT_EQ(t[0], c.kp);
    EXPECT_EQ(t[8], c.meas_alpha);
    for (const auto &h : board.frames()) {
      if (h.cmd == 241) {
        EXPECT_LT(h.reg, c.count) << c.fw.layout;  // never an id the board does not have
      }
      if (h.cmd == 10 && h.reg >= 160 && h.reg % 2 == 0 && h.reg <= 250) {
        EXPECT_LT((h.reg - 160) / 2, c.count) << "reg " << int(h.reg);
      }
    }
    if (c.count < 46) {
      EXPECT_EQ(board.requests(247), 0);
      // a 20008-cl parameter on an older board: refused with the layout it needs
      const ProFwResult r = pro->fw_param_set(32, 6);
      EXPECT_FALSE(r.ok);
      EXPECT_NE(r.message.find("fw.est_edges needs parameter layout 0x012e (FW 20008-cl)"),
                std::string::npos) << r.message;
      // and the A/B profile only exists on 20008-cl
      const ProFwResult p = pro->set_fw_profile(RoverRobotics::PRO_FW_PROFILE_20007);
      EXPECT_FALSE(p.ok);
      EXPECT_NE(p.message.find("this board has layout"), std::string::npos) << p.message;
    }
    EXPECT_EQ(written_ids(board.frames()).count(32), 0u);
  }
  // the 20007 answer for ids 23..31 on a 20006 board is unchanged
  FakeBoard old;
  auto pro6 = yaml_board(old, firmware_20006());
  ASSERT_TRUE(wait_board_ready(*pro6, 5000ms));
  const ProFwResult r = pro6->fw_param_set(23, 1320);
  EXPECT_NE(r.message.find("needs parameter layout 0x0120 (FW 20007)"), std::string::npos)
      << r.message;
}

TEST(ProFw20008, OutOfRangeValuesAreNeverWritten) {
  FakeBoard board;
  board.set_firmware(firmware_20008());
  auto pro = make_pro(board);
  auto t = yaml_targets();
  t[32] = 9;    // EST_EDGES max 7
  t[42] = 500;  // V_KNEE min 1000
  pro->set_fw_param_targets(t);
  auto l2e = no_layout_values();
  l2e[0] = 250;
  l2e[8] = 0;
  l2e[45] = 4;  // CL_FLAGS max 3
  pro->set_fw_param_layout_targets(0x012E, l2e);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  auto b = pro->board_info();
  EXPECT_TRUE(b.ready);  // refused values do not block motion
  EXPECT_NE(b.sync_error.find("fw.est_edges = 9 outside the board's [0, 7], not written"),
            std::string::npos) << b.sync_error;
  EXPECT_NE(b.sync_error.find("fw.v_knee = 500 outside the board's [1000, 32000]"),
            std::string::npos) << b.sync_error;
  EXPECT_NE(b.sync_error.find("fw.cl_flags = 4 outside the board's [0, 3]"),
            std::string::npos) << b.sync_error;
  EXPECT_TRUE(written_ids(board.frames()).empty());
  EXPECT_EQ(board.param(32), 6);
  EXPECT_EQ(board.param(42), 14000);
  EXPECT_EQ(board.param(45), 3);
  // a profile with one value out of the board's bounds writes nothing at all
  auto l20 = no_layout_values();
  l20[8] = 990;  // MEAS_ALPHA max 950
  pro->set_fw_param_layout_targets(0x0120, l20);
  board.clear();
  const ProFwResult r = pro->set_fw_profile(RoverRobotics::PRO_FW_PROFILE_20007);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("fw.meas_alpha = 990 is outside the board's [0, 950]; nothing written"),
            std::string::npos) << r.message;
  EXPECT_EQ(count_cmd(board.frames(), 241), 0);
  EXPECT_EQ(pro->board_info().fw_profile, RoverRobotics::PRO_FW_PROFILE_CONFIGURED);
  EXPECT_EQ(board.param(0), 250);
}

TEST(ProFw20008, Profile20007RunsTheOldControllerOnTheSameFlash) {
  FakeBoard board;
  auto pro = yaml_board(board, firmware_20008(), RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  EXPECT_EQ(board.param(0), 250);
  // not while driving
  drive(*pro, 0.3, 0.0, 0.0, 400ms);
  board.clear();
  ProFwResult r = pro->set_fw_profile(RoverRobotics::PRO_FW_PROFILE_20007);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("while stopped"), std::string::npos) << r.message;
  EXPECT_EQ(count_cmd(board.frames(), 241), 0);
  stop(*pro);
  board.clear();
  r = pro->set_fw_profile(RoverRobotics::PRO_FW_PROFILE_20007);
  ASSERT_TRUE(r.ok) << r.message;
  // KP 150, MEAS_ALPHA 800 (the 20007 values) and every 20008 feature off;
  // V_BREAK, KV_HI, KP_LO are already 0, EST_WIN/DECAY, V_KNEE/SCHED have no effect
  EXPECT_EQ(written_ids(board.frames()), std::set<int>({0, 8, 32, 35, 36, 37, 38, 40, 45}));
  for (const auto &h : board.frames()) {
    if (h.cmd >= 241 && h.cmd <= 243) {
      EXPECT_TRUE(h.neutral());
    }
  }
  const int expect_zero[] = {32, 35, 36, 37, 38, 39, 40, 41, 43, 45};
  for (int id : expect_zero) EXPECT_EQ(board.param(id), 0) << id;
  EXPECT_EQ(board.param(0), 150);
  EXPECT_EQ(board.param(8), 800);
  EXPECT_EQ(board.param(33), 40);
  EXPECT_EQ(board.param(42), 14000);
  auto b = pro->board_info();
  EXPECT_EQ(b.fw_profile, RoverRobotics::PRO_FW_PROFILE_20007);
  EXPECT_EQ(b.value[0], 150);  // read back
  EXPECT_EQ(b.value[45], 0);
  EXPECT_EQ(b.target[0], 150);
  EXPECT_EQ(b.target_source[0], ProBoardInfo::TARGET_PROFILE);
  EXPECT_EQ(b.target_source[32], ProBoardInfo::TARGET_PROFILE);
  EXPECT_NE(r.message.find("fw.kp 150"), std::string::npos) << r.message;
  EXPECT_NE(r.message.find("written and read back"), std::string::npos) << r.message;
  // closed loop still drives, with the 20007 estimator: reg 247 reads 0
  EXPECT_EQ(wait_est_used(*pro, 0.5, 0.0, {0}), 0);
  EXPECT_EQ(board.frames().back().l, 150);
  stop(*pro);
  // a board reset (RAM back to its flash defaults) gets the profile again
  const auto ready = pro->board_info().ready_count;
  board.reset_board(0);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms, ready));
  EXPECT_EQ(board.param(0), 150);
  EXPECT_EQ(board.param(32), 0);
  EXPECT_EQ(board.param(45), 0);
  // the same call again: nothing to write
  board.clear();
  r = pro->set_fw_profile(RoverRobotics::PRO_FW_PROFILE_20007);
  EXPECT_TRUE(r.ok) << r.message;
  EXPECT_EQ(count_cmd(board.frames(), 241), 0);
  // back to 20008-cl
  r = pro->set_fw_profile(RoverRobotics::PRO_FW_PROFILE_CONFIGURED);
  ASSERT_TRUE(r.ok) << r.message;
  EXPECT_EQ(board.param(0), 250);
  EXPECT_EQ(board.param(8), 0);
  EXPECT_EQ(board.param(32), 6);
  EXPECT_EQ(board.param(35), 606);
  EXPECT_EQ(board.param(40), 900);
  EXPECT_EQ(board.param(45), 3);
  b = pro->board_info();
  EXPECT_EQ(b.fw_profile, RoverRobotics::PRO_FW_PROFILE_CONFIGURED);
  EXPECT_EQ(b.target_source[0], ProBoardInfo::TARGET_LAYOUT);
  EXPECT_EQ(wait_est_used(*pro, 0.5, 0.0, {0x0606}), 0x0606);  // 6 intervals per side
}

TEST(ProFw20008, ProfileChosenBeforeTheBoardIsReadyIsSynced) {
  FakeBoard board;
  board.set_firmware(firmware_20008());
  auto pro = make_pro(board);
  pro->set_fw_param_targets(yaml_targets());
  set_yaml_layout_values(*pro);
  const ProFwResult r = pro->set_fw_profile(RoverRobotics::PRO_FW_PROFILE_20007);
  EXPECT_TRUE(r.ok) << r.message;
  EXPECT_NE(r.message.find("recorded"), std::string::npos) << r.message;
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  EXPECT_EQ(written_ids(board.frames()), std::set<int>({0, 8, 32, 35, 36, 37, 38, 40, 45}));
  EXPECT_EQ(board.param(0), 150);
  EXPECT_EQ(board.param(8), 800);
  EXPECT_EQ(pro->board_info().fw_profile, RoverRobotics::PRO_FW_PROFILE_20007);
  EXPECT_TRUE(pro->board_info().sync_error.empty()) << pro->board_info().sync_error;
}

TEST(ProFw20008, MigratedTableFrom20007) {
  // a 20007 table saved with KP 150 and MEAS_ALPHA 800, then 20008-cl flashed
  FakeBoard board;
  auto fw = firmware_20008();
  fw.stored = {{0, 150}, {8, 800}};
  fw.stored_layout = 0x0120;
  board.set_firmware(fw);
  auto pro = make_pro(board);
  pro->set_fw_param_targets(yaml_targets());
  set_yaml_layout_values(*pro);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  const auto b = pro->board_info();
  EXPECT_EQ(ProBoardInfo::param_status_names(b.param_status), "LOADED|DIRTY|MIGRATED");
  EXPECT_TRUE(b.ready);
  // the firmware moved KP to 250 itself: only MEAS_ALPHA is written
  EXPECT_EQ(written_ids(board.frames()), std::set<int>({8}));
  EXPECT_EQ(board.param(0), 250);
  EXPECT_EQ(board.param(8), 0);
}

TEST(ProFw20008, EstimatorIntervalsReachTheBoardRecord) {
  FakeBoard board;
  auto pro = yaml_board(board, firmware_20008(), RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  EXPECT_EQ(wait_est_used(*pro, 0.5, 0.0, {0x0606}), 0x0606);
  auto b = pro->board_info();
  EXPECT_NEAR(b.measured[0] / 14085.0, 0.5, 0.01);  // x4 telemetry as on 20007
  // one track turning, the other stopped: that side reads 0
  const long one = wait_est_used(*pro, 0.1, 0.55, {0x0006, 0x0600});
  b = pro->board_info();
  EXPECT_TRUE(one == 0x0006 || one == 0x0600)
      << std::hex << one << " L " << b.setpoint[0] << " R " << b.setpoint[1];
  EXPECT_EQ(wait_est_used(*pro, 0.0, 0.0, {0}), 0);
  EXPECT_GE(board.requests(247), 3);
}

TEST(ProFw20008, LayoutTablesAndRanges) {
  EXPECT_EQ(RoverRobotics::pro_fw_param_count(0x012E), 46);
  EXPECT_EQ(RoverRobotics::pro_fw_param_count(0x0120), 32);
  EXPECT_EQ(RoverRobotics::pro_fw_param_count(0x012F), 0);
  EXPECT_EQ(RoverRobotics::pro_fw_param_table(0x0120), PRO_FW_PARAMS_0120);
  EXPECT_EQ(RoverRobotics::pro_fw_param_table(0x012E), PRO_FW_PARAMS_012E);
  EXPECT_EQ(RoverRobotics::pro_fw_param_ros_name(32), "fw.est_edges");
  EXPECT_EQ(RoverRobotics::pro_fw_param_ros_name(40), "fw.ka");
  EXPECT_EQ(RoverRobotics::pro_fw_param_ros_name(45), "fw.cl_flags");
  EXPECT_EQ(RoverRobotics::pro_fw_param_from_ros_name("fw.ks_run_r_rev"), 38);
  EXPECT_EQ(RoverRobotics::pro_fw_param_first_layout(22), 0x0117);
  EXPECT_EQ(RoverRobotics::pro_fw_param_first_layout(31), 0x0120);
  EXPECT_EQ(RoverRobotics::pro_fw_param_first_layout(32), 0x012E);
  // ids 0..31 as 20007, except the KP default
  for (int id = 0; id < PRO_FW_PARAM_COUNT_0120; id++) {
    EXPECT_STREQ(PRO_FW_PARAMS_012E[id].name, PRO_FW_PARAMS_0120[id].name);
    EXPECT_EQ(PRO_FW_PARAMS_012E[id].min, PRO_FW_PARAMS_0120[id].min) << id;
    EXPECT_EQ(PRO_FW_PARAMS_012E[id].max, PRO_FW_PARAMS_0120[id].max) << id;
    EXPECT_EQ(PRO_FW_PARAMS_012E[id].protection, PRO_FW_PARAMS_0120[id].protection);
    if (id != 0) {
      EXPECT_EQ(PRO_FW_PARAMS_012E[id].def, PRO_FW_PARAMS_0120[id].def) << id;
    }
  }
  EXPECT_EQ(PRO_FW_PARAMS_012E[0].def, 250);
  EXPECT_EQ(PRO_FW_PARAMS_0120[0].def, 150);
  // ids 32..45: tier 1, defaults inside their bounds, an off value inside too
  for (int id = PRO_FW_PARAM_COUNT_0120; id < PRO_FW_PARAM_COUNT_012E; id++) {
    const auto &s = PRO_FW_PARAMS_012E[id];
    EXPECT_FALSE(s.protection) << id;
    EXPECT_GE(s.def, s.min) << id;
    EXPECT_LE(s.def, s.max) << id;
    const long off = RoverRobotics::pro_fw_param_off_value(id);
    if (off >= 0) {
      EXPECT_GE(off, s.min) << id;
      EXPECT_LE(off, s.max) << id;
    }
  }
  EXPECT_EQ(RoverRobotics::pro_fw_param_off_value(33), -1);
  EXPECT_EQ(RoverRobotics::pro_fw_param_off_value(0), -1);
  long lo = 0, hi = 0;
  RoverRobotics::pro_fw_param_range(42, lo, hi);
  EXPECT_EQ(lo, 1000);
  EXPECT_EQ(hi, 32000);
  RoverRobotics::pro_fw_param_range(9, lo, hi);  // still the union of all three
  EXPECT_EQ(lo, 0);
  RoverRobotics::ProFwProfile p;
  EXPECT_TRUE(RoverRobotics::pro_fw_profile_parse("20007", p));
  EXPECT_EQ(p, RoverRobotics::PRO_FW_PROFILE_20007);
  EXPECT_TRUE(RoverRobotics::pro_fw_profile_parse("configured", p));
  EXPECT_EQ(p, RoverRobotics::PRO_FW_PROFILE_CONFIGURED);
  EXPECT_FALSE(RoverRobotics::pro_fw_profile_parse("20006", p));
  // the 20007 profile for a 0x012E board, worked out without one
  FakeBoard board;
  auto pro = make_pro(board);
  pro->set_fw_param_targets(yaml_targets());
  set_yaml_layout_values(*pro);
  std::array<int, PRO_FW_PARAM_COUNT> src{};
  const auto t = pro->fw_param_configured_targets(0x012E, RoverRobotics::PRO_FW_PROFILE_20007, &src);
  EXPECT_EQ(t[0], 150);
  EXPECT_EQ(t[8], 800);
  EXPECT_EQ(t[32], 0);
  EXPECT_EQ(t[33], 40);
  EXPECT_EQ(t[45], 0);
  EXPECT_EQ(src[32], ProBoardInfo::TARGET_PROFILE);
  EXPECT_EQ(src[33], ProBoardInfo::TARGET_BASE);
  // other layouts ignore the profile
  const auto t7 = pro->fw_param_configured_targets(0x0120, RoverRobotics::PRO_FW_PROFILE_20007);
  EXPECT_EQ(t7[8], 800);
  EXPECT_EQ(t7[0], 150);
}

// ---- /diagnostics on a real protocol object against the fake FW 20007 board ----

namespace {

/* what the driver's publish_pro_diagnostics() takes from the protocol */
RoverRobotics::ProDiagInput diag_input(ProProtocolObject &pro, const char *device) {
  RoverRobotics::ProDiagInput in;
  in.now_s = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  in.wall_s = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  in.device = device;
  in.port_open = pro.port_open();
  in.port_losses = pro.port_losses();
  in.tx_dropped = pro.tx_dropped_frames();
  in.tx_write_errors = pro.tx_write_errors();
  in.data = pro.status_request();
  in.connected = pro.is_connected();
  in.first_data_seen = in.data.link_age_ms >= 0;
  in.since_start_s = 30;
  in.fw = pro.firmware_info();
  in.board = pro.board_info();
  in.poll = pro.poll_stats();
  in.frame_hz_target = pro.poll_frame_hz();
  in.odom_published = 0;
  return in;
}

std::map<std::string, RoverRobotics::ProDiagEntry> diag_run(RoverRobotics::ProDiagnostics &d,
                                                           const RoverRobotics::ProDiagInput &in) {
  std::map<std::string, RoverRobotics::ProDiagEntry> out;
  for (auto &e : d.update(in)) out[e.name] = e;
  return out;
}

}  // namespace

TEST(ProDiagnosticsPty, FakeBoard20007LinkPollingThermalAndLoss) {
  FakeBoard board;
  board.set_firmware(firmware_20007());
  auto pro = make_pro(board);
  pro->set_fw_param_targets(without_protection(targets_20007()));
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  RoverRobotics::ProDiagnostics d;
  std::map<std::string, RoverRobotics::ProDiagEntry> es;
  // 4 s of healthy running, sampled at 4 Hz like a fast diagnostics timer
  for (int i = 0; i < 16; i++) {
    drive(*pro, 0.0, 0.0, 0.0, 250ms);
    es = diag_run(d, diag_input(*pro, board.device()));
  }
  EXPECT_EQ(es["rover_pro: link"].level, RoverRobotics::PRO_DIAG_OK) << es["rover_pro: link"].message;
  EXPECT_EQ(*es["rover_pro: link"].value("port_open"), "true");
  EXPECT_EQ(es["rover_pro: board"].level, RoverRobotics::PRO_DIAG_OK) << es["rover_pro: board"].message;
  EXPECT_EQ(es["rover_pro: firmware"].level, RoverRobotics::PRO_DIAG_OK) << es["rover_pro: firmware"].message;
  EXPECT_EQ(es["rover_pro: thermal"].level, RoverRobotics::PRO_DIAG_OK) << es["rover_pro: thermal"].message;
  // every polled group is measured and none is far below its target
  const auto &poll = es["rover_pro: polling"];
  EXPECT_EQ(poll.level, RoverRobotics::PRO_DIAG_OK) << poll.message;
  const double rpm = std::stod(*poll.value("poll_rpm_hz"));
  const double rpm_target = std::stod(*poll.value("poll_rpm_target_hz"));
  EXPECT_GT(rpm, 0.8 * rpm_target) << "rpm " << rpm << " target " << rpm_target;
  EXPECT_FALSE(poll.value("poll_telemetry_hz")->empty());
  // a hot board through the whole stack
  board.set_reg7(217, 52);
  std::this_thread::sleep_for(2500ms);
  es = diag_run(d, diag_input(*pro, board.device()));
  EXPECT_EQ(es["rover_pro: thermal"].level, RoverRobotics::PRO_DIAG_WARN) << es["rover_pro: thermal"].message;
  EXPECT_NE(es["rover_pro: thermal"].message.find("board 52 deg C"), std::string::npos);
  // the board goes quiet: link ERROR, board data STALE
  board.set_mode(FakeBoard::SILENT);
  std::this_thread::sleep_for(500ms);
  es = diag_run(d, diag_input(*pro, board.device()));
  EXPECT_EQ(es["rover_pro: link"].level, RoverRobotics::PRO_DIAG_ERROR);
  EXPECT_NE(es["rover_pro: link"].message.find("no valid reply for"), std::string::npos)
      << es["rover_pro: link"].message;
  EXPECT_EQ(es["rover_pro: board"].level, RoverRobotics::PRO_DIAG_STALE);
  EXPECT_EQ(es["rover_pro: odometry"].level, RoverRobotics::PRO_DIAG_WARN);
  // USB unplug: the port is closed and counted
  board.hang_up();
  std::this_thread::sleep_for(300ms);
  auto in = diag_input(*pro, board.device());
  EXPECT_EQ(in.port_open, 0);
  EXPECT_GE(in.port_losses, 1u);
  es = diag_run(d, in);
  EXPECT_NE(es["rover_pro: link"].message.find("closed after a hang-up"), std::string::npos)
      << es["rover_pro: link"].message;
}

TEST(ProProtocolPty, TurnShapingMath) {
  FakeBoard board;
  auto pro = make_pro(board);
  // defaults: no compensation, no cap -> unchanged
  EXPECT_DOUBLE_EQ(pro->shaped_angular(1.5), 1.5);
  pro->set_turn_shaping(0.61, true, 0.0);
  EXPECT_NEAR(pro->shaped_angular(1.5), 1.5 / 0.61, 1e-9);
  EXPECT_NEAR(pro->shaped_angular(-3.0), -3.0 / 0.61, 1e-9);
  EXPECT_DOUBLE_EQ(pro->shaped_angular(0.0), 0.0);
  EXPECT_DOUBLE_EQ(pro->shaped_angular(std::nan("")), 0.0);
  // cap 1.0 m/s per side = 1.0 / (0.5 x 0.365) rad/s on the sides
  pro->set_turn_shaping(0.61, true, 1.0);
  EXPECT_NEAR(pro->shaped_angular(13.7), 1.0 / 0.1825, 1e-9);
  EXPECT_NEAR(pro->shaped_angular(-13.7), -1.0 / 0.1825, 1e-9);
  // traction factor clamped to 0.2..1, bad cap = off
  pro->set_turn_shaping(5.0, true, -1.0);
  EXPECT_DOUBLE_EQ(pro->shaped_angular(2.0), 2.0);
  pro->set_turn_shaping(0.01, true, std::nan(""));
  EXPECT_NEAR(pro->shaped_angular(1.0), 5.0, 1e-9);
}

TEST(ProProtocolPty, TurnCompensationFadesWithSpeed) {
  FakeBoard board;
  auto pro = make_pro(board);
  pro->set_turn_shaping(0.61, true, 0.0, 0.5);
  const double k = 1.0 / 0.61;
  EXPECT_NEAR(pro->shaped_angular(1.0, 0.0), k, 1e-9);                    // spin: full
  EXPECT_NEAR(pro->shaped_angular(1.0, 0.25), 1.0 + (k - 1.0) * 0.5, 1e-9);  // half way
  EXPECT_NEAR(pro->shaped_angular(1.0, -0.25), 1.0 + (k - 1.0) * 0.5, 1e-9); // reverse too
  EXPECT_NEAR(pro->shaped_angular(1.0, 0.5), 1.0, 1e-9);                  // none from 0.5 m/s
  EXPECT_NEAR(pro->shaped_angular(-1.0, 2.0), -1.0, 1e-9);
  pro->set_turn_shaping(0.61, true, 0.0, 0.0);                            // 0 = never fade
  EXPECT_NEAR(pro->shaped_angular(1.0, 2.0), k, 1e-9);
}

TEST(ProProtocolPty, TurnShapingReachesTheBytes) {
  FakeBoard board;
  auto pro = make_pro(board);
  // 1.5 rad/s spin: 0.5 x 0.365 x 1.5 = 0.274 m/s per side -> ~14 bytes from neutral
  drive(*pro, 0.0, 1.5, 0.0, 400ms);
  auto f = board.frames();
  ASSERT_FALSE(f.empty());
  EXPECT_NEAR(f.back().r - 125, 14, 1);
  EXPECT_NEAR(125 - f.back().l, 14, 1);
  // compensated: / 0.61 -> 0.449 m/s -> ~22 bytes
  pro->set_turn_shaping(0.61, true, 0.0);
  drive(*pro, 0.0, 1.5, 0.0, 400ms);
  f = board.frames();
  EXPECT_NEAR(f.back().r - 125, 22, 1);
  EXPECT_NEAR(125 - f.back().l, 22, 1);
  // cap 0.3 m/s per side -> 15 bytes, however hard the spin command; straight driving is not capped
  pro->set_turn_shaping(0.61, true, 0.3);
  drive(*pro, 0.0, 10.0, 0.0, 400ms);
  f = board.frames();
  EXPECT_NEAR(f.back().r - 125, 15, 1);
  EXPECT_NEAR(125 - f.back().l, 15, 1);
  drive(*pro, 1.0, 0.0, 0.0, 400ms);
  f = board.frames();
  EXPECT_EQ(f.back().l, 175);
  EXPECT_EQ(f.back().r, 175);
}

TEST(ProTurnFirstRamp, TurnDiesBeforeSpeedingUp) {
  // spin left (L -0.8, R +0.8) -> straight 1.38 m/s, 1.4 / 1.95 m/s^2, 20 ms steps
  double l = -0.8, r = 0.8, yaw = 0.0, t = 0.0, t_turn_gone = -1.0;
  const double dt = 0.02;
  while (t < 3.0) {
    double tl = 1.38, tr = 1.38;
    ProProtocolObject::turn_first_step(tl, tr, l, r, 1.4, 1.95, dt);
    EXPECT_LE(std::fabs(tl - l), 1.95 * dt + 1e-9);
    EXPECT_LE(std::fabs(tr - r), 1.95 * dt + 1e-9);
    l = tl; r = tr; t += dt;
    yaw += (r - l) * dt;
    if (t_turn_gone < 0 && std::fabs(r - l) < 0.01) t_turn_gone = t;
  }
  EXPECT_NEAR(l, 1.38, 1e-6);
  EXPECT_NEAR(r, 1.38, 1e-6);
  EXPECT_GT(t_turn_gone, 0.0);
  EXPECT_LT(t_turn_gone, 0.45);           // 1.6 m/s of turn at 2 x 1.95 m/s^2
  EXPECT_LT(yaw, 0.35);                   // independent side ramps give ~1.3
}

TEST(ProTurnFirstRamp, StraightAndStop) {
  double l = 0.0, r = 0.0;
  double tl = 1.0, tr = 1.0;
  ProProtocolObject::turn_first_step(tl, tr, l, r, 1.4, 1.95, 0.1);  // straight: plain accel ramp
  EXPECT_NEAR(tl, 0.14, 1e-9);
  EXPECT_NEAR(tr, 0.14, 1e-9);
  tl = 0.0; tr = 0.0;
  ProProtocolObject::turn_first_step(tl, tr, 1.0, 1.0, 1.4, 1.95, 0.1);  // both 0: stop at once
  EXPECT_EQ(tl, 0.0);
  EXPECT_EQ(tr, 0.0);
  tl = 0.5; tr = 0.5;
  ProProtocolObject::turn_first_step(tl, tr, 1.0, 1.0, 1.4, 1.95, 0.1);  // slowing: decel rate
  EXPECT_NEAR(tl, 0.805, 1e-9);
  EXPECT_NEAR(tr, 0.805, 1e-9);
}

// ---- driver bug fixes 2026-11-25 ----

// Bug 1: FW 20006+ answers 0x8000 to nearly every register until reg 154 =
// 0x00FF. A driver started during a cold boot dropped regs < 100 for good
// (flipper 46/6/8, currents 10/12, 20/24/48/94/96).
TEST(ProFwBoardPty, ColdBootRegistersAnswering8000ArePolledOnceTheGateOpens) {
  const std::vector<uint8_t> regs = {6, 8, 10, 12, 24, 46, 48, 94, 96};
  FakeBoard board;
  auto fw = firmware_20006(2500);
  fw.overrides[20] = 0x8000;  // a register this build really lacks (answers through the gate)
  auto pro = ready_board(board, fw);
  ASSERT_TRUE(wait_resolved(*pro, 1500ms));  // 40, 72..92 answer through the gate
  std::this_thread::sleep_for(1200ms);       // every register asked once, all 0x8000
  EXPECT_FALSE(pro->board_info().ready);
  for (uint8_t reg : regs) EXPECT_GE(board.requests(reg), 1) << "reg " << int(reg);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  board.clear();
  std::this_thread::sleep_for(2000ms);
  for (uint8_t reg : regs) EXPECT_GE(board.requests(reg), 1) << "reg " << int(reg) << " dropped";
  EXPECT_LE(board.requests(20), 1);  // dropped on its first reply after the gate opened
  const auto st = pro->status_request();
  EXPECT_EQ(st.battery1_SOC, 900);  // reg 24 data, not the boot-window 0x8000
  // a reset noticed one poll late (0x8000 while the record still says ready):
  // the gate opening again polls everything again
  const auto n = pro->board_info().ready_count;
  board.reset_board(1500);
  ASSERT_TRUE(wait_board_ready(*pro, 6000ms, n));
  board.clear();
  std::this_thread::sleep_for(2000ms);
  for (uint8_t reg : regs) EXPECT_GE(board.requests(reg), 1) << "reg " << int(reg) << " after reset";
  EXPECT_LE(board.requests(20), 1);
}

// Bug 2: the battery-protection OK message said "no trip since the driver
// started" while 4 trips had been counted (heat test 2026-11-24)
TEST(ProBoardMonitors, BatteryProtectionOkMessageAgreesWithTheTripCount) {
  RoverRobotics::ProBatteryTripMonitor m;
  ProBoardInfo b = board_7();
  m.update(0.0, b);
  EXPECT_EQ(m.ok_message(b), "ok, no overcurrent trip since the board started");
  for (long trips = 1; trips <= 4; trips++) {
    b.oc_trips = trips;
    m.update(trips * 1.0, b);
  }
  b.oc_since_s = 300.0;
  const auto r = m.update(100.0, b);  // the 30 s warning is over
  EXPECT_EQ(r.level, PRO_DIAG_OK);
  EXPECT_EQ(m.new_trips(), 4);
  EXPECT_EQ(m.ok_message(b),
            "ok now; 4 overcurrent trips since the driver started (4 since the board started, "
            "last 300 s ago)");
  // the driver restarted after the trips: none seen, but the board counted them
  RoverRobotics::ProBatteryTripMonitor fresh;
  fresh.update(0.0, b);
  EXPECT_EQ(fresh.new_trips(), 0);
  EXPECT_EQ(fresh.ok_message(b),
            "ok now; no overcurrent trip since the driver started, but 4 since the board "
            "started, last 300 s ago");
  EXPECT_EQ(fresh.ok_message(b).find("no trip since the driver started"), std::string::npos);
}

namespace {
// one 1 Hz reg 203 sample (what board_store does on a reply)
void tx_sample(ProBoardInfo &b, long tx) {
  b.i2c2_transactions = tx;
  b.i2c2_tx_reads++;
}
}  // namespace

// Bug 3: the I2C2 bus died in the heat test: reg 203 froze, every job's
// error counter climbed to 255, temperatures / fan / SOC A unreadable
TEST(ProBoardMonitors, I2c2BusStuckIsAnErrorWithThePowerCycleAction) {
  RoverRobotics::ProI2c2Monitor m;
  ProBoardInfo b = board_7();
  // a healthy bus: the counter moves on every sample
  for (int t = 0; t <= 10; t++) {
    tx_sample(b, 21000 + 35 * t);
    EXPECT_EQ(m.update(t, b).level, PRO_DIAG_OK);
  }
  EXPECT_FALSE(m.stuck());
  // frozen while every job fails
  long e = 0;
  int t = 11;
  for (; t <= 15; t++) {
    tx_sample(b, 21465);
    e += 7;
    for (auto &j : b.i2c2_job) j = std::min(e, 255L);
    m.update(t, b);
    EXPECT_FALSE(m.stuck()) << "only " << t - 11 << " s frozen";
  }
  tx_sample(b, 21465);
  for (auto &j : b.i2c2_job) j = 255;
  auto r = m.update(16, b);
  EXPECT_TRUE(m.stuck());
  EXPECT_EQ(r.level, PRO_DIAG_ERROR);
  EXPECT_NE(r.message().find("I2C2 bus stuck: transaction counter frozen at 21465 for 5 s"),
            std::string::npos) << r.message();
  EXPECT_STREQ(RoverRobotics::ProI2c2Monitor::STUCK_ACTION,
               "power cycle the main switch; a soft reset does not clear it");
  // saturated counters cannot rise any more: still stuck while frozen
  for (t = 17; t < 60; t++) {
    tx_sample(b, 21465);
    m.update(t, b);
  }
  EXPECT_TRUE(m.stuck());
  // no fresh sample (reg 203 not re-read) does not count as frozen
  RoverRobotics::ProI2c2Monitor m2;
  ProBoardInfo c = board_7();
  tx_sample(c, 5);
  for (int k = 0; k < 20; k++) {
    for (auto &j : c.i2c2_job) j = k;
    m2.update(k, c);
  }
  EXPECT_FALSE(m2.stuck());
  // the bus recovers: the counter moves again
  tx_sample(b, 21470);
  EXPECT_NE(m.update(61, b).level, PRO_DIAG_ERROR);
  EXPECT_FALSE(m.stuck());
  // frozen but nothing failing (and not saturated): not stuck
  RoverRobotics::ProI2c2Monitor m3;
  ProBoardInfo q = board_7();
  for (int k = 0; k < 20; k++) {
    tx_sample(q, 1234);
    m3.update(k, q);
  }
  EXPECT_FALSE(m3.stuck());
  // a board that is not ready (restarting) is not judged
  q.ready = false;
  for (int k = 20; k < 40; k++) {
    tx_sample(q, 0);
    for (auto &j : q.i2c2_job) j = k;
    m3.update(k, q);
  }
  EXPECT_FALSE(m3.stuck());
}

// Bug 4: BatteryState percentage from the SMBus SOC, the voltage map only
// without one
TEST(ProBoardMonitors, BatteryPercentPrefersTheSmbusSoc) {
  RoverRobotics::ProBatterySoc soc;
  ProBoardInfo b = board_7();
  // not read yet: the voltage map
  auto p = soc.update(0, b, 61.0);
  EXPECT_FALSE(p.from_soc);
  EXPECT_EQ(p.source, "voltage_reg24");
  EXPECT_DOUBLE_EQ(p.percent, 61.0);
  b.soc[0] = 75;
  b.soc[1] = 79;
  b.soc_age_ms[0] = b.soc_age_ms[1] = 400;
  p = soc.update(1, b, 6.0);  // the voltage map sags to 6 % under load
  EXPECT_TRUE(p.from_soc);
  EXPECT_EQ(p.source, "smbus_soc_a+b");
  EXPECT_DOUBLE_EQ(p.percent, 77.0);
  EXPECT_EQ(p.detail, "SMBus SOC: A 75 %, B 79 % (mean 77 %)");
  // battery B NACKs (garbage), A alone
  b.soc[1] = 0xFFFF;
  p = soc.update(2, b, 6.0);
  EXPECT_EQ(p.source, "smbus_soc_a");
  EXPECT_DOUBLE_EQ(p.percent, 75.0);
  EXPECT_NE(p.detail.find("B no valid read (65535)"), std::string::npos) << p.detail;
  // battery A never read (255), B alone
  b.soc[0] = 255;
  b.soc[1] = 79;
  p = soc.update(3, b, 6.0);
  EXPECT_EQ(p.source, "smbus_soc_b");
  EXPECT_DOUBLE_EQ(p.percent, 79.0);
  // stale registers are not used
  b.soc[0] = 75;
  b.soc_age_ms[0] = b.soc_age_ms[1] = 20000;
  p = soc.update(4, b, 33.0);
  EXPECT_EQ(p.source, "voltage_reg24");
  EXPECT_DOUBLE_EQ(p.percent, 33.0);
  // older firmware: no SOC registers, always the voltage map
  ProBoardInfo old = board_7();
  old.caps2 = 0x01FF;
  old.soc[0] = 75;
  old.soc_age_ms[0] = 100;
  p = RoverRobotics::ProBatterySoc().update(0, old, 50.0);
  EXPECT_EQ(p.source, "voltage_reg24");
  EXPECT_NE(p.detail.find("before FW 20007"), std::string::npos) << p.detail;
}

// Bugs 3 and 4 end to end: regs 34/36 polled on 20007, the bus dies (reg 203
// frozen, errors climbing): ERROR stuck, SOC A (its last value) no longer used
TEST(ProFw20007, BatterySocAndI2c2BusStuckEndToEnd) {
  FakeBoard board;
  board.set_firmware(firmware_20007());
  auto pro = make_pro(board);
  pro->set_fw_param_targets(without_protection(targets_20007()));
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  std::this_thread::sleep_for(2500ms);
  auto b = pro->board_info();
  EXPECT_EQ(b.soc[0], 97);
  EXPECT_EQ(b.soc[1], 100);
  EXPECT_GE(b.soc_age_ms[0], 0);
  EXPECT_LE(b.soc_age_ms[0], 2500);
  EXPECT_GE(board.requests(34), 1);
  EXPECT_GE(board.requests(36), 1);
  RoverRobotics::ProBatterySoc soc;
  auto p = soc.update(0, b, 42.0);
  EXPECT_EQ(p.source, "smbus_soc_a+b");
  EXPECT_DOUBLE_EQ(p.percent, 98.5);
  // the fake's reg 203 stays at 1234: the bus is dead once the errors climb
  RoverRobotics::ProI2c2Monitor mon;
  const auto t0 = std::chrono::steady_clock::now();
  uint16_t e = 0;
  double t = 0;
  while ((t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count()) < 8.0) {
    e = static_cast<uint16_t>(std::min<int>(e + 4, 255));
    for (uint8_t reg = 205; reg <= 213; reg += 2) board.set_reg7(reg, e);
    b = pro->board_info();
    mon.update(t, b);
    p = soc.update(t, b, 42.0);
    std::this_thread::sleep_for(500ms);
  }
  EXPECT_TRUE(mon.stuck());
  EXPECT_EQ(b.i2c2_transactions, 1234);
  EXPECT_EQ(p.source, "smbus_soc_b");  // A keeps its last value on a dead bus
  EXPECT_DOUBLE_EQ(p.percent, 100.0);
  // battery B NACKs too: back to the voltage map
  board.set_soc(97, 0xFFFF);
  std::this_thread::sleep_for(2500ms);
  b = pro->board_info();
  EXPECT_EQ(b.soc[1], 0xFFFF);
  p = soc.update(t + 3, b, 42.0);
  EXPECT_EQ(p.source, "voltage_reg24");
  EXPECT_DOUBLE_EQ(p.percent, 42.0);
}

// ---- FW 20009: layout 0x0130, ids 46..47, TACH_FAULT_U 400, CL_FLAGS 0..255,
// the 20009 telemetry registers ----

namespace {

FakeFirmware firmware_20009(int boot_ms = 0) {
  FakeFirmware fw = firmware_2000x(20009, boot_ms);
  fw.caps2 = 0x3FFF;
  fw.layout = 0x0130;
  fw.speed_shift = 2;
  // fan start-up ran, chip answered, burst, profile read back; 1 retry, 200 ms wait
  fw.regs9[255] = 0x210F;
  // power bus: path 5 (BT-70791C), matched on bus A, one name-read round
  fw.regs9[109] = 0x0015 | (1 << 6);
  // bus A name bytes: length 9, then "BT-70791C" (byte 2k low, 2k+1 high)
  const char *name = "\x09" "BT-70791C";
  for (int i = 0; i < 5; i++) {
    fw.regs9[static_cast<uint8_t>(111 + 2 * i)] =
        static_cast<uint16_t>(static_cast<uint8_t>(name[2 * i]) |
                              (static_cast<uint8_t>(name[2 * i + 1]) << 8));
  }
  fw.regs9[149] = 0x1000 | 1000;  // voltage FF enabled, scale 1.000
  fw.regs9[157] = 100;
  fw.regs9[131] = 1000;            // low-voltage derate off, cap 1000, voltage ok
  fw.regs9[159] = 0x1314;          // tach 0x14, rotation 3 s into the boot burst, seen
  return fw;
}

// pro_config.yaml with the 20009 additions: fw_layout_0130 {tach_fault_u 400, cl_flags 15}
void set_yaml_layout_values_20009(ProProtocolObject &pro) {
  set_yaml_layout_values(pro);
  auto l30 = no_layout_values();
  l30[15] = 400;
  l30[45] = 15;
  pro.set_fw_param_layout_targets(0x0130, l30);
}

// keeps the command fresh until pred holds (the 20009 registers are 0.2..1 Hz)
template <typename Pred>
bool wait_board(ProProtocolObject &pro, Pred pred, std::chrono::milliseconds timeout = 12000ms) {
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < end) {
    drive(pro, 0.0, 0.0, 0.0, 100ms);
    if (pred(pro.board_info())) return true;
  }
  return false;
}

}  // namespace

TEST(ProFw20009, LayoutTablesAndRanges) {
  EXPECT_EQ(RoverRobotics::pro_fw_param_count(0x0130), 48);
  EXPECT_EQ(RoverRobotics::pro_fw_param_count(0x012E), 46);
  EXPECT_EQ(RoverRobotics::pro_fw_param_table(0x0130), PRO_FW_PARAMS_0130);
  EXPECT_STREQ(RoverRobotics::pro_fw_layout_firmware(0x0130), "FW 20009");
  EXPECT_TRUE(RoverRobotics::pro_fw_layout_has_cl(0x0130));
  EXPECT_TRUE(RoverRobotics::pro_fw_layout_has_cl(0x012E));
  EXPECT_FALSE(RoverRobotics::pro_fw_layout_has_cl(0x0120));
  EXPECT_EQ(RoverRobotics::pro_fw_param_first_layout(45), 0x012E);
  EXPECT_EQ(RoverRobotics::pro_fw_param_first_layout(46), 0x0130);
  EXPECT_EQ(RoverRobotics::pro_fw_param_first_layout(47), 0x0130);
  EXPECT_EQ(RoverRobotics::pro_fw_param_ros_name(46), "fw.flip_ramp");
  EXPECT_EQ(RoverRobotics::pro_fw_param_ros_name(47), "fw_protection.bat_ilim_pct");
  EXPECT_EQ(RoverRobotics::pro_fw_param_from_ros_name("fw_protection.bat_ilim_pct"), 47);
  // ids 0..45 as 20008-cl except the TACH_FAULT_U and CL_FLAGS defaults and the CL_FLAGS max
  for (int id = 0; id < PRO_FW_PARAM_COUNT_012E; id++) {
    EXPECT_STREQ(PRO_FW_PARAMS_0130[id].name, PRO_FW_PARAMS_012E[id].name);
    EXPECT_EQ(PRO_FW_PARAMS_0130[id].min, PRO_FW_PARAMS_012E[id].min) << id;
    EXPECT_EQ(PRO_FW_PARAMS_0130[id].protection, PRO_FW_PARAMS_012E[id].protection) << id;
    if (id != 15 && id != 45) EXPECT_EQ(PRO_FW_PARAMS_0130[id].def, PRO_FW_PARAMS_012E[id].def) << id;
    if (id != 45) EXPECT_EQ(PRO_FW_PARAMS_0130[id].max, PRO_FW_PARAMS_012E[id].max) << id;
  }
  EXPECT_EQ(PRO_FW_PARAMS_012E[15].def, 150);
  EXPECT_EQ(PRO_FW_PARAMS_0130[15].def, 400);
  EXPECT_EQ(PRO_FW_PARAMS_012E[45].max, 3);
  EXPECT_EQ(PRO_FW_PARAMS_012E[45].def, 3);
  EXPECT_EQ(PRO_FW_PARAMS_0130[45].def, 15);   // FW 20009: bits 2 and 3 on by default
  EXPECT_EQ(PRO_FW_PARAMS_0130[45].max, 511);  // bit 8 low-voltage derate
  EXPECT_EQ(PRO_FW_PARAMS_0130[46].def, 248);
  EXPECT_FALSE(PRO_FW_PARAMS_0130[46].protection);
  EXPECT_EQ(PRO_FW_PARAMS_0130[47].def, 80);
  EXPECT_EQ(PRO_FW_PARAMS_0130[47].min, 50);
  EXPECT_EQ(PRO_FW_PARAMS_0130[47].max, 95);
  EXPECT_TRUE(PRO_FW_PARAMS_0130[47].protection);
  long lo = 0, hi = 0;
  RoverRobotics::pro_fw_param_range(45, lo, hi);  // the widest: 0..511
  EXPECT_EQ(hi, 511);
  EXPECT_EQ(RoverRobotics::pro_cl_flag_names(0x100), "lowv_derate");
  EXPECT_EQ(RoverRobotics::pro_cl_flag_names(15), "slew_integration|start_without_p|stick|dir_glitch");
  EXPECT_EQ(RoverRobotics::pro_cl_flag_names(0), "");
}

TEST(ProFw20009, ConfiguredTargetsGet012eThen0130Values) {
  FakeBoard board;
  auto pro = make_pro(board);
  pro->set_fw_param_targets(yaml_targets());
  set_yaml_layout_values_20009(*pro);
  const auto t30 = pro->fw_param_configured_targets(0x0130, RoverRobotics::PRO_FW_PROFILE_CONFIGURED);
  const auto t2e = pro->fw_param_configured_targets(0x012E, RoverRobotics::PRO_FW_PROFILE_CONFIGURED);
  EXPECT_EQ(t30[0], 250);   // KP from fw_layout_012e
  EXPECT_EQ(t30[8], 0);     // MEAS_ALPHA from fw_layout_012e
  EXPECT_EQ(t30[15], 400);  // TACH_FAULT_U from fw_layout_0130
  EXPECT_EQ(t2e[15], 150);  // a 20008-cl board keeps 150
  EXPECT_EQ(t30[45], 15);   // CL_FLAGS from fw_layout_0130
  EXPECT_EQ(t2e[45], 3);    // a 20008-cl board keeps 3 (bits 2/3 do not exist there)
  EXPECT_EQ(t2e[0], 250);
  // fw_profile 20007 on a 20009 board: every new feature off (CL_FLAGS 0)
  const auto p7 = pro->fw_param_configured_targets(0x0130, RoverRobotics::PRO_FW_PROFILE_20007);
  EXPECT_EQ(p7[45], 0);
  EXPECT_EQ(p7[0], 150);
}

TEST(ProFw20009, BoardSyncsNewValuesAndReadsTheTelemetry) {
  FakeBoard board;
  board.set_firmware(firmware_20009());
  // CL_FLAGS 3 in RAM (saved that way after the migration), not the 20009
  // default 15: fw_layout_0130 cl_flags 15 has to be written
  board.set_param(45, 3);
  auto pro = make_pro(board);
  auto t = yaml_targets();
  t[46] = 300;   // FLIP_RAMP
  pro->set_fw_param_targets(t);
  set_yaml_layout_values_20009(*pro);
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  auto b = pro->board_info();
  EXPECT_EQ(b.layout, 0x0130);
  EXPECT_EQ(b.param_count, 48);
  EXPECT_TRUE(b.layout_error.empty()) << b.layout_error;
  EXPECT_TRUE(b.fw9.present);
  EXPECT_EQ(board.param(15), 400);
  EXPECT_EQ(board.param(45), 15);
  EXPECT_EQ(board.param(46), 300);
  EXPECT_EQ(board.param(47), 80);  // protection: left to the board
  EXPECT_EQ(b.value[45], 15);
  // the 20009 registers are polled, the boot record read once
  board.set_reg9(249, 0x0305);  // L: 5 DIRO changes, 3 glitches
  board.set_reg9(253, 0x0102);  // kicks: 2 L, 1 R
  board.set_reg9(141, (1 << 11) | 410);
  ASSERT_TRUE(wait_board(*pro, [](const ProBoardInfo &i) {
    return i.fw9.fan_boot == 0x210F && i.fw9.power_bus >= 0 && i.fw9.name_a[4] >= 0 &&
           i.fw9.dir[0] == 0x0305 && i.fw9.kicks == 0x0102 && i.fw9.bil >= 0 &&
           i.fw9.loop_samples == 100;
  })) << "20009 registers not read";
  b = pro->board_info();
  EXPECT_EQ(b.fw9.power_bus & 0x0F, 5);
  EXPECT_EQ(RoverRobotics::ProFw20009::name_text(b.fw9.name_a), "BT-70791C");
  EXPECT_EQ(b.fw9.ff_scale & 0xFFF, 1000);
  // the DIRO counter wraps at 8 bits: 0x05 -> 0x02 is 253 more changes
  board.set_reg9(249, 0x0402);
  ASSERT_TRUE(wait_board(*pro, [](const ProBoardInfo &i) { return i.fw9.dir[0] == 0x0402; }));
  b = pro->board_info();
  EXPECT_EQ(b.fw9.dir_changes[0], 253u);
  EXPECT_EQ(b.fw9.dir_glitches[0], 1u);
  EXPECT_GE(board.requests(109), 1);
  EXPECT_GE(board.requests(255), 1);
  EXPECT_GE(board.requests(157), 1);
  // regs 131 (low-voltage derate) and 159 (fan tach)
  ASSERT_TRUE(wait_board(*pro, [](const ProBoardInfo &i) { return i.fw9.lowv == 1000 && i.fw9.fan_tach == 0x1314; }))
      << "regs 131/159 not read";
  EXPECT_EQ(pro->board_info().fw9.fan_reg1c, -1) << "reg 157 hi byte 0: 0x1C not reported";
  // reg 157 hi byte = MAX6615 reg 0x1C D0..D5 (bit 14 = read OK); lo byte stays the sample count
  board.set_reg9(157, 0x4000 | (0x2A << 8) | 99);
  ASSERT_TRUE(wait_board(*pro, [](const ProBoardInfo &i) { return i.fw9.fan_reg1c == 0x2A; }))
      << "reg 157 hi byte not parsed";
  EXPECT_EQ(pro->board_info().fw9.loop_samples, 99);
}

TEST(ProFw20009, BatteryVoltageScale) {
  // nominal: 430k/100k divider into a 3.3 V 10-bit ADC, 17.08 mV per count
  EXPECT_NEAR(RoverRobotics::pro_vcell_volts(959), 16.38, 0.01);
  EXPECT_NEAR(RoverRobotics::pro_vcell_volts(773), 13.20, 0.01);
  EXPECT_NEAR(RoverRobotics::pro_vcell_volts(1024), 17.49, 0.01);
  // calibrated per section (meter at the battery terminals): A 17.24, B 17.19 mV
  RoverRobotics::ProBatteryCalibration cal;
  EXPECT_TRUE(cal.validate().empty());
  EXPECT_NEAR(cal.volts(0, 959), 16.53, 0.01);
  EXPECT_NEAR(cal.volts(1, 959), 16.49, 0.01);
  EXPECT_NEAR(cal.volts(0, 773), 13.33, 0.01);
  EXPECT_NEAR(cal.volts(0, 1024), 17.65, 0.01);
  EXPECT_NEAR(RoverRobotics::pro_vcell_volts(944, 0.01724), cal.volts(0, 944), 1e-9);
  EXPECT_TRUE(std::isnan(cal.volts(0, -1)));  // never read
  EXPECT_TRUE(std::isnan(cal.volts(2, 900)));
}

TEST(ProFw20009, BatteryScaleParameterRangeCheck) {
  RoverRobotics::ProBatteryCalibration cal;
  cal.volts_per_count[0] = 0.0160;  // both ends are accepted
  cal.volts_per_count[1] = 0.0185;
  EXPECT_TRUE(cal.validate().empty());
  EXPECT_EQ(cal.volts_per_count[0], 0.0160);
  EXPECT_EQ(cal.volts_per_count[1], 0.0185);
  // 17.24 entered in mV, a negative and a non-finite value: back to the defaults
  for (double bad : {17.24, 0.0159, 0.0186, -0.01724, 0.0, std::nan("")}) {
    cal.volts_per_count[0] = bad;
    cal.volts_per_count[1] = 0.01700;
    const auto lines = cal.validate();
    ASSERT_EQ(lines.size(), 1u) << bad;
    EXPECT_NE(lines[0].find("battery_volts_per_count_a"), std::string::npos) << lines[0];
    EXPECT_EQ(cal.volts_per_count[0], RoverRobotics::PRO_BATTERY_V_PER_COUNT_A_DEFAULT);
    EXPECT_EQ(cal.volts_per_count[1], 0.01700);  // in range: kept
  }
  cal.volts_per_count[0] = 0.02;
  cal.volts_per_count[1] = 0.015;
  EXPECT_EQ(cal.validate().size(), 2u);
  EXPECT_EQ(cal.volts_per_count[0], 0.01724);
  EXPECT_EQ(cal.volts_per_count[1], 0.01719);
}

TEST(ProFw20009, PowerSupplyStatusFromTheDock) {
  using RoverRobotics::pro_power_supply_status;
  // reg 38 = 0xDADA: on the dock
  EXPECT_EQ(pro_power_supply_status(0xDADA, 55.0), RoverRobotics::PRO_SUPPLY_CHARGING);
  EXPECT_EQ(pro_power_supply_status(0xDADA, 99.9), RoverRobotics::PRO_SUPPLY_CHARGING);
  EXPECT_EQ(pro_power_supply_status(0xDADA, 100.0), RoverRobotics::PRO_SUPPLY_FULL);
  EXPECT_EQ(pro_power_supply_status(0xDADA, std::nan("")), RoverRobotics::PRO_SUPPLY_CHARGING);
  // off the dock: running from the packs, also at 100 %
  EXPECT_EQ(pro_power_supply_status(0, 55.0), RoverRobotics::PRO_SUPPLY_DISCHARGING);
  EXPECT_EQ(pro_power_supply_status(0, 100.0), RoverRobotics::PRO_SUPPLY_DISCHARGING);
  EXPECT_EQ(pro_power_supply_status(0xDADB, 55.0), RoverRobotics::PRO_SUPPLY_DISCHARGING);
  // what the robot reads off the dock (no charger device answers)
  EXPECT_EQ(pro_power_supply_status(0xFFFF, 55.0), RoverRobotics::PRO_SUPPLY_DISCHARGING);
  EXPECT_EQ(pro_power_supply_status(0xFFFF, 100.0), RoverRobotics::PRO_SUPPLY_DISCHARGING);
  // no fresh reading
  EXPECT_EQ(pro_power_supply_status(-1, 55.0), RoverRobotics::PRO_SUPPLY_UNKNOWN);
}

TEST(ProFw20009, DockStateAndSectionVoltagesArePolled) {
  FakeBoard board;
  board.set_firmware(firmware_20003());
  auto pro = make_pro(board);
  ASSERT_TRUE(wait_resolved(*pro, 1000ms));
  auto read = [&](auto pred) {
    const auto end = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < end) {
      drive(*pro, 0.0, 0.0, 0.0, 100ms);
      if (pred(pro->status_request())) return true;
    }
    return false;
  };
  // off the dock (reg 38 = 0)
  ASSERT_TRUE(read([](const RoverRobotics::robotData &d) {
    return d.pro_charger_fresh && d.pro_battery_counts[1] >= 0;
  }));
  auto st = pro->status_request();
  EXPECT_EQ(st.pro_charger_state, 0);
  EXPECT_EQ(st.pro_battery_counts[0], 900);
  EXPECT_EQ(st.pro_battery_counts[1], 905);
  EXPECT_GE(st.pro_battery_age_ms[0], 0);
  EXPECT_GE(st.pro_battery_age_ms[1], 0);
  EXPECT_EQ(RoverRobotics::pro_power_supply_status(st.pro_charger_state, 80.0),
            RoverRobotics::PRO_SUPPLY_DISCHARGING);
  // on the dock
  board.set_override(38, 0xDADA);
  ASSERT_TRUE(read([](const RoverRobotics::robotData &d) { return d.pro_charger_state == 0xDADA; }))
      << "reg 38 not polled";
  st = pro->status_request();
  EXPECT_TRUE(st.pro_charger_fresh);
  EXPECT_EQ(RoverRobotics::pro_power_supply_status(st.pro_charger_state, 80.0),
            RoverRobotics::PRO_SUPPLY_CHARGING);
  // lifted off again: no charger device, the robot reads 0xFFFF
  board.set_override(38, 0xFFFF);
  ASSERT_TRUE(read([](const RoverRobotics::robotData &d) { return d.pro_charger_state == 0xFFFF; }));
  EXPECT_EQ(RoverRobotics::pro_power_supply_status(pro->status_request().pro_charger_state, 80.0),
            RoverRobotics::PRO_SUPPLY_DISCHARGING);
  // link lost: the last reading is no longer fresh
  board.set_mode(FakeBoard::SILENT);
  std::this_thread::sleep_for(400ms);
  EXPECT_FALSE(pro->status_request().pro_charger_fresh);
}

TEST(ProFw20009, BatteryStateUnknownWhenStaleBootingOrZero) {
  using namespace RoverRobotics;
  ProBatteryCalibration cal;
  robotData d;
  d.pro_battery_counts[0] = 900;
  d.pro_battery_fresh[0] = true;
  EXPECT_NEAR(pro_battery_volts(d, cal, true, false), 900 * 0.01724, 1e-9);
  EXPECT_TRUE(std::isnan(pro_battery_volts(d, cal, false, false))) << "unknown build";
  EXPECT_TRUE(std::isnan(pro_battery_volts(d, cal, true, true))) << "board booting";
  d.pro_battery_fresh[0] = false;
  EXPECT_TRUE(std::isnan(pro_battery_volts(d, cal, true, false))) << "stale";
  d.pro_battery_fresh[0] = true;
  d.pro_battery_counts[0] = 0;
  EXPECT_TRUE(std::isnan(pro_battery_volts(d, cal, true, false))) << "before the first sample";
  d.pro_battery_counts[0] = -1;
  EXPECT_TRUE(std::isnan(pro_battery_volts(d, cal, true, false))) << "never read";

  d.pro_charger_fresh = true;
  d.pro_charger_state = 0xFFFF;
  EXPECT_EQ(pro_battery_supply_status(d, false, 80.0), PRO_SUPPLY_DISCHARGING);
  d.pro_charger_state = 0xDADA;
  EXPECT_EQ(pro_battery_supply_status(d, false, 80.0), PRO_SUPPLY_CHARGING);
  EXPECT_EQ(pro_battery_supply_status(d, false, 100.0), PRO_SUPPLY_FULL);
  EXPECT_EQ(pro_battery_supply_status(d, true, 80.0), PRO_SUPPLY_UNKNOWN) << "board booting";
  d.pro_charger_state = 0;
  EXPECT_EQ(pro_battery_supply_status(d, false, 80.0), PRO_SUPPLY_UNKNOWN)
      << "the charger not read yet is not off the dock";
  d.pro_charger_state = 0xFFFF;
  d.pro_charger_fresh = false;
  EXPECT_EQ(pro_battery_supply_status(d, false, 80.0), PRO_SUPPLY_UNKNOWN) << "stale";

  ProBoardInfo b;
  EXPECT_FALSE(pro_board_booting(b)) << "no reg 100 on this build";
  b.applicable = true;
  for (auto ph : {ProBoardInfo::PHASE_CAPS, ProBoardInfo::PHASE_BOOT}) {
    b.phase = ph;
    EXPECT_TRUE(pro_board_booting(b)) << ph;
  }
  for (auto ph : {ProBoardInfo::PHASE_BOUNDS, ProBoardInfo::PHASE_VALUES, ProBoardInfo::PHASE_SYNC,
                  ProBoardInfo::PHASE_MODE, ProBoardInfo::PHASE_READY, ProBoardInfo::PHASE_JOB}) {
    b.phase = ph;
    EXPECT_FALSE(pro_board_booting(b)) << ph;
  }
}

TEST(ProFw20009, BatteryStateUnknownThroughABoardRestart) {
  using namespace RoverRobotics;
  FakeBoard board;
  board.set_firmware(firmware_20009());
  board.set_override(38, 0xFFFF);  // off the dock
  auto pro = make_pro(board);
  pro->set_fw_param_targets(default_targets());
  ASSERT_TRUE(wait_board_ready(*pro, 12000ms));
  const ProBatteryCalibration cal;
  auto volts = [&] {
    return pro_battery_volts(pro->status_request(), cal, true,
                             pro_board_booting(pro->board_info()));
  };
  auto supply = [&] {
    return pro_battery_supply_status(pro->status_request(),
                                     pro_board_booting(pro->board_info()), 80.0);
  };
  bool known = false;
  for (int k = 0; k < 60 && !known; k++) {
    drive(*pro, 0.0, 0.0, 0.0, 100ms);
    known = !std::isnan(volts()) && supply() == PRO_SUPPLY_DISCHARGING;
  }
  ASSERT_TRUE(known);
  EXPECT_NEAR(volts(), 900 * 0.01724, 1e-6);
  // a board restart with replies continuing: the board boots for 1.5 s
  const auto n = pro->board_info().ready_count;
  board.reset_board(1500);
  bool seen_booting = false;
  const auto t0 = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - t0 < 1200ms) {
    drive(*pro, 0.0, 0.0, 0.0, 20ms);
    if (!pro_board_booting(pro->board_info())) continue;
    seen_booting = true;
    EXPECT_TRUE(std::isnan(volts())) << "a voltage published while the board boots";
    EXPECT_EQ(supply(), PRO_SUPPLY_UNKNOWN);
  }
  EXPECT_TRUE(seen_booting);
  bool again = false;
  for (int k = 0; k < 120 && !again; k++) {
    drive(*pro, 0.0, 0.0, 0.0, 100ms);
    again = wait_board_ready(*pro, 1ms, n);
  }
  ASSERT_TRUE(again);
  known = false;
  for (int k = 0; k < 60 && !known; k++) {
    drive(*pro, 0.0, 0.0, 0.0, 100ms);
    known = !std::isnan(volts()) && supply() == PRO_SUPPLY_DISCHARGING;
  }
  EXPECT_TRUE(known) << "back after the restart";
  // reg 24 answering 0 (the firmware before its first sample): not 0 V
  board.set_override(24, 0);
  bool zero = false;
  for (int k = 0; k < 60 && !zero; k++) {
    drive(*pro, 0.0, 0.0, 0.0, 100ms);
    zero = pro->status_request().pro_battery_counts[0] == 0;
  }
  ASSERT_TRUE(zero);
  EXPECT_TRUE(std::isnan(volts()));
  // link lost: neither reading is fresh any more
  board.set_override(24, 900);
  board.set_mode(FakeBoard::SILENT);
  std::this_thread::sleep_for(400ms);
  EXPECT_TRUE(std::isnan(volts()));
  EXPECT_EQ(supply(), PRO_SUPPLY_UNKNOWN);
}

TEST(ProFw20009, A20008BoardGetsNoNewRegistersAndKeepsItsLimits) {
  FakeBoard board;
  board.set_firmware(firmware_20008());
  auto pro = make_pro(board);
  auto t = yaml_targets();
  t[46] = 300;  // not an id of 0x012E: never written
  pro->set_fw_param_targets(t);
  set_yaml_layout_values_20009(*pro);
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  drive(*pro, 0.0, 0.0, 0.0, 1500ms);
  const auto b = pro->board_info();
  EXPECT_FALSE(b.fw9.present);
  EXPECT_EQ(b.param_count, 46);
  EXPECT_EQ(board.param(15), 150);  // fw_layout_0130 does not apply
  EXPECT_EQ(board.param(45), 3);    // nor its CL_FLAGS 15 (above the 20008 max)
  EXPECT_TRUE(b.layout_error.empty()) << b.layout_error;
  EXPECT_TRUE(b.sync_error.empty()) << b.sync_error;
  for (uint8_t reg : {101, 109, 131, 141, 157, 159, 249, 255}) EXPECT_EQ(board.requests(reg), 0) << int(reg);
  EXPECT_EQ(written_ids(board.frames()).count(46), 0u);
}

// ---- control_mode auto: firmware_closed_loop on FW 20009 (0x0130), open_loop
// on 20008 and older; an explicit mode wins ----

namespace {

std::unique_ptr<ProProtocolObject> auto_board(FakeBoard &board, const FakeFirmware &fw) {
  board.set_firmware(fw);
  auto pro = make_pro(board);
  pro->set_fw_param_targets(yaml_targets());
  set_yaml_layout_values_20009(*pro);
  const ProFwResult r = pro->set_control_mode_auto();
  EXPECT_TRUE(r.ok) << r.message;
  return pro;
}

}  // namespace

TEST(ProAutoControlMode, ResolvesByLayout) {
  std::string why;
  EXPECT_EQ(RoverRobotics::pro_auto_control_mode(0x0130, 0x3FFF, why),
            RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  EXPECT_NE(why.find("FW 20009"), std::string::npos) << why;
  for (long layout : {0x012EL, 0x0120L, 0x0117L, 0x1234L, -1L, 0x8000L}) {
    EXPECT_EQ(RoverRobotics::pro_auto_control_mode(layout, 0x3FFF, why),
              RoverRobotics::PRO_OPEN_LOOP) << layout;
    EXPECT_NE(why.find("open_loop"), std::string::npos) << why;
  }
  // 0x0130 without the closed-loop bits in reg 100 (or reg 100 missing): open loop
  EXPECT_EQ(RoverRobotics::pro_auto_control_mode(0x0130, 0x3FFF & ~0x6L, why),
            RoverRobotics::PRO_OPEN_LOOP);
  EXPECT_EQ(RoverRobotics::pro_auto_control_mode(0x0130, 0x8000, why),
            RoverRobotics::PRO_OPEN_LOOP);
  EXPECT_EQ(RoverRobotics::pro_auto_control_mode(0x0130, -1, why),
            RoverRobotics::PRO_OPEN_LOOP);
}

TEST(ProAutoControlMode, A20008BoardStaysOpenLoop) {
  FakeBoard board;
  auto pro = auto_board(board, firmware_20008());
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  drive(*pro, 0.0, 0.0, 0.0, 300ms);
  const auto b = pro->board_info();
  EXPECT_EQ(b.layout, 0x012E);
  EXPECT_EQ(b.mode_requested, RoverRobotics::PRO_OPEN_LOOP);
  EXPECT_EQ(b.mode_active, RoverRobotics::PRO_OPEN_LOOP);
  EXPECT_TRUE(b.mode_error.empty()) << b.mode_error;
  EXPECT_EQ(board.drive_mode(), 0);
  EXPECT_EQ(count_cmd(board.frames(), 240, 1), 0);
  EXPECT_TRUE(pro->control_mode_auto());
  EXPECT_NE(b.mode_source.find("auto: FW 20008"), std::string::npos) << b.mode_source;
  EXPECT_NE(b.mode_source.find("open_loop"), std::string::npos) << b.mode_source;
  EXPECT_EQ(board.param(45), 3);
  // open-loop bytes: 0.5 m/s = 25 steps
  drive(*pro, 0.5, 0.0, 0.0, 300ms);
  EXPECT_EQ(board.frames().back().l, 150);
}

TEST(ProAutoControlMode, A20009BoardEntersFirmwareClosedLoopBeforeReady) {
  FakeBoard board;
  auto pro = auto_board(board, firmware_20009());
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  auto b = pro->board_info();
  EXPECT_EQ(b.layout, 0x0130);
  EXPECT_EQ(b.mode_requested, RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  EXPECT_EQ(b.mode_active, RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  EXPECT_TRUE(b.closed_loop_confirmed);
  EXPECT_EQ(board.drive_mode(), 2);
  EXPECT_EQ(b.ready_count, 1u);  // one gate opening: the mode was set before it
  EXPECT_TRUE(b.mode_error.empty()) << b.mode_error;
  EXPECT_TRUE(pro->control_mode_auto());
  EXPECT_NE(b.mode_source.find("auto: FW 20009"), std::string::npos) << b.mode_source;
  EXPECT_NE(b.mode_source.find("firmware_closed_loop"), std::string::npos) << b.mode_source;
  EXPECT_EQ(board.param(45), 15);
  // nothing but neutral motor bytes up to the armed entry (3x 240/1)
  const auto f = board.frames();
  EXPECT_EQ(count_cmd(f, 240, 1), 3);
  EXPECT_TRUE(armed_runs_of_three(f, 240));
  size_t entry = 0;
  for (size_t i = 0; i < f.size(); i++) {
    if (f[i].cmd == 240) entry = i;
  }
  for (size_t i = 0; i <= entry && i < f.size(); i++) EXPECT_TRUE(f[i].neutral()) << i;
}

TEST(ProAutoControlMode, ExplicitModeWinsOnA20009Board) {
  FakeBoard board;
  board.set_firmware(firmware_20009());
  auto pro = make_pro(board);
  pro->set_fw_param_targets(yaml_targets());
  set_yaml_layout_values_20009(*pro);
  ASSERT_TRUE(pro->set_control_mode(RoverRobotics::PRO_OPEN_LOOP).ok);
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  drive(*pro, 0.0, 0.0, 0.0, 300ms);
  const auto b = pro->board_info();
  EXPECT_EQ(b.mode_active, RoverRobotics::PRO_OPEN_LOOP);
  EXPECT_EQ(board.drive_mode(), 0);
  EXPECT_EQ(count_cmd(board.frames(), 240, 1), 0);
  EXPECT_FALSE(pro->control_mode_auto());
  EXPECT_EQ(b.mode_source, "control_mode open_loop (configured)");
}

TEST(ProAutoControlMode, RunTimeSwitchOnlyWhileStoppedAndExplicitTurnsItOff) {
  FakeBoard board;
  board.set_firmware(firmware_20009());
  auto pro = make_pro(board);
  pro->set_fw_param_targets(yaml_targets());
  set_yaml_layout_values_20009(*pro);
  ASSERT_TRUE(pro->set_control_mode(RoverRobotics::PRO_OPEN_LOOP).ok);
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  // moving: refused, nothing sent, auto stays off
  std::atomic<bool> done{false};
  std::thread cmd([&] { while (!done) drive(*pro, 0.5, 0.0, 0.0, 50ms); });
  std::this_thread::sleep_for(400ms);
  board.clear();
  const ProFwResult moving = pro->set_control_mode_auto();
  done = true;
  cmd.join();
  EXPECT_FALSE(moving.ok);
  EXPECT_NE(moving.message.find("only while the robot is stopped"), std::string::npos)
      << moving.message;
  EXPECT_EQ(count_cmd(board.frames(), 240), 0);
  EXPECT_FALSE(pro->control_mode_auto());
  // stopped: the same mode step as an explicit change (armed 3x 240/1, reg 110)
  stop(*pro);
  const unsigned long n = pro->board_info().ready_count;
  const ProFwResult r = pro->set_control_mode_auto();
  EXPECT_TRUE(r.ok) << r.message;
  EXPECT_TRUE(pro->control_mode_auto());
  EXPECT_EQ(board.drive_mode(), 2);
  EXPECT_EQ(pro->board_info().mode_active, RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  EXPECT_GT(pro->board_info().ready_count, n);  // the gate closed for the step
  // an explicit mode afterwards turns auto off
  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(pro->set_control_mode(RoverRobotics::PRO_OPEN_LOOP).ok);
  EXPECT_FALSE(pro->control_mode_auto());
  EXPECT_EQ(board.drive_mode(), 0);
  EXPECT_EQ(pro->board_info().mode_source, "control_mode open_loop (configured)");
}

namespace {

// the driver started again against a board that keeps its state (no power-up)
std::unique_ptr<ProProtocolObject> auto_restart(FakeBoard &board) {
  auto pro = make_pro(board);
  pro->set_fw_param_targets(yaml_targets());
  set_yaml_layout_values_20009(*pro);
  const ProFwResult r = pro->set_control_mode_auto();
  EXPECT_TRUE(r.ok) << r.message;
  return pro;
}

// the driver dies without its exit sequence: the board misses the 3x 240/0
// (and stops the motors on its comms watchdog), so it stays in its drive mode
void driver_killed(FakeBoard &board, std::unique_ptr<ProProtocolObject> &pro) {
  board.set_mode(FakeBoard::SILENT);
  pro.reset();
  board.resume();
  board.clear();
}

void expect_neutral_until_last_240(const std::vector<FakeBoard::HostFrame> &f) {
  size_t last = 0;
  for (size_t i = 0; i < f.size(); i++) {
    if (f[i].cmd == 240) last = i;
  }
  for (size_t i = 0; i <= last && i < f.size(); i++) EXPECT_TRUE(f[i].neutral()) << i;
}

}  // namespace

TEST(ProAutoControlMode, RestartAfterADriverCrashKeepsTheClosedLoopOn20009) {
  FakeBoard board;
  auto pro = auto_board(board, firmware_20009());
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  ASSERT_EQ(board.drive_mode(), 2);
  driver_killed(board, pro);
  ASSERT_EQ(board.drive_mode(), 2);
  // auto starts as open_loop until the layout is read; it must not leave the
  // closed loop on the way (no 240/0) and must not re-arm it either
  pro = auto_restart(board);
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  const auto b = pro->board_info();
  EXPECT_EQ(b.mode_active, RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  EXPECT_TRUE(b.closed_loop_confirmed);
  EXPECT_EQ(b.ready_count, 1u);
  EXPECT_EQ(board.drive_mode(), 2);
  EXPECT_EQ(count_cmd(board.frames(), 240), 0);
  for (const auto &h : board.frames()) EXPECT_TRUE(h.neutral());
}

TEST(ProAutoControlMode, RestartLeavesAClosedLoopLeftOnA20008Board) {
  FakeBoard board;
  board.set_firmware(firmware_20008());
  auto pro = make_pro(board);
  pro->set_fw_param_targets(yaml_targets());
  set_yaml_layout_values_20009(*pro);
  ASSERT_TRUE(pro->set_control_mode(RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP).ok);
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  ASSERT_EQ(board.drive_mode(), 2);
  driver_killed(board, pro);
  ASSERT_EQ(board.drive_mode(), 2);
  // the shipped auto on 20008: open loop, so the board is taken out (3x 240/0)
  // before anything moves
  pro = auto_restart(board);
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  const auto b = pro->board_info();
  EXPECT_EQ(b.mode_active, RoverRobotics::PRO_OPEN_LOOP);
  EXPECT_FALSE(b.closed_loop_confirmed);
  EXPECT_EQ(board.drive_mode(), 0);
  const auto f = board.frames();
  EXPECT_EQ(count_cmd(f, 240, 0), 3);
  EXPECT_EQ(count_cmd(f, 240, 1), 0);
  EXPECT_TRUE(armed_runs_of_three(f, 240));
  expect_neutral_until_last_240(f);
}

TEST(ProAutoControlMode, BoardResetAndLinkLossKeepTheResolvedMode) {
  FakeBoard board;
  auto pro = auto_board(board, firmware_20009());
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  // a board reset (open loop again): re-entered with 3 frames, neutral first
  auto n = pro->board_info().ready_count;
  board.reset_board(1500);
  // frames sent before the reset was noticed are the old command; from the
  // gate closing on, everything up to the re-entry has to be neutral
  const auto t0 = std::chrono::steady_clock::now();
  while (pro->board_info().ready && std::chrono::steady_clock::now() - t0 < 1500ms) {
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_FALSE(pro->board_info().ready);
  board.clear();
  std::atomic<bool> done{false};
  std::thread cmd([&] { while (!done) drive(*pro, 0.5, 0.0, 0.0, 50ms); });
  bool ready = wait_board_ready(*pro, 8000ms, n);
  done = true;
  cmd.join();
  ASSERT_TRUE(ready);
  auto f = board.frames();
  EXPECT_EQ(count_cmd(f, 240, 1), 3);
  EXPECT_EQ(count_cmd(f, 240, 0), 0);
  expect_neutral_until_last_240(f);
  EXPECT_EQ(board.drive_mode(), 2);
  EXPECT_TRUE(pro->control_mode_auto());
  EXPECT_NE(pro->board_info().mode_source.find("auto: FW 20009"), std::string::npos);
  // a link loss while driving: the board stayed in closed loop, nothing re-armed
  n = pro->board_info().ready_count;
  board.set_mode(FakeBoard::SILENT);
  drive(*pro, 0.5, 0.0, 0.0, 400ms);
  ASSERT_FALSE(pro->is_connected());
  board.clear();
  board.resume();
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms, n));
  EXPECT_EQ(count_cmd(board.frames(), 240), 0);
  EXPECT_EQ(pro->board_info().mode_active, RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  // an explicit open_loop set at run time survives the next board reset
  stop(*pro);
  ASSERT_TRUE(pro->set_control_mode(RoverRobotics::PRO_OPEN_LOOP).ok);
  ASSERT_EQ(board.drive_mode(), 0);
  n = pro->board_info().ready_count;
  board.clear();
  board.reset_board(1500);
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms, n));
  EXPECT_EQ(count_cmd(board.frames(), 240), 0);
  EXPECT_EQ(board.drive_mode(), 0);
  EXPECT_EQ(pro->board_info().mode_active, RoverRobotics::PRO_OPEN_LOOP);
  EXPECT_FALSE(pro->control_mode_auto());
}

TEST(ProAutoControlMode, A20009BoardWithoutTheClosedLoopBitsStaysOpenLoop) {
  FakeBoard board;
  auto fw = firmware_20009();
  fw.caps2 &= static_cast<uint16_t>(~ProBoardInfo::CAP2_CLOSED_LOOP_V2);
  auto pro = auto_board(board, fw);
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  drive(*pro, 0.0, 0.0, 0.0, 300ms);
  const auto b = pro->board_info();
  EXPECT_EQ(b.layout, 0x0130);
  EXPECT_EQ(b.mode_requested, RoverRobotics::PRO_OPEN_LOOP);
  EXPECT_EQ(b.mode_active, RoverRobotics::PRO_OPEN_LOOP);
  EXPECT_TRUE(b.mode_error.empty()) << b.mode_error;
  EXPECT_NE(b.mode_source.find("lacks the closed-loop bits"), std::string::npos) << b.mode_source;
  EXPECT_EQ(count_cmd(board.frames(), 240, 1), 0);
  EXPECT_EQ(board.drive_mode(), 0);
}

// the driver's resume gate samples the board gate every 50 ms, but a mode step
// or a parameter write runs inside one ROS callback: the closure count is what
// shows it
TEST(ProAutoControlMode, GateClosuresCountJobsModeStepsAndRestarts) {
  FakeBoard board;
  board.set_firmware(firmware_20009());
  auto pro = make_pro(board);
  pro->set_fw_param_targets(yaml_targets());
  set_yaml_layout_values_20009(*pro);
  ASSERT_TRUE(pro->set_control_mode(RoverRobotics::PRO_OPEN_LOOP).ok);
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  EXPECT_EQ(pro->motion_gate_closures(), 0u);  // the first opening is not a closure
  drive(*pro, 0.5, 0.0, 0.0, 300ms);
  stop(*pro);
  EXPECT_EQ(pro->motion_gate_closures(), 0u);  // driving closes nothing
  // run-time auto on 20009: the mode step into the firmware closed loop
  ASSERT_TRUE(pro->set_control_mode_auto().ok);
  ASSERT_EQ(board.drive_mode(), 2);
  EXPECT_EQ(pro->motion_gate_closures(), 1u);
  EXPECT_EQ(pro->board_info().gate_closures, 1u);
  // a parameter write
  std::this_thread::sleep_for(300ms);
  ASSERT_TRUE(pro->fw_param_set(0, 260).ok);
  EXPECT_EQ(pro->motion_gate_closures(), 2u);
  // the same mode again: nothing to do, the gate stays open
  ASSERT_TRUE(pro->set_control_mode_auto().ok);
  EXPECT_EQ(pro->motion_gate_closures(), 2u);
  // a board restart
  const auto n = pro->board_info().ready_count;
  board.reset_board(1500);
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms, n));
  EXPECT_GE(pro->motion_gate_closures(), 3u);
}

TEST(ProFw20009, CounterHelpers) {
  unsigned long total = 0;
  RoverRobotics::ProFw20009::unwrap(250, 3, 8, total);
  EXPECT_EQ(total, 9u);
  RoverRobotics::ProFw20009::unwrap(3, 3, 8, total);
  EXPECT_EQ(total, 9u);
  RoverRobotics::ProFw20009::unwrap(120, 2, 7, total);
  EXPECT_EQ(total, 19u);
  EXPECT_STREQ(RoverRobotics::ProFw20009::power_bus_path_name(5), "BT-70791C");
  EXPECT_STREQ(RoverRobotics::ProFw20009::power_bus_path_name(7), "unknown battery (hybrid soft start)");
  const long none[5] = {-1, -1, -1, -1, -1};
  EXPECT_EQ(RoverRobotics::ProFw20009::name_text(none), "");
  EXPECT_EQ(RoverRobotics::ProFw20009::fan_boot_names(0x0013), "ran|chip|FAILED");
  EXPECT_EQ(RoverRobotics::ProFw20009::fan_boot_names(0x008F), "ran|chip|burst|profile|spin_seen");
  // bit 11 = late burst; retries are bits 8..10 (0x0700) and are not named
  EXPECT_EQ(RoverRobotics::ProFw20009::fan_boot_names(0x084F), "ran|chip|burst|profile|duty_seen|late_burst");
  EXPECT_EQ(RoverRobotics::ProFw20009::fan_boot_names(0x074F), "ran|chip|burst|profile|duty_seen");
}

TEST(ProFw20007, SetpointDitherAveragesBetweenWholeBytes) {
  FakeBoard board;
  board.set_firmware(firmware_20007());
  auto pro = make_pro(board);
  pro->set_fw_param_targets(without_protection(targets_20007()));
  pro->set_control_mode(RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  auto tail = [&](size_t n) {
    auto f = board.frames();
    std::vector<int> l, r;
    for (size_t i = f.size() > n ? f.size() - n : 0; i < f.size(); ++i) {
      l.push_back(f[i].l);
      r.push_back(f[i].r);
    }
    return std::make_pair(l, r);
  };
  // off (default): 0.03 m/s = 1.5 bytes is rounded, every frame the same byte
  drive(*pro, 0.03, 0.0, 0.0, 800ms);
  auto [l0, r0] = tail(20);
  for (int b : l0) EXPECT_EQ(b, 127);
  // on: the bytes alternate 126/127 and average 126.5 = 0.030 m/s
  pro->set_setpoint_dither(true);
  drive(*pro, 0.03, 0.0, 0.0, 800ms);
  auto [l1, r1] = tail(40);
  double sum = 0;
  for (int b : l1) {
    EXPECT_TRUE(b == 126 || b == 127) << b;
    sum += b;
  }
  EXPECT_NEAR(sum / l1.size(), 126.5, 0.1);
  // reverse: same on the other side of neutral, no carry from forward
  drive(*pro, -0.03, 0.0, 0.0, 800ms);
  auto [l2, r2] = tail(40);
  sum = 0;
  for (int b : l2) {
    EXPECT_TRUE(b == 123 || b == 124) << b;
    sum += b;
  }
  EXPECT_NEAR(sum / l2.size(), 123.5, 0.1);
  // stop: neutral, never a leftover step
  drive(*pro, 0.0, 0.0, 0.0, 600ms);
  auto [l3, r3] = tail(10);
  for (int b : l3) EXPECT_EQ(b, 125);
  // whole-byte speeds are unchanged by the dither
  drive(*pro, 0.06, 0.0, 0.0, 800ms);
  auto [l4, r4] = tail(20);
  for (int b : l4) EXPECT_EQ(b, 128);
}

// ---- dropped serial frames: counted in CommSerial, exposed by the protocol,
// reported in rover_pro: link ----

namespace {

using RoverRobotics::SerialWriteResult;
using RoverRobotics::serial_write_all;

long elapsed_ms(std::chrono::steady_clock::time_point t0) {
  return static_cast<long>(std::chrono::duration_cast<std::chrono::milliseconds>(
                               std::chrono::steady_clock::now() - t0)
                               .count());
}

}  // namespace

TEST(SerialWrite, FullPipeTimesOutAndAFailedWriteIsAnError) {
  struct sigaction ign {}, old {};
  ign.sa_handler = SIG_IGN;
  ASSERT_EQ(sigaction(SIGPIPE, &ign, &old), 0);  // EPIPE instead of a signal
  int p[2];
  ASSERT_EQ(pipe2(p, O_NONBLOCK | O_CLOEXEC), 0);
  const std::vector<uint8_t> frame(7, 0x55);
  EXPECT_EQ(serial_write_all(p[1], frame.data(), frame.size(), 20), SerialWriteResult::OK);
  // fill the pipe: nobody reads, so the frame waits the full 20 ms, then gives up
  std::vector<uint8_t> junk(4096, 0);
  while (write(p[1], junk.data(), junk.size()) > 0) {
  }
  auto t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(serial_write_all(p[1], frame.data(), frame.size(), 20), SerialWriteResult::TIMEOUT);
  EXPECT_GE(elapsed_ms(t0), 15);
  EXPECT_LT(elapsed_ms(t0), 500);
  // room appears during the wait: the frame goes out
  std::thread reader([&] {
    std::this_thread::sleep_for(10ms);
    std::vector<uint8_t> buf(16384);
    while (read(p[0], buf.data(), buf.size()) > 0) {
    }
  });
  t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(serial_write_all(p[1], frame.data(), frame.size(), 1000), SerialWriteResult::OK);
  EXPECT_LT(elapsed_ms(t0), 500);
  reader.join();
  // the other end is gone (EPIPE), or the fd is not valid (EBADF)
  close(p[0]);
  EXPECT_EQ(serial_write_all(p[1], frame.data(), frame.size(), 20), SerialWriteResult::ERROR);
  close(p[1]);
  EXPECT_EQ(serial_write_all(-1, frame.data(), frame.size(), 20), SerialWriteResult::ERROR);
  sigaction(SIGPIPE, &old, nullptr);
}

TEST(SerialWrite, CommSerialCountsTheFramesItCouldNotSend) {
  int master = -1, slave = -1;
  char name[256];
  ASSERT_EQ(openpty(&master, &slave, name, nullptr, nullptr), 0);
  {
    RoverRobotics::CommSerial port(name, [](std::vector<uint8_t>) {}, {0, 0, 0x10, 0x02, 7});
    const std::vector<uint8_t> frame = {253, 125, 125, 125, 0, 0, 0};
    // nobody reads the master: once the pty queue is full every frame waits
    // 20 ms and is dropped
    for (int i = 0; i < 200000 && port.tx_dropped_frames() < 3; i++) port.write_to_device(frame);
    EXPECT_GE(port.tx_dropped_frames(), 3u);
    EXPECT_EQ(port.tx_write_errors(), 0u) << "a full buffer is not a failed write";
    // drained: frames go out again and the count stays
    std::vector<uint8_t> buf(65536);
    while (true) {
      struct pollfd pfd = {master, POLLIN, 0};
      if (poll(&pfd, 1, 50) <= 0) break;
      if (read(master, buf.data(), buf.size()) <= 0) break;
    }
    const unsigned long dropped = port.tx_dropped_frames();
    for (int i = 0; i < 10; i++) port.write_to_device(frame);
    EXPECT_EQ(port.tx_dropped_frames(), dropped);
    EXPECT_EQ(port.tx_write_errors(), 0u);
  }
  close(master);
  close(slave);
}

TEST(ProDiagnosticsPty, DroppedFramesReachTheLinkStatus) {
  FakeBoard board;
  auto pro = make_pro(board);
  std::atomic<bool> done{false};
  std::thread cmd([&] { while (!done) drive(*pro, 0.0, 0.0, 0.0, 50ms); });
  ASSERT_TRUE(wait_resolved(*pro, 2000ms));
  RoverRobotics::ProDiagnostics d;
  auto es = diag_run(d, diag_input(*pro, board.device()));
  EXPECT_EQ(pro->tx_dropped_frames(), 0u);
  EXPECT_EQ(*es["rover_pro: link"].value("tx_dropped_frames"), "0");
  EXPECT_FALSE(es["rover_pro: link"].has(RoverRobotics::PRO_DIAG_WARN, "dropped"));
  // the board stops taking data and the host's queue fills: the poll
  // thread's frames are dropped and counted
  board.stall(true);
  EXPECT_GT(fill_host_output(board.device()), 0u);
  // top the queue up byte by byte: a large write can be refused while a
  // 7-byte frame still fits
  const int fd = open(board.device(), O_WRONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  ASSERT_GE(fd, 0);
  const auto end = std::chrono::steady_clock::now() + 3000ms;
  while (pro->tx_dropped_frames() < 3 && std::chrono::steady_clock::now() < end) {
    const uint8_t zero = 0;
    while (write(fd, &zero, 1) == 1) {
    }
    std::this_thread::sleep_for(5ms);
  }
  close(fd);
  EXPECT_GE(pro->tx_dropped_frames(), 3u);
  EXPECT_EQ(pro->tx_write_errors(), 0u);
  const auto in = diag_input(*pro, board.device());
  es = diag_run(d, in);
  const auto &link = es["rover_pro: link"];
  EXPECT_TRUE(link.has(RoverRobotics::PRO_DIAG_WARN, "serial frames dropped")) << link.message;
  EXPECT_TRUE(link.has(RoverRobotics::PRO_DIAG_WARN, "output buffer stayed full")) << link.message;
  EXPECT_EQ(*link.value("tx_dropped_frames"), std::to_string(in.tx_dropped));
  EXPECT_EQ(*link.value("tx_write_errors"), "0");
  done = true;
  cmd.join();
  board.stall(false);
}

// ---- motor bytes: clamped in floating point, never through an int overflow ----

namespace {
// the newest left/right/flipper byte after holding a command for a while
int newest_byte(FakeBoard &board, ProProtocolObject &pro, double lin, double ang, double flip,
                char which) {
  drive(pro, lin, ang, flip, 300ms);
  board.clear();
  drive(pro, lin, ang, flip, 150ms);
  const auto f = board.frames();
  if (f.empty()) return -1;
  return which == 'f' ? f.back().f : which == 'l' ? f.back().l : f.back().r;
}
}  // namespace

TEST(ProMotorByte, ClampsBeforeTheIntConversion) {
  using RoverRobotics::pro_motor_byte;
  EXPECT_EQ(pro_motor_byte(0.0), 125);
  EXPECT_EQ(pro_motor_byte(10.4), 135);
  EXPECT_EQ(pro_motor_byte(-10.6), 114);
  EXPECT_EQ(pro_motor_byte(125.0), 250);
  EXPECT_EQ(pro_motor_byte(-125.0), 0);
  // past the int range: the sign is kept
  EXPECT_EQ(pro_motor_byte(3e9), 250);
  EXPECT_EQ(pro_motor_byte(1e300), 250);
  EXPECT_EQ(pro_motor_byte(-3e9), 0);
  EXPECT_EQ(pro_motor_byte(std::numeric_limits<double>::quiet_NaN()), 125);
  EXPECT_EQ(pro_motor_byte(std::numeric_limits<double>::infinity()), 125);
  EXPECT_EQ(pro_motor_byte(-std::numeric_limits<double>::infinity()), 125);
}

TEST(ProMotorByte, FlipperCommandIsClampedAndFinite) {
  using RoverRobotics::pro_flipper_command;
  EXPECT_EQ(pro_flipper_command(30.0), 30.0);
  EXPECT_EQ(pro_flipper_command(-30.0), -30.0);
  EXPECT_EQ(pro_flipper_command(1e10), 125.0);
  EXPECT_EQ(pro_flipper_command(-1e10), -125.0);
  EXPECT_EQ(pro_flipper_command(std::numeric_limits<double>::quiet_NaN()), 0.0);
  EXPECT_EQ(pro_flipper_command(std::numeric_limits<double>::infinity()), 0.0);
}

TEST(ProMotorBytePty, HugeFlipperOffsetKeepsItsSign) {
  FakeBoard board;
  auto pro = make_pro(board);
  drive(*pro, 0.0, 0.0, 0.0, 300ms);
  EXPECT_EQ(newest_byte(board, *pro, 0.0, 0.0, 2e9, 'f'), 250);
  EXPECT_EQ(newest_byte(board, *pro, 0.0, 0.0, 3e9, 'f'), 250) << "past INT_MAX";
  EXPECT_EQ(newest_byte(board, *pro, 0.0, 0.0, 1e10, 'f'), 250);
}

TEST(ProMotorBytePty, HugeDriveCommandsKeepTheirSign) {
  FakeBoard board;
  auto pro = make_pro(board);
  drive(*pro, 0.0, 0.0, 0.0, 300ms);
  // the library alone: no node ramp, no ceiling, no side ramp
  EXPECT_EQ(newest_byte(board, *pro, 1e12, 0.0, 0.0, 'l'), 250);
  drive(*pro, 0.0, 0.0, 0.0, 300ms);
  drive(*pro, 0.0, 1e12, 0.0, 300ms);
  board.clear();
  drive(*pro, 0.0, 1e12, 0.0, 150ms);
  const auto f = board.frames();
  ASSERT_FALSE(f.empty());
  EXPECT_EQ(f.back().l, 0) << "a spin, not a full reverse";
  EXPECT_EQ(f.back().r, 250);
}

// ---- host feedforward and PID gains: a bad value never reaches the bytes ----

TEST(ProHostFeedforward, ValueRanges) {
  using RoverRobotics::pro_host_ff_value_ok;
  EXPECT_TRUE(pro_host_ff_value_ok("ks_l", 0));
  EXPECT_TRUE(pro_host_ff_value_ok("ks_r_rev", 640));
  EXPECT_TRUE(pro_host_ff_value_ok("ks_l_rev", 3000));
  EXPECT_FALSE(pro_host_ff_value_ok("ks_l", 3001)) << "above the firmware's KS range";
  EXPECT_FALSE(pro_host_ff_value_ok("ks_r", 20000));
  EXPECT_FALSE(pro_host_ff_value_ok("ks_l", -640)) << "a sign typo";
  EXPECT_FALSE(pro_host_ff_value_ok("ks_l", std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(pro_host_ff_value_ok("kv_l", std::numeric_limits<double>::infinity()));
  EXPECT_TRUE(pro_host_ff_value_ok("kv_r", 20000));
  EXPECT_FALSE(pro_host_ff_value_ok("kv_r", 20001));
  EXPECT_FALSE(pro_host_ff_value_ok("kv_l", -1));
  EXPECT_FALSE(pro_host_ff_value_ok("kx_l", 1)) << "unknown field";
}

TEST(ProHostFeedforwardPty, BadValuesNeverReverseAForwardCommand) {
  struct Case {
    double ks;
    double cmd;
  };
  for (const Case c : {Case{std::numeric_limits<double>::quiet_NaN(), 0.5}, Case{-640, 0.2},
                       Case{20000, 0.2}}) {
    FakeBoard board;
    auto pro = std::make_unique<ProProtocolObject>(board.device(), "serial",
                                                   Control::INDEPENDENT_WHEEL,
                                                   Control::pid_gains{0, 0, 0});
    RoverRobotics::ProHostFeedforward ff;
    ff.ks_l = c.ks;
    pro->set_host_feedforward(ff);
    drive(*pro, 0.0, 0.0, 0.0, 300ms);
    const int l = newest_byte(board, *pro, c.cmd, 0.0, 0.0, 'l');
    // the bad kS is not used: the legacy 50 bytes per m/s
    EXPECT_EQ(l, 125 + static_cast<int>(std::lround(50 * c.cmd))) << "kS " << c.ks;
  }
}

TEST(ProHostFeedforwardPty, NanPidGainIsNeutralNotReverse) {
  FakeBoard board;
  auto pro = make_pro_host(board, std::numeric_limits<double>::quiet_NaN(), 0.0);
  drive(*pro, 0.0, 0.0, 0.0, 300ms);
  EXPECT_GE(newest_byte(board, *pro, 0.5, 0.0, 0.0, 'l'), 125);
}

// ---- protection limits after a factory reset ----

namespace {
// what the driver sends without allow_firmware_protection_params
std::array<long, PRO_FW_PARAM_COUNT> targets_leaving_protection() {
  auto t = default_targets();
  for (int i = 0; i < PRO_FW_PARAM_COUNT; i++) {
    if (RoverRobotics::PRO_FW_PARAMS[i].protection) t[i] = -1;
  }
  return t;
}
}  // namespace

TEST(ProFwProtectionPty, FactoryResetNeedsProtectionPermission) {
  // the firmware's factory reset loads the default protection limits into
  // RAM as well: a stricter saved one would be relaxed until the next reboot
  FakeBoard board;
  auto fw = firmware_2000x(20005);
  fw.stored = {{12, 500}};  // WATCHDOG_MS saved earlier by someone allowed to
  board.set_firmware(fw);
  auto pro = make_pro(board);
  pro->set_fw_param_targets(targets_leaving_protection());
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  ASSERT_EQ(board.param(12), 500);
  const long sp0 = board.param(0);
  board.clear();
  const ProFwResult r = pro->fw_factory_reset();
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("allow_firmware_protection_params"), std::string::npos)
      << r.message;
  EXPECT_EQ(count_cmd(board.frames(), 245), 0) << "the reset command was sent";
  EXPECT_EQ(board.param(12), 500) << "the saved protection limit was relaxed";
  EXPECT_EQ(board.param(0), sp0);
  EXPECT_TRUE(pro->board_info().ready);
}

TEST(ProFwProtectionPty, AllowedProtectionFollowsTheFactoryReset) {
  FakeBoard board;
  auto fw = firmware_2000x(20005);
  fw.stored = {{12, 500}};
  board.set_firmware(fw);
  auto pro = make_pro(board);
  pro->set_allow_firmware_protection_params(true);
  pro->set_fw_param_targets(targets_leaving_protection());
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  const ProFwResult r = pro->fw_factory_reset();
  ASSERT_TRUE(r.ok) << r.message;
  EXPECT_EQ(pro->board_info().target[12], 333);
}

TEST(ProFwProtectionPty, LiveSetOfAProtectionLimitNeedsPermission) {
  FakeBoard board;
  board.set_firmware(firmware_2000x(20005));
  auto pro = make_pro(board);
  pro->set_fw_param_targets(targets_leaving_protection());
  ASSERT_TRUE(wait_board_ready(*pro, 8000ms));
  ProFwResult r = pro->fw_param_set(12, 400);
  EXPECT_FALSE(r.ok);
  EXPECT_NE(r.message.find("protection limit"), std::string::npos) << r.message;
  EXPECT_EQ(board.param(12), 333);
  pro->set_allow_firmware_protection_params(true);
  r = pro->fw_param_set(12, 400);
  EXPECT_TRUE(r.ok) << r.message;
  EXPECT_EQ(board.param(12), 400);
}

// ---- setpoint dither: a stop clears the rounding carry ----

TEST(ProFw20007, SetpointDitherRestartsAfterATimeout) {
  FakeBoard board;
  board.set_firmware(firmware_20007());
  auto pro = make_pro(board);
  pro->set_fw_param_targets(without_protection(targets_20007()));
  pro->set_control_mode(RoverRobotics::PRO_FIRMWARE_CLOSED_LOOP);
  ASSERT_TRUE(wait_board_ready(*pro, 5000ms));
  pro->set_setpoint_dither(true);
  // 0.03 m/s = 1.5 bytes: a fresh start rounds 1.5 up (127), then carries -0.5
  for (int trial = 0; trial < 8; trial++) {
    drive(*pro, 0.03, 0.0, 0.0, std::chrono::milliseconds(200 + 35 * trial));
    std::this_thread::sleep_for(400ms);  // command timeout: stop
    board.clear();
    drive(*pro, 0.03, 0.0, 0.0, 300ms);
    int first = -1;
    for (const auto &f : board.frames()) {
      if (f.l != 125) {
        first = f.l;
        break;
      }
    }
    EXPECT_EQ(first, 127) << "trial " << trial << ": carry left over from before the stop";
  }
}

// ---- a partly written frame is not left queued ----

TEST(SerialWrite, PartialFrameIsFlushedNotLeftOnTheLine) {
  int master = -1, slave = -1;
  char name[256];
  ASSERT_EQ(openpty(&master, &slave, name, nullptr, nullptr), 0);
  struct termios tio {};
  ASSERT_EQ(tcgetattr(slave, &tio), 0);
  cfmakeraw(&tio);
  ASSERT_EQ(tcsetattr(slave, TCSANOW, &tio), 0);
  const int fd = open(name, O_WRONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  ASSERT_GE(fd, 0);
  const std::vector<uint8_t> frame = {253, 1, 2, 3, 4, 5, 6};
  // nobody reads: whole frames until the queue is full and one goes out in part
  int sent = 0;
  while (serial_write_all(fd, frame.data(), frame.size(), 2) == SerialWriteResult::OK &&
         sent < 100000) {
    sent++;
  }
  ASSERT_LT(sent, 100000);
  auto drain = [&](std::vector<uint8_t> &out) {
    std::vector<uint8_t> buf(65536);
    while (true) {
      struct pollfd pfd = {master, POLLIN, 0};
      if (poll(&pfd, 1, 50) <= 0) break;
      const ssize_t n = read(master, buf.data(), buf.size());
      if (n <= 0) break;
      out.insert(out.end(), buf.begin(), buf.begin() + n);
    }
  };
  std::vector<uint8_t> got;
  drain(got);
  ASSERT_EQ(serial_write_all(fd, frame.data(), frame.size(), 100), SerialWriteResult::OK);
  drain(got);
  // only whole frames arrive, so the next frame starts on a frame boundary
  ASSERT_GE(got.size(), frame.size());
  EXPECT_EQ(got.size() % frame.size(), 0u) << got.size() << " bytes";
  size_t off = got.size();
  for (size_t i = 0; i < got.size(); i++) {
    if (got[i] != frame[i % frame.size()]) {
      off = i;
      break;
    }
  }
  EXPECT_EQ(off, got.size()) << "stream out of step at byte " << off;
  close(fd);
  close(master);
  close(slave);
}

// ---- no drive-off after a link loss or a board restart (ProResumeGate) ----

TEST(ProResumeGate, StartUpIsNotHeld) {
  RoverRobotics::ProResumeGate g;
  EXPECT_TRUE(g.command(false, 0.0)) << "before the gate ever opened";
  g.update(false, 0.0);
  EXPECT_FALSE(g.awaiting_zero()) << "closed at start-up is not a loss";
  g.update(true, 1.0);
  EXPECT_TRUE(g.command(false, 1.0)) << "the first command may be non-zero";
}

TEST(ProResumeGate, LossHoldsUntilAZeroAfterTheReopen) {
  RoverRobotics::ProResumeGate g;
  g.update(true, 0.0);
  EXPECT_TRUE(g.command(false, 0.1));
  g.update(false, 1.0);  // link loss or board restart
  EXPECT_TRUE(g.awaiting_zero());
  EXPECT_FALSE(g.command(true, 1.1)) << "a zero while still closed does not count";
  g.update(true, 2.0);
  EXPECT_FALSE(g.command(false, 2.05));
  EXPECT_FALSE(g.tick(2.1, 0.3)) << "commands still arriving: not silence";
  EXPECT_FALSE(g.command(false, 2.4));
  EXPECT_TRUE(g.awaiting_zero());
  EXPECT_TRUE(g.command(true, 2.5));
  EXPECT_FALSE(g.awaiting_zero());
  EXPECT_TRUE(g.command(false, 2.6));
}

TEST(ProResumeGate, SilenceAfterTheReopenAlsoClears) {
  RoverRobotics::ProResumeGate g;
  g.update(true, 0.0);
  g.command(false, 0.0);
  g.update(false, 1.0);
  EXPECT_FALSE(g.tick(5.0, 0.3)) << "silence during the outage does not count";
  g.update(true, 5.0);
  EXPECT_FALSE(g.tick(5.2, 0.3));
  EXPECT_TRUE(g.tick(5.4, 0.3)) << "nothing arrived for the timeout after the reopen";
  EXPECT_TRUE(g.command(false, 5.5)) << "a new command stream drives";
}

// ---- the command holds: resume gate, stall hold, e-stop hold (CommandHolds) ----

namespace {
using RoverRobotics::CommandHolds;
// the driver's callback and watchdog on one simulated clock: the control tick
// (gate update + tick) and the watchdog run every 50 ms, a command arrives on
// every tick; returns the speed the robot would be given (0 when held).
// link_up false before the first tick is the board still booting (no reply
// yet), later a link loss; a NaN command is a broken publisher
struct HoldsSim {
  CommandHolds holds{0.1, 0.0};
  double target = 0.0;
  double t = 0.0;
  bool link_up = true;
  void step(double lin) {
    t += 0.05;
    holds.resume_gate().update(link_up, t);
    holds.resume_gate().tick(t, 0.3);
    if (!link_up) {
      holds.rejected(t);  // dropped by robot_data_ready(), still activity
      target = 0.0;
    } else if (!std::isfinite(lin)) {
      holds.rejected(t);  // a stop, still activity, never a zero
      target = 0.0;
    } else if (holds.command(lin, 0.0, 0.0, t).held_by == CommandHolds::NONE) {
      target = lin;
    }
    if (holds.watchdog(t, 0.3).timed_out) target = 0.0;
  }
  void run(double lin, double seconds) {
    for (int k = 0; k < static_cast<int>(seconds / 0.05 + 0.5); k++) step(lin);
  }
};
}  // namespace

TEST(CommandHolds, RejectedStreamAfterARestartKeepsTheStallHold) {
  // stall stop while pushing at 0.08 m/s, then a board restart (the gate
  // closes and reopens) with the operator pushing at 0.5 m/s; once they ease
  // to 0.08 (inside the resume deadband) the stall hold must still stop it
  HoldsSim s;
  s.run(0.08, 0.5);
  ASSERT_EQ(s.target, 0.08);
  s.holds.hold_after_stall();
  s.target = 0.0;
  s.run(0.08, 1.0);
  EXPECT_TRUE(s.holds.stall_hold()) << "a 0.08 stream keeps the stall hold";
  EXPECT_EQ(s.target, 0.0);
  s.holds.resume_gate().update(false, s.t);  // board restart: gate closed for a tick
  s.run(0.5, 1.0);
  EXPECT_TRUE(s.holds.awaiting_zero());
  EXPECT_TRUE(s.holds.stall_hold()) << "a rejected stream is not silence";
  EXPECT_EQ(s.target, 0.0);
  s.run(0.08, 1.0);
  EXPECT_FALSE(s.holds.awaiting_zero()) << "0.08 is a zero for the resume gate";
  EXPECT_TRUE(s.holds.stall_hold()) << "but not for the stall hold";
  EXPECT_EQ(s.target, 0.0) << "drove back into the obstacle";
  s.run(0.0, 0.1);
  EXPECT_FALSE(s.holds.stall_hold());
  s.run(0.3, 0.1);
  EXPECT_EQ(s.target, 0.3) << "a real 0 releases it";
}

TEST(CommandHolds, CommandsDuringALinkLossKeepTheStallHold) {
  HoldsSim s;
  s.run(0.3, 0.5);
  s.holds.hold_after_stall();
  s.link_up = false;  // the board drops off the link, the operator keeps pushing
  s.run(0.5, 2.0);
  EXPECT_TRUE(s.holds.stall_hold());
  s.link_up = true;
  s.run(0.5, 1.0);
  s.run(0.08, 1.0);
  EXPECT_TRUE(s.holds.stall_hold());
  EXPECT_EQ(s.target, 0.0);
}

TEST(CommandHolds, SilenceStillReleasesEveryHold) {
  HoldsSim s;
  s.run(0.3, 0.5);
  s.holds.hold_after_stall();
  s.holds.hold_after_estop();
  s.holds.resume_gate().update(false, s.t);
  s.run(0.5, 0.5);
  // the operator lets go: an event-driven teleop publishes nothing
  const double t0 = s.t;
  CommandHolds::Silence quiet;
  for (double t = t0 + 0.05; t < t0 + 1.0 && !quiet.timed_out; t += 0.05) {
    s.holds.resume_gate().update(true, t);
    s.holds.resume_gate().tick(t, 0.3);
    quiet = s.holds.watchdog(t, 0.3);
  }
  EXPECT_TRUE(quiet.timed_out);
  EXPECT_TRUE(quiet.stall_released);
  EXPECT_TRUE(quiet.estop_released);
  EXPECT_FALSE(s.holds.stall_hold());
  EXPECT_FALSE(s.holds.estop_hold());
  EXPECT_FALSE(s.holds.awaiting_zero());
  EXPECT_EQ(s.holds.command(0.4, 0.0, 0.0, t0 + 1.0).held_by, CommandHolds::NONE);
}

TEST(CommandHolds, EachHoldKeepsItsOwnReleaseRule) {
  CommandHolds h(0.1, 0.0);
  h.resume_gate().update(true, 0.0);
  h.hold_after_stall();
  h.hold_after_estop();
  EXPECT_EQ(h.command(0.05, 0.0, 0.0, 0.1).held_by, CommandHolds::STALL)
      << "inside the e-stop deadband, not below the stall zero";
  EXPECT_EQ(h.command(0.0, 0.0, 0.0, 0.2).held_by, CommandHolds::NONE);
  h.hold_after_estop();
  EXPECT_EQ(h.command(0.0, 0.0, 30.0, 0.3).held_by, CommandHolds::ESTOP) << "flipper held";
  const CommandHolds::Verdict v = h.command(0.005, 0.0, 0.5, 0.4);
  EXPECT_EQ(v.held_by, CommandHolds::NONE);
  EXPECT_TRUE(v.estop_released);
  EXPECT_FALSE(v.stall_released);
  EXPECT_FALSE(h.watchdog(0.6, 0.3).timed_out);
  EXPECT_TRUE(h.watchdog(0.71, 0.3).timed_out);
}

TEST(CommandHolds, NanStreamKeepsTheStallHold) {
  // stall stop while pushing at 0.2 m/s, then the controller emits NaN for
  // longer than the timeout (it lost its TF) and recovers still pushing
  HoldsSim s;
  s.run(0.2, 0.5);
  ASSERT_EQ(s.target, 0.2);
  s.holds.hold_after_stall();
  s.target = 0.0;
  s.run(std::nan(""), 0.5);
  EXPECT_TRUE(s.holds.stall_hold()) << "a NaN stream is not silence";
  s.run(0.2, 0.5);
  EXPECT_TRUE(s.holds.stall_hold());
  EXPECT_EQ(s.target, 0.0) << "drove back into the obstacle";
  s.run(0.0, 0.1);
  EXPECT_FALSE(s.holds.stall_hold());
}

TEST(CommandHolds, NanStreamKeepsTheResumeGate) {
  HoldsSim s;
  s.run(0.4, 0.5);
  s.link_up = false;
  s.run(0.4, 0.5);
  s.link_up = true;
  s.run(std::nan(""), 0.5);
  EXPECT_TRUE(s.holds.awaiting_zero()) << "a NaN stream is not silence";
  s.run(0.4, 0.3);
  EXPECT_TRUE(s.holds.awaiting_zero());
  EXPECT_EQ(s.target, 0.0) << "drove off without a zero command";
}

TEST(CommandHolds, NanStreamKeepsTheEstopHold) {
  HoldsSim s;
  s.run(0.0, 0.2);
  s.holds.hold_after_estop();
  s.run(std::nan(""), 0.5);
  s.run(0.4, 0.3);
  EXPECT_TRUE(s.holds.estop_hold());
  EXPECT_EQ(s.target, 0.0);
}

TEST(CommandHolds, NanStopsTheRobotAndIsNeverAZero) {
  HoldsSim s;
  s.run(0.4, 0.5);
  s.step(std::nan(""));
  EXPECT_EQ(s.target, 0.0) << "NaN = stop";
  // NaN does not centre the control, silence still releases every hold
  s.holds.hold_after_stall();
  s.holds.hold_after_estop();
  s.run(std::nan(""), 1.0);
  EXPECT_TRUE(s.holds.stall_hold());
  EXPECT_TRUE(s.holds.estop_hold());
  const double t0 = s.t;
  bool quiet = false;
  for (double t = t0 + 0.05; t < t0 + 1.0 && !quiet; t += 0.05) {
    quiet = s.holds.watchdog(t, 0.3).timed_out;
  }
  EXPECT_TRUE(quiet);
  EXPECT_FALSE(s.holds.stall_hold());
  EXPECT_FALSE(s.holds.estop_hold());
}

TEST(CommandHolds, EstopReleasedBeforeTheFirstReplyKeepsTheHold) {
  // the board is still powering up; the operator engages and releases the
  // soft e-stop while holding the stick
  HoldsSim s;
  s.link_up = false;
  s.holds.hold_after_estop();
  s.run(0.5, 1.0);
  s.link_up = true;  // first reply
  s.run(0.5, 0.3);
  EXPECT_TRUE(s.holds.estop_hold()) << "a held stick is not silence";
  EXPECT_EQ(s.target, 0.0);
  s.run(0.0, 0.1);
  EXPECT_FALSE(s.holds.estop_hold());
  s.run(0.5, 0.1);
  EXPECT_EQ(s.target, 0.5);
}

TEST(CommandHolds, FirstStartIsNotHeld) {
  // commands before the first reply count as activity but hold nothing
  HoldsSim s;
  s.link_up = false;
  s.run(0.5, 1.0);
  s.link_up = true;
  s.run(0.5, 0.1);
  EXPECT_FALSE(s.holds.awaiting_zero());
  EXPECT_EQ(s.target, 0.5);
}

// ---- start-up limits of cmd_vel_timeout_sec and estop_release_deadband ----

namespace {
// what the driver does at start-up: a value out of range gives the default
double startup_timeout(double s) { return RoverRobotics::cmd_timeout_valid(s) ? s : 0.3; }
double startup_deadband(double d) {
  return RoverRobotics::release_deadband_valid(d) ? d : 0.1;
}
// a 10 Hz non-zero stream after a reopen, the gate ticking every 50 ms:
// true if the hold ever clears
bool stream_clears_the_gate(double timeout_s) {
  RoverRobotics::ProResumeGate g;
  g.update(true, 0.0);
  g.update(false, 1.0);
  g.update(true, 2.0);
  double t = 2.0;
  for (int k = 0; k < 400; k++) {  // 20 s
    if (k % 2 == 0 && g.command(false, t)) return true;
    if (g.tick(t + 0.001, timeout_s)) return true;
    t += 0.05;
  }
  return false;
}
}  // namespace

TEST(HoldLimits, TimeoutLimits) {
  using namespace RoverRobotics;
  EXPECT_FALSE(cmd_timeout_valid(std::nan("")));
  EXPECT_FALSE(cmd_timeout_valid(std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(cmd_timeout_valid(0.0));
  EXPECT_FALSE(cmd_timeout_valid(-0.3));
  EXPECT_FALSE(cmd_timeout_valid(0.05)) << "below the period of a 10 Hz publisher";
  EXPECT_FALSE(cmd_timeout_valid(0.1)) << "one period of a 10 Hz publisher";
  EXPECT_FALSE(cmd_timeout_valid(1e9));
  EXPECT_TRUE(cmd_timeout_valid(0.2));
  EXPECT_TRUE(cmd_timeout_valid(0.3));
  EXPECT_TRUE(cmd_timeout_valid(5.0));
}

TEST(HoldLimits, NanTimeoutFallsBackToTheDefaultAndKeepsTheHold) {
  EXPECT_FALSE(stream_clears_the_gate(startup_timeout(std::nan(""))));
  RoverRobotics::ProResumeGate g;
  g.update(true, 0.0);
  g.update(false, 1.0);
  g.update(true, 2.0);
  EXPECT_FALSE(g.command(false, 2.0));
  EXPECT_FALSE(g.tick(2.001, startup_timeout(std::nan(""))));
  EXPECT_FALSE(g.command(false, 2.002)) << "the stale command does not drive";
}

TEST(HoldLimits, TimeoutBelowThePublishPeriodFallsBackToTheDefault) {
  EXPECT_FALSE(stream_clears_the_gate(startup_timeout(0.05)));
  EXPECT_FALSE(stream_clears_the_gate(startup_timeout(0.0)));
  EXPECT_FALSE(stream_clears_the_gate(startup_timeout(0.1)));
  EXPECT_TRUE(stream_clears_the_gate(0.05)) << "what the check prevents";
}

TEST(HoldLimits, HugeTimeoutFallsBackToTheDefault) {
  EXPECT_EQ(startup_timeout(1e9), 0.3);
  EXPECT_FALSE(stream_clears_the_gate(startup_timeout(1e9)));
}

TEST(HoldLimits, DefaultTimeoutWith10HzStreamNeverClears) {
  EXPECT_FALSE(stream_clears_the_gate(0.3));
}

TEST(HoldLimits, ReleaseDeadbandLimits) {
  using namespace RoverRobotics;
  for (double d : {std::nan(""), 0.0, -0.1, 0.5, 10.0,
                   std::numeric_limits<double>::infinity()}) {
    EXPECT_FALSE(release_deadband_valid(d)) << d;
    const double safe = startup_deadband(d);
    CommandHolds h(safe, 0.0);
    h.hold_after_estop();
    EXPECT_EQ(h.command(0.5, 0.0, 0.0, 0.1).held_by, CommandHolds::ESTOP)
        << d << ": a deliberate command counts as zero";
    EXPECT_EQ(h.command(0.0, 0.0, 0.0, 0.2).held_by, CommandHolds::NONE)
        << d << ": a centred control does not count as zero";
  }
  EXPECT_TRUE(release_deadband_valid(0.001));
  EXPECT_TRUE(release_deadband_valid(0.1));
  EXPECT_TRUE(release_deadband_valid(0.3));
}

namespace {
// the driver's resume rule against the real protocol, the way the node runs
// it: the gate follows the link (including drops shorter than a tick) and the
// board gate; the operator's command reaches librover only when it may drive
class ResumeSim {
 public:
  ResumeSim(ProProtocolObject &pro, bool use_gate) : pro_(pro), use_gate_(use_gate) {
    pro_.set_link_callback([this](bool up, long) {
      if (!up) dropped_ = true;
    });
  }
  ~ResumeSim() { pro_.set_link_callback(nullptr); }
  void run(double lin, std::chrono::milliseconds how_long) {
    const auto end = std::chrono::steady_clock::now() + how_long;
    while (std::chrono::steady_clock::now() < end) tick(lin);
  }
  bool open() { return pro_.is_connected() && pro_.firmware_motion_allowed(); }
  RoverRobotics::ProResumeGate gate;

 private:
  static double now() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }
  void tick(double lin) {
    const bool is_open = open() && !dropped_.exchange(false);
    gate.update(is_open, now());
    gate.tick(now(), 0.3);
    const bool may = !use_gate_ || gate.command(std::fabs(lin) < 0.1, now());
    double cmd[3] = {is_open && may ? lin : 0.0, 0.0, 0.0};
    pro_.set_robot_velocity(cmd);
    std::this_thread::sleep_for(50ms);
  }
  ProProtocolObject &pro_;
  bool use_gate_;
  std::atomic<bool> dropped_{false};
};

int newest_left(FakeBoard &board) {
  const auto f = board.frames();
  return f.empty() ? -1 : f.back().l;
}

// drives at 0.5 m/s (byte 150), drops the link for 600 ms with the operator
// still at 0.5 and returns once the gate is open again
bool drive_then_drop_link(FakeBoard &board, ProProtocolObject &pro, ResumeSim &sim) {
  sim.run(0.5, 1500ms);
  if (newest_left(board) != 150) return false;
  board.set_mode(FakeBoard::SILENT);
  sim.run(0.5, 600ms);
  board.resume();
  for (int k = 0; k < 40 && !sim.open(); k++) sim.run(0.5, 200ms);
  (void)pro;
  return sim.open();
}
}  // namespace

TEST(ProResumePty, WithoutTheHoldTheRobotDrivesOffAfterALinkLoss) {
  // the hazard the hold removes: the command still arriving drives again
  FakeBoard board;
  auto pro = make_pro(board);
  ResumeSim sim(*pro, false);
  ASSERT_TRUE(drive_then_drop_link(board, *pro, sim));
  board.clear();
  sim.run(0.5, 600ms);
  EXPECT_EQ(newest_left(board), 150);
}

TEST(ProResumePty, LinkLossHoldsNeutralUntilAZeroCommand) {
  FakeBoard board;
  auto pro = make_pro(board);
  ResumeSim sim(*pro, true);
  ASSERT_TRUE(drive_then_drop_link(board, *pro, sim));
  EXPECT_TRUE(sim.gate.awaiting_zero());
  board.clear();
  sim.run(0.5, 1000ms);  // the operator still holds the stick
  const auto held = board.frames();
  ASSERT_FALSE(held.empty());
  for (const auto &h : held) ASSERT_EQ(h.l, 125) << "drove off on the old command";
  EXPECT_TRUE(sim.gate.awaiting_zero());
  sim.run(0.0, 200ms);  // centred
  EXPECT_FALSE(sim.gate.awaiting_zero());
  sim.run(0.5, 600ms);
  EXPECT_EQ(newest_left(board), 150) << "follows again after the zero";
}

TEST(ProResumePty, BoardRestartHoldsNeutralUntilAZeroCommand) {
  FakeBoard board;
  board.set_firmware(firmware_2000x(20005));
  auto pro = make_pro(board);
  pro->set_fw_param_targets(default_targets());
  ResumeSim sim(*pro, true);
  ASSERT_TRUE(wait_board_ready(*pro, 6000ms));
  sim.run(0.5, 1500ms);
  ASSERT_EQ(newest_left(board), 150);
  const auto n = pro->board_info().ready_count;
  board.reset_board(1500);  // replies continue: no link loss, the board gate closes
  for (int k = 0; k < 60 && pro->board_info().ready_count == n; k++) sim.run(0.5, 100ms);
  ASSERT_GT(pro->board_info().ready_count, n) << "board never ready again";
  EXPECT_TRUE(sim.gate.awaiting_zero());
  board.clear();
  sim.run(0.5, 1000ms);
  const auto held = board.frames();
  ASSERT_FALSE(held.empty());
  for (const auto &h : held) ASSERT_EQ(h.l, 125) << "drove off on the old command";
  sim.run(0.0, 200ms);
  sim.run(0.5, 600ms);
  EXPECT_EQ(newest_left(board), 150);
}

TEST(ProResumePty, StartUpWithAZeroCommandIsNotHeld) {
  FakeBoard board;
  auto pro = make_pro(board);
  ResumeSim sim(*pro, true);
  sim.run(0.0, 1000ms);
  sim.run(0.5, 1000ms);
  EXPECT_FALSE(sim.gate.awaiting_zero());
  EXPECT_EQ(newest_left(board), 150);
}
