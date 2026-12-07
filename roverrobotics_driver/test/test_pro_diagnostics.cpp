// Rover Pro /diagnostics: fault injection per row of the catalogue
// (the faults each status in pro_diagnostics.hpp reports). Each test names its row(s).
#include <gtest/gtest.h>
#include <pty.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cstdlib>
#include <fstream>
#include <map>
#include <set>
#include <string>

#include "pro_diagnostics.hpp"

using namespace RoverRobotics;

namespace {

constexpr int OK = PRO_DIAG_OK, WARN = PRO_DIAG_WARN, ERROR = PRO_DIAG_ERROR, STALE = PRO_DIAG_STALE;

/* a healthy FW 20007 robot in firmware_closed_loop, standing still */
ProDiagInput healthy() {
  ProDiagInput in;
  in.now_s = 100.0;
  in.wall_s = 1.7e9 + 100.0;
  in.device = "/dev/rover-pro";
  in.device_exists = true;
  in.port_open = 1;
  in.port_users_checked = true;
  in.connected = true;
  in.first_data_seen = true;
  in.since_start_s = 60;
  in.data.link_age_ms = 8;
  in.data.rx_valid_frames = 10000;
  in.data.tx_frames = 10000;
  in.data.rpm_age_ms = 20;
  in.data.rpm_stale_ms = 105;
  in.data.rpm_fresh = true;
  in.data.flipper_age_ms = 60;
  in.data.battery_age_ms = 500;
  /* pots that agree: POT1 400 -> 88.8 deg, POT2' 233 -> 89.3 deg */
  in.data.motor3_sensor1 = 400;
  in.data.motor3_sensor2 = 1023 - 233;
  in.data.motor3_angle = 89;
  ProFirmwareInfo &fw = in.fw;
  fw.state = ProFirmwareInfo::RESOLVED;
  fw.motion_allowed = true;
  fw.family = ProFirmwareInfo::FAMILY_ID_REGS;
  fw.resolved_by_registers = true;
  fw.build_no = 20007;
  fw.profile = "id_regs";
  fw.generation = 1;
  fw.uart_errors = 0;
  fw.frame_rejects = 0;
  ProBoardInfo &b = in.board;
  b.applicable = true;
  b.ready = true;
  b.phase = ProBoardInfo::PHASE_READY;
  b.link_up = true;
  b.caps2 = 0x1FFF;
  b.layout = 0x0120;
  b.param_count = 32;
  b.param_status = ProBoardInfo::PS_LOADED;
  for (int i = 0; i < PRO_FW_PARAM_COUNT_0120; i++) b.value[i] = PRO_FW_PARAMS_0120[i].def;
  b.mode_requested = b.mode_active = PRO_FIRMWARE_CLOSED_LOOP;
  b.closed_loop_confirmed = true;
  b.faults_live = ProBoardInfo::LF_CL_ACTIVE;
  b.faults_sticky = 0;
  b.telemetry_valid = true;
  b.abnormal_resets = 0;
  b.last_trap = 0;
  b.boot_stage = 0xFF;
  b.flipper_offset = 12;
  b.temp[0] = 30;
  b.temp[1] = 31;
  b.fan_duty = 0;
  b.fan_status = 0x001D;  // auto, both temps valid, duty valid
  b.oc_trips = 0;
  b.oc_backoff = 0;
  for (auto &j : b.i2c2_job) j = 0;
  in.halted = false;
  in.cmd_age_s = 0.05;
  in.teleop.checked = true;
  in.teleop.joy_publishers = 1;
  in.teleop.joystick_devices = 1;
  in.teleop.pad_battery_pct = 80;
  in.teleop.pad_battery_status = "Discharging";
  return in;
}

using Entries = std::map<std::string, ProDiagEntry>;

Entries run(ProDiagnostics &d, const ProDiagInput &in) {
  Entries out;
  for (auto &e : d.update(in)) out[e.name.substr(std::string(PRO_DIAG_PREFIX).size())] = e;
  return out;
}

Entries once(const ProDiagInput &in) {
  ProDiagnostics d;
  return run(d, in);
}

/* level and a message fragment */
#define EXPECT_STATUS(entry, lvl, fragment)                                        \
  do {                                                                             \
    EXPECT_EQ((entry).level, (lvl)) << (entry).name << ": " << (entry).message;    \
    EXPECT_NE((entry).message.find(fragment), std::string::npos)                   \
        << (entry).name << ": \"" << (entry).message << "\" lacks \"" << fragment << "\""; \
  } while (0)

std::string val(const ProDiagEntry &e, const std::string &key) {
  const std::string *v = e.value(key);
  return v ? *v : std::string("<missing>");
}

/* every non-OK status names a first action */
void expect_actions(const Entries &es) {
  for (const auto &kv : es) {
    if (kv.second.level == OK || kv.second.level == STALE) continue;
    EXPECT_FALSE(val(kv.second, "action").empty()) << kv.first << ": " << kv.second.message;
  }
}

}  // namespace

// ---- the whole set ----

TEST(ProDiagnostics, HealthyRobotIsAllOkWithEveryStatusAndKey) {
  ProDiagInput in = healthy();
  auto es = once(in);
  ASSERT_EQ(es.size(), static_cast<size_t>(ProDiagnostics::STATUS_COUNT));
  for (const auto &n : ProDiagnostics::names()) {
    ASSERT_TRUE(es.count(n)) << n;
    EXPECT_EQ(es[n].level, OK) << n << ": " << es[n].message;
    EXPECT_FALSE(es[n].message.empty()) << n;
    EXPECT_TRUE(es[n].value("action")) << n;
    EXPECT_GT(es[n].values.size(), 3u) << n;
  }
  EXPECT_EQ(val(es["flipper"], "angle_deg"), "89");
  EXPECT_EQ(val(es["controller"], "speed_regulated"), "true");
}

TEST(ProDiagnostics, KeysAreTheSameWhetherOkOrFaulted) {
  ProDiagInput good = healthy();
  ProDiagInput bad = healthy();
  bad.connected = false;
  bad.board.link_up = false;
  bad.data.link_age_ms = 400;
  bad.estop = true;
  bad.board.ready = false;
  auto a = once(good), b = once(bad);
  for (const auto &n : ProDiagnostics::names()) {
    std::vector<std::string> ka, kb;
    for (const auto &kv : a[n].values) ka.push_back(kv.first);
    for (const auto &kv : b[n].values) kb.push_back(kv.first);
    EXPECT_EQ(ka, kb) << n;
  }
}

TEST(ProDiagnostics, BeforeTheFirstReplyEverythingWaitsAndLinkEscalates) {
  ProDiagInput in = healthy();
  in.first_data_seen = false;
  in.connected = false;
  in.board.link_up = false;
  in.data.link_age_ms = -1;
  in.since_start_s = 2;
  auto es = once(in);
  EXPECT_STATUS(es["link"], WARN, "waiting for the first reply");
  EXPECT_EQ(es["board"].level, STALE);
  EXPECT_EQ(es["drive_left"].level, STALE);
  EXPECT_STATUS(es["odometry"], WARN, "no reply from the board yet");
  in.since_start_s = 9;
  es = once(in);
  EXPECT_STATUS(es["link"], ERROR, "no reply from the board since start");
  expect_actions(es);
}

// ---- link ----

TEST(ProDiagnostics, Row01LinkLost) {
  ProDiagInput in = healthy();
  in.connected = false;
  in.board.link_up = false;
  in.data.link_age_ms = 400;
  auto es = once(in);
  EXPECT_STATUS(es["link"], ERROR, "no valid reply for 400 ms; motors held neutral");
  EXPECT_NE(val(es["link"], "action").find("USB cable"), std::string::npos);
  EXPECT_STATUS(es["odometry"], WARN, "odometry paused (link down)");
  for (const char *n : {"board", "drive_left", "drive_right", "flipper", "thermal", "battery", "controller"}) {
    EXPECT_EQ(es[n].level, STALE) << n << ": " << es[n].message;
  }
  expect_actions(es);
}

TEST(ProDiagnostics, Row02PortMissingOrClosed) {
  ProDiagInput in = healthy();
  in.device_exists = false;
  in.connected = false;
  auto es = once(in);
  EXPECT_STATUS(es["link"], ERROR, "/dev/rover-pro missing (udev rule? USB cable unplugged?");
  EXPECT_NE(val(es["link"], "action").find("ls -l /dev/rover-pro"), std::string::npos);
  in.device_exists = true;
  in.port_open = 0;
  in.port_losses = 2;
  es = once(in);
  EXPECT_STATUS(es["link"], ERROR, "closed after a hang-up (2 losses)");
  EXPECT_EQ(val(es["link"], "port_open"), "false");
}

TEST(ProDiagnostics, Row03BadFramesRate) {
  ProDiagnostics d;
  ProDiagInput in = healthy();
  Entries es;
  for (int i = 0; i <= 6; i++) {  // 3 s at 2 Hz, 12 bad frames/s
    in.now_s = 100 + 0.5 * i;
    in.data.rx_bad_frames = 6 * i;
    in.data.rx_valid_frames = 10000 + 100 * i;
    es = run(d, in);
  }
  EXPECT_STATUS(es["link"], WARN, "12.0 bad frames/s (checksum)");
  EXPECT_EQ(val(es["link"], "rx_bad_per_s"), "12.00");
  // the board's own counters (regs 94/96)
  ProDiagnostics d2;
  in = healthy();
  for (int i = 0; i <= 6; i++) {
    in.now_s = 100 + 0.5 * i;
    in.fw.uart_errors = 5 * i;
    in.fw.frame_rejects = 3 * i;
    es = run(d2, in);
  }
  EXPECT_STATUS(es["link"], WARN, "board sees 10.0 UART errors/s (reg 94)");
  EXPECT_TRUE(es["link"].has(WARN, "board rejects 6.0 frames/s"));
  // below the threshold: OK
  ProDiagnostics d3;
  in = healthy();
  for (int i = 0; i <= 6; i++) {
    in.now_s = 100 + 0.5 * i;
    in.data.rx_bad_frames = i / 2;
    es = run(d3, in);
  }
  EXPECT_EQ(es["link"].level, OK) << es["link"].message;
}

TEST(ProDiagnostics, Row03bDroppedSerialFrames) {
  ProDiagnostics d;  // default window 5 s
  ProDiagInput in = healthy();
  Entries es = run(d, in);
  EXPECT_EQ(es["link"].level, OK) << es["link"].message;
  EXPECT_EQ(val(es["link"], "tx_dropped_frames"), "0");
  EXPECT_EQ(val(es["link"], "tx_write_errors"), "0");
  EXPECT_EQ(val(es["link"], "tx_last_drop_s_ago"), "");
  // 4 frames dropped (full output buffer) between two updates: WARN with the total
  in.now_s = 100.5;
  in.tx_dropped = 4;
  es = run(d, in);
  EXPECT_STATUS(es["link"], WARN, "serial frames dropped in the last 5 s (4 in total, 0 failed writes)");
  EXPECT_STATUS(es["link"], WARN, "output buffer stayed full");
  EXPECT_FALSE(val(es["link"], "action").empty());
  EXPECT_EQ(val(es["link"], "tx_dropped_frames"), "4");
  EXPECT_EQ(val(es["link"], "tx_last_drop_s_ago"), "0.0");
  // no new drop: still WARN inside the window, OK after it; the total stays shown
  in.now_s = 104.0;
  es = run(d, in);
  EXPECT_EQ(es["link"].level, WARN) << es["link"].message;
  EXPECT_EQ(val(es["link"], "tx_last_drop_s_ago"), "3.5");
  in.now_s = 106.0;
  es = run(d, in);
  EXPECT_EQ(es["link"].level, OK) << es["link"].message;
  EXPECT_EQ(val(es["link"], "tx_dropped_frames"), "4");
  // a failed write is named as such
  in.now_s = 107.0;
  in.tx_dropped = 5;
  in.tx_write_errors = 1;
  es = run(d, in);
  EXPECT_STATUS(es["link"], WARN, "(5 in total, 1 failed writes): writing to the port failed");
  EXPECT_EQ(val(es["link"], "tx_write_errors"), "1");
  // drops already counted before the first update still show as recent
  ProDiagnostics d2;
  in = healthy();
  in.tx_dropped = 2;
  es = run(d2, in);
  EXPECT_STATUS(es["link"], WARN, "serial frames dropped");
  // a new port object (counters back at 0) is not a drop
  ProDiagnostics d3;
  in = healthy();
  in.tx_dropped = 7;
  run(d3, in);
  in.now_s = 110.0;
  in.tx_dropped = 0;
  es = run(d3, in);
  EXPECT_EQ(es["link"].level, OK) << es["link"].message;
  expect_actions(es);
}

TEST(ProDiagnostics, Row34SecondProgramOnThePort) {
  ProDiagInput in = healthy();
  in.port_users = {{1234, "python3", "python3 fw_tune.py --port /dev/rover-pro"}};
  auto es = once(in);
  EXPECT_STATUS(es["link"], ERROR, "/dev/rover-pro also opened by pid 1234 (python3 fw_tune.py");
  EXPECT_NE(val(es["link"], "action").find("stop the other program"), std::string::npos);
  EXPECT_EQ(val(es["link"], "other_port_users"), "1234 python3");
}

TEST(ProDiagnostics, Row34ProcScanFindsAnOpenPty) {
  int master = -1, slave = -1;
  char name[128];
  ASSERT_EQ(openpty(&master, &slave, name, nullptr, nullptr), 0);
  // a symlink like /dev/rover-pro
  const std::string link = std::string(::testing::TempDir()) + "rover-pro-diag-test";
  unlink(link.c_str());
  ASSERT_EQ(symlink(name, link.c_str()), 0);
  auto users = pro_port_users(link, -1);
  bool self = false;
  for (const auto &u : users) self = self || u.pid == getpid();
  EXPECT_TRUE(self) << "this process holds " << name;
  for (const auto &u : users) {
    if (u.pid == getpid()) {
      EXPECT_FALSE(u.comm.empty());
    }
  }
  users = pro_port_users(link, getpid());
  for (const auto &u : users) EXPECT_NE(u.pid, getpid());
  EXPECT_TRUE(pro_port_users("/nonexistent/rover-pro", -1).empty());
  unlink(link.c_str());
  close(master);
  close(slave);
}

// ---- board ----

TEST(ProDiagnostics, Row04BoardNotReady) {
  ProDiagInput in = healthy();
  in.board.ready = false;
  in.board.phase = ProBoardInfo::PHASE_BOOT;
  in.board.reason = "power bus bring-up (reg 154 0x0003)";
  auto es = once(in);
  EXPECT_STATUS(es["board"], ERROR, "board not ready (");
  EXPECT_STATUS(es["board"], ERROR, "power bus bring-up (reg 154 0x0003)), robot will not move");
  EXPECT_NE(val(es["board"], "action").find("cold boot"), std::string::npos);
  in.board.phase = ProBoardInfo::PHASE_JOB;
  in.board.reason = "parameter write";
  es = once(in);
  EXPECT_STATUS(es["board"], WARN, "firmware busy (parameter write), motors held neutral");
}

TEST(ProDiagnostics, Row05AbnormalResets) {
  ProDiagnostics d;
  ProDiagInput in = healthy();
  in.board.abnormal_resets = 2;
  in.board.last_trap = 0x0004;
  auto es = run(d, in);
  EXPECT_STATUS(es["board"], WARN, "2 watchdog/trap resets since power-up (last trap 0x0004)");
  in.board.abnormal_resets = 3;  // one more while running
  es = run(d, in);
  EXPECT_STATUS(es["board"], ERROR, "3 watchdog/trap resets since power-up");
  EXPECT_STATUS(es["board"], ERROR, "one while the driver was running");
  EXPECT_NE(val(es["board"], "action").find("capture a bag"), std::string::npos);
}

TEST(ProDiagnostics, Row35SystemClockJump) {
  ProDiagnostics d;
  ProDiagInput in = healthy();
  auto es = run(d, in);
  EXPECT_EQ(es["board"].level, OK);
  in.now_s += 0.5;
  in.wall_s += 0.5 + 14 * 60;  // NTP steps the clock 14 min forward
  es = run(d, in);
  EXPECT_STATUS(es["board"], WARN, "system clock jumped forward 14 min");
  EXPECT_EQ(val(es["board"], "clock_jumps"), "1");
  in.now_s += 61;
  in.wall_s += 61;
  es = run(d, in);
  EXPECT_EQ(es["board"].level, OK) << es["board"].message;
  EXPECT_EQ(val(es["board"], "clock_jumps"), "1");
  // ordinary drift is not a jump
  in.now_s += 0.5;
  in.wall_s += 0.5 + 0.01;
  es = run(d, in);
  EXPECT_EQ(val(es["board"], "clock_jumps"), "1");
}

// ---- firmware ----

TEST(ProDiagnostics, Row06UnknownOrUnidentifiedFirmware) {
  ProDiagInput in = healthy();
  in.fw.build_no = 10008;
  in.fw.family = ProFirmwareInfo::FAMILY_UNKNOWN;
  in.fw.motion_allowed = false;
  in.board.applicable = false;
  auto es = once(in);
  EXPECT_STATUS(es["firmware"], ERROR, "unknown firmware build 10008: motion blocked");
  EXPECT_NE(val(es["firmware"], "action").find("flash a supported firmware"), std::string::npos);
  EXPECT_STATUS(es["odometry"], WARN, "odometry paused (firmware");
  in.fw.override_used = true;
  in.fw.motion_allowed = true;
  es = once(in);
  EXPECT_STATUS(es["firmware"], WARN, "on the conservative profile");
  in = healthy();
  in.fw.state = ProFirmwareInfo::IDENTIFYING;
  in.fw.motion_allowed = false;
  es = once(in);
  EXPECT_STATUS(es["firmware"], WARN, "identifying the firmware");
  in.fw.overdue = true;
  in.fw.build_no = 0;
  es = once(in);
  EXPECT_STATUS(es["firmware"], ERROR, "firmware not identified (no reply to reg 40)");
  in = healthy();
  in.board.layout_error = "reg 102 layout 0x0999 is not supported: no parameter writes";
  es = once(in);
  EXPECT_STATUS(es["firmware"], ERROR, "layout 0x0999");
}

TEST(ProDiagnostics, Row07SettingsTable) {
  ProDiagInput in = healthy();
  in.board.param_status = ProBoardInfo::PS_CRC_FAIL | ProBoardInfo::PS_DIRTY;
  auto es = once(in);
  EXPECT_STATUS(es["firmware"], ERROR, "stored settings CRC_FAIL -> firmware defaults loaded");
  EXPECT_NE(val(es["firmware"], "action").find("save_firmware_params"), std::string::npos);
  for (long bit : {ProBoardInfo::PS_LAYOUT_FAIL, ProBoardInfo::PS_RANGE_FAIL, ProBoardInfo::PS_EE_FAIL,
                   ProBoardInfo::PS_GUARD}) {
    in.board.param_status = ProBoardInfo::PS_LOADED | bit;
    EXPECT_EQ(once(in)["firmware"].level, ERROR) << bit;
  }
  in.board.param_status = ProBoardInfo::PS_LOADED | ProBoardInfo::PS_SAVE_FAIL;
  EXPECT_STATUS(once(in)["firmware"], WARN, "last settings save failed");
  in.board.param_status = ProBoardInfo::PS_LOADED | ProBoardInfo::PS_MIGRATED;
  EXPECT_STATUS(once(in)["firmware"], OK, "settings migrated from an older table");
  // first boot after flashing (NO_TABLE | DIRTY) is normal
  in.board.param_status = ProBoardInfo::PS_NO_TABLE | ProBoardInfo::PS_DIRTY;
  EXPECT_EQ(once(in)["firmware"].level, OK);
  in = healthy();
  in.board.faults_live |= ProBoardInfo::LF_PARAM_FALLBACK;
  EXPECT_STATUS(once(in)["firmware"], ERROR, "PARAM_FALLBACK");
}

TEST(ProDiagnostics, Row08YamlNotOnTheBoard) {
  ProDiagInput in = healthy();
  in.board.sync_error = "fw.kp: board 150, config 180 (write refused: out of range)";
  auto es = once(in);
  EXPECT_STATUS(es["firmware"], ERROR, "fw.kp: board 150, config 180 (write refused: out of range)");
  EXPECT_NE(val(es["firmware"], "action").find("YAML"), std::string::npos);
}

// ---- controller ----

TEST(ProDiagnostics, Row09ControlModeNotActive) {
  ProDiagInput in = healthy();
  in.board.mode_requested = PRO_FIRMWARE_CLOSED_LOOP;
  in.board.mode_active = PRO_OPEN_LOOP;
  in.board.mode_error = "firmware_closed_loop requested, board in open loop (reg 100 bit 1 clear)";
  auto es = once(in);
  EXPECT_STATUS(es["controller"], ERROR, "firmware_closed_loop requested, board in open loop");
  EXPECT_EQ(val(es["controller"], "control_mode"), "firmware_closed_loop");
  EXPECT_EQ(val(es["controller"], "control_mode_active"), "open_loop");
}

TEST(ProDiagnostics, Row10OpenLoopAndRow36Nav2) {
  ProDiagInput in = healthy();
  in.board.mode_requested = in.board.mode_active = PRO_OPEN_LOOP;
  auto es = once(in);
  EXPECT_STATUS(es["controller"], WARN, "speed not regulated");
  EXPECT_EQ(val(es["controller"], "speed_regulated"), "false");
  in.nav2_publishers = {"/controller_server"};
  es = once(in);
  EXPECT_STATUS(es["controller"], WARN, "Nav2 (/controller_server) commanding in open_loop");
  EXPECT_NE(val(es["controller"], "action").find("firmware_closed_loop"), std::string::npos);
  // Nav2 in a closed loop is fine
  in.board.mode_requested = in.board.mode_active = PRO_FIRMWARE_CLOSED_LOOP;
  EXPECT_EQ(once(in)["controller"].level, OK);
}

TEST(ProDiagnostics, StallHoldAndLoopSlowAreControllerWarnings) {
  ProDiagInput in = healthy();
  in.stall_hold = true;
  EXPECT_STATUS(once(in)["controller"], WARN, "stopped after a track stall");
  in = healthy();
  in.board.faults_live |= ProBoardInfo::LF_LOOP_SLOW;
  EXPECT_STATUS(once(in)["controller"], WARN, "LOOP_SLOW");
}

// ---- drives ----

TEST(ProDiagnostics, Row11SpeedNotTracking) {
  ProDiagInput in = healthy();
  in.tracking_active = true;
  in.side[0].commanded = 0.5;
  in.side[0].measured = 0.325;
  in.side[0].error = -0.175;
  in.side[0].tracking = true;
  in.side[0].tracking_s = 1.2;
  auto es = once(in);
  EXPECT_STATUS(es["drive_left"], WARN, "left 35 % below command for 1.2 s");
  EXPECT_EQ(es["drive_right"].level, OK);
  EXPECT_EQ(val(es["drive_left"], "tracking"), "true");
}

TEST(ProDiagnostics, Row12TrackStalled) {
  ProDiagInput in = healthy();
  in.tracking_active = true;
  in.side[1].commanded = 0.2;
  in.side[1].measured = 0.0;
  in.side[1].stall = true;
  in.side[1].stall_s = 1.5;
  auto es = once(in);
  EXPECT_STATUS(es["drive_right"], WARN, "right track not moving for 1.5 s at 0.20 m/s commanded");
  EXPECT_NE(val(es["drive_right"], "action").find("obstacle"), std::string::npos);
  in.stall_stop = true;
  EXPECT_STATUS(once(in)["drive_right"], ERROR, "stopped (stall_action stop)");
}

TEST(ProDiagnostics, Row13SaturationNeedsDuration) {
  ProDiagnostics d;
  ProDiagInput in = healthy();
  in.board.faults_live |= ProBoardInfo::LF_SAT_L;
  auto es = run(d, in);
  EXPECT_EQ(es["drive_left"].level, OK) << "a moment at the limit is normal";
  EXPECT_EQ(val(es["drive_left"], "saturated"), "true");
  in.now_s += 1.2;
  es = run(d, in);
  EXPECT_STATUS(es["drive_left"], WARN, "left effort at limit for 1.2 s");
  in.board.faults_live &= ~ProBoardInfo::LF_SAT_L;
  in.now_s += 0.5;
  es = run(d, in);
  EXPECT_EQ(es["drive_left"].level, OK);
  EXPECT_EQ(val(es["drive_left"], "saturated_s"), "0.00");
}

TEST(ProDiagnostics, Row14TachFaultPerSide) {
  ProDiagInput in = healthy();
  in.board.faults_live |= ProBoardInfo::LF_TACH_R;
  auto es = once(in);
  EXPECT_STATUS(es["drive_right"], ERROR, "right tach lost, running on feedforward");
  EXPECT_NE(val(es["drive_right"], "action").find("right motor connector"), std::string::npos);
  EXPECT_EQ(es["drive_left"].level, OK);
  in = healthy();
  in.board.faults_live |= ProBoardInfo::LF_BAD_PERIOD_L;
  EXPECT_STATUS(once(in)["drive_left"], ERROR, "left tach period invalid");
  // bits are not read without the loop telemetry capability
  in.board.caps2 = 0x0001;
  EXPECT_EQ(once(in)["drive_left"].level, OK);
}

TEST(ProDiagnostics, Row15CurrentLimitAndRow16NotReported) {
  ProDiagInput in = healthy();
  in.data.motor1_current = 612;
  in.board.faults_live |= ProBoardInfo::LF_ILIM_L;
  auto es = once(in);
  EXPECT_STATUS(es["drive_left"], WARN, "left motor current limit active (raw current 612)");
  EXPECT_EQ(val(es["drive_left"], "current_raw"), "612");
  // row 16: no FF register before FW 20008, but the key says so
  EXPECT_NE(val(es["drive_left"], "motor_driver_fault").find("not reported"), std::string::npos);
}

// ---- flipper ----

TEST(ProDiagnostics, FlipperPotMath) {
  ProFlipperPots p = pro_flipper_pots(400, 1023 - 233);
  EXPECT_TRUE(p.valid[0]);
  EXPECT_TRUE(p.valid[1]);
  EXPECT_NEAR(p.angle[0], 88.8, 0.2);
  EXPECT_NEAR(p.angle[1], 89.3, 0.2);
  EXPECT_LT(p.disagreement, 1.0);
  // both pots pinned at 5..9 counts (shared pot supply or connector fault)
  p = pro_flipper_pots(5, 9);
  EXPECT_FALSE(p.valid[0]);
  EXPECT_FALSE(p.valid[1]);
  EXPECT_LT(p.disagreement, 0);
}

TEST(ProDiagnostics, Row25FlipperAngleInvalid) {
  ProDiagInput in = healthy();
  in.data.motor3_angle = 65535;
  in.data.motor3_sensor1 = 5;
  in.data.motor3_sensor2 = 9;
  auto es = once(in);
  EXPECT_STATUS(es["flipper"], ERROR, "flipper angle invalid (POT1 5, POT2 9)");
  EXPECT_STATUS(es["flipper"], ERROR, "pot supply or connector?");
  EXPECT_EQ(val(es["flipper"], "angle_deg"), "invalid (65535)");
  // one pot out of range
  in = healthy();
  in.data.motor3_sensor2 = 1018;
  EXPECT_STATUS(once(in)["flipper"], WARN, "flipper POT2 out of range (1018)");
  // both in range but 50 deg apart (a slipped coupler)
  in = healthy();
  in.data.motor3_sensor2 = 1023 - 77;  // POT2 alone: 38 deg
  EXPECT_STATUS(once(in)["flipper"], WARN, "flipper pots disagree by 50 deg");
}

TEST(ProDiagnostics, Row26FlipperCommandedButNotMoving) {
  ProDiagnostics d;
  ProDiagInput in = healthy();
  in.flipper_cmd = 45;
  auto es = run(d, in);
  EXPECT_EQ(es["flipper"].level, OK);
  in.now_s += 1.0;
  es = run(d, in);
  EXPECT_EQ(es["flipper"].level, OK);
  in.now_s += 1.2;
  es = run(d, in);
  EXPECT_STATUS(es["flipper"], WARN, "flipper commanded 45 but angle unchanged at 89 deg for 2.2 s");
  EXPECT_NE(val(es["flipper"], "action").find("coupler"), std::string::npos);
  // it moves: the clock restarts
  in.data.motor3_angle = 95;
  in.now_s += 0.5;
  EXPECT_EQ(run(d, in)["flipper"].level, OK);
  // a command below the stall effort is not judged
  ProDiagnostics d2;
  in = healthy();
  in.flipper_cmd = 10;
  run(d2, in);
  in.now_s += 5;
  EXPECT_EQ(run(d2, in)["flipper"].level, OK);
}

TEST(ProDiagnostics, Row27FlipperNotCalibratedIsInformation) {
  ProDiagInput in = healthy();
  in.board.flipper_offset = 0x8000;
  auto es = once(in);
  EXPECT_STATUS(es["flipper"], OK, "flipper offset not calibrated (raw angle)");
  EXPECT_EQ(val(es["flipper"], "offset_deg"), "not calibrated");
}

// ---- battery ----

TEST(ProDiagnostics, Row17BatteryOvercurrent) {
  ProDiagnostics d;
  ProDiagInput in = healthy();
  run(d, in);
  in.now_s += 0.5;
  in.board.oc_trips = 3;
  in.board.oc_context_valid = true;
  in.board.oc_last = 0x0102;  // side A, drive mode 2
  in.board.oc_effort[0] = 700;
  in.board.oc_effort[1] = -650;
  auto es = run(d, in);
  EXPECT_STATUS(es["battery"], WARN, "battery overcurrent trip #3 (side A");
  EXPECT_NE(val(es["battery"], "action").find("reduce acceleration"), std::string::npos);
  in.board.oc_backoff = ProBoardInfo::OC_LATCHED;
  es = run(d, in);
  EXPECT_STATUS(es["battery"], ERROR, "battery overcurrent latched");
  EXPECT_NE(val(es["battery"], "action").find("send zero velocity"), std::string::npos);
  EXPECT_EQ(val(es["battery"], "oc_latched"), "true");
}

TEST(ProDiagnostics, Row18to21BatteryKeysAndLowVoltageFlag) {
  ProDiagInput in = healthy();
  auto es = once(in);
  EXPECT_EQ(val(es["battery"], "voltage_decode"), "<missing>");  // now the calibrated voltages
  in.board.faults_live |= ProBoardInfo::LF_LOW_VOLTAGE;
  EXPECT_STATUS(once(in)["battery"], WARN, "board reports low battery voltage");
}

TEST(ProDiagnostics, BatterySectionVoltagesUseTheCalibration) {
  ProDiagInput in = healthy();
  // not read yet: empty
  auto es = once(in);
  EXPECT_EQ(val(es["battery"], "battery_a_volts"), "");
  EXPECT_EQ(val(es["battery"], "battery_b_counts"), "");
  EXPECT_EQ(val(es["battery"], "battery_volts_per_count_a"), "0.01724");
  EXPECT_EQ(val(es["battery"], "battery_volts_per_count_b"), "0.01719");
  in.data.pro_battery_counts[0] = 944;
  in.data.pro_battery_counts[1] = 950;
  es = once(in);
  EXPECT_EQ(val(es["battery"], "battery_a_counts"), "944");
  EXPECT_EQ(val(es["battery"], "battery_a_volts"), "16.27");  // 944 x 17.24 mV
  EXPECT_EQ(val(es["battery"], "battery_b_volts"), "16.33");  // 950 x 17.19 mV
  // the driver's parameters
  in.battery_calibration.volts_per_count[0] = 0.01708;
  in.battery_calibration.volts_per_count[1] = 0.01750;
  es = once(in);
  EXPECT_EQ(val(es["battery"], "battery_a_volts"), "16.12");
  EXPECT_EQ(val(es["battery"], "battery_b_volts"), "16.62");
  EXPECT_EQ(val(es["battery"], "battery_volts_per_count_b"), "0.01750");
}

TEST(ProDiagnostics, BatteryDockState) {
  ProDiagInput in = healthy();
  // reg 38 never read: empty
  auto es = once(in);
  EXPECT_EQ(val(es["battery"], "on_dock_charging"), "");
  EXPECT_EQ(val(es["battery"], "charger_state_raw"), "");
  // reg 38 reads 0: the board has not read the charger yet, unknown as in
  // BatteryState (power_supply_status UNKNOWN), not "off the dock"
  in.data.pro_charger_state = 0;
  in.data.pro_charger_fresh = true;
  es = once(in);
  EXPECT_EQ(val(es["battery"], "on_dock_charging"), "");
  EXPECT_EQ(val(es["battery"], "charger_state_raw"), "0x0000");
  EXPECT_EQ(es["battery"].message.find("on the dock"), std::string::npos) << es["battery"].message;
  // on the dock: an OK note, not a warning
  in.data.pro_charger_state = 0xDADA;
  es = once(in);
  EXPECT_EQ(val(es["battery"], "on_dock_charging"), "true");
  EXPECT_EQ(val(es["battery"], "charger_state_raw"), "0xdada");
  EXPECT_STATUS(es["battery"], OK, "on the dock, charging");
  // off the dock on the robot: 0xFFFF (no charger device)
  in.data.pro_charger_state = 0xFFFF;
  es = once(in);
  EXPECT_EQ(val(es["battery"], "on_dock_charging"), "false");
  EXPECT_EQ(val(es["battery"], "charger_state_raw"), "0xffff");
  in.data.pro_charger_state = 0xDADA;
  // an old reading: the raw value stays, the state is not claimed
  in.data.pro_charger_fresh = false;
  es = once(in);
  EXPECT_EQ(val(es["battery"], "on_dock_charging"), "");
  EXPECT_EQ(val(es["battery"], "charger_state_raw"), "0xdada");
}

TEST(ProDiagnostics, Row20PackSmbusErrors) {
  ProDiagnostics d;
  ProDiagInput in = healthy();
  run(d, in);
  in.now_s += 1;
  in.board.i2c2_job[3] = (1 << 8) | 14;  // 1 timeout, 14 NACKs
  auto es = run(d, in);
  EXPECT_STATUS(es["battery"], WARN, "battery A SMBus: 1 timeouts, 14 NACK/collision errors");
  EXPECT_NE(val(es["battery"], "action").find("pack"), std::string::npos);
  EXPECT_EQ(es["thermal"].level, OK) << "the battery job belongs to the battery status";
}

// ---- thermal ----

TEST(ProDiagnostics, Row22OverTemperature) {
  ProDiagInput in = healthy();
  in.board.temp[0] = 52;
  in.board.fan_duty = 240;
  auto es = once(in);
  EXPECT_STATUS(es["thermal"], WARN, "board 52 deg C");
  EXPECT_STATUS(es["thermal"], WARN, "fan 100 %");
  in.board.temp[1] = 57;
  EXPECT_EQ(once(in)["thermal"].level, ERROR);
}

TEST(ProDiagnostics, Row23FanNotResponding) {
  ProDiagnostics d;
  ProDiagInput in = healthy();
  in.board.fan_status = 0x001E | (60 << 8);  // manual 120/240 = 50 %
  in.board.fan_duty = 0;
  for (int i = 0; i <= 22; i++) {
    in.now_s = 100 + 0.5 * i;
    run(d, in);
  }
  auto es = run(d, in);
  EXPECT_STATUS(es["thermal"], ERROR, "fan commanded 50 %, chip stuck at 0 %");
  EXPECT_NE(val(es["thermal"], "action").find("fan connector"), std::string::npos);
}

TEST(ProDiagnostics, Row24TemperatureSensorMissing) {
  ProDiagInput in = healthy();
  in.board.temp[1] = 0xFF;
  auto es = once(in);
  EXPECT_STATUS(es["thermal"], WARN, "temperature 2 not readable (not fitted?)");
  EXPECT_EQ(val(es["thermal"], "temperature_2_c"), "not readable");
  // the fan chip's I2C2 jobs go to the thermal status
  ProDiagnostics d;
  in = healthy();
  run(d, in);
  in.now_s += 1;
  in.board.i2c2_job[1] = 3;
  EXPECT_STATUS(run(d, in)["thermal"], WARN, "temperature 2: 0 timeouts, 3 NACK");
}

TEST(ProDiagnostics, OlderFirmwareHasNoThermalOrBatteryRegisters) {
  ProDiagInput in = healthy();
  in.board.caps2 = 0x01FF;  // 20006
  auto es = once(in);
  EXPECT_STATUS(es["thermal"], OK, "no temperature sensors on this firmware");
  EXPECT_STATUS(es["battery"], OK, "no battery protection registers");
}

// ---- safety ----

TEST(ProDiagnostics, Row28SoftEstop) {
  ProDiagInput in = healthy();
  in.estop = true;
  in.halted = true;
  in.data.motion_blocked = MOTION_SOFT_ESTOP;
  auto es = once(in);
  EXPECT_STATUS(es["safety"], WARN, "soft e-stop active (Cross); release with Circle, sticks centred");
  EXPECT_EQ(val(es["safety"], "motion_blocked_by"), "soft_estop");
}

TEST(ProDiagnostics, Row29CmdVelTimeoutIsInformation) {
  ProDiagInput in = healthy();
  in.halted = true;
  in.cmd_age_s = 2.4;
  auto es = once(in);
  EXPECT_STATUS(es["safety"], OK, "no velocity command for 2.4 s -> halted (timeout 0.3 s)");
}

TEST(ProDiagnostics, Row30WaitingForRelease) {
  ProDiagInput in = healthy();
  in.awaiting_release = true;
  auto es = once(in);
  EXPECT_STATUS(es["safety"], WARN, "release refused: centre the sticks");
  EXPECT_NE(val(es["safety"], "action").find("centre the sticks"), std::string::npos);
}

TEST(ProDiagnostics, WaitingForZeroAfterLinkRecovery) {
  ProDiagInput in = healthy();
  EXPECT_EQ(val(once(in)["safety"], "awaiting_zero_after_recovery"), "false");
  in.awaiting_zero_after_recovery = true;
  auto es = once(in);
  EXPECT_STATUS(es["safety"], WARN, "waiting for a zero command after link recovery");
  EXPECT_EQ(val(es["safety"], "awaiting_zero_after_recovery"), "true");
}

// ---- teleop ----

TEST(ProDiagnostics, Row31PadDisconnectedOrLow) {
  ProDiagInput in = healthy();
  in.teleop.joystick_devices = 0;
  in.teleop.pad_battery_pct = -1;
  EXPECT_STATUS(once(in)["teleop"], WARN, "pad not connected");
  in = healthy();
  in.teleop.pad_battery_pct = 15;
  EXPECT_STATUS(once(in)["teleop"], WARN, "pad battery 15 %");
  in.teleop.pad_battery_status = "Charging";
  EXPECT_EQ(once(in)["teleop"].level, OK);
  in = healthy();
  in.teleop.joy_publishers = 0;
  in.teleop.joystick_devices = 0;
  EXPECT_STATUS(once(in)["teleop"], OK, "pad not in use");
}

TEST(ProDiagnostics, Row31PadFromSysfs) {
  const std::string root = std::string(::testing::TempDir()) + "pro_diag_sys";
  EXPECT_EQ(std::system(("rm -rf " + root).c_str()), 0);
  ASSERT_EQ(std::system(("mkdir -p " + root + "/class/input/js0 " + root + "/class/input/event3 " + root +
                         "/class/power_supply/ps-controller-battery-aa:bb").c_str()),
            0);
  std::ofstream(root + "/class/power_supply/ps-controller-battery-aa:bb/capacity") << "15\n";
  std::ofstream(root + "/class/power_supply/ps-controller-battery-aa:bb/status") << "Discharging\n";
  ProTeleopInfo t;
  pro_read_pad(t, root);
  EXPECT_EQ(t.joystick_devices, 1);
  EXPECT_EQ(t.pad_battery_pct, 15);
  EXPECT_EQ(t.pad_battery_status, "Discharging");
  EXPECT_EQ(std::system(("rm -rf " + root + "/class/input/js0 " + root + "/class/power_supply").c_str()), 0);
  pro_read_pad(t, root);
  EXPECT_EQ(t.joystick_devices, 0);
  EXPECT_EQ(t.pad_battery_pct, -1);
  EXPECT_EQ(std::system(("rm -rf " + root).c_str()), 0);
}

// ---- odometry ----

TEST(ProDiagnostics, Row32OdometryStale) {
  ProDiagInput in = healthy();
  in.odom_stale_rpm_run = 3;
  in.data.rpm_age_ms = 240;
  in.data.rpm_fresh = false;
  auto es = once(in);
  EXPECT_STATUS(es["odometry"], WARN, "odometry paused: wheel RPM 240 ms old (limit 105 ms)");
  // the publish rate is measured
  ProDiagnostics d;
  in = healthy();
  for (int i = 0; i <= 4; i++) {
    in.now_s = 100 + 0.5 * i;
    in.odom_published = 15 * i;
    es = run(d, in);
  }
  EXPECT_EQ(val(es["odometry"], "publish_hz"), "30.0");
}

// ---- polling ----

TEST(ProDiagnostics, Row33PollingBelowTarget) {
  ProDiagnostics d;
  ProDiagInput in = healthy();
  Entries es;
  for (int i = 0; i <= 12; i++) {  // 6 s
    in.now_s = 100 + 0.5 * i;
    in.poll = {{2, ProPollScheduler::GROUP_RPM, 30.0, static_cast<unsigned long>(6 * i)},
               {4, ProPollScheduler::GROUP_RPM, 30.0, static_cast<unsigned long>(15 * i)},
               {46, ProPollScheduler::GROUP_FLIPPER, 10.0, static_cast<unsigned long>(5 * i)}};
    es = run(d, in);
  }
  EXPECT_STATUS(es["polling"], WARN, "RPM 12.0 Hz (target 30.0, reg 2)");
  EXPECT_EQ(val(es["polling"], "poll_rpm_hz"), "12.0");
  EXPECT_EQ(val(es["polling"], "poll_flipper_hz"), "10.0");
  EXPECT_FALSE(es["polling"].has(WARN, "flipper"));
  // a link loss restarts the measurement instead of reporting it as slow polling
  in.connected = false;
  in.now_s += 0.5;
  es = run(d, in);
  EXPECT_FALSE(es["polling"].has(WARN, "RPM"));
}

TEST(ProDiagnostics, ConfigValidation) {
  ProDiagConfig c;
  c.poll_min_ratio = -1;
  c.flipper_stall_s = std::nan("");
  auto lines = c.validate();
  EXPECT_EQ(lines.size(), 2u);
  EXPECT_DOUBLE_EQ(c.poll_min_ratio, ProDiagConfig().poll_min_ratio);
  EXPECT_DOUBLE_EQ(c.flipper_stall_s, ProDiagConfig().flipper_stall_s);
}

// ---- driver bug fixes 2026-11-25 ----

TEST(ProDiagnostics, BatteryOkMessageAgreesWithTheTripCount) {
  ProDiagnostics d;
  ProDiagInput in = healthy();
  EXPECT_STATUS(run(d, in)["battery"], OK, "ok, no overcurrent trip since the board started");
  for (long trips = 1; trips <= 4; trips++) {
    in.now_s += 1;
    in.board.oc_trips = trips;
    run(d, in);
  }
  in.now_s += 60;  // the trip warning is over
  in.board.oc_since_s = 61;
  auto es = run(d, in);
  EXPECT_STATUS(es["battery"], OK, "4 overcurrent trips since the driver started");
  EXPECT_EQ(es["battery"].message.find("no overcurrent trip"), std::string::npos) << es["battery"].message;
  EXPECT_EQ(val(es["battery"], "oc_trips_seen_by_driver"), "4");
  // a driver started after the trips
  EXPECT_STATUS(once(in)["battery"], OK,
                "no overcurrent trip since the driver started, but 4 since the board started");
}

TEST(ProDiagnostics, I2c2BusStuckIsAThermalError) {
  ProDiagnostics d;
  ProDiagInput in = healthy();
  long tx = 21000;
  for (int i = 0; i < 6; i++) {  // healthy: reg 203 moves
    in.now_s += 1;
    in.board.i2c2_transactions = tx += 35;
    in.board.i2c2_tx_reads++;
    auto es = run(d, in);
    EXPECT_EQ(es["thermal"].level, OK) << es["thermal"].message;
    EXPECT_EQ(val(es["thermal"], "i2c2_bus_stuck"), "false");
  }
  Entries es;
  for (int i = 0; i < 7; i++) {  // frozen, every job failing
    in.now_s += 1;
    in.board.i2c2_tx_reads++;
    for (auto &j : in.board.i2c2_job) j = std::min(255L, j + 9);
    in.board.temp[0] = in.board.temp[1] = 0xFF;
    in.board.fan_duty = 0xFF;
    es = run(d, in);
  }
  EXPECT_STATUS(es["thermal"], ERROR, "I2C2 bus stuck");
  EXPECT_EQ(val(es["thermal"], "action"), "power cycle the main switch; a soft reset does not clear it");
  EXPECT_EQ(val(es["thermal"], "i2c2_bus_stuck"), "true");
  EXPECT_EQ(val(es["thermal"], "i2c2_transactions"), std::to_string(tx));
  // battery A's SOC is its last value on a dead bus: not used
  EXPECT_NE(val(es["battery"], "percentage_source"), "smbus_soc_a+b");
  expect_actions(es);
}

TEST(ProDiagnostics, BatteryPercentageSourceIsReported) {
  ProDiagnostics d;
  ProDiagInput in = healthy();
  auto es = run(d, in);
  EXPECT_EQ(val(es["battery"], "percentage_source"), "voltage_reg24");
  EXPECT_NE(es["battery"].message.find("percentage from the voltage map"), std::string::npos)
      << es["battery"].message;
  in.board.soc[0] = 82;
  in.board.soc[1] = 79;
  in.board.soc_age_ms[0] = in.board.soc_age_ms[1] = 300;
  in.now_s += 1;
  es = run(d, in);
  EXPECT_STATUS(es["battery"], OK, "percentage from SMBus SOC");
  EXPECT_EQ(val(es["battery"], "percentage_source"), "smbus_soc_a+b");
  EXPECT_EQ(val(es["battery"], "soc_a_pct"), "82");
  EXPECT_EQ(val(es["battery"], "soc_b_pct"), "79");
  EXPECT_EQ(val(es["battery"], "percentage_detail"), "SMBus SOC: A 82 %, B 79 % (mean 80 %)");
  in.board.soc[1] = 0xFFFF;  // battery B NACKs
  in.now_s += 1;
  es = run(d, in);
  EXPECT_EQ(val(es["battery"], "percentage_source"), "smbus_soc_a");
  EXPECT_EQ(val(es["battery"], "soc_b_pct"), "");
}

// ---- FW 20009 ----

namespace {

ProDiagInput healthy_20009() {
  ProDiagInput in = healthy();
  in.fw.build_no = 20009;
  ProBoardInfo &b = in.board;
  b.caps2 = 0x3FFF;
  b.layout = 0x0130;
  b.param_count = 48;
  for (int i = 0; i < PRO_FW_PARAM_COUNT; i++) b.value[i] = RoverRobotics::PRO_FW_PARAMS[i].def;
  RoverRobotics::ProFw20009 &f = b.fw9;
  f.present = true;
  f.dir[0] = f.dir[1] = 0;
  f.kicks = 0;
  f.fan_boot = 0x210F;          // ran, chip, burst, profile; 1 retry
  f.i2c2_clears = 0;
  f.i2c2_bus = 0x0003;          // both lines high
  f.i2c2_errors = 0;
  f.i2c2_timeouts = 0;
  f.power_bus = 0x0015;         // BT-70791C on bus A
  const char *name = "\x09" "BT-70791C";
  for (int i = 0; i < 5; i++) {
    f.name_a[i] = static_cast<uint8_t>(name[2 * i]) | (static_cast<uint8_t>(name[2 * i + 1]) << 8);
    f.name_b[i] = 0;
  }
  f.thermal = 0;                // derate off
  f.thermal_t = 0x1F1F;
  f.a3930 = 0x1000;             // sampled, nothing changed
  f.a3930_changes = 0;
  f.bil = 0;
  f.bil_count = 0;
  f.oc_trace = 0;
  f.oc_trace_max = 0;
  f.hook = 0;
  f.ff_scale = 1000;
  f.probe[0] = f.probe[1] = 0;
  f.flip_reversals = 0;
  f.loop_samples = 100;
  f.lowv = 1000;                // derate off, voltage ok
  f.fan_tach = 0x1314;          // tach 0x14, rotation 3 s into the boot burst
  return in;
}

}  // namespace

TEST(ProDiagnostics, Fw20009HealthyIsOkWithTheNewKeys) {
  const Entries es = once(healthy_20009());
  for (const auto &kv : es) {
    if (kv.first == "teleop" || kv.first == "polling" || kv.first == "odometry") continue;
    EXPECT_NE(kv.second.level, ERROR) << kv.first << ": " << kv.second.message;
  }
  EXPECT_EQ(es.at("thermal").level, OK) << es.at("thermal").message;
  EXPECT_EQ(es.at("battery").level, OK) << es.at("battery").message;
  EXPECT_EQ(val(es.at("thermal"), "fan_startup"), "ran|chip|burst|profile");
  EXPECT_EQ(val(es.at("thermal"), "fan_startup_retries"), "1");
  EXPECT_EQ(val(es.at("thermal"), "fan_late_burst"), "not run");
  EXPECT_EQ(val(es.at("battery"), "boot_power_bus_path"), "BT-70791C");
  EXPECT_EQ(val(es.at("battery"), "boot_battery_name_a"), "BT-70791C");
  EXPECT_EQ(val(es.at("battery"), "test_hook"), "locked");
  // the FW 20009 default CL_FLAGS 15: bits 0..3
  EXPECT_EQ(val(es.at("controller"), "cl_flags"), "15");
  EXPECT_EQ(val(es.at("controller"), "cl_flags_bits"),
            "slew_integration|start_without_p|stick|dir_glitch");
  EXPECT_EQ(val(es.at("controller"), "loop_samples_per_s"), "100");
  EXPECT_EQ(val(es.at("drive_left"), "diro_changes"), "0");
  EXPECT_EQ(val(es.at("drive_right"), "breakaway_kicks"), "0");
  EXPECT_EQ(val(es.at("battery"), "lowv_derate"), "off");
  EXPECT_EQ(val(es.at("battery"), "lowv_state"), "ok");
  EXPECT_EQ(val(es.at("thermal"), "fan_rotation"), "spinning");
  EXPECT_EQ(val(es.at("thermal"), "fan_boot_rotation_s"), "3");
  expect_actions(es);
}

TEST(ProDiagnostics, Fw20009LowVoltageDerate) {
  ProDiagInput in = healthy_20009();
  in.board.fw9.lowv = (1 << 10) | (1 << 11) | (1 << 14) | 700;  // enabled, derating, below 13.2 V
  Entries es = once(in);
  EXPECT_STATUS(es.at("battery"), WARN, "drive capped at 700 (low-voltage derate)");
  EXPECT_EQ(val(es.at("battery"), "lowv_derate"), "derating");
  EXPECT_EQ(val(es.at("battery"), "lowv_cap_duty"), "700");
  in.board.fw9.lowv = (1 << 13) | (1 << 14) | 1000;  // off, but below the floor
  es = once(in);
  EXPECT_STATUS(es.at("battery"), WARN, "low battery (below 12.4 V per section)");
  EXPECT_EQ(val(es.at("battery"), "lowv_state"), "below_floor");
  expect_actions(es);
}

TEST(ProDiagnostics, Fw20009FanRotation) {
  ProDiagInput in = healthy_20009();
  in.board.fw9.fan_tach = 0x1000 | 0x2000 | 0x0F00 | 0xFF;  // seen once, now NOT spinning
  Entries es = once(in);
  EXPECT_STATUS(es.at("thermal"), ERROR, "fan NOT spinning");
  EXPECT_EQ(val(es.at("thermal"), "fan_rotation"), "NOT_SPINNING");
  in.board.fw9.fan_tach = 0x4000 | 0x0F00 | 0xFF;           // tach unavailable (robot case)
  es = once(in);
  EXPECT_EQ(es.at("thermal").level, OK) << es.at("thermal").message;   // not a fault
  EXPECT_NE(es.at("thermal").message.find("fan speed reading unavailable"), std::string::npos)
      << es.at("thermal").message;
  EXPECT_EQ(val(es.at("thermal"), "fan_rotation"), "tach_unavailable");
  EXPECT_EQ(val(es.at("thermal"), "fan_boot_rotation_s"), "");
  in.board.fw9.fan_tach = 0x0F00;                           // tach 0: not measuring
  es = once(in);
  EXPECT_EQ(es.at("thermal").level, OK) << es.at("thermal").message;
  EXPECT_EQ(val(es.at("thermal"), "fan_rotation"), "unknown");
  EXPECT_EQ(val(es.at("thermal"), "fan_boot_rotation_s"), "");
  expect_actions(es);
  // MAX6615 reg 0x1C shown raw (D0..D5), empty when not read
  EXPECT_EQ(val(es.at("thermal"), "fan_chip_reg1c"), "");
  in.board.fw9.fan_reg1c = 0x30;
  es = once(in);
  EXPECT_EQ(val(es.at("thermal"), "fan_chip_reg1c"), "0x30");
}

TEST(ProDiagnostics, Fw20009NewKeysAbsentOnOlderFirmware) {
  const Entries es = once(healthy());
  EXPECT_EQ(val(es.at("thermal"), "fan_startup"), "<missing>");
  EXPECT_EQ(val(es.at("drive_left"), "diro_changes"), "<missing>");
  EXPECT_EQ(val(es.at("battery"), "boot_power_bus_path"), "<missing>");
}

TEST(ProDiagnostics, Fw20009FanStartupFailedAndFanChipLost) {
  ProDiagInput in = healthy_20009();
  in.board.fw9.fan_boot = 0x0013;  // ran, chip, FAILED
  Entries es = once(in);
  EXPECT_STATUS(es.at("thermal"), ERROR, "fan start-up failed");
  in = healthy_20009();
  in.board.fw9.fan_boot = 0x002F;  // MISMATCH
  es = once(in);
  EXPECT_STATUS(es.at("thermal"), WARN, "read back differently");
  in = healthy_20009();
  in.board.fw9.i2c2_bus = 0x0200 | 0x0004;  // fan chip lost, SDA stuck
  es = once(in);
  EXPECT_STATUS(es.at("thermal"), ERROR, "fan controller unreachable");
  EXPECT_TRUE(es.at("thermal").has(WARN, "SDA line still low"));
  expect_actions(es);
}

TEST(ProDiagnostics, Fw20009ThermalDerate) {
  ProDiagInput in = healthy_20009();
  in.board.fw9.thermal = (1 << 11) | (1 << 12) | 750;
  in.board.fw9.thermal_t = 0x4040;  // 64 deg C
  Entries es = once(in);
  EXPECT_STATUS(es.at("thermal"), WARN, "drive power limited to 75 % (board 64 deg C)");
  in.board.fw9.thermal = (1 << 11) | (1 << 13) | 750;
  es = once(in);
  EXPECT_STATUS(es.at("thermal"), ERROR, "thermal derate blind");
}

TEST(ProDiagnostics, Fw20009BatteryBootSoftLimitAndTestHook) {
  ProDiagInput in = healthy_20009();
  in.board.fw9.power_bus = 0x0007;  // unknown battery
  Entries es = once(in);
  EXPECT_STATUS(es.at("battery"), WARN, "battery not recognised at boot");
  in = healthy_20009();
  in.board.fw9.bil = (1 << 11) | (1 << 12) | 410;
  in.board.fw9.oc_trace_max = 9;
  es = once(in);
  EXPECT_TRUE(es.at("battery").has(WARN, "soft limit active (drive capped at 410)"));
  EXPECT_TRUE(es.at("battery").has(WARN, "close to a battery trip"));
  EXPECT_EQ(val(es.at("battery"), "soft_limit"), "limiting");
  in = healthy_20009();
  in.board.fw9.hook = 1 | (2 << 2);  // unlocked, 2 injections
  in.board.oc_trips = 1;
  in.board.oc_context_valid = true;
  in.board.oc_last = 0x0002;  // drive mode 2, neither side over the level
  es = once(in);
  EXPECT_TRUE(es.at("battery").has(WARN, "test hook UNLOCKED"));
  EXPECT_TRUE(es.at("battery").has(WARN, "injected by the test hook"));
  EXPECT_EQ(val(es.at("battery"), "last_trip_injected"), "true");
  EXPECT_EQ(val(es.at("battery"), "test_hook_injections"), "2");
  expect_actions(es);
}

TEST(ProDiagnostics, Fw20009ControllerA3930VoltageFfAndLoopRate) {
  ProDiagInput in = healthy_20009();
  in.board.fw9.a3930 = 0x1000 | 0x0400;  // M2 FF1 left its reference
  in.board.fw9.ff_scale = (1 << 12) | (1 << 13) | 1250;  // enabled, clamped
  in.board.value[45] = 3 | RoverRobotics::PRO_CL_TIMER4_SCHED;
  in.board.fw9.loop_samples = 90;
  const Entries es = once(in);
  const ProDiagEntry &c = es.at("controller");
  EXPECT_TRUE(c.has(WARN, "motor driver fault flag changed (M2)"));
  EXPECT_TRUE(c.has(WARN, "voltage feedforward scale clamped"));
  EXPECT_TRUE(c.has(WARN, "ran 90 of 100 samples"));
  EXPECT_EQ(val(c, "ff_voltage_scale"), "1.250");
  expect_actions(es);
}

TEST(ProDiagnostics, Fw20009DiroRateWarnsOnlyWhenConfigured) {
  ProDiagnostics d;
  ProDiagInput in = healthy_20009();
  for (int k = 0; k <= 5; k++) {
    in.now_s = 100.0 + k;
    in.board.fw9.dir_changes[0] = 50ul * k;  // 50 per second
    run(d, in);
  }
  Entries es = run(d, in);
  EXPECT_EQ(val(es.at("drive_left"), "diro_changes_per_s"), "50.0");
  EXPECT_FALSE(es.at("drive_left").has(WARN, "direction changes per second"));
  ProDiagnostics d2;
  ProDiagConfig c;
  c.fw9_diro_warn_hz = 20.0;
  d2.set_config(c);
  for (int k = 0; k <= 5; k++) {
    in.now_s = 100.0 + k;
    in.board.fw9.dir_changes[0] = 50ul * k;
    es = run(d2, in);
  }
  EXPECT_TRUE(es.at("drive_left").has(WARN, "direction changes per second"));
}

TEST(ProDiagnostics, FirmwareVersionParameterOnlyOnceIdentified) {
  ProFirmwareInfo fw;
  fw.build_no = 20009;
  fw.family = ProFirmwareInfo::FAMILY_ID_REGS;
  fw.semver_major = 2;
  fw.semver_minor = 0;
  fw.semver_patch = 9;
  // version registers read, build not identified yet: still empty
  EXPECT_EQ(pro_firmware_version_param(fw), "");
  fw.state = ProFirmwareInfo::RESOLVED;
  EXPECT_EQ(pro_firmware_version_param(fw), "2.0.9");
  // the families without version registers
  ProFirmwareInfo old;
  old.state = ProFirmwareInfo::RESOLVED;
  old.build_no = 10009;
  old.family = ProFirmwareInfo::FAMILY_1_0_9;
  EXPECT_EQ(pro_firmware_version_param(old), "1.0.9");
  old.family = ProFirmwareInfo::FAMILY_20002;
  old.build_no = 20002;
  EXPECT_EQ(pro_firmware_version_param(old), "2.0.2");
  // an unknown build without version registers
  old.family = ProFirmwareInfo::FAMILY_UNKNOWN;
  old.build_no = 40621;
  EXPECT_EQ(pro_firmware_version_param(old), "");
}
