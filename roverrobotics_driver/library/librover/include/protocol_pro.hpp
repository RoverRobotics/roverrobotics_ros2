#pragma once

#include <array>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "protocol_base.hpp"

namespace RoverRobotics {
class ProProtocolObject;
class ProFrameParser;
class ProPollScheduler;
struct ProFirmwareInfo;
struct ProPollRates;
struct ProBoardInfo;
struct ProFwResult;
struct ProHostFeedforward;
struct ProControllerState;

/*
 * Firmware parameter tables (FW 20004 and later, reg 100 bit 0). The id is the
 * index; the board reads it back in reg 160 + 2 * id. Values are uint16 in
 * the firmware's own units. min/max/def are the firmware's compiled table
 * (fw_params.c); the board's own bounds (select id, regs 140..146) take
 * precedence once read. Three layouts exist (reg 102):
 *  0x0117 (FW 20004..20006): ids 0..22
 *  0x0120 (FW 20007): ids 0..31; ids 0..22 keep their meaning, SP_ACCEL /
 *    SP_DECEL default to 20000 / 28000 with SP_ACCEL 2000..32000 (0 = off is
 *    no longer accepted) and SP_SCALE may go up to 5000
 *  0x012E (FW 20008-cl): ids 0..45; ids 0..31 as 0x0120 except the KP
 *    default 250 (was 150); ids 32..45 are the multi-edge speed estimate,
 *    running friction, acceleration feedforward, KV_HI, the KP schedule and
 *    CL_FLAGS. With every one of them off and KP 150 the controller is the
 *    20007 one (pro_fw_param_off_value()).
 *  0x0130 (FW 20009): ids 0..47; ids 0..45 as 0x012E except the
 *    TACH_FAULT_U default 400 (was 150) and CL_FLAGS 0..511 (bits 2..8 new)
 *    with default 15 (was 3);
 *    id 46 FLIP_RAMP and id 47 BAT_ILIM_PCT (protection) appended. Their
 *    readbacks are regs 252/254, the last even registers.
 * The parameters a board has are the ones of its layout; a board with any
 * other layout gets no parameter traffic.
 */
struct ProFwParamSpec {
  const char *name;     // ROS name without the "fw." prefix
  const char *fw_name;  // name in the firmware sources
  const char *unit;
  uint16_t def;
  uint16_t min;
  uint16_t max;
  /* protection limits (comms watchdog, battery trip, low-voltage warning,
   * current limits, battery-trip back-off, fan profile): "fw_protection.<name>",
   * written only when the driver is allowed to (allow_firmware_protection_params) */
  bool protection;
};
/* the largest table (layout 0x0130); arrays indexed by id have this size */
constexpr int PRO_FW_PARAM_COUNT = 48;
/* layout 0x0130 (FW 20009), ids 0..47; the newest meaning of every id */
extern const ProFwParamSpec PRO_FW_PARAMS[PRO_FW_PARAM_COUNT];
constexpr uint16_t PRO_FW_PARAM_LAYOUT_0130 = 0x0130;
/* layout 0x012E (FW 20008-cl), ids 0..45 */
constexpr int PRO_FW_PARAM_COUNT_012E = 46;
extern const ProFwParamSpec PRO_FW_PARAMS_012E[PRO_FW_PARAM_COUNT_012E];
constexpr uint16_t PRO_FW_PARAM_LAYOUT_012E = 0x012E;
/* CL_FLAGS (id 45) bits. 0/1 from FW 20008-cl; 2..8 from FW 20009, where the
 * default is 15 (bits 2 and 3 on, 4..8 off) and a saved 20008-cl table is migrated by
 * adding bits 2 and 3. A 20008-cl board only accepts 0..3. */
enum ProClFlag : uint16_t {
  PRO_CL_SLEW_INTEGRATION = 1u << 0,
  PRO_CL_START_WITHOUT_P = 1u << 1,
  PRO_CL_STICK = 1u << 2,          // 20009: stick-slip hold, break-away kick, learning
  PRO_CL_DIR_GLITCH = 1u << 3,     // 20009: a one-edge DIRO change is a glitch
  PRO_CL_THERMAL_DERATE = 1u << 4, // 20009: drive cap from 60 deg C
  PRO_CL_BAT_ILIM = 1u << 5,       // 20009: battery soft limit (BAT_ILIM_PCT)
  PRO_CL_VOLTAGE_FF = 1u << 6,     // 20009: voltage-compensated feedforward
  PRO_CL_TIMER4_SCHED = 1u << 7,   // 20009: Timer4-scheduled 100 Hz loop
  PRO_CL_LOWV_DERATE = 1u << 8,    // 20009: drive cap below 13.2 V per section
};
/* "slew|start_without_p|..." for a CL_FLAGS value */
/* Pro cell (section) voltage from regs 24/26: V_Cell -> 430k/100k
 * divider -> 3.3 V 10-bit ADC = 17.08 mV per count (959 counts = 16.38 V).
 * The two BB-2590/U sections run in parallel on one ~16 V bus, so this is the
 * bus voltage, not a 2-section sum. */
constexpr double PRO_VCELL_V_PER_COUNT = 3.3 / 1024.0 * (430.0 + 100.0) / 100.0;
inline double pro_vcell_volts(long counts) { return counts * PRO_VCELL_V_PER_COUNT; }
/* The same with a measured scale (V per count). Per-robot calibration
 * (multimeter at the battery terminals vs regs 24/26, at rest and under
 * load: the gap is a constant scale) gave A 17.24 / B 17.19 mV per count;
 * the nominal 17.08 reads ~1 % low. The driver parameters
 * battery_volts_per_count_a/_b carry these, checked against the range below. */
constexpr double PRO_BATTERY_V_PER_COUNT_A_DEFAULT = 0.01724;
constexpr double PRO_BATTERY_V_PER_COUNT_B_DEFAULT = 0.01719;
constexpr double PRO_BATTERY_V_PER_COUNT_MIN = 0.0160;
constexpr double PRO_BATTERY_V_PER_COUNT_MAX = 0.0185;
inline double pro_vcell_volts(long counts, double volts_per_count) {
  return counts * volts_per_count;
}
/* Per-section scales; validate() puts an out-of-range or non-finite value
 * back to its default and returns one line per replaced value */
struct ProBatteryCalibration {
  double volts_per_count[2] = {PRO_BATTERY_V_PER_COUNT_A_DEFAULT,
                               PRO_BATTERY_V_PER_COUNT_B_DEFAULT};
  std::vector<std::string> validate();
  /* section 0 (A, reg 24) or 1 (B, reg 26) in volts; NaN without a reading */
  double volts(int section, long counts) const;
};
/* reg 38 (charger state): the firmware reads the docking station's charger
 * over I2C3 and stores 0xDADA while the robot sits on the dock (it then feeds
 * the bus from one section at a time, alternating). Off the dock it reads
 * 0xFFFF (no charger device); only 0xDADA means docked */
constexpr long PRO_CHARGER_ON_DOCK = 0xDADA;
/* sensor_msgs/BatteryState power_supply_status values */
enum ProPowerSupplyStatus {
  PRO_SUPPLY_UNKNOWN = 0,
  PRO_SUPPLY_CHARGING = 1,
  PRO_SUPPLY_DISCHARGING = 2,
  PRO_SUPPLY_NOT_CHARGING = 3,
  PRO_SUPPLY_FULL = 4,
};
/* BatteryState.power_supply_status from reg 38. charger_state < 0 = no fresh
 * reading. On the dock: CHARGING, FULL from 100 %. Any other value: the robot
 * runs from its packs (the dock is its only supply), so DISCHARGING. No
 * current register is used: the board's battery current readings do not
 * change while charging on the dock (they measure discharge only). */
ProPowerSupplyStatus pro_power_supply_status(long charger_state, double percentage);
/* The board is booting (FW 20004+, reg 100 phases CAPS / BOOT after a start
 * or a restart): its battery and charger registers may still read 0 */
bool pro_board_booting(const ProBoardInfo &b);
/* BatteryState.voltage from reg 24 (section A): NaN unless the build reads
 * reg 24 as the battery voltage, the reading is fresh, the board is not
 * booting and it is not 0 (the firmware's value before its first sample) */
double pro_battery_volts(const robotData &d, const ProBatteryCalibration &cal,
                         bool reg24_is_voltage, bool booting);
/* BatteryState.power_supply_status: pro_power_supply_status() of a fresh
 * reg 38, UNKNOWN while the board is booting or reg 38 reads 0 (the
 * firmware's value before its first charger read: neither on nor off the
 * dock) */
ProPowerSupplyStatus pro_battery_supply_status(const robotData &d, bool booting,
                                               double percentage);
std::string pro_cl_flag_names(long flags);
/* a layout with the 20008-cl features (ids 32..45): 0x012E or 0x0130 */
bool pro_fw_layout_has_cl(long layout);
/* layout 0x0120 (FW 20007), ids 0..31 */
constexpr int PRO_FW_PARAM_COUNT_0120 = 32;
extern const ProFwParamSpec PRO_FW_PARAMS_0120[PRO_FW_PARAM_COUNT_0120];
constexpr uint16_t PRO_FW_PARAM_LAYOUT_0120 = 0x0120;
/* layout 0x0117 (FW 20004..20006), ids 0..22 */
constexpr int PRO_FW_PARAM_COUNT_0117 = 23;
extern const ProFwParamSpec PRO_FW_PARAMS_0117[PRO_FW_PARAM_COUNT_0117];
constexpr uint16_t PRO_FW_PARAM_LAYOUT = 0x0117;
/* number of parameters of a layout word (reg 102); 0 = not supported */
int pro_fw_param_count(long layout);
/* "FW 20004..20006", "FW 20007", "FW 20008-cl", "FW 20009"; "" for an unsupported layout */
const char *pro_fw_layout_firmware(long layout);
/* the layout that introduced id: 0x0117, 0x0120, 0x012E or 0x0130; 0 for none */
long pro_fw_param_first_layout(int id);
/* FW 20008-cl ids 32..45: the value that switches the feature off, so the
 * board runs the 20007 controller (EST_EDGES, KS_RUN_*, V_BREAK, KA, KV_HI,
 * KP_LO, CL_FLAGS = 0); -1 for an id without one (EST_WIN_MS, EST_DECAY,
 * V_KNEE, V_SCHED have no effect while the others are off) */
long pro_fw_param_off_value(int id);
/*
 * Which configuration a FW 20008-cl board (layout 0x012E) gets.
 *  PRO_FW_PROFILE_CONFIGURED: fw.* plus the fw_layout_012e.* replacements.
 *  PRO_FW_PROFILE_20007: what a FW 20007 board gets (fw.* plus
 *    fw_layout_0120.*, so KP 150 and the 20007 MEAS_ALPHA) with every
 *    20008 feature off: the 20007 controller on the same flash, for A/B runs.
 * Other layouts always get their configured values.
 */
enum ProFwProfile { PRO_FW_PROFILE_CONFIGURED = 0, PRO_FW_PROFILE_20007 = 1 };
const char *pro_fw_profile_name(ProFwProfile profile);
/* "configured" (also "20008") or "20007"; false for anything else */
bool pro_fw_profile_parse(const std::string &name, ProFwProfile &profile);
/* the compiled table of a supported layout, nullptr otherwise */
const ProFwParamSpec *pro_fw_param_table(long layout);
/* the widest range any supported layout accepts for id (what a configured
 * value is checked against before the board's layout is known) */
void pro_fw_param_range(int id, long &lo, long &hi);
/* FW 20006 (reg 100 bit 8): flipper angle offset, written as id 64 (stored to
 * flash at once by the firmware), read back in reg 156, 0..359, 0x8000 =
 * never calibrated. Outside the table, so it is in neither layout. */
constexpr int PRO_FW_FLIPPER_OFFSET_ID = 64;
/* firmware_closed_loop setpoint: (byte - 125) * SP_SCALE / 10 ERPM; 14085
 * ERPM per m/s, so SP_SCALE = 140850 / (bytes per m/s) */
constexpr double PRO_SP_SCALE_PER_BYTES_PER_MPS = 140850.0;
/* -1 if name is not a firmware parameter (name without "fw.") */
int pro_fw_param_id(const std::string &name);
/* "fw.kp", "fw_protection.watchdog_ms", "fw.flipper_offset" */
std::string pro_fw_param_ros_name(int id);
/* id from the ROS name above, -1 if none */
int pro_fw_param_from_ros_name(const std::string &ros_name);

/*
 * How the Pro turns velocity into motor bytes. All three send 125 + 50 bytes
 * per m/s and side.
 *  PRO_OPEN_LOOP: the bytes are open-loop duty (8 duty per byte step).
 *  PRO_HOST_CLOSED_LOOP: the bytes come from the driver's own PID on regs 2/4.
 *  PRO_FIRMWARE_CLOSED_LOOP: the board runs its speed controller (cmd 240/1)
 *    and takes the bytes as setpoints, (byte - 125) * SP_SCALE / 10 ERPM per
 *    side. At the default SP_SCALE 2817 one byte step is 281.7 ERPM =
 *    0.020 m/s, so the commanded m/s is what the board tracks; any other
 *    SP_SCALE scales the tracked speed by SP_SCALE / 2817. With
 *    set_closed_loop_matched(true) the bytes per m/s follow the board's
 *    SP_SCALE instead (140850 / SP_SCALE), so the setpoint stays the
 *    commanded speed and SP_SCALE only sets the range (125 bytes =
 *    125 * SP_SCALE / 140850 m/s; SP_SCALE 3521 = 40 bytes per m/s =
 *    3.1 m/s on FW 20007).
 */
enum ProControlMode {
  PRO_OPEN_LOOP = 0,
  PRO_HOST_CLOSED_LOOP = 1,
  PRO_FIRMWARE_CLOSED_LOOP = 2
};
const char *pro_control_mode_name(ProControlMode mode);
/*
 * control_mode "auto": the mode for a board with this parameter layout (reg 102,
 * -1 = not read) and reg 100 (caps2). firmware_closed_loop on FW 20009 (layout
 * 0x0130) when reg 100 has the closed-loop bits, open_loop everywhere else
 * (20008 and older, unknown or unread layout). Never host_closed_loop. why says
 * which and why, for the log and /diagnostics.
 */
ProControlMode pro_auto_control_mode(long layout, long caps2, std::string &why);

/*
 * host_closed_loop feedforward, in the firmware's units so a value carries
 * the same meaning in both closed loops: kS in 0.1 duty per side and
 * direction (640 = 64 duty = 8 open-loop bytes), kV in 1e-5 duty/ERPM.
 * All zero (the default) = the legacy feed-through of 50 bytes per m/s.
 */
struct ProHostFeedforward {
  double ks_l = 0, ks_r = 0, ks_l_rev = 0, ks_r_rev = 0;
  double kv_l = 0, kv_r = 0;
  bool enabled() const {
    return ks_l != 0 || ks_r != 0 || ks_l_rev != 0 || ks_r_rev != 0 || kv_l != 0 ||
           kv_r != 0;
  }
};
/* accepted host feedforward ranges: kS as the firmware's KS (0..3000), kV 0..20000 */
constexpr double PRO_HOST_KS_MAX = 3000.0;
constexpr double PRO_HOST_KV_MAX = 20000.0;
/* true if value is usable for host_ff.<field> ("ks_l" .. "kv_r"); false for an
 * unknown field, a non-finite or a negative value or one above the range */
bool pro_host_ff_value_ok(const std::string &field, double value);
/* the 8-bit motor byte for an offset from neutral (125), clamped to 0..250 in
 * floating point first; a non-finite offset gives neutral */
int pro_motor_byte(double offset);
/* the flipper command (cmd_vel angular.y, bytes from neutral) the driver
 * passes on: clamped to +-125, non-finite = 0 */
double pro_flipper_command(double angular_y);
constexpr double PRO_FLIPPER_COMMAND_MAX = 125.0;

/*
 * One controller record for every mode, so runs in different modes compare
 * directly. Index 0 left, 1 right. ERPM (14085 per m/s) and duty (0..1000 =
 * 0..100 %).
 *  open_loop: setpoint = the commanded side speed, measured = regs 2/4 x
 *    rpm_scale, effort = 8 x (byte - 125), integral 0.
 *  host_closed_loop: the same, effort includes the PID, integral = Ki x the
 *    integrated error (as duty).
 *  firmware_closed_loop: regs 116..130 (the board's own controller).
 *
 * valid is true only while the link is up and the inputs are current
 * (firmware: the oldest of regs 116..130 within 3 of its poll periods; host
 * and open loop: the 30 ms control loop ran within 3 periods). When valid is
 * false, setpoint/measured/effort/integral are NaN; age_ms keeps counting
 * from the last input (while the link is down: from the last valid frame,
 * firmware mode: from the last telemetry reply), -1 = no input yet.
 */
struct ProControllerState {
  ProControlMode mode = PRO_OPEN_LOOP;
  bool valid = false;
  bool link_up = false;
  double setpoint[2] = {0, 0};
  double measured[2] = {0, 0};
  double effort[2] = {0, 0};
  double integral[2] = {0, 0};
  long age_ms = -1;  // age of the inputs behind this record
};

/*
 * Commanded and measured track speed per side (index 0 left, 1 right), m/s,
 * in every mode, from the 30 ms control loop: commanded = the side speed the
 * loop turned into a byte (after the driver's ramps and the trim), measured =
 * regs 2/4 x rpm_scale. valid only while the robot is being driven: link up,
 * board ready, no e-stop, command stream alive, RPM fresh and the record
 * current; otherwise the speeds are 0.
 */
struct ProSideSpeeds {
  bool valid = false;
  double commanded[2] = {0, 0};
  double measured[2] = {0, 0};
};
}
/*
 * What the connect handshake learned about the power board firmware.
 *
 * reg 40 (BuildNO) does not identify the firmware on its own: stock 1.0.9 and
 * 2.0.0 both report 10009. The handshake reads reg 40 until three replies
 * agree, then either reads the identity registers (BuildNO 20003 and later:
 * unknown registers answer 0x8000 and regs 72..92 carry semver, source hash,
 * date and capability bits) or tells the legacy builds apart by reading reg 88
 * next to reg 28 with the motors neutral: 2.0.0 answers 88 with its
 * REG_FW_VERSION (211), while 1.0.9 and 20002 switch on reg % 60, so 88 is an
 * alias of 28 (EncoderInterval[0]).
 */
struct RoverRobotics::ProFirmwareInfo {
  enum State { IDENTIFYING, RESOLVED };
  enum Family {
    FAMILY_NONE,     // not identified yet
    FAMILY_1_0_9,    // BuildNO 10009, reg 88 aliases reg 28
    FAMILY_2_0_0,    // BuildNO 10009 or 20001, reg 88 = 211
    FAMILY_20002,    // BuildNO 20002, reg 88 aliases reg 28
    FAMILY_ID_REGS,  // BuildNO >= 20003 with identity registers
    FAMILY_UNKNOWN   // anything else (10008, 40621, ...)
  };
  enum Battery { BATTERY_NONE, BATTERY_REG24, BATTERY_SOC_A };
  // reg 84 capability bits (firmware fw_version.h)
  enum Capability : uint16_t {
    CAP_UNKNOWN_REG_8000 = 1u << 0,
    CAP_REJECT_GT250 = 1u << 1,
    CAP_REJECT_ALL_ZERO = 1u << 2,
    CAP_UART_RECOVERY = 1u << 3,
    CAP_ARMED_COMMANDS = 1u << 4,  // 230/240/250: 3 identical frames, motors 125
    CAP_CAL_NO_HANG = 1u << 5,
    CAP_TACH_TIMEOUT_250MS = 1u << 6,
    CAP_RPM_HALF_SCALE = 1u << 7,  // regs 2/4 = motor RPM / 2
    CAP_TACH_ALL_EDGES = 1u << 8,  // clear = rising edges only, RPM halved again
    CAP_PROTOCOL_V2 = 1u << 9,
    CAP_ID_REGS = 1u << 10,
    CAP_CLOSED_LOOP_CMD = 1u << 11,
    CAP_DIAG_COUNTERS = 1u << 12,
    CAP_SOC_A_VALID = 1u << 13,
    CAP_EXT_CAPS = 1u << 14,  // 20004+: reg 100 CAPABILITIES2 implemented
  };

  State state = IDENTIFYING;
  // still identifying FW_RESOLVE_TIMEOUT_MS_ after the link came up
  bool overdue = false;
  // false until resolved, and for an unknown build without the override
  bool motion_allowed = false;
  // unknown build running on the conservative profile (allow_unknown_firmware)
  bool override_used = false;
  Family family = FAMILY_NONE;
  bool resolved_by_registers = false;
  uint16_t build_no = 0;  // 0 = no three agreeing reg 40 replies yet
  // what the reg 88 / reg 28 probe saw, for the logs
  std::string probe;
  // identity registers, -1 = not read or answered 0x8000
  int semver_major = -1;
  int semver_minor = -1;
  int semver_patch = -1;
  long source_hash = -1;
  int build_year = -1;
  int build_mmdd = -1;
  long capabilities = -1;
  long bootloader_id = -1;
  long protocol_version = -1;
  long build_flags = -1;
  long uart_errors = -1;    // reg 94, polled when CAP_DIAG_COUNTERS
  long frame_rejects = -1;  // reg 96, polled when CAP_DIAG_COUNTERS
  // the profile in use
  std::string profile = "none";
  double rpm_scale = 0.0;  // regs 2/4 times this = motor RPM
  Battery battery = BATTERY_NONE;
  // registers the poll scheduler reads on this build (RPM 2/4 included)
  std::vector<uint8_t> poll_registers;
  // bumped each time the firmware is resolved (or re-profiled)
  unsigned long generation = 0;
  // reg 40 changed while resolved; previous_build_no is what it was
  unsigned long build_changes = 0;
  uint16_t previous_build_no = 0;
  unsigned long build_disagreements = 0;
  // replies of 0x8000 ("unsupported register") seen outside the handshake
  unsigned long unsupported_replies = 0;

  std::string family_name() const;
  // "2.0.3", "1.0.9", ... or "" when not known
  std::string version() const;
  // 8 hex digits, or "" when not known
  std::string source_hash_hex() const;
  // "2026-11-19", or "" when not known
  std::string build_date() const;
  // "20003 (fw 2.0.3, src 601f05e6, 2026-11-19)", "10009 (1.0.9 family)", ...
  std::string summary() const;
};
namespace RoverRobotics {
/*
 * FW 20009 telemetry (BuildNO >= 20009; no CAP2 bit). Odd registers, read at
 * slow rates; the boot record (109, 111..129) once after the board is ready.
 * -1 = not read (or not a 20009 board). Register groups: 249..255,
 * 101..139, 141..157.
 */
struct ProFw20009 {
  bool present = false;            // a 20009 board: these registers are polled
  // 249 / 251: lo DIRO changes (8 bit), hi one-edge glitches forgiven (7 bit)
  long dir[2] = {-1, -1};
  unsigned long dir_changes[2] = {0, 0};   // unwrapped since the first read
  unsigned long dir_glitches[2] = {0, 0};
  long kicks = -1;                 // 253: lo break-away kicks L (8 bit), hi R (7 bit)
  unsigned long kicks_total[2] = {0, 0};
  long fan_boot = -1;              // 255: fan start-up status (FanBoot bits)
  long i2c2_clears = -1;           // 101: I2C2 bus clears, every cause (15 bit)
  long i2c2_bus = -1;              // 103: line state / fan chip lost (I2c2Bus bits)
  long i2c2_errors = -1;           // 105: NACK + collision, all jobs (15 bit)
  long i2c2_timeouts = -1;         // 107: step timeouts, all jobs (15 bit)
  long power_bus = -1;             // 109: power-bus path at boot (bits 0..3), buses, status
  long name_a[5] = {-1, -1, -1, -1, -1};  // 111..119: bytes read on bus A
  long name_b[5] = {-1, -1, -1, -1, -1};  // 121..129: bytes read on bus B
  bool boot_record_requested = false;
  long thermal = -1;               // 133: bits 0..10 cap, 11 enabled, 12 derating, 13 blind
  long a3930 = -1;                 // 135: FF flags live 0..3, reference 4..7, latched 8..11, 12 sampled
  long a3930_changes = -1;         // 137
  long thermal_t = -1;             // 139: lo effective deg C (0xFF none), hi last hotter input
  long bil = -1;                   // 141: soft limit: 0..10 cap, 11 enabled, 12 limiting, 13 over
  long bil_count = -1;             // 143: soft-limit engagements (15 bit)
  long oc_trace = -1;              // 145: lo highest OC counter since the last read, hi now
  long oc_trace_max = -1;          // largest 145 lo read since the gate opened
  long hook = -1;                  // 147: test hook (bit 0 unlocked, 1 pending, 2..7 injections)
  long ff_scale = -1;              // 149: 0..11 scale x 1000, 12 enabled, 13 clamped, 14 no voltage
  long probe[2] = {-1, -1};        // 151 / 153: tach interval probe L / R
  long flip_reversals = -1;        // 155: flipper reversals sent to 0 first
  long loop_samples = -1;          // 157 lo byte: controller samples in the last ~1 s (100 = none lost)
  long fan_reg1c = -1;             // 157 bits 8..13: MAX6615 reg 0x1C D0..D5 read once
                                   //      at boot, bit 14 = read OK; -1 = not read / older build
  // FW 20009 regs 131 and 159
  long lowv = -1;                  // 131: 0..9 cap, 10 enabled, 11 derating, 12 no voltage,
                                   //      13 at/below floor (12.4 V), 14 at/below start (13.2 V)
  long fan_tach = -1;              // 159: 0..7 tach (0 none/not measuring, 0xFF stalled),
                                   //      8..11 boot s to rotation (15 never), 12 seen, 13 NOT
                                   //      spinning, 14 tach unavailable

  enum FanBoot : uint16_t {
    FB_RAN = 1u << 0, FB_CHIP = 1u << 1, FB_BURST = 1u << 2, FB_PROFILE = 1u << 3,
    FB_FAILED = 1u << 4, FB_MISMATCH = 1u << 5, FB_DUTY_SEEN = 1u << 6,
    FB_SPIN_SEEN = 1u << 7,   // tach showed rotation during the burst
    FB_LATE = 1u << 11,       // the late burst ran (cold start; retries now bits 8..10)
  };
  enum I2c2Bus : uint16_t {
    BUS_SDA_HIGH = 1u << 0, BUS_SCL_HIGH = 1u << 1, BUS_SDA_STUCK = 1u << 2,
    BUS_SCL_STUCK = 1u << 3, BUS_BAT_RSTART = 1u << 8, BUS_FAN_LOST = 1u << 9,
    BUS_START_HELD = 1u << 10,
  };
  /* reg 109 bits 0..3 */
  static const char *power_bus_path_name(long path);
  /* the ASCII of the 10 bytes of one bus (byte 0 = the gauge's length byte,
   * skipped); "" when not read */
  static std::string name_text(const long regs[5]);
  /* "ran|chip|burst|..." */
  static std::string fan_boot_names(long v);
  /* add the change of an 8-bit (or 7-bit) wrapping counter to total */
  static void unwrap(long prev, long now, int bits, unsigned long &total);
};
}  // namespace RoverRobotics

/*
 * What the driver knows about a board with the FW 20004 register set (reg 84
 * bit 14: reg 100 implemented). The board answers zeros for status and
 * parameters for about 25 s after power-up (FW 20005), so motion waits for
 * phase READY: reg 104 LOADED or NO_TABLE, every parameter inside its
 * bounds, the loop counter (reg 132) advancing, the configured parameters
 * written and the drive mode (reg 110) confirmed.
 */
struct RoverRobotics::ProBoardInfo {
  enum Phase {
    PHASE_NONE,    // no reg 100 on this build: nothing to wait for
    PHASE_CAPS,    // reading reg 100 / 102
    PHASE_BOOT,    // waiting for reg 104 and the loop counter
    PHASE_BOUNDS,  // reading the bounds of every parameter (140..146)
    PHASE_VALUES,  // reading every parameter (160..204)
    PHASE_SYNC,    // writing the configured values that differ
    PHASE_MODE,    // entering or leaving the firmware closed loop
    PHASE_READY,   // motion allowed
    PHASE_JOB      // a parameter write / save / factory reset, motors neutral
  };
  // reg 100 CAPABILITIES2
  enum Cap2 : uint16_t {
    CAP2_PARAM_TABLE = 1u << 0,
    CAP2_CLOSED_LOOP_V2 = 1u << 1,
    CAP2_LOOP_TELEMETRY = 1u << 2,
    CAP2_PARAM_SAVE = 1u << 3,
    CAP2_FLIPPER_MIN = 1u << 4,
    CAP2_LOWV_STATUS = 1u << 5,
    CAP2_BOOT_DIAG = 1u << 6,
    CAP2_INIT_GATE = 1u << 7,       // 20006: reg 154, 0x8000 until ready
    CAP2_FLIPPER_OFFSET = 1u << 8,  // 20006: id 64, reg 156
    CAP2_I2C2_FAN = 1u << 9,        // 20007: I2C2 jobs 201..213, fan 215..221
    CAP2_BAT_OC_LOG = 1u << 10,     // 20007: battery-trip back-off, log 223..243
    CAP2_PARAMS_0120 = 1u << 11,    // 20007: layout 0x0120, ids 23..31
    CAP2_SPEED_SHIFT = 1u << 12,    // 20007: regs 116..122 = ERPM >> reg 245
    CAP2_CL_PRECISION = 1u << 13,   // 20008-cl: layout 0x012E, ids 32..45, reg 247
  };
  /* 20007 I2C2 jobs (regs 205..213, in this order) */
  static constexpr int I2C2_JOBS = 5;
  static const char *i2c2_job_name(int job);
  static constexpr long BOOT_STAGE_READY = 0x00FF;  // reg 154
  // reg 104 PARAM_STATUS
  enum ParamStatus : uint16_t {
    PS_LOADED = 1u << 0,
    PS_NO_TABLE = 1u << 1,
    PS_CRC_FAIL = 1u << 2,
    PS_LAYOUT_FAIL = 1u << 3,
    PS_RANGE_FAIL = 1u << 4,
    PS_DIRTY = 1u << 5,
    PS_SAVE_FAIL = 1u << 6,
    PS_EE_FAIL = 1u << 7,  // 20005
    PS_GUARD = 1u << 8,    // 20005
    PS_MIGRATED = 1u << 9, // 20007: a 0x0117 table was loaded and converted;
                           // 20008-cl: a 0x0117 or 0x0120 one (stored KP 150 -> 250)
  };
  // regs 112 (live) / 114 (sticky) LOOP_FAULTS
  enum LoopFault : uint16_t {
    LF_TACH_L = 1u << 0,
    LF_TACH_R = 1u << 1,
    LF_ILIM_L = 1u << 2,
    LF_ILIM_R = 1u << 3,
    LF_SAT_L = 1u << 4,
    LF_SAT_R = 1u << 5,
    LF_BAD_PERIOD_L = 1u << 6,
    LF_BAD_PERIOD_R = 1u << 7,
    LF_BAT_OC = 1u << 8,
    LF_LOW_VOLTAGE = 1u << 9,
    LF_LOOP_SLOW = 1u << 10,
    LF_PARAM_FALLBACK = 1u << 11,
    LF_WATCHDOG = 1u << 12,
    LF_CL_ACTIVE = 1u << 13,
    LF_OC_LATCH = 1u << 14,  // 20007: battery-trip latch, effort 0 until 0 command
  };
  // reg 243 lo: battery-trip back-off state (20007)
  enum OcState { OC_NORMAL = 0, OC_TRIP = 1, OC_HOLDOFF = 2, OC_LATCHED = 3, OC_RAMP_BACK = 4 };
  static const char *oc_state_name(long state);
  // reg 221 fan status bits (20007)
  enum FanFlag : uint16_t {
    FAN_AUTO = 1u << 0,
    FAN_MANUAL = 1u << 1,
    FAN_T1_VALID = 1u << 2,
    FAN_T2_VALID = 1u << 3,
    FAN_DUTY_VALID = 1u << 4,
    FAN_HOST_FLOOR = 1u << 5,
    FAN_MOTION_FLOOR = 1u << 6,
  };
  static constexpr long FAN_DUTY_FULL = 240;   // regs 215, 221 manual duty
  static constexpr long REG_INVALID_BYTE = 0x00FF;  // regs 215/217/219
  // reg 106 lo: result of the last parameter write
  enum WriteResult {
    WR_NONE = 0,
    WR_OK = 1,
    WR_BAD_ID = 2,
    WR_OUT_OF_RANGE = 3,
    WR_ABORTED = 4,
    WR_NOT_NEUTRAL = 5,
    WR_BUSY = 6,
    WR_STORE_ERR = 7  // 20006, flipper offset: flash write failed
  };
  static const char *phase_name(Phase phase);
  static const char *write_result_name(int code);
  /* "LOADED|DIRTY", "" for 0 */
  static std::string param_status_names(long status);
  static std::string loop_fault_names(long faults);

  Phase phase = PHASE_NONE;
  bool applicable = false;  // reg 84 bit 14 on a resolved build
  bool ready = false;       // this board gate allows motion
  std::string reason;       // why not ready, "" when ready
  unsigned long ready_count = 0;  // times the gate opened
  /* times the gate closed after being open: a firmware job (parameter write,
   * save, factory reset), a control-mode step, a board restart or reset. A
   * job runs inside one ROS callback, so a control loop that only samples
   * ready cannot see it; this counter can. */
  unsigned long gate_closures = 0;
  long caps2 = -1;          // reg 100, -1 = not read
  long layout = -1;         // reg 102
  int param_count = 0;      // parameters of that layout (23, 32 or 46), 0 = none
  long param_status = -1;   // reg 104
  long last_write = -1;     // reg 106: hi id, lo result
  long write_count = -1;    // reg 108
  long save_status = -1;    // reg 138: hi count, lo result
  long drive_mode = -1;     // reg 110: 0 open, 1 to CL, 2 CL, 3 to OL
  long reg50 = -1;          // reg 50: closed-loop request flag
  long faults_live = -1;    // reg 112
  long faults_sticky = -1;  // reg 114
  long loop_count = -1;     // reg 132
  double loop_hz = 0.0;     // from reg 132 over time
  long max_loop_ticks = -1; // reg 134, 253 us per tick
  // regs 116..130, index 0 left, 1 right; ERPM / duty. Setpoint and measured
  // are in ERPM: FW 20007 sends regs 116..122 as ERPM >> speed_shift and they
  // are shifted back here
  long setpoint[2] = {0, 0};
  long measured[2] = {0, 0};
  long effort[2] = {0, 0};
  long integral[2] = {0, 0};
  long telemetry_age_ms = -1;  // age of the oldest of regs 116..130
  /* link up and telemetry_age_ms within 3 poll periods; setpoint..integral
   * above are the last values received and mean nothing when false */
  bool telemetry_valid = false;
  long boot_rcon = -1;         // reg 148 (20005)
  long abnormal_resets = -1;   // reg 150 (20005)
  long last_trap = -1;         // reg 152 (20005)
  long boot_stage = -1;        // reg 154 (20006): 0x00FF = ready
  long flipper_offset = -1;    // reg 156 (20006): 0..359, 0x8000 = never set
  long flipper_offset_target = -1;  // -1 = leave the board's value
  /* reg 245 (20007, reg 100 bit 12): regs 116..122 = ERPM >> speed_shift.
   * 0 on boards without the bit; -1 = not read yet or not plausible (the
   * speed telemetry is then not valid) */
  long speed_shift = 0;
  /* ---- 20007 (reg 100 bits 9/10); -1 = not read or not available ---- */
  long i2c2_status = -1;           // reg 201: hi running job + 1, lo step
  long i2c2_transactions = -1;     // reg 203, 15 bit, wraps
  unsigned long i2c2_tx_reads = 0; // replies to reg 203 so far (a fresh sample)
  long i2c2_job[I2C2_JOBS] = {-1, -1, -1, -1, -1};  // regs 205..213: hi timeouts, lo errors
  long fan_duty = -1;              // reg 215: 0..240, 0x00FF = no valid read
  long temp[2] = {-1, -1};         // regs 217/219: deg C, 0x00FF = no valid read
  long fan_status = -1;            // reg 221 (FanFlag, bits 8..14 manual duty / 2)
  long fan_host_floor = -1;        // reg 48: active host cmd-20 value
  long oc_last = -1;               // reg 223: lo drive mode, bit 8/9 side A/B
  long oc_trips = -1;              // reg 225: battery trips since boot
  long oc_since = -1;              // reg 227: 0.1 s since the last trip (0x7FFF = none)
  double oc_since_s = -1;          // reg 227 aged to now, s; -1 = none / unknown
  long oc_loop = -1;               // reg 229: loop counter at the last trip
  long oc_current[2] = {-1, -1};   // regs 231/233: battery side A/B at the trip, raw
  long oc_effort[2] = {0, 0};      // regs 235/237: effort L/R at the trip, duty
  bool oc_context_valid = false;   // regs 223..237 read after the last count change
  long oc_peak[2] = {-1, -1};      // regs 239/241: peak since the previous read, raw
  long oc_peak_max[2] = {-1, -1};  // largest peak read since the gate opened
  long oc_backoff = -1;            // reg 243: lo state (OcState), hi trips in window
  /* regs 34/36 (polled from 20007, reg 100 bit 9): battery A / B SMBus
   * RelativeStateOfCharge, %; valid 0..100 (255 = never read, 0xFFFF / 0xFF
   * = pack NACKed); -1 = not read. Reg 34 keeps its last good value while
   * the I2C2 bus fails */
  long soc[2] = {-1, -1};
  long soc_age_ms[2] = {-1, -1};   // age of regs 34/36, ms; -1 = never read
  /* ---- 20008-cl (reg 100 bit 13) ---- */
  /* reg 247: edge intervals the speed estimate averaged in the last 10 ms
   * sample, lo left, hi right (0 = no reading or EST_EDGES 0); -1 = not read */
  long est_used = -1;
  /* FW 20009 3d: reg 247 bits 3..7 of each byte = speed-plausibility
   * rejections since boot (5 bit, wraps); est_used keeps only bits 0..2 of each
   * byte (intervals, 0..7). -1 = not read / older firmware */
  long est_rejects[2] = {-1, -1};
  /* ---- FW 20009 ---- */
  ProFw20009 fw9;
  /* the configuration this board gets (only a 0x012E / 0x0130 board can run 20007) */
  ProFwProfile fw_profile = PRO_FW_PROFILE_CONFIGURED;
  /* firmware_closed_loop bytes per m/s in use: 50, or 140850 / SP_SCALE when
   * the mapping follows the board's SP_SCALE (set_closed_loop_matched) */
  bool cl_matched = false;
  double cl_bytes_per_mps = 50.0;
  bool link_up = false;        // at the time of board_info()
  std::string layout_error;    // reg 102 is not a supported layout: no writes
  // parameter table; -1 = not known
  std::array<long, PRO_FW_PARAM_COUNT> value{};
  std::array<long, PRO_FW_PARAM_COUNT> min{};
  std::array<long, PRO_FW_PARAM_COUNT> max{};
  std::array<long, PRO_FW_PARAM_COUNT> def{};
  std::array<long, PRO_FW_PARAM_COUNT> target{};  // configured, -1 = leave
  /* where target comes from: TARGET_BASE fw.* / fw_protection.*,
   * TARGET_LAYOUT a fw_layout_<layout>.* replacement for this board's layout,
   * TARGET_PROFILE the 20007 profile (fw_profile), TARGET_LIVE a live set or
   * the factory reset */
  enum TargetSource { TARGET_BASE = 0, TARGET_LAYOUT = 1, TARGET_PROFILE = 2, TARGET_LIVE = 3 };
  std::array<int, PRO_FW_PARAM_COUNT> target_source{};
  static const char *target_source_name(int source);
  bool bounds_from_board = false;
  ProControlMode mode_requested = PRO_OPEN_LOOP;
  ProControlMode mode_active = PRO_OPEN_LOOP;  // after the capability check
  /* why mode_requested is what it is: "control_mode <name> (configured)" or
   * "auto: ..." (pro_auto_control_mode) */
  std::string mode_source;
  bool closed_loop_confirmed = false;  // reg 110 = 2 seen after entry
  std::string mode_error;  // e.g. firmware_closed_loop not supported
  std::string sync_error;  // configured values the board did not take
  unsigned long writes_ok = 0;
  unsigned long writes_failed = 0;
  unsigned long saves = 0;
  ProBoardInfo();
};
struct RoverRobotics::ProFwResult {
  bool ok = false;
  std::string message;
};
/*
 * Splits the board's replies out of the serial byte stream. A reply is 5
 * bytes, FD reg HI LO CHK with CHK = 255 - (reg + HI + LO) % 255. Every
 * complete frame in the stream is returned. A byte that does not start a
 * frame with a good checksum is dropped on its own, so the parser resyncs on
 * the next 0xFD after garbage, a split frame or a corrupted one. Between calls
 * it keeps at most one partial frame (fewer than FRAME_LEN bytes).
 */
class RoverRobotics::ProFrameParser {
 public:
  struct Frame {
    uint8_t reg;
    int16_t value;
  };
  static constexpr size_t FRAME_LEN = 5;
  static constexpr uint8_t START_BYTE = 253;
  std::vector<Frame> feed(const std::vector<uint8_t>& bytes);
  unsigned long valid_frames() const { return valid_frames_; }
  /* a start byte followed by a frame whose checksum did not match */
  unsigned long bad_frames() const { return bad_frames_; }
  size_t buffered() const { return buffer_.size(); }

 private:
  std::vector<uint8_t> buffer_;
  unsigned long valid_frames_ = 0;
  unsigned long bad_frames_ = 0;
};
/*
 * Request rates for the register poll. The board answers one register per
 * host frame (245 replies/s measured on 20002 and 20003, none lost), and every
 * frame also carries the motor bytes, so frame_hz is both the telemetry budget
 * and the motor command rate. The per-group rates are targets: when they add
 * up to more than frame_hz every register is slowed by the same factor, and
 * spare frames go to the RPM registers.
 */
struct RoverRobotics::ProPollRates {
  double frame_hz = 100.0;   // frames per second on the wire
  double rpm_hz = 30.0;      // regs 2 and 4, each
  double flipper_hz = 10.0;  // regs 46 (angle), 6 and 8 (pots), each
  double current_hz = 5.0;   // regs 10 and 12, each
  double slow_hz = 1.0;      // temperatures, battery, fan, fw counters, each
  /* minimum share of frames for the board telemetry (116..130, faults); 0.3 normal.
   * Raise it (e.g. 0.7) for closed-loop tuning runs so ~/controller_state refreshes
   * every 20 Hz sample; RPM/flipper/current polling slows down accordingly. */
  double telemetry_min_share = 0.3;
  static constexpr double MIN_FRAME_HZ = 20.0;
  static constexpr double MAX_FRAME_HZ = 150.0;
  /* replaces a non-finite or out-of-range value by its default; returns one
   * line per value replaced */
  std::vector<std::string> validate();
};
/*
 * Picks the register for each frame by smooth weighted round robin over the
 * per-register rates, so the choice is deterministic and each register's
 * requests are spread evenly. Reg 40 (BuildNO) is taken out of turn every
 * build_recheck_s. No I/O, no clock of its own: the caller passes the time.
 */
class RoverRobotics::ProPollScheduler {
 public:
  /* MONITOR (regs 104, 110, 132, 154: board readiness and drive mode; 243 on
   * FW 20007: battery-trip back-off) shares the
   * budget like the other groups; TELEMETRY (the other regs from 100 on,
   * FW 20004+) takes the frames the others leave free, but at least
   * rates.telemetry_min_share (pro_poll_telemetry_min_share, default 0.3) of the
   * budget. Both use per-register rates. */
  enum Group {
    GROUP_RPM,
    GROUP_FLIPPER,
    GROUP_CURRENT,
    GROUP_SLOW,
    GROUP_MONITOR,
    GROUP_TELEMETRY,
    GROUP_COUNT
  };
  struct Entry {
    uint8_t reg;
    Group group;
    double requested_hz;
    double rate_hz;  // after scaling to the frame budget
    double credit;
  };
  static constexpr uint8_t BUILD_REG = 40;
  static Group group_of(uint8_t reg);
  static const char* group_name(Group group);
  void set_rates(const ProPollRates& rates);
  const ProPollRates& rates() const { return rates_; }
  /* replaces the register set and restarts the reg 40 clock. Every register
   * but the RPM ones is read once soon after, in list order, on every
   * other frame while the weighted rotation carries on in between */
  void set_registers(const std::vector<uint8_t>& regs, double now_s);
  /* stops polling reg (not the RPM registers, which keep the link alive) */
  void remove_register(uint8_t reg);
  /* target rate of a MONITOR or TELEMETRY register (default slow_hz) */
  void set_register_rate(uint8_t reg, double hz);
  /* reads reg once soon (on one of the next few frames), whether or not it
   * is in the rotation; for registers read only when something changed */
  void read_soon(uint8_t reg);
  /* the register to request in the frame sent at now_s */
  int next(double now_s);
  /* effective requests per second for reg, 0 if not polled */
  double rate_of(uint8_t reg) const;
  double requested_total() const;
  bool polls(uint8_t reg) const { return rate_of(reg) > 0.0; }
  const std::vector<Entry>& entries() const { return entries_; }
  /* "100 frames/s: rpm 2,4 28.5 Hz; flipper 46,6,8 9.5 Hz; ..." */
  std::string summary() const;
  double build_recheck_s = 10.0;

 private:
  void rebalance();
  ProPollRates rates_;
  std::vector<Entry> entries_;
  std::vector<std::pair<uint8_t, double>> register_hz_;
  std::vector<uint8_t> first_pass_;
  bool first_pass_turn_ = false;
  double last_build_s_ = 0.0;
};
class RoverRobotics::ProProtocolObject
    : public RoverRobotics::BaseProtocolObject {
 public:
  ProProtocolObject(const char* device, std::string new_comm_type,
                    Control::robot_motion_mode_t robot_mode,
                    Control::pid_gains pid);
  /*
   * @brief Stops the threads, sends neutral frames and closes the port
   */
  ~ProProtocolObject();
  /*
   * @brief Trim Robot Velocity
   * Modify robot velocity differential (between the left side/right side) with
   * the input parameter. Useful to compensate if the robot tends to drift
   * either left or right while commanded to drive straight.
   * @param double of velocity offset
   */
  void update_drivetrim(double) override;
  /*
   * @brief Handle Estop Event
   * Send an estop event to the robot
   * @param bool accept a estop state
   */
  void send_estop(bool) override;
  /*
   * @brief Request Robot Status
   * @return structure of statusData
   */
  robotData status_request() override;
  /*
   * @brief Request Robot Unique Infomation
   * @return structure of statusData
   */
  robotData info_request() override;
  /*
   * @brief Set Robot velocity
   * Set Robot velocity: IF robot_mode_ TRUE, this function will attempt a
   * speed PID loop which uses all the available sensor data (wheels, IMUs, etc)
   * from the robot to produce the commanded velocity as best as possible. IF
   * robot_mode_ FALSE, this function simply translates the commanded
   * velocities into motor duty cycles and there is no expectation that the
   * commanded velocities will be realized by the robot. In robot_mode_ FALSE
   * mode, motor power is roughly proportional to commanded velocity.
   * controllarray[2] drives the flipper: a raw offset from neutral, sent as
   * byte 125 + offset clamped to [0, 250] (+-125 = full power). Positive
   * lowers the flipper. It is held at neutral while e-stopped, when this is
   * not called for CONTROL_LOOP_TIMEOUT_MS_, and while the link is down.
   * @param controllarray an double array of control in m/s
   */
  void set_robot_velocity(double* controllarray) override;
  /*
   * @brief Unpack bytes from the robot
   * This is meant to use as a callback function when there are bytes available
   * to process
   * @param std::vector<uin32_t> Bytes stream from the robot
   * @return structure of statusData
   */
  void unpack_comm_response(std::vector<uint8_t>) override;
  /*
   * @brief Check if Communication still exist
   * @return bool
   */
  bool is_connected() override;
  /*
   * @brief Cycle through robot supported modes
   * @return int of the current mode enum
   */
  int cycle_robot_mode() override;
  /*
   * @brief Attempt to make connection to robot via device
   * @param device is the address of the device (ttyUSB0 , can0, ttyACM0)
   */
  void register_comm_base(const char* device) override;
  /*
   * @brief What is known about the board's firmware; never touches the port
   */
  ProFirmwareInfo firmware_info();
  /*
   * @brief Let an unidentified firmware build drive on the conservative
   * profile instead of holding the motors neutral
   */
  void set_allow_unknown_firmware(bool allow);
  /* true once the firmware is resolved to a profile that may drive */
  bool firmware_motion_allowed();
  /* ProBoardInfo::gate_closures, without copying the board record */
  unsigned long motion_gate_closures();
  /*
   * @brief Poll and frame rates; values out of range fall back to their
   * defaults. Takes effect on the next frame.
   * @return one line per value that was replaced
   */
  std::vector<std::string> set_poll_rates(ProPollRates rates);
  /* the current poll plan and its per-register rates, for the log */
  std::string poll_plan_summary();
  /* per polled register: scheduler group, target rate and replies so far
   * (for the /diagnostics poll-rate check); never touches the port */
  struct PollStat {
    uint8_t reg;
    int group;  // ProPollScheduler::Group
    double target_hz;
    unsigned long replies;
  };
  std::vector<PollStat> poll_stats();
  double poll_frame_hz();
  /* serial port state: -1 unknown (not a serial link), 0 closed after a
   * hang-up (reopened every 0.5 s), 1 open; and how often it was lost */
  int port_open();
  unsigned long port_losses();
  /* frames the serial port did not send while it was open (output buffer
   * full for 20 ms, or the write failed), and of those the failed writes;
   * totals since start, 0 when not a serial link */
  unsigned long tx_dropped_frames();
  unsigned long tx_write_errors();
  /*
   * FW 20004+ (reg 100). Everything below answers from cached state or waits
   * for the poll thread; none of it writes to the port from the caller's
   * thread. A write, save or factory reset needs the robot stationary with
   * neutral motor bytes; the motors are held neutral while it runs.
   */
  /* what the board gate knows; never touches the port */
  ProBoardInfo board_info();
  /*
   * @brief Selects open loop, the driver's PID or the board's controller.
   * Before the board is ready this only records the choice. Afterwards a
   * change into or out of firmware_closed_loop sends 3x 240/1 or 240/0 and
   * waits for reg 110 to confirm (robot stationary).
   */
  ProFwResult set_control_mode(ProControlMode mode);
  /*
   * control_mode "auto": the mode follows the board's parameter layout
   * (pro_auto_control_mode), re-resolved every time the layout is read (start,
   * board reset, link loss), before the board is ready, through the same mode
   * step as set_control_mode. Until the layout is read: open_loop. At run time
   * it is a set_control_mode of the resolved mode (robot stationary). A later
   * set_control_mode() turns auto off.
   */
  ProFwResult set_control_mode_auto();
  bool control_mode_auto();
  /* the configured value per parameter id, -1 = leave the board's value;
   * written (only where the board differs) every time the board becomes
   * ready: at start, after a board reset and after a link loss */
  void set_fw_param_targets(const std::array<long, PRO_FW_PARAM_COUNT> &targets);
  /* per-layout replacements of those targets: on a board with this layout
   * word (0x0117, 0x0120, 0x012E) every entry >= 0 replaces the target
   * above (-1 = keep it). The targets of a board are worked out whenever its
   * layout is first seen (and again if another layout appears); live sets
   * then stay until the layout changes. */
  void set_fw_param_layout_targets(long layout,
                                   const std::array<long, PRO_FW_PARAM_COUNT> &targets);
  /* the targets a board with this layout gets under profile, and where each
   * comes from (ProBoardInfo::TargetSource) */
  std::array<long, PRO_FW_PARAM_COUNT> fw_param_configured_targets(
      long layout, ProFwProfile profile,
      std::array<int, PRO_FW_PARAM_COUNT> *source = nullptr);
  /* selects the configuration of a FW 20008-cl board. Before the board is
   * ready this only records it. On a ready 0x012E board every value that
   * changes is range-checked first (nothing is written if one is outside
   * the board's bounds), then written and verified one by one (robot
   * stopped). PRO_FW_PROFILE_20007 is refused on any other layout. */
  ProFwResult set_fw_profile(ProFwProfile profile);
  /* write one parameter to the board's RAM and verify it (reg 106 and the
   * readback); on success it also becomes the target */
  ProFwResult fw_param_set(int id, long value);
  /* armed 3x 244/A5: RAM table to the board's flash; refused unless
   * set_allow_firmware_param_save(true) */
  ProFwResult fw_save();
  void set_allow_firmware_param_save(bool allow);
  /* protection ids (ProFwParamSpec::protection) are written only when this is
   * true or their configured target is >= 0: a factory reset or a live set
   * never turns one into a target otherwise (default false) */
  void set_allow_firmware_protection_params(bool allow);
  /* armed 3x 245/5A: firmware defaults into RAM (not saved); the targets
   * become the defaults. Refused without allow_firmware_protection_params:
   * the firmware resets the protection limits in RAM too */
  ProFwResult fw_factory_reset();
  /* FW 20006 flipper offset target, -1 = leave (written at ready when it
   * differs; the firmware stores it to flash at once) */
  void set_flipper_offset_target(long degrees);
  /* firmware_closed_loop: false (default) = 50 bytes per m/s, the board
   * tracks command x SP_SCALE / 2817; true = 140850 / SP_SCALE bytes per m/s
   * from the board's SP_SCALE readback, so the board tracks the command and
   * SP_SCALE sets the range. Open loop and host_closed_loop keep 50. */
  void set_closed_loop_matched(bool on);
  /* firmware_closed_loop: false (default) = each side's setpoint is rounded
   * to whole bytes (0.020 m/s steps at 50 bytes per m/s, so 0.1 rad/s in
   * place asks for 0.020 m/s per side, not 0.030); true = the rounding
   * remainder is carried to the next frame per side (error feedback), so the
   * average setpoint is the commanded speed. Reset at 0 and on reversal. */
  void set_setpoint_dither(bool on);
  /* host_closed_loop: PID gains (m/s per m/s error, as motor_control_*_gain)
   * and feedforward; the integrators restart */
  void set_host_pid(double kp, double ki, double kd);
  void set_host_feedforward(const ProHostFeedforward &ff);
  /* Turn shaping (all modes). traction_factor: real yaw rate / track-speed yaw rate
   * (4WD wheels 0.61 measured on the ground, tracks/flipper ~0.98, 1 = ideal); used by the
   * odometry and, with compensate, to divide the commanded angular rate so the robot turns
   * at the command. max_turn_side_speed (m/s, 0 = off) caps the turning part of each side's
   * speed (|0.5 x wheel distance x angular|), so a spin in place cannot reach the speeds
   * that tripped the battery protection in 4WD (>= 1.7 m/s per side). Clamped to 0.2..1.
   * fade_speed (m/s, 0 = never fade): the skid factor was measured spinning in place; while
   * driving the wheels scrub less, so the compensation fades linearly from full at |linear| 0
   * to none at |linear| >= fade_speed (full compensation in arcs over-turned). */
  void set_turn_shaping(double traction_factor, bool compensate, double max_turn_side_speed,
                        double fade_speed = 0.0);
  /* Turn-first side ramp (all modes; 0 rates = off). Each side's speed may change by at most
   * accel (moving away from 0) or decel (towards 0) m/s^2; within that, the turning part (R - L)
   * is moved first and the mean speed gets what is left, so a turn -> straight change kills
   * the turn before both sides speed up together. Without it the board ramps each side on its
   * own (fw.sp_accel ~1.42, sp_decel ~2.0 m/s^2) and the inner side, which must reverse,
   * lags the outer one by up to ~1.5 s: the robot arcs (median 31 deg, up to 124 deg in the
   * 2026-11-24 teleop bag). Set the rates at or below the board's so it never ramps on top.
   * Both sides commanded 0 still stop at once. */
  void set_side_ramp(double accel, double decel);
  static void turn_first_step(double &l, double &r, double prev_l, double prev_r,
                              double accel, double decel, double dt);
  /* the angular rate the sides are asked for (after compensation and the cap), for tests */
  double shaped_angular(double angular, double linear = 0.0) const;
  /* open_loop only: add the host_ff kS (per side and direction) to the
   * byte of a non-zero command, so small commands clear the dead band; the
   * 50 bytes per m/s scale is unchanged. Never used in the closed loops. */
  void set_open_loop_feedforward(bool on);
  /* the controller record of the mode in use */
  ProControllerState controller_state();
  /* commanded vs measured side speeds for the tracking/stall monitor */
  ProSideSpeeds side_speeds();
  /*
   * Link liveness, decided from a timestamp only: no lock, no port access,
   * so a stuck write or a busy reader cannot delay it.
   * link_age_ms(): ms since the last checksummed reply, -1 = none yet.
   */
  long link_age_ms() const;
  /*
   * @brief Called from the link monitor thread (every LINK_MONITOR_MS_,
   * independent of the port and the poll thread) on every change of
   * is_connected(): up, and the age of the last valid frame. The first call
   * is the first contact (up). Keep it short; it must not call back into
   * set_link_callback(). nullptr removes it (waits for a running call).
   */
  void set_link_callback(std::function<void(bool up, long age_ms)> callback);

 private:
  /*
   * @brief Thread Driven function that sends one frame per scheduler tick:
   * the current motor bytes plus one register request. While the firmware is
   * being identified the request is the handshake's and the motors are
   * neutral; afterwards ProPollScheduler picks it.
   */
  void poll_loop();
  /* the caller holds robotstatus_mutex_; period = time until the next frame */
  int next_request(std::chrono::steady_clock::time_point now,
                   std::chrono::nanoseconds& period);
  /* rebuilds the scheduler from the profile; the caller holds the mutex */
  void rebuild_poll_plan();
  /* ms since reg last carried data, -1 = never; the caller holds the mutex */
  long register_age_ms(uint8_t reg,
                       std::chrono::steady_clock::time_point now) const;
  /* fills the freshness fields of a status copy; the caller holds the mutex */
  void fill_freshness(robotData& data,
                      std::chrono::steady_clock::time_point now) const;
  /* the firmware handshake; the caller holds robotstatus_mutex_ */
  void start_handshake();
  int handshake_request() const;
  bool handshake_reply(uint8_t reg, uint16_t value);
  void start_alias_probe();
  void classify_alias_probe();
  void resolve_firmware(ProFirmwareInfo::Family family, bool by_registers);
  void apply_profile();
  bool firmware_ready() const;
  /* firmware_ready() and, on a FW 20004+ board, the board gate open */
  bool motion_ready() const;
  /* ---- FW 20004+ board gate; the caller holds robotstatus_mutex_ ---- */
  struct BoardOp {
    enum Kind { SEND, READ, WAIT, CALL };
    Kind kind = WAIT;
    uint8_t cmd = 0;
    uint8_t val = 0;  // SEND: value byte; READ: register
    int wait_ms = 0;
    std::function<void(uint16_t)> on_value;  // READ
    std::function<void()> call;              // CALL
    bool started = false;
    int tries = 0;
    std::chrono::steady_clock::time_point deadline{};
  };
  struct WriteState;
  /* the frame the gate wants on this tick (cmd/val, motors neutral) */
  bool board_next_frame(std::chrono::steady_clock::time_point now,
                        uint8_t &cmd, uint8_t &val);
  /* a reply for reg; true if a READ op took it */
  void board_reply(uint8_t reg, uint16_t value);
  void board_store(uint8_t reg, uint16_t value,
                   std::chrono::steady_clock::time_point now);
  void board_reset();
  void board_lost(const std::string &why);
  void board_set_phase(ProBoardInfo::Phase phase, const std::string &reason);
  void board_caps();
  void board_boot();
  void board_bounds();
  void board_values();
  void board_sync();
  void board_mode();
  void board_wait_mode(long want, std::chrono::steady_clock::time_point deadline);
  void board_ready();
  void board_job_done(bool ok, const std::string &message);
  void board_retry(ProBoardInfo::Phase phase, int after_ms,
                   const std::string &reason);
  std::vector<BoardOp> write_ops(int id, uint16_t value, int retries,
                                 std::function<void(bool, std::string)> done);
  void op_send(std::vector<BoardOp> &ops, uint8_t cmd, uint8_t val, int times = 1);
  void op_read(std::vector<BoardOp> &ops, uint8_t reg,
               std::function<void(uint16_t)> on_value);
  void op_wait(std::vector<BoardOp> &ops, int ms);
  void op_call(std::vector<BoardOp> &ops, std::function<void()> call);
  void run_ops(std::vector<BoardOp> ops);  // replaces the queue
  void prepend_ops(std::vector<BoardOp> ops);
  /* robot stationary and every motor byte neutral; else why not */
  bool stationary(std::string &why) const;
  /* checks and starts a job, then waits for it; lock is held on entry */
  ProFwResult run_job(std::unique_lock<std::mutex> &lock, int kind, int id,
                      long value, ProControlMode mode);
  void apply_pid_mode();
  /* per-register poll targets of the 20004+ registers for the mode */
  void board_rates();
  /* regs 116..122 from the raw values and the speed shift */
  void board_apply_speed_shift();
  /* the compiled spec of id for the board's layout (the newest table before
   * the layout is known) */
  const ProFwParamSpec &board_spec(int id) const;
  /* "fw.sp_accel = 0: FW 20007 no longer accepts 0 (off) ..." or "" */
  std::string layout_hint(int id, long value) const;
  bool board_closed_loop_wanted() const;
  /* control_mode auto: resolve against the layout just read (poll thread) */
  void board_resolve_auto_mode();
  ProFwResult set_control_mode_locked(std::unique_lock<std::mutex> &lock, ProControlMode mode,
                                      bool automatic, const std::string &why);
  void leave_closed_loop_on_exit();
  /* the control loop's record for open_loop / host_closed_loop */
  ProControllerState host_state_;
  std::chrono::steady_clock::time_point host_state_t_{};
  ProHostFeedforward host_ff_;
  bool open_loop_ff_ = false;
  /* the last control-loop record came from a driving pass (not a stop) with
   * fresh RPM */
  bool host_driving_ = false;
  bool host_rpm_fresh_ = false;
  /* one side of host_closed_loop or open loop: the motor byte */
  int host_side_byte(int side, double cmd_vel, double measured_vel, double dt,
                     bool rpm_fresh, int firmware);
  /*
   * @brief Thread Driven function update the robot motors using pid
   * @param sleeptime sleep time between each cycle
   */
  void motors_control_loop(int sleeptime);
  /* the caller holds robotstatus_mutex_ */
  void apply_register(uint8_t reg, int16_t b);
  bool link_up(std::chrono::steady_clock::time_point now) const;
  /* watches the link age on its own thread; see set_link_callback() */
  void link_monitor_loop();
  /* oldest telemetry register (116..130) older than this = not current;
   * the caller holds the mutex */
  long telemetry_stale_ms() const;
  std::vector<uint8_t> pack_frame(int left, int right, int flipper,
                                  uint8_t reg) const;
  std::vector<uint8_t> pack_command(int left, int right, int flipper,
                                    uint8_t cmd, uint8_t val) const;
  const float MOTOR_GEAR_RATIO_ = 1.0 / 192.0; // Gear ratio from motor to wheel shaft including motor poles for converting from ERPM -> RPM
  const float MOTOR_DIST_PER_ROT_ = 0.8179; // 0.8179 Meters per rotation of wheel (wheel diameter of 10.25 inches / 0.26035 m)
  const float MOTOR_RPM_TO_MPS_RATIO_ = 1 / (MOTOR_GEAR_RATIO_ * MOTOR_DIST_PER_ROT_ / 60.0); // Divided by 60 to convert from minutes to seconds. 
  const int MOTOR_NEUTRAL_ = 125;
  const int MOTOR_MAX_ = 250;
  const int MOTOR_MIN_ = 0;
  const unsigned char startbyte_ = 253;
  const int requestbyte_ = 10;
  const int termios_baud_code_ = 4097;  // THIS = baudrate of 57600
  const int RECEIVE_MSG_LEN_ = 5;
  const double wheel2wheelDistance = 0.365; // center distance between the wheels
  const double odom_angular_coef_ = 1/wheel2wheelDistance;
  /* real yaw / track-speed yaw: 4WD 0.61 (measured 2026-11-24), 2WD 0.9877, flipper 0.98;
   * set_turn_shaping() */
  std::atomic<double> odom_traction_factor_{0.610};
  std::atomic<bool> turn_compensate_{false};
  std::atomic<double> max_turn_side_speed_{0.0};
  std::atomic<double> turn_comp_fade_speed_{0.0};
  std::atomic<double> side_accel_{0.0};
  std::atomic<double> side_decel_{0.0};
  double side_prev_[2] = {0.0, 0.0};   // last side speeds sent (motors_control_loop only)
  const double CONTROL_LOOP_TIMEOUT_MS_ = 200;
  /* no checksummed reply for this long = link down: motors neutral, no odom */
  const int LINK_TIMEOUT_MS_ = 250;
  /* how often the link monitor thread looks at the link age */
  const int LINK_MONITOR_MS_ = 10;
  /* control loop period, and how many of them make the host record stale */
  const int CONTROL_PERIOD_MS_ = 30;
  const int STALE_PERIODS_ = 3;
  const double MAX_TRIM_ = 0.2;  // rad/s
  const int NEUTRAL_FRAMES_ON_EXIT_ = 3;
  /* an RPM reading older than this many target periods is not used */
  const double RPM_STALE_PERIODS_ = 3.0;
  /* shortest request spacing while identifying the firmware (motors neutral) */
  const int HANDSHAKE_PERIOD_MS_ = 10;
  /* identifying for longer than this after the link came up = an error */
  const int FW_RESOLVE_TIMEOUT_MS_ = 1500;
  /* reg 40 is re-read this often; a change means a reset or reflash */
  const double BUILD_RECHECK_S_ = 10.0;
  const int BUILD_AGREEMENT_ = 3;
  const int ALIAS_PROBE_PAIRS_ = 6;
  /* 20003+: the reply to any register the firmware does not implement */
  static constexpr uint16_t REG_UNSUPPORTED_ = 0x8000;
  /* 2.0.0 REG_FW_VERSION (FW_VERSION_ID) */
  static constexpr uint16_t FW_VERSION_ID_2_0_0_ = 211;
  /* FW 20004+ board gate */
  static constexpr uint8_t CMD_CLOSED_LOOP_ = 240;
  static constexpr uint8_t CMD_PARAM_SELECT_ = 241;
  static constexpr uint8_t CMD_PARAM_HI_ = 242;
  static constexpr uint8_t CMD_PARAM_LO_ = 243;
  static constexpr uint8_t CMD_PARAM_SAVE_ = 244;
  static constexpr uint8_t PARAM_SAVE_KEY_ = 0xA5;
  static constexpr uint8_t CMD_PARAM_DEFAULTS_ = 245;
  static constexpr uint8_t PARAM_DEFAULTS_KEY_ = 0x5A;
  static constexpr int ARMED_FRAMES_ = 3;
  /* one reply should come back within a frame or two */
  const int BOARD_READ_TIMEOUT_MS_ = 120;
  const int BOARD_READ_TRIES_ = 4;
  /* the firmware applies a write in its main loop (<= 1 ms) */
  const int PARAM_APPLY_WAIT_MS_ = 15;
  const int MODE_CONFIRM_TIMEOUT_MS_ = 2000;
  const int MODE_RETRY_MS_ = 3000;
  const int BOOT_RECHECK_MS_ = 400;
  const int SAVE_TIMEOUT_MS_ = 2000;
  /* the loop counter (100 Hz) must move within this long once ready */
  const int LOOP_STALL_MS_ = 2500;
  /* how long a caller waits for a write / save / mode change */
  const int JOB_TIMEOUT_MS_ = 5000;
  /* regs 2/4 at most this far from 0 counts as stationary */
  const int STATIONARY_RPM_REG_ = 25;
  /* poll targets of the 20004+ registers, Hz per register */
  const double MONITOR_STATUS_HZ_ = 2.0;   // 104, 132
  const double MONITOR_MODE_HZ_ = 5.0;     // 110
  const double TELEMETRY_FAST_CL_HZ_ = 20.0;   // 116..126 in firmware CL
  const double TELEMETRY_FAST_HZ_ = 5.0;       // 116..126 otherwise
  const double TELEMETRY_HZ_ = 5.0;        // 128, 130, 112, 114
  const double TELEMETRY_SLOW_HZ_ = 1.0;   // 134, 148, 150, 152
  const double I2C2_HZ_ = 1.0;             // 201..213 (20007)
  const double THERMAL_HZ_ = 1.0;          // 215..221 (20007)
  const double OC_STATE_HZ_ = 5.0;         // 243 (20007)
  const double EST_USED_HZ_ = 2.0;         // 247 (20008-cl)
  const double FW9_HZ_ = 1.0;              // 20009: 103, 133, 141, 147, 249..253
  const double FW9_SLOW_HZ_ = 0.5;         // 20009: the other counters
  const double FW9_FAN_BOOT_HZ_ = 0.2;     // 255 (changes only at boot)
  /* a FW 20009 board (BuildNO 20009..29999 on an applicable board) */
  bool fw9_board() const;
  /* store a 20009 register; false if reg is not one */
  bool board_store_fw9(uint8_t reg, long v, bool unsupported);
  const double OC_SLOW_HZ_ = 1.0;          // 225, 239, 241 (20007); 223..237 on a new trip
  ProBoardInfo board_;
  std::deque<BoardOp> board_ops_;
  bool board_read_done_ = false;
  unsigned long board_epoch_ = 0;  // bumped on every reset of the gate
  bool bounds_cached_ = false;
  /* configured targets (set_fw_param_targets / set_fw_param_layout_targets)
   * and the layout board_.target was last worked out for (-1 = none yet) */
  std::array<long, PRO_FW_PARAM_COUNT> fw_base_targets_{};
  std::map<long, std::array<long, PRO_FW_PARAM_COUNT>> fw_layout_targets_;
  ProFwProfile fw_profile_ = PRO_FW_PROFILE_CONFIGURED;
  long targets_layout_ = -1;
  /* board_.target from the configuration for the board's layout */
  void board_apply_configured_targets();
  std::array<long, PRO_FW_PARAM_COUNT> fw_param_configured_targets_locked(
      long layout, ProFwProfile profile, std::array<int, PRO_FW_PARAM_COUNT> *source) const;
  std::string bounds_key_;
  std::chrono::steady_clock::time_point loop_changed_{};
  std::chrono::steady_clock::time_point loop_rate_t0_{};
  long loop_rate_c0_ = -1;
  int loop_reads_ = 0;
  std::array<std::chrono::steady_clock::time_point, 8> telemetry_seen_{};
  std::array<bool, 8> telemetry_have_{};
  std::array<long, 4> speed_raw_{};  // regs 116..122 as received
  std::chrono::steady_clock::time_point oc_since_t_{};
  bool closed_loop_matched_ = false;
  bool auto_mode_ = false;  // control_mode auto (pro_auto_control_mode)
  bool setpoint_dither_ = false;
  std::array<double, 2> dither_carry_{};  // bytes, per side
  std::array<int, 2> dither_sign_{};
  // a write / save / factory reset / mode change waiting for the gate
  enum JobKind { JOB_NONE, JOB_WRITE, JOB_SAVE, JOB_DEFAULTS, JOB_MODE };
  JobKind job_kind_ = JOB_NONE;
  bool allow_param_save_ = false;
  bool allow_protection_params_ = false;
  /* false for a protection id the driver may not write (see
   * set_allow_firmware_protection_params) */
  bool protection_write_permitted_locked(int id) const;
  unsigned long job_serial_ = 0;
  unsigned long job_done_serial_ = 0;
  ProFwResult job_result_;
  std::condition_variable job_cv_;
  std::unique_ptr<CommBase> comm_base_;
  std::string comm_type_;

  std::mutex robotstatus_mutex_;
  robotData robotstatus_;
  double motors_speeds_[3];
  double trimvalue_ = 0.0;
  /* raw flipper offset from neutral, see set_robot_velocity() */
  double flipper_cmd_ = 0.0;
  /* Flipper reversal gate. The board ramps flipper duty (248 duty/s), so a direct
   * +55 -> -55 change keeps the flipper going the old way for ~1.5 s / ~29 deg
   * (bench 2026-11-23, FW 20007), while a neutral command stops it at once. On a
   * change of direction the driver sends neutral for FLIPPER_REVERSAL_HOLD_MS_
   * first, then the new direction ramps up from zero. */
  static constexpr int FLIPPER_REVERSAL_HOLD_MS_ = 60;
  int flipper_last_sign_ = 0;
  std::chrono::steady_clock::time_point flipper_hold_until_{};
  ProFrameParser parser_;
  /* steady_clock ns of the last checksummed reply, -1 = none yet; written by
   * the reader, read lock-free by link_up() */
  std::atomic<int64_t> last_valid_frame_ns_{-1};
  std::atomic<bool> running_{true};
  std::thread poll_thread_;
  std::thread link_monitor_thread_;
  std::mutex link_callback_mutex_;
  std::function<void(bool, long)> link_callback_;
  std::thread motor_commands_update_thread_;
  bool estop_ = false;
  bool closed_loop_ = false;
  // firmware handshake state, all under robotstatus_mutex_
  enum HandshakePhase { HS_BUILD, HS_PROBE, HS_CAPS, HS_IDS, HS_ALIAS, HS_DONE };
  ProFirmwareInfo fw_;
  bool allow_unknown_firmware_ = false;
  HandshakePhase hs_phase_ = HS_BUILD;
  int hs_count_ = 0;
  uint16_t hs_build_ = 0;
  size_t hs_index_ = 0;
  unsigned long hs_tick_ = 0;
  std::vector<uint16_t> hs_reg88_;
  std::vector<uint16_t> hs_reg28_;
  std::chrono::steady_clock::time_point hs_started_;
  ProPollScheduler poll_;
  unsigned long tx_frames_ = 0;
  // when each register last carried data (not 0x8000)
  std::array<std::chrono::steady_clock::time_point, 256> reg_updated_{};
  std::array<bool, 256> reg_seen_{};
  // replies carrying data per register (for poll_stats())
  std::array<unsigned long, 256> reg_replies_{};
  // registers a 0x8000-capable firmware said it does not implement
  std::vector<uint8_t> unsupported_regs_;
  // read once on 20003+ after the capability register
  const std::vector<uint8_t> ID_REGISTERS_ = {
      FW_SEMVER_MAJ_MIN, FW_SEMVER_PATCH,  FW_SOURCE_HASH_HI,
      FW_SOURCE_HASH_LO, FW_BUILD_YEAR,    FW_BUILD_MMDD,
      FW_BOOTLOADER_ID,  FW_PROTOCOL_VERSION, FW_BUILD_FLAGS};
  // Motor PID variables
  OdomControl motor1_control_;
  OdomControl motor2_control_;
  Control::robot_motion_mode_t robot_mode_;
  Control::pid_gains pid_;

  enum robot_motors { LEFT_MOTOR, RIGHT_MOTOR, FLIPPER_MOTOR };

  enum uart_param {
    REG_PWR_TOTAL_CURRENT = 0,
    REG_MOTOR_FB_RPM_LEFT = 2,
    REG_MOTOR_FB_RPM_RIGHT = 4,
    REG_FLIPPER_FB_POSITION_POT1 = 6,
    REG_FLIPPER_FB_POSITION_POT2 = 8,
    REG_MOTOR_FB_CURRENT_LEFT = 10,
    REG_MOTOR_FB_CURRENT_RIGHT = 12,
    REG_MOTOR_ENCODER_COUNT_LEFT = 14,
    REG_MOTOR_ENCODER_COUNT_RIGHT = 16,
    REG_MOTOR_FAULT_FLAG_LEFT = 18,
    REG_MOTOR_TEMP_LEFT = 20,
    REG_MOTOR_TEMP_RIGHT = 22,
    REG_PWR_BAT_VOLTAGE_A = 24,
    REG_PWR_BAT_VOLTAGE_B = 26,
    EncoderInterval_0 = 28,
    EncoderInterval_1 = 30,
    EncoderInterval_2 = 32,
    REG_ROBOT_REL_SOC_A = 34,
    REG_ROBOT_REL_SOC_B = 36,
    REG_MOTOR_CHARGER_STATE = 38,
    BuildNO = 40,
    REG_PWR_A_CURRENT = 42,
    REG_PWR_B_CURRENT = 44,
    REG_MOTOR_FLIPPER_ANGLE = 46,
    to_computer_REG_MOTOR_SIDE_FAN_SPEED = 48,
    to_computer_REG_MOTOR_SLOW_SPEED = 50,
    BATTERY_STATUS_A = 52,
    BATTERY_STATUS_B = 54,
    BATTERY_MODE_A = 56,
    BATTERY_MODE_B = 58,
    BATTERY_TEMP_A = 60,
    BATTERY_TEMP_B = 62,
    BATTERY_VOLTAGE_A = 64,
    BATTERY_VOLTAGE_B = 66,
    BATTERY_CURRENT_A = 68,
    BATTERY_CURRENT_B = 70,
    // 20003+ identity and diagnostic registers; the legacy builds alias
    // 72..98 to 12..38 through % 60 (or answer stale data on 2.0.0)
    FW_SEMVER_MAJ_MIN = 72,
    FW_SEMVER_PATCH = 74,
    FW_SOURCE_HASH_HI = 76,
    FW_SOURCE_HASH_LO = 78,
    FW_BUILD_YEAR = 80,
    FW_BUILD_MMDD = 82,
    FW_CAPABILITIES = 84,
    FW_BOOTLOADER_ID = 86,
    FW_ID_88 = 88,  // 2.0.0: REG_FW_VERSION 211; 20003+: BuildNO again
    FW_PROTOCOL_VERSION = 90,
    FW_BUILD_FLAGS = 92,
    FW_UART_ERRORS = 94,
    FW_FRAME_REJECTS = 96,
    // 20004+ (reg 84 bit 14); see ProBoardInfo
    FW_CAPABILITIES2 = 100,
    FW_PARAM_LAYOUT = 102,
    FW_PARAM_STATUS = 104,
    FW_PARAM_LAST_WRITE = 106,
    FW_PARAM_WRITES = 108,
    FW_DRIVE_MODE = 110,
    FW_LOOP_FAULTS = 112,
    FW_LOOP_FAULTS_STICKY = 114,
    FW_SETPOINT_LEFT = 116,
    FW_SETPOINT_RIGHT = 118,
    FW_MEASURED_LEFT = 120,
    FW_MEASURED_RIGHT = 122,
    FW_EFFORT_LEFT = 124,
    FW_EFFORT_RIGHT = 126,
    FW_INTEGRAL_LEFT = 128,
    FW_INTEGRAL_RIGHT = 130,
    FW_LOOP_COUNT = 132,
    FW_LOOP_MAX_DT = 134,
    FW_SAVE_STATUS = 138,
    FW_SELECTED_ID = 140,
    FW_SELECTED_MIN = 142,
    FW_SELECTED_MAX = 144,
    FW_SELECTED_DEFAULT = 146,
    FW_BOOT_RCON = 148,       // 20005
    FW_ABNORMAL_RESETS = 150, // 20005
    FW_LAST_TRAP = 152,       // 20005
    FW_BOOT_STAGE = 154,      // 20006
    FW_FLIPPER_OFFSET = 156,  // 20006
    FW_PARAM_BASE = 160,      // + 2 * id (160..222; 160..250 on 20008-cl)
    // 20007: odd registers, never a parameter readback
    FW_I2C2_STATUS = 201,
    FW_I2C2_TRANSACTIONS = 203,
    FW_I2C2_JOB_BASE = 205,   // + 2 * job, 205..213
    FW_FAN_DUTY = 215,
    FW_TEMP_1 = 217,
    FW_TEMP_2 = 219,
    FW_FAN_STATUS = 221,
    FW_OC_LAST = 223,
    FW_OC_TRIPS = 225,
    FW_OC_SINCE = 227,
    FW_OC_LOOP = 229,
    FW_OC_CURRENT_A = 231,
    FW_OC_CURRENT_B = 233,
    FW_OC_EFFORT_L = 235,
    FW_OC_EFFORT_R = 237,
    FW_OC_PEAK_A = 239,       // read clears
    FW_OC_PEAK_B = 241,       // read clears
    FW_OC_BACKOFF = 243,
    FW_SPEED_SHIFT = 245,
    FW_EST_USED = 247,        // 20008-cl: intervals averaged, lo L, hi R
    // 20009 (BuildNO >= 20009): odd registers, see ProFw20009
    FW9_I2C2_CLEARS = 101,
    FW9_I2C2_BUS = 103,
    FW9_I2C2_ERRORS = 105,
    FW9_I2C2_TIMEOUTS = 107,
    FW9_POWER_BUS = 109,
    FW9_NAME_A = 111,         // ..119
    FW9_NAME_B = 121,         // ..129
    FW9_THERMAL = 133,
    FW9_A3930 = 135,
    FW9_A3930_CHANGES = 137,
    FW9_THERMAL_T = 139,
    FW9_BIL = 141,
    FW9_BIL_COUNT = 143,
    FW9_OC_TRACE = 145,       // lo clears on read
    FW9_HOOK = 147,
    FW9_FF_SCALE = 149,
    FW9_PROBE_L = 151,
    FW9_PROBE_R = 153,
    FW9_FLIP_REVERSALS = 155,
    FW9_LOOP_SAMPLES = 157,
    FW9_LOWV = 131,
    FW9_FAN_TACH = 159,
    FW9_DIR_L = 249,
    FW9_DIR_R = 251,
    FW9_KICKS = 253,
    FW9_FAN_BOOT = 255,
    // implemented by no build: 0x8000 on 20003+, the previous reply's data
    // on the legacy builds
    REG_PROBE_UNUSED = 1
  };
};
