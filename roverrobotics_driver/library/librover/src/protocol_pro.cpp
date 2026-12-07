#include "protocol_pro.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <memory>

namespace RoverRobotics {

// fw_params.c fwp_meta[] of FW 20004..20006 (layout 0x0117)
const ProFwParamSpec PRO_FW_PARAMS_0117[PRO_FW_PARAM_COUNT_0117] = {
    {"kp", "KP", "1e-4 duty/ERPM", 150, 0, 10000, false},
    {"ki", "KI", "1e-3 duty/(ERPM*s)", 60, 0, 10000, false},
    {"ks_l", "KS_L", "0.1 duty, forward", 640, 0, 3000, false},
    {"ks_r", "KS_R", "0.1 duty, forward", 720, 0, 3000, false},
    {"kv_l", "KV_L", "1e-5 duty/ERPM", 1843, 0, 20000, false},
    {"kv_r", "KV_R", "1e-5 duty/ERPM", 1843, 0, 20000, false},
    {"i_max", "I_MAX", "duty", 1000, 0, 1000, false},
    {"u_max", "U_MAX", "duty", 1000, 0, 1000, false},
    {"meas_alpha", "MEAS_ALPHA", "1/1000 (0 = unfiltered)", 0, 0, 950, false},
    {"sp_accel", "SP_ACCEL", "ERPM/s (0 = off)", 0, 0, 32000, false},
    {"sp_decel", "SP_DECEL", "ERPM/s (0 = off)", 0, 0, 32000, false},
    {"sp_scale", "SP_SCALE", "0.1 ERPM per byte step", 2817, 100, 3000, false},
    {"watchdog_ms", "WATCHDOG_MS", "ms", 333, 100, 1000, true},
    {"tach_stale_ms", "TACH_STALE_MS", "ms", 250, 50, 1000, false},
    {"tach_fault_ms", "TACH_FAULT_MS", "ms", 500, 100, 5000, false},
    {"tach_fault_u", "TACH_FAULT_U", "duty", 150, 20, 1000, false},
    {"ilim_l", "ILIM_L", "motor current counts (0 = off)", 0, 0, 1023, true},
    {"ilim_r", "ILIM_R", "motor current counts (0 = off)", 0, 0, 1023, true},
    {"bat_oc_trip", "BAT_OC_TRIP", "battery-side current counts", 512, 200, 512, true},
    {"flipper_min", "FLIPPER_MIN", "duty (0 = off)", 0, 0, 500, false},
    {"lowv_warn", "LOWV_WARN", "cell ADC counts (0 = off)", 0, 0, 1023, true},
    {"ks_l_rev", "KS_L_REV", "0.1 duty, reverse", 720, 0, 3000, false},
    {"ks_r_rev", "KS_R_REV", "0.1 duty, reverse", 720, 0, 3000, false},
};

// fw_params.c fwp_meta[] of FW 20007 (layout 0x0120): ids 0..22 as above
// except SP_ACCEL / SP_DECEL / SP_SCALE, ids 23..31 appended
const ProFwParamSpec PRO_FW_PARAMS_0120[PRO_FW_PARAM_COUNT_0120] = {
    {"kp", "KP", "1e-4 duty/ERPM", 150, 0, 10000, false},
    {"ki", "KI", "1e-3 duty/(ERPM*s)", 60, 0, 10000, false},
    {"ks_l", "KS_L", "0.1 duty, forward", 640, 0, 3000, false},
    {"ks_r", "KS_R", "0.1 duty, forward", 720, 0, 3000, false},
    {"kv_l", "KV_L", "1e-5 duty/ERPM", 1843, 0, 20000, false},
    {"kv_r", "KV_R", "1e-5 duty/ERPM", 1843, 0, 20000, false},
    {"i_max", "I_MAX", "duty", 1000, 0, 1000, false},
    {"u_max", "U_MAX", "duty", 1000, 0, 1000, false},
    {"meas_alpha", "MEAS_ALPHA", "1/1000 (0 = unfiltered)", 0, 0, 950, false},
    {"sp_accel", "SP_ACCEL", "ERPM/s (FW 20007: 2000..32000; 20004..20006 also 0 = off)",
     20000, 2000, 32000, false},
    {"sp_decel", "SP_DECEL", "ERPM/s (0 = unlimited; a zero command always stops at once)",
     28000, 0, 32000, false},
    {"sp_scale", "SP_SCALE", "0.1 ERPM per byte step (max 3000 before FW 20007)", 2817, 100,
     5000, false},
    {"watchdog_ms", "WATCHDOG_MS", "ms", 333, 100, 1000, true},
    {"tach_stale_ms", "TACH_STALE_MS", "ms", 250, 50, 1000, false},
    {"tach_fault_ms", "TACH_FAULT_MS", "ms", 500, 100, 5000, false},
    {"tach_fault_u", "TACH_FAULT_U", "duty", 150, 20, 1000, false},
    {"ilim_l", "ILIM_L", "motor current counts (0 = off)", 0, 0, 1023, true},
    {"ilim_r", "ILIM_R", "motor current counts (0 = off)", 0, 0, 1023, true},
    {"bat_oc_trip", "BAT_OC_TRIP", "battery-side current counts", 512, 200, 512, true},
    {"flipper_min", "FLIPPER_MIN", "duty (0 = off)", 0, 0, 500, false},
    {"lowv_warn", "LOWV_WARN", "cell ADC counts (0 = off)", 0, 0, 1023, true},
    {"ks_l_rev", "KS_L_REV", "0.1 duty, reverse", 720, 0, 3000, false},
    {"ks_r_rev", "KS_R_REV", "0.1 duty, reverse", 720, 0, 3000, false},
    {"ol_ramp", "OL_RAMP", "duty/s, open-loop drive ramp (0 to full = 1000/rate s)", 660,
     100, 2000, false},
    {"u_slew", "U_SLEW", "duty/s, closed-loop effort rise limit above kS", 660, 100, 10000,
     false},
    {"oc_holdoff_ms", "OC_HOLDOFF_MS", "ms, effort 0 after a battery trip clears", 500, 100,
     5000, true},
    {"oc_ramp", "OC_RAMP", "duty/s, effort rise limit in the ramp-back (<= U_SLEW)", 330,
     50, 2000, true},
    {"oc_latch_n", "OC_LATCH_N", "battery trips within OC_WINDOW_MS that latch effort 0", 3,
     1, 10, true},
    {"oc_window_ms", "OC_WINDOW_MS", "ms", 10000, 1000, 30000, true},
    {"fan_t_start", "FAN_T_START", "deg C, fan profile start (50 % duty)", 40, 25, 50, true},
    {"fan_t_full", "FAN_T_FULL", "deg C, fan profile 100 % (used as >= start + 4)", 50, 30,
     70, true},
    {"fan_motion_min", "FAN_MOTION_MIN",
     "fan duty 0..240 (240 = 100 %) while the tracks move and 5 s after, 0 = off", 120, 0,
     240, true},
};

// fw_params.c fwp_meta[] of FW 20008-cl (layout 0x012E): ids 0..31 as 0x0120
// except the KP default (150 -> 250), ids 32..45 appended
const ProFwParamSpec PRO_FW_PARAMS_012E[PRO_FW_PARAM_COUNT_012E] = {
    {"kp", "KP", "1e-4 duty/ERPM (default 150 before FW 20008-cl)", 250, 0, 10000, false},
    {"ki", "KI", "1e-3 duty/(ERPM*s)", 60, 0, 10000, false},
    {"ks_l", "KS_L", "0.1 duty, forward", 640, 0, 3000, false},
    {"ks_r", "KS_R", "0.1 duty, forward", 720, 0, 3000, false},
    {"kv_l", "KV_L", "1e-5 duty/ERPM", 1843, 0, 20000, false},
    {"kv_r", "KV_R", "1e-5 duty/ERPM", 1843, 0, 20000, false},
    {"i_max", "I_MAX", "duty", 1000, 0, 1000, false},
    {"u_max", "U_MAX", "duty", 1000, 0, 1000, false},
    {"meas_alpha", "MEAS_ALPHA", "1/1000 (0 = unfiltered)", 0, 0, 950, false},
    {"sp_accel", "SP_ACCEL", "ERPM/s (FW 20007: 2000..32000; 20004..20006 also 0 = off)",
     20000, 2000, 32000, false},
    {"sp_decel", "SP_DECEL", "ERPM/s (0 = unlimited; a zero command always stops at once)",
     28000, 0, 32000, false},
    {"sp_scale", "SP_SCALE", "0.1 ERPM per byte step (max 3000 before FW 20007)", 2817, 100,
     5000, false},
    {"watchdog_ms", "WATCHDOG_MS", "ms", 333, 100, 1000, true},
    {"tach_stale_ms", "TACH_STALE_MS", "ms", 250, 50, 1000, false},
    {"tach_fault_ms", "TACH_FAULT_MS", "ms", 500, 100, 5000, false},
    {"tach_fault_u", "TACH_FAULT_U", "duty", 150, 20, 1000, false},
    {"ilim_l", "ILIM_L", "motor current counts (0 = off)", 0, 0, 1023, true},
    {"ilim_r", "ILIM_R", "motor current counts (0 = off)", 0, 0, 1023, true},
    {"bat_oc_trip", "BAT_OC_TRIP", "battery-side current counts", 512, 200, 512, true},
    {"flipper_min", "FLIPPER_MIN", "duty (0 = off)", 0, 0, 500, false},
    {"lowv_warn", "LOWV_WARN", "cell ADC counts (0 = off)", 0, 0, 1023, true},
    {"ks_l_rev", "KS_L_REV", "0.1 duty, reverse", 720, 0, 3000, false},
    {"ks_r_rev", "KS_R_REV", "0.1 duty, reverse", 720, 0, 3000, false},
    {"ol_ramp", "OL_RAMP", "duty/s, open-loop drive ramp (0 to full = 1000/rate s)", 660,
     100, 2000, false},
    {"u_slew", "U_SLEW", "duty/s, closed-loop effort rise limit above kS", 660, 100, 10000,
     false},
    {"oc_holdoff_ms", "OC_HOLDOFF_MS", "ms, effort 0 after a battery trip clears", 500, 100,
     5000, true},
    {"oc_ramp", "OC_RAMP", "duty/s, effort rise limit in the ramp-back (<= U_SLEW)", 330,
     50, 2000, true},
    {"oc_latch_n", "OC_LATCH_N", "battery trips within OC_WINDOW_MS that latch effort 0", 3,
     1, 10, true},
    {"oc_window_ms", "OC_WINDOW_MS", "ms", 10000, 1000, 30000, true},
    {"fan_t_start", "FAN_T_START", "deg C, fan profile start (50 % duty)", 40, 25, 50, true},
    {"fan_t_full", "FAN_T_FULL", "deg C, fan profile 100 % (used as >= start + 4)", 50, 30,
     70, true},
    {"fan_motion_min", "FAN_MOTION_MIN",
     "fan duty 0..240 (240 = 100 %) while the tracks move and 5 s after, 0 = off", 120, 0,
     240, true},
    {"est_edges", "EST_EDGES",
     "edge intervals averaged by the speed estimate (0 = the 20007 single period)", 6, 0, 7,
     false},
    {"est_win_ms", "EST_WIN_MS", "ms, longest span of the averaged intervals", 40, 5, 200,
     false},
    {"est_decay", "EST_DECAY",
     "1/100 mean periods without an edge before the estimate decays (100 = the 20007 rule)",
     150, 100, 400, false},
    {"ks_run_l", "KS_RUN_L", "0.1 duty, left forward running friction (0 = use KS_L)", 606, 0,
     3000, false},
    {"ks_run_r", "KS_RUN_R", "0.1 duty, right forward running friction (0 = use KS_R)", 621,
     0, 3000, false},
    {"ks_run_l_rev", "KS_RUN_L_REV",
     "0.1 duty, left reverse running friction (0 = use KS_L_REV)", 596, 0, 3000, false},
    {"ks_run_r_rev", "KS_RUN_R_REV",
     "0.1 duty, right reverse running friction (0 = use KS_R_REV)", 625, 0, 3000, false},
    {"v_break", "V_BREAK",
     "ERPM, below it the friction term blends to the break-away KS (0 = off)", 0, 0, 5000,
     false},
    {"ka", "KA", "1e-6 duty per ERPM/s of setpoint change (0 = off)", 900, 0, 10000, false},
    {"kv_hi", "KV_HI", "1e-5 duty/ERPM added above V_KNEE (0 = off)", 0, 0, 2000, false},
    {"v_knee", "V_KNEE", "ERPM, where KV_HI starts", 14000, 1000, 32000, false},
    {"kp_lo", "KP_LO", "1e-4 duty/ERPM at V_SCHED and below (0 = KP everywhere)", 0, 0, 10000,
     false},
    {"v_sched", "V_SCHED", "ERPM, KP_LO up to it, KP from 2 x V_SCHED", 0, 0, 10000, false},
    {"cl_flags", "CL_FLAGS",
     "bit 0 slew-aware integration, bit 1 start without P (0 = the 20007 rules)", 3, 0, 3,
     false},
};

// fw_params.c fwp_meta[] of FW 20009 (layout 0x0130): ids 0..45 as 0x012E
// except the TACH_FAULT_U default (150 -> 400) and CL_FLAGS (default 3 -> 15,
// bits 2 and 3 on; range 0..511, bit 8 the low-voltage derate), ids 46..47
// appended
const ProFwParamSpec PRO_FW_PARAMS[PRO_FW_PARAM_COUNT] = {
    {"kp", "KP", "1e-4 duty/ERPM (default 150 before FW 20008-cl)", 250, 0, 10000, false},
    {"ki", "KI", "1e-3 duty/(ERPM*s)", 60, 0, 10000, false},
    {"ks_l", "KS_L", "0.1 duty, forward", 640, 0, 3000, false},
    {"ks_r", "KS_R", "0.1 duty, forward", 720, 0, 3000, false},
    {"kv_l", "KV_L", "1e-5 duty/ERPM", 1843, 0, 20000, false},
    {"kv_r", "KV_R", "1e-5 duty/ERPM", 1843, 0, 20000, false},
    {"i_max", "I_MAX", "duty", 1000, 0, 1000, false},
    {"u_max", "U_MAX", "duty", 1000, 0, 1000, false},
    {"meas_alpha", "MEAS_ALPHA", "1/1000 (0 = unfiltered)", 0, 0, 950, false},
    {"sp_accel", "SP_ACCEL", "ERPM/s (FW 20007: 2000..32000; 20004..20006 also 0 = off)",
     20000, 2000, 32000, false},
    {"sp_decel", "SP_DECEL", "ERPM/s (0 = unlimited; a zero command always stops at once)",
     28000, 0, 32000, false},
    {"sp_scale", "SP_SCALE", "0.1 ERPM per byte step (max 3000 before FW 20007)", 2817, 100,
     5000, false},
    {"watchdog_ms", "WATCHDOG_MS", "ms", 333, 100, 1000, true},
    {"tach_stale_ms", "TACH_STALE_MS", "ms", 250, 50, 1000, false},
    {"tach_fault_ms", "TACH_FAULT_MS", "ms", 500, 100, 5000, false},
    {"tach_fault_u", "TACH_FAULT_U", "duty (default 150 before FW 20009)", 400, 20, 1000, false},
    {"ilim_l", "ILIM_L", "motor current counts (0 = off)", 0, 0, 1023, true},
    {"ilim_r", "ILIM_R", "motor current counts (0 = off)", 0, 0, 1023, true},
    {"bat_oc_trip", "BAT_OC_TRIP", "battery-side current counts", 512, 200, 512, true},
    {"flipper_min", "FLIPPER_MIN", "duty (0 = off)", 0, 0, 500, false},
    {"lowv_warn", "LOWV_WARN", "cell ADC counts (0 = off)", 0, 0, 1023, true},
    {"ks_l_rev", "KS_L_REV", "0.1 duty, reverse", 720, 0, 3000, false},
    {"ks_r_rev", "KS_R_REV", "0.1 duty, reverse", 720, 0, 3000, false},
    {"ol_ramp", "OL_RAMP", "duty/s, open-loop drive ramp (0 to full = 1000/rate s)", 660,
     100, 2000, false},
    {"u_slew", "U_SLEW", "duty/s, closed-loop effort rise limit above kS", 660, 100, 10000,
     false},
    {"oc_holdoff_ms", "OC_HOLDOFF_MS", "ms, effort 0 after a battery trip clears", 500, 100,
     5000, true},
    {"oc_ramp", "OC_RAMP", "duty/s, effort rise limit in the ramp-back (<= U_SLEW)", 330,
     50, 2000, true},
    {"oc_latch_n", "OC_LATCH_N", "battery trips within OC_WINDOW_MS that latch effort 0", 3,
     1, 10, true},
    {"oc_window_ms", "OC_WINDOW_MS", "ms", 10000, 1000, 30000, true},
    {"fan_t_start", "FAN_T_START", "deg C, fan profile start (50 % duty)", 40, 25, 50, true},
    {"fan_t_full", "FAN_T_FULL", "deg C, fan profile 100 % (used as >= start + 4)", 50, 30,
     70, true},
    {"fan_motion_min", "FAN_MOTION_MIN",
     "fan duty 0..240 (240 = 100 %) while the tracks move and 5 s after, 0 = off", 120, 0,
     240, true},
    {"est_edges", "EST_EDGES",
     "edge intervals averaged by the speed estimate (0 = the 20007 single period)", 6, 0, 7,
     false},
    {"est_win_ms", "EST_WIN_MS", "ms, longest span of the averaged intervals", 40, 5, 200,
     false},
    {"est_decay", "EST_DECAY",
     "1/100 mean periods without an edge before the estimate decays (100 = the 20007 rule)",
     150, 100, 400, false},
    {"ks_run_l", "KS_RUN_L", "0.1 duty, left forward running friction (0 = use KS_L)", 606, 0,
     3000, false},
    {"ks_run_r", "KS_RUN_R", "0.1 duty, right forward running friction (0 = use KS_R)", 621,
     0, 3000, false},
    {"ks_run_l_rev", "KS_RUN_L_REV",
     "0.1 duty, left reverse running friction (0 = use KS_L_REV)", 596, 0, 3000, false},
    {"ks_run_r_rev", "KS_RUN_R_REV",
     "0.1 duty, right reverse running friction (0 = use KS_R_REV)", 625, 0, 3000, false},
    {"v_break", "V_BREAK",
     "ERPM, below it the friction term blends to the break-away KS (0 = off)", 0, 0, 5000,
     false},
    {"ka", "KA", "1e-6 duty per ERPM/s of setpoint change (0 = off)", 900, 0, 10000, false},
    {"kv_hi", "KV_HI", "1e-5 duty/ERPM added above V_KNEE (0 = off)", 0, 0, 2000, false},
    {"v_knee", "V_KNEE", "ERPM, where KV_HI starts", 14000, 1000, 32000, false},
    {"kp_lo", "KP_LO", "1e-4 duty/ERPM at V_SCHED and below (0 = KP everywhere)", 0, 0, 10000,
     false},
    {"v_sched", "V_SCHED", "ERPM, KP_LO up to it, KP from 2 x V_SCHED", 0, 0, 10000, false},
    {"cl_flags", "CL_FLAGS",
     "bit 0 slew-aware integration, 1 start without P (0 = the 20007 rules); FW 20009: "
     "2 stick-slip hold, 3 DIRO glitch filter, 4 thermal derate, 5 battery soft limit, "
     "6 voltage feedforward, 7 Timer4 100 Hz loop, 8 low-voltage derate",
     15, 0, 511, false},
    {"flip_ramp", "FLIP_RAMP", "duty/s, open-loop flipper ramp", 248, 50, 2000, false},
    {"bat_ilim_pct", "BAT_ILIM_PCT",
     "% of BAT_OC_TRIP, battery soft limit (used only with CL_FLAGS bit 5)", 80, 50, 95,
     true},
};

int pro_fw_param_count(long layout) {
  if (layout == PRO_FW_PARAM_LAYOUT) return PRO_FW_PARAM_COUNT_0117;
  if (layout == PRO_FW_PARAM_LAYOUT_0120) return PRO_FW_PARAM_COUNT_0120;
  if (layout == PRO_FW_PARAM_LAYOUT_012E) return PRO_FW_PARAM_COUNT_012E;
  if (layout == PRO_FW_PARAM_LAYOUT_0130) return PRO_FW_PARAM_COUNT;
  return 0;
}

const ProFwParamSpec *pro_fw_param_table(long layout) {
  if (layout == PRO_FW_PARAM_LAYOUT) return PRO_FW_PARAMS_0117;
  if (layout == PRO_FW_PARAM_LAYOUT_0120) return PRO_FW_PARAMS_0120;
  if (layout == PRO_FW_PARAM_LAYOUT_012E) return PRO_FW_PARAMS_012E;
  if (layout == PRO_FW_PARAM_LAYOUT_0130) return PRO_FW_PARAMS;
  return nullptr;
}

const char *pro_fw_layout_firmware(long layout) {
  if (layout == PRO_FW_PARAM_LAYOUT) return "FW 20004..20006";
  if (layout == PRO_FW_PARAM_LAYOUT_0120) return "FW 20007";
  if (layout == PRO_FW_PARAM_LAYOUT_012E) return "FW 20008-cl";
  if (layout == PRO_FW_PARAM_LAYOUT_0130) return "FW 20009";
  return "";
}

bool pro_fw_layout_has_cl(long layout) {
  return layout == PRO_FW_PARAM_LAYOUT_012E || layout == PRO_FW_PARAM_LAYOUT_0130;
}

std::vector<std::string> ProBatteryCalibration::validate() {
  std::vector<std::string> out;
  const char *names[2] = {"battery_volts_per_count_a", "battery_volts_per_count_b"};
  const double defaults[2] = {PRO_BATTERY_V_PER_COUNT_A_DEFAULT,
                              PRO_BATTERY_V_PER_COUNT_B_DEFAULT};
  for (int i = 0; i < 2; i++) {
    const double v = volts_per_count[i];
    if (std::isfinite(v) && v >= PRO_BATTERY_V_PER_COUNT_MIN &&
        v <= PRO_BATTERY_V_PER_COUNT_MAX) {
      continue;
    }
    char line[160];
    std::snprintf(line, sizeof(line), "%s %g V/count outside [%.4f, %.4f], using %.5f",
                  names[i], v, PRO_BATTERY_V_PER_COUNT_MIN, PRO_BATTERY_V_PER_COUNT_MAX,
                  defaults[i]);
    out.push_back(line);
    volts_per_count[i] = defaults[i];
  }
  return out;
}

double ProBatteryCalibration::volts(int section, long counts) const {
  if (section < 0 || section > 1 || counts < 0) return std::nan("");
  return pro_vcell_volts(counts, volts_per_count[section]);
}

ProPowerSupplyStatus pro_power_supply_status(long charger_state, double percentage) {
  if (charger_state < 0) return PRO_SUPPLY_UNKNOWN;
  if (charger_state == PRO_CHARGER_ON_DOCK) {
    return percentage >= 100.0 ? PRO_SUPPLY_FULL : PRO_SUPPLY_CHARGING;
  }
  return PRO_SUPPLY_DISCHARGING;
}

bool pro_board_booting(const ProBoardInfo &b) {
  return b.applicable &&
         (b.phase == ProBoardInfo::PHASE_CAPS || b.phase == ProBoardInfo::PHASE_BOOT);
}

double pro_battery_volts(const robotData &d, const ProBatteryCalibration &cal,
                         bool reg24_is_voltage, bool booting) {
  const long counts = d.pro_battery_counts[0];
  if (!reg24_is_voltage || booting || !d.pro_battery_fresh[0] || counts <= 0) {
    return std::nan("");
  }
  return cal.volts(0, counts);
}

ProPowerSupplyStatus pro_battery_supply_status(const robotData &d, bool booting,
                                               double percentage) {
  if (booting || !d.pro_charger_fresh || d.pro_charger_state == 0) return PRO_SUPPLY_UNKNOWN;
  return pro_power_supply_status(d.pro_charger_state, percentage);
}

std::string pro_cl_flag_names(long flags) {
  static const char *const names[9] = {"slew_integration", "start_without_p", "stick",
                                       "dir_glitch",       "thermal_derate",  "bat_ilim",
                                       "voltage_ff",       "timer4_sched",    "lowv_derate"};
  if (flags < 0) return "";
  std::string out;
  for (int i = 0; i < 9; i++) {
    if (flags & (1L << i)) out += (out.empty() ? "" : "|") + std::string(names[i]);
  }
  return out;
}

long pro_fw_param_first_layout(int id) {
  if (id < 0 || id >= PRO_FW_PARAM_COUNT) return 0;
  if (id < PRO_FW_PARAM_COUNT_0117) return PRO_FW_PARAM_LAYOUT;
  if (id < PRO_FW_PARAM_COUNT_0120) return PRO_FW_PARAM_LAYOUT_0120;
  if (id < PRO_FW_PARAM_COUNT_012E) return PRO_FW_PARAM_LAYOUT_012E;
  return PRO_FW_PARAM_LAYOUT_0130;
}

long pro_fw_param_off_value(int id) {
  switch (id) {
    case 32:  // EST_EDGES: the 20007 single-period estimate
    case 35:  // KS_RUN_*: the break-away KS as the intercept
    case 36:
    case 37:
    case 38:
    case 39:  // V_BREAK
    case 40:  // KA
    case 41:  // KV_HI
    case 43:  // KP_LO
    case 45:  // CL_FLAGS: the 20007 integration and start
      return 0;
    default:
      return -1;
  }
}

const char *pro_fw_profile_name(ProFwProfile profile) {
  return profile == PRO_FW_PROFILE_20007 ? "20007" : "configured";
}

bool pro_fw_profile_parse(const std::string &name, ProFwProfile &profile) {
  if (name == "configured" || name == "20008" || name.empty()) {
    profile = PRO_FW_PROFILE_CONFIGURED;
  } else if (name == "20007") {
    profile = PRO_FW_PROFILE_20007;
  } else {
    return false;
  }
  return true;
}

void pro_fw_param_range(int id, long &lo, long &hi) {
  lo = 0;
  hi = 0;
  if (id < 0 || id >= PRO_FW_PARAM_COUNT) return;
  lo = PRO_FW_PARAMS[id].min;
  hi = PRO_FW_PARAMS[id].max;
  if (id < PRO_FW_PARAM_COUNT_012E) {
    lo = std::min<long>(lo, PRO_FW_PARAMS_012E[id].min);
    hi = std::max<long>(hi, PRO_FW_PARAMS_012E[id].max);
  }
  if (id < PRO_FW_PARAM_COUNT_0120) {
    lo = std::min<long>(lo, PRO_FW_PARAMS_0120[id].min);
    hi = std::max<long>(hi, PRO_FW_PARAMS_0120[id].max);
  }
  if (id < PRO_FW_PARAM_COUNT_0117) {
    lo = std::min<long>(lo, PRO_FW_PARAMS_0117[id].min);
    hi = std::max<long>(hi, PRO_FW_PARAMS_0117[id].max);
  }
}

int pro_fw_param_id(const std::string &name) {
  for (int i = 0; i < PRO_FW_PARAM_COUNT; i++) {
    if (name == PRO_FW_PARAMS[i].name) return i;
  }
  return -1;
}

std::string pro_fw_param_ros_name(int id) {
  if (id == PRO_FW_FLIPPER_OFFSET_ID) return "fw.flipper_offset";
  if (id < 0 || id >= PRO_FW_PARAM_COUNT) return "";
  return std::string(PRO_FW_PARAMS[id].protection ? "fw_protection." : "fw.") +
         PRO_FW_PARAMS[id].name;
}

int pro_fw_param_from_ros_name(const std::string &ros_name) {
  if (ros_name == "fw.flipper_offset") return PRO_FW_FLIPPER_OFFSET_ID;
  for (int i = 0; i < PRO_FW_PARAM_COUNT; i++) {
    if (ros_name == pro_fw_param_ros_name(i)) return i;
  }
  return -1;
}

const char *pro_control_mode_name(ProControlMode mode) {
  switch (mode) {
    case PRO_HOST_CLOSED_LOOP:
      return "host_closed_loop";
    case PRO_FIRMWARE_CLOSED_LOOP:
      return "firmware_closed_loop";
    default:
      return "open_loop";
  }
}

bool pro_host_ff_value_ok(const std::string &field, double value) {
  if (!std::isfinite(value) || value < 0.0) return false;
  if (field == "ks_l" || field == "ks_r" || field == "ks_l_rev" || field == "ks_r_rev") {
    return value <= PRO_HOST_KS_MAX;
  }
  if (field == "kv_l" || field == "kv_r") return value <= PRO_HOST_KV_MAX;
  return false;
}

int pro_motor_byte(double offset) {
  // clamp before the int conversion: a double outside the int range (or NaN)
  // converts to INT_MIN, which would clamp to full power the other way
  if (!std::isfinite(offset)) return 125;
  return static_cast<int>(std::lround(std::clamp(offset + 125.0, 0.0, 250.0)));
}

double pro_flipper_command(double angular_y) {
  if (!std::isfinite(angular_y)) return 0.0;
  return std::clamp(angular_y, -PRO_FLIPPER_COMMAND_MAX, PRO_FLIPPER_COMMAND_MAX);
}

ProBoardInfo::ProBoardInfo() {
  value.fill(-1);
  target.fill(-1);
  target_source.fill(TARGET_BASE);
  for (int i = 0; i < PRO_FW_PARAM_COUNT; i++) {
    const ProFwParamSpec &spec = i < PRO_FW_PARAM_COUNT_0120 ? PRO_FW_PARAMS_0120[i]
                                                             : PRO_FW_PARAMS[i];
    min[i] = spec.min;
    max[i] = spec.max;
    def[i] = spec.def;
  }
}

const char *ProBoardInfo::target_source_name(int source) {
  switch (source) {
    case TARGET_LAYOUT:
      return "per-layout value";
    case TARGET_PROFILE:
      return "fw_profile 20007";
    case TARGET_LIVE:
      return "live set";
    default:
      return "fw.*";
  }
}

const char *ProBoardInfo::phase_name(Phase phase) {
  switch (phase) {
    case PHASE_CAPS:
      return "capabilities";
    case PHASE_BOOT:
      return "booting";
    case PHASE_BOUNDS:
      return "bounds";
    case PHASE_VALUES:
      return "values";
    case PHASE_SYNC:
      return "sync";
    case PHASE_MODE:
      return "mode";
    case PHASE_READY:
      return "ready";
    case PHASE_JOB:
      return "busy";
    default:
      return "none";
  }
}

const char *ProBoardInfo::write_result_name(int code) {
  switch (code) {
    case WR_NONE:
      return "NONE";
    case WR_OK:
      return "OK";
    case WR_BAD_ID:
      return "BAD_ID";
    case WR_OUT_OF_RANGE:
      return "OUT_OF_RANGE";
    case WR_ABORTED:
      return "ABORTED";
    case WR_NOT_NEUTRAL:
      return "NOT_NEUTRAL";
    case WR_BUSY:
      return "BUSY";
    case WR_STORE_ERR:
      return "STORE_ERR";
    default:
      return "UNKNOWN";
  }
}

static std::string bit_names(long bits, const char *const names[], int count) {
  std::string out;
  if (bits < 0) return out;
  for (int i = 0; i < count; i++) {
    if (!(bits & (1L << i))) continue;
    if (!out.empty()) out += "|";
    out += names[i];
  }
  return out;
}

std::string ProBoardInfo::param_status_names(long status) {
  static const char *const names[] = {"LOADED",     "NO_TABLE",  "CRC_FAIL",
                                      "LAYOUT_FAIL", "RANGE_FAIL", "DIRTY",
                                      "SAVE_FAIL",  "EE_FAIL",   "GUARD",
                                      "MIGRATED"};
  return bit_names(status, names, 10);
}

std::string ProBoardInfo::loop_fault_names(long faults) {
  static const char *const names[] = {
      "TACH_L",   "TACH_R",       "ILIM_L",    "ILIM_R",      "SAT_L",
      "SAT_R",    "BAD_PERIOD_L", "BAD_PERIOD_R", "BAT_OC",   "LOW_VOLTAGE",
      "LOOP_SLOW", "PARAM_FALLBACK", "WATCHDOG", "CL_ACTIVE", "OC_LATCH"};
  return bit_names(faults, names, 15);
}

const char *ProBoardInfo::oc_state_name(long state) {
  switch (state) {
    case OC_NORMAL:
      return "normal";
    case OC_TRIP:
      return "trip active";
    case OC_HOLDOFF:
      return "hold-off";
    case OC_LATCHED:
      return "latched";
    case OC_RAMP_BACK:
      return "ramp-back";
    default:
      return "unknown";
  }
}

const char *ProBoardInfo::i2c2_job_name(int job) {
  static const char *const names[I2C2_JOBS] = {"temperature 1", "temperature 2",
                                               "fan duty", "battery A SMBus",
                                               "fan control"};
  return job >= 0 && job < I2C2_JOBS ? names[job] : "unknown";
}

std::string ProFirmwareInfo::family_name() const {
  switch (family) {
    case FAMILY_1_0_9:
      return "1.0.9";
    case FAMILY_2_0_0:
      return "2.0.0";
    case FAMILY_20002:
      return "20002";
    case FAMILY_ID_REGS:
      return "id_registers";
    case FAMILY_UNKNOWN:
      return "unknown";
    default:
      return "none";
  }
}

std::string ProFirmwareInfo::version() const {
  if (semver_major >= 0 && semver_minor >= 0 && semver_patch >= 0) {
    return std::to_string(semver_major) + "." + std::to_string(semver_minor) +
           "." + std::to_string(semver_patch);
  }
  switch (family) {
    case FAMILY_1_0_9:
      return "1.0.9";
    case FAMILY_2_0_0:
      return "2.0.0";
    case FAMILY_20002:
      return "2.0.2";
    default:
      return "";
  }
}

std::string ProFirmwareInfo::source_hash_hex() const {
  if (source_hash < 0) return "";
  char buf[24];
  std::snprintf(buf, sizeof(buf), "%08lx", source_hash);
  return buf;
}

std::string ProFirmwareInfo::build_date() const {
  if (build_year <= 0 || build_mmdd <= 0) return "";
  char buf[40];
  std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d", build_year,
                build_mmdd / 100, build_mmdd % 100);
  return buf;
}

std::string ProFirmwareInfo::summary() const {
  const std::string build = std::to_string(build_no);
  if (state != RESOLVED) {
    return build_no ? build + " (identifying)" : "not identified";
  }
  switch (family) {
    case FAMILY_1_0_9:
      return build + " (1.0.9 family)";
    case FAMILY_2_0_0:
      return build + " (2.0.0 family, version reg 211)";
    case FAMILY_20002:
      return build + " (fw 2.0.2, 1.0.9 lineage)";
    case FAMILY_ID_REGS: {
      std::string s = build + " (fw " +
                      (version().empty() ? std::string("?") : version());
      if (!source_hash_hex().empty()) s += ", src " + source_hash_hex();
      if (!build_date().empty()) s += ", " + build_date();
      return s + ")";
    }
    default:
      return build + (override_used ? " (unknown build, conservative profile)"
                                    : " (unknown build, no profile)");
  }
}

std::vector<ProFrameParser::Frame> ProFrameParser::feed(
    const std::vector<uint8_t> &bytes) {
  std::vector<Frame> frames;
  buffer_.insert(buffer_.end(), bytes.begin(), bytes.end());
  size_t i = 0;
  while (buffer_.size() - i >= FRAME_LEN) {
    if (buffer_[i] != START_BYTE) {
      i++;
      continue;
    }
    const uint8_t reg = buffer_[i + 1];
    const uint8_t data1 = buffer_[i + 2];
    const uint8_t data2 = buffer_[i + 3];
    const uint8_t checksum = 255 - (reg + data1 + data2) % 255;
    if (checksum != buffer_[i + 4]) {
      // not a frame after all; resync on the next start byte
      bad_frames_++;
      i++;
      continue;
    }
    frames.push_back({reg, static_cast<int16_t>((data1 << 8) + data2)});
    valid_frames_++;
    i += FRAME_LEN;
  }
  // what is left is shorter than a frame; keep it only from a start byte on
  while (i < buffer_.size() && buffer_[i] != START_BYTE) i++;
  buffer_.erase(buffer_.begin(), buffer_.begin() + i);
  return frames;
}

ProProtocolObject::ProProtocolObject(const char *device,
                                     std::string new_comm_type,
                                     Control::robot_motion_mode_t robot_mode,
                                     Control::pid_gains pid) {
  comm_type_ = new_comm_type;
  robot_mode_ = robot_mode;
  robotstatus_ = {};
  estop_ = false;
  motors_speeds_[LEFT_MOTOR] = MOTOR_NEUTRAL_;
  motors_speeds_[RIGHT_MOTOR] = MOTOR_NEUTRAL_;
  motors_speeds_[FLIPPER_MOTOR] = MOTOR_NEUTRAL_;
  poll_.build_recheck_s = BUILD_RECHECK_S_;
  pid_ = pid;
  PidGains oldgain = {pid_.kp, pid_.ki, pid_.kd};
  if (robot_mode_ != Control::OPEN_LOOP)
    closed_loop_ = true;
  else
    closed_loop_ = false;
  motor1_control_ = OdomControl(closed_loop_, oldgain, 1.5, 0);
  motor2_control_ = OdomControl(closed_loop_, oldgain, 1.5, 0);
  board_.mode_requested = closed_loop_ ? PRO_HOST_CLOSED_LOOP : PRO_OPEN_LOOP;
  board_.mode_active = board_.mode_requested;
  start_handshake();

  register_comm_base(device);

  // one frame per scheduler tick: the handshake, then the weighted poll
  poll_thread_ = std::thread([this]() { this->poll_loop(); });
  // Create a motor update thread with 30 mili second sleep timer
  motor_commands_update_thread_ =
      std::thread([this]() { this->motors_control_loop(CONTROL_PERIOD_MS_); });
  // link liveness on its own thread: it only reads a timestamp, so neither a
  // slow port nor a busy lock holder can delay a link-down
  link_monitor_thread_ = std::thread([this]() { this->link_monitor_loop(); });
}

ProProtocolObject::~ProProtocolObject() {
  {
    std::lock_guard<std::mutex> lock(robotstatus_mutex_);
    motors_speeds_[LEFT_MOTOR] = MOTOR_NEUTRAL_;
    motors_speeds_[RIGHT_MOTOR] = MOTOR_NEUTRAL_;
    motors_speeds_[FLIPPER_MOTOR] = MOTOR_NEUTRAL_;
  }
  running_ = false;
  if (link_monitor_thread_.joinable()) link_monitor_thread_.join();
  if (poll_thread_.joinable()) poll_thread_.join();
  if (motor_commands_update_thread_.joinable())
    motor_commands_update_thread_.join();
  // leave the board with an explicit stop rather than relying on its
  // comms watchdog
  if (comm_base_ && comm_type_ == "serial") {
    for (int i = 0; i < NEUTRAL_FRAMES_ON_EXIT_; i++) {
      comm_base_->write_to_device(pack_frame(MOTOR_NEUTRAL_, MOTOR_NEUTRAL_,
                                             MOTOR_NEUTRAL_,
                                             REG_MOTOR_FB_RPM_LEFT));
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    leave_closed_loop_on_exit();
  }
  // joins the read thread while the parser it calls into still exists
  comm_base_.reset();
}

void ProProtocolObject::update_drivetrim(double value) {
  if (!std::isfinite(value)) return;
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  trimvalue_ = std::max(-MAX_TRIM_, std::min(MAX_TRIM_, trimvalue_ + value));
}

void ProProtocolObject::send_estop(bool estop) {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  estop_ = estop;
  if (estop_) {
    // stop now, not on the next control pass
    motors_speeds_[LEFT_MOTOR] = MOTOR_NEUTRAL_;
    motors_speeds_[RIGHT_MOTOR] = MOTOR_NEUTRAL_;
    motors_speeds_[FLIPPER_MOTOR] = MOTOR_NEUTRAL_;
  }
}

robotData ProProtocolObject::status_request() {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  robotData data = robotstatus_;
  const auto now = std::chrono::steady_clock::now();
  fill_freshness(data, now);
  data.link_age_ms = link_age_ms();
  if (!link_up(now)) {
    // the control loop clears these too, but up to 30 ms later; a reading
    // from before the link loss must never reach odometry as current
    data.motor1_rpm = 0;
    data.motor2_rpm = 0;
    data.linear_vel = 0;
    data.angular_vel = 0;
  }
  return data;
}

robotData ProProtocolObject::info_request() {
  return status_request();
}

long ProProtocolObject::register_age_ms(
    uint8_t reg, std::chrono::steady_clock::time_point now) const {
  if (!reg_seen_[reg]) return -1;
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             now - reg_updated_[reg])
      .count();
}

void ProProtocolObject::fill_freshness(
    robotData &data, std::chrono::steady_clock::time_point now) const {
  // the older of a set of registers; -1 if any of them never answered
  auto oldest = [&](std::initializer_list<uint8_t> regs) {
    long age = -1;
    for (uint8_t reg : regs) {
      const long a = register_age_ms(reg, now);
      if (a < 0) return -1L;
      age = std::max(age, a);
    }
    return age;
  };
  data.tx_frames = tx_frames_;
  data.rpm_age_ms = oldest({REG_MOTOR_FB_RPM_LEFT, REG_MOTOR_FB_RPM_RIGHT});
  data.flipper_age_ms = oldest({REG_MOTOR_FLIPPER_ANGLE,
                                REG_FLIPPER_FB_POSITION_POT1,
                                REG_FLIPPER_FB_POSITION_POT2});
  switch (fw_.battery) {
    case ProFirmwareInfo::BATTERY_REG24:
      data.battery_age_ms = register_age_ms(REG_PWR_BAT_VOLTAGE_A, now);
      break;
    case ProFirmwareInfo::BATTERY_SOC_A:
      data.battery_age_ms = register_age_ms(REG_ROBOT_REL_SOC_A, now);
      break;
    default:
      data.battery_age_ms = -1;
      break;
  }
  // regs 24/26/38 (slow group): fresh within a few periods of their poll
  // rate (5 s at the least) while the link is up
  auto slow_fresh = [&](uint8_t reg, long age_ms) {
    double hz = poll_.rates().slow_hz;
    if (poll_.polls(reg)) hz = std::min(hz, poll_.rate_of(reg));
    const double stale_ms =
        std::max(5000.0, hz > 0.0 ? STALE_PERIODS_ * 1000.0 / hz : 5000.0);
    return link_up(now) && age_ms >= 0 && age_ms <= stale_ms;
  };
  const uint8_t battery_reg[2] = {REG_PWR_BAT_VOLTAGE_A, REG_PWR_BAT_VOLTAGE_B};
  for (int i = 0; i < 2; i++) {
    const long age = register_age_ms(battery_reg[i], now);
    data.pro_battery_age_ms[i] = age;
    data.pro_battery_fresh[i] = slow_fresh(battery_reg[i], age);
  }
  const long charger_age = register_age_ms(REG_MOTOR_CHARGER_STATE, now);
  data.pro_charger_age_ms = charger_age;
  data.pro_charger_fresh = slow_fresh(REG_MOTOR_CHARGER_STATE, charger_age);
  // a few periods of the RPM target, or of the scaled rate if that is slower
  double rpm_hz = poll_.rates().rpm_hz;
  if (poll_.polls(REG_MOTOR_FB_RPM_LEFT)) {
    rpm_hz = std::min(rpm_hz, poll_.rate_of(REG_MOTOR_FB_RPM_LEFT));
  }
  data.rpm_stale_ms = RPM_STALE_PERIODS_ * 1000.0 / rpm_hz;
  data.rpm_fresh = link_up(now) && data.rpm_age_ms >= 0 &&
                   data.rpm_age_ms <= data.rpm_stale_ms;
}

void ProProtocolObject::set_robot_velocity(double *controlarray) {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  robotstatus_.cmd_linear_vel = controlarray[0];
  robotstatus_.cmd_angular_vel = controlarray[1];
  // the control loop turns this into the flipper byte
  flipper_cmd_ = std::isfinite(controlarray[2]) ? controlarray[2] : 0.0;
  robotstatus_.cmd_ts = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now().time_since_epoch());
}

static int64_t steady_ns(std::chrono::steady_clock::time_point t) {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch())
      .count();
}

bool ProProtocolObject::link_up(
    std::chrono::steady_clock::time_point now) const {
  const int64_t last = last_valid_frame_ns_.load(std::memory_order_acquire);
  if (last < 0) return false;
  return steady_ns(now) - last <=
         std::chrono::nanoseconds(std::chrono::milliseconds(LINK_TIMEOUT_MS_)).count();
}

long ProProtocolObject::link_age_ms() const {
  const int64_t last = last_valid_frame_ns_.load(std::memory_order_acquire);
  if (last < 0) return -1;
  const int64_t age = steady_ns(std::chrono::steady_clock::now()) - last;
  return age < 0 ? 0 : static_cast<long>(age / 1000000);
}

void ProProtocolObject::set_link_callback(
    std::function<void(bool up, long age_ms)> callback) {
  std::lock_guard<std::mutex> lock(link_callback_mutex_);
  link_callback_ = std::move(callback);
}

void ProProtocolObject::link_monitor_loop() {
  bool reported_up = false;
  while (running_) {
    std::this_thread::sleep_for(std::chrono::milliseconds(LINK_MONITOR_MS_));
    const bool up = link_up(std::chrono::steady_clock::now());
    if (up == reported_up) continue;
    reported_up = up;
    if (!up) {
      // hold the motors now if nobody holds the lock; poll_loop() packs
      // neutral bytes for every frame while link_up() is false either way
      std::unique_lock<std::mutex> lock(robotstatus_mutex_, std::try_to_lock);
      if (lock.owns_lock()) {
        motors_speeds_[LEFT_MOTOR] = MOTOR_NEUTRAL_;
        motors_speeds_[RIGHT_MOTOR] = MOTOR_NEUTRAL_;
        motors_speeds_[FLIPPER_MOTOR] = MOTOR_NEUTRAL_;
        robotstatus_.motor1_rpm = 0;
        robotstatus_.motor2_rpm = 0;
        robotstatus_.linear_vel = 0;
        robotstatus_.angular_vel = 0;
      }
    }
    std::lock_guard<std::mutex> lock(link_callback_mutex_);
    if (link_callback_) link_callback_(up, link_age_ms());
  }
}

void ProProtocolObject::motors_control_loop(int sleeptime) {
  double linear_vel;
  double angular_vel;
  double rpm1;
  double rpm2;
  double trim;
  double flipper;

  auto time_last = std::chrono::steady_clock::now();

  while (running_) {
    std::this_thread::sleep_for(std::chrono::milliseconds(sleeptime));
    auto time_now = std::chrono::steady_clock::now();
    std::unique_lock<std::mutex> lock(robotstatus_mutex_);
    const int firmware = fw_.build_no;
    const double rpm_scale = fw_.rpm_scale;
    const bool fw_ready = motion_ready();
    linear_vel = robotstatus_.cmd_linear_vel;
    angular_vel = robotstatus_.cmd_angular_vel;
    rpm1 = robotstatus_.motor1_rpm;
    rpm2 = robotstatus_.motor2_rpm;
    trim = trimvalue_;
    flipper = flipper_cmd_;
    const bool estop = estop_;
    const bool link = link_up(time_now);
    float ctrl_update_elapsedtime =
        (std::chrono::duration_cast<std::chrono::milliseconds>(
             time_now.time_since_epoch()) -
         robotstatus_.cmd_ts)
            .count();
    float pid_update_elapsedtime =
        std::chrono::duration_cast<std::chrono::milliseconds>(time_now -
                                                              time_last)
            .count();
    robotstatus_.cmd_age_ms = ctrl_update_elapsedtime;
    robotstatus_.link_age_ms = link_age_ms();
    if (!link) {
      // whatever was last measured is stale; do not let it reach odometry
      robotstatus_.motor1_rpm = 0;
      robotstatus_.motor2_rpm = 0;
    }
    if (!link || !firmware_ready()) {
      // no odometry until the RPM scale is known
      robotstatus_.linear_vel = 0;
      robotstatus_.angular_vel = 0;
    }

    robotData freshness;
    fill_freshness(freshness, time_now);
    const bool rpm_fresh = freshness.rpm_fresh;
    if (ctrl_update_elapsedtime > CONTROL_LOOP_TIMEOUT_MS_ || estop || !link ||
        !fw_ready) {
      // the controller record shows the stop: no setpoint, no effort
      host_state_.mode = board_.mode_active;
      host_state_.valid = link && firmware_ready();
      for (int side = 0; side < 2; side++) {
        host_state_.setpoint[side] = 0;
        host_state_.effort[side] = 0;
        host_state_.integral[side] = 0;
        host_state_.measured[side] = (side ? rpm2 : rpm1) * rpm_scale;
      }
      host_state_t_ = time_now;
      host_driving_ = false;
      motors_speeds_[LEFT_MOTOR] = MOTOR_NEUTRAL_;
      motors_speeds_[RIGHT_MOTOR] = MOTOR_NEUTRAL_;
      motors_speeds_[FLIPPER_MOTOR] = MOTOR_NEUTRAL_;
      flipper_last_sign_ = 0;  // neutral stops the board's flipper ramp at once
      motor1_control_.reset();
      motor2_control_.reset();
      side_prev_[0] = side_prev_[1] = 0.0;
      dither_carry_ = {};  // the next start rounds afresh
      dither_sign_ = {};
      robotstatus_.motion_blocked =
          estop ? MOTION_SOFT_ESTOP
                : (link && !fw_ready)
                      ? MOTION_FIRMWARE
                      : (ctrl_update_elapsedtime > CONTROL_LOOP_TIMEOUT_MS_
                             ? MOTION_CMD_TIMEOUT
                             : MOTION_OK);
      time_last = time_now;
      continue;
    }
    robotstatus_.motion_blocked = MOTION_OK;
    lock.unlock();

    // turn shaping (skid compensation, spin cap) on the command; trim stays raw
    angular_vel = shaped_angular(angular_vel, linear_vel);
    if (angular_vel == 0) {
      if (linear_vel > 0) {
        angular_vel = trim;
      } else if (linear_vel < 0) {
        angular_vel = -trim;
      }
    }
    // skid-steer math
    double motor1_vel = linear_vel - 0.5 * wheel2wheelDistance * angular_vel;
    double motor2_vel = linear_vel + 0.5 * wheel2wheelDistance * angular_vel;
    {
      const double up = side_accel_.load(), down = side_decel_.load();
      const double dt_s = std::clamp(pid_update_elapsedtime / 1000.0, 0.0, 0.2);
      if (up > 0.0 && down > 0.0 && dt_s > 0.0) {
        turn_first_step(motor1_vel, motor2_vel, side_prev_[0], side_prev_[1], up, down, dt_s);
      }
      side_prev_[0] = motor1_vel;
      side_prev_[1] = motor2_vel;
    }
    if (motor1_vel == 0) motor1_control_.reset();
    if (motor2_vel == 0) motor2_control_.reset();
    // regs 2/4 are not motor RPM on any build; the profile says by how much
    rpm1 = rpm1 * rpm_scale;
    rpm2 = rpm2 * rpm_scale;
    double motor1_measured_vel = rpm1 / MOTOR_RPM_TO_MPS_RATIO_;
    double motor2_measured_vel = rpm2 / MOTOR_RPM_TO_MPS_RATIO_;
    lock.lock();
    // e-stop, a firmware change or the board gate closing may have come in
    // while unlocked; they win
    if (estop_ || !motion_ready()) {
      host_driving_ = false;
      time_last = time_now;
      continue;
    }
    // 8-bit commands: 50 bytes per m/s, through the host PID and
    // feedforward in host_closed_loop
    const double dt = pid_update_elapsedtime / 1000;
    motors_speeds_[LEFT_MOTOR] = host_side_byte(0, motor1_vel, motor1_measured_vel,
                                                dt, rpm_fresh, firmware);
    motors_speeds_[RIGHT_MOTOR] = host_side_byte(1, motor2_vel, motor2_measured_vel,
                                                 dt, rpm_fresh, firmware);
    host_state_.mode = board_.mode_active;
    host_state_.valid = true;
    host_state_t_ = time_now;
    host_driving_ = true;
    host_rpm_fresh_ = rpm_fresh;
    // clamp, never wrap: a wrapped byte reverses the flipper at full power
    int flipper_byte = pro_motor_byte(flipper);
    // reversal gate: neutral first, so the flipper stops instead of running on
    const int flipper_sign =
        flipper_byte > MOTOR_NEUTRAL_ ? 1 : (flipper_byte < MOTOR_NEUTRAL_ ? -1 : 0);
    if (flipper_sign != 0 && flipper_last_sign_ != 0 && flipper_sign != flipper_last_sign_) {
      flipper_hold_until_ =
          time_now + std::chrono::milliseconds(FLIPPER_REVERSAL_HOLD_MS_);
    }
    if (time_now < flipper_hold_until_) {
      flipper_byte = MOTOR_NEUTRAL_;
      flipper_last_sign_ = 0;
    } else {
      flipper_last_sign_ = flipper_sign;
    }
    motors_speeds_[FLIPPER_MOTOR] = flipper_byte;
    time_last = time_now;
  }
}

/* 1 m/s of track speed in ERPM (192 ERPM per wheel rev, 0.8179 m per rev) */
static constexpr double ERPM_PER_MPS = 14085.0;
/* open loop: 8 duty per byte step, 50 bytes per m/s */
static constexpr double DUTY_PER_BYTE = 8.0;
static constexpr double BYTES_PER_MPS = 50.0;

int ProProtocolObject::host_side_byte(int side, double cmd_vel, double measured_vel,
                                      double dt, bool rpm_fresh, int firmware) {
  OdomControl &c = side ? motor2_control_ : motor1_control_;
  const double integral_before = c.integral_error_;
  double out_vel = cmd_vel;
  if (!closed_loop_) {
    out_vel = c.run(cmd_vel, measured_vel, dt, firmware);  // feed-through
  } else if (rpm_fresh) {
    out_vel = c.run(cmd_vel, measured_vel, dt, firmware);
  } else if (cmd_vel != 0.0) {
    // RPM older than the freshness limit: no new error, hold the integral
    out_vel = cmd_vel + c.K_I_ * c.integral_error_;
  } else {
    out_vel = 0.0;
  }
  const double correction = closed_loop_ ? out_vel - cmd_vel : 0.0;
  double offset;  // bytes from neutral
  if (closed_loop_ && host_ff_.enabled() && cmd_vel != 0.0) {
    // firmware units: kS 0.1 duty, kV 1e-5 duty/ERPM
    const bool fwd = cmd_vel > 0.0;
    const double ks = side ? (fwd ? host_ff_.ks_r : host_ff_.ks_r_rev)
                           : (fwd ? host_ff_.ks_l : host_ff_.ks_l_rev);
    const double kv = side ? host_ff_.kv_r : host_ff_.kv_l;
    const double ff_duty =
        (fwd ? 1.0 : -1.0) * (ks * 0.1 + kv * 1e-5 * std::fabs(cmd_vel) * ERPM_PER_MPS);
    offset = ff_duty / DUTY_PER_BYTE + BYTES_PER_MPS * correction;
  } else if (cmd_vel == 0.0 && out_vel == 0.0) {
    offset = 0.0;
  } else {
    // firmware_closed_loop with the matched mapping: the bytes follow the
    // board's SP_SCALE so the setpoint is the commanded speed
    double bytes_per_mps = BYTES_PER_MPS;
    const long sp_scale = board_.value[11];
    if (closed_loop_matched_ && board_.mode_active == PRO_FIRMWARE_CLOSED_LOOP &&
        board_.applicable && sp_scale >= 100 && sp_scale <= 5000) {
      bytes_per_mps = PRO_SP_SCALE_PER_BYTES_PER_MPS / static_cast<double>(sp_scale);
    }
    offset = bytes_per_mps * out_vel;
    if (open_loop_ff_ && !closed_loop_ && cmd_vel != 0.0 &&
        board_.mode_active == PRO_OPEN_LOOP && board_.mode_requested == PRO_OPEN_LOOP) {
      // open-loop dead band: the break-away duty (kS, 0.1 duty) on top
      const bool fwd = cmd_vel > 0.0;
      const double ks = side ? (fwd ? host_ff_.ks_r : host_ff_.ks_r_rev)
                             : (fwd ? host_ff_.ks_l : host_ff_.ks_l_rev);
      offset += (fwd ? 1.0 : -1.0) * ks * 0.1 / DUTY_PER_BYTE;
    }
  }
  if (setpoint_dither_ && !closed_loop_ && board_.mode_active == PRO_FIRMWARE_CLOSED_LOOP) {
    // carry the rounding remainder to the next frame: the average setpoint is
    // the command, not the nearest 0.020 m/s step (reset at 0 / on reversal)
    double &carry = dither_carry_[side];
    const int sign = offset > 0.0 ? 1 : (offset < 0.0 ? -1 : 0);
    if (cmd_vel == 0.0 || sign == 0 || sign != dither_sign_[side]) carry = 0.0;
    dither_sign_[side] = cmd_vel == 0.0 ? 0 : sign;
    if (cmd_vel != 0.0 && sign != 0) {
      const double want = offset + carry;
      const double sent = round(want);
      carry = std::max(-1.0, std::min(1.0, want - sent));
      offset = sent;
    }
  } else {
    dither_carry_[side] = 0.0;
    dither_sign_[side] = 0;
  }
  const int byte = pro_motor_byte(offset);
  // anti-windup: a saturated byte keeps no integration that pushes further
  if (closed_loop_ && rpm_fresh) {
    const double err = cmd_vel - measured_vel;
    if ((byte >= MOTOR_MAX_ && err > 0.0) || (byte <= MOTOR_MIN_ && err < 0.0)) {
      c.integral_error_ = integral_before;
    }
  }
  host_state_.setpoint[side] = cmd_vel * ERPM_PER_MPS;
  host_state_.measured[side] = measured_vel * ERPM_PER_MPS;
  host_state_.effort[side] = (byte - MOTOR_NEUTRAL_) * DUTY_PER_BYTE;
  host_state_.integral[side] =
      closed_loop_ ? c.K_I_ * c.integral_error_ * BYTES_PER_MPS * DUTY_PER_BYTE : 0.0;
  return byte;
}

void ProProtocolObject::set_host_pid(double kp, double ki, double kd) {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  pid_.kp = kp;
  pid_.ki = ki;
  pid_.kd = kd;
  const PidGains gains = {pid_.kp, pid_.ki, pid_.kd};
  motor1_control_ = OdomControl(closed_loop_, gains, 1.5, 0);
  motor2_control_ = OdomControl(closed_loop_, gains, 1.5, 0);
}

void ProProtocolObject::set_turn_shaping(double traction_factor, bool compensate,
                                         double max_turn_side_speed, double fade_speed) {
  turn_comp_fade_speed_ = std::isfinite(fade_speed) && fade_speed > 0.0 ? fade_speed : 0.0;
  if (!std::isfinite(traction_factor)) traction_factor = 1.0;
  odom_traction_factor_ = std::clamp(traction_factor, 0.2, 1.0);
  turn_compensate_ = compensate;
  max_turn_side_speed_ =
      std::isfinite(max_turn_side_speed) && max_turn_side_speed > 0.0 ? max_turn_side_speed : 0.0;
}

double ProProtocolObject::shaped_angular(double angular, double linear) const {
  if (!std::isfinite(angular)) return 0.0;
  if (turn_compensate_) {
    const double fade = turn_comp_fade_speed_.load();
    const double share = fade > 0.0 && std::isfinite(linear)
                             ? std::clamp(1.0 - std::fabs(linear) / fade, 0.0, 1.0) : 1.0;
    angular *= 1.0 + (1.0 / odom_traction_factor_.load() - 1.0) * share;
  }
  const double cap = max_turn_side_speed_.load();
  if (cap > 0.0) {
    const double w_max = cap / (0.5 * wheel2wheelDistance);
    angular = std::clamp(angular, -w_max, w_max);
  }
  return angular;
}

void ProProtocolObject::set_side_ramp(double accel, double decel) {
  side_accel_ = std::isfinite(accel) && accel > 0.0 ? accel : 0.0;
  side_decel_ = std::isfinite(decel) && decel > 0.0 ? decel : 0.0;
}

void ProProtocolObject::turn_first_step(double &l, double &r, double prev_l, double prev_r,
                                        double accel, double decel, double dt) {
  if (l == 0.0 && r == 0.0) return;   // a stop is never ramped here
  // per side, how far it may move up (+) or down (-) this step
  auto cap_pos = [&](double prev) { return (prev < 0.0 ? decel : accel) * dt; };
  auto cap_neg = [&](double prev) { return (prev > 0.0 ? decel : accel) * dt; };
  const double lp = cap_pos(prev_l), ln = cap_neg(prev_l);
  const double rp = cap_pos(prev_r), rn = cap_neg(prev_r);
  // 1. the turning part: R moves +x, L moves -x
  const double e_d = ((r - l) - (prev_r - prev_l)) / 2.0;
  const double x = std::clamp(e_d, -std::min(rn, lp), std::min(rp, ln));
  double dl = -x, dr = x;
  // 2. the mean speed, with what is left on both sides
  const double e_m = ((l + r) - (prev_l + prev_r)) / 2.0;
  const double m_lo = std::max(-ln - dl, -rn - dr);
  const double m_hi = std::min(lp - dl, rp - dr);
  const double m = m_lo <= m_hi ? std::clamp(e_m, m_lo, m_hi) : 0.0;
  l = prev_l + dl + m;
  r = prev_r + dr + m;
}

void ProProtocolObject::set_host_feedforward(const ProHostFeedforward &ff) {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  host_ff_ = ff;
  // a value outside its range (negative, non-finite, kS above the firmware's
  // 3000) is not used: 0 instead (the driver reports it)
  auto keep = [](const char *field, double &v) {
    if (!pro_host_ff_value_ok(field, v)) v = 0.0;
  };
  keep("ks_l", host_ff_.ks_l);
  keep("ks_r", host_ff_.ks_r);
  keep("ks_l_rev", host_ff_.ks_l_rev);
  keep("ks_r_rev", host_ff_.ks_r_rev);
  keep("kv_l", host_ff_.kv_l);
  keep("kv_r", host_ff_.kv_r);
  motor1_control_.reset();
  motor2_control_.reset();
}

void ProProtocolObject::set_open_loop_feedforward(bool on) {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  open_loop_ff_ = on;
}

ProSideSpeeds ProProtocolObject::side_speeds() {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  const auto now = std::chrono::steady_clock::now();
  ProSideSpeeds out;
  const long age = std::chrono::duration_cast<std::chrono::milliseconds>(
                       now - host_state_t_).count();
  out.valid = link_up(now) && motion_ready() && !estop_ && host_driving_ &&
              host_rpm_fresh_ && age <= STALE_PERIODS_ * CONTROL_PERIOD_MS_;
  if (!out.valid) return out;
  for (int side = 0; side < 2; side++) {
    out.commanded[side] = host_state_.setpoint[side] / ERPM_PER_MPS;
    out.measured[side] = host_state_.measured[side] / ERPM_PER_MPS;
  }
  return out;
}

long ProProtocolObject::telemetry_stale_ms() const {
  // the slowest of regs 116..130 at its effective poll rate
  double slowest_hz = TELEMETRY_HZ_;
  for (int i = 0; i < 8; i++) {
    const uint8_t reg = static_cast<uint8_t>(FW_SETPOINT_LEFT + 2 * i);
    if (poll_.polls(reg)) slowest_hz = std::min(slowest_hz, poll_.rate_of(reg));
  }
  if (!(slowest_hz > 0.0)) slowest_hz = TELEMETRY_HZ_;
  return static_cast<long>(std::ceil(STALE_PERIODS_ * 1000.0 / slowest_hz));
}

ProControllerState ProProtocolObject::controller_state() {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  const auto now = std::chrono::steady_clock::now();
  const bool link = link_up(now);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  ProControllerState st;
  if (board_.mode_active == PRO_FIRMWARE_CLOSED_LOOP && board_.applicable) {
    st.mode = PRO_FIRMWARE_CLOSED_LOOP;
    long age = 0;
    for (size_t i = 0; i < telemetry_have_.size(); i++) {
      if (!telemetry_have_[i]) {
        age = -1;
        break;
      }
      age = std::max<long>(age, std::chrono::duration_cast<std::chrono::milliseconds>(
                                    now - telemetry_seen_[i]).count());
    }
    st.age_ms = age;
    st.valid = link && age >= 0 && age <= telemetry_stale_ms() && board_.speed_shift >= 0;
    for (int side = 0; side < 2; side++) {
      st.setpoint[side] = board_.setpoint[side];
      st.measured[side] = board_.measured[side];
      st.effort[side] = board_.effort[side];
      st.integral[side] = board_.integral[side];
    }
  } else {
    st = host_state_;
    st.mode = board_.mode_active;
    if (!link) {
      // nothing has been measured since the last valid frame
      st.age_ms = link_age_ms();
      st.valid = false;
    } else {
      st.age_ms = st.valid ? std::chrono::duration_cast<std::chrono::milliseconds>(
                                 now - host_state_t_).count()
                           : -1;
      st.valid = st.valid && st.age_ms <= STALE_PERIODS_ * CONTROL_PERIOD_MS_;
    }
  }
  st.link_up = link;
  if (!st.valid) {
    // the last values are not the robot's state now; never show them as such
    for (int side = 0; side < 2; side++) {
      st.setpoint[side] = nan;
      st.measured[side] = nan;
      st.effort[side] = nan;
      st.integral[side] = nan;
    }
  }
  return st;
}

void ProProtocolObject::unpack_comm_response(std::vector<uint8_t> robotmsg) {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  const std::vector<ProFrameParser::Frame> frames = parser_.feed(robotmsg);
  robotstatus_.rx_valid_frames = parser_.valid_frames();
  robotstatus_.rx_bad_frames = parser_.bad_frames();
  if (frames.empty()) return;
  // only a checksummed frame proves the board is alive
  const auto now = std::chrono::steady_clock::now();
  // first contact, or back after a link loss: the board may have been reset
  // or swapped meanwhile, so identify it again
  const bool reconnected = !link_up(now);
  last_valid_frame_ns_.store(steady_ns(now), std::memory_order_release);
  if (reconnected) start_handshake();
  for (const auto &frame : frames) {
    if (handshake_reply(frame.reg, static_cast<uint16_t>(frame.value))) continue;
    apply_register(frame.reg, frame.value);
  }
}

bool ProProtocolObject::firmware_ready() const {
  return fw_.state == ProFirmwareInfo::RESOLVED && fw_.motion_allowed;
}

bool ProProtocolObject::motion_ready() const {
  if (!firmware_ready()) return false;
  return !board_.applicable || board_.phase == ProBoardInfo::PHASE_READY;
}

void ProProtocolObject::start_handshake() {
  ProFirmwareInfo next;
  next.generation = fw_.generation;
  next.build_changes = fw_.build_changes;
  next.previous_build_no = fw_.previous_build_no;
  next.build_disagreements = fw_.build_disagreements;
  next.unsupported_replies = fw_.unsupported_replies;
  fw_ = next;
  hs_phase_ = HS_BUILD;
  hs_count_ = 0;
  hs_build_ = 0;
  hs_index_ = 0;
  hs_tick_ = 0;
  hs_started_ = std::chrono::steady_clock::now();
  unsupported_regs_.clear();
  board_reset();
}

int ProProtocolObject::handshake_request() const {
  switch (hs_phase_) {
    case HS_BUILD:
      return BuildNO;
    case HS_PROBE:
      return REG_PROBE_UNUSED;
    case HS_CAPS:
      return FW_CAPABILITIES;
    case HS_IDS:
      return ID_REGISTERS_[hs_index_];
    case HS_ALIAS:
      return hs_index_ % 2 == 0 ? FW_ID_88 : EncoderInterval_0;
    default:
      return -1;
  }
}

void ProProtocolObject::start_alias_probe() {
  hs_phase_ = HS_ALIAS;
  hs_index_ = 0;
  hs_reg88_.clear();
  hs_reg28_.clear();
}

bool ProProtocolObject::handshake_reply(uint8_t reg, uint16_t value) {
  if (hs_phase_ == HS_DONE || reg != handshake_request()) return false;
  const long v = value == REG_UNSUPPORTED_ ? -1 : value;
  switch (hs_phase_) {
    case HS_BUILD:
      if (hs_count_ > 0 && value != hs_build_) {
        fw_.build_disagreements++;
        hs_count_ = 0;
      }
      hs_build_ = value;
      if (++hs_count_ >= BUILD_AGREEMENT_) {
        fw_.build_no = value;
        robotstatus_.robot_firmware = value;
        hs_phase_ = HS_PROBE;
      }
      break;
    case HS_PROBE:
      // an unused register: 20003+ answers 0x8000, the legacy builds repeat
      // the previous reply's data
      if (value == REG_UNSUPPORTED_ && hs_build_ >= 20003) {
        hs_phase_ = HS_CAPS;
      } else {
        start_alias_probe();
      }
      break;
    case HS_CAPS:
      // a legacy build would answer reg 84 % 60 = 24 (battery ADC counts);
      // bit 15 is never set and the identity bit must be
      if (v >= 0 && !(value & 0x8000) &&
          (value & ProFirmwareInfo::CAP_ID_REGS)) {
        fw_.capabilities = value;
        hs_phase_ = HS_IDS;
        hs_index_ = 0;
      } else {
        start_alias_probe();
      }
      break;
    case HS_IDS:
      switch (reg) {
        case FW_SEMVER_MAJ_MIN:
          fw_.semver_major = v < 0 ? -1 : (value >> 8);
          fw_.semver_minor = v < 0 ? -1 : (value & 0xFF);
          break;
        case FW_SEMVER_PATCH:
          fw_.semver_patch = v < 0 ? -1 : (value & 0xFF);
          break;
        case FW_SOURCE_HASH_HI:
          fw_.source_hash = v < 0 ? -1 : (v << 16);
          break;
        case FW_SOURCE_HASH_LO:
          fw_.source_hash =
              (v < 0 || fw_.source_hash < 0) ? -1 : (fw_.source_hash | v);
          break;
        case FW_BUILD_YEAR:
          fw_.build_year = v;
          break;
        case FW_BUILD_MMDD:
          fw_.build_mmdd = v;
          break;
        case FW_BOOTLOADER_ID:
          fw_.bootloader_id = v;
          break;
        case FW_PROTOCOL_VERSION:
          fw_.protocol_version = v;
          break;
        case FW_BUILD_FLAGS:
          fw_.build_flags = v;
          break;
        default:
          break;
      }
      if (++hs_index_ >= ID_REGISTERS_.size()) {
        resolve_firmware(ProFirmwareInfo::FAMILY_ID_REGS, true);
      }
      break;
    case HS_ALIAS:
      (hs_index_ % 2 == 0 ? hs_reg88_ : hs_reg28_).push_back(value);
      if (++hs_index_ >= 2 * static_cast<size_t>(ALIAS_PROBE_PAIRS_)) {
        classify_alias_probe();
      }
      break;
    default:
      return false;
  }
  return true;
}

void ProProtocolObject::classify_alias_probe() {
  // each 88 was read right before its 28
  bool all_211 = true;
  bool mirrors = true;
  for (size_t i = 0; i < hs_reg88_.size() && i < hs_reg28_.size(); i++) {
    if (hs_reg88_[i] != FW_VERSION_ID_2_0_0_) all_211 = false;
    if (hs_reg88_[i] != hs_reg28_[i]) mirrors = false;
  }
  enum { PROBE_2_0_0, PROBE_ALIAS, PROBE_INCONCLUSIVE } probe;
  if (all_211 && !mirrors) {
    probe = PROBE_2_0_0;
    fw_.probe = "reg 88 = 211, reg 28 differs";
  } else if (mirrors && !all_211) {
    probe = PROBE_ALIAS;
    fw_.probe = "reg 88 mirrors reg 28";
  } else {
    // the wheels turned during the probe, or EncoderInterval[0] sat at 211
    probe = PROBE_INCONCLUSIVE;
    fw_.probe = "inconclusive";
  }
  ProFirmwareInfo::Family family = ProFirmwareInfo::FAMILY_NONE;
  switch (hs_build_) {
    case 10009:
      if (probe == PROBE_2_0_0) family = ProFirmwareInfo::FAMILY_2_0_0;
      if (probe == PROBE_ALIAS) family = ProFirmwareInfo::FAMILY_1_0_9;
      break;
    case 20001:  // the 2.0.0 source with its own BuildNO
      if (probe == PROBE_2_0_0) family = ProFirmwareInfo::FAMILY_2_0_0;
      if (probe == PROBE_ALIAS) family = ProFirmwareInfo::FAMILY_UNKNOWN;
      break;
    case 20002:
      if (probe == PROBE_ALIAS) family = ProFirmwareInfo::FAMILY_20002;
      if (probe == PROBE_2_0_0) family = ProFirmwareInfo::FAMILY_UNKNOWN;
      break;
    default:
      family = ProFirmwareInfo::FAMILY_UNKNOWN;
      break;
  }
  if (family == ProFirmwareInfo::FAMILY_NONE) {
    start_alias_probe();  // read the pair again; motors stay neutral
  } else {
    resolve_firmware(family, false);
  }
}

void ProProtocolObject::resolve_firmware(ProFirmwareInfo::Family family,
                                         bool by_registers) {
  fw_.family = family;
  fw_.resolved_by_registers = by_registers;
  fw_.state = ProFirmwareInfo::RESOLVED;
  fw_.overdue = false;
  hs_phase_ = HS_DONE;
  unsupported_regs_.clear();
  apply_profile();
  fw_.generation++;
  board_reset();
}

/*
 * Build-profile table. rpm_scale turns regs 2/4 into motor RPM for the PID
 * and odometry; battery says which register feeds battery1_SOC; the poll list
 * is what ProPollScheduler reads, at the rate of each register's group. Reg 40
 * is re-read separately every BUILD_RECHECK_S_. Reg 64 is in no list: it
 * aliases right RPM on 1.0.9/20002, is stale data on 2.0.0 and 0x8000 on
 * 20003. Regs 28/30 (EncoderInterval) are decoded into nothing, so they are
 * not polled; 28 is still read by the alias probe. Regs 26 (section B
 * voltage) and 38 (dock charger state) are in the slow group on every
 * identified build: the UART register switch of every firmware source at
 * hand (1.0.9, 2.0.0, 2.0.2, 20002, 20004, 20006, 20008, 20009) answers 26 with
 * REG_PWR_BAT_VOLTAGE.b (the section B ADC average, next to .a for reg 24)
 * and 38 with REG_MOTOR_CHARGER_STATE (the dock charger's I2C3 word), both
 * below 60, so the legacy "% 60" alias does not touch them. An unknown build
 * (conservative or blocked) does not poll them.
 */
void ProProtocolObject::apply_profile() {
  static const std::vector<uint8_t> legacy_poll = {
      REG_MOTOR_FB_RPM_LEFT,     REG_MOTOR_FB_RPM_RIGHT,
      REG_MOTOR_FB_CURRENT_LEFT, REG_MOTOR_FB_CURRENT_RIGHT,
      REG_MOTOR_TEMP_LEFT,       REG_MOTOR_TEMP_RIGHT,
      REG_PWR_BAT_VOLTAGE_A,     REG_MOTOR_FLIPPER_ANGLE,
      REG_FLIPPER_FB_POSITION_POT1, REG_FLIPPER_FB_POSITION_POT2,
      REG_PWR_BAT_VOLTAGE_B,     REG_MOTOR_CHARGER_STATE};
  // an unknown build: only what the driver needs to drive and identify it
  static const std::vector<uint8_t> unknown_poll = {
      REG_MOTOR_FB_RPM_LEFT,     REG_MOTOR_FB_RPM_RIGHT,
      REG_MOTOR_FB_CURRENT_LEFT, REG_MOTOR_FB_CURRENT_RIGHT,
      REG_MOTOR_TEMP_LEFT,       REG_MOTOR_TEMP_RIGHT,
      REG_PWR_BAT_VOLTAGE_A,     REG_MOTOR_FLIPPER_ANGLE,
      REG_FLIPPER_FB_POSITION_POT1, REG_FLIPPER_FB_POSITION_POT2};
  fw_.override_used = false;
  fw_.motion_allowed = true;
  switch (fw_.family) {
    case ProFirmwareInfo::FAMILY_1_0_9:
      // GetRPM() halves, IC1/IC2 capture every edge
      fw_.profile = "1.0.9";
      fw_.rpm_scale = 2.0;
      fw_.battery = ProFirmwareInfo::BATTERY_REG24;
      fw_.poll_registers = legacy_poll;
      break;
    case ProFirmwareInfo::FAMILY_2_0_0:
      // GetRPM() halves and IC1/IC2 capture rising edges only
      fw_.profile = "2.0.0";
      fw_.rpm_scale = 4.0;
      fw_.battery = ProFirmwareInfo::BATTERY_REG24;
      fw_.poll_registers = legacy_poll;
      break;
    case ProFirmwareInfo::FAMILY_20002:
      fw_.profile = "20002";
      fw_.rpm_scale = 2.0;
      fw_.battery = ProFirmwareInfo::BATTERY_REG24;
      fw_.poll_registers = legacy_poll;
      break;
    case ProFirmwareInfo::FAMILY_ID_REGS: {
      const long caps = std::max(0L, fw_.capabilities);
      char name[32];
      std::snprintf(name, sizeof(name), "caps_0x%04lx", caps);
      fw_.profile = name;
      fw_.rpm_scale = ((caps & ProFirmwareInfo::CAP_RPM_HALF_SCALE) ? 2.0 : 1.0) *
                      ((caps & ProFirmwareInfo::CAP_TACH_ALL_EDGES) ? 1.0 : 2.0);
      fw_.battery = (caps & ProFirmwareInfo::CAP_SOC_A_VALID)
                        ? ProFirmwareInfo::BATTERY_SOC_A
                        : ProFirmwareInfo::BATTERY_REG24;
      // 22 is a constant 255 on every build; 48 is the real fan speed here
      fw_.poll_registers = {REG_MOTOR_FB_RPM_LEFT,     REG_MOTOR_FB_RPM_RIGHT,
                            REG_MOTOR_FB_CURRENT_LEFT, REG_MOTOR_FB_CURRENT_RIGHT,
                            REG_MOTOR_TEMP_LEFT,       REG_PWR_BAT_VOLTAGE_A,
                            REG_MOTOR_FLIPPER_ANGLE,
                            REG_FLIPPER_FB_POSITION_POT1,
                            REG_FLIPPER_FB_POSITION_POT2,
                            to_computer_REG_MOTOR_SIDE_FAN_SPEED,
                            REG_PWR_BAT_VOLTAGE_B,     REG_MOTOR_CHARGER_STATE};
      if (caps & ProFirmwareInfo::CAP_SOC_A_VALID) {
        fw_.poll_registers.push_back(REG_ROBOT_REL_SOC_A);
      }
      if (caps & ProFirmwareInfo::CAP_DIAG_COUNTERS) {
        fw_.poll_registers.push_back(FW_UART_ERRORS);
        fw_.poll_registers.push_back(FW_FRAME_REJECTS);
      }
      break;
    }
    default:
      fw_.poll_registers = unknown_poll;
      if (allow_unknown_firmware_) {
        // what every known build with all-edge capture needs
        fw_.profile = "conservative";
        fw_.rpm_scale = 2.0;
        fw_.battery = ProFirmwareInfo::BATTERY_REG24;
        fw_.override_used = true;
      } else {
        fw_.profile = "blocked";
        fw_.rpm_scale = 0.0;
        fw_.battery = ProFirmwareInfo::BATTERY_NONE;
        fw_.motion_allowed = false;
      }
      break;
  }
  rebuild_poll_plan();
}

void ProProtocolObject::rebuild_poll_plan() {
  std::vector<uint8_t> regs;
  for (uint8_t reg : fw_.poll_registers) {
    if (std::find(unsupported_regs_.begin(), unsupported_regs_.end(), reg) ==
        unsupported_regs_.end()) {
      regs.push_back(reg);
    }
  }
  // FW 20004+: what reg 100 says the board has
  const long caps2 = board_.caps2;
  if (board_.applicable && caps2 > 0 && caps2 != REG_UNSUPPORTED_) {
    if (caps2 & ProBoardInfo::CAP2_PARAM_TABLE) regs.push_back(FW_PARAM_STATUS);
    if (caps2 & ProBoardInfo::CAP2_INIT_GATE) regs.push_back(FW_BOOT_STAGE);
    if (caps2 & ProBoardInfo::CAP2_LOOP_TELEMETRY) {
      for (uint8_t reg :
           {FW_DRIVE_MODE, FW_LOOP_COUNT, FW_SETPOINT_LEFT, FW_SETPOINT_RIGHT,
            FW_MEASURED_LEFT, FW_MEASURED_RIGHT, FW_EFFORT_LEFT, FW_EFFORT_RIGHT,
            FW_INTEGRAL_LEFT, FW_INTEGRAL_RIGHT, FW_LOOP_FAULTS,
            FW_LOOP_FAULTS_STICKY, FW_LOOP_MAX_DT}) {
        regs.push_back(reg);
      }
    }
    if (caps2 & ProBoardInfo::CAP2_BOOT_DIAG) {
      regs.push_back(FW_BOOT_RCON);
      regs.push_back(FW_ABNORMAL_RESETS);
      regs.push_back(FW_LAST_TRAP);
    }
    // 20007: I2C2 job counters and the fan chip
    if (caps2 & ProBoardInfo::CAP2_I2C2_FAN) {
      regs.push_back(FW_I2C2_STATUS);
      regs.push_back(FW_I2C2_TRANSACTIONS);
      for (int job = 0; job < ProBoardInfo::I2C2_JOBS; job++) {
        regs.push_back(static_cast<uint8_t>(FW_I2C2_JOB_BASE + 2 * job));
      }
      for (uint8_t reg : {FW_FAN_DUTY, FW_TEMP_1, FW_TEMP_2, FW_FAN_STATUS}) {
        regs.push_back(reg);
      }
    }
    // 20007: battery-trip back-off and log; the last-trip context (223..237)
    // is read only when the trip count changes
    if (caps2 & ProBoardInfo::CAP2_BAT_OC_LOG) {
      for (uint8_t reg : {FW_OC_BACKOFF, FW_OC_TRIPS, FW_OC_PEAK_A, FW_OC_PEAK_B}) {
        regs.push_back(reg);
      }
    }
    // 20008-cl: intervals the speed estimate averaged
    if (caps2 & ProBoardInfo::CAP2_CL_PRECISION) regs.push_back(FW_EST_USED);
    // 20009 (BuildNO, no CAP2 bit): stick-slip, I2C2, thermal, soft-limit
    // telemetry; the boot record (109, 111..129) is read once when ready
    board_.fw9.present = fw9_board();
    if (board_.fw9.present) {
      for (uint8_t reg :
           {FW9_I2C2_CLEARS, FW9_I2C2_BUS, FW9_I2C2_ERRORS, FW9_I2C2_TIMEOUTS, FW9_THERMAL,
            FW9_A3930, FW9_A3930_CHANGES, FW9_THERMAL_T, FW9_BIL, FW9_BIL_COUNT, FW9_OC_TRACE,
            FW9_HOOK, FW9_FF_SCALE, FW9_PROBE_L, FW9_PROBE_R, FW9_FLIP_REVERSALS,
            FW9_LOOP_SAMPLES, FW9_DIR_L, FW9_DIR_R, FW9_KICKS, FW9_FAN_BOOT, FW9_LOWV,
            FW9_FAN_TACH}) {
        regs.push_back(reg);
      }
    }
    // 20007+: battery A/B SMBus SOC (reg 34 is live from 20007, the I2C2
    // jobs); BatteryState uses them instead of the reg 24 voltage when valid
    if (caps2 & ProBoardInfo::CAP2_I2C2_FAN) {
      for (uint8_t reg : {static_cast<uint8_t>(REG_ROBOT_REL_SOC_A),
                          static_cast<uint8_t>(REG_ROBOT_REL_SOC_B)}) {
        if (std::find(regs.begin(), regs.end(), reg) == regs.end()) regs.push_back(reg);
      }
    }
  }
  board_rates();
  poll_.set_registers(
      regs, std::chrono::duration<double>(
                std::chrono::steady_clock::now().time_since_epoch())
                .count());
}

std::vector<std::string> ProProtocolObject::set_poll_rates(ProPollRates rates) {
  std::vector<std::string> replaced = rates.validate();
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  poll_.set_rates(rates);
  return replaced;
}

std::string ProProtocolObject::poll_plan_summary() {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  return poll_.summary();
}

std::vector<ProProtocolObject::PollStat> ProProtocolObject::poll_stats() {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  std::vector<PollStat> out;
  for (const auto &e : poll_.entries()) {
    out.push_back({e.reg, static_cast<int>(e.group), e.rate_hz, reg_replies_[e.reg]});
  }
  return out;
}

double ProProtocolObject::poll_frame_hz() {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  return poll_.rates().frame_hz;
}

int ProProtocolObject::port_open() {
  auto *serial = dynamic_cast<CommSerial *>(comm_base_.get());
  if (!serial) return -1;
  return serial->port_open() ? 1 : 0;
}

unsigned long ProProtocolObject::port_losses() {
  auto *serial = dynamic_cast<CommSerial *>(comm_base_.get());
  return serial ? serial->port_losses() : 0;
}

unsigned long ProProtocolObject::tx_dropped_frames() {
  auto *serial = dynamic_cast<CommSerial *>(comm_base_.get());
  return serial ? serial->tx_dropped_frames() : 0;
}

unsigned long ProProtocolObject::tx_write_errors() {
  auto *serial = dynamic_cast<CommSerial *>(comm_base_.get());
  return serial ? serial->tx_write_errors() : 0;
}

ProFirmwareInfo ProProtocolObject::firmware_info() {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  ProFirmwareInfo info = fw_;
  info.overdue = fw_.state != ProFirmwareInfo::RESOLVED &&
                 std::chrono::steady_clock::now() - hs_started_ >
                     std::chrono::milliseconds(FW_RESOLVE_TIMEOUT_MS_);
  return info;
}

void ProProtocolObject::set_allow_unknown_firmware(bool allow) {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  if (allow == allow_unknown_firmware_) return;
  allow_unknown_firmware_ = allow;
  if (fw_.state == ProFirmwareInfo::RESOLVED &&
      fw_.family == ProFirmwareInfo::FAMILY_UNKNOWN) {
    apply_profile();
    fw_.generation++;
  }
}

bool ProProtocolObject::firmware_motion_allowed() {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  return motion_ready();
}

unsigned long ProProtocolObject::motion_gate_closures() {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  return board_.gate_closures;
}

void ProProtocolObject::apply_register(uint8_t reg, int16_t b) {
  if (board_.applicable) {
    // FW 20004+: 0x8000 in regs 100.. can mean "not ready yet", so the
    // gate sees it too
    const auto now = std::chrono::steady_clock::now();
    board_store(reg, static_cast<uint16_t>(b), now);
    board_reply(reg, static_cast<uint16_t>(b));
  }
  if (static_cast<uint16_t>(b) == REG_UNSUPPORTED_) {
    // "not implemented" on 20003+, never data; no register any build polls
    // carries 0x8000 as a real value
    fw_.unsupported_replies++;
    // FW 20006+ answers 0x8000 to nearly every register until its boot gate
    // opens (reg 154 = 0x00FF): while a 20004+ board is not ready, 0x8000
    // means "not yet", not "not implemented", so nothing is dropped then
    // (board_ready() also clears the list, see there)
    const bool board_not_ready =
        board_.applicable && board_.phase != ProBoardInfo::PHASE_READY;
    if (reg < FW_CAPABILITIES2 && !board_not_ready && fw_.capabilities >= 0 &&
        (fw_.capabilities & ProFirmwareInfo::CAP_UNKNOWN_REG_8000) &&
        std::find(unsupported_regs_.begin(), unsupported_regs_.end(), reg) ==
            unsupported_regs_.end()) {
      unsupported_regs_.push_back(reg);  // stop polling it
      poll_.remove_register(reg);
    }
    return;
  }
  reg_updated_[reg] = std::chrono::steady_clock::now();
  reg_seen_[reg] = true;
  reg_replies_[reg]++;
  switch (reg) {
    case REG_PWR_TOTAL_CURRENT:
      break;
    case REG_MOTOR_FB_RPM_LEFT:
      robotstatus_.motor1_rpm = b;
      break;
    case REG_MOTOR_FB_RPM_RIGHT:  // motor2_rpm;
      robotstatus_.motor2_rpm = b;
      break;
    case REG_FLIPPER_FB_POSITION_POT1:
      robotstatus_.motor3_sensor1 = b;
      break;
    case REG_FLIPPER_FB_POSITION_POT2:
      robotstatus_.motor3_sensor2 = b;
      break;
    case REG_MOTOR_FB_CURRENT_LEFT:
      robotstatus_.motor1_current = b;
      break;
    case REG_MOTOR_FB_CURRENT_RIGHT:
      robotstatus_.motor2_current = b;
      break;
    case REG_MOTOR_ENCODER_COUNT_LEFT:
      break;
    case REG_MOTOR_ENCODER_COUNT_RIGHT:
      break;
    case REG_MOTOR_FAULT_FLAG_LEFT:
      robotstatus_.robot_fault_flag = b;
      break;
    case REG_MOTOR_TEMP_LEFT:
      robotstatus_.motor1_temp = b;
      break;
    case REG_MOTOR_TEMP_RIGHT:
      robotstatus_.motor2_temp = b;
      break;
    case REG_PWR_BAT_VOLTAGE_A:
      robotstatus_.pro_battery_counts[0] = static_cast<uint16_t>(b);
      if (fw_.battery == ProFirmwareInfo::BATTERY_REG24) {
        robotstatus_.battery1_SOC = b;
      }
      break;
    case REG_PWR_BAT_VOLTAGE_B:
      robotstatus_.pro_battery_counts[1] = static_cast<uint16_t>(b);
      break;
    case EncoderInterval_0:
      break;
    case EncoderInterval_1:
      break;
    case EncoderInterval_2:
      break;
    case REG_ROBOT_REL_SOC_A:
      // a constant 255 unless the firmware reports CAP_SOC_A_VALID
      if (fw_.battery == ProFirmwareInfo::BATTERY_SOC_A) {
        robotstatus_.battery1_SOC = b;
      }
      break;
    case REG_ROBOT_REL_SOC_B:
      break;
    case REG_MOTOR_CHARGER_STATE:
      robotstatus_.pro_charger_state = static_cast<uint16_t>(b);
      break;
    case BuildNO:
      // the periodic re-read: a different build means a reset or a reflash
      if (fw_.state == ProFirmwareInfo::RESOLVED &&
          static_cast<uint16_t>(b) != fw_.build_no) {
        const uint16_t previous = fw_.build_no;
        fw_.build_changes++;
        fw_.previous_build_no = previous;
        start_handshake();
      }
      break;
    case REG_PWR_A_CURRENT:
      break;
    case REG_PWR_B_CURRENT:
      break;
    case REG_MOTOR_FLIPPER_ANGLE:
      robotstatus_.motor3_angle = b;
      break;
    case to_computer_REG_MOTOR_SIDE_FAN_SPEED:
      robotstatus_.robot_fan_speed = b;
      break;
    case to_computer_REG_MOTOR_SLOW_SPEED:
      break;
    case FW_UART_ERRORS:
      fw_.uart_errors = static_cast<uint16_t>(b);
      break;
    case FW_FRAME_REJECTS:
      fw_.frame_rejects = static_cast<uint16_t>(b);
      break;
    // 52..70: no Rover Pro build implements the SMBus battery block (they
    // alias 0..10 through % 60, or answer stale data / 0x8000), and none is
    // polled; decode them here once a firmware reports them
    case BATTERY_STATUS_A:
      break;
    case BATTERY_STATUS_B:
      break;
    case BATTERY_MODE_A:
      break;
    case BATTERY_MODE_B:
      break;
    case BATTERY_TEMP_A:
      break;
    case BATTERY_TEMP_B:
      break;
    case BATTERY_VOLTAGE_A:
      break;
    case BATTERY_VOLTAGE_B:
      break;
    case BATTERY_CURRENT_A:
      break;
    case BATTERY_CURRENT_B:
      break;
  }
  // !Same battery system for both A and B on this robot
  robotstatus_.battery2_SOC = robotstatus_.battery1_SOC;
  // !THESE VALUES ARE NOT AVAILABLE ON ROVER PRO
  robotstatus_.motor1_id = 0;
  robotstatus_.motor1_mos_temp = 0;
  robotstatus_.motor2_id = 0;
  robotstatus_.motor2_mos_temp = 0;
  robotstatus_.motor3_id = 0;
  robotstatus_.motor3_rpm = 0;
  robotstatus_.motor3_current = 0;
  robotstatus_.motor3_temp = 0;
  robotstatus_.motor3_mos_temp = 0;
  robotstatus_.motor4_id = 0;
  robotstatus_.motor4_rpm = 0;
  robotstatus_.motor4_current = 0;
  robotstatus_.motor4_temp = 0;
  robotstatus_.motor4_mos_temp = 0;
  robotstatus_.robot_guid = 0;
  robotstatus_.robot_speed_limit = 0;
  // no profile, no odometry
  const double scale = firmware_ready() ? fw_.rpm_scale : 0.0;
  const double v1 = robotstatus_.motor1_rpm * scale / MOTOR_RPM_TO_MPS_RATIO_;
  const double v2 = robotstatus_.motor2_rpm * scale / MOTOR_RPM_TO_MPS_RATIO_;
  robotstatus_.linear_vel = 0.5 * (v1 + v2);
  robotstatus_.angular_vel =
      (v2 - v1) * odom_angular_coef_ * odom_traction_factor_.load();
}

bool ProProtocolObject::is_connected() {
  // lock-free on purpose: see link_up()
  return link_up(std::chrono::steady_clock::now());
}

int ProProtocolObject::cycle_robot_mode() {
  // TODO
  return 0;
}
void ProProtocolObject::register_comm_base(const char *device) {
  if (comm_type_ == "serial") {
    std::vector<uint8_t> setting;
    setting.push_back(static_cast<uint8_t>(termios_baud_code_ >> 24));
    setting.push_back(static_cast<uint8_t>(termios_baud_code_ >> 16));
    setting.push_back(static_cast<uint8_t>(termios_baud_code_ >> 8));
    setting.push_back(static_cast<uint8_t>(termios_baud_code_));
    setting.push_back(RECEIVE_MSG_LEN_);
    try {
      comm_base_ = std::make_unique<CommSerial>(
          device, [this](std::vector<uint8_t> c) { unpack_comm_response(c); },
          setting);
    } catch (int i) {
      throw(i);
    }

  } else {  // not supported device
    throw(-2);
  }
}

std::vector<uint8_t> ProProtocolObject::pack_frame(int left, int right,
                                                   int flipper,
                                                   uint8_t reg) const {
  return pack_command(left, right, flipper, requestbyte_, reg);
}

std::vector<uint8_t> ProProtocolObject::pack_command(int left, int right,
                                                     int flipper, uint8_t cmd,
                                                     uint8_t val) const {
  std::vector<uint8_t> write_buffer = {
      startbyte_, (uint8_t)left, (uint8_t)right, (uint8_t)flipper, cmd, val};
  write_buffer.push_back(255 - (left + right + flipper + cmd + val) % 255);
  return write_buffer;
}

int ProProtocolObject::next_request(std::chrono::steady_clock::time_point now,
                                    std::chrono::nanoseconds &period) {
  const std::chrono::nanoseconds frame_period(
      static_cast<long long>(1e9 / poll_.rates().frame_hz));
  if (hs_phase_ != HS_DONE) {
    // the handshake keeps its own pace, but never outruns the frame budget
    period = std::max<std::chrono::nanoseconds>(
        frame_period, std::chrono::milliseconds(HANDSHAKE_PERIOD_MS_));
    // every other request is one any build answers, so a board that ignores
    // reg 40 still shows up as a live link with an unidentified firmware
    if (hs_phase_ == HS_BUILD && (hs_tick_++ % 2) == 1) {
      return REG_MOTOR_FB_RPM_LEFT;
    }
    return handshake_request();
  }
  period = frame_period;
  return poll_.next(
      std::chrono::duration<double>(now.time_since_epoch()).count());
}

void ProProtocolObject::poll_loop() {
  if (comm_type_ != "serial") return;  // no CAN on the Rover Pro
  auto next_frame = std::chrono::steady_clock::now();
  while (running_) {
    std::vector<uint8_t> write_buffer;
    std::chrono::nanoseconds period =
        std::chrono::milliseconds(HANDSHAKE_PERIOD_MS_);
    {
      std::lock_guard<std::mutex> lock(robotstatus_mutex_);
      const auto now = std::chrono::steady_clock::now();
      uint8_t board_cmd = 0;
      uint8_t board_val = 0;
      // FW 20004+ gate: parameter reads/writes and armed commands take the
      // frame; they always go out with neutral motor bytes
      const bool board_frame = hs_phase_ == HS_DONE && link_up(now) &&
                               board_next_frame(now, board_cmd, board_val);
      const int reg = board_frame ? -1 : next_request(now, period);
      if (board_frame) {
        period = std::chrono::nanoseconds(
            static_cast<long long>(1e9 / poll_.rates().frame_hz));
        write_buffer = pack_command(MOTOR_NEUTRAL_, MOTOR_NEUTRAL_,
                                    MOTOR_NEUTRAL_, board_cmd, board_val);
        tx_frames_++;
      }
      // the control loop neutralises these as well, but up to 30 ms later;
      // a handshake request never carries a drive command
      const bool neutral = !motion_ready() || estop_ || !link_up(now);
      if (reg >= 0) {
        write_buffer =
            neutral ? pack_frame(MOTOR_NEUTRAL_, MOTOR_NEUTRAL_,
                                 MOTOR_NEUTRAL_, reg)
                    : pack_frame(int(motors_speeds_[LEFT_MOTOR]),
                                 int(motors_speeds_[RIGHT_MOTOR]),
                                 int(motors_speeds_[FLIPPER_MOTOR]), reg);
        tx_frames_++;
      }
    }
    // the port write happens unlocked so a slow port cannot stall the
    // control loop or the reader
    if (!write_buffer.empty()) comm_base_->write_to_device(write_buffer);
    // fixed grid; after a late wake-up or a slow write, no catch-up burst
    next_frame += period;
    const auto now = std::chrono::steady_clock::now();
    if (next_frame < now) next_frame = now;
    std::this_thread::sleep_until(next_frame);
  }
}

// ---- FW 20004+ board gate (reg 84 bit 14) ----
//
// The poll thread runs a queue of operations: SEND (one frame with neutral
// motors and no reply), READ (cmd 10, waits for that register's reply while
// the regular poll fills the frames in between), WAIT and CALL (evaluates what
// the reads stored and queues the next step). Consecutive SENDs go out on
// consecutive frames, so a 241/242/243 write or an armed command never has a
// poll between its frames. Everything here runs under robotstatus_mutex_.

static std::string strf(const char *format, ...)
    __attribute__((format(printf, 1, 2)));
static std::string strf(const char *format, ...) {
  char buf[400];
  va_list args;
  va_start(args, format);
  std::vsnprintf(buf, sizeof(buf), format, args);
  va_end(args);
  return buf;
}

struct ProProtocolObject::WriteState {
  long before = -1;    // reg 108 before the write
  long after = -1;     // reg 108 after it
  long result = -1;    // reg 106
  long readback = -1;  // reg 160 + 2 * id
};

void ProProtocolObject::op_send(std::vector<BoardOp> &ops, uint8_t cmd,
                                uint8_t val, int times) {
  for (int i = 0; i < times; i++) {
    BoardOp op;
    op.kind = BoardOp::SEND;
    op.cmd = cmd;
    op.val = val;
    ops.push_back(op);
  }
}

void ProProtocolObject::op_read(std::vector<BoardOp> &ops, uint8_t reg,
                                std::function<void(uint16_t)> on_value) {
  BoardOp op;
  op.kind = BoardOp::READ;
  op.val = reg;
  op.on_value = std::move(on_value);
  ops.push_back(op);
}

void ProProtocolObject::op_wait(std::vector<BoardOp> &ops, int ms) {
  BoardOp op;
  op.kind = BoardOp::WAIT;
  op.wait_ms = ms;
  ops.push_back(op);
}

void ProProtocolObject::op_call(std::vector<BoardOp> &ops,
                                std::function<void()> call) {
  BoardOp op;
  op.kind = BoardOp::CALL;
  op.call = std::move(call);
  ops.push_back(op);
}

void ProProtocolObject::run_ops(std::vector<BoardOp> ops) {
  board_ops_.assign(ops.begin(), ops.end());
  board_read_done_ = false;
}

void ProProtocolObject::prepend_ops(std::vector<BoardOp> ops) {
  board_ops_.insert(board_ops_.begin(), ops.begin(), ops.end());
  board_read_done_ = false;
}

bool ProProtocolObject::board_next_frame(
    std::chrono::steady_clock::time_point now, uint8_t &cmd, uint8_t &val) {
  if (board_.phase == ProBoardInfo::PHASE_READY && board_.caps2 > 0 &&
      (board_.caps2 & ProBoardInfo::CAP2_LOOP_TELEMETRY) && loop_reads_ >= 2 &&
      now - loop_changed_ > std::chrono::milliseconds(LOOP_STALL_MS_)) {
    board_lost(strf("loop counter (reg 132) stopped at %ld", board_.loop_count));
  }
  // bounded: a CALL always pops itself, so this cannot spin
  for (int guard = 0; guard < 256 && !board_ops_.empty(); guard++) {
    BoardOp &op = board_ops_.front();
    switch (op.kind) {
      case BoardOp::CALL: {
        auto call = std::move(op.call);
        board_ops_.pop_front();
        if (call) call();
        continue;
      }
      case BoardOp::WAIT:
        if (!op.started) {
          op.started = true;
          op.deadline = now + std::chrono::milliseconds(op.wait_ms);
        }
        if (now < op.deadline) return false;
        board_ops_.pop_front();
        continue;
      case BoardOp::SEND:
        cmd = op.cmd;
        val = op.val;
        board_ops_.pop_front();
        return true;
      case BoardOp::READ:
        if (op.started && board_read_done_) {
          board_ops_.pop_front();
          board_read_done_ = false;
          continue;
        }
        if (!op.started || now >= op.deadline) {
          if (op.tries >= BOARD_READ_TRIES_) {
            board_lost(strf("no reply to reg %d", op.val));
            continue;
          }
          op.started = true;
          op.tries++;
          op.deadline = now + std::chrono::milliseconds(BOARD_READ_TIMEOUT_MS_);
          board_read_done_ = false;
          cmd = requestbyte_;
          val = op.val;
          return true;
        }
        return false;  // waiting for the reply; the regular poll goes out
    }
  }
  return false;
}

void ProProtocolObject::board_reply(uint8_t reg, uint16_t value) {
  if (board_ops_.empty() || board_read_done_) return;
  BoardOp &op = board_ops_.front();
  if (op.kind != BoardOp::READ || !op.started || op.val != reg) return;
  board_read_done_ = true;
  if (op.on_value) op.on_value(value);
}

void ProProtocolObject::board_store(uint8_t reg, uint16_t value,
                                    std::chrono::steady_clock::time_point now) {
  const long v = value;
  const bool unsupported = value == REG_UNSUPPORTED_;
  const bool ready = board_.phase == ProBoardInfo::PHASE_READY;
  const long s16 = static_cast<int16_t>(value);
  switch (reg) {
    case to_computer_REG_MOTOR_SLOW_SPEED:
      board_.reg50 = v;
      return;
    case to_computer_REG_MOTOR_SIDE_FAN_SPEED:
      board_.fan_host_floor = unsupported ? -1 : v;
      return;
    case FW_CAPABILITIES2:
      board_.caps2 = v;
      return;
    case FW_PARAM_LAYOUT:
      board_.layout = v;
      return;
    case FW_PARAM_STATUS:
      board_.param_status = v;
      if (ready && (unsupported ||
                    !(v & (ProBoardInfo::PS_LOADED | ProBoardInfo::PS_NO_TABLE)))) {
        board_lost(strf("board restarted or not ready (param status 0x%04lx)", v));
      }
      return;
    case FW_PARAM_LAST_WRITE:
      board_.last_write = v;
      return;
    case FW_PARAM_WRITES:
      board_.write_count = v;
      return;
    case FW_SAVE_STATUS:
      board_.save_status = v;
      return;
    case FW_DRIVE_MODE: {
      board_.drive_mode = v;
      const long want = board_closed_loop_wanted() ? 2 : 0;
      if (ready && v != want) {
        board_lost(strf("drive mode is %ld (reg 110), expected %ld", v, want));
      }
      return;
    }
    case FW_LOOP_FAULTS:
      board_.faults_live = v;
      return;
    case FW_LOOP_FAULTS_STICKY:
      board_.faults_sticky = v;
      return;
    case FW_LOOP_COUNT:
      if (unsupported) {
        if (ready) board_lost("loop counter (reg 132) answers 0x8000");
        return;
      }
      if (loop_reads_ > 0 && v != board_.loop_count) {
        // 15-bit counter; anything else going back is a restart
        const bool wrapped = board_.loop_count > 0x7000 && v < 0x1000;
        if (ready && v < board_.loop_count && !wrapped) {
          board_lost(strf("loop counter went back from %ld to %ld (board restarted)",
                          board_.loop_count, v));
        }
        loop_changed_ = now;
      } else if (loop_reads_ == 0) {
        loop_changed_ = now;
      }
      loop_reads_++;
      if (loop_rate_c0_ < 0) {
        loop_rate_c0_ = v;
        loop_rate_t0_ = now;
      } else {
        const double dt = std::chrono::duration<double>(now - loop_rate_t0_).count();
        if (dt >= 2.0) {
          board_.loop_hz = ((v - loop_rate_c0_) & 0x7FFF) / dt;
          loop_rate_c0_ = v;
          loop_rate_t0_ = now;
        }
      }
      board_.loop_count = v;
      return;
    case FW_LOOP_MAX_DT:
      board_.max_loop_ticks = v;
      return;
    case FW_BOOT_RCON:
      board_.boot_rcon = v;
      return;
    case FW_ABNORMAL_RESETS:
      board_.abnormal_resets = v;
      return;
    case FW_LAST_TRAP:
      board_.last_trap = v;
      return;
    case FW_BOOT_STAGE:
      board_.boot_stage = v;
      if (ready && v != ProBoardInfo::BOOT_STAGE_READY) {
        board_lost(strf("board restarted (boot stage reg 154 = 0x%04lx)", v));
      }
      // 20009: the boot record (power-bus path, battery name bytes), once
      if (v == ProBoardInfo::BOOT_STAGE_READY && board_.fw9.present &&
          !board_.fw9.boot_record_requested) {
        board_.fw9.boot_record_requested = true;
        poll_.read_soon(FW9_POWER_BUS);
        for (int i = 0; i < 5; i++) {
          poll_.read_soon(static_cast<uint8_t>(FW9_NAME_A + 2 * i));
          poll_.read_soon(static_cast<uint8_t>(FW9_NAME_B + 2 * i));
        }
      }
      return;
    case FW_FLIPPER_OFFSET:
      board_.flipper_offset = v;
      return;
    // ---- 20007; 0x8000 (init gate, or not implemented) is no data ----
    case FW_I2C2_STATUS:
      board_.i2c2_status = unsupported ? -1 : v;
      return;
    case FW_I2C2_TRANSACTIONS:
      board_.i2c2_transactions = unsupported ? -1 : v;
      if (!unsupported) board_.i2c2_tx_reads++;
      return;
    // 20007+: the SMBus RelativeStateOfCharge of battery A (I2C2, kept from
    // the last good read) and B (I2C3, garbage when the pack NACKs)
    case REG_ROBOT_REL_SOC_A:
    case REG_ROBOT_REL_SOC_B:
      board_.soc[reg == REG_ROBOT_REL_SOC_B] = unsupported ? -1 : v;
      return;
    case FW_FAN_DUTY:
      board_.fan_duty = unsupported ? -1 : v;
      return;
    case FW_TEMP_1:
    case FW_TEMP_2:
      board_.temp[reg == FW_TEMP_2] = unsupported ? -1 : v;
      return;
    case FW_FAN_STATUS:
      board_.fan_status = unsupported ? -1 : v;
      return;
    case FW_OC_LAST:
      board_.oc_last = unsupported ? -1 : v;
      return;
    case FW_OC_TRIPS:
      if (unsupported) return;
      // a new trip (or the first read after a trip): fetch its context once
      if (v != board_.oc_trips && v > 0) {
        board_.oc_context_valid = false;
        for (uint8_t r : {FW_OC_LAST, FW_OC_SINCE, FW_OC_LOOP, FW_OC_CURRENT_A,
                          FW_OC_CURRENT_B, FW_OC_EFFORT_L, FW_OC_EFFORT_R}) {
          poll_.read_soon(r);
        }
      }
      board_.oc_trips = v;
      return;
    case FW_OC_SINCE:
      board_.oc_since = unsupported ? -1 : v;
      oc_since_t_ = now;
      return;
    case FW_OC_LOOP:
      board_.oc_loop = unsupported ? -1 : v;
      return;
    case FW_OC_CURRENT_A:
    case FW_OC_CURRENT_B:
      board_.oc_current[reg == FW_OC_CURRENT_B] = unsupported ? -1 : v;
      return;
    case FW_OC_EFFORT_L:
    case FW_OC_EFFORT_R:
      if (unsupported) return;
      board_.oc_effort[reg == FW_OC_EFFORT_R] = s16;
      // the last register of the context read on a count change
      if (reg == FW_OC_EFFORT_R) board_.oc_context_valid = true;
      return;
    case FW_OC_PEAK_A:
    case FW_OC_PEAK_B: {
      if (unsupported) return;
      const int side = reg == FW_OC_PEAK_B;
      board_.oc_peak[side] = v;
      board_.oc_peak_max[side] = std::max(board_.oc_peak_max[side], v);
      return;
    }
    case FW_OC_BACKOFF:
      board_.oc_backoff = unsupported ? -1 : v;
      return;
    case FW_SPEED_SHIFT:
      // the firmware sends 2; anything outside 0..4 is not a plausible scale
      board_.speed_shift = (!unsupported && v <= 4) ? v : -1;
      board_apply_speed_shift();
      return;
    case FW_EST_USED:
      if (unsupported) {
        board_.est_used = -1;
        board_.est_rejects[0] = board_.est_rejects[1] = -1;
      } else {
        // intervals are 0..7 (bits 0..2 of each byte); FW 20009 3d puts the
        // speed-plausibility rejection count in bits 3..7
        board_.est_used = v & 0x0707;
        const bool fw9 = fw9_board();
        board_.est_rejects[0] = fw9 ? (v >> 3) & 0x1F : -1;
        board_.est_rejects[1] = fw9 ? (v >> 11) & 0x1F : -1;
      }
      return;
    default:
      break;
  }
  if (board_.fw9.present && board_store_fw9(reg, v, unsupported)) return;
  if (reg >= FW_I2C2_JOB_BASE && reg < FW_I2C2_JOB_BASE + 2 * ProBoardInfo::I2C2_JOBS &&
      reg % 2 == 1) {
    board_.i2c2_job[(reg - FW_I2C2_JOB_BASE) / 2] = unsupported ? -1 : v;
    return;
  }
  if (reg >= FW_SETPOINT_LEFT && reg <= FW_INTEGRAL_RIGHT && reg % 2 == 0) {
    if (unsupported) return;
    const int idx = (reg - FW_SETPOINT_LEFT) / 2;  // 0..7
    if (idx < 4) {
      // setpoint / measured: ERPM >> speed_shift on 20007
      speed_raw_[idx] = s16;
      board_apply_speed_shift();
    } else {
      long *const fields[2] = {board_.effort, board_.integral};
      fields[(idx - 4) / 2][idx % 2] = s16;
    }
    telemetry_seen_[idx] = now;
    telemetry_have_[idx] = true;
    return;
  }
  if (reg >= FW_PARAM_BASE && reg % 2 == 0 &&
      (reg - FW_PARAM_BASE) / 2 < PRO_FW_PARAM_COUNT) {
    board_.value[(reg - FW_PARAM_BASE) / 2] = v;
  }
}

void ProProtocolObject::board_set_phase(ProBoardInfo::Phase phase,
                                        const std::string &reason) {
  if (board_.phase == ProBoardInfo::PHASE_READY && phase != ProBoardInfo::PHASE_READY) {
    board_.gate_closures++;
  }
  board_.phase = phase;
  board_.ready = phase == ProBoardInfo::PHASE_READY;
  board_.reason = reason;
}

bool ProProtocolObject::board_closed_loop_wanted() const {
  return board_.mode_active == PRO_FIRMWARE_CLOSED_LOOP;
}

void ProProtocolObject::apply_pid_mode() {
  const bool host = board_.mode_active == PRO_HOST_CLOSED_LOOP;
  if (host == closed_loop_) return;
  closed_loop_ = host;
  const PidGains gains = {pid_.kp, pid_.ki, pid_.kd};
  motor1_control_ = OdomControl(closed_loop_, gains, 1.5, 0);
  motor2_control_ = OdomControl(closed_loop_, gains, 1.5, 0);
}

void ProProtocolObject::board_rates() {
  const double fast = board_closed_loop_wanted() ? TELEMETRY_FAST_CL_HZ_
                                                 : TELEMETRY_FAST_HZ_;
  poll_.set_register_rate(FW_PARAM_STATUS, MONITOR_STATUS_HZ_);
  poll_.set_register_rate(FW_LOOP_COUNT, MONITOR_STATUS_HZ_);
  poll_.set_register_rate(FW_BOOT_STAGE, MONITOR_STATUS_HZ_);
  poll_.set_register_rate(FW_DRIVE_MODE, MONITOR_MODE_HZ_);
  for (uint8_t reg : {FW_SETPOINT_LEFT, FW_SETPOINT_RIGHT, FW_MEASURED_LEFT,
                      FW_MEASURED_RIGHT, FW_EFFORT_LEFT, FW_EFFORT_RIGHT}) {
    poll_.set_register_rate(reg, fast);
  }
  for (uint8_t reg : {FW_INTEGRAL_LEFT, FW_INTEGRAL_RIGHT, FW_LOOP_FAULTS,
                      FW_LOOP_FAULTS_STICKY}) {
    poll_.set_register_rate(reg, TELEMETRY_HZ_);
  }
  for (uint8_t reg : {FW_LOOP_MAX_DT, FW_BOOT_RCON, FW_ABNORMAL_RESETS, FW_LAST_TRAP}) {
    poll_.set_register_rate(reg, TELEMETRY_SLOW_HZ_);
  }
  poll_.set_register_rate(FW_I2C2_STATUS, I2C2_HZ_);
  poll_.set_register_rate(FW_I2C2_TRANSACTIONS, I2C2_HZ_);
  for (int job = 0; job < ProBoardInfo::I2C2_JOBS; job++) {
    poll_.set_register_rate(static_cast<uint8_t>(FW_I2C2_JOB_BASE + 2 * job), I2C2_HZ_);
  }
  for (uint8_t reg : {FW_FAN_DUTY, FW_TEMP_1, FW_TEMP_2, FW_FAN_STATUS}) {
    poll_.set_register_rate(reg, THERMAL_HZ_);
  }
  poll_.set_register_rate(FW_OC_BACKOFF, OC_STATE_HZ_);
  // 239/241 clear on read: a fixed slow rate, the host keeps the maximum
  for (uint8_t reg : {FW_OC_TRIPS, FW_OC_PEAK_A, FW_OC_PEAK_B}) {
    poll_.set_register_rate(reg, OC_SLOW_HZ_);
  }
  poll_.set_register_rate(FW_EST_USED, EST_USED_HZ_);
  for (uint8_t reg : {FW9_I2C2_BUS, FW9_THERMAL, FW9_BIL, FW9_HOOK, FW9_DIR_L, FW9_DIR_R,
                      FW9_KICKS, FW9_LOWV, FW9_FAN_TACH}) {
    poll_.set_register_rate(reg, FW9_HZ_);
  }
  // 145 lo clears on read: a fixed rate, the host keeps the maximum
  for (uint8_t reg : {FW9_I2C2_CLEARS, FW9_I2C2_ERRORS, FW9_I2C2_TIMEOUTS, FW9_A3930,
                      FW9_A3930_CHANGES, FW9_THERMAL_T, FW9_BIL_COUNT, FW9_OC_TRACE,
                      FW9_FF_SCALE, FW9_PROBE_L, FW9_PROBE_R, FW9_FLIP_REVERSALS,
                      FW9_LOOP_SAMPLES}) {
    poll_.set_register_rate(reg, FW9_SLOW_HZ_);
  }
  poll_.set_register_rate(FW9_FAN_BOOT, FW9_FAN_BOOT_HZ_);
}

bool ProProtocolObject::fw9_board() const {
  return board_.applicable && fw_.build_no >= 20009 && fw_.build_no <= 29999;
}

bool ProProtocolObject::board_store_fw9(uint8_t reg, long v, bool unsupported) {
  ProFw20009 &f = board_.fw9;
  const long val = unsupported ? -1 : v;
  if (reg >= FW9_NAME_A && reg <= FW9_NAME_A + 8 && reg % 2 == 1) {
    f.name_a[(reg - FW9_NAME_A) / 2] = val;
    return true;
  }
  if (reg >= FW9_NAME_B && reg <= FW9_NAME_B + 8 && reg % 2 == 1) {
    f.name_b[(reg - FW9_NAME_B) / 2] = val;
    return true;
  }
  switch (reg) {
    case FW9_I2C2_CLEARS: f.i2c2_clears = val; return true;
    case FW9_I2C2_BUS: f.i2c2_bus = val; return true;
    case FW9_I2C2_ERRORS: f.i2c2_errors = val; return true;
    case FW9_I2C2_TIMEOUTS: f.i2c2_timeouts = val; return true;
    case FW9_POWER_BUS: f.power_bus = val; return true;
    case FW9_THERMAL: f.thermal = val; return true;
    case FW9_A3930: f.a3930 = val; return true;
    case FW9_A3930_CHANGES: f.a3930_changes = val; return true;
    case FW9_THERMAL_T: f.thermal_t = val; return true;
    case FW9_BIL: f.bil = val; return true;
    case FW9_BIL_COUNT: f.bil_count = val; return true;
    case FW9_OC_TRACE:
      f.oc_trace = val;
      if (val >= 0) f.oc_trace_max = std::max(f.oc_trace_max, val & 0xFF);
      return true;
    case FW9_HOOK: f.hook = val; return true;
    case FW9_FF_SCALE: f.ff_scale = val; return true;
    case FW9_PROBE_L:
    case FW9_PROBE_R: f.probe[reg == FW9_PROBE_R] = val; return true;
    case FW9_FLIP_REVERSALS: f.flip_reversals = val; return true;
    case FW9_LOOP_SAMPLES:  // hi byte carries the MAX6615 reg 0x1C read at boot
      f.loop_samples = val & 0xFF;
      f.fan_reg1c = (val & 0x4000) ? ((val >> 8) & 0x3F) : -1;
      return true;
    case FW9_LOWV: f.lowv = val; return true;
    case FW9_FAN_TACH: f.fan_tach = val; return true;
    case FW9_DIR_L:
    case FW9_DIR_R: {
      const int side = reg == FW9_DIR_R;
      if (val >= 0 && f.dir[side] >= 0) {
        ProFw20009::unwrap(f.dir[side] & 0xFF, val & 0xFF, 8, f.dir_changes[side]);
        ProFw20009::unwrap((f.dir[side] >> 8) & 0x7F, (val >> 8) & 0x7F, 7, f.dir_glitches[side]);
      }
      f.dir[side] = val;
      return true;
    }
    case FW9_KICKS:
      if (val >= 0 && f.kicks >= 0) {
        ProFw20009::unwrap(f.kicks & 0xFF, val & 0xFF, 8, f.kicks_total[0]);
        ProFw20009::unwrap((f.kicks >> 8) & 0x7F, (val >> 8) & 0x7F, 7, f.kicks_total[1]);
      }
      f.kicks = val;
      return true;
    case FW9_FAN_BOOT:
      f.fan_boot = val;
      // the boot record is read once when ready; a register-list rebuild can
      // drop that request, so ask again (every 5 s at most) until it arrives
      if (board_.phase == ProBoardInfo::PHASE_READY && f.boot_record_requested &&
          (f.power_bus < 0 || f.name_b[4] < 0)) {
        poll_.read_soon(FW9_POWER_BUS);
        for (int i = 0; i < 5; i++) {
          poll_.read_soon(static_cast<uint8_t>(FW9_NAME_A + 2 * i));
          poll_.read_soon(static_cast<uint8_t>(FW9_NAME_B + 2 * i));
        }
      }
      return true;
    default:
      return false;
  }
}

const char *ProFw20009::power_bus_path_name(long path) {
  switch (path) {
    case 0: return "not run";
    case 1: return "already on";
    case 2: return "warm restart";
    case 3: return "BB-2590";
    case 4: return "BT-70791B";
    case 5: return "BT-70791C";
    case 6: return "ROBOTEX";
    case 7: return "unknown battery (hybrid soft start)";
    default: return "";
  }
}

std::string ProFw20009::name_text(const long regs[5]) {
  std::string out;
  for (int i = 0; i < 5; i++) {
    if (regs[i] < 0) return "";
    for (int k = 0; k < 2; k++) {
      if (i == 0 && k == 0) continue;  // the gauge's length byte
      const int c = (regs[i] >> (8 * k)) & 0xFF;
      if (c == 0) continue;
      out += (c >= 32 && c < 127) ? static_cast<char>(c) : '?';
    }
  }
  return out;
}

std::string ProFw20009::fan_boot_names(long v) {
  static const char *const names[8] = {"ran", "chip", "burst", "profile", "FAILED",
                                       "MISMATCH", "duty_seen", "spin_seen"};
  if (v < 0) return "";
  std::string out;
  for (int i = 0; i < 8; i++) {
    if (v & (1L << i)) out += (out.empty() ? "" : "|") + std::string(names[i]);
  }
  if (v & FB_LATE) out += (out.empty() ? "" : "|") + std::string("late_burst");
  return out;
}

void ProFw20009::unwrap(long prev, long now, int bits, unsigned long &total) {
  const long mod = 1L << bits;
  total += static_cast<unsigned long>(((now - prev) % mod + mod) % mod);
}

void ProProtocolObject::board_apply_speed_shift() {
  const long shift = board_.speed_shift;
  long *const fields[2] = {board_.setpoint, board_.measured};
  for (int i = 0; i < 4; i++) {
    // ERPM >> shift on the wire; a multiplication keeps the sign exact
    fields[i / 2][i % 2] = shift > 0 ? speed_raw_[i] * (1L << shift) : speed_raw_[i];
  }
}

void ProProtocolObject::board_apply_configured_targets() {
  board_.target = fw_param_configured_targets_locked(board_.layout, fw_profile_,
                                                     &board_.target_source);
  board_.fw_profile = fw_profile_;
  targets_layout_ = board_.layout;
}

std::array<long, PRO_FW_PARAM_COUNT> ProProtocolObject::fw_param_configured_targets_locked(
    long layout, ProFwProfile profile, std::array<int, PRO_FW_PARAM_COUNT> *source) const {
  std::array<long, PRO_FW_PARAM_COUNT> t = fw_base_targets_;
  std::array<int, PRO_FW_PARAM_COUNT> src{};
  src.fill(ProBoardInfo::TARGET_BASE);
  auto replace = [&](long l, int how) {
    const auto it = fw_layout_targets_.find(l);
    if (it == fw_layout_targets_.end()) return;
    for (int id = 0; id < PRO_FW_PARAM_COUNT; id++) {
      if (it->second[id] < 0) continue;
      t[id] = it->second[id];
      src[id] = how;
    }
  };
  if (profile == PRO_FW_PROFILE_20007 && pro_fw_layout_has_cl(layout)) {
    // what a 20007 board gets, with every 20008 / 20009 feature off (CL_FLAGS 0)
    replace(PRO_FW_PARAM_LAYOUT_0120, ProBoardInfo::TARGET_PROFILE);
    for (int id = PRO_FW_PARAM_COUNT_0120; id < PRO_FW_PARAM_COUNT; id++) {
      const long off = pro_fw_param_off_value(id);
      if (off < 0) continue;
      t[id] = off;
      src[id] = ProBoardInfo::TARGET_PROFILE;
    }
    // KP: a 20007 board's target, also when it came from fw.kp
    src[0] = ProBoardInfo::TARGET_PROFILE;
  } else {
    // a 20009 board (0x0130) runs the 20008-cl controller plus new features:
    // it gets the fw_layout_012e values, then its own fw_layout_0130 ones
    if (layout == PRO_FW_PARAM_LAYOUT_0130) replace(PRO_FW_PARAM_LAYOUT_012E, ProBoardInfo::TARGET_LAYOUT);
    replace(layout, ProBoardInfo::TARGET_LAYOUT);
  }
  if (source) *source = src;
  return t;
}

std::array<long, PRO_FW_PARAM_COUNT> ProProtocolObject::fw_param_configured_targets(
    long layout, ProFwProfile profile, std::array<int, PRO_FW_PARAM_COUNT> *source) {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  return fw_param_configured_targets_locked(layout, profile, source);
}

const ProFwParamSpec &ProProtocolObject::board_spec(int id) const {
  const ProFwParamSpec *table = pro_fw_param_table(board_.layout);
  if (!table || id >= pro_fw_param_count(board_.layout)) table = PRO_FW_PARAMS;
  return table[id];
}

std::string ProProtocolObject::layout_hint(int id, long value) const {
  if ((board_.layout == PRO_FW_PARAM_LAYOUT_0120 || pro_fw_layout_has_cl(board_.layout)) &&
      id == 9 && value == 0) {
    return " (FW 20007 no longer accepts 0 = off for SP_ACCEL: use 2000..32000; 20000 is "
           "the firmware default and is valid on 20004..20006 too)";
  }
  if (board_.layout == PRO_FW_PARAM_LAYOUT && id == 11 && value > 3000 && value <= 5000) {
    return " (SP_SCALE above 3000 needs FW 20007; on this board pro_bytes_per_mps must "
           "be >= 47)";
  }
  return "";
}

void ProProtocolObject::board_job_done(bool ok, const std::string &message) {
  if (job_kind_ == JOB_NONE) return;
  job_result_.ok = ok;
  job_result_.message = message;
  job_done_serial_ = job_serial_;
  job_kind_ = JOB_NONE;
  job_cv_.notify_all();
}

void ProProtocolObject::board_reset() {
  board_epoch_++;
  board_ops_.clear();
  board_read_done_ = false;
  board_job_done(false, "the link to the board restarted");
  const bool resolved = fw_.state == ProFirmwareInfo::RESOLVED;
  const bool applicable = resolved &&
                          fw_.family == ProFirmwareInfo::FAMILY_ID_REGS &&
                          fw_.capabilities >= 0 &&
                          (fw_.capabilities & ProFirmwareInfo::CAP_EXT_CAPS);
  // the bounds are compiled into the firmware: keep them for the same build
  const std::string key = std::to_string(fw_.build_no) + ":" + fw_.source_hash_hex();
  if (resolved && key != bounds_key_) bounds_cached_ = false;
  ProBoardInfo next;
  next.target = board_.target;
  next.target_source = board_.target_source;
  next.fw_profile = board_.fw_profile;
  next.flipper_offset_target = board_.flipper_offset_target;
  next.mode_requested = board_.mode_requested;
  next.mode_active = board_.mode_active;
  next.mode_source = board_.mode_source;
  next.ready_count = board_.ready_count;
  next.gate_closures =
      board_.gate_closures + (board_.phase == ProBoardInfo::PHASE_READY ? 1 : 0);
  next.writes_ok = board_.writes_ok;
  next.writes_failed = board_.writes_failed;
  next.saves = board_.saves;
  if (bounds_cached_) {
    next.min = board_.min;
    next.max = board_.max;
    next.def = board_.def;
    next.bounds_from_board = board_.bounds_from_board;
  }
  board_ = next;
  board_.applicable = applicable;
  loop_reads_ = 0;
  loop_rate_c0_ = -1;
  telemetry_have_.fill(false);
  speed_raw_.fill(0);
  if (!applicable) {
    board_set_phase(ProBoardInfo::PHASE_NONE, "");
    if (resolved) {
      board_resolve_auto_mode();  // no layout: open_loop
      if (board_.mode_requested == PRO_FIRMWARE_CLOSED_LOOP) {
        board_.mode_active = PRO_OPEN_LOOP;
        board_.mode_error =
            "firmware_closed_loop needs FW 20004 or later (reg 84 bit 14, "
            "reg 100 bit 1): running open loop";
      } else {
        board_.mode_active = board_.mode_requested;
      }
      apply_pid_mode();
    }
    return;
  }
  bounds_key_ = key;
  board_caps();
}

void ProProtocolObject::board_lost(const std::string &why) {
  // 20009: a restarted board has a new boot record
  board_.fw9.boot_record_requested = false;
  board_epoch_++;
  board_ops_.clear();
  board_read_done_ = false;
  board_.ready = false;
  board_.closed_loop_confirmed = false;
  loop_reads_ = 0;
  board_job_done(false, why);
  board_.reason = why + "; motors held neutral";
  if (board_.caps2 <= 0 || board_.caps2 == REG_UNSUPPORTED_) {
    board_caps();
  } else {
    board_boot();
  }
}

void ProProtocolObject::board_retry(ProBoardInfo::Phase phase, int after_ms,
                                    const std::string &reason) {
  board_set_phase(phase, reason);
  std::vector<BoardOp> ops;
  op_wait(ops, after_ms);
  op_call(ops, [this, phase] {
    switch (phase) {
      case ProBoardInfo::PHASE_CAPS:
        board_caps();
        break;
      case ProBoardInfo::PHASE_MODE:
        board_mode();
        break;
      default:
        board_boot();
        break;
    }
  });
  run_ops(ops);
}

void ProProtocolObject::board_caps() {
  board_set_phase(ProBoardInfo::PHASE_CAPS,
                  board_.reason.empty() ? "reading the board capabilities (reg 100)"
                                        : board_.reason);
  std::vector<BoardOp> ops;
  op_read(ops, FW_CAPABILITIES2, nullptr);
  op_read(ops, FW_PARAM_LAYOUT, nullptr);
  op_call(ops, [this] {
    const long caps2 = board_.caps2;
    if (caps2 < 0 || caps2 == REG_UNSUPPORTED_ || (caps2 & 0x8000)) {
      // reg 84 promised reg 100 but it is not there: nothing to wait for
      board_.applicable = false;
      board_set_phase(ProBoardInfo::PHASE_NONE, "");
      board_resolve_auto_mode();  // no layout: open_loop
      if (board_.mode_requested == PRO_FIRMWARE_CLOSED_LOOP) {
        board_.mode_active = PRO_OPEN_LOOP;
        board_.mode_error =
            "firmware_closed_loop needs reg 100 (answers 0x8000): running open loop";
      }
      apply_pid_mode();
      rebuild_poll_plan();
      return;
    }
    if (caps2 == 0) {
      board_retry(ProBoardInfo::PHASE_CAPS, BOOT_RECHECK_MS_,
                  "board not ready: reg 100 reads 0 (still booting); motors held neutral");
      return;
    }
    board_.mode_active = board_.mode_requested;
    board_.mode_error.clear();
    board_.layout_error.clear();
    // 20007: the speed telemetry scale is unknown until reg 245 is read
    board_.speed_shift = (caps2 & ProBoardInfo::CAP2_SPEED_SHIFT) ? -1 : 0;
    board_apply_speed_shift();
    const long cl_bits =
        ProBoardInfo::CAP2_CLOSED_LOOP_V2 | ProBoardInfo::CAP2_LOOP_TELEMETRY;
    if (board_.mode_requested == PRO_FIRMWARE_CLOSED_LOOP &&
        (caps2 & cl_bits) != cl_bits) {
      board_.mode_active = PRO_OPEN_LOOP;
      board_.mode_error = strf(
          "firmware_closed_loop needs reg 100 bits 1 and 2 (board: 0x%04lx): "
          "running open loop", caps2);
    }
    apply_pid_mode();
    rebuild_poll_plan();
    board_.reason.clear();
    if (caps2 & ProBoardInfo::CAP2_PARAM_TABLE) {
      board_boot();
    } else {
      board_mode();
    }
  });
  run_ops(ops);
}

void ProProtocolObject::board_boot() {
  board_set_phase(ProBoardInfo::PHASE_BOOT,
                  board_.reason.empty() ? "waiting for the board to finish booting"
                                        : board_.reason);
  const bool telemetry =
      board_.caps2 > 0 && (board_.caps2 & ProBoardInfo::CAP2_LOOP_TELEMETRY);
  auto count = std::make_shared<std::array<long, 2>>();
  count->fill(-1);
  const bool gate = board_.caps2 > 0 && (board_.caps2 & ProBoardInfo::CAP2_INIT_GATE);
  std::vector<BoardOp> ops;
  if (gate) op_read(ops, FW_BOOT_STAGE, nullptr);
  op_read(ops, FW_PARAM_STATUS, nullptr);
  if (telemetry) {
    op_read(ops, FW_LOOP_COUNT, [count](uint16_t v) { (*count)[0] = v; });
    op_wait(ops, 150);  // 15 steps of the 100 Hz loop
    op_read(ops, FW_LOOP_COUNT, [count](uint16_t v) { (*count)[1] = v; });
  }
  op_call(ops, [this, count, telemetry, gate] {
    // 20006: everything but 40, 72..92, 100 and 154 answers 0x8000 until
    // reg 154 reads 0x00FF; the 20004/20005 rule below still has to hold
    if (gate && board_.boot_stage != ProBoardInfo::BOOT_STAGE_READY) {
      board_retry(ProBoardInfo::PHASE_BOOT, BOOT_RECHECK_MS_,
                  strf("board not ready: boot stage 0x%04lx (reg 154, 0x00ff = ready); "
                       "motors held neutral", board_.boot_stage & 0xFFFF));
      return;
    }
    const long st = board_.param_status;
    const bool status_ok =
        st >= 0 && st != REG_UNSUPPORTED_ &&
        (st & (ProBoardInfo::PS_LOADED | ProBoardInfo::PS_NO_TABLE));
    const long c0 = (*count)[0];
    const long c1 = (*count)[1];
    const bool loop_ok = !telemetry || (c0 >= 0 && c1 >= 0 && c0 != REG_UNSUPPORTED_ &&
                                        c1 != REG_UNSUPPORTED_ && c0 != c1);
    if (status_ok && loop_ok) {
      board_.reason.clear();
      // the layout word, read once the board is up (20006 gates it until then)
      std::vector<BoardOp> next;
      op_read(next, FW_PARAM_LAYOUT, nullptr);
      // 20007: regs 116..122 = ERPM >> reg 245
      if (board_.caps2 & ProBoardInfo::CAP2_SPEED_SHIFT) {
        op_read(next, FW_SPEED_SHIFT, nullptr);
      }
      op_call(next, [this] {
        board_.layout_error.clear();
        // control_mode auto: the mode for this layout, before the mode step
        board_resolve_auto_mode();
        const int count = pro_fw_param_count(board_.layout);
        if (count > 0 && board_.param_count != count) {
          // a different table: the bounds come from it (or the board) again
          board_.param_count = count;
          if (!bounds_cached_) {
            const ProFwParamSpec *table = pro_fw_param_table(board_.layout);
            for (int id = 0; id < count; id++) {
              board_.min[id] = table[id].min;
              board_.max[id] = table[id].max;
              board_.def[id] = table[id].def;
            }
          }
        }
        // the targets of this layout (fw.* and its fw_layout_* replacements),
        // once per layout so live sets survive a board reset
        if (count > 0 && board_.layout != targets_layout_) board_apply_configured_targets();
        if (count == 0) {
          board_.param_count = 0;
          board_.layout_error = strf(
              "parameter layout 0x%04lx (reg 102) is not a supported one (0x%04x FW "
              "20004..20006, 0x%04x FW 20007, 0x%04x FW 20008-cl, 0x%04x FW 20009): no "
              "firmware parameter is written",
              board_.layout & 0xFFFF, PRO_FW_PARAM_LAYOUT, PRO_FW_PARAM_LAYOUT_0120,
              PRO_FW_PARAM_LAYOUT_012E, PRO_FW_PARAM_LAYOUT_0130);
          if (board_.mode_requested == PRO_FIRMWARE_CLOSED_LOOP) {
            board_.mode_active = PRO_OPEN_LOOP;
            board_.mode_error =
                "firmware_closed_loop refused: the board's parameter layout is not "
                "supported, so its gains are unknown; running open loop";
            apply_pid_mode();
            board_rates();
          }
          // a table this driver does not know: nothing to check or write
          board_mode();
          return;
        }
        if (bounds_cached_) {
          board_values();
        } else {
          board_bounds();
        }
      });
      run_ops(next);
      return;
    }
    std::string why = strf("board not ready: param status 0x%04lx (%s)", st & 0xFFFF,
                           status_ok ? "ok" : "neither LOADED nor NO_TABLE");
    if (!loop_ok) why += strf(", loop counter %ld not advancing", c1);
    board_retry(ProBoardInfo::PHASE_BOOT, BOOT_RECHECK_MS_,
                why + "; motors held neutral");
  });
  run_ops(ops);
}

void ProProtocolObject::board_bounds() {
  board_set_phase(ProBoardInfo::PHASE_BOUNDS, "reading the parameter bounds (140..146)");
  auto bounds = std::make_shared<std::array<std::array<long, 4>, PRO_FW_PARAM_COUNT>>();
  for (auto &b : *bounds) b.fill(-1);
  std::vector<BoardOp> ops;
  const int count = board_.param_count;
  for (int id = 0; id < count; id++) {
    // select (motors neutral), then the poll of 140 cancels the sequence
    // silently, which the firmware allows
    op_send(ops, CMD_PARAM_SELECT_, static_cast<uint8_t>(id));
    const uint8_t regs[4] = {FW_SELECTED_ID, FW_SELECTED_MIN, FW_SELECTED_MAX,
                             FW_SELECTED_DEFAULT};
    for (int k = 0; k < 4; k++) {
      op_read(ops, regs[k], [bounds, id, k](uint16_t v) { (*bounds)[id][k] = v; });
    }
  }
  op_call(ops, [this, bounds, count] {
    int from_board = 0;
    for (int id = 0; id < count; id++) {
      const auto &b = (*bounds)[id];
      const bool valid = b[0] == id && b[1] != REG_UNSUPPORTED_ &&
                         b[2] != REG_UNSUPPORTED_ && b[3] != REG_UNSUPPORTED_ &&
                         b[1] <= b[3] && b[3] <= b[2];
      if (valid) {
        board_.min[id] = b[1];
        board_.max[id] = b[2];
        board_.def[id] = b[3];
        from_board++;
      } else {
        const ProFwParamSpec &spec = board_spec(id);
        board_.min[id] = spec.min;
        board_.max[id] = spec.max;
        board_.def[id] = spec.def;
      }
    }
    board_.bounds_from_board = count > 0 && from_board == count;
    bounds_cached_ = true;
    board_values();
  });
  run_ops(ops);
}

void ProProtocolObject::board_values() {
  const int count = board_.param_count;
  board_set_phase(ProBoardInfo::PHASE_VALUES,
                  strf("reading the parameter table (160..%d)", FW_PARAM_BASE + 2 * (count - 1)));
  std::vector<BoardOp> ops;
  for (int id = 0; id < count; id++) {
    op_read(ops, static_cast<uint8_t>(FW_PARAM_BASE + 2 * id), nullptr);
  }
  op_read(ops, FW_PARAM_STATUS, nullptr);
  if (board_.caps2 & ProBoardInfo::CAP2_FLIPPER_OFFSET) {
    op_read(ops, FW_FLIPPER_OFFSET, nullptr);
  }
  // reg 84 is computed at run time (bit 6 follows TACH_STALE_MS); during the
  // boot window it can differ from what the handshake read
  op_read(ops, FW_CAPABILITIES, [this](uint16_t v) {
    if (v == REG_UNSUPPORTED_ || (v & 0x8000) ||
        !(v & ProFirmwareInfo::CAP_ID_REGS) || v == fw_.capabilities) {
      return;
    }
    fw_.capabilities = v;
    char name[32];
    std::snprintf(name, sizeof(name), "caps_0x%04x", v);
    fw_.profile = name;
  });
  op_call(ops, [this, count] {
    for (int id = 0; id < count; id++) {
      const long v = board_.value[id];
      if (v < 0 || v == REG_UNSUPPORTED_ || v < board_.min[id] || v > board_.max[id]) {
        board_retry(ProBoardInfo::PHASE_BOOT, BOOT_RECHECK_MS_,
                    strf("board not ready: %s = %ld outside [%ld, %ld]; motors held neutral",
                         board_spec(id).fw_name, v, board_.min[id], board_.max[id]));
        return;
      }
    }
    board_sync();
  });
  run_ops(ops);
}

std::vector<ProProtocolObject::BoardOp> ProProtocolObject::write_ops(
    int id, uint16_t value, int retries,
    std::function<void(bool, std::string)> done) {
  auto w = std::make_shared<WriteState>();
  const uint8_t readback_reg = id == PRO_FW_FLIPPER_OFFSET_ID
                                   ? static_cast<uint8_t>(FW_FLIPPER_OFFSET)
                                   : static_cast<uint8_t>(FW_PARAM_BASE + 2 * id);
  std::vector<BoardOp> ops;
  op_read(ops, FW_PARAM_WRITES, [w](uint16_t v) { w->before = v; });
  // three consecutive frames, motors neutral, nothing in between
  op_send(ops, CMD_PARAM_SELECT_, static_cast<uint8_t>(id));
  op_send(ops, CMD_PARAM_HI_, static_cast<uint8_t>(value >> 8));
  op_send(ops, CMD_PARAM_LO_, static_cast<uint8_t>(value & 0xFF));
  op_wait(ops, PARAM_APPLY_WAIT_MS_);
  op_read(ops, FW_PARAM_WRITES, [w](uint16_t v) { w->after = v; });
  op_read(ops, FW_PARAM_LAST_WRITE, [w](uint16_t v) { w->result = v; });
  op_read(ops, readback_reg, [w](uint16_t v) { w->readback = v; });
  op_call(ops, [this, w, id, value, retries, done] {
    const long code = w->result >= 0 ? (w->result & 0xFF) : -1;
    const long rid = w->result >= 0 ? ((w->result >> 8) & 0xFF) : -1;
    const bool processed = w->before >= 0 && w->after >= 0 && w->after != w->before;
    if (retries > 0 && (!processed || code == ProBoardInfo::WR_ABORTED ||
                        code == ProBoardInfo::WR_BUSY)) {
      prepend_ops(write_ops(id, value, retries - 1, done));
      return;
    }
    const bool ok = processed && rid == id && code == ProBoardInfo::WR_OK &&
                    w->readback == value;
    if (ok) {
      board_.writes_ok++;
    } else {
      board_.writes_failed++;
    }
    std::string msg;
    const std::string label = pro_fw_param_ros_name(id);
    const char *name = label.c_str();
    if (ok) {
      msg = strf("%s = %u written and read back", name, value);
    } else if (!processed) {
      msg = strf("%s = %u not applied: the board did not take the write "
                 "(reg 108 stayed %ld); value is %ld", name, value, w->after,
                 w->readback);
    } else {
      msg = strf("%s = %u not applied: board result %s (reg 106 id %ld), "
                 "value is %ld", name, value,
                 ProBoardInfo::write_result_name(static_cast<int>(code)), rid,
                 w->readback);
    }
    done(ok, msg);
  });
  return ops;
}

void ProProtocolObject::board_sync() {
  board_set_phase(ProBoardInfo::PHASE_SYNC, "writing the configured parameters");
  auto errors = std::make_shared<std::vector<std::string>>();
  std::vector<BoardOp> ops;
  for (int id = 0; id < board_.param_count; id++) {
    const long t = board_.target[id];
    if (t < 0 || t == board_.value[id]) continue;
    if (!protection_write_permitted_locked(id)) continue;  // never without permission
    if (t < board_.min[id] || t > board_.max[id]) {
      errors->push_back(strf("%s = %ld outside the board's [%ld, %ld], not written%s",
                             pro_fw_param_ros_name(id).c_str(), t, board_.min[id],
                             board_.max[id], layout_hint(id, t).c_str()));
      continue;
    }
    auto w = write_ops(id, static_cast<uint16_t>(t), 1,
                       [errors](bool ok, std::string msg) {
                         if (!ok) errors->push_back(msg);
                       });
    ops.insert(ops.end(), w.begin(), w.end());
  }
  const long fo = board_.flipper_offset_target;
  if (fo >= 0 && (board_.caps2 & ProBoardInfo::CAP2_FLIPPER_OFFSET) &&
      fo != board_.flipper_offset) {
    if (fo > 359) {
      errors->push_back(strf("fw.flipper_offset = %ld outside [0, 359], not written", fo));
    } else {
      auto w = write_ops(PRO_FW_FLIPPER_OFFSET_ID, static_cast<uint16_t>(fo), 1,
                         [errors](bool ok, std::string msg) {
                           if (!ok) errors->push_back(msg);
                         });
      ops.insert(ops.end(), w.begin(), w.end());
    }
  }
  op_read(ops, FW_PARAM_STATUS, nullptr);
  op_call(ops, [this, errors] {
    std::string all;
    for (const auto &e : *errors) all += (all.empty() ? "" : "; ") + e;
    board_.sync_error = all;
    board_mode();
  });
  run_ops(ops);
}

void ProProtocolObject::board_mode() {
  const bool want_cl = board_closed_loop_wanted();
  if (board_.caps2 <= 0 || !(board_.caps2 & ProBoardInfo::CAP2_LOOP_TELEMETRY)) {
    // no reg 110 to check (and firmware_closed_loop was refused)
    board_ready();
    return;
  }
  board_set_phase(ProBoardInfo::PHASE_MODE,
                  !board_.reason.empty()
                      ? board_.reason
                      : want_cl ? "entering the firmware closed loop (3x 240/1)"
                                : "checking the drive mode (reg 110)");
  std::vector<BoardOp> ops;
  op_read(ops, FW_DRIVE_MODE, nullptr);
  op_call(ops, [this, want_cl] {
    const long want = want_cl ? 2 : 0;
    if (board_.drive_mode == want) {
      board_wait_mode(want, std::chrono::steady_clock::now());
      return;
    }
    // armed: three identical frames with neutral motors
    std::vector<BoardOp> next;
    op_send(next, CMD_CLOSED_LOOP_, want_cl ? 1 : 0, ARMED_FRAMES_);
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(MODE_CONFIRM_TIMEOUT_MS_);
    op_call(next, [this, want, deadline] { board_wait_mode(want, deadline); });
    run_ops(next);
  });
  run_ops(ops);
}

void ProProtocolObject::board_wait_mode(
    long want, std::chrono::steady_clock::time_point deadline) {
  auto confirmed = [this, want] {
    if (want != 2) {
      board_.closed_loop_confirmed = false;
      board_ready();
      return;
    }
    std::vector<BoardOp> ops;
    op_read(ops, to_computer_REG_MOTOR_SLOW_SPEED, nullptr);
    op_call(ops, [this] {
      board_.closed_loop_confirmed = true;
      board_ready();
    });
    run_ops(ops);
  };
  if (board_.drive_mode == want) {
    confirmed();
    return;
  }
  std::vector<BoardOp> ops;
  op_wait(ops, 50);
  op_read(ops, FW_DRIVE_MODE, nullptr);
  op_call(ops, [this, want, deadline, confirmed] {
    if (board_.drive_mode == want) {
      confirmed();
      return;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      const std::string why = strf(
          "%s not confirmed: reg 110 = %ld after %d ms; motors held neutral, "
          "retrying in %d s",
          want == 2 ? "firmware closed-loop entry (3x 240/1)"
                    : "closed-loop exit (3x 240/0)",
          board_.drive_mode, MODE_CONFIRM_TIMEOUT_MS_, MODE_RETRY_MS_ / 1000);
      board_job_done(false, why);
      board_retry(ProBoardInfo::PHASE_MODE, MODE_RETRY_MS_, why);
      return;
    }
    board_wait_mode(want, deadline);
  });
  run_ops(ops);
}

void ProProtocolObject::board_ready() {
  board_set_phase(ProBoardInfo::PHASE_READY, "");
  board_.ready_count++;
  loop_reads_ = 0;
  loop_changed_ = std::chrono::steady_clock::now();
  if (!unsupported_regs_.empty()) {
    // a 0x8000 seen while the board was restarting (a reset noticed one
    // poll late) is not proof the register is missing: poll everything
    // again; a register this build really lacks is dropped on its next reply
    unsupported_regs_.clear();
    rebuild_poll_plan();  // also sets the rates (board_rates)
  } else {
    board_rates();
  }
  if (job_kind_ == JOB_MODE) {
    board_job_done(true, strf("control mode %s active",
                              pro_control_mode_name(board_.mode_active)));
  }
}

bool ProProtocolObject::stationary(std::string &why) const {
  const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now().time_since_epoch());
  const bool command_live =
      (now_ms - robotstatus_.cmd_ts).count() <= CONTROL_LOOP_TIMEOUT_MS_;
  if (command_live && (robotstatus_.cmd_linear_vel != 0.0 ||
                       robotstatus_.cmd_angular_vel != 0.0 || flipper_cmd_ != 0.0)) {
    why = "a velocity or flipper command is active";
    return false;
  }
  const int l = static_cast<int>(motors_speeds_[LEFT_MOTOR]);
  const int r = static_cast<int>(motors_speeds_[RIGHT_MOTOR]);
  const int f = static_cast<int>(motors_speeds_[FLIPPER_MOTOR]);
  if (l != MOTOR_NEUTRAL_ || r != MOTOR_NEUTRAL_ || f != MOTOR_NEUTRAL_) {
    why = strf("the motor bytes are not neutral (L %d, R %d, F %d)", l, r, f);
    return false;
  }
  if (std::abs(robotstatus_.motor1_rpm) > STATIONARY_RPM_REG_ ||
      std::abs(robotstatus_.motor2_rpm) > STATIONARY_RPM_REG_) {
    why = strf("the tracks are moving (regs 2/4 = %.0f/%.0f)",
               robotstatus_.motor1_rpm, robotstatus_.motor2_rpm);
    return false;
  }
  return true;
}

ProFwResult ProProtocolObject::run_job(std::unique_lock<std::mutex> &lock,
                                       int kind, int id, long value,
                                       ProControlMode mode) {
  ProFwResult r;
  if (board_.phase != ProBoardInfo::PHASE_READY) {
    r.message = std::string("board not ready (") +
                ProBoardInfo::phase_name(board_.phase) + "): " + board_.reason;
    return r;
  }
  if (job_kind_ != JOB_NONE) {
    r.message = "another firmware operation is running";
    return r;
  }
  std::string why;
  if (!stationary(why)) {
    r.message = why + "; this only runs while the robot is stopped";
    return r;
  }
  job_kind_ = static_cast<JobKind>(kind);
  const unsigned long serial = ++job_serial_;
  switch (job_kind_) {
    case JOB_WRITE: {
      board_set_phase(ProBoardInfo::PHASE_JOB,
                      "writing " + pro_fw_param_ros_name(id));
      const uint16_t v = static_cast<uint16_t>(value);
      run_ops(write_ops(id, v, 1, [this, id, v](bool ok, std::string msg) {
        if (ok && id == PRO_FW_FLIPPER_OFFSET_ID) board_.flipper_offset_target = v;
        if (ok && id < PRO_FW_PARAM_COUNT) {
          board_.target[id] = v;
          board_.target_source[id] = ProBoardInfo::TARGET_LIVE;
        }
        board_set_phase(ProBoardInfo::PHASE_READY, "");
        board_job_done(ok, msg);
      }));
      break;
    }
    case JOB_SAVE: {
      board_set_phase(ProBoardInfo::PHASE_JOB, "saving the parameter table to flash");
      auto before = std::make_shared<long>(-1);
      const auto deadline = std::chrono::steady_clock::now() +
                            std::chrono::milliseconds(SAVE_TIMEOUT_MS_);
      auto poll = std::make_shared<std::function<void()>>();
      std::weak_ptr<std::function<void()>> weak = poll;
      *poll = [this, before, deadline, weak] {
        std::vector<BoardOp> ops;
        op_wait(ops, 50);
        op_read(ops, FW_SAVE_STATUS, nullptr);
        op_call(ops, [this, before, deadline, weak] {
          const long s = board_.save_status;
          if (s >= 0 && *before >= 0 && (s >> 8) != (*before >> 8)) {
            std::vector<BoardOp> tail;
            op_read(tail, FW_PARAM_STATUS, nullptr);
            op_call(tail, [this, s] {
              const long st = board_.param_status;
              const bool ok = (s & 0xFF) == 1 && st >= 0 &&
                              !(st & ProBoardInfo::PS_DIRTY);
              if (ok) board_.saves++;
              board_set_phase(ProBoardInfo::PHASE_READY, "");
              board_job_done(
                  ok, ok ? strf("saved to flash (save count %ld, param status 0x%04lx)",
                                s >> 8, st)
                         : strf("save failed: reg 138 result %ld (1 = OK, 2 write "
                                "error, 3 verify error), param status 0x%04lx (%s)",
                                s & 0xFF, st,
                                ProBoardInfo::param_status_names(st).c_str()));
            });
            run_ops(tail);
            return;
          }
          if (std::chrono::steady_clock::now() >= deadline) {
            board_set_phase(ProBoardInfo::PHASE_READY, "");
            board_job_done(false, strf("save not confirmed: the reg 138 save count "
                                       "stayed %ld for %d ms", *before >> 8,
                                       SAVE_TIMEOUT_MS_));
            return;
          }
          if (auto again = weak.lock()) (*again)();
        });
        run_ops(ops);
      };
      std::vector<BoardOp> ops;
      op_read(ops, FW_SAVE_STATUS, [before](uint16_t v) { *before = v; });
      op_send(ops, CMD_PARAM_SAVE_, PARAM_SAVE_KEY_, ARMED_FRAMES_);
      op_call(ops, [poll] { (*poll)(); });
      run_ops(ops);
      break;
    }
    case JOB_DEFAULTS: {
      board_set_phase(ProBoardInfo::PHASE_JOB, "loading the firmware defaults into RAM");
      std::vector<BoardOp> ops;
      op_send(ops, CMD_PARAM_DEFAULTS_, PARAM_DEFAULTS_KEY_, ARMED_FRAMES_);
      op_wait(ops, 60);
      for (int i = 0; i < board_.param_count; i++) {
        op_read(ops, static_cast<uint8_t>(FW_PARAM_BASE + 2 * i), nullptr);
      }
      op_read(ops, FW_PARAM_STATUS, nullptr);
      op_call(ops, [this] {
        std::string differs;
        for (int i = 0; i < board_.param_count; i++) {
          const long v = board_.value[i];
          if (v != board_.def[i]) {
            differs += strf("%s%s = %ld (default %ld)", differs.empty() ? "" : ", ",
                            board_spec(i).name, v, board_.def[i]);
          }
          // the board's RAM is the new configuration until changed again;
          // a protection id stays the board's own unless the driver may write it
          if (v >= 0 && v != REG_UNSUPPORTED_ && protection_write_permitted_locked(i)) {
            board_.target[i] = v;
            board_.target_source[i] = ProBoardInfo::TARGET_LIVE;
          }
        }
        board_set_phase(ProBoardInfo::PHASE_READY, "");
        board_job_done(differs.empty(),
                       differs.empty()
                           ? "firmware defaults loaded into RAM (not saved)"
                           : "factory reset not confirmed: " + differs);
      });
      run_ops(ops);
      break;
    }
    case JOB_MODE:
      board_.mode_requested = mode;
      board_.mode_active = mode;
      apply_pid_mode();
      board_mode();
      break;
    default:
      break;
  }
  const bool done = job_cv_.wait_until(
      lock, std::chrono::steady_clock::now() + std::chrono::milliseconds(JOB_TIMEOUT_MS_),
      [this, serial] { return job_done_serial_ >= serial; });
  if (!done) {
    r.message = "timed out waiting for the board";
    return r;
  }
  return job_result_;
}

ProBoardInfo ProProtocolObject::board_info() {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  ProBoardInfo info = board_;
  const auto now = std::chrono::steady_clock::now();
  const bool link = link_up(now);
  if (info.applicable && info.ready && !link) {
    // re-checked from the start once the link is back
    info.ready = false;
    info.reason = "link down; the board is checked again when it answers";
  }
  long age = 0;
  for (size_t i = 0; i < telemetry_have_.size(); i++) {
    if (!telemetry_have_[i]) {
      age = -1;
      break;
    }
    age = std::max<long>(age, std::chrono::duration_cast<std::chrono::milliseconds>(
                                  now - telemetry_seen_[i]).count());
  }
  info.telemetry_age_ms = age;
  // 20007: without reg 245 the speeds' scale is not known
  info.telemetry_valid =
      link && age >= 0 && age <= telemetry_stale_ms() && board_.speed_shift >= 0;
  info.link_up = link;
  info.soc_age_ms[0] = register_age_ms(REG_ROBOT_REL_SOC_A, now);
  info.soc_age_ms[1] = register_age_ms(REG_ROBOT_REL_SOC_B, now);
  if (board_.oc_since >= 0 && board_.oc_since < 0x7FFF) {
    info.oc_since_s = board_.oc_since / 10.0 +
                      std::chrono::duration<double>(now - oc_since_t_).count();
  }
  const long sp_scale = board_.value[11];
  info.cl_matched = closed_loop_matched_;
  info.cl_bytes_per_mps = (closed_loop_matched_ && sp_scale >= 100 && sp_scale <= 5000)
                              ? PRO_SP_SCALE_PER_BYTES_PER_MPS / static_cast<double>(sp_scale)
                              : BYTES_PER_MPS;
  return info;
}

void ProProtocolObject::set_setpoint_dither(bool on) {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  setpoint_dither_ = on;
  dither_carry_ = {};
  dither_sign_ = {};
}

void ProProtocolObject::set_closed_loop_matched(bool on) {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  closed_loop_matched_ = on;
}

static ProFwResult fw_fail(const std::string &message) {
  ProFwResult r;
  r.ok = false;
  r.message = message;
  return r;
}

void ProProtocolObject::set_fw_param_targets(
    const std::array<long, PRO_FW_PARAM_COUNT> &targets) {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  fw_base_targets_ = targets;
  board_.target = targets;
  board_.target_source.fill(ProBoardInfo::TARGET_BASE);
  targets_layout_ = -1;
  if (board_.param_count > 0) board_apply_configured_targets();
}

void ProProtocolObject::set_fw_param_layout_targets(
    long layout, const std::array<long, PRO_FW_PARAM_COUNT> &targets) {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  fw_layout_targets_[layout] = targets;
  targets_layout_ = -1;
  if (board_.param_count > 0) board_apply_configured_targets();
}

ProFwResult ProProtocolObject::set_fw_profile(ProFwProfile profile) {
  std::vector<std::pair<int, long>> writes;
  std::string what = pro_fw_profile_name(profile);
  {
    std::lock_guard<std::mutex> lock(robotstatus_mutex_);
    const bool known = board_.applicable && board_.param_count > 0;
    if (profile == PRO_FW_PROFILE_20007 && known && !pro_fw_layout_has_cl(board_.layout)) {
      return fw_fail(strf("fw_profile 20007 runs the 20007 controller on a FW 20008-cl or "
                          "20009 board (layout 0x%04x / 0x%04x); this board has layout "
                          "0x%04lx (%s), which always gets its configured values",
                          PRO_FW_PARAM_LAYOUT_012E, PRO_FW_PARAM_LAYOUT_0130,
                          board_.layout & 0xFFFF, pro_fw_layout_firmware(board_.layout)));
    }
    if (!known || !pro_fw_layout_has_cl(board_.layout) ||
        board_.phase != ProBoardInfo::PHASE_READY) {
      // recorded; the board gets it the next time its targets are worked out
      fw_profile_ = profile;
      targets_layout_ = -1;
      if (board_.param_count > 0 && pro_fw_layout_has_cl(board_.layout)) {
        board_apply_configured_targets();
      }
      ProFwResult r;
      r.ok = true;
      r.message = strf("fw_profile %s recorded; %s", what.c_str(),
                       known ? "applied when the board is ready"
                             : "used when a FW 20008-cl or 20009 board is ready");
      return r;
    }
    std::string why;
    if (!stationary(why)) return fw_fail(why + "; fw_profile only changes while stopped");
    const auto t = fw_param_configured_targets_locked(board_.layout, profile, nullptr);
    // every value first: nothing is written if one is outside the board's bounds
    for (int id = 0; id < board_.param_count; id++) {
      if (t[id] < 0 || t[id] == board_.value[id]) continue;
      if (t[id] < board_.min[id] || t[id] > board_.max[id]) {
        return fw_fail(strf("fw_profile %s not applied: %s = %ld is outside the board's "
                            "[%ld, %ld]; nothing written", what.c_str(),
                            pro_fw_param_ros_name(id).c_str(), t[id], board_.min[id],
                            board_.max[id]));
      }
      writes.emplace_back(id, t[id]);
    }
  }
  std::string done;
  for (const auto &w : writes) {
    const ProFwResult r = fw_param_set(w.first, w.second);
    if (!r.ok) {
      return fw_fail(strf("fw_profile %s not fully applied: %s (written before it: %s)",
                          what.c_str(), r.message.c_str(),
                          done.empty() ? "none" : done.c_str()));
    }
    done += strf("%s%s %ld", done.empty() ? "" : ", ", pro_fw_param_ros_name(w.first).c_str(),
                 w.second);
  }
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  fw_profile_ = profile;
  board_apply_configured_targets();
  ProFwResult r;
  r.ok = true;
  r.message = strf("fw_profile %s: %s", what.c_str(),
                   done.empty() ? "the board already has every value"
                                : (done + " written and read back").c_str());
  return r;
}

ProFwResult ProProtocolObject::fw_param_set(int id, long value) {
  std::unique_lock<std::mutex> lock(robotstatus_mutex_);
  const bool flipper = id == PRO_FW_FLIPPER_OFFSET_ID;
  if (!flipper && (id < 0 || id >= PRO_FW_PARAM_COUNT)) {
    return fw_fail("unknown firmware parameter");
  }
  if (!board_.applicable || !(board_.caps2 > 0) ||
      !(board_.caps2 & ProBoardInfo::CAP2_PARAM_TABLE)) {
    return fw_fail("this firmware has no parameter table (needs FW 20004 or later)");
  }
  if (flipper && !(board_.caps2 & ProBoardInfo::CAP2_FLIPPER_OFFSET)) {
    return fw_fail("this firmware has no flipper offset parameter (needs reg 100 bit 8, FW 20006)");
  }
  if (!board_.layout_error.empty()) return fw_fail(board_.layout_error);
  const std::string name = pro_fw_param_ros_name(id);
  if (!flipper && board_.param_count > 0 && id >= board_.param_count) {
    const long need = pro_fw_param_first_layout(id);
    return fw_fail(strf("%s needs parameter layout 0x%04lx (%s); this board has "
                        "0x%04lx with ids 0..%d", name.c_str(), need,
                        pro_fw_layout_firmware(need), board_.layout & 0xFFFF,
                        board_.param_count - 1));
  }
  const long lo = flipper ? 0 : board_.min[id];
  const long hi = flipper ? 359 : board_.max[id];
  if (value < lo || value > hi) {
    return fw_fail(strf("%s = %ld is outside [%ld, %ld] (%s)%s", name.c_str(), value, lo, hi,
                        flipper ? "degrees"
                        : board_.bounds_from_board ? "board bounds, regs 142/144"
                                                   : "firmware table",
                        flipper ? "" : layout_hint(id, value).c_str()));
  }
  if (!flipper && !protection_write_permitted_locked(id)) {
    return fw_fail(name + " is a protection limit: written only with "
                          "allow_firmware_protection_params: true");
  }
  const long current = flipper ? board_.flipper_offset : board_.value[id];
  if (board_.phase == ProBoardInfo::PHASE_READY && current == value) {
    if (flipper) {
      board_.flipper_offset_target = value;
    } else if (board_.target[id] != value) {
      board_.target[id] = value;
      board_.target_source[id] = ProBoardInfo::TARGET_LIVE;
    }
    ProFwResult r;
    r.ok = true;
    r.message = strf("%s is already %ld on the board", name.c_str(), value);
    return r;
  }
  return run_job(lock, JOB_WRITE, id, value, board_.mode_active);
}

void ProProtocolObject::set_flipper_offset_target(long degrees) {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  board_.flipper_offset_target = degrees;
}

void ProProtocolObject::set_allow_firmware_param_save(bool allow) {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  allow_param_save_ = allow;
}

void ProProtocolObject::set_allow_firmware_protection_params(bool allow) {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  allow_protection_params_ = allow;
}

bool ProProtocolObject::protection_write_permitted_locked(int id) const {
  if (id < 0 || id >= board_.param_count || !board_spec(id).protection) return true;
  if (allow_protection_params_) return true;
  const auto cfg = fw_param_configured_targets_locked(board_.layout, fw_profile_, nullptr);
  return cfg[id] >= 0;
}

ProFwResult ProProtocolObject::fw_save() {
  std::unique_lock<std::mutex> lock(robotstatus_mutex_);
  if (!allow_param_save_) {
    return fw_fail("refused: allow_firmware_param_save is false, so the board's "
                   "flash is not written");
  }
  if (!board_.applicable || !(board_.caps2 > 0) ||
      !(board_.caps2 & ProBoardInfo::CAP2_PARAM_SAVE)) {
    return fw_fail("this firmware cannot save parameters (needs reg 100 bit 3)");
  }
  if (!board_.layout_error.empty()) return fw_fail(board_.layout_error);
  return run_job(lock, JOB_SAVE, 0, 0, board_.mode_active);
}

ProFwResult ProProtocolObject::fw_factory_reset() {
  std::unique_lock<std::mutex> lock(robotstatus_mutex_);
  if (!board_.applicable || !(board_.caps2 > 0) ||
      !(board_.caps2 & ProBoardInfo::CAP2_PARAM_TABLE)) {
    return fw_fail("this firmware has no parameter table (needs FW 20004 or later)");
  }
  if (!board_.layout_error.empty()) return fw_fail(board_.layout_error);
  /* the firmware loads its defaults into RAM for every id, the protection
   * limits too: a stricter saved watchdog, battery trip, current limit or
   * low-voltage warning would be relaxed until the next reboot */
  if (!allow_protection_params_) {
    return fw_fail("refused: a factory reset also loads the firmware's default protection "
                   "limits (watchdog, battery trip, current limits) until the next reboot; "
                   "needs allow_firmware_protection_params: true");
  }
  return run_job(lock, JOB_DEFAULTS, 0, 0, board_.mode_active);
}

ProControlMode pro_auto_control_mode(long layout, long caps2, std::string &why) {
  const long cl_bits = ProBoardInfo::CAP2_CLOSED_LOOP_V2 | ProBoardInfo::CAP2_LOOP_TELEMETRY;
  if (layout == PRO_FW_PARAM_LAYOUT_0130) {
    if (caps2 > 0 && !(caps2 & 0x8000) && (caps2 & cl_bits) == cl_bits) {
      why = "auto: FW 20009 (layout 0x0130): firmware_closed_loop";
      return PRO_FIRMWARE_CLOSED_LOOP;
    }
    why = strf("auto: FW 20009 (layout 0x0130) but reg 100 = 0x%04lx lacks the closed-loop "
               "bits 1 and 2: open_loop", caps2 & 0xFFFF);
    return PRO_OPEN_LOOP;
  }
  if (layout < 0 || layout == 0x8000) {
    why = "auto: open_loop until the board's parameter layout (reg 102) is read; "
          "firmware without one stays open_loop";
  } else {
    why = strf("auto: %s (layout 0x%04lx): open_loop; firmware_closed_loop is the "
               "default on FW 20009 only", pro_fw_layout_firmware(layout), layout & 0xFFFF);
  }
  return PRO_OPEN_LOOP;
}

void ProProtocolObject::board_resolve_auto_mode() {
  if (!auto_mode_) return;
  std::string why;
  const ProControlMode mode = pro_auto_control_mode(board_.layout, board_.caps2, why);
  board_.mode_source = why;
  if (mode == board_.mode_requested) return;
  // the board gate is closed (motors neutral) while the layout is read; the
  // mode step that follows (board_mode) enters or leaves the closed loop
  board_.mode_requested = mode;
  board_.mode_active = mode;
  board_.mode_error.clear();
  apply_pid_mode();
}

bool ProProtocolObject::control_mode_auto() {
  std::lock_guard<std::mutex> lock(robotstatus_mutex_);
  return auto_mode_;
}

ProFwResult ProProtocolObject::set_control_mode_auto() {
  std::unique_lock<std::mutex> lock(robotstatus_mutex_);
  // reg 102 of this board once read (board_identified resets it to -1);
  // before that open loop, and the layout read during the boot resolves it
  std::string why;
  const ProControlMode mode =
      pro_auto_control_mode(board_.applicable ? board_.layout : -1, board_.caps2, why);
  return set_control_mode_locked(lock, mode, true, why);
}

ProFwResult ProProtocolObject::set_control_mode(ProControlMode mode) {
  std::unique_lock<std::mutex> lock(robotstatus_mutex_);
  return set_control_mode_locked(
      lock, mode, false, strf("control_mode %s (configured)", pro_control_mode_name(mode)));
}

ProFwResult ProProtocolObject::set_control_mode_locked(std::unique_lock<std::mutex> &lock,
                                                       ProControlMode mode, bool automatic,
                                                       const std::string &why) {
  const bool fw_cl = mode == PRO_FIRMWARE_CLOSED_LOOP;
  const bool resolved = fw_.state == ProFirmwareInfo::RESOLVED;
  if (fw_cl && resolved && !board_.applicable) {
    return fw_fail("firmware_closed_loop needs FW 20004 or later (reg 84 bit 14)");
  }
  const long cl_bits =
      ProBoardInfo::CAP2_CLOSED_LOOP_V2 | ProBoardInfo::CAP2_LOOP_TELEMETRY;
  if (fw_cl && board_.applicable && board_.caps2 > 0 &&
      board_.caps2 != REG_UNSUPPORTED_ && (board_.caps2 & cl_bits) != cl_bits) {
    return fw_fail(strf("firmware_closed_loop needs reg 100 bits 1 and 2 "
                        "(board: 0x%04lx)", board_.caps2));
  }
  if (fw_cl && board_.applicable && !board_.layout_error.empty()) {
    return fw_fail("firmware_closed_loop refused: " + board_.layout_error);
  }
  // A/B runs switch modes at run time; only ever from standstill
  std::string moving;
  if (resolved && mode != board_.mode_active && !stationary(moving)) {
    return fw_fail(moving + "; the control mode changes only while the robot is stopped");
  }
  auto_mode_ = automatic;
  board_.mode_source = why;
  const bool cl_change = fw_cl != board_closed_loop_wanted();
  if (!board_.applicable || board_.phase != ProBoardInfo::PHASE_READY || !cl_change) {
    board_.mode_requested = mode;
    board_.mode_active = mode;
    board_.mode_error.clear();
    apply_pid_mode();
    // a mode step already under way restarts with the new target
    if (board_.applicable && board_.phase == ProBoardInfo::PHASE_MODE) board_mode();
    ProFwResult r;
    r.ok = true;
    r.message = (board_.applicable && cl_change)
                    ? strf("%s recorded; applied once the board is ready",
                           pro_control_mode_name(mode))
                    : strf("control mode %s", pro_control_mode_name(mode));
    return r;
  }
  return run_job(lock, JOB_MODE, 0, 0, mode);
}

void ProProtocolObject::leave_closed_loop_on_exit() {
  bool leave = false;
  {
    std::lock_guard<std::mutex> lock(robotstatus_mutex_);
    leave = board_.applicable &&
            (board_.closed_loop_confirmed || board_.drive_mode == 1 ||
             board_.drive_mode == 2 || board_closed_loop_wanted());
    leave = leave && board_.caps2 > 0 &&
            (board_.caps2 & ProBoardInfo::CAP2_CLOSED_LOOP_V2);
  }
  if (!leave) return;
  // the next host (or this one, restarted) finds the board in open loop
  for (int i = 0; i < ARMED_FRAMES_; i++) {
    comm_base_->write_to_device(pack_command(MOTOR_NEUTRAL_, MOTOR_NEUTRAL_,
                                             MOTOR_NEUTRAL_, CMD_CLOSED_LOOP_, 0));
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  for (int i = 0; i < 30; i++) {
    comm_base_->write_to_device(
        pack_frame(MOTOR_NEUTRAL_, MOTOR_NEUTRAL_, MOTOR_NEUTRAL_, FW_DRIVE_MODE));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    std::lock_guard<std::mutex> lock(robotstatus_mutex_);
    if (board_.drive_mode == 0) {
      board_.closed_loop_confirmed = false;
      break;
    }
  }
}

std::vector<std::string> ProPollRates::validate() {
  const ProPollRates defaults;
  std::vector<std::string> replaced;
  auto check = [&](double &value, double def, double lo, double hi,
                   const char *name) {
    if (std::isfinite(value) && value >= lo && value <= hi) return;
    char line[160];
    std::snprintf(line, sizeof(line), "%s %g is outside [%g, %g], using %g",
                  name, value, lo, hi, def);
    replaced.push_back(line);
    value = def;
  };
  check(frame_hz, defaults.frame_hz, MIN_FRAME_HZ, MAX_FRAME_HZ,
        "pro_poll_rate_hz");
  check(rpm_hz, defaults.rpm_hz, 1.0, 100.0, "pro_poll_rpm_hz");
  check(flipper_hz, defaults.flipper_hz, 0.2, 50.0, "pro_poll_flipper_hz");
  check(current_hz, defaults.current_hz, 0.1, 50.0, "pro_poll_current_hz");
  check(slow_hz, defaults.slow_hz, 0.05, 10.0, "pro_poll_slow_hz");
  check(telemetry_min_share, defaults.telemetry_min_share, 0.1, 0.9,
        "pro_poll_telemetry_min_share");
  return replaced;
}

ProPollScheduler::Group ProPollScheduler::group_of(uint8_t reg) {
  switch (reg) {
    case 2:
    case 4:
      return GROUP_RPM;
    case 6:
    case 8:
    case 46:
      return GROUP_FLIPPER;
    case 10:
    case 12:
      return GROUP_CURRENT;
    case 104:
    case 110:
    case 132:
    case 154:
    case 243:  // 20007 battery-trip back-off state
      return GROUP_MONITOR;
    default:
      return reg >= 100 ? GROUP_TELEMETRY : GROUP_SLOW;
  }
}

const char *ProPollScheduler::group_name(Group group) {
  switch (group) {
    case GROUP_RPM:
      return "rpm";
    case GROUP_FLIPPER:
      return "flipper";
    case GROUP_CURRENT:
      return "current";
    case GROUP_MONITOR:
      return "monitor";
    case GROUP_TELEMETRY:
      return "telemetry";
    default:
      return "slow";
  }
}

void ProPollScheduler::set_rates(const ProPollRates &rates) {
  rates_ = rates;
  rebalance();
}

void ProPollScheduler::set_registers(const std::vector<uint8_t> &regs,
                                     double now_s) {
  entries_.clear();
  for (uint8_t reg : regs) {
    const bool listed =
        std::any_of(entries_.begin(), entries_.end(),
                    [reg](const Entry &e) { return e.reg == reg; });
    if (!listed) entries_.push_back({reg, group_of(reg), 0.0, 0.0, 0.0});
  }
  // read everything once now, so no value waits a full slow period after
  // the firmware is identified; RPM is the rotation's first pick anyway
  first_pass_.clear();
  first_pass_turn_ = false;
  for (auto it = entries_.rbegin(); it != entries_.rend(); ++it) {
    if (it->group != GROUP_RPM) first_pass_.push_back(it->reg);
  }
  last_build_s_ = now_s;
  rebalance();
}

void ProPollScheduler::remove_register(uint8_t reg) {
  if (group_of(reg) == GROUP_RPM) return;
  first_pass_.erase(std::remove(first_pass_.begin(), first_pass_.end(), reg),
                    first_pass_.end());
  const size_t before = entries_.size();
  entries_.erase(std::remove_if(entries_.begin(), entries_.end(),
                                [reg](const Entry &e) { return e.reg == reg; }),
                 entries_.end());
  if (entries_.size() != before) rebalance();
}

void ProPollScheduler::set_register_rate(uint8_t reg, double hz) {
  for (auto &r : register_hz_) {
    if (r.first != reg) continue;
    if (r.second == hz) return;
    r.second = hz;
    rebalance();
    return;
  }
  register_hz_.push_back({reg, hz});
  rebalance();
}

void ProPollScheduler::read_soon(uint8_t reg) {
  if (std::find(first_pass_.begin(), first_pass_.end(), reg) != first_pass_.end()) return;
  // served from the back: the front keeps successive calls in call order
  first_pass_.insert(first_pass_.begin(), reg);
}

void ProPollScheduler::rebalance() {
  const double group_hz[GROUP_COUNT] = {rates_.rpm_hz, rates_.flipper_hz,
                                        rates_.current_hz, rates_.slow_hz,
                                        rates_.slow_hz, rates_.slow_hz};
  double requested = 0.0;  // everything but telemetry
  double telemetry = 0.0;
  size_t rpm_entries = 0;
  for (auto &e : entries_) {
    e.requested_hz = group_hz[e.group];
    if (e.group == GROUP_MONITOR || e.group == GROUP_TELEMETRY) {
      for (const auto &r : register_hz_) {
        if (r.first == e.reg) e.requested_hz = r.second;
      }
    }
    e.credit = 0.0;
    if (e.group == GROUP_TELEMETRY) {
      telemetry += e.requested_hz;
    } else {
      requested += e.requested_hz;
    }
    if (e.group == GROUP_RPM) rpm_entries++;
  }
  if (entries_.empty()) return;
  // telemetry takes what the others leave, but at least its minimum share
  double telemetry_budget = 0.0;
  if (telemetry > 0.0) {
    telemetry_budget = std::min(
        telemetry, std::max(rates_.frame_hz - requested,
                            rates_.telemetry_min_share * rates_.frame_hz));
  }
  const double budget = rates_.frame_hz - telemetry_budget;
  // over budget: every other register slows down by the same factor. Under
  // budget: every frame still has to request something, so the spare frames
  // go to the RPM registers.
  double scale = 1.0;
  if (requested > 0.0 && (requested > budget || rpm_entries == 0)) {
    scale = budget / requested;
  }
  const double spare = budget - requested * scale;
  const double telemetry_scale = telemetry > 0.0 ? telemetry_budget / telemetry : 0.0;
  for (auto &e : entries_) {
    if (e.group == GROUP_TELEMETRY) {
      e.rate_hz = e.requested_hz * telemetry_scale;
      continue;
    }
    e.rate_hz = e.requested_hz * scale;
    if (e.group == GROUP_RPM && spare > 0.0) {
      e.rate_hz += spare / rpm_entries;
    }
  }
}

int ProPollScheduler::next(double now_s) {
  if (build_recheck_s > 0 && now_s - last_build_s_ >= build_recheck_s) {
    last_build_s_ = now_s;
    return BUILD_REG;
  }
  // never an empty frame: the motor bytes ride on every request
  if (entries_.empty()) return 2;
  first_pass_turn_ = !first_pass_turn_ && !first_pass_.empty();
  if (first_pass_turn_) {
    const uint8_t reg = first_pass_.back();
    first_pass_.pop_back();
    return reg;
  }
  // smooth weighted round robin: everyone earns its rate, the richest is
  // served and pays the total; ties go to the earlier (RPM first) entry
  double total = 0.0;
  size_t best = 0;
  for (size_t i = 0; i < entries_.size(); i++) {
    entries_[i].credit += entries_[i].rate_hz;
    total += entries_[i].rate_hz;
    if (entries_[i].credit > entries_[best].credit) best = i;
  }
  entries_[best].credit -= total;
  return entries_[best].reg;
}

double ProPollScheduler::rate_of(uint8_t reg) const {
  for (const auto &e : entries_) {
    if (e.reg == reg) return e.rate_hz;
  }
  return 0.0;
}

double ProPollScheduler::requested_total() const {
  double total = 0.0;
  for (const auto &e : entries_) total += e.requested_hz;
  return total;
}

std::string ProPollScheduler::summary() const {
  char buf[160];
  std::snprintf(buf, sizeof(buf), "%.0f frames/s", rates_.frame_hz);
  std::string out = buf;
  const double requested = requested_total();
  if (requested > rates_.frame_hz) {
    std::snprintf(buf, sizeof(buf), " (targets add up to %.1f/s, scaled x%.3f)",
                  requested, rates_.frame_hz / requested);
    out += buf;
  }
  for (int g = 0; g < GROUP_COUNT; g++) {
    // registers of a group listed together while they share a rate
    std::string regs;
    double hz = -1.0;
    double target = 0.0;
    auto flush = [&]() {
      if (regs.empty()) return;
      std::snprintf(buf, sizeof(buf), "; %s %s %.2f Hz each (target %.2f)",
                    group_name(static_cast<Group>(g)), regs.c_str(), hz, target);
      out += buf;
      regs.clear();
    };
    for (const auto &e : entries_) {
      if (e.group != g) continue;
      if (!regs.empty() && (e.requested_hz != target || e.rate_hz != hz)) flush();
      if (!regs.empty()) regs += ",";
      regs += std::to_string(e.reg);
      hz = e.rate_hz;
      target = e.requested_hz;
    }
    flush();
  }
  if (build_recheck_s > 0) {
    std::snprintf(buf, sizeof(buf), "; BuildNO 40 every %.0f s",
                  build_recheck_s);
    out += buf;
  }
  return out;
}

}  // namespace RoverRobotics
