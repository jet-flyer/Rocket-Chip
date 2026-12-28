// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// AO_RCOS — CLI / Terminal Active Object
//
// 20Hz tick: USB keys, station pad (not a menu), output mode, cal UI.
// Console dispatch is rc_os_update + cli_engine. Pad keys stay here.
// Calibration and non-blocking input UI live in cli/cal_ui_wizard.
// Target-only TU (not in host CMake). No ROCKETCHIP_HOST_TEST split
// (WN-290: those ifdefs were stubs for a host compile that never linked
// this file; host does not exercise AO_RCOS).
//============================================================================

#include "ao_rcos.h"
#include "ao_telemetry.h"
#include "ao_radio.h"
#include "rocketchip/ao_signals.h"
#include "rocketchip/board.h"
#include "rocketchip/job.h"
#include "rocketchip/rc_log.h"
#include "rocketchip/version.h"
#include "starcom_adapt/sc_air.h"
#include "cli/cal_ui_wizard.h"
#include "cli/rc_os_dashboard.h"
#include "cli/rc_os.h"
#include "safety/inject_arm_gate.h"  // R-25-exec step 11: magic-observed -> kMenu
#if defined(ROCKETCHIP_FLASH_STALL_SCRATCH)
#include "logging/flash_scratch.h"  // FSK item 2 test build: scratch loop
#endif

#include "pico/time.h"
#include "pico/stdio_usb.h"

// ============================================================================
// Internal tick signal
// ============================================================================

enum : uint16_t {
    SIG_RCOS_TICK = rc::SIG_AO_MAX + 20
};

// ============================================================================
// Output mode state (shared via station_output_mode.h)
// ============================================================================

// Vehicle defaults to kMenu (CLI). Station defaults to kAnsi (dashboard).
// kAnsi causes poll_dashboard_keys() to eat all input — must not be default on vehicle.
static StationOutputMode g_outputMode = job::kRadioModeRx ? StationOutputMode::kAnsi
                                                       : StationOutputMode::kMenu;

StationOutputMode AO_RCOS_get_output_mode() {
    return g_outputMode;
}

void AO_RCOS_set_output_mode(StationOutputMode mode) {
    g_outputMode = mode;
    rc_log_hold_cdc(mode == StationOutputMode::kMavlink ? 1 : 0);
}

void AO_RCOS_cycle_output_mode() {
    StationOutputMode next = StationOutputMode::kAnsi;
    switch (g_outputMode) {
    case StationOutputMode::kAnsi:    next = StationOutputMode::kCsv;     break;
    case StationOutputMode::kCsv:     next = StationOutputMode::kMavlink;  break;
    case StationOutputMode::kMavlink: next = StationOutputMode::kAnsi;     break;
    case StationOutputMode::kMenu:    next = StationOutputMode::kAnsi;     break;
    }
    AO_RCOS_set_output_mode(next);
}

// ============================================================================
// AO State
// ============================================================================

struct RcosAo {
    QActive   super;
    QTimeEvt  tick_timer;     // 20Hz

    // ANSI dashboard state
    uint32_t last_ansi_rx_count;
    uint32_t last_ansi_render_ms;
};

static RcosAo g_rcosAo;
static QEvtPtr g_rcosAoQueue[16];

// Forward declarations
static QState rcos_ao_initial(RcosAo * const me, QEvt const * const e);
static QState rcos_ao_running(RcosAo * const me, QEvt const * const e);

// ============================================================================
// Helpers
// ============================================================================

// Enter CLI menu from dashboard
static void enter_cli_menu() {
    AO_RCOS_set_output_mode(StationOutputMode::kMenu);
    rc::rc_log("\033[2J\033[H");
    rc::rc_log("========================================\n");
    rc::rc_log("  RocketChip %s %s-%s — Station RX\n",
           kVersionString, kBuildConfig, kGitHash);
    rc::rc_log("  Air: %s\n", rc::kAirDialect);
    {
        const StarcomLinkStatus sc = AO_Telemetry_get_starcom_link();
        if (sc.on) {
            const bool copp_sync = sc.peer_plcw && (sc.mac_mode == 3U);
            rc::rc_log("  COP-P: %s  N(R)=%u V(S)=%u%s\n",
                       copp_sync ? "sync" : "waiting peer PLCW",
                       static_cast<unsigned>(sc.nn_r),
                       static_cast<unsigned>(sc.v_s),
                       sc.nav_sdu ? "  nav" : "");
        }
    }
    rc::rc_log("  Board: %s\n", board::kBoardName);
    rc::rc_log("========================================\n");
    rc_os_reset_to_main();
    rc_os_print_help();
}

// MAV_CMD_COMPONENT_ARM_DISARM — id 400. Matches the file-scope constant
// in rc_os.cpp / cli_actions.cpp; duplicated here because we don't
// want to cross-include just for one ID. Keep in sync.
static constexpr uint16_t kMavCmdArmDisarm = 400;

// Poll keys accepted while the dashboard is the active output:
//   'x' / 'X'  -> exit to kMenu
//   'a'        -> start ARM confirm flow (station only)
//   'D' (caps) -> DISARM (station only, single-key, ACK-tracked)
static void poll_dashboard_keys() {
    if (!stdio_usb_connected()) { return; }
    if (rc_os_arm_confirm_active()) { return; }
    int ch;
    while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
        // First MAVLink STX takes USB. Dashboard keys stay off.
        const uint8_t b = static_cast<uint8_t>(ch);
        if constexpr (job::kRadioModeRx) {
            if (AO_Telemetry_feed_cfdp_usb_byte(b)) {
                continue;
            }
        }
        if ((b == 0xFDU) || (b == 0xFEU)) {
            AO_RCOS_set_output_mode(StationOutputMode::kMavlink);
            AO_Telemetry_feed_usb_byte(b);
            while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
                AO_Telemetry_feed_usb_byte(static_cast<uint8_t>(ch));
            }
            return;
        }
        if (ch == 'x' || ch == 'X') { enter_cli_menu(); return; }
        if constexpr (job::kRadioModeRx) {
            if (ch == 'a') {
                rc_os_start_arm_confirm();
                return;
            }
            if (ch == 'D') {
                AO_Telemetry_send_tracked_command(kMavCmdArmDisarm, 0.0F);
                return;
            }
        }
    }
}

// Pad keys only while the ANSI dashboard owns USB. GCS exclusive
// binary — QGC frames contain 'x'/'a'/'D' as payload. Settle sniffs
// STX in rc_os_update so banner/keys do not run on a QGC open.
static void cli_dispatch() {
    if (AO_RCOS_get_output_mode() != StationOutputMode::kAnsi) { return; }
    if (rc_os_usb_settling()) { return; }
    poll_dashboard_keys();
}

// ANSI dashboard render — event-driven on new RX packet or 1Hz idle
static void ansi_render_tick(RcosAo* me) {
    if constexpr (!job::kRadioModeRx) { return; }
    if (AO_RCOS_get_output_mode() != StationOutputMode::kAnsi) { return; }
    if (!stdio_usb_connected()) { return; }
    if (AO_Telemetry_cfdp_relay_active()) { return; }

    const auto* rs = AO_Radio_get_state();
    const auto* rx = AO_Telemetry_get_rx_state();
    uint32_t now = to_ms_since_boot(get_absolute_time());

    bool new_packet = (rs->rx_count != me->last_ansi_rx_count);
    bool timer_expired = (now - me->last_ansi_render_ms >= 1000);
    if (!new_packet && !timer_expired) { return; }

    me->last_ansi_rx_count = rs->rx_count;
    me->last_ansi_render_ms = now;

    ansi_dashboard_render(rx->telem, rs, rx->met_ms, rx->seq, rx->valid, rx);
}

// ============================================================================
// State Handlers
// ============================================================================

static QState rcos_ao_initial(RcosAo * const me, QEvt const * const e) {
    (void)e;

    me->last_ansi_rx_count = 0;
    me->last_ansi_render_ms = 0;

    cal_ui_wizard_init();

    // 20Hz tick (every 5 ticks at 100Hz base)
    QTimeEvt_armX(&me->tick_timer, 5U, 5U);
    return Q_TRAN(&rcos_ao_running);
}

static QState rcos_ao_running(RcosAo * const me, QEvt const * const e) {
    switch (e->sig) {
    case SIG_RCOS_TICK: {
        // USB first: GCS STX takes the port before pad paint/keys.
        rc_os_update();
        cli_dispatch();
        ansi_render_tick(me);

        // Calibration UI state machine
        const bool queue_nonempty = (*(&me->super.eQueue.frontEvt) != nullptr);
        cal_ui_wizard_tick(queue_nonempty);
#if defined(ROCKETCHIP_FLASH_STALL_SCRATCH)
        // Test build only: one scratch flash op per tick (20 Hz).
        rc::flash_scratch_tick();
#endif
        return Q_HANDLED();
    }

    default:
        break;
    }
    return Q_SUPER(&QHsm_top);
}

// ============================================================================
// Public API
// ============================================================================

QActive * const AO_RCOS = &g_rcosAo.super;

void AO_RCOS_start(uint8_t prio) {
    QActive_ctor(&g_rcosAo.super,
                 Q_STATE_CAST(&rcos_ao_initial));

    QTimeEvt_ctorX(&g_rcosAo.tick_timer, &g_rcosAo.super,
                   SIG_RCOS_TICK, 0U);

    QActive_start(&g_rcosAo.super,
                  Q_PRIO(prio, 0U),
                  g_rcosAoQueue,
                  Q_DIM(g_rcosAoQueue),
                  nullptr, 0U,
                  nullptr);

    // R-25-exec step 11 (2026-05-13): if test mode was armed at boot
    // (probe wrote kTestModeMagic), force kMenu output regardless of
    // role. One-shot at start — won't fight operator input later.
    if (rc::test_mode_magic_observed_at_boot()) {
        g_outputMode = StationOutputMode::kMenu;
    }
}

void AO_RCOS_resume_tick() {
    QTimeEvt_armX(&g_rcosAo.tick_timer, 5U, 5U);
}

// ============================================================================
// Calibration UI — Public Trigger Functions (forwarded to cal_ui_wizard)
// ============================================================================

void AO_RCOS_start_cal_gyro()        { cal_ui_start_gyro(); }
void AO_RCOS_start_cal_level()       { cal_ui_start_level(); }
void AO_RCOS_start_cal_baro()        { cal_ui_start_baro(); }
void AO_RCOS_start_cal_6pos()        { cal_ui_start_6pos(); }
void AO_RCOS_start_cal_mag()         { cal_ui_start_mag(); }
void AO_RCOS_start_cal_wizard()      { cal_ui_start_wizard(); }
bool AO_RCOS_cal_active()            { return cal_ui_wizard_active(); }
bool AO_RCOS_ui_owns_keys()          { return cal_ui_wizard_owns_keys(); }
void AO_RCOS_start_erase_flights()   { cal_ui_start_erase_flights(); }
void AO_RCOS_start_flush_log()       { cal_ui_start_flush_log(); }
void AO_RCOS_start_download_flight() { cal_ui_start_download_flight(); }
void AO_RCOS_start_cal_reset()       { cal_ui_start_reset(); }
void AO_RCOS_start_cal_save()        { cal_ui_start_save(); }
