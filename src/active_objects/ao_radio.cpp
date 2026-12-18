// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// AO_Radio — Radio Hardware Active Object
//
// Owns radio hardware (SX1276). Protocol-agnostic: posts SIG_RADIO_RX
// with raw bytes, receives SIG_RADIO_TX with encoded packets.
//
// 100 Hz. Idle ~10 µs. tx_active: one-deep hold, else drop. After TxDone
// or TX timeout, start RX. IRQ register for TX completion, not GPIO DIO0
// [C3-R3]. COP-P owns retry; do not drop a PLTU because a TX window is 0.
//============================================================================

#include "ao_radio.h"
#include "ao_radio_fsk.h"
#include "ao_radio_tx_hold.h"
#include "active_objects/radio_hsm/radio_hsm_run.h"
#include "ao_telemetry.h"         // set_rate / drain_after_tx
#include "ao_rf_manager.h"        // nav period for station LQ / Lost
#include "rocketchip/ao_signals.h"
#include "rocketchip/board.h"
#include "rocketchip/rc_debug.h"
#include "rocketchip/radio_config.h"
#include "rocketchip/rc_log.h"  // R-5 Unit F.5: STAGE_T diagnostics use rc::rc_log
#include "flight_director/mission_profile_data.h"  // kDefaultRocketRadioConfig
#include "rocketchip/job.h"
#include "drivers/spi_bus.h"
#include "ao_notify.h"
#include "station_bar_mode.h"
#include "starcom/ccsds/pltu.h"
#include <span>
#include "diag/radio_rate_counters.h"
#include "diag/link_baseline.h"
#include "logging/flash_gate.h"  // FSK item 2: RX poll-gap tracker
#include "diag/rx_quality_stats.h"  // FSK open item C: CRC-fail RSSI/SNR
#include "telemetry/starcom_log_printer.h"
#if defined(ROCKETCHIP_DEV_MODE)
#include "radio_tx_force.h"
#include "radio_post_tx_lock.h"
#include "diag/fsk_fec_bench.h"
#include "diag/station_dio_bench.h"
#endif
#include <string.h>

#ifndef ROCKETCHIP_HOST_TEST
#include "pico/time.h"
#endif

// ============================================================================
// Internal signal (private to this AO)
// ============================================================================

enum : uint16_t {
    SIG_RADIO_TICK = rc::SIG_AO_MAX + 10,
    SIG_RADIO_CONTROLS = rc::SIG_AO_MAX + 11,
    SIG_RADIO_RETUNE_DONE = rc::SIG_AO_MAX + 12
};

static QEvt const g_controlsEvt = QEVT_INITIALIZER(SIG_RADIO_CONTROLS);
static QEvt const g_configApplyEvt = QEVT_INITIALIZER(rc::SIG_RADIO_CONFIG_APPLY);
static QEvt const g_retuneDoneEvt = QEVT_INITIALIZER(SIG_RADIO_RETUNE_DONE);

// ============================================================================
// TX failure escalation thresholds
// ============================================================================

static constexpr uint8_t kTxFailLogThresh   = 1;   // Log after 1 consecutive timeout
static constexpr uint8_t kTxFailReinitThresh = 3;  // Reinit radio after 3
static constexpr uint8_t kTxFailErrorThresh  = 5;  // Set error flag after 5

// SPI bus status — set by AO_Radio_start(), read by RadioAo_initial()
static bool g_spiOk = false;

// ============================================================================
// AO State
// ============================================================================

struct RadioAo {
    QActive         super;
    QTimeEvt        tick_timer;     // 100Hz (every 1 tick at 100Hz base)
    RadioAoState    state;
    RadioHsmHandle  hsm;
    const rc::RadioTxEvt* cur_tx_evt;
};

static RadioAo g_radioAo;
static QEvtPtr  g_radioAoQueue[32]; // Match other AOs — 100Hz tick needs headroom

// Event-driven runtime radio config request (AO_Radio_request_config).
// Committed in RADIO_HSM_RETUNE entry; deferred across active TX.
static rc::RadioConfig g_requestedConfig = {};
static Sx1276Modem     g_reqModem = Sx1276Modem::kLoRa;
static uint8_t         g_reqFskTxIdx = rc::kFskHailingCatalogIdx;
static uint8_t         g_reqFskRxIdx = rc::kFskHailingCatalogIdx;
static bool            g_hasRequestedConfig = false;

static Sx1276Modem     g_txModem = Sx1276Modem::kLoRa;
static Sx1276Modem     g_stagedRxModem = Sx1276Modem::kLoRa;
static uint8_t         g_stagedFskRxIdx = rc::kFskHailingCatalogIdx;
static bool            g_fskRxWritePending = false;
static rc::RadioFskBridge g_fskBridge;

#if defined(ROCKETCHIP_DEV_MODE)
static uint32_t        g_briefFadeUntilMs = 0U;
#endif

// Set by commit_requested_config(), consumed once by the telemetry encoder.
static bool g_configJustChanged = false;

// Forward declarations
static QState radio_ao_initial(RadioAo * const me, QEvt const * const e);
static QState radio_ao_running(RadioAo * const me, QEvt const * const e);
static void enter_receive(RadioAoState& s);
static void ao_radio_apply_runtime_config(RadioAoState& s);
static void commit_requested_config(RadioAoState& s);
static void handle_rx_poll(RadioAo* me);

// ============================================================================
// Helpers
// ============================================================================

static uint32_t now_ms() {
#ifndef ROCKETCHIP_HOST_TEST
    return to_ms_since_boot(get_absolute_time());
#else
    return 0;
#endif
}

static uint64_t now_us() {
#ifndef ROCKETCHIP_HOST_TEST
    return time_us_64();
#else
    return 0ULL;
#endif
}

// Stage T (IVP-T1) — TX/RX timing diagnostics.
// Off unless built with -DROCKETCHIP_STAGE_T_LOGGING=ON. Never in flight builds.
#if defined(ROCKETCHIP_STAGE_T_LOGGING) && !defined(ROCKETCHIP_HOST_TEST)
static uint32_t stage_t_now_us() { return time_us_32(); }
static void stage_t_log_state(bool old_tx, bool new_tx) {
    if (old_tx == new_tx) { return; }
    rc::rc_log("[STAGE_T] state %s->%s t=%lu\n",
               old_tx ? "TX" : "RX", new_tx ? "TX" : "RX",
               static_cast<unsigned long>(stage_t_now_us()));
}
static void stage_t_log_rx(bool tx_active, int rssi, int snr,
                           bool crc_ok, uint8_t len, uint16_t seq) {
    rc::rc_log("[STAGE_T] rx state=%s rssi=%d snr=%d crc=%s len=%u seq=%u t=%lu\n",
               tx_active ? "TX" : "RX", rssi, snr, crc_ok ? "ok" : "err",
               static_cast<unsigned>(len), static_cast<unsigned>(seq),
               static_cast<unsigned long>(stage_t_now_us()));
}
// T14 pre-Batch-B: TX-start + TxDone instrumentation for ACK-path timing.
// Plan consensus #2: measure RxDone-to-TX-start jitter + ACK drain.
static void stage_t_log_tx_start(uint8_t len) {
    rc::rc_log("[STAGE_T] tx_start len=%u t=%lu\n",
               static_cast<unsigned>(len),
               static_cast<unsigned long>(stage_t_now_us()));
}
static void stage_t_log_tx_done(Sx1276TxPollResult result) {
    const char* r = (result == Sx1276TxPollResult::kDone) ? "done"
                  : (result == Sx1276TxPollResult::kTimeout) ? "timeout"
                  : "busy";
    rc::rc_log("[STAGE_T] tx_poll result=%s t=%lu\n",
               r, static_cast<unsigned long>(stage_t_now_us()));
}
#else
static inline void stage_t_log_state(bool, bool) {}
static inline void stage_t_log_rx(bool, int, int, bool,
                                  uint8_t, uint16_t) {}
static inline void stage_t_log_tx_start(uint8_t) {}
static inline void stage_t_log_tx_done(Sx1276TxPollResult) {}
#endif

static rc::RadioTxHold g_txHold;
// Modem payload length of the TX that is on the air. 0 means none.
static uint8_t g_onairLen = 0;
// Receiver status evidence since the last AO_Radio_take_modem_sample (3.1).
static rc::radio_top::ModemSample g_modemSample = {};

#if defined(ROCKETCHIP_DEV_MODE)
static RadioTxForceLatch g_txForce = {};
// W2b (d): receiver evidence at the first poll after our own TxDone.
static PostTxLockStats g_postTxLock = {};
#endif

// Hail: always-on. Active: 211.0 Table 6-10 send then receive; 211.1 T3-3
// RX off while TX.

// 211.1-B-4 Tables 3-2 & 3-3 gates across every MODE (inactive, connecting_l,
// connecting_t, active), per 211.0-B-6 §6.2.2.1(b) and Table 6-4. Non-Prox-1
// Relay role keeps RX/TX allowed because AO_Telemetry is not started (R-45).
static bool ao_radio_rx_allowed(const RadioAoState& s) {
    constexpr bool kRelay = (job::kRole == job::DeviceRole::kRelay);
    return radio_ao_gate_rx_allowed(s.radio.top, kRelay);
}

// 211.1-B-4 Table 3-2 across every MODE; carrier-only counts as on (C6).
static bool ao_radio_tx_allowed(const RadioAoState& s) {
    constexpr bool kRelay = (job::kRole == job::DeviceRole::kRelay);
    return radio_ao_gate_tx_allowed(s.radio.top, kRelay);
}

static void ao_radio_apply_fsk_runtime_config(RadioAoState& s) {
    const uint8_t dl_idx = job::kRadioModeRx ? s.fsk_rx_idx : s.fsk_tx_idx;
    const uint8_t ci = (dl_idx < rc::kFskCatalogSize)
        ? dl_idx : rc::kFskHailingCatalogIdx;
    const rc::FskCatalogEntry& dl = rc::kFskCatalogTable[ci];
    s.runtime_config.nav_rate_hz = dl.nav_rate_hz;
    s.runtime_config.power_dbm = static_cast<uint8_t>(dl.power_dbm);
    if (dl.nav_rate_hz != 0U) {
        AO_Telemetry_set_rate(dl.nav_rate_hz);
        rc::AO_RfManager_set_nav_period_ms(1000U / dl.nav_rate_hz);
    }
    const uint32_t single_us = rc::fsk_pltu_airtime_us(dl, 255U);
    uint32_t ack_retry_ms = ((single_us * 4U) / 1000U) + 100U;
    if (ack_retry_ms < 200U) { ack_retry_ms = 200U; }
    if (ack_retry_ms > 1000U) { ack_retry_ms = 1000U; }
    AO_Telemetry_set_ack_retry_timeout_ms(ack_retry_ms);
}

static void preserve_core_safety(Sx1276Core& dst, const Sx1276Core& src) {
    dst.tx_power_allow_20 = src.tx_power_allow_20;
    dst.next_tx_allowed_us = src.next_tx_allowed_us;
    dst.tx_hard_timeout_faults = src.tx_hard_timeout_faults;
    dst.duty_cycle_rejects = src.duty_cycle_rejects;
}

static bool ao_radio_switch_hw_to_fsk(RadioAoState& s, uint8_t tx_idx,
                                      uint8_t rx_idx) {
    if (s.active_modem == Sx1276Modem::kLoRa) {
        if (s.radio.core.op_mode == sx1276::mode::kRxContinuous) {
            g_modemSample = rc::radio_top::merge(
                g_modemSample, sx1276_lora_read_modem_sample(&s.radio));
        }
        (void)sx1276_lora_receiver_off(&s.radio);
        preserve_core_safety(s.fsk.core, s.radio.core);
        s.fsk.top = s.radio.top;
    }
    const uint8_t rx_i = (rx_idx < rc::kFskCatalogSize)
        ? rx_idx : rc::kFskHailingCatalogIdx;
    const Sx1276FskConfig cfg =
        rc::ao_radio_fsk_cfg_from_idx(rx_i, s.radio.core.freq_hz);
    if (sx1276_fsk_init(&s.fsk, board::kRadioCsPin, board::kRadioRstPin,
                        board::kRadioIrqPin, cfg) != Sx1276Status::kOk) {
        return false;
    }
    rc::ao_radio_fsk_bridge_init(g_fskBridge, tx_idx, rx_i);
    g_fskBridge.chip_idx = rx_i;
    s.active_modem = Sx1276Modem::kFsk;
    s.fsk_tx_idx = g_fskBridge.tx_idx;
    s.fsk_rx_idx = g_fskBridge.rx_idx;
    s.fsk_stream_locked = false;
    return true;
}

static bool ao_radio_switch_hw_to_lora(RadioAoState& s) {
    if (s.active_modem == Sx1276Modem::kFsk) {
        (void)sx1276_fsk_stop_tx(&s.fsk, true);
        (void)sx1276_fsk_stop_rx(&s.fsk);
        preserve_core_safety(s.radio.core, s.fsk.core);
        s.radio.top = s.fsk.top;
    }
    if (!sx1276_lora_init(&s.radio, board::kRadioCsPin, board::kRadioRstPin,
                          board::kRadioIrqPin)) {
        return false;
    }
    s.active_modem = Sx1276Modem::kLoRa;
    s.fsk_stream_locked = false;
    ao_radio_apply_runtime_config(s);
    return true;
}

static void note_completed_air(const RadioAoState& s) {
    const uint8_t len = g_onairLen;
    g_onairLen = 0;
    if (len == 0U) {
        return;
    }
    const uint32_t us = (s.active_modem == Sx1276Modem::kFsk)
        ? g_fskBridge.tx_last_air_us
        : sx1276::lora_airtime_us(
              s.runtime_config.spreading_factor,
              s.runtime_config.bandwidth_khz,
              len,
              s.runtime_config.coding_rate);
    link_baseline_note_air(us, len);
}

static bool ao_radio_ensure_tx_modem(RadioAoState& s) {
    if (s.active_modem == g_txModem) {
        return true;
    }
    const bool ok = (g_txModem == Sx1276Modem::kFsk)
        ? ao_radio_switch_hw_to_fsk(s, s.fsk_tx_idx, s.fsk_rx_idx)
        : ao_radio_switch_hw_to_lora(s);
    if (ok && (g_stagedRxModem != g_txModem)) {
        g_fskRxWritePending = true;
    }
    return ok;
}

static bool radio_start_tx(RadioAoState& s, const uint8_t* buf, uint8_t len) {
    if (len == 0 || !s.initialized) { return false; }
#if defined(ROCKETCHIP_DEV_MODE)
    if (dio_bench_blocks_tx()) {
        return false;
    }
    if ((g_briefFadeUntilMs != 0U) &&
        (static_cast<int32_t>(now_ms() - g_briefFadeUntilMs) < 0)) {
        return false;
    }
    g_briefFadeUntilMs = 0U;
#endif
    if (!ao_radio_ensure_tx_modem(s)) {
        return false;
    }
    bool started = false;
    if (s.active_modem == Sx1276Modem::kFsk) {
        bool force_to = false;
#if defined(ROCKETCHIP_DEV_MODE)
        force_to = radio_tx_force_on_start(g_txForce, true);
#endif
        started = rc::ao_radio_fsk_start_tx(s.fsk, g_fskBridge, buf, len, force_to);
    } else {
        started = sx1276_lora_send_start(&s.radio, buf, len);
#if defined(ROCKETCHIP_DEV_MODE)
        if (started && radio_tx_force_on_start(g_txForce, true)) {
            s.radio.force_tx_timeout = true;
        }
#endif
    }
    if (!started) {
        return false;
    }
    s.tx_active = true;
    g_onairLen = len;
    stage_t_log_tx_start(len);
    radio_rate_inc_tx_start();
    if constexpr (job::kRadioModeRx) {
        radio_rate_inc_station_tx();
    }
    return true;
}

static bool try_start_held_tx(RadioAoState& s) {
    if (!g_txHold.has_frame() || s.tx_active || !ao_radio_tx_allowed(s)) {
        return false;
    }
    if (radio_start_tx(s, g_txHold.buf, g_txHold.len)) {
        g_txHold.commit_started();
        return true;
    }
    radio_rate_inc_tx_start_fail();
    if (g_txHold.note_start_failed()) {
        radio_rate_inc_tx_busy_drop();
        DBG_PRINT("RADIO: held TX start failed %u times, dropping packet",
                  static_cast<unsigned>(rc::kHeldTxMaxStartFails));
    }
    return false;
}

static bool handle_tx_idle_start(RadioAo* me, const rc::RadioTxEvt* tx_evt) {
    RadioAoState& s = me->state;
    if (!s.initialized || tx_evt->len == 0) {
        return false;
    }
    // Shared FIFO: read RxDone before send_start or station ARM is lost.
    handle_rx_poll(me);
    // R-70 path (ii): preserve FIFO order if a held frame survived a TX timeout.
    if (g_txHold.has_frame()) {
        if (try_start_held_tx(s)) {
            (void)g_txHold.store(tx_evt->buf, tx_evt->len);
            return true;
        }
        if (g_txHold.has_frame()) {
            radio_rate_inc_tx_busy_drop();
            DBG_PRINT("RADIO: TX busy, dropping packet (%u bytes)", tx_evt->len);
            return false;
        }
    }
    if (!radio_start_tx(s, tx_evt->buf, tx_evt->len)) {
        radio_rate_inc_tx_start_fail();
        if (!g_txHold.store(tx_evt->buf, tx_evt->len, 1U)) {
            radio_rate_inc_tx_busy_drop();
        }
        return false;
    }
    return true;
}

static void handle_tx_done(RadioAo* me) {
    RadioAoState& s = me->state;
    if ((s.active_modem == Sx1276Modem::kFsk) && g_fskBridge.last_tx_asm_valid) {
        AO_Telemetry_note_tx_time_tag(g_fskBridge.last_tx_asm_ref_us,
                                      g_fskBridge.last_tx_asm_fsn,
                                      g_fskBridge.last_tx_asm_qos_exp);
        g_fskBridge.last_tx_asm_valid = false;
    }
    note_completed_air(s);
    radio_rate_inc_tx_done();
    s.tx_consec_fail = 0;
    s.tx_count++;
    s.tx_active = false;
#if defined(ROCKETCHIP_DEV_MODE)
    post_tx_lock_note_tx_done(g_postTxLock, now_ms());
#endif
    // Shared FIFO: poll RxDone before yielding to retune or next send.
    handle_rx_poll(me);
    if (g_hasRequestedConfig) {
        return;  // radio_ao_tx transitions to radio_ao_retune before sending more
    }
    if (try_start_held_tx(s)) {
        return;
    }
    if (g_txHold.has_frame() && ao_radio_tx_allowed(s)) {
        return;
    }
    // 211.0 6.5.1 / 211.1 T3-3: TRANSMIT on until E43. Table 6-14 fills on empty.
    (void)AO_Telemetry_drain_after_tx();
}

static void handle_tx_timeout(RadioAoState& s) {
    g_onairLen = 0;
#if defined(ROCKETCHIP_DEV_MODE)
    if (!radio_tx_timeout_counts(g_txForce, s.tx_consec_fail)) {
        rc::rc_log("RADIO: TX timeout fired\n");
        s.tx_active = false;
        if (!g_hasRequestedConfig && !try_start_held_tx(s) &&
            !(g_txHold.has_frame() && ao_radio_tx_allowed(s))) {
            (void)AO_Telemetry_drain_after_tx();  // W3: close the send contact
        }
        return;
    }
#else
    s.tx_consec_fail++;
#endif
    if (s.tx_consec_fail >= kTxFailErrorThresh) {
        DBG_ERROR("RADIO: %u consecutive TX failures — error flag set",
                  static_cast<unsigned>(s.tx_consec_fail));
    } else if (s.tx_consec_fail >= kTxFailReinitThresh) {
        DBG_ERROR("RADIO: %u consecutive TX failures — reinit attempt",
                  static_cast<unsigned>(s.tx_consec_fail));
        if (s.active_modem == Sx1276Modem::kFsk) {
            (void)ao_radio_switch_hw_to_fsk(s, s.fsk_tx_idx, s.fsk_rx_idx);
        } else {
            sx1276_lora_init(&s.radio,
                             s.radio.core.cs_pin, s.radio.core.rst_pin, s.radio.core.irq_pin);
            ao_radio_apply_runtime_config(s);
        }
    } else if (s.tx_consec_fail >= kTxFailLogThresh) {
        DBG_ERROR("RADIO: TX timeout (%u consecutive)",
                  static_cast<unsigned>(s.tx_consec_fail));
    }
    s.tx_active = false;
    if (g_hasRequestedConfig) {
        return;
    }
    if (try_start_held_tx(s) ||
        (g_txHold.has_frame() && ao_radio_tx_allowed(s))) {
        return;
    }
    (void)AO_Telemetry_drain_after_tx();
}

static void handle_tx_poll(RadioAo* me) {
    RadioAoState& s = me->state;
    const Sx1276TxPollResult result = (s.active_modem == Sx1276Modem::kFsk)
        ? rc::ao_radio_fsk_poll_tx(s.fsk, g_fskBridge)
        : sx1276_lora_send_poll(&s.radio);
    if (result != Sx1276TxPollResult::kBusy) {
        stage_t_log_tx_done(result);
    }
    if (result == Sx1276TxPollResult::kDone) {
        handle_tx_done(me);
    } else if (result == Sx1276TxPollResult::kTimeout) {
        handle_tx_timeout(s);
    }
}

// Apply runtime radio config to the SX1276.
// Called from BOTH RadioAo_initial (fresh boot) AND the reinit-recovery branch
// in handle_tx_poll() — without this, sx1276_lora_init() during TX-fail recovery
// silently snapped radio back to configure_modem() compile-time defaults
// (SF7/BW125/CR5/+15 dBm) while RuntimeRadioConfig tracked something else.
// Setters only, no reinit. From RX the driver goes to Standby for the
// config writes and back to RX (R-35). From Standby it stays in Standby.
//
// Per correctness council edit #3: power_dbm setter is called LAST so a
// power increase or decrease doesn't affect the ACK transmission we just
// finished. (Edit: matters most when called mid-stream, e.g. from the
// pending-apply path. At boot order doesn't matter since no ACK is pending.)
static void ao_radio_apply_runtime_config(RadioAoState& s) {
    const rc::RadioConfig& rc = s.runtime_config;
    // BW: SX1276 register encoding (7=125kHz, 8=250kHz, 9=500kHz)
    uint8_t bw_reg = (rc.bandwidth_khz >= 500) ? sx1276::kLoRaBw500 :
                     (rc.bandwidth_khz >= 250) ? sx1276::kLoRaBw250 :
                                                 sx1276::kLoRaBw125;
    // 3.1: sample the receiver on the old settings before the retune, so
    // its counts reach the contact that the PHY apply ends. The
    // driver also folds its chip counters on every mode change.
    g_modemSample = rc::radio_top::merge(g_modemSample,
                                         sx1276_lora_read_modem_sample(&s.radio));
    // Power LAST inside the driver call — per correctness council edit #3.
    // Store the dBm the driver wrote. CFG and the saved config read it.
    const int8_t applied = sx1276_lora_apply_modem_config(
        &s.radio, bw_reg, rc.spreading_factor, rc.coding_rate,
        static_cast<int8_t>(rc.power_dbm));
    if (applied >= 0) {
        s.runtime_config.power_dbm = static_cast<uint8_t>(applied);
    }
    // Nav cadence is AO_Telemetry interval_ms; caller owns RX-mode transition.
    if (rc.nav_rate_hz != 0) {
        // Stage T Batch B prelim: actually wire nav_rate_hz into the vehicle TX
        // cadence. AO_Telemetry owns the rate-limit check (interval_ms) that
        // gates encode_and_send(); without this call, SET_RADIO_CONFIG only
        // updated the RadioConfig struct + dashboard string, not the on-wire
        // cadence. Bug predates Stage T and made every prior test's nav_rate_hz
        // cosmetic — discovered 2026-04-21 during IVP-T14 instrumentation when
        // station inter-arrival PDF showed 5 Hz at "BW500 10Hz" config.
        AO_Telemetry_set_rate(rc.nav_rate_hz);
        rc::AO_RfManager_set_nav_period_ms(1000U / rc.nav_rate_hz);
    }

    // Stage T Batch B prelim: airtime-scaled TX timeout. Replaces hardcoded
    // 150 ms kDefaultLoRaTxTimeoutUs (over-generous for BW500, too tight if SF ever
    // rises). Use worst-case payload (128 B max per sx1276::kLoRaMaxPayload)
    // * 2 safety factor. At SF7/BW500/128B: ~70ms * 2 = 140ms; at
    // SF7/BW125/128B: ~270ms * 2 = 540ms.
    uint32_t airtime_worst_us = sx1276::lora_airtime_us(rc.spreading_factor,
                                                        rc.bandwidth_khz,
                                                        sx1276::kLoRaMaxPayload,
                                                        rc.coding_rate);
    sx1276_lora_set_tx_timeout_us(&s.radio, airtime_worst_us * 2U);
    // Also inform AO_Telemetry so its ACK-retry timeout scales with airtime.
    // ACK-retry should be ≥ 2× round-trip worst case. With current 22 B ACK
    // the round trip is ~(tx airtime) + (RX decode) + (tx airtime) + margin.
    // Use 4× single-airtime + 50 ms guard as a coarse scaling, with a
    // 200 ms floor (for short airtimes) and 1000 ms ceiling (for SF12 edge).
    uint32_t single_airtime_us = sx1276::lora_airtime_us(rc.spreading_factor,
                                                         rc.bandwidth_khz,
                                                         sx1276::kLoRaMaxPayload,
                                                         rc.coding_rate);
    uint32_t ack_retry_ms = (single_airtime_us * 4U) / 1000U + 50U;
    if (ack_retry_ms < 200U)  { ack_retry_ms = 200U; }
    if (ack_retry_ms > 1000U) { ack_retry_ms = 1000U; }
    AO_Telemetry_set_ack_retry_timeout_ms(ack_retry_ms);
}

static void commit_requested_fsk_config(RadioAoState& s) {
    const bool phy_changed =
        (g_txModem != Sx1276Modem::kFsk) ||
        (s.active_modem != Sx1276Modem::kFsk) ||
        (s.fsk_tx_idx != g_reqFskTxIdx) ||
        (s.fsk_rx_idx != g_reqFskRxIdx);
    g_txModem = Sx1276Modem::kFsk;
    g_stagedRxModem = Sx1276Modem::kFsk;
    g_stagedFskRxIdx = g_reqFskRxIdx;
    g_fskRxWritePending = false;
    if (s.active_modem != Sx1276Modem::kFsk) {
        (void)ao_radio_switch_hw_to_fsk(s, g_reqFskTxIdx, g_reqFskRxIdx);
    } else {
        g_fskBridge.tx_idx = g_reqFskTxIdx;
        g_fskBridge.rx_idx = g_reqFskRxIdx;
        s.fsk_tx_idx = g_reqFskTxIdx;
        s.fsk_rx_idx = g_reqFskRxIdx;
        (void)rc::ao_radio_fsk_ensure_rate(s.fsk, g_fskBridge, g_reqFskRxIdx, true);
    }
    ao_radio_apply_fsk_runtime_config(s);
    g_configJustChanged = true;
    if (phy_changed) {
        AO_Telemetry_on_radio_phy_applied();
    }
    DBG_PRINT("RADIO: FSK applied tx=%u rx=%u nav=%u pwr=%u",
              static_cast<unsigned>(s.fsk_tx_idx),
              static_cast<unsigned>(s.fsk_rx_idx),
              static_cast<unsigned>(s.runtime_config.nav_rate_hz),
              static_cast<unsigned>(s.runtime_config.power_dbm));
}

// Commit a queued runtime radio config request inside radio_ao_retune entry.
static void commit_requested_config(RadioAoState& s) {
    if (!g_hasRequestedConfig) { return; }
    g_hasRequestedConfig = false;
    if (g_reqModem == Sx1276Modem::kFsk) {
        commit_requested_fsk_config(s);
        return;
    }
    const rc::RadioConfig next = g_requestedConfig;
    const bool modem_changed = (g_txModem != Sx1276Modem::kLoRa) ||
                               (s.active_modem != Sx1276Modem::kLoRa);
    const bool phy_changed = modem_changed ||
        (s.runtime_config.bandwidth_khz != next.bandwidth_khz) ||
        (s.runtime_config.spreading_factor != next.spreading_factor) ||
        (s.runtime_config.coding_rate != next.coding_rate);
    g_txModem = Sx1276Modem::kLoRa;
    g_stagedRxModem = Sx1276Modem::kLoRa;
    g_fskRxWritePending = false;
    s.runtime_config = next;
    if (s.active_modem != Sx1276Modem::kLoRa) {
        (void)ao_radio_switch_hw_to_lora(s);
    } else {
        ao_radio_apply_runtime_config(s);
    }
    g_configJustChanged = true;
    if (phy_changed) {
        AO_Telemetry_on_radio_phy_applied();
    }
    DBG_PRINT("RADIO: config applied — BW=%u nav=%u SF=%u CR=%u pwr=%u",
              static_cast<unsigned>(s.runtime_config.bandwidth_khz),
              static_cast<unsigned>(s.runtime_config.nav_rate_hz),
              static_cast<unsigned>(s.runtime_config.spreading_factor),
              static_cast<unsigned>(s.runtime_config.coding_rate),
              static_cast<unsigned>(s.runtime_config.power_dbm));
}

// Relay dedup: last relayed PLTU (211.2-B-3 bit-exact repeatPltu).
static uint8_t g_lastRelayPltu[sx1276::kLoRaMaxPayload] = {};
static uint8_t g_lastRelayLen = 0;

// FSK open item C: packet RSSI/SNR for chip-CRC-good packets and for
// PayloadCrcErr packets. rx_crc_errors still counts chip + PLTU CRC failures.
static rc::RxQuality g_rxqOk{};
static rc::RxQuality g_rxqCrcErr{};

// Rotating static pool for published SIG_RADIO_RX events (R-70 sibling).
static constexpr uint8_t kRxEvtPoolDepth = 8U;
static rc::RadioRxEvt g_rxEvtPool[kRxEvtPoolDepth];
static uint8_t g_rxEvtIdx = 0U;

// Track received packet metadata. Starcom (AO_Telemetry decodePltu or
// handle_relay_forward repeatPltu) owns 211.2-B-3 CRC-32 validation and
// rx_crc_ok_n counting so Station does not double-count raw RX.
static void note_rx_packet(RadioAoState& s) {
    s.last_rx_rssi = s.radio.last_rssi;
    s.last_rx_snr = s.radio.last_snr;
    s.last_rx_ms = now_ms();
    s.rx_count++;
    s.last_rx_fei_valid = s.radio.last_fei_valid;
    s.last_rx_fei_raw = s.radio.last_fei_raw;
    if (s.last_rx_fei_valid) {
        const uint32_t freq_hz =
            (s.radio.core.freq_hz != 0U) ? s.radio.core.freq_hz
                                         : sx1276_default_carrier_hz();
        s.last_rx_fei_hz = sx1276::fei_error_hz(
            s.last_rx_fei_raw, s.runtime_config.bandwidth_khz);
        s.last_rx_fei_ppm_x10 = sx1276::fei_error_ppm_x10(
            s.last_rx_fei_raw, s.runtime_config.bandwidth_khz, freq_hz);
    }
    link_baseline_rx_window_frame(now_us());
}

// Relay: validate 211.2-B-3 PLTU (CRC-32) via repeatPltu, dedup, and re-TX.
static void handle_relay_forward(RadioAo* me, const uint8_t* buf, uint8_t len) {
    RadioAoState& s = me->state;
    uint8_t out_u8[sx1276::kLoRaMaxPayload] = {};
    const auto in_span = std::as_bytes(std::span<const uint8_t>(buf, len));
    const auto out_span =
        std::as_writable_bytes(std::span<uint8_t>(out_u8, sizeof(out_u8)));
    const auto res = starcom::ccsds::repeatPltu(out_span, in_span);
    if (!res || *res == 0U || *res > sizeof(out_u8)) {
        s.rx_crc_errors++;
        link_baseline_note_crc_fail();
        if constexpr (job::kRadioModeRx) {
            radio_rate_inc_rx_crc_fail();
        }
        return;
    }
    if constexpr (job::kRadioModeRx) {
        radio_rate_inc_rx_crc_ok();
    }
    const uint8_t out_len = static_cast<uint8_t>(*res);
    if ((out_len == g_lastRelayLen) &&
        (memcmp(out_u8, g_lastRelayPltu, out_len) == 0)) {
        return;
    }
    memcpy(g_lastRelayPltu, out_u8, out_len);
    g_lastRelayLen = out_len;

    if (!s.tx_active && ao_radio_tx_allowed(s) &&
        radio_start_tx(s, out_u8, out_len)) {
        s.relay_count++;
    }
}

static void note_fsk_rx_meta(RadioAoState& s) {
    s.last_rx_rssi = s.fsk.last_rssi_dbm;
    s.last_rx_snr = 0;
    s.last_rx_ms = now_ms();
    s.rx_count++;
    const uint32_t freq_hz = (s.fsk.core.freq_hz != 0U)
        ? s.fsk.core.freq_hz : sx1276_default_carrier_hz();
    s.last_rx_fei_valid = true;
    s.last_rx_fei_raw = s.fsk.last_fei_raw;
    s.last_rx_fei_hz = s.fsk.last_fei_hz;
    const int64_t num = static_cast<int64_t>(s.fsk.last_fei_hz) * 10000LL;
    const int64_t den = static_cast<int64_t>(freq_hz);
    s.last_rx_fei_ppm_x10 = (den > 0)
        ? static_cast<int32_t>((num >= 0) ? ((num + (den / 2)) / den)
                                          : ((num - (den / 2)) / den))
        : 0;
    link_baseline_rx_window_frame(now_us());
}

static void deliver_valid_rx_pltu(RadioAo* me, const uint8_t* buf, uint8_t len,
                                  uint64_t rx_asm_us) {
    RadioAoState& s = me->state;
    stage_t_log_rx(s.tx_active, s.last_rx_rssi, s.last_rx_snr, true, len, 0U);
    if constexpr (job::kRole == job::DeviceRole::kRelay) {
        handle_relay_forward(me, buf, len);
        return;
    }
    rc::RadioRxEvt& evt = g_rxEvtPool[g_rxEvtIdx];
    g_rxEvtIdx = static_cast<uint8_t>((g_rxEvtIdx + 1U) % kRxEvtPoolDepth);
    evt.super.sig = rc::SIG_RADIO_RX;
    evt.super.refCtr_ = 0;
    memcpy(evt.buf, buf, len);
    evt.len = len;
    evt.rssi = s.last_rx_rssi;
    evt.snr = s.last_rx_snr;
    evt.rx_asm_us = rx_asm_us;
    QActive_publish_(&evt.super, &me->super, me->super.prio);
}

static void on_fsk_rx_pltu(void* ctx, const uint8_t* pltu, uint16_t len,
                           uint64_t rx_asm_ref_us) {
    if ((ctx == nullptr) || (pltu == nullptr) || (len == 0U) || (len > 255U)) {
        return;
    }
    auto* me = static_cast<RadioAo*>(ctx);
    RadioAoState& s = me->state;
    note_fsk_rx_meta(s);
    rc::rx_quality_note(g_rxqOk, s.last_rx_rssi, s.last_rx_snr);
    deliver_valid_rx_pltu(me, pltu, static_cast<uint8_t>(len), rx_asm_ref_us);
}

static void handle_fsk_rx_poll(RadioAo* me, bool merge_sample) {
    RadioAoState& s = me->state;
    rc::radio_top::ModemSample polled{};
    (void)rc::ao_radio_fsk_poll_rx(s.fsk, g_fskBridge, polled, &on_fsk_rx_pltu, me);
    s.fsk_rx_overruns = g_fskBridge.rx_overruns;
    s.fsk_stream_locked = starcom::ccsds::csRxStreamLocked(g_fskBridge.rx_sync);
    if (g_fskBridge.last_poll_crc_errors > 0U) {
        s.rx_crc_errors += g_fskBridge.last_poll_crc_errors;
        for (uint32_t i = 0U; i < g_fskBridge.last_poll_crc_errors; ++i) {
            link_baseline_note_crc_fail();
            if constexpr (job::kRadioModeRx) {
                radio_rate_inc_rx_crc_fail();
            }
        }
    }
    if (merge_sample) {
        g_modemSample = rc::radio_top::merge(g_modemSample, polled);
    }
}

static void handle_rx_poll(RadioAo* me) {
    rc::flash_gate_note_radio_poll();  // Measurement only (FSK item 2)
    RadioAoState& s = me->state;
    if (s.active_modem == Sx1276Modem::kFsk) {
        if (s.fsk.rx_streaming) {
            handle_fsk_rx_poll(me, false);
        }
        return;
    }
    if (!sx1276_lora_available(&s.radio)) { return; }

    uint8_t buf[128];
    uint8_t len = sx1276_lora_recv(&s.radio, buf, sizeof(buf));
    if (len == 0) {
        s.rx_crc_errors++;  // empty/CRC-fail RxDone is not counted by the driver
        link_baseline_note_crc_fail();
        if constexpr (job::kRadioModeRx) {
            radio_rate_inc_rx_crc_fail();
        }
        if (s.radio.last_crc_err) {
            rc::rx_quality_note(g_rxqCrcErr, s.radio.crc_err_rssi,
                                s.radio.crc_err_snr);
            if (rc::starcom_sc_trace_enabled()) {
                // One line for each chip CRC error, to line up bursts with time.
                rc::rc_log("[CRCERR] t_ms=%lu rssi=%d snr=%d n=%lu\n",
                           static_cast<unsigned long>(now_ms()),
                           static_cast<int>(s.radio.crc_err_rssi),
                           static_cast<int>(s.radio.crc_err_snr),
                           static_cast<unsigned long>(g_rxqCrcErr.rssi.n));
            }
        }
        return;
    }
    rc::rx_quality_note(g_rxqOk, s.radio.last_rssi, s.radio.last_snr);
    note_rx_packet(s);
    deliver_valid_rx_pltu(me, buf, len, 0ULL);
}

// ============================================================================
// State Handlers
// ============================================================================

// Boot stays on kDefaultRocketRadioConfig / the hail default (HC1) until G6.
// The caller sets runtime_config to that default before this runs.
static void ao_radio_boot_seed_runtime_config(RadioAoState& s) {
    (void)s;
    DBG_PRINT("RADIO: boot on kDefaultRocketRadioConfig");
}

static void radio_ao_log_init_idle(const Sx1276LoRa* radio) {
#if defined(ROCKETCHIP_RADIO_OFF)
    (void)radio;
    DBG_PRINT("RADIO: OFF (ROCKETCHIP_RADIO_OFF bench build) — AO_Radio idle");
#else
    if (radio->core.chip_present && !radio->core.reg_write_ok) {
        DBG_PRINT("RADIO: config read-back failed — AO_Radio idle");
    } else {
        DBG_PRINT("RADIO: not detected — AO_Radio idle");
    }
#endif
}

static QState radio_ao_initial(RadioAo * const me, QEvt const * const e) {
    (void)e;
    RadioAoState& s = me->state;
    s.active_modem = Sx1276Modem::kLoRa;
    s.fsk_tx_idx = rc::kFskHailingCatalogIdx;
    s.fsk_rx_idx = rc::kFskHailingCatalogIdx;
    s.fsk_rx_overruns = 0U;
    s.fsk_stream_locked = false;
    g_txModem = Sx1276Modem::kLoRa;
    g_stagedRxModem = Sx1276Modem::kLoRa;
    g_stagedFskRxIdx = rc::kFskHailingCatalogIdx;
    g_fskRxWritePending = false;
    g_reqModem = Sx1276Modem::kLoRa;
    s.tx_consec_fail = 0;
    s.tx_bw_mode = 0;
    s.link_quality = 0;
    s.boot_audit_valid = false;
    me->cur_tx_evt = nullptr;

    // Boot stays on kDefaultRocketRadioConfig / the hail default (HC1) until G6.
    s.runtime_config = rc::kDefaultRocketRadioConfig;
    ao_radio_boot_seed_runtime_config(s);

    // Initialize radio hardware (owned by this AO)
    if (g_spiOk && sx1276_lora_init(&s.radio,
            board::kRadioCsPin,
            board::kRadioRstPin,
            board::kRadioIrqPin)) {
        s.initialized = true;

        // Apply RadioConfig from the mission profile.
        ao_radio_apply_runtime_config(s);

        // IVP-T11 boot audit: read registers that must match between vehicle
        // and station. Snapshot into state for cmd_radio_status() display
        // (`t` command) — DBG_PRINT at this point in boot isn't visible on
        // USB CDC because the terminal isn't yet connected.
        sx1276_lora_read_audit(&s.radio, &s.boot_audit);
        s.boot_audit_valid = true;

        s.tx_active = false;
        if constexpr (job::kRole == job::DeviceRole::kRelay) {
            DBG_PRINT("RADIO: AO_Radio RX (relay)");
        } else if constexpr (job::kRadioModeRx) {
            DBG_PRINT("RADIO: AO_Radio RX (station)");
        } else {
            DBG_PRINT("RADIO: AO_Radio TX+RX (vehicle)");
        }
    } else {
        s.initialized = false;
        s.tx_active = false;
        radio_ao_log_init_idle(&s.radio);
    }

    // Subscribe to SIG_RADIO_TX from AO_Telemetry
    QActive_subscribe(&me->super, rc::SIG_RADIO_TX);

    // 100Hz tick (every 1 tick at 100Hz base) [C3-R1]
    QTimeEvt_armX(&me->tick_timer, 1U, 1U);

    extern const RadioHsmHooks* radio_ao_hsm_hooks();
    radio_hsm_init(&me->hsm, radio_ao_hsm_hooks(), me);
    if (s.initialized && ao_radio_rx_allowed(s)) {
        (void)radio_hsm_dispatch(&me->hsm, RADIO_HSM_EV_CONTROLS);
    }
    return Q_TRAN(&radio_ao_running);
}

// Rotating static pool for published SIG_RADIO_STATUS events (R-70 sibling).
static constexpr uint8_t kStatusEvtPoolDepth = 4U;
static rc::RadioStatusEvt g_statusEvtPool[kStatusEvtPoolDepth];
static uint8_t g_statusEvtIdx = 0U;

static void handle_link_quality(RadioAo* me) {
    RadioAoState& s = me->state;
    static constexpr uint32_t kLinkGapMs = 2000;  // 2 s = gap display threshold
    uint32_t age = now_ms() - s.last_rx_ms;
    uint8_t lq;
    if constexpr (job::kRole == job::DeviceRole::kRelay) {
        if (s.rx_count == 0)     { lq = 0; }
        else if (age >= kLinkGapMs) { lq = 2; }
        else                     { lq = 3; }
    } else {
        const StarcomLinkStatus sc = AO_Telemetry_get_starcom_link();
        const rc::RfManagerState* rf = rc::AO_RfManager_get_state();
        const rc::LinkState rf_state =
            (rf != nullptr) ? rf->state : rc::LinkState::kAcq;
        lq = rc::rf_radio_status_lq(
            rc::rf_mac_data_active(sc.mac_mode, sc.mac_state),
            rf_state, s.rx_count, age, kLinkGapMs);
    }
    if (lq != s.link_quality) {
        s.link_quality = lq;
        rc::RadioStatusEvt& evt = g_statusEvtPool[g_statusEvtIdx];
        g_statusEvtIdx =
            static_cast<uint8_t>((g_statusEvtIdx + 1U) % kStatusEvtPoolDepth);
        evt.super.sig = rc::SIG_RADIO_STATUS;
        evt.super.refCtr_ = 0;
        evt.link_quality = lq;
        QActive_publish_(&evt.super, &me->super, me->super.prio);
    }
}

static void handle_rssi_bar(RadioAo* me) {
    // Vehicle chain is flight state. Station and relay report the link;
    // AO_Notify resolves it and AO_LedEngine draws the chain.
    if constexpr (job::kRole == job::DeviceRole::kVehicle) {
        (void)me;
        return;
    }
    RadioAoState& s = me->state;
    const StarcomLinkStatus sc = AO_Telemetry_get_starcom_link();
    const bool copp_lock = sc.peer_plcw && (sc.mac_mode == 3U);
    if constexpr (job::kRole == job::DeviceRole::kStation) {
        const uint32_t gap = (sc.rx_ok_count > 0U)
            ? (now_ms() - sc.last_rx_ms) : kStationBarHoldMs;
        const StationBarMode mode =
            station_bar_mode(copp_lock, sc.rx_ok_count, gap);
        AO_Notify_post_station_link(static_cast<uint8_t>(mode),
                                    sc.last_rx_rssi, false);
    } else {
        const uint32_t gap = now_ms() - s.last_rx_ms;
        const StationBarMode mode =
            station_bar_mode(copp_lock, s.rx_count, gap);
        AO_Notify_post_station_link(static_cast<uint8_t>(mode),
                                    s.last_rx_rssi, false);
    }
}

static void radio_ao_housekeeping(RadioAo* me) {
    handle_link_quality(me);
    handle_rssi_bar(me);
#if defined(ROCKETCHIP_DEV_MODE)
    dio_bench_pending_tick(me->state.tx_active);
#endif
}

static bool ao_radio_rx_write_pending(const RadioAoState& s) {
    return g_fskRxWritePending ||
           ((s.active_modem == Sx1276Modem::kLoRa) &&
            sx1276_lora_rx_write_pending(&s.radio));
}

static void radio_ao_rx_sample_and_poll(RadioAo* me) {
#if defined(ROCKETCHIP_DEV_MODE)
    if (dio_bench_blocks_tx()) {
        return;
    }
#endif
    RadioAoState& s = me->state;
    if (s.active_modem == Sx1276Modem::kFsk) {
        if (!s.fsk.rx_streaming) {
            (void)rc::ao_radio_fsk_ensure_rate(s.fsk, g_fskBridge, g_stagedFskRxIdx, true);
            (void)sx1276_fsk_start_rx(&s.fsk);
        }
        if (s.fsk.rx_streaming) {
            handle_fsk_rx_poll(me, true);
        }
        if (!s.tx_active) {
            (void)try_start_held_tx(s);
        }
        return;
    }
    if (s.radio.core.op_mode != sx1276::mode::kRxContinuous) {
        (void)sx1276_lora_start_rx(&s.radio);
    }
    // 3.1 rows C2, C3: poll the receiver status before RxDone is read
    // (sx1276_lora_recv clears every IRQ flag, ValidHeader too).
    if (s.radio.core.op_mode == sx1276::mode::kRxContinuous) {
        const rc::radio_top::ModemSample polled =
            sx1276_lora_read_modem_sample(&s.radio);
#if defined(ROCKETCHIP_DEV_MODE)
        if (post_tx_lock_note_poll(g_postTxLock, polled.carrier_seen,
                                   polled.lock_seen, polled.header_seen,
                                   now_ms()) &&
            rc::starcom_sc_trace_enabled()) {
            char line[160];
            (void)post_tx_lock_format(line, sizeof(line), g_postTxLock);
            rc::rc_log("%s", line);
        }
#endif
        g_modemSample = rc::radio_top::merge(g_modemSample, polled);
    }
    handle_rx_poll(me);
    if (!s.tx_active) {
        handle_rx_poll(me);
    }
    if (!s.tx_active) {
        (void)try_start_held_tx(s);
    }
}

static void enter_receive(RadioAoState& s) {
    if (!s.initialized || s.tx_active || !ao_radio_rx_allowed(s)) {
        return;
    }
    const bool staged_fsk_pending = g_fskRxWritePending;
    g_fskRxWritePending = false;
    if (g_stagedRxModem == Sx1276Modem::kFsk) {
        if (s.active_modem != Sx1276Modem::kFsk) {
            (void)ao_radio_switch_hw_to_fsk(s, s.fsk_tx_idx, g_stagedFskRxIdx);
        } else {
            (void)rc::ao_radio_fsk_ensure_rate(s.fsk, g_fskBridge, g_stagedFskRxIdx, true);
        }
        if (staged_fsk_pending || !s.fsk.rx_streaming) {
            (void)sx1276_fsk_start_rx(&s.fsk);
        }
        return;
    }
    if (s.active_modem != Sx1276Modem::kLoRa) {
        (void)ao_radio_switch_hw_to_lora(s);
    }
    if ((s.radio.core.op_mode == sx1276::mode::kRxContinuous) &&
        !sx1276_lora_rx_write_pending(&s.radio)) {
        return;
    }
    (void)sx1276_lora_start_rx(&s.radio);
}

// Forward declaration needed by STARS RadioTransceiver HSM hooks.
static void radio_ao_receiver_off(RadioAo* me);

// ============================================================================
// STARS RadioTransceiver HSM hooks & running dispatcher
// ============================================================================

static bool hsm_want_retune(const RadioAoState& s) {
    return s.initialized &&
           (g_hasRequestedConfig ||
            (ao_radio_rx_allowed(s) && ao_radio_rx_write_pending(s)));
}

static bool hsm_want_tx_carrier(const RadioAoState& s) {
    return s.initialized && !hsm_want_retune(s) &&
           (g_txModem == Sx1276Modem::kFsk) &&
           (rc::radio_top::transmitter_state(s.radio.top) ==
            rc::radio_top::TxState::carrier_only);
}

static bool hsm_want_rx(const RadioAoState& s) {
    return s.initialized && !hsm_want_retune(s) &&
           !hsm_want_tx_carrier(s) && ao_radio_rx_allowed(s);
}

static RadioAo* as_radio_ao(void* ctx) {
    return static_cast<RadioAo*>(ctx);
}

static void hsm_on_enter_off(void* ctx) {
    RadioAo* me = as_radio_ao(ctx);
    RadioAoState& s = me->state;
    if (s.initialized && !s.tx_active && !ao_radio_rx_allowed(s)) {
        radio_ao_receiver_off(me);
    }
}

static void hsm_on_enter_rx(void* ctx) {
    RadioAo* me = as_radio_ao(ctx);
    enter_receive(me->state);
    link_baseline_rx_window_begin(now_us());
}

static void hsm_on_exit_rx(void* ctx) {
    (void)ctx;
    link_baseline_rx_window_end();
}

static void hsm_on_enter_tx_carrier(void* ctx) {
    RadioAo* me = as_radio_ao(ctx);
    RadioAoState& s = me->state;
    if (s.initialized) {
        radio_ao_receiver_off(me);
        if (s.active_modem == Sx1276Modem::kFsk) {
            (void)ao_radio_ensure_tx_modem(s);
            (void)rc::ao_radio_fsk_start_carrier(s.fsk, g_fskBridge, 200000ULL);
        }
    }
    stage_t_log_state(false, true);
}

static void hsm_on_exit_tx_carrier(void* ctx) {
    RadioAo* me = as_radio_ao(ctx);
    RadioAoState& s = me->state;
    if (s.initialized && (s.active_modem == Sx1276Modem::kFsk) &&
        s.fsk.carrier_only_active) {
        (void)sx1276_fsk_stop_tx(&s.fsk, true);
    }
    stage_t_log_state(true, false);
}

static void hsm_on_enter_tx_mod(void* ctx) {
    (void)ctx;
    stage_t_log_state(false, true);
}

static void hsm_on_exit_tx_mod(void* ctx) {
    (void)ctx;
    stage_t_log_state(true, false);
}

static void hsm_on_enter_retune(void* ctx) {
    RadioAo* me = as_radio_ao(ctx);
    RadioAoState& s = me->state;
    commit_requested_config(s);
    if (ao_radio_rx_allowed(s)) {
        enter_receive(s);
    } else if (s.active_modem == Sx1276Modem::kFsk) {
        (void)sx1276_fsk_stop_rx(&s.fsk);
    } else {
        (void)sx1276_lora_receiver_off(&s.radio);
    }
    QACTIVE_POST_LIFO(&me->super, &g_retuneDoneEvt);
}

static bool hsm_guard_initialized(void* ctx) {
    return as_radio_ao(ctx)->state.initialized;
}

static bool hsm_guard_can_start_tx(void* ctx) {
    const RadioAo* me = as_radio_ao(ctx);
    const RadioAoState& s = me->state;
    return s.initialized && !s.tx_active && ao_radio_tx_allowed(s) &&
           (me->cur_tx_evt != nullptr) && (me->cur_tx_evt->len > 0U);
}

static bool hsm_guard_want_retune(void* ctx) {
    return hsm_want_retune(as_radio_ao(ctx)->state);
}

static bool hsm_guard_want_tx_carrier(void* ctx) {
    return hsm_want_tx_carrier(as_radio_ao(ctx)->state);
}

static bool hsm_guard_want_rx(void* ctx) {
    return hsm_want_rx(as_radio_ao(ctx)->state);
}

static bool hsm_guard_want_off(void* ctx) {
    const RadioAoState& s = as_radio_ao(ctx)->state;
    return !hsm_want_retune(s) && !hsm_want_tx_carrier(s) && !hsm_want_rx(s);
}

static bool hsm_guard_has_held_tx_ready(void* ctx) {
    const RadioAoState& s = as_radio_ao(ctx)->state;
    return s.initialized && !s.tx_active && ao_radio_tx_allowed(s) &&
           g_txHold.has_frame();
}

static bool hsm_guard_rx_tick_started_tx(void* ctx) {
    return as_radio_ao(ctx)->state.tx_active;
}

static bool hsm_guard_want_tx_mod_start(void* ctx) {
    const RadioAoState& s = as_radio_ao(ctx)->state;
    return s.initialized && !hsm_want_retune(s) && !s.tx_active &&
           ao_radio_tx_allowed(s) && s.radio.top.modulation &&
           g_txHold.has_frame();
}

static bool hsm_guard_tx_hard_fault(void* ctx) {
    const RadioAoState& s = as_radio_ao(ctx)->state;
    if (!s.initialized) {
        return false;
    }
    return (s.active_modem == Sx1276Modem::kFsk)
        ? sx1276_core_tx_hard_expired(&s.fsk.core)
        : sx1276_core_tx_hard_expired(&s.radio.core);
}

static bool hsm_guard_tx_done_need_retune(void* ctx) {
    const RadioAoState& s = as_radio_ao(ctx)->state;
    return !s.tx_active && hsm_want_retune(s);
}

static bool hsm_guard_tx_done_want_carrier(void* ctx) {
    const RadioAoState& s = as_radio_ao(ctx)->state;
    return !s.tx_active && hsm_want_tx_carrier(s);
}

static bool hsm_guard_tx_done_want_rx(void* ctx) {
    const RadioAoState& s = as_radio_ao(ctx)->state;
    return !s.tx_active && hsm_want_rx(s);
}

static bool hsm_guard_tx_done_want_off(void* ctx) {
    const RadioAoState& s = as_radio_ao(ctx)->state;
    return !s.tx_active && hsm_guard_want_off(ctx);
}

static void hsm_act_hold_tx(void* ctx) {
    const RadioAo* me = as_radio_ao(ctx);
    const rc::RadioTxEvt* tx_evt = me->cur_tx_evt;
    if ((tx_evt != nullptr) && (tx_evt->len > 0U) &&
        !g_txHold.store(tx_evt->buf, tx_evt->len)) {
        radio_rate_inc_tx_busy_drop();
        if (me->state.tx_active) {
            DBG_PRINT("RADIO: TX busy, dropping packet (%u bytes)", tx_evt->len);
        }
    }
}

static void hsm_act_start_tx(void* ctx) {
    RadioAo* me = as_radio_ao(ctx);
    if (me->cur_tx_evt != nullptr) {
        (void)handle_tx_idle_start(me, me->cur_tx_evt);
    }
}

static void hsm_act_start_held_tx(void* ctx) {
    (void)try_start_held_tx(as_radio_ao(ctx)->state);
}

static void hsm_act_handle_tx_fault(void* ctx) {
    handle_tx_timeout(as_radio_ao(ctx)->state);
}

static constexpr RadioHsmHooks kRadioHsmHooks = {
    hsm_on_enter_off,
    hsm_on_enter_rx,
    hsm_on_exit_rx,
    hsm_on_enter_tx_carrier,
    hsm_on_exit_tx_carrier,
    hsm_on_enter_tx_mod,
    hsm_on_exit_tx_mod,
    hsm_on_enter_retune,
    hsm_guard_initialized,
    hsm_guard_can_start_tx,
    hsm_guard_want_retune,
    hsm_guard_want_tx_carrier,
    hsm_guard_want_rx,
    hsm_guard_want_off,
    hsm_guard_has_held_tx_ready,
    hsm_guard_rx_tick_started_tx,
    hsm_guard_want_tx_mod_start,
    hsm_guard_tx_hard_fault,
    hsm_guard_tx_done_need_retune,
    hsm_guard_tx_done_want_carrier,
    hsm_guard_tx_done_want_rx,
    hsm_guard_tx_done_want_off,
    hsm_act_hold_tx,
    hsm_act_start_tx,
    hsm_act_start_held_tx,
    hsm_act_start_held_tx,
    hsm_act_handle_tx_fault,
};

const RadioHsmHooks* radio_ao_hsm_hooks() {
    return &kRadioHsmHooks;
}

static void radio_ao_handle_tick(RadioAo* me) {
    RadioAoState& s = me->state;
#if defined(ROCKETCHIP_DEV_MODE)
    if (fsk_fec_bench_active()) {
        if (s.tx_active) {
            handle_tx_poll(me);
            return;
        }
        if (s.active_modem == Sx1276Modem::kLoRa) {
            radio_ao_receiver_off(me);
            preserve_core_safety(s.fsk.core, s.radio.core);
            s.active_modem = Sx1276Modem::kFsk;
        }
        fsk_fec_bench_tick(&s.fsk);
        return;
    }
#endif
    const RadioHsmState cur = radio_hsm_state(&me->hsm);
    if ((cur == RADIO_HSM_TX_MODULATED) && s.tx_active) {
        handle_tx_poll(me);
    } else if ((cur == RADIO_HSM_RX_LISTENING) && s.initialized &&
               ao_radio_rx_allowed(s) &&
               !ao_radio_rx_write_pending(s)) {
        radio_ao_rx_sample_and_poll(me);
    }
    radio_ao_housekeeping(me);
    (void)radio_hsm_dispatch(&me->hsm, RADIO_HSM_EV_TICK);
}

static QState radio_ao_running(RadioAo * const me, QEvt const * const e) {
    switch (e->sig) {
    case rc::SIG_RADIO_TX:
        AO_Telemetry_tx_event_taken();
#if defined(ROCKETCHIP_DEV_MODE)
        if (fsk_fec_bench_active()) {
            return Q_HANDLED();
        }
#endif
        me->cur_tx_evt = rc::evt_cast<rc::RadioTxEvt>(e);
        (void)radio_hsm_dispatch(&me->hsm, RADIO_HSM_EV_TX_REQ);
        me->cur_tx_evt = nullptr;
        return Q_HANDLED();
    case rc::SIG_RADIO_CONFIG_APPLY:
#if defined(ROCKETCHIP_DEV_MODE)
        if (fsk_fec_bench_active()) {
            return Q_HANDLED();
        }
#endif
        (void)radio_hsm_dispatch(&me->hsm, RADIO_HSM_EV_CONFIG_REQ);
        return Q_HANDLED();
    case SIG_RADIO_CONTROLS:
#if defined(ROCKETCHIP_DEV_MODE)
        if (fsk_fec_bench_active()) {
            return Q_HANDLED();
        }
#endif
        (void)radio_hsm_dispatch(&me->hsm, RADIO_HSM_EV_CONTROLS);
        return Q_HANDLED();
    case SIG_RADIO_RETUNE_DONE:
        (void)radio_hsm_dispatch(&me->hsm, RADIO_HSM_EV_RETUNE_DONE);
        return Q_HANDLED();
    case SIG_RADIO_TICK:
        radio_ao_handle_tick(me);
        return Q_HANDLED();
    default:
        break;
    }
    return Q_SUPER(&QHsm_top);
}

// ============================================================================
// Public API
// ============================================================================

QActive * const AO_Radio = &g_radioAo.super;

static void print_rxq(const char* name, const rc::RxQuality& q) {
    rc::rc_log("[RXQ] %s n=%lu rssi=%d/%d/%d snr=%d/%d/%d (min/mean/max)\n", name,
               static_cast<unsigned long>(q.rssi.n),
               static_cast<int>(q.rssi.min), static_cast<int>(rc::rx_qual_mean(q.rssi)),
               static_cast<int>(q.rssi.max),
               static_cast<int>(q.snr.min), static_cast<int>(rc::rx_qual_mean(q.snr)),
               static_cast<int>(q.snr.max));
}

void AO_Radio_rx_quality_dump() {
    print_rxq("chip_crc_ok", g_rxqOk);
    print_rxq("chip_crc_err", g_rxqCrcErr);
    rc::rc_log("[RXQ] rx_crc_errors=%lu freq_hz=%lu\n",
               static_cast<unsigned long>(g_radioAo.state.rx_crc_errors),
               static_cast<unsigned long>(sx1276_default_carrier_hz()));
}

const RadioAoState* AO_Radio_get_state() {
    return &g_radioAo.state;
}

#if defined(ROCKETCHIP_DEV_MODE)
bool AO_Radio_restore_lora_rx() {
    RadioAoState& s = g_radioAo.state;
    s.tx_active = false;
    if (s.active_modem == Sx1276Modem::kFsk) {
        (void)sx1276_fsk_stop_tx(&s.fsk, true);
        (void)sx1276_fsk_stop_rx(&s.fsk);
        preserve_core_safety(s.radio.core, s.fsk.core);
    }
    s.active_modem = Sx1276Modem::kLoRa;
    g_txModem = Sx1276Modem::kLoRa;
    g_stagedRxModem = Sx1276Modem::kLoRa;
    g_fskRxWritePending = false;
    const rc::radio_top::Controls saved_top = s.radio.top;
    const bool ok = sx1276_lora_init(&s.radio,
                                     s.radio.core.cs_pin,
                                     s.radio.core.rst_pin,
                                     s.radio.core.irq_pin);
    s.radio.top = saved_top;
    if (!ok) {
        s.initialized = false;
        return false;
    }
    s.initialized = true;
    ao_radio_apply_runtime_config(s);
    enter_receive(s);
    QACTIVE_POST(&g_radioAo.super, &g_controlsEvt, nullptr);
    return true;
}
#endif

bool AO_Radio_tx_active() {
    return g_radioAo.state.tx_active || g_txHold.has_frame();
}

#if defined(ROCKETCHIP_DEV_MODE)
void AO_Radio_force_next_tx_timeout() {
    radio_tx_force_arm(g_txForce);
}

void AO_Radio_inject_brief_fade_ms(uint32_t duration_ms) {
    const uint32_t clamped = (duration_ms > 3000U) ? 3000U : duration_ms;
    g_briefFadeUntilMs = now_ms() + clamped;
}
#endif

// W4. Receiver off on the TRANSMIT off-to-on edge (211.1-B-4 Table 3-3,
// §3.2.3.1): a frame whose RxDone is already set is read out first, then the
// chip leaves RX for Standby. No polling continues through the send contact.
static void radio_ao_receiver_off(RadioAo* me) {
    RadioAoState& s = me->state;
    if (!s.initialized || s.tx_active) {
        return;
    }
    if (s.active_modem == Sx1276Modem::kFsk) {
        if (s.fsk.rx_streaming) {
            handle_rx_poll(me);
            (void)sx1276_fsk_stop_rx(&s.fsk);
        } else if (s.fsk.carrier_only_active) {
            (void)sx1276_fsk_stop_tx(&s.fsk, true);
        }
        return;
    }
    if (s.radio.core.op_mode != sx1276::mode::kRxContinuous) {
        return;
    }
    handle_rx_poll(me);
    (void)sx1276_lora_receiver_off(&s.radio);
}

void AO_Radio_set_controls(const rc::radio_top::Controls& c) {
#if defined(ROCKETCHIP_DEV_MODE)
    if (fsk_fec_bench_active()) {
        return;
    }
#endif
    RadioAoState& s = g_radioAo.state;
    Sx1276LoRa* dev = &s.radio;
    const bool rx_was_allowed = ao_radio_rx_allowed(s);
    const bool off_was = rc::radio_top::receiver_off_for_transmit(dev->top);
    // A false return is the Table 3-2 carrier-only state, which LoRa cannot
    // radiate (row C6). ao_radio_tx_allowed runs it as on with no frame.
    (void)sx1276_lora_set_mode(dev, c.mode);
    (void)sx1276_lora_set_duplex(dev, c.duplex);
    (void)sx1276_lora_set_transmit(dev, c.transmit);
    (void)sx1276_lora_set_modulation(dev, c.modulation);
    s.fsk.top = dev->top;
    // W4: no receiver evidence crosses a TRANSMIT edge. After TRANSMIT goes
    // off, only polls taken after RX entry reach the MAC.
    if (rc::radio_top::receiver_off_for_transmit(dev->top) != off_was) {
        g_modemSample = rc::radio_top::ModemSample{};
    }
    if (rx_was_allowed && !ao_radio_rx_allowed(s)) {
        radio_ao_receiver_off(&g_radioAo);
    }
    if (s.initialized) {
        QACTIVE_POST(&g_radioAo.super, &g_controlsEvt, nullptr);
    }
}

rc::radio_top::ModemSample AO_Radio_take_modem_sample() {
    const rc::radio_top::ModemSample s = g_modemSample;
    g_modemSample = rc::radio_top::ModemSample{};
    return s;
}

void AO_Radio_request_config(const rc::RadioConfig& cfg) {
    g_reqModem = Sx1276Modem::kLoRa;
    g_requestedConfig = cfg;
    g_hasRequestedConfig = true;
    QACTIVE_POST(&g_radioAo.super, &g_configApplyEvt, nullptr);
}

void AO_Radio_request_fsk_config(uint8_t tx_idx, uint8_t rx_idx) {
    g_reqModem = Sx1276Modem::kFsk;
    g_reqFskTxIdx = (tx_idx < rc::kFskCatalogSize)
        ? tx_idx : rc::kFskHailingCatalogIdx;
    g_reqFskRxIdx = (rx_idx < rc::kFskCatalogSize)
        ? rx_idx : rc::kFskHailingCatalogIdx;
    g_hasRequestedConfig = true;
    QACTIVE_POST(&g_radioAo.super, &g_configApplyEvt, nullptr);
}

void AO_Radio_load_rx_config(const rc::RadioConfig& cfg) {
    RadioAoState& s = g_radioAo.state;
    const uint8_t bw_reg = (cfg.bandwidth_khz >= 500) ? sx1276::kLoRaBw500 :
                           (cfg.bandwidth_khz >= 250) ? sx1276::kLoRaBw250 :
                                                        sx1276::kLoRaBw125;
    // E63/E64: retune caller RX via active hold on the next start_rx,
    // leaving tx_set unchanged until E68.
    g_stagedRxModem = Sx1276Modem::kLoRa;
    g_fskRxWritePending = (s.active_modem != Sx1276Modem::kLoRa);
    sx1276_lora_hold_rx_settings(&s.radio, bw_reg, cfg.spreading_factor,
                                 cfg.coding_rate,
                                 static_cast<int8_t>(cfg.power_dbm));
}

void AO_Radio_load_fsk_rx_config(uint8_t rx_idx) {
    const uint8_t clamped = (rx_idx < rc::kFskCatalogSize)
        ? rx_idx : rc::kFskHailingCatalogIdx;
    g_stagedRxModem = Sx1276Modem::kFsk;
    g_stagedFskRxIdx = clamped;
    g_fskRxWritePending = (g_radioAo.state.active_modem != Sx1276Modem::kFsk) ||
                          (g_fskBridge.chip_idx != clamped);
}

RadioAoQState AO_Radio_qstate() {
    switch (radio_hsm_state(&g_radioAo.hsm)) {
    case RADIO_HSM_TX_CARRIER_ONLY:
    case RADIO_HSM_TX_MODULATED:
        return RadioAoQState::tx;
    case RADIO_HSM_RX_LISTENING:
        return RadioAoQState::rx;
    case RADIO_HSM_RETUNE:
        return RadioAoQState::retune_in_progress;
    case RADIO_HSM_OFF:
    default:
        return RadioAoQState::idle;
    }
}

Sx1276Modem AO_Radio_active_modem() {
    return g_radioAo.state.active_modem;
}

uint16_t AO_Radio_max_frame_length() {
    return sx1276::max_frame_length_for_modem(g_radioAo.state.active_modem);
}

const rc::RadioConfig* AO_Radio_get_runtime_config() {
    return &g_radioAo.state.runtime_config;
}

bool AO_Radio_tx_high_power_enabled() {
    return g_radioAo.state.radio.core.tx_power_allow_20;
}

bool AO_Radio_consume_just_changed() {
    bool was = g_configJustChanged;
    g_configJustChanged = false;
    return was;
}

void AO_Radio_start(uint8_t prio, bool spi_ok) {
    g_spiOk = spi_ok;
    QActive_ctor(&g_radioAo.super,
                 Q_STATE_CAST(&radio_ao_initial));

    QTimeEvt_ctorX(&g_radioAo.tick_timer, &g_radioAo.super,
                   SIG_RADIO_TICK, 0U);

    // Zero-init state
    memset(&g_radioAo.state, 0, sizeof(g_radioAo.state));

    QActive_start(&g_radioAo.super,
                  Q_PRIO(prio, 0U),
                  g_radioAoQueue,
                  Q_DIM(g_radioAoQueue),
                  nullptr, 0U,
                  nullptr);
}
