// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// AO_Radio — Radio Hardware Active Object
//
// Owns radio hardware (RFM95W). Protocol-agnostic: posts SIG_RADIO_RX
// with raw bytes, receives SIG_RADIO_TX with encoded packets.
//
// 100 Hz. Idle ~10 µs. tx_active: one-deep hold, else drop. After TxDone
// or TX timeout, start RX. IRQ register for TX completion, not GPIO DIO0
// [C3-R3]. COP-P owns retry; do not drop a PLTU because a TX window is 0.
//============================================================================

#include "ao_radio.h"
#include "ao_radio_tx_hold.h"
#include "ao_telemetry.h"         // set_rate / drain_after_tx
#include "ao_rf_manager.h"        // nav period for station LQ / Lost
#include "ao_flight_director.h"  // AO_FlightDirector_is_ground_state (T5.5)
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
#include "crc16_ccitt.h"
#include "diag/radio_rate_counters.h"
#include "diag/link_baseline.h"
#include "logging/flash_gate.h"  // FSK item 2: RX poll-gap tracker
#include "diag/rx_quality_stats.h"  // FSK open item C: CRC-fail RSSI/SNR
#if defined(ROCKETCHIP_DEV_MODE)
#include "radio_tx_force.h"
#include "radio_post_tx_lock.h"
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
    SIG_RADIO_FOLLOW = rc::SIG_AO_MAX + 11
};

static QEvt const g_followEvt = QEVT_INITIALIZER(SIG_RADIO_FOLLOW);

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
};

static RadioAo g_radioAo;
static QEvtPtr  g_radioAoQueue[32]; // Match other AOs — 100Hz tick needs headroom

// Stage T IVP-T5.5: pending radio config (set by AO_Radio_set_pending_config,
// applied after next TX-poll kDone). File-scope static — safe under QV
// cooperative scheduling (no preemption on Core 0).
static rc::RadioConfig g_pendingRadioConfig = {};
static bool            g_pendingRadioConfigValid = false;
// Backstop: tick count at which a pending apply must fire even if no
// TxDone arrives. Guards against stale pending state if TX was never
// actually in progress when set_pending_config was called.
// ~20 ticks at 100 Hz = 200 ms. Per smell-test A.1 + correctness council.
static constexpr uint32_t kPendingApplyBackstopTicks = 20;
static uint32_t g_pendingApplyBackstopCount = 0;

// Stage T IVP-T5.5 sub 2f: "config just changed" latch. Set by commit,
// consumed once by the telemetry encoder — gives the station explicit
// UX confirmation that THIS packet is from the intentional transition.
static bool g_configJustChanged = false;

// Forward declarations
static QState radio_ao_initial(RadioAo * const me, QEvt const * const e);
static QState radio_ao_active(RadioAo * const me, QEvt const * const e);
static QState radio_ao_idle(RadioAo * const me, QEvt const * const e);
static QState radio_ao_tx(RadioAo * const me, QEvt const * const e);
static QState radio_ao_rx(RadioAo * const me, QEvt const * const e);
static QState radio_ao_retune(RadioAo * const me, QEvt const * const e);
static QState radio_ao_follow(RadioAo * const me);
static void enter_receive(RadioAoState& s);
static void ao_radio_apply_runtime_config(RadioAoState& s);
static void ao_radio_commit_pending_config(RadioAoState& s);      // T5.5 sub 2b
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
static void stage_t_log_tx_done(TxPollResult result) {
    const char* r = (result == TxPollResult::kDone) ? "done"
                  : (result == TxPollResult::kTimeout) ? "timeout"
                  : "busy";
    rc::rc_log("[STAGE_T] tx_poll result=%s t=%lu\n",
               r, static_cast<unsigned long>(stage_t_now_us()));
}
#else
static inline void stage_t_log_state(bool, bool) {}
static inline void stage_t_log_rx(bool, int, int, bool,
                                  uint8_t, uint16_t) {}
static inline void stage_t_log_tx_start(uint8_t) {}
static inline void stage_t_log_tx_done(TxPollResult) {}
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

// 211.1-B-4 Table 3-3 from the MAC's control variables (item 3 phase 3.1),
// applied while MODE is active. Outside MODE active (no Prox-1 session yet,
// relay role, bench tools) the receiver stays on, as before 3.1.
static bool ao_radio_rx_allowed(const RadioAoState& s) {
    return (s.radio.top.mode != rc::radio_top::Mode::active) ||
           rfm95w_receiver_on(&s.radio);
}

// 211.1-B-4 Table 3-2, on the same terms as ao_radio_rx_allowed. The
// carrier-only state counts as on with no frame (row C6).
static bool ao_radio_tx_allowed(const RadioAoState& s) {
    return (s.radio.top.mode != rc::radio_top::Mode::active) ||
           rfm95w_transmitter_on(&s.radio);
}

// SX1276 Rev 7 §4.1.1.6 via rfm95w_airtime_us (CR and LDRO included).
// bytes is the modem payload length. A timeout does not add.
static void note_completed_air(const RadioAoState& s) {
    const uint8_t len = g_onairLen;
    g_onairLen = 0;
    if (len == 0U) {
        return;
    }
    const uint32_t us = rfm95w_airtime_us(
        s.runtime_config.spreading_factor,
        s.runtime_config.bandwidth_khz,
        len,
        s.runtime_config.coding_rate);
    link_baseline_note_air(us, len);
}

static bool radio_start_tx(RadioAoState& s, const uint8_t* buf, uint8_t len) {
    if (len == 0 || !s.initialized) { return false; }
#if defined(ROCKETCHIP_DEV_MODE)
    if (dio_bench_blocks_tx()) {
        return false;
    }
#endif
    if (rfm95w_send_start(&s.radio, buf, len)) {
        s.tx_active = true;
        g_onairLen = len;
#if defined(ROCKETCHIP_DEV_MODE)
        if (radio_tx_force_on_start(g_txForce, true)) {
            s.radio.force_tx_timeout = true;
        }
#endif
        stage_t_log_tx_start(len);
        radio_rate_inc_tx_start();
        if constexpr (job::kRadioModeRx) {
            radio_rate_inc_station_tx();
        }
        return true;
    }
    return false;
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

static void handle_tx_event(RadioAo* me, const rc::RadioTxEvt* tx_evt) {
    AO_Telemetry_tx_event_taken();
    RadioAoState& s = me->state;

    // 211.0 E43 / 211.1 T3-2: receive contact — do not start a send.
    if (!ao_radio_tx_allowed(s)) {
        if (tx_evt->len > 0 && !g_txHold.store(tx_evt->buf, tx_evt->len)) {
            radio_rate_inc_tx_busy_drop();
        }
        return;
    }

    // One-deep hold while TX is in flight. Drop only if already holding.
    if (s.tx_active) {
        if (tx_evt->len > 0 && !g_txHold.store(tx_evt->buf, tx_evt->len)) {
            radio_rate_inc_tx_busy_drop();
            DBG_PRINT("RADIO: TX busy, dropping packet (%u bytes)", tx_evt->len);
        }
        return;
    }

    (void)handle_tx_idle_start(me, tx_evt);
}

static void handle_tx_done(RadioAo* me) {
    RadioAoState& s = me->state;
    note_completed_air(s);
    radio_rate_inc_tx_done();
    s.tx_consec_fail = 0;
    s.tx_count++;
    s.tx_active = false;
#if defined(ROCKETCHIP_DEV_MODE)
    post_tx_lock_note_tx_done(g_postTxLock, now_ms());
#endif
    // Stage T IVP-T5.5 sub 2b: last carrier on the OLD config — apply now.
    ao_radio_commit_pending_config(s);
    // Shared FIFO: poll RxDone before the next send_start.
    handle_rx_poll(me);
    if (try_start_held_tx(s)) {
        return;
    }
    if (g_txHold.has_frame() && ao_radio_tx_allowed(s)) {
        return;
    }
    // 211.0 6.5.1 / 211.1 T3-3: TRANSMIT on until E43. Do not open RX
    // in the send contact; table 6-14 fills the FIFO on empty.
    if (AO_Telemetry_drain_after_tx()) {
        return;
    }
    if (!ao_radio_rx_allowed(s)) {
        return;
    }
    // 3.3: start_rx happens in radio_ao_rx / radio_ao_retune entry.
}

static void handle_tx_timeout(RadioAoState& s) {
    g_onairLen = 0;
#if defined(ROCKETCHIP_DEV_MODE)
    if (!radio_tx_timeout_counts(g_txForce, s.tx_consec_fail)) {
        rc::rc_log("RADIO: TX timeout fired\n");
        s.tx_active = false;
        if (try_start_held_tx(s) ||
            (g_txHold.has_frame() && ao_radio_tx_allowed(s))) {
            return;
        }
        (void)AO_Telemetry_drain_after_tx();  // W3: close the send contact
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
        rfm95w_init(&s.radio,
                    s.radio.cs_pin, s.radio.rst_pin, s.radio.irq_pin);
        // rfm95w_init() writes compile-time modem defaults.
        ao_radio_apply_runtime_config(s);
    } else if (s.tx_consec_fail >= kTxFailLogThresh) {
        DBG_ERROR("RADIO: TX timeout (%u consecutive)",
                  static_cast<unsigned>(s.tx_consec_fail));
    }
    s.tx_active = false;
    if (try_start_held_tx(s) ||
        (g_txHold.has_frame() && ao_radio_tx_allowed(s))) {
        return;
    }
    if (AO_Telemetry_drain_after_tx()) {
        return;
    }
    if (!ao_radio_rx_allowed(s)) {
        return;
    }
    // 3.3: start_rx happens in radio_ao_rx / radio_ao_retune entry.
}

static void handle_tx_poll(RadioAo* me) {
    RadioAoState& s = me->state;
    const TxPollResult result = rfm95w_send_poll(&s.radio);
    if (result != TxPollResult::kBusy) {
        stage_t_log_tx_done(result);
    }
    if (result == TxPollResult::kDone) {
        handle_tx_done(me);
    } else if (result == TxPollResult::kTimeout) {
        handle_tx_timeout(s);
    }
}

// Apply runtime radio config to the SX1276.
// Called from BOTH RadioAo_initial (fresh boot) AND the reinit-recovery branch
// in handle_tx_poll() — without this, rfm95w_init() during TX-fail recovery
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
    uint8_t bw_reg = (rc.bandwidth_khz >= 500) ? rfm95w::kBw500 :
                     (rc.bandwidth_khz >= 250) ? rfm95w::kBw250 :
                                                 rfm95w::kBw125;
    // 3.1: sample the receiver on the old settings before the retune, so
    // its counts reach the contact that the PHY apply ends. The
    // driver also folds its chip counters on every mode change.
    g_modemSample = rc::radio_top::merge(g_modemSample,
                                         rfm95w_read_modem_sample(&s.radio));
    // Power LAST inside the driver call — per correctness council edit #3.
    // Store the dBm the driver wrote. CFG and the saved config read it.
    const int8_t applied = rfm95w_apply_modem_config(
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
    // 150 ms kTxTimeoutUs (over-generous for BW500, too tight if SF ever
    // rises). Use worst-case payload (128 B max per rfm95w::kMaxPayload)
    // * 2 safety factor. At SF7/BW500/128B: ~70ms * 2 = 140ms; at
    // SF7/BW125/128B: ~270ms * 2 = 540ms.
    uint32_t airtime_worst_us = rfm95w_airtime_us(rc.spreading_factor,
                                                   rc.bandwidth_khz,
                                                   rfm95w::kMaxPayload,
                                                   rc.coding_rate);
    rfm95w_set_tx_timeout_us(&s.radio, airtime_worst_us * 2U);
    // Also inform AO_Telemetry so its ACK-retry timeout scales with airtime.
    // ACK-retry should be ≥ 2× round-trip worst case. With current 22 B ACK
    // the round trip is ~(tx airtime) + (RX decode) + (tx airtime) + margin.
    // Use 4× single-airtime + 50 ms guard as a coarse scaling, with a
    // 200 ms floor (for short airtimes) and 1000 ms ceiling (for SF12 edge).
    uint32_t single_airtime_us = rfm95w_airtime_us(rc.spreading_factor,
                                                    rc.bandwidth_khz,
                                                    rfm95w::kMaxPayload,
                                                    rc.coding_rate);
    uint32_t ack_retry_ms = (single_airtime_us * 4U) / 1000U + 50U;
    if (ack_retry_ms < 200U)  { ack_retry_ms = 200U; }
    if (ack_retry_ms > 1000U) { ack_retry_ms = 1000U; }
    AO_Telemetry_set_ack_retry_timeout_ms(ack_retry_ms);
}

// Stage T IVP-T5.5 sub 2b: commit a pending config to the radio.
// Called from handle_tx_poll() when TxDone fires (TX has physically left
// the antenna — safe to reconfigure) OR from the tick handler via the
// backstop timer if no TX was ever in progress.
//
// Per correctness council: re-validate ground-state at apply time (not
// just at receive time). If the vehicle transitioned out of IDLE during
// the apply window, abort the config change — leaves old config intact.
static void ao_radio_commit_pending_config(RadioAoState& s) {
    if (!g_pendingRadioConfigValid) { return; }
    g_pendingRadioConfigValid = false;
    g_pendingApplyBackstopCount = 0;

    // Re-validate ground state at apply (closes the ARM-during-pending race).
    if (!AO_FlightDirector_is_ground_state()) {
        DBG_ERROR("RADIO: pending config apply aborted — not in IDLE");
        return;
    }

    const bool phy_changed =
        (s.runtime_config.bandwidth_khz != g_pendingRadioConfig.bandwidth_khz) ||
        (s.runtime_config.spreading_factor != g_pendingRadioConfig.spreading_factor) ||
        (s.runtime_config.coding_rate != g_pendingRadioConfig.coding_rate);
    s.runtime_config = g_pendingRadioConfig;
    ao_radio_apply_runtime_config(s);
    g_configJustChanged = true;   // sub 2f: latch for next nav packet
    // Nav-rate / power-only is not a LoRa PHY change. COP-P reinit there
    // dropped lock while SET was still in FOP (desk 2026-09-03).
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

// CCSDS packet constants for relay CRC validation.
// Minimum size accepted = legacy 54-byte nav packet (APID 0x001).
// Stage T IVP-T5.5 sub 2f: nav-with-config is 58 bytes (APID 0x004). CRC
// offset is now (len - 2) — computed per-packet instead of hard-coded.
static constexpr uint8_t kCcsdsMinLen = 54;

// Relay dedup: last relayed sequence counter
static uint16_t g_lastRelaySeq = 0xFFFF;

// Validate CCSDS packet integrity without decoding payload [C3-R2]
static bool validate_ccsds_crc(const uint8_t* buf, uint8_t len) {
    if (len < kCcsdsMinLen) { return false; }
    // CRC always occupies the trailing 2 bytes of the packet.
    const uint8_t crc_off = static_cast<uint8_t>(len - 2);
    uint16_t computed = rc::crc16_ccitt(buf, crc_off);
    uint16_t stored = static_cast<uint16_t>(
        (buf[crc_off] << 8) | buf[crc_off + 1]);
    return computed == stored;
}

// Extract 14-bit CCSDS sequence counter from primary header
static uint16_t extract_ccsds_seq(const uint8_t* buf) {
    return static_cast<uint16_t>(
        ((buf[2] & 0x3F) << 8) | buf[3]);
}

// FSK open item C: packet RSSI/SNR for chip-CRC-good packets and for
// PayloadCrcErr packets, plus the software CRC-16 failure count. Core 0,
// AO_Radio only. rx_crc_errors still counts both kinds of CRC failure.
static rc::RxQuality g_rxqOk{};
static rc::RxQuality g_rxqCrcErr{};
static uint32_t g_swCrc16Fail = 0;

// Track received packet metadata. CCSDS CRC checked if packet looks like CCSDS.
// Non-CCSDS packets (MAVLink commands) are passed through — AO_Telemetry decides.
static bool validate_rx_packet(RadioAoState& s, const uint8_t* buf, uint8_t len) {
    s.last_rx_rssi = rfm95w_rssi(&s.radio);
    s.last_rx_snr = s.radio.last_snr;
    s.last_rx_ms = now_ms();
    s.rx_count++;

    // PLTU ASM FA F3 20 (211.2). COP-P CRC-32 is inside the envelope;
    // AO_Telemetry decodePltu scores it. Do not apply the legacy CCSDS CRC-16.
    if (len >= 3 && buf[0] == 0xFA && buf[1] == 0xF3 && buf[2] == 0x20) {
        return true;
    }

    // Legacy CCSDS CRC-16 (version bits 000). MAVLink starts with 0xFD (v2).
    if (len >= kCcsdsMinLen && (buf[0] & 0xE0) == 0x00) {
        s.last_rx_seq = extract_ccsds_seq(buf);
        if (!validate_ccsds_crc(buf, len)) {
            s.rx_crc_errors++;
            g_swCrc16Fail++;
            link_baseline_note_crc_fail();
            if constexpr (job::kRadioModeRx) {
                radio_rate_inc_rx_crc_fail();
            }
            return false;
        }
        if constexpr (job::kRadioModeRx) {
            radio_rate_inc_rx_crc_ok();
        }
    }
    return true;
}

// Relay: dedup + re-TX without decoding payload
static void handle_relay_forward(RadioAo* me, const uint8_t* buf, uint8_t len) {
    RadioAoState& s = me->state;
    uint16_t seq = extract_ccsds_seq(buf);
    if (seq == g_lastRelaySeq) { return; }
    g_lastRelaySeq = seq;

    if (!s.tx_active) {
        rfm95w_send_start(&s.radio, buf, len);
        s.tx_active = true;
        s.relay_count++;
    }
}

static void handle_rx_poll(RadioAo* me) {
    rc::flash_gate_note_radio_poll();  // Measurement only (FSK item 2)
    RadioAoState& s = me->state;
    if (!rfm95w_available(&s.radio)) { return; }

    uint8_t buf[128];
    uint8_t len = rfm95w_recv(&s.radio, buf, sizeof(buf));
    if (len == 0) {
        s.rx_crc_errors++;  // empty/CRC-fail RxDone is not counted by the driver
        link_baseline_note_crc_fail();
        if (s.radio.last_crc_err) {
            rc::rx_quality_note(g_rxqCrcErr, s.radio.crc_err_rssi,
                                s.radio.crc_err_snr);
            // One line for each chip CRC error, to line up bursts with time.
            rc::rc_log("[CRCERR] t_ms=%lu rssi=%d snr=%d n=%lu\n",
                       static_cast<unsigned long>(now_ms()),
                       static_cast<int>(s.radio.crc_err_rssi),
                       static_cast<int>(s.radio.crc_err_snr),
                       static_cast<unsigned long>(g_rxqCrcErr.rssi.n));
        }
        return;
    }
    rc::rx_quality_note(g_rxqOk, rfm95w_rssi(&s.radio), s.radio.last_snr);

    // Stage T — capture state at arrival BEFORE validate (we want CRC errors).
    bool state_at_rx = s.tx_active;
    bool crc_ok = validate_rx_packet(s, buf, len);
    uint16_t seq = 0;
    if (len >= kCcsdsMinLen && (buf[0] & 0xE0) == 0x00) {
        seq = extract_ccsds_seq(buf);
    }
    stage_t_log_rx(state_at_rx, rfm95w_rssi(&s.radio), s.radio.last_snr,
                   crc_ok, len, seq);
    if (!crc_ok) { return; }

    if constexpr (job::kRole == job::DeviceRole::kRelay) {
        handle_relay_forward(me, buf, len);
        return;
    }

    // Station/Vehicle: publish SIG_RADIO_RX for decode + link-health tracking.
    // Consumers: AO_Telemetry (decodes CCSDS/MAVLink), AO_RfManager (updates
    // link state, anchor estimate, LQ window). Stage T Batch B switched from
    // direct POST → publish so both AOs receive per AO Commandment X
    // (publish-subscribe pattern). File-scope static event is safe under QV
    // cooperative scheduling (Commandment VI).
    static rc::RadioRxEvt g_rxEvt;
    g_rxEvt.super.sig = rc::SIG_RADIO_RX;
    g_rxEvt.super.refCtr_ = 0;
    memcpy(g_rxEvt.buf, buf, len);
    g_rxEvt.len = len;
    g_rxEvt.rssi = s.last_rx_rssi;
    g_rxEvt.snr = s.last_rx_snr;

    QActive_publish_(&g_rxEvt.super, &me->super, me->super.prio);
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

static void radio_ao_log_init_idle(const rfm95w_t* radio) {
#if defined(ROCKETCHIP_RADIO_OFF)
    (void)radio;
    DBG_PRINT("RADIO: OFF (ROCKETCHIP_RADIO_OFF bench build) — AO_Radio idle");
#else
    if (rfm95w_chip_present(radio) && !rfm95w_reg_writes_ok(radio)) {
        DBG_PRINT("RADIO: config read-back failed — AO_Radio idle");
    } else {
        DBG_PRINT("RADIO: not detected — AO_Radio idle");
    }
#endif
}

static QState radio_ao_initial(RadioAo * const me, QEvt const * const e) {
    (void)e;
    RadioAoState& s = me->state;
    s.tx_consec_fail = 0;
    s.tx_bw_mode = 0;
    s.link_quality = 0;
    s.boot_audit_valid = false;

    // Boot stays on kDefaultRocketRadioConfig / the hail default (HC1) until G6.
    s.runtime_config = rc::kDefaultRocketRadioConfig;
    ao_radio_boot_seed_runtime_config(s);

    // Initialize radio hardware (owned by this AO)
    if (g_spiOk && rfm95w_init(&s.radio,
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
        rfm95w_read_audit(&s.radio, &s.boot_audit);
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

    if (s.initialized) {
        return Q_TRAN(&radio_ao_rx);
    }
    return Q_TRAN(&radio_ao_idle);
}

static void handle_link_quality(RadioAo* me) {
    RadioAoState& s = me->state;
    static constexpr uint32_t kLinkLostMs  = 5000;  // 5s = lost
    static constexpr uint32_t kLinkGapMs   = 2000;  // 2s = gap
    uint32_t age = now_ms() - s.last_rx_ms;
    uint8_t lq;
    if (s.rx_count == 0)         { lq = 0; }
    else if (age >= kLinkLostMs) { lq = 1; }
    else if (age >= kLinkGapMs)  { lq = 2; }
    else                         { lq = 3; }
    if (lq != s.link_quality) {
        s.link_quality = lq;
        static rc::RadioStatusEvt g_statusEvt;
        g_statusEvt.super.sig = rc::SIG_RADIO_STATUS;
        g_statusEvt.link_quality = lq;
        QActive_publish_(&g_statusEvt.super, &me->super, me->super.prio);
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
    const uint32_t gap = now_ms() - s.last_rx_ms;
    const bool copp_lock = sc.peer_plcw && (sc.mac_mode == 3U);
    const StationBarMode mode = station_bar_mode(copp_lock, s.rx_count, gap);
    AO_Notify_post_station_link(static_cast<uint8_t>(mode), s.last_rx_rssi,
                                false);
}

// Sub 2b: if a config change is queued but no TxDone fires in ~200 ms,
// apply anyway. Guards against stale pending state.
static void tick_apply_backstop(RadioAoState& s) {
    if (!g_pendingRadioConfigValid) { return; }
    g_pendingApplyBackstopCount++;
    if (g_pendingApplyBackstopCount >= kPendingApplyBackstopTicks) {
        DBG_PRINT("RADIO: backstop fired — applying pending config");
        ao_radio_commit_pending_config(s);
    }
}

static void handle_radio_tick(RadioAo* me) {
    RadioAoState& s = me->state;
    if (!s.initialized) { return; }

    static bool g_stageTPrevTx = false;
    stage_t_log_state(g_stageTPrevTx, s.tx_active);

    if (s.tx_active) {
        handle_tx_poll(me);
    } else if (ao_radio_rx_allowed(s)) {
        // 211.1 Table 3-3: receiver off while TRANSMIT on (send contact).
        if (s.radio.mode != rfm95w::mode::kRxContinuous) {
            (void)rfm95w_start_rx(&s.radio);
        }
        // 3.1 rows C2, C3: poll the receiver status before RxDone is read
        // (rfm95w_recv clears every IRQ flag, ValidHeader too). W4: only a
        // RegModemStat read after RX entry completed counts (no settling time
        // is given in the datasheet; none is added).
        if (s.radio.mode == rfm95w::mode::kRxContinuous) {
            const rc::radio_top::ModemSample polled =
                rfm95w_read_modem_sample(&s.radio);
#if defined(ROCKETCHIP_DEV_MODE)
            if (post_tx_lock_note_poll(g_postTxLock, polled.carrier_seen,
                                       polled.lock_seen, polled.header_seen,
                                       now_ms())) {
                char line[160];
                (void)post_tx_lock_format(line, sizeof(line), g_postTxLock);
                rc::rc_log("%s", line);
            }
#endif
            g_modemSample = rc::radio_top::merge(g_modemSample, polled);
        }
        handle_rx_poll(me);
        handle_rx_poll(me);
    }

    (void)try_start_held_tx(s);

    tick_apply_backstop(s);

    stage_t_log_state(g_stageTPrevTx, s.tx_active);
    g_stageTPrevTx = s.tx_active;

    handle_link_quality(me);
    handle_rssi_bar(me);

#if defined(ROCKETCHIP_DEV_MODE)
    dio_bench_pending_tick(s.tx_active);
#endif
}

static void enter_receive(RadioAoState& s) {
    if (!s.initialized || s.tx_active || !ao_radio_rx_allowed(s)) {
        return;
    }
    if ((s.radio.mode == rfm95w::mode::kRxContinuous) &&
        !rfm95w_rx_write_pending(&s.radio)) {
        return;
    }
    (void)rfm95w_start_rx(&s.radio);
}

static QState radio_ao_follow(RadioAo * const me) {
    RadioAoState& s = me->state;
    const RadioAoQState next = radio_ao_next_qstate(
        s.initialized, s.tx_active, ao_radio_rx_allowed(s),
        rfm95w_rx_write_pending(&s.radio));
    QStateHandler target = Q_STATE_CAST(&radio_ao_idle);
    switch (next) {
    case RadioAoQState::tx:
        target = Q_STATE_CAST(&radio_ao_tx);
        break;
    case RadioAoQState::rx:
        target = Q_STATE_CAST(&radio_ao_rx);
        break;
    case RadioAoQState::retune_in_progress:
        target = Q_STATE_CAST(&radio_ao_retune);
        break;
    case RadioAoQState::idle:
    default:
        target = Q_STATE_CAST(&radio_ao_idle);
        break;
    }
    if (QHsm_state(Q_HSM_UPCAST(&me->super)) != target) {
        return Q_TRAN(target);
    }
    return Q_HANDLED();
}

static QState radio_ao_active(RadioAo * const me, QEvt const * const e) {
    switch (e->sig) {
    case SIG_RADIO_TICK: {
        handle_radio_tick(me);
        return radio_ao_follow(me);
    }
    case rc::SIG_RADIO_TX: {
        const auto* tx_evt = rc::evt_cast<rc::RadioTxEvt>(e);
        handle_tx_event(me, tx_evt);
        return radio_ao_follow(me);
    }
    case SIG_RADIO_FOLLOW:
        return radio_ao_follow(me);
    default:
        break;
    }
    return Q_SUPER(&QHsm_top);
}

static QState radio_ao_idle(RadioAo * const me, QEvt const * const e) {
    (void)me;
    (void)e;
    return Q_SUPER(&radio_ao_active);
}

static QState radio_ao_tx(RadioAo * const me, QEvt const * const e) {
    (void)me;
    (void)e;
    return Q_SUPER(&radio_ao_active);
}

static QState radio_ao_rx(RadioAo * const me, QEvt const * const e) {
    switch (e->sig) {
    case Q_ENTRY_SIG:
        enter_receive(me->state);
        return Q_HANDLED();
    default:
        break;
    }
    return Q_SUPER(&radio_ao_active);
}

static QState radio_ao_retune(RadioAo * const me, QEvt const * const e) {
    switch (e->sig) {
    case Q_ENTRY_SIG:
        enter_receive(me->state);
        QACTIVE_POST_LIFO(&me->super, &g_followEvt);
        return Q_HANDLED();
    default:
        break;
    }
    return Q_SUPER(&radio_ao_active);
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
    rc::rc_log("[RXQ] sw_crc16_fail=%lu rx_crc_errors=%lu freq_hz=%lu\n",
               static_cast<unsigned long>(g_swCrc16Fail),
               static_cast<unsigned long>(g_radioAo.state.rx_crc_errors),
               static_cast<unsigned long>(rfm95w_carrier_hz()));
}

const RadioAoState* AO_Radio_get_state() {
    return &g_radioAo.state;
}

#if defined(ROCKETCHIP_DEV_MODE)
bool AO_Radio_restore_lora_rx() {
    RadioAoState& s = g_radioAo.state;
    s.tx_active = false;
    const bool ok = rfm95w_init(&s.radio,
                                 s.radio.cs_pin,
                                 s.radio.rst_pin,
                                 s.radio.irq_pin);
    if (!ok) {
        s.initialized = false;
        return false;
    }
    s.initialized = true;
    ao_radio_apply_runtime_config(s);
    rfm95w_start_rx(&s.radio);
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
#endif

// W4. Receiver off on the TRANSMIT off-to-on edge (211.1-B-4 Table 3-3,
// §3.2.3.1): a frame whose RxDone is already set is read out first, then the
// chip leaves RX for Standby. No polling continues through the send contact.
static void radio_ao_receiver_off(RadioAo* me) {
    RadioAoState& s = me->state;
    if (!s.initialized || s.tx_active ||
        (s.radio.mode != rfm95w::mode::kRxContinuous)) {
        return;
    }
    handle_rx_poll(me);
    (void)rfm95w_receiver_off(&s.radio);
}

void AO_Radio_set_controls(const rc::radio_top::Controls& c) {
    RadioAoState& s = g_radioAo.state;
    rfm95w_t* dev = &s.radio;
    const bool rx_was_allowed = ao_radio_rx_allowed(s);
    const bool off_was = rc::radio_top::receiver_off_for_transmit(dev->top);
    // A false return is the Table 3-2 carrier-only state, which LoRa cannot
    // radiate (row C6). ao_radio_tx_allowed runs it as on with no frame.
    (void)rfm95w_set_mode(dev, c.mode);
    (void)rfm95w_set_duplex(dev, c.duplex);
    (void)rfm95w_set_transmit(dev, c.transmit);
    (void)rfm95w_set_modulation(dev, c.modulation);
    // W4: no receiver evidence crosses a TRANSMIT edge. After TRANSMIT goes
    // off, only polls taken after RX entry reach the MAC.
    if (rc::radio_top::receiver_off_for_transmit(dev->top) != off_was) {
        g_modemSample = rc::radio_top::ModemSample{};
    }
    if (rx_was_allowed && !ao_radio_rx_allowed(s)) {
        radio_ao_receiver_off(&g_radioAo);
    }
}

rc::radio_top::ModemSample AO_Radio_take_modem_sample() {
    const rc::radio_top::ModemSample s = g_modemSample;
    g_modemSample = rc::radio_top::ModemSample{};
    return s;
}

// Stage T IVP-T5.5 sub 2b: queue a runtime radio config change.
// The apply fires on the next TxDone (from handle_tx_poll) or via the
// backstop timer (~200 ms). Caller validates the config BEFORE calling.
// Safe under QV cooperative scheduling — file-scope statics, no preemption.
void AO_Radio_set_pending_config(const rc::RadioConfig& cfg) {
    g_pendingRadioConfig = cfg;
    g_pendingRadioConfigValid = true;
    g_pendingApplyBackstopCount = 0;
}

void AO_Radio_apply_config_now(const rc::RadioConfig& cfg) {
    RadioAoState& s = g_radioAo.state;
    if (!s.initialized) {
        return;
    }
    if (s.tx_active) {
        AO_Radio_set_pending_config(cfg);
        return;
    }
    const bool phy_changed =
        (s.runtime_config.bandwidth_khz != cfg.bandwidth_khz) ||
        (s.runtime_config.spreading_factor != cfg.spreading_factor) ||
        (s.runtime_config.coding_rate != cfg.coding_rate);
    s.runtime_config = cfg;
    ao_radio_apply_runtime_config(s);
    g_configJustChanged = true;
    rfm95w_start_rx(&s.radio);
    // Same as pending-apply: otherwise initiator stays S60 and the
    // peer's post-apply hail (SET PL) looks like E69 and hops back.
    if (phy_changed) {
        AO_Telemetry_on_radio_phy_applied();
    }
}

void AO_Radio_load_rx_config(const rc::RadioConfig& cfg) {
    RadioAoState& s = g_radioAo.state;
    const uint8_t bw_reg = (cfg.bandwidth_khz >= 500) ? rfm95w::kBw500 :
                           (cfg.bandwidth_khz >= 250) ? rfm95w::kBw250 :
                                                       rfm95w::kBw125;
    // Pending only: the active RX hold and the chip stay on the old
    // settings through the next tx->rx turnaround (same as 3.2).
    rfm95w_stage_pending_rx_settings(&s.radio, bw_reg, cfg.spreading_factor,
                                     cfg.coding_rate,
                                     static_cast<int8_t>(cfg.power_dbm));
}

RadioAoQState AO_Radio_qstate() {
    const RadioAoState& s = g_radioAo.state;
    return radio_ao_next_qstate(s.initialized, s.tx_active,
                                ao_radio_rx_allowed(s),
                                rfm95w_rx_write_pending(&s.radio));
}

const rc::RadioConfig* AO_Radio_get_runtime_config() {
    return &g_radioAo.state.runtime_config;
}

bool AO_Radio_tx_high_power_enabled() {
    return g_radioAo.state.radio.tx_power_allow_20;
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
