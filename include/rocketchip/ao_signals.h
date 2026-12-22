// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// System-wide AO signal catalog. Contiguous from Q_USER_SIG (4).
// FD signals SIG_TICK..SIG_RESET keep their original values.
//
// Convention:
//   - SIG_* prefix for all signals
//   - RcSignal enum for type safety
//   - SIG_AO_MAX sentinel sizes the pub-sub subscriber array
//
// Usage:
//   #include "rocketchip/ao_signals.h"
//   QEvt evt = QEVT_INITIALIZER(rc::SIG_PHASE_CHANGE);
//============================================================================
#ifndef ROCKETCHIP_AO_SIGNALS_H
#define ROCKETCHIP_AO_SIGNALS_H

#include <stddef.h>
#include <stdint.h>
#include <type_traits>

extern "C" {
#include "qp_port.h"
}

namespace rc {

// ============================================================================
// evt_cast<E> — typed downcast of a dispatched QP/C event
//
// QP/C events use first-member composition (`struct E { QEvt super; ... }`), NOT
// inheritance — so the concrete object's address equals its QEvt's address and
// reinterpret_cast is the only valid downcast (static_cast would be ill-formed,
// no base/derived relationship exists). This is the SINGLE audited site for
// JSF AV-182 deviation CAST-2; the static_assert enforces the standard-layout
// precondition the address-equivalence relies on. QP/C++ migration would make
// these compliant inheritance downcasts and retire CAST-2.
// See standards/ACCEPTED_STANDARDS_DEVIATIONS.md (CAST-2).
// ============================================================================
template <typename E>
inline const E* evt_cast(QEvt const* e) {
    static_assert(std::is_standard_layout<E>::value,
                  "QP/C event must be standard-layout (QEvt first member) for first-member downcast");
    static_assert(std::is_same_v<decltype(E::super), QEvt>,
                  "E::super must have type QEvt");
    static_assert(offsetof(E, super) == 0,
                  "QEvt super must be the first member");
    return reinterpret_cast<const E*>(e);
}

// ============================================================================
// RcSignal — system-wide event signal catalog
//
// Flight Director signals (4-13).
// System-wide AO signals start at SIG_MAX (14).
// ============================================================================
enum RcSignal : uint16_t {
    // --- Flight Director signals ---
    SIG_TICK        = Q_USER_SIG,   // 4: 100Hz periodic tick
    SIG_ARM,                         // 5: Arm command (CLI/radio)
    SIG_DISARM,                      // 6: Disarm command
    SIG_LAUNCH,                      // 7: Launch detected (guard)
    SIG_BURNOUT,                     // 8: Motor burnout (guard)
    SIG_APOGEE,                      // 9: Apogee detected (guard)
    SIG_MAIN_DEPLOY,                 // 10: Main chute altitude (guard)
    SIG_LANDING,                     // 11: Landing detected (guard)
    SIG_ABORT,                       // 12: Abort command/guard
    SIG_RESET,                       // 13: Reset to IDLE
    SIG_FD_MAX,                      // 14: FD sentinel (do not use as signal)

    // --- System-wide Active Object signals ---
    //
    // Note on numbering: "removed" comments below are historical context
    // (which signals used to live at which slots). In C++ enums, removed
    // values do NOT create numeric gaps — the next enumerator just takes
    // the next value. Only explicit `= N` reassignments create gaps. The
    // numeric comments on each line reflect the ACTUAL runtime value.
    SIG_SENSOR_DATA = SIG_FD_MAX,   // 14: Sensor snapshot ready (eskf_tick → AOs)
    SIG_PHASE_CHANGE,                // 15: Flight phase transition (FD → Notify, Logger, HealthMon)
    SIG_LED_PATTERN,                 // 16: LED pattern request (Notify → LedEngine)
    SIG_BEACON_ACTIVE,               // 17: FD ABORT timeout → Notify (beacon_auto)
    SIG_PYRO_INTENT = 19,            // 19: Pyro fire intent (FD → Logger)
    SIG_LED_OVERRIDE,                // 20: unused (cal via AO_Notify_post_cal_intent)
    SIG_CLI_COMMAND,                 // 21: CLI → FD, synchronous

    // --- Radio Module ---
    SIG_RADIO_TX,                    // 22: Encoded packet ready for TX (Telem → Radio)
    SIG_RADIO_RX,                    // 23: Raw packet received (Radio → Telem)
    SIG_RADIO_STATUS,                // 24: Link quality update (Radio → Notify)
    SIG_GCS_CMD,                     // 25: Uplink command from GCS (Telem → FD)
    SIG_HEALTH_STATUS,               // 26: Health flags changed (HealthMonitor → Notify, Logger, Telemetry)
    SIG_PYRO_FIRED,                  // 27: Pyro channel fired (FD/PIO → Logger)
    SIG_BEACON_MANUAL,               // 28: findme / GCS beacon (white 2 Hz)

    // --- Runtime radio config ---
    SIG_RADIO_CONFIG_APPLY,          // 29: Apply pending config to SX1276 (Telem → Radio, after TxDone)
    SIG_RADIO_CONFIG_REVERT,         // 30: Reserved: C5 link-loss revert to the hailing channel (planned)
    SIG_RADIO_QUERY_CONFIG,          // 31: Synchronous probe — vehicle reports current config in ACK
    SIG_RADIO_CONFIG_CHANGED,        // 32: Published to notify subscribers that runtime_config mutated

    SIG_AO_MAX                       // 33: Sentinel — pub-sub array size
};

// Live alias — command_handler and ao_flight_director still use this name.
using FlightSignal = RcSignal;

// SIG_MAX retained as enum member for code that assigns it to FlightSignal-typed
// variables (e.g., CommandResult.signal = SIG_MAX). Points to FD sentinel.
static constexpr RcSignal SIG_MAX = SIG_FD_MAX;

// ============================================================================
// Event Structures — typed payloads extending QEvt
//
// Live posts use static or caller QEvt storage. QF_MAX_EPOOL is pre-wired
// but no dynamic event pool is allocated.
// ============================================================================

// Phase transition event (published by Flight Director)
struct PhaseChangeEvt {
    QEvt super;
    uint8_t phase;      // rc::FlightPhase cast to uint8_t
    uint32_t timestamp_ms;
};

// LED pattern request (published by FD, calibration, RX overlay)
struct LedPatternEvt {
    QEvt super;
    uint8_t pattern;    // led_patterns.h codes. Posted by AO_Notify via AO_LedEngine_post_pattern.
    uint8_t bar_level;  // Station synced bar fill level (1..N on >1-LED strips, 0 otherwise).
};

// Sensor data notification (published by eskf_tick bridge)
struct SensorDataEvt {
    QEvt super;
    uint32_t eskf_epoch;  // Which ESKF propagation epoch this represents
};

// Radio TX event — encoded packet ready to transmit
// Static / caller storage. No QP dynamic event pool in this tree.
struct RadioTxEvt {
    QEvt super;
    uint8_t buf[256];    // CCSDS 54B / MAVLink ~140B; matches EncodeResult + FIFO
    uint8_t len;         // SX1276 FIFO is 255B — uint8_t is sufficient.
                         // Callers must clamp len <= sizeof(buf) before memcpy.
};

// Radio RX event — raw packet received from radio
// Static / caller storage. No QP dynamic event pool in this tree.
struct RadioRxEvt {
    QEvt super;
    uint8_t buf[256];    // Raw received bytes (matches TX for symmetry).
    uint8_t len;
    int16_t rssi;        // dBm
    int8_t  snr;         // dB
    int16_t rx_sens_dbm; // Per-packet RX sensitivity floor (dBm, SX1276 Table 8/10)
    uint64_t rx_asm_us;  // Correlated local ingress ASM bit-23 timestamp (0 = none)
};

// Radio link quality status
struct RadioStatusEvt {
    QEvt super;
    uint8_t link_quality;   // 0=no radio, 1=lost, 2=gap, 3=receiving
};

// GCS uplink command [C3-A4]
struct GcsCmdEvt {
    QEvt super;
    uint8_t cmd_type;       // arm, disarm, abort, param, etc.
    uint32_t param;
};

// Health status change (health_monitor_tick detected flag change)
// Primary: 4 subsystems x 2-bit (IMU[1:0], Baro[3:2], ESKF[5:4], GPS[7:6])
// Secondary: 1-bit flags (radio, flash, watchdog, PIO)
struct HealthStatusEvt {
    QEvt super;
    uint8_t primary;        // 2-bit HealthLevel per subsystem
    uint8_t secondary;      // 1-bit HealthSecondary flags
};

// Pyro fired confirmation (FD smart path or PIO backup → Logger)
// Channel and source for diagnostics.
struct PyroFiredEvt {
    QEvt super;
    uint8_t channel;        // 0=drogue, 1=main (matches PyroChannel enum)
    uint8_t source;         // 0=primary (FD-commanded), 1=PIO backup timeout
};

} // namespace rc

#endif // ROCKETCHIP_AO_SIGNALS_H
