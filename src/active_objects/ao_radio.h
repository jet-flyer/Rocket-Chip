// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// AO_Radio — Radio Hardware Active Object
//
// Owns RFM95W radio driver. Protocol-agnostic: receives encoded packets
// via SIG_RADIO_TX, posts raw received bytes via SIG_RADIO_RX.
// tx_active is chip-busy (do not start a second send). COP-P owns retry.
//============================================================================
#ifndef ROCKETCHIP_AO_RADIO_H
#define ROCKETCHIP_AO_RADIO_H

extern "C" {
#include "qp_port.h"
}

#include "rocketchip/radio_config.h"
#include "drivers/rfm95w.h"
#include "active_objects/ao_radio_qstate.h"

extern QActive * const AO_Radio;

// Start AO_Radio. spi_ok: whether SPI bus was initialized successfully.
void AO_Radio_start(uint8_t prio, bool spi_ok);

// CLI access — safe under QV cooperative scheduling (no preemption on Core 0)
struct RadioAoState {
    rfm95w_t           radio;
    bool               tx_active;    // send in flight; RX polled when false
    bool               initialized;
    uint8_t            tx_consec_fail;   // TX failure escalation counter
    uint8_t            tx_bw_mode;       // 0=BW125, 1=BW250, 2=BW500
    int16_t            last_rx_rssi;     // RSSI of last received packet (dBm)
    int8_t             last_rx_snr;      // SNR of last received packet (dB)
    uint32_t           last_rx_ms;       // Timestamp of last valid RX
    uint32_t           rx_count;         // Total valid packets received
    uint32_t           rx_crc_errors;    // CRC failures
    uint16_t           last_rx_seq;      // Last received CCSDS seq counter
    uint32_t           tx_count;         // Total packets sent (vehicle mode)
    uint32_t           relay_count;      // Packets relayed (relay mode)
    uint8_t            link_quality;     // 0=no radio, 1=lost, 2=gap, 3=receiving
    // Mutable current config. Initialized to kDefaultRocketRadioConfig at
    // boot. Survives rfm95w_init() reinit-recovery via
    // ao_radio_apply_runtime_config() — without this, recovery snapped
    // radio back to compile-time defaults.
    rc::RadioConfig    runtime_config;

    // Symmetric-revert: when a config apply
    // happens, `runtime_config` before apply is cached here. `tx_since_apply`
    // counts our own TXes on the new config; if it reaches the revert
    // threshold with no RX from the station, we self-revert to prev_config.
    // Threshold = max(15, ceil(3 * nav_hz)). At nav_hz=10 -> 30 TXes ≈ 3 s.
    // Station's own revert window is SHORTER (max(6, ceil(1.5 * nav_hz)))
    // so the station gives up first visually; vehicle is the final fallback
    // (smell-test A.2 asymmetric revert).
    rc::RadioConfig    prev_config;
    uint32_t           tx_since_apply;   // our-TX count since last apply
    uint32_t           rx_at_apply;      // rx_count snapshot at apply time
    bool               apply_in_progress;// true while waiting for NEW-config RX

    // IVP-T11: boot-time register audit snapshot. Populated once post-init.
    // Values match kAudit*Expected constants when the driver configured the
    // radio correctly. Exposed via cmd_radio_status() so the Batch A gate
    // ("RegInvertIQ=0x27, CRC on, LNA=0x23, CFG3=0x04") is visible via `t`.
    rfm95w_audit_t     boot_audit;
    bool               boot_audit_valid;
};

const RadioAoState* AO_Radio_get_state();

// Debug 'w': packet RSSI/SNR (count, min/mean/max) for chip-CRC-good and
// PayloadCrcErr packets, software CRC-16 failures, carrier frequency.
void AO_Radio_rx_quality_dump();

#if defined(ROCKETCHIP_DEV_MODE)
// Sleep, LoRa init, runtime config, DioMapping from that init, then RX.
// The DIO bench calls this on both roles. Does not start Tx.
bool AO_Radio_restore_lora_rx();
#endif

// True while a send is in flight. Telemetry must not drain a COP-P AD
// that Radio would then be unable to start.
bool AO_Radio_tx_active();

// MAC view from macPhy() (211.0 6.5 / 211.1 T3-3). session_active = MacMode::active.
// 211.1-B-4 §3.2 control variables from the MAC: MODE, DUPLEX, TRANSMIT,
// MODULATION (item 3 phase 3.1). While MODE is active the radio follows
// Table 3-2 (transmitter) and Table 3-3 (receiver). Outside MODE active the
// radio keeps its earlier rule: receiver on, sends allowed.
void AO_Radio_set_controls(const rc::radio_top::Controls& c);
// Receiver evidence and receive counts (modem-neutral ModemSample; rows C2,
// C3) gathered by the radio since the last call. The call clears it.
rc::radio_top::ModemSample AO_Radio_take_modem_sample();

// Stage T IVP-T5.5: queue a pending radio config. Applied by AO_Radio
// after the next TX-poll reports kDone (TxDone IRQ equivalent) — i.e.
// immediately after the ACK packet has physically left the antenna.
// If no TX is outstanding, applied on the next tick.
// A ~200 ms backstop timer guards against TxDone never firing.
// Caller is responsible for validating the config BEFORE calling this.
void AO_Radio_set_pending_config(const rc::RadioConfig& cfg);
// 6-11 receive-wait / revert: retune now. Does not reinit COP-P/MAC.
// Updates both RX and TX holds, then writes the set for the current direction.
void AO_Radio_apply_config_now(const rc::RadioConfig& cfg);

// E63/E64: fill only a pending stored RX settings set. Does not change
// the active RX or TX hold, and does not write the chip. The caller
// keeps receiving on the old settings; both holds switch when the echo
// arrives (AO_Radio_apply_config_now). Live RX retune is step 4.
void AO_Radio_load_rx_config(const rc::RadioConfig& cfg);

RadioAoQState AO_Radio_qstate();

// Stage T IVP-T5.5: read-only access to the AO's current runtime config.
const rc::RadioConfig* AO_Radio_get_runtime_config();

// True when this radio may use the +20 dBm PA code.
bool AO_Radio_tx_high_power_enabled();

// Stage T IVP-T5.5 sub 2f: consume the "config just changed" flag.
// Returns true ONCE after a ao_radio_commit_pending_config or
// ao_radio_revert_to_prev_config, then auto-clears. Telemetry encoder
// reads this to set the kCfgFlagJustChanged bit on the first nav-with-
// config packet after a transition, giving the station explicit UX
// confirmation "yes, THIS packet is from the intentional change".
bool AO_Radio_consume_just_changed();

#if defined(ROCKETCHIP_DEV_MODE)
// Latch the next radio_start_tx send as one forced radio HW timeout.
void AO_Radio_force_next_tx_timeout();
#endif

#endif // ROCKETCHIP_AO_RADIO_H
