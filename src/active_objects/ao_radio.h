// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// AO_Radio — Radio Hardware Active Object
//
// Owns SX1276 radio driver. Protocol-agnostic: receives encoded packets
// via SIG_RADIO_TX, posts raw received bytes via SIG_RADIO_RX.
// tx_active is chip-busy (do not start a second send). COP-P owns retry.
//============================================================================
#ifndef ROCKETCHIP_AO_RADIO_H
#define ROCKETCHIP_AO_RADIO_H

extern "C" {
#include "qp_port.h"
}

#include "rocketchip/radio_config.h"
#include "drivers/sx1276_fsk.h"
#include "drivers/sx1276_lora.h"
#include "active_objects/ao_radio_qstate.h"

extern QActive * const AO_Radio;

// Start AO_Radio. spi_ok: whether SPI bus was initialized successfully.
void AO_Radio_start(uint8_t prio, bool spi_ok);

// CLI access — safe under QV cooperative scheduling (no preemption on Core 0)
struct RadioAoState {
    Sx1276LoRa         radio;
    Sx1276Fsk          fsk;
    Sx1276Modem        active_modem;
    uint8_t            fsk_tx_idx;
    uint8_t            fsk_rx_idx;
    uint32_t           fsk_rx_overruns;
    bool               fsk_stream_locked;
    bool               tx_active;    // send in flight; RX polled when false
    bool               initialized;
    uint8_t            tx_consec_fail;   // TX failure escalation counter
    uint8_t            tx_bw_mode;       // 0=BW125, 1=BW250, 2=BW500
    int16_t            last_rx_rssi;     // RSSI of last received packet (dBm)
    int8_t             last_rx_snr;      // SNR of last received packet (dB)
    int32_t            last_rx_fei_raw;
    int32_t            last_rx_fei_hz;
    int32_t            last_rx_fei_ppm_x10;
    bool               last_rx_fei_valid;
    uint32_t           last_rx_ms;       // Timestamp of last valid RX
    uint32_t           rx_count;         // Total valid packets received
    uint32_t           rx_crc_errors;    // CRC failures
    uint16_t           last_rx_seq;      // Last received CCSDS seq counter
    uint32_t           tx_count;         // Total packets sent (vehicle mode)
    uint32_t           relay_count;      // Packets relayed (relay mode)
    uint8_t            link_quality;     // 0=no radio, 1=lost, 2=gap, 3=receiving
    // Mutable current config. Initialized to kDefaultRocketRadioConfig at
    // boot. Survives sx1276_lora_init() reinit-recovery via
    // ao_radio_apply_runtime_config() — without this, recovery snapped
    // radio back to compile-time defaults.
    rc::RadioConfig    runtime_config;

    // IVP-T11: boot-time register audit snapshot. Populated once post-init.
    // Values match kAudit*Expected constants when the driver configured the
    // radio correctly. Exposed via cmd_radio_status() so the Batch A gate
    // ("RegInvertIQ=0x27, CRC on, LNA=0x23, CFG3=0x04") is visible via `t`.
    Sx1276Audit        boot_audit;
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

// True while a send is in flight or held. Telemetry must not drain a COP-P AD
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

// Event-driven runtime radio config request (handled in AO_Radio QEP states).
// Updates both RX and TX holds via radio_ao_retune (deferred across active TX).
// Caller is responsible for validating the config BEFORE calling this.
void AO_Radio_request_config(const rc::RadioConfig& cfg);
void AO_Radio_request_fsk_config(uint8_t tx_idx, uint8_t rx_idx);

// E63/E64: write the active RX hold for the next start_rx turnaround while
// keeping the active TX hold untouched until E68 (AO_Radio_apply_config_now).
void AO_Radio_load_rx_config(const rc::RadioConfig& cfg);
void AO_Radio_load_fsk_rx_config(uint8_t rx_idx);

RadioAoQState AO_Radio_qstate();
Sx1276Modem AO_Radio_active_modem();
uint16_t AO_Radio_max_frame_length();

// Stage T IVP-T5.5: read-only access to the AO's current runtime config.
const rc::RadioConfig* AO_Radio_get_runtime_config();

// True when this radio may use the +20 dBm PA code.
bool AO_Radio_tx_high_power_enabled();

// Stage T IVP-T5.5 sub 2f: consume the "config just changed" flag.
// Returns true ONCE after a ao_radio_commit_pending_config, then
// auto-clears. Telemetry encoder
// reads this to set the kCfgFlagJustChanged bit on the first nav-with-
// config packet after a transition, giving the station explicit UX
// confirmation "yes, THIS packet is from the intentional change".
bool AO_Radio_consume_just_changed();

#if defined(ROCKETCHIP_DEV_MODE)
// Latch the next radio_start_tx send as one forced radio HW timeout.
void AO_Radio_force_next_tx_timeout();
// Suppress TX starts briefly to exercise K3 fade ride-out without losing link.
void AO_Radio_inject_brief_fade_ms(uint32_t duration_ms);
#endif

#endif // ROCKETCHIP_AO_RADIO_H
