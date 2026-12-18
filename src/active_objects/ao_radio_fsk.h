// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Continuous-mode FSK radio bridge for AO_Radio.
// Owns CsTxStream / CsRxSync and static-BSS scratch buffers so AO_Radio never
// allocates large FSK stream state on the 4 KiB QV stack.
#ifndef ROCKETCHIP_AO_RADIO_FSK_H
#define ROCKETCHIP_AO_RADIO_FSK_H

#include <cstddef>
#include <cstdint>

#include "drivers/sx1276_fsk.h"
#include "rocketchip/fsk_catalog_gen.h"
#include "rocketchip/radio_top_edge.h"
#include "starcom/ccsds/cs_stream.h"

namespace rc {

inline constexpr std::size_t kRadioFskMaxTxPltuBytes = 256U;
inline constexpr std::size_t kRadioFskTxOctetsCap = 640U;
inline constexpr std::size_t kRadioFskTxWordsCap = 256U;
inline constexpr std::size_t kRadioFskRxDrainCap = 512U;
inline constexpr std::size_t kRadioFskRxFrameCap = 2056U;
inline constexpr std::uint8_t kRadioFskCarrierHoldTicks = 5U;
inline constexpr std::uint8_t kRadioFskPollMaxFrames = 4U;
inline constexpr std::uint32_t kRadioFskLowRateMaxBps = 4000U;
inline constexpr std::uint32_t kRadioFskLowRateIdleBits = 64U;

inline constexpr std::uint32_t ao_radio_fsk_idle_info_bits(
    std::uint32_t sym_bps) {
    return (sym_bps <= kRadioFskLowRateMaxBps)
        ? kRadioFskLowRateIdleBits
        : kFskDefaultAcqInfoBits;
}

inline constexpr std::uint32_t ao_radio_fsk_frame_air_ms(
    std::uint32_t sym_bps, std::uint16_t pltu_bytes) {
    if (sym_bps == 0U) {
        return 0U;
    }
    const std::uint32_t idle = ao_radio_fsk_idle_info_bits(sym_bps);
    const std::uint32_t syms =
        (static_cast<std::uint32_t>(kFskDefaultPreambleOctets) * 8U) +
        ((idle + (static_cast<std::uint32_t>(pltu_bytes) * 8U) + idle) * 2U);
    return ((syms * 1000U) + (sym_bps - 1U)) / sym_bps;
}

struct RadioFskBridge {
    starcom::ccsds::CsTxStream tx_stream{};
    starcom::ccsds::CsRxSync rx_sync{};
    std::uint8_t tx_idx = kFskHailingCatalogIdx;
    std::uint8_t rx_idx = kFskHailingCatalogIdx;
    std::uint8_t chip_idx = kFskCatalogNoIndex;
    std::uint32_t tx_expected_words = 0U;
    std::uint32_t tx_last_air_us = 0U;
    std::uint32_t rx_overruns = 0U;
    std::uint32_t last_bad_crc_total = 0U;
    std::uint32_t last_poll_crc_errors = 0U;
    std::uint8_t carrier_hold_ticks = 0U;
    bool force_hang = false;
    starcom::ccsds::CsTxAsmMark tx_asm_mark{};
    bool tx_asm_mark_valid = false;
    std::uint64_t last_tx_asm_ref_us = 0ULL;
    std::uint8_t last_tx_asm_fsn = 0U;
    bool last_tx_asm_qos_exp = false;
    bool last_tx_asm_valid = false;
    std::uint8_t tx_pltu_buf[kRadioFskMaxTxPltuBytes] = {};
    std::byte tx_octets[kRadioFskTxOctetsCap] = {};
    std::uint32_t tx_words[kRadioFskTxWordsCap] = {};
    std::uint8_t rx_drain_buf[kRadioFskRxDrainCap] = {};
    std::byte rx_frame_buf[kRadioFskRxFrameCap] = {};
    std::byte rx_pltu_buf[kRadioFskRxFrameCap] = {};
};

using RadioFskPltuCallback = void (*)(void* ctx, const std::uint8_t* pltu,
                                      std::uint16_t len,
                                      std::uint64_t rx_asm_ref_us);

// Map generated FSK catalog row index onto driver configuration (<= 2 dBm).
Sx1276FskConfig ao_radio_fsk_cfg_from_idx(std::uint8_t idx,
                                          std::uint32_t freq_hz = 0U);

// Initialize static-BSS bridge state and CsRxSync in place.
void ao_radio_fsk_bridge_init(RadioFskBridge& b, std::uint8_t tx_idx,
                              std::uint8_t rx_idx);

// Program SX1276 FSK configuration only when chip_idx != target_idx.
bool ao_radio_fsk_ensure_rate(Sx1276Fsk& dev, RadioFskBridge& b,
                              std::uint8_t target_idx, bool for_rx);

// S51: enter continuous OOK unmodulated carrier at b.tx_idx.
bool ao_radio_fsk_start_carrier(Sx1276Fsk& dev, RadioFskBridge& b,
                                std::uint64_t planned_us);

// Serialize one PLTU into a continuous C&S TX turn and arm PIO1+DMA + PIO2 SM3.
bool ao_radio_fsk_start_tx(Sx1276Fsk& dev, RadioFskBridge& b,
                           const std::uint8_t* pltu, std::uint16_t len,
                           bool force_timeout);

// Poll TX completion or PIO2 SM3 autonomous hardware-kill timeout and recover.
Sx1276TxPollResult ao_radio_fsk_poll_tx(Sx1276Fsk& dev, RadioFskBridge& b);

// Sample FSK RX status, drain 2 KiB PIO1 DMA ring, and emit verified PLTUs.
std::uint8_t ao_radio_fsk_poll_rx(Sx1276Fsk& dev, RadioFskBridge& b,
                                  radio_top::ModemSample& sample_out,
                                  RadioFskPltuCallback on_pltu, void* ctx);

}  // namespace rc

#endif  // ROCKETCHIP_AO_RADIO_FSK_H
