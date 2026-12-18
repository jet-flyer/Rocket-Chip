// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Stage 4a: Per-(rate, BT/RxBw) SX1276 FSK modem propagation delay table &
// Type 2 SPDU deterministic Send Side Delay helpers (211.0-B-6 §5.2.3, §5.4).

#ifndef ROCKETCHIP_FSK_TIME_CAL_H
#define ROCKETCHIP_FSK_TIME_CAL_H

#include <cstdint>

#include "rocketchip/fsk_catalog_gen.h"

namespace rc {

struct FskModemDelayCal {
    uint32_t tx_delay_us;  // PIO1 DIO2 transition -> TX antenna reference point
    uint32_t rx_delay_us;  // RX antenna reference point -> PIO1 DIO1/DIO2 sample
};

// SX1276 BT=0.5 Gaussian TX shaping (~1.5 sym) + RX channel/demod/bit-sync (empirically calibrated).
inline constexpr FskModemDelayCal kFskModemDelayTable[kFskCatalogSize] = {
    {  750U,  832U },  // idx 0:   2 ksym/s (empirically calibrated)
    {  375U,  455U },  // idx 1:   4 ksym/s
    {  188U,  284U },  // idx 2:   8 ksym/s (empirically calibrated)
    {   94U,  174U },  // idx 3:  16 ksym/s
    {   47U,  121U },  // idx 4:  32 ksym/s (hail, verified ~6 us)
    {   23U,   67U },  // idx 5:  64 ksym/s (verified ~6 us)
    {   12U,   39U },  // idx 6: 128 ksym/s (verified ~6 us)
    {    6U,   26U },  // idx 7: 256 ksym/s (verified ~6 us)
};

inline constexpr uint32_t fsk_tx_modem_delay_us(uint8_t idx) {
    return (idx < kFskCatalogSize) ? kFskModemDelayTable[idx].tx_delay_us
                                   : kFskModemDelayTable[kFskHailingCatalogIdx].tx_delay_us;
}

inline constexpr uint32_t fsk_rx_modem_delay_us(uint8_t idx) {
    return (idx < kFskCatalogSize) ? kFskModemDelayTable[idx].rx_delay_us
                                   : kFskModemDelayTable[kFskHailingCatalogIdx].rx_delay_us;
}

// Channel symbol duration from TX stream start to trailing edge of ASM bit 23.
// K=7 r=1/2 emits 2 channel symbols per info bit; trailing coded edge of bit 23
// is at 0-based symbol index (pre_syms + acq_bits*mult + 47) -> 48th coded ASM symbol.
inline constexpr uint32_t fsk_expected_pre_asm_air_us(uint8_t idx,
                                                      uint16_t pre_octets,
                                                      uint32_t idle_info_bits,
                                                      bool conv_coded) {
    const uint8_t safe_idx = (idx < kFskCatalogSize) ? idx : kFskHailingCatalogIdx;
    const uint64_t rate = kFskCatalogTable[safe_idx].symbol_rate_bps;
    if (rate == 0U) {
        return 0U;
    }
    const uint64_t mult = conv_coded ? 2ULL : 1ULL;
    const uint64_t pre_syms = static_cast<uint64_t>(pre_octets) * 8ULL;
    const uint64_t acq_syms = static_cast<uint64_t>(idle_info_bits) * mult;
    const uint64_t asm_syms = 24ULL * mult;
    const uint64_t raw_syms = pre_syms + acq_syms + asm_syms;
    const uint64_t total_syms = (raw_syms > 0ULL) ? (raw_syms - 1ULL) : 0ULL;
    return static_cast<uint32_t>(((total_syms * 1000000ULL) + (rate / 2ULL)) / rate);
}

}  // namespace rc

#endif  // ROCKETCHIP_FSK_TIME_CAL_H
