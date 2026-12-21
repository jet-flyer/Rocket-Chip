// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Stage 2a: Production PIO1 + DMA Continuous FSK Bitstream Engine & PIO2 SM3 Safety Kill.
//
// Owns PIO1 SM0 (TX DCLK/DATA shifter), SM1 (RX DCLK/DATA sampler),
// finite non-looping TX DMA, 2 KiB circular RX DMA ring with atomic overrun detection,
// PIO1 IRQ0/1 word-boundary timestamps (C6), and mandatory PIO2 SM3 kill arming (K1).

#ifndef ROCKETCHIP_DRIVERS_SX1276_PIO_DMA_H
#define ROCKETCHIP_DRIVERS_SX1276_PIO_DMA_H

#include <cstdint>

namespace rc {

inline constexpr uint32_t kSx1276PioTxSm = 0U;
inline constexpr uint32_t kSx1276PioRxSm = 1U;
inline constexpr uint32_t kSx1276RxRingWords = 512U;
inline constexpr uint32_t kSx1276RxRingBytes = kSx1276RxRingWords * 4U;
inline constexpr uint32_t kSx1276RxRingBits = 11U;  // log2(2048 B)
inline constexpr uint32_t kSx1276MaxTxTurnWords = 1024U;
inline constexpr uint32_t kSx1276RxDmaReloadCount = 0x0FFFFFFFU;
inline constexpr uint32_t kSx1276HighPinThreshold = 32U;
inline constexpr uint8_t kSx1276HighGpioBase = 16U;

struct Sx1276PioPins {
    uint8_t dclk_pin;
    uint8_t data_pin;
    uint8_t rst_pin;
    uint8_t pio_gpio_base;
    bool apply_e9_pullup;
};

enum class Sx1276PioMode : uint8_t {
    kIdle = 0U,
    kTx = 1U,
    kRx = 2U,
};

struct Sx1276WordAnchor {
    uint32_t word_count;
    uint64_t timestamp_us;
};

struct Sx1276RxDrainResult {
    uint32_t bytes_read;
    bool overrun;
};

struct Sx1276PioStats {
    uint32_t tx_slices_started;
    uint32_t tx_words_submitted;
    uint32_t rx_words_drained;
    uint32_t rx_dma_overrun_count;
    uint32_t tx_kill_arm_failures;
};

struct DmaMpuRegionRegs {
    uint32_t bar;
    uint32_t lar;
    bool valid;
};

// Computes RP2350 DMA_MPU BAR/LAR values granting Secure Unprivileged access
// (S=1, P=0, EN=1) across [start_addr, start_addr + byte_len - 1] (32-byte aligned).
DmaMpuRegionRegs sx1276_dma_mpu_region_regs(uintptr_t start_addr,
                                            uint32_t byte_len);

constexpr uint8_t sx1276_pio_gpio_base_for_pins(uint8_t dclk_pin,
                                                uint8_t data_pin) {
    return (dclk_pin >= kSx1276HighPinThreshold ||
            data_pin >= kSx1276HighPinThreshold)
        ? kSx1276HighGpioBase
        : 0U;
}

// Pure MSB-first packing/unpacking between byte streams and 32-bit PIO words.
uint32_t sx1276_pack_bytes_to_pio_words(const uint8_t* bytes, uint32_t byte_len,
                                        uint32_t* words_out, uint32_t max_words,
                                        uint8_t pad_byte = 0x35U);

uint32_t sx1276_unpack_pio_words_to_bytes(const uint32_t* words,
                                          uint32_t word_count,
                                          uint8_t* bytes_out, uint32_t max_bytes);

// Interpolate timestamp of 0-based channel symbol target_symbol_idx from an ISR
// word-boundary anchor (word w ends at symbol w * 32 - 1).
bool sx1276_interpolate_bit_timestamp_us(Sx1276WordAnchor anchor,
                                         uint64_t target_symbol_idx,
                                         uint32_t symbol_rate_bps,
                                         uint64_t* out_us);

// Pure circular 512-word ring consumer with atomic write-vs-read overrun detection.
Sx1276RxDrainResult sx1276_ring_drain_words(const uint32_t* ring,
                                            uint32_t dma_written_words,
                                            uint32_t* read_words_io,
                                            uint32_t* overrun_count_io,
                                            uint8_t* bytes_out,
                                            uint32_t max_bytes);

// Hardware / board pin configuration helpers.
Sx1276PioPins sx1276_pio_default_pins();
bool sx1276_pio_init(const Sx1276PioPins& pins);
void sx1276_pio_deinit();
bool sx1276_pio_is_initialized();

// Continuous TX lifecycle: always arms PIO2 SM3 kill before PIO1/DMA TX entry.
bool sx1276_pio_tx_start(const uint32_t* words, uint32_t word_count,
                         uint32_t planned_turn_ms, int8_t power_dbm,
                         uint32_t symbol_rate_bps);
bool sx1276_pio_tx_feed_slice(const uint32_t* words, uint32_t word_count);
bool sx1276_pio_tx_is_busy();
void sx1276_pio_tx_stop(bool disarm_kill = true);

// Continuous RX lifecycle: circular 2 KiB DMA ring intoCsRxSync octets.
bool sx1276_pio_rx_start(uint32_t symbol_rate_bps);
void sx1276_pio_rx_stop();
Sx1276RxDrainResult sx1276_pio_rx_drain(uint8_t* bytes_out, uint32_t max_bytes);

// Tear-free word-boundary timestamp anchors & state accessors.
Sx1276WordAnchor sx1276_pio_tx_anchor();
Sx1276WordAnchor sx1276_pio_rx_anchor();
uint32_t sx1276_pio_rx_read_words();
Sx1276PioMode sx1276_pio_mode();
Sx1276PioStats sx1276_pio_stats();

#ifdef ROCKETCHIP_HOST_TEST
void sx1276_pio_test_reset();
void sx1276_pio_test_push_rx_words(const uint32_t* words, uint32_t count,
                                   uint64_t end_timestamp_us);
void sx1276_pio_test_advance_tx_words(uint32_t delta_words,
                                      uint64_t end_timestamp_us);
void sx1276_pio_test_tx_dma_complete();
bool sx1276_pio_test_dio2_is_output();
#endif

}  // namespace rc

#endif  // ROCKETCHIP_DRIVERS_SX1276_PIO_DMA_H
