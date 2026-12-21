// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Stage 2a: Production PIO1 + DMA Continuous FSK Bitstream Engine & PIO2 SM3 Safety Kill.

#include "drivers/sx1276_pio_dma.h"

#include "safety/rf_tx_kill.h"

#ifndef ROCKETCHIP_HOST_TEST
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/regs/dma.h"
#include "hardware/sync.h"
#include "pico/time.h"
#include "rocketchip/board.h"
#include "sx1276_fsk_bitstream.pio.h"
#endif

namespace rc {

namespace {

constexpr uint32_t kBitsPerWord = 32U;
constexpr uint32_t kBytesPerWord = 4U;
constexpr uint32_t kUsPerSec = 1000000U;
constexpr uint32_t kRxRingMask = kSx1276RxRingWords - 1U;
constexpr uint32_t kTxIrqFlag = 0U;
constexpr uint32_t kRxIrqFlag = 1U;
constexpr uint32_t kDmaMpuAddrMask = ~0x1FU;
constexpr uint32_t kDmaMpuLarSecUnprivEn = 0x05U;  // S=1, P=0, EN=1
constexpr uint32_t kDmaMpuRegionPioFifo = 0U;
constexpr uint32_t kDmaMpuRegionRxRing = 1U;
constexpr uint32_t kDmaMpuRegionTxBuf = 2U;
constexpr uint32_t kPioFifoSpanBytes = 8U * sizeof(uint32_t);  // txf[0..3]+rxf[0..3]

struct PioDmaState {
    bool initialized = false;
    Sx1276PioPins pins{};
    Sx1276PioMode mode = Sx1276PioMode::kIdle;
    Sx1276PioStats stats{};

    int tx_dma = -1;
    int rx_dma = -1;
    uint32_t tx_off = 0U;
    uint32_t rx_off = 0U;

    uint32_t rx_read_words = 0U;
    volatile uint32_t tx_words_shifted = 0U;
    volatile uint64_t tx_last_word_us = 0ULL;
    volatile uint32_t rx_words_pushed = 0U;
    volatile uint64_t rx_last_word_us = 0ULL;

#ifdef ROCKETCHIP_HOST_TEST
    uint32_t mock_rx_written_words = 0U;
    bool mock_tx_busy = false;
    bool mock_dio2_output = false;
#endif
};

alignas(kSx1276RxRingBytes) uint32_t g_rxRing[kSx1276RxRingWords] = {};
PioDmaState g_pio{};

#ifndef ROCKETCHIP_HOST_TEST
void __isr sx1276_pio1_irq0_isr() {
    const uint64_t now_us = time_us_64();
    if (pio_interrupt_get(pio1, kTxIrqFlag)) {
        pio_interrupt_clear(pio1, kTxIrqFlag);
        g_pio.tx_words_shifted = g_pio.tx_words_shifted + 1U;
        g_pio.tx_last_word_us = now_us;
    }
    if (pio_interrupt_get(pio1, kRxIrqFlag)) {
        pio_interrupt_clear(pio1, kRxIrqFlag);
        g_pio.rx_words_pushed = g_pio.rx_words_pushed + 1U;
        g_pio.rx_last_word_us = now_us;
    }
}

void park_dio_inputs(const Sx1276PioPins& pins) {
    const uint8_t pin_list[2] = {pins.dclk_pin, pins.data_pin};
    for (uint8_t pin : pin_list) {
        gpio_init(pin);
        gpio_set_function(pin, GPIO_FUNC_SIO);
        gpio_set_dir(pin, GPIO_IN);
        if (pins.apply_e9_pullup) {
            gpio_pull_up(pin);
        } else {
            gpio_disable_pulls(pin);
        }
    }
}

uint32_t hw_rx_dma_written_words() {
    const uint32_t remaining = dma_hw->ch[g_pio.rx_dma].transfer_count;
    return kSx1276RxDmaReloadCount - remaining;
}

void dma_mpu_set_region(uint32_t idx, uintptr_t start_addr, uint32_t byte_len) {
    const DmaMpuRegionRegs regs = sx1276_dma_mpu_region_regs(start_addr, byte_len);
    dma_hw->mpu_region[idx].lar = 0U;
    if (regs.valid) {
        dma_hw->mpu_region[idx].bar = regs.bar;
        dma_hw->mpu_region[idx].lar = regs.lar;
    }
}

void dma_mpu_setup_channels(int tx_ch, int rx_ch) {
    // Uncovered addresses require Secure Privileged (unaffected SDK channels).
    dma_hw->mpu_ctrl = DMA_MPU_CTRL_S_BITS | DMA_MPU_CTRL_P_BITS;
    dma_mpu_set_region(kDmaMpuRegionPioFifo,
                       reinterpret_cast<uintptr_t>(&pio1->txf[0]),
                       kPioFifoSpanBytes);
    dma_mpu_set_region(kDmaMpuRegionRxRing,
                       reinterpret_cast<uintptr_t>(g_rxRing),
                       kSx1276RxRingBytes);
    dma_hw->mpu_region[kDmaMpuRegionTxBuf].lar = 0U;

    // Must run before any dma_channel_configure(), which latches SECCFG.LOCK=1.
    const int channels[2] = {tx_ch, rx_ch};
    for (int ch : channels) {
        if (ch >= 0) {
            const uint32_t u = static_cast<uint32_t>(ch);
            if ((dma_hw->seccfg_ch[u] & DMA_SECCFG_CH0_LOCK_BITS) == 0U) {
                dma_hw->seccfg_ch[u] = DMA_SECCFG_CH0_S_BITS;  // S=1, P=0
            }
        }
    }
    __dsb();
}

bool start_tx_dma_linear(const uint32_t* words, uint32_t word_count) {
    dma_mpu_set_region(kDmaMpuRegionTxBuf,
                       reinterpret_cast<uintptr_t>(words),
                       word_count * kBytesPerWord);
    __dsb();
    dma_channel_config cfg = dma_channel_get_default_config(
        static_cast<uint>(g_pio.tx_dma));
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&cfg, true);
    channel_config_set_write_increment(&cfg, false);
    channel_config_set_dreq(&cfg, pio_get_dreq(pio1, kSx1276PioTxSm, true));
    dma_channel_configure(static_cast<uint>(g_pio.tx_dma), &cfg,
                          &pio1->txf[kSx1276PioTxSm], words, word_count, true);
    return true;
}

void hw_release_resources() {
    irq_set_enabled(PIO1_IRQ_0, false);
    irq_remove_handler(PIO1_IRQ_0, sx1276_pio1_irq0_isr);
    pio_set_irq0_source_enabled(pio1, pis_interrupt0, false);
    pio_set_irq0_source_enabled(pio1, pis_interrupt1, false);
    if (g_pio.tx_dma >= 0) {
        // RP2350-E5 (rp2350-datasheet.pdf §D.4.1, PDF p. 1365): clear EN and
        // CHAIN_TO before aborting via SDK dma_channel_cleanup().
        dma_channel_cleanup(static_cast<uint>(g_pio.tx_dma));
        dma_channel_unclaim(static_cast<uint>(g_pio.tx_dma));
        g_pio.tx_dma = -1;
    }
    if (g_pio.rx_dma >= 0) {
        dma_channel_cleanup(static_cast<uint>(g_pio.rx_dma));
        dma_channel_unclaim(static_cast<uint>(g_pio.rx_dma));
        g_pio.rx_dma = -1;
    }
    dma_hw->mpu_region[kDmaMpuRegionTxBuf].lar = 0U;
    dma_hw->mpu_region[kDmaMpuRegionRxRing].lar = 0U;
    dma_hw->mpu_region[kDmaMpuRegionPioFifo].lar = 0U;
    pio_sm_unclaim(pio1, kSx1276PioTxSm);
    pio_sm_unclaim(pio1, kSx1276PioRxSm);
    pio_clear_instruction_memory(pio1);
}
#endif

}  // namespace

DmaMpuRegionRegs sx1276_dma_mpu_region_regs(uintptr_t start_addr,
                                            uint32_t byte_len) {
    if (byte_len == 0U) {
        return DmaMpuRegionRegs{0U, 0U, false};
    }
    const uint64_t start64 = static_cast<uint64_t>(start_addr);
    if constexpr (sizeof(uintptr_t) > 4U) {
        if (start64 > 0xFFFFFFFFULL) {
            return DmaMpuRegionRegs{0U, 0U, false};
        }
    }
    const uint64_t end_addr = start64 + static_cast<uint64_t>(byte_len) - 1ULL;
    if (end_addr > 0xFFFFFFFFULL) {
        return DmaMpuRegionRegs{0U, 0U, false};
    }
    const uint32_t bar = static_cast<uint32_t>(start_addr) & kDmaMpuAddrMask;
    const uint32_t end_aligned = static_cast<uint32_t>(end_addr) & kDmaMpuAddrMask;
    return DmaMpuRegionRegs{bar, end_aligned | kDmaMpuLarSecUnprivEn, true};
}

uint32_t sx1276_pack_bytes_to_pio_words(const uint8_t* bytes, uint32_t byte_len,
                                        uint32_t* words_out, uint32_t max_words,
                                        uint8_t pad_byte) {
    if (bytes == nullptr || words_out == nullptr || byte_len == 0U) {
        return 0U;
    }
    const uint32_t needed = (byte_len + (kBytesPerWord - 1U)) / kBytesPerWord;
    if (needed > max_words) {
        return 0U;
    }
    for (uint32_t w = 0U; w < needed; ++w) {
        uint32_t word = 0U;
        for (uint32_t b = 0U; b < kBytesPerWord; ++b) {
            const uint32_t idx = (w * kBytesPerWord) + b;
            const uint8_t oct = (idx < byte_len) ? bytes[idx] : pad_byte;
            word = (word << 8U) | static_cast<uint32_t>(oct);
        }
        words_out[w] = word;
    }
    return needed;
}

uint32_t sx1276_unpack_pio_words_to_bytes(const uint32_t* words,
                                          uint32_t word_count,
                                          uint8_t* bytes_out, uint32_t max_bytes) {
    if (words == nullptr || bytes_out == nullptr || word_count == 0U) {
        return 0U;
    }
    const uint32_t avail_words = max_bytes / kBytesPerWord;
    const uint32_t nwords = (word_count < avail_words) ? word_count : avail_words;
    for (uint32_t w = 0U; w < nwords; ++w) {
        const uint32_t word = words[w];
        const uint32_t base = w * kBytesPerWord;
        bytes_out[base + 0U] = static_cast<uint8_t>((word >> 24U) & 0xFFU);
        bytes_out[base + 1U] = static_cast<uint8_t>((word >> 16U) & 0xFFU);
        bytes_out[base + 2U] = static_cast<uint8_t>((word >> 8U) & 0xFFU);
        bytes_out[base + 3U] = static_cast<uint8_t>(word & 0xFFU);
    }
    return nwords * kBytesPerWord;
}

bool sx1276_interpolate_bit_timestamp_us(Sx1276WordAnchor anchor,
                                         uint64_t target_symbol_idx,
                                         uint32_t symbol_rate_bps,
                                         uint64_t* out_us) {
    if (anchor.word_count == 0U || symbol_rate_bps == 0U || out_us == nullptr) {
        return false;
    }
    const uint64_t anchor_sym =
        (static_cast<uint64_t>(anchor.word_count) * kBitsPerWord) - 1ULL;
    const uint64_t rate = static_cast<uint64_t>(symbol_rate_bps);
    if (target_symbol_idx <= anchor_sym) {
        const uint64_t diff_syms = anchor_sym - target_symbol_idx;
        const uint64_t delta_us =
            ((diff_syms * kUsPerSec) + (rate / 2ULL)) / rate;
        *out_us = (anchor.timestamp_us >= delta_us)
            ? (anchor.timestamp_us - delta_us)
            : 0ULL;
        return true;
    }
    const uint64_t diff_syms = target_symbol_idx - anchor_sym;
    const uint64_t delta_us = ((diff_syms * kUsPerSec) + (rate / 2ULL)) / rate;
    *out_us = anchor.timestamp_us + delta_us;
    return true;
}

Sx1276RxDrainResult sx1276_ring_drain_words(const uint32_t* ring,
                                            uint32_t dma_written_words,
                                            uint32_t* read_words_io,
                                            uint32_t* overrun_count_io,
                                            uint8_t* bytes_out,
                                            uint32_t max_bytes) {
    Sx1276RxDrainResult res{0U, false};
    if (ring == nullptr || read_words_io == nullptr || bytes_out == nullptr) {
        return res;
    }
    const uint32_t pending = dma_written_words - *read_words_io;
    if (pending > kSx1276RxRingWords) {
        if (overrun_count_io != nullptr) {
            ++(*overrun_count_io);
        }
        *read_words_io = dma_written_words;
        res.overrun = true;
        return res;
    }
    const uint32_t cap_words = max_bytes / kBytesPerWord;
    const uint32_t take_words = (pending < cap_words) ? pending : cap_words;
    for (uint32_t i = 0U; i < take_words; ++i) {
        const uint32_t word = ring[(*read_words_io + i) & kRxRingMask];
        const uint32_t base = i * kBytesPerWord;
        bytes_out[base + 0U] = static_cast<uint8_t>((word >> 24U) & 0xFFU);
        bytes_out[base + 1U] = static_cast<uint8_t>((word >> 16U) & 0xFFU);
        bytes_out[base + 2U] = static_cast<uint8_t>((word >> 8U) & 0xFFU);
        bytes_out[base + 3U] = static_cast<uint8_t>(word & 0xFFU);
    }
    *read_words_io += take_words;
    res.bytes_read = take_words * kBytesPerWord;
    return res;
}

Sx1276PioPins sx1276_pio_default_pins() {
#ifdef ROCKETCHIP_HOST_TEST
    return Sx1276PioPins{26U, 27U, 11U, 0U, true};
#else
    return Sx1276PioPins{
        board::kRadioDio1Pin,
        board::kRadioDio2Pin,
        board::kRadioRstPin,
        sx1276_pio_gpio_base_for_pins(board::kRadioDio1Pin,
                                      board::kRadioDio2Pin),
        true,
    };
#endif
}

bool sx1276_pio_init(const Sx1276PioPins& pins) {
    if (g_pio.initialized) {
        return true;
    }
    if (!rf_tx_kill_is_initialized() && !rf_tx_kill_init(pins.rst_pin)) {
        return false;
    }
    g_pio = PioDmaState{};
    g_pio.pins = pins;
#ifndef ROCKETCHIP_HOST_TEST
    pio_clear_instruction_memory(pio1);
    pio_set_gpio_base(pio1, pins.pio_gpio_base);
    pio_sm_claim(pio1, kSx1276PioTxSm);
    pio_sm_claim(pio1, kSx1276PioRxSm);
    g_pio.tx_off = pio_add_program(pio1, &sx1276_fsk_tx_program);
    g_pio.rx_off = pio_add_program(pio1, &sx1276_fsk_rx_program);
    g_pio.tx_dma = dma_claim_unused_channel(true);
    g_pio.rx_dma = dma_claim_unused_channel(true);
    dma_mpu_setup_channels(g_pio.tx_dma, g_pio.rx_dma);
    pio_interrupt_clear(pio1, kTxIrqFlag);
    pio_interrupt_clear(pio1, kRxIrqFlag);
    pio_set_irq0_source_enabled(pio1, pis_interrupt0, true);
    pio_set_irq0_source_enabled(pio1, pis_interrupt1, true);
    irq_set_exclusive_handler(PIO1_IRQ_0, sx1276_pio1_irq0_isr);
    irq_set_enabled(PIO1_IRQ_0, true);
    park_dio_inputs(pins);
#else
    g_pio.tx_dma = 0;
    g_pio.rx_dma = 1;
#endif
    g_pio.initialized = true;
    return true;
}

void sx1276_pio_deinit() {
    if (!g_pio.initialized) {
        return;
    }
    sx1276_pio_tx_stop(true);
    sx1276_pio_rx_stop();
#ifndef ROCKETCHIP_HOST_TEST
    park_dio_inputs(g_pio.pins);
    hw_release_resources();
#endif
    g_pio = PioDmaState{};
}

bool sx1276_pio_is_initialized() {
    return g_pio.initialized;
}

bool sx1276_pio_tx_start(const uint32_t* words, uint32_t word_count,
                         uint32_t planned_turn_ms, int8_t power_dbm,
                         uint32_t symbol_rate_bps) {
    if (!g_pio.initialized || words == nullptr || word_count == 0U ||
        word_count > kSx1276MaxTxTurnWords || symbol_rate_bps == 0U) {
        return false;
    }
    if (g_pio.mode == Sx1276PioMode::kRx) {
        sx1276_pio_rx_stop();
    } else if (g_pio.mode == Sx1276PioMode::kTx) {
        sx1276_pio_tx_stop(true);
    }
    if (!rf_tx_kill_arm(planned_turn_ms, power_dbm)) {
        ++g_pio.stats.tx_kill_arm_failures;
        return false;
    }
    g_pio.tx_words_shifted = 0U;
    g_pio.tx_last_word_us = 0ULL;
    g_pio.mode = Sx1276PioMode::kTx;
    ++g_pio.stats.tx_slices_started;
    g_pio.stats.tx_words_submitted += word_count;
#ifndef ROCKETCHIP_HOST_TEST
    pio_interrupt_clear(pio1, kTxIrqFlag);
    sx1276_fsk_tx_program_init(pio1, kSx1276PioTxSm, g_pio.tx_off,
                               g_pio.pins.dclk_pin, g_pio.pins.data_pin,
                               g_pio.pins.apply_e9_pullup);
    pio_sm_clear_fifos(pio1, kSx1276PioTxSm);
    start_tx_dma_linear(words, word_count);
    pio_sm_set_enabled(pio1, kSx1276PioTxSm, true);
#else
    g_pio.mock_tx_busy = true;
    g_pio.mock_dio2_output = true;
#endif
    return true;
}

bool sx1276_pio_tx_feed_slice(const uint32_t* words, uint32_t word_count) {
    if (!g_pio.initialized || g_pio.mode != Sx1276PioMode::kTx ||
        words == nullptr || word_count == 0U ||
        word_count > kSx1276MaxTxTurnWords || !rf_tx_kill_is_armed()) {
        return false;
    }
#ifndef ROCKETCHIP_HOST_TEST
    if (dma_channel_is_busy(static_cast<uint>(g_pio.tx_dma))) {
        return false;
    }
    start_tx_dma_linear(words, word_count);
#else
    if (g_pio.mock_tx_busy) {
        return false;
    }
    g_pio.mock_tx_busy = true;
#endif
    ++g_pio.stats.tx_slices_started;
    g_pio.stats.tx_words_submitted += word_count;
    return true;
}

bool sx1276_pio_tx_is_busy() {
    if (!g_pio.initialized || g_pio.mode != Sx1276PioMode::kTx) {
        return false;
    }
#ifndef ROCKETCHIP_HOST_TEST
    return dma_channel_is_busy(static_cast<uint>(g_pio.tx_dma)) ||
        !pio_sm_is_tx_fifo_empty(pio1, kSx1276PioTxSm);
#else
    return g_pio.mock_tx_busy;
#endif
}

void sx1276_pio_tx_stop(bool disarm_kill) {
    if (!g_pio.initialized) {
        return;
    }
#ifndef ROCKETCHIP_HOST_TEST
    if (g_pio.tx_dma >= 0) {
        // RP2350-E5 (rp2350-datasheet.pdf §D.4.1, PDF p. 1365).
        dma_channel_cleanup(static_cast<uint>(g_pio.tx_dma));
    }
    dma_hw->mpu_region[kDmaMpuRegionTxBuf].lar = 0U;
    pio_sm_set_enabled(pio1, kSx1276PioTxSm, false);
    pio_sm_clear_fifos(pio1, kSx1276PioTxSm);
    park_dio_inputs(g_pio.pins);
#else
    g_pio.mock_tx_busy = false;
    g_pio.mock_dio2_output = false;
#endif
    if (g_pio.mode == Sx1276PioMode::kTx) {
        g_pio.mode = Sx1276PioMode::kIdle;
    }
    if (disarm_kill) {
        rf_tx_kill_disarm();
    }
}

bool sx1276_pio_rx_start(uint32_t symbol_rate_bps) {
    if (!g_pio.initialized || symbol_rate_bps == 0U) {
        return false;
    }
    if (g_pio.mode == Sx1276PioMode::kTx) {
        sx1276_pio_tx_stop(true);
    } else if (g_pio.mode == Sx1276PioMode::kRx) {
        sx1276_pio_rx_stop();
    }
    g_pio.rx_read_words = 0U;
    g_pio.rx_words_pushed = 0U;
    g_pio.rx_last_word_us = 0ULL;
    g_pio.mode = Sx1276PioMode::kRx;
#ifndef ROCKETCHIP_HOST_TEST
    pio_interrupt_clear(pio1, kRxIrqFlag);
    sx1276_fsk_rx_program_init(pio1, kSx1276PioRxSm, g_pio.rx_off,
                               g_pio.pins.dclk_pin, g_pio.pins.data_pin,
                               g_pio.pins.apply_e9_pullup);
    pio_sm_clear_fifos(pio1, kSx1276PioRxSm);
    dma_channel_config cfg = dma_channel_get_default_config(
        static_cast<uint>(g_pio.rx_dma));
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&cfg, false);
    channel_config_set_write_increment(&cfg, true);
    channel_config_set_ring(&cfg, true, kSx1276RxRingBits);
    channel_config_set_dreq(&cfg, pio_get_dreq(pio1, kSx1276PioRxSm, false));
    dma_channel_configure(static_cast<uint>(g_pio.rx_dma), &cfg, g_rxRing,
                          &pio1->rxf[kSx1276PioRxSm],
                          kSx1276RxDmaReloadCount, true);
    pio_sm_set_enabled(pio1, kSx1276PioRxSm, true);
#else
    g_pio.mock_rx_written_words = 0U;
    g_pio.mock_dio2_output = false;
#endif
    return true;
}

void sx1276_pio_rx_stop() {
    if (!g_pio.initialized) {
        return;
    }
#ifndef ROCKETCHIP_HOST_TEST
    if (g_pio.rx_dma >= 0) {
        // RP2350-E5 (rp2350-datasheet.pdf §D.4.1, PDF p. 1365).
        dma_channel_cleanup(static_cast<uint>(g_pio.rx_dma));
    }
    pio_sm_set_enabled(pio1, kSx1276PioRxSm, false);
    pio_sm_clear_fifos(pio1, kSx1276PioRxSm);
    park_dio_inputs(g_pio.pins);
#endif
    if (g_pio.mode == Sx1276PioMode::kRx) {
        g_pio.mode = Sx1276PioMode::kIdle;
    }
}

Sx1276RxDrainResult sx1276_pio_rx_drain(uint8_t* bytes_out, uint32_t max_bytes) {
    if (!g_pio.initialized) {
        return Sx1276RxDrainResult{0U, false};
    }
#ifndef ROCKETCHIP_HOST_TEST
    const uint32_t written = hw_rx_dma_written_words();
#else
    const uint32_t written = g_pio.mock_rx_written_words;
#endif
    const Sx1276RxDrainResult res = sx1276_ring_drain_words(
        g_rxRing, written, &g_pio.rx_read_words,
        &g_pio.stats.rx_dma_overrun_count, bytes_out, max_bytes);
    g_pio.stats.rx_words_drained += res.bytes_read / kBytesPerWord;
    return res;
}

Sx1276WordAnchor sx1276_pio_tx_anchor() {
#ifndef ROCKETCHIP_HOST_TEST
    const uint32_t irq_state = save_and_disable_interrupts();
    const Sx1276WordAnchor a{g_pio.tx_words_shifted, g_pio.tx_last_word_us};
    restore_interrupts(irq_state);
    return a;
#else
    return Sx1276WordAnchor{g_pio.tx_words_shifted, g_pio.tx_last_word_us};
#endif
}

Sx1276WordAnchor sx1276_pio_rx_anchor() {
#ifndef ROCKETCHIP_HOST_TEST
    const uint32_t irq_state = save_and_disable_interrupts();
    const Sx1276WordAnchor a{g_pio.rx_words_pushed, g_pio.rx_last_word_us};
    restore_interrupts(irq_state);
    return a;
#else
    return Sx1276WordAnchor{g_pio.rx_words_pushed, g_pio.rx_last_word_us};
#endif
}

uint32_t sx1276_pio_rx_read_words() {
    return g_pio.rx_read_words;
}

Sx1276PioMode sx1276_pio_mode() {
    return g_pio.mode;
}

Sx1276PioStats sx1276_pio_stats() {
    return g_pio.stats;
}

#ifdef ROCKETCHIP_HOST_TEST
void sx1276_pio_test_reset() {
    g_pio = PioDmaState{};
    for (uint32_t& w : g_rxRing) {
        w = 0U;
    }
    rf_tx_kill_test_reset();
}

void sx1276_pio_test_push_rx_words(const uint32_t* words, uint32_t count,
                                   uint64_t end_timestamp_us) {
    if (words == nullptr || count == 0U) {
        return;
    }
    for (uint32_t i = 0U; i < count; ++i) {
        g_rxRing[(g_pio.mock_rx_written_words + i) & kRxRingMask] = words[i];
    }
    g_pio.mock_rx_written_words += count;
    g_pio.rx_words_pushed = g_pio.mock_rx_written_words;
    g_pio.rx_last_word_us = end_timestamp_us;
}

void sx1276_pio_test_advance_tx_words(uint32_t delta_words,
                                      uint64_t end_timestamp_us) {
    g_pio.tx_words_shifted = g_pio.tx_words_shifted + delta_words;
    g_pio.tx_last_word_us = end_timestamp_us;
}

void sx1276_pio_test_tx_dma_complete() {
    g_pio.mock_tx_busy = false;
}

bool sx1276_pio_test_dio2_is_output() {
    return g_pio.mock_dio2_output;
}
#endif

}  // namespace rc
