// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Temporary Stage 0.5C DEV_MODE Continuous FSK Physics Spike (non-blocking DMA).
// Removed in Stage 2c when production sx1276_fsk* driver lands.

#include "diag/fsk_physics_spike.h"

#if defined(ROCKETCHIP_DEV_MODE)

#include <cstddef>
#include <cstdint>
#include <span>

#include "drivers/spi_bus.h"
#include "fsk_spike.pio.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "pico/time.h"
#include "rocketchip/board.h"
#include "rocketchip/rc_log.h"
#include "safety/rf_tx_kill.h"
#include "starcom/ccsds/crc.h"

namespace rc {

namespace {

constexpr uint8_t kRegOpMode = 0x01U;
constexpr uint8_t kRegBitrateMsb = 0x02U;
constexpr uint8_t kRegBitrateLsb = 0x03U;
constexpr uint8_t kRegFdevMsb = 0x04U;
constexpr uint8_t kRegFdevLsb = 0x05U;
constexpr uint8_t kRegFrfMsb = 0x06U;
constexpr uint8_t kRegFrfMid = 0x07U;
constexpr uint8_t kRegFrfLsb = 0x08U;
constexpr uint8_t kRegPaConfig = 0x09U;
constexpr uint8_t kRegPaRamp = 0x0AU;
constexpr uint8_t kRegOcp = 0x0BU;
constexpr uint8_t kRegRxConfig = 0x0DU;
constexpr uint8_t kRegRssiThresh = 0x10U;
constexpr uint8_t kRegRssiValue = 0x11U;
constexpr uint8_t kRegRxBw = 0x12U;
constexpr uint8_t kRegAfcBw = 0x13U;
constexpr uint8_t kRegOokPeak = 0x14U;
constexpr uint8_t kRegAfcFei = 0x1AU;
constexpr uint8_t kRegFeiMsb = 0x1DU;
constexpr uint8_t kRegFeiLsb = 0x1EU;
constexpr uint8_t kRegPreambleDetect = 0x1FU;
constexpr uint8_t kRegPacketConfig2 = 0x31U;
constexpr uint8_t kRegImageCal = 0x3BU;
constexpr uint8_t kRegIrqFlags1 = 0x3EU;
constexpr uint8_t kRegDioMapping1 = 0x40U;
constexpr uint8_t kRegPaDac = 0x4DU;

constexpr uint8_t kOpSleepFsk = 0x00U;
constexpr uint8_t kOpStandbyFsk = 0x01U;
constexpr uint8_t kOpTxFsk = 0x03U;
constexpr uint8_t kOpRxFsk = 0x05U;
constexpr uint8_t kOpTxOok = 0x23U;

constexpr uint32_t kAcqWord = 0x352EF853U;
constexpr uint32_t kAsm24 = 0xFAF320U;
constexpr uint32_t kMaxWords = 2048U;
constexpr uint32_t kMaxDurationMs = 4000U;
constexpr uint32_t kMaxDumpBytes = 4096U;
constexpr uint32_t kFxoscHz = 32000000U;

uint32_t g_spikeWords[kMaxWords] = {};
uint8_t g_crcScratch[2060] = {};

struct FskParams {
    uint32_t bps;
    uint32_t bt;
    uint32_t h10;
};

struct RxStats {
    uint32_t acq;
    uint32_t asm_cnt;
    uint32_t ok;
    uint32_t crc_err;
    uint32_t slips;
    uint32_t max_z;
    uint32_t max_o;
    uint8_t best_rssi;
    int16_t fei_raw;
    uint8_t irq1_or;
};

enum class SpikeState : uint8_t {
    kIdle = 0,
    kTx,
    kRx,
    kDumpHex,
};

struct Runtime {
    SpikeState state = SpikeState::kIdle;
    uint8_t cs = 0U;
    uint sm = 0xFFU;
    uint off = 0U;
    int dma_ch = -1;
    uint64_t deadline_us = 0ULL;
    FskParams fp{};
    uint32_t pat = 0U;
    uint32_t cnt = 0U;
    uint32_t tx_words = 0U;
    uint32_t rx_words = 0U;
    uint32_t dump_pos = 0U;
    uint32_t dump_words = 0U;
    RxStats rx_st{};
};

Runtime g_rt{};

class BitWriter {
public:
    void reset() {
        words_ = 0U;
        cur_ = 0U;
        bit_count_ = 0U;
    }

    bool push_byte(uint8_t b) {
        if (words_ >= kMaxWords) {
            return false;
        }
        cur_ = (cur_ << 8U) | static_cast<uint32_t>(b);
        bit_count_ += 8U;
        if (bit_count_ == 32U) {
            g_spikeWords[words_++] = cur_;
            cur_ = 0U;
            bit_count_ = 0U;
        }
        return true;
    }

    bool push_word(uint32_t w) {
        return push_byte(static_cast<uint8_t>((w >> 24U) & 0xFFU)) &&
               push_byte(static_cast<uint8_t>((w >> 16U) & 0xFFU)) &&
               push_byte(static_cast<uint8_t>((w >> 8U) & 0xFFU)) &&
               push_byte(static_cast<uint8_t>(w & 0xFFU));
    }

    uint32_t finish() {
        if (bit_count_ > 0U && words_ < kMaxWords) {
            cur_ <<= (32U - bit_count_);
            cur_ |= (kAcqWord >> bit_count_);
            g_spikeWords[words_++] = cur_;
            cur_ = 0U;
            bit_count_ = 0U;
        }
        return words_;
    }

private:
    uint32_t words_ = 0U;
    uint32_t cur_ = 0U;
    uint32_t bit_count_ = 0U;
};

void park_dio_inputs() {
    const uint8_t pins[2] = {board::kRadioDio1Pin, board::kRadioDio2Pin};
    for (uint8_t pin : pins) {
        gpio_init(pin);
        gpio_set_function(pin, GPIO_FUNC_SIO);
        gpio_set_dir(pin, GPIO_IN);
        gpio_pull_up(pin);
    }
}

bool select_rxbw(uint32_t bps, uint8_t* rxbw_out, uint8_t* afcbw_out) {
    if (bps == 32000U) {
        *rxbw_out = 0x03U;   // 62.5 kHz
        *afcbw_out = 0x02U;  // 125.0 kHz
        return true;
    }
    if (bps == 128000U) {
        *rxbw_out = 0x09U;   // 200.0 kHz
        *afcbw_out = 0x01U;  // 250.0 kHz
        return true;
    }
    if (bps == 256000U) {
        *rxbw_out = 0x01U;   // 250.0 kHz
        *afcbw_out = 0x01U;  // 250.0 kHz
        return true;
    }
    return false;
}

bool run_image_cal(uint8_t cs) {
    spi_bus_write_reg(cs, kRegImageCal, 0x41U);
    const uint64_t deadline = time_us_64() + 20000ULL;
    while (time_us_64() < deadline) {
        if ((spi_bus_read_reg(cs, kRegImageCal) & 0x20U) == 0U) {
            return true;
        }
        busy_wait_us(200U);
    }
    return false;
}

bool configure_sx1276_fsk(uint8_t cs, const FskParams& p, uint8_t rx_afc_mode) {
    const uint64_t fdev_hz = (static_cast<uint64_t>(p.bps) * p.h10) / 20ULL;
    if (p.bt > 3U || fdev_hz + (p.bps / 2U) > 250000ULL) {
        return false;
    }
    uint8_t rxbw = 0U;
    uint8_t afcbw = 0U;
    if (!select_rxbw(p.bps, &rxbw, &afcbw)) {
        return false;
    }

    spi_bus_write_reg(cs, kRegOpMode, 0x80U);
    sleep_ms(3U);
    spi_bus_write_reg(cs, kRegOpMode, kOpSleepFsk);
    sleep_ms(3U);
    spi_bus_write_reg(cs, kRegOpMode, kOpStandbyFsk);
    sleep_ms(3U);

    spi_bus_write_reg(cs, kRegFrfMsb, 0xE4U);
    spi_bus_write_reg(cs, kRegFrfMid, 0xC0U);
    spi_bus_write_reg(cs, kRegFrfLsb, 0x00U);
    spi_bus_write_reg(cs, kRegPaConfig, 0x80U);
    spi_bus_write_reg(cs, kRegPaDac, 0x84U);
    spi_bus_write_reg(cs, kRegOcp, 0x31U);
    spi_bus_write_reg(cs, kRegPaRamp, static_cast<uint8_t>((p.bt << 5U) | 0x09U));

    const uint32_t br = kFxoscHz / p.bps;
    spi_bus_write_reg(cs, kRegBitrateMsb, static_cast<uint8_t>((br >> 8U) & 0xFFU));
    spi_bus_write_reg(cs, kRegBitrateLsb, static_cast<uint8_t>(br & 0xFFU));

    const uint32_t fdev_reg = static_cast<uint32_t>(
        ((fdev_hz << 19U) + (kFxoscHz / 2U)) / kFxoscHz);
    spi_bus_write_reg(cs, kRegFdevMsb, static_cast<uint8_t>((fdev_reg >> 8U) & 0x3FU));
    spi_bus_write_reg(cs, kRegFdevLsb, static_cast<uint8_t>(fdev_reg & 0xFFU));

    spi_bus_write_reg(cs, kRegRxBw, rxbw);
    spi_bus_write_reg(cs, kRegAfcBw, afcbw);
    spi_bus_write_reg(cs, kRegPacketConfig2, 0x00U);
    const uint8_t rx_cfg = (rx_afc_mode == 0U) ? 0x09U : ((rx_afc_mode == 1U) ? 0x19U : 0x1EU);
    const uint8_t pre_det = (rx_afc_mode >= 2U) ? 0xAAU : 0x2AU;
    const uint8_t afc_fei = (rx_afc_mode == 0U) ? 0x00U : 0x01U;
    spi_bus_write_reg(cs, kRegOokPeak, 0x28U);
    spi_bus_write_reg(cs, kRegRssiThresh, 0xB4U);
    spi_bus_write_reg(cs, kRegRxConfig, rx_cfg);
    spi_bus_write_reg(cs, kRegAfcFei, afc_fei);
    spi_bus_write_reg(cs, kRegPreambleDetect, pre_det);
    spi_bus_write_reg(cs, kRegDioMapping1, 0x00U);
    return run_image_cal(cs);
}

uint16_t pattern_len(uint32_t pat) {
    if (pat == 2U) {
        return 243U;
    }
    if (pat == 3U) {
        return 2048U;
    }
    return 64U;
}

uint8_t pattern_byte(uint32_t pat, uint16_t idx, uint32_t* prng) {
    if (pat == 0U) {
        uint32_t x = *prng;
        x ^= x << 13U;
        x ^= x >> 17U;
        x ^= x << 5U;
        *prng = x;
        return static_cast<uint8_t>(x & 0xFFU);
    }
    if (pat == 1U) {
        if ((idx & 7U) == 0U || (idx & 7U) == 1U) {
            return static_cast<uint8_t>((idx * 37U + 0x5AU) & 0xFFU);
        }
        return (idx >= 24U && idx < 48U) ? 0x00U
            : static_cast<uint8_t>((idx == 15U || idx == 55U) ? 0xA5U : 0x00U);
    }
    return 0x00U;
}

bool append_pltu(BitWriter& bw, uint16_t seq, uint32_t pat) {
    const uint16_t len = pattern_len(pat);
    g_crcScratch[0] = static_cast<uint8_t>((seq >> 8U) & 0xFFU);
    g_crcScratch[1] = static_cast<uint8_t>(seq & 0xFFU);
    g_crcScratch[2] = static_cast<uint8_t>(pat & 0xFFU);
    g_crcScratch[3] = static_cast<uint8_t>((len >> 8U) & 0xFFU);
    g_crcScratch[4] = static_cast<uint8_t>(len & 0xFFU);

    uint32_t prng = 0x13572468U ^ (static_cast<uint32_t>(seq) * 0x9E3779B9U);
    for (uint16_t i = 0U; i < len; ++i) {
        g_crcScratch[5U + i] = pattern_byte(pat, i, &prng);
    }

    const uint32_t crc = starcom::ccsds::crc32(
        std::as_bytes(std::span<const uint8_t>{g_crcScratch, 5U + len}));

    bool ok = bw.push_byte(0xFAU) && bw.push_byte(0xF3U) && bw.push_byte(0x20U);
    for (uint16_t i = 0U; i < 5U + len && ok; ++i) {
        ok = bw.push_byte(g_crcScratch[i]);
    }
    return ok && bw.push_word(crc) && bw.push_word(kAcqWord);
}

uint32_t build_tx_words(uint32_t pre_bytes, uint32_t pat, uint32_t count) {
    BitWriter bw;
    bw.reset();
    for (uint32_t i = 0U; i < pre_bytes; ++i) {
        if (!bw.push_byte(0x55U)) { return 0U; }
    }
    for (uint32_t i = 0U; i < 4U; ++i) {
        if (!bw.push_word(kAcqWord)) { return 0U; }
    }
    for (uint32_t i = 0U; i < count; ++i) {
        if (!append_pltu(bw, static_cast<uint16_t>(i), pat)) { return 0U; }
    }
    for (uint32_t i = 0U; i < 4U; ++i) {
        if (!bw.push_word(kAcqWord)) { return 0U; }
    }
    return bw.finish();
}

uint8_t get_bit(uint32_t bit_idx) {
    const uint32_t w = g_spikeWords[bit_idx >> 5U];
    return static_cast<uint8_t>((w >> (31U - (bit_idx & 31U))) & 1U);
}

uint8_t read_byte_at(uint32_t bit_idx) {
    uint8_t v = 0U;
    for (uint32_t i = 0U; i < 8U; ++i) {
        v = static_cast<uint8_t>((v << 1U) | get_bit(bit_idx + i));
    }
    return v;
}

bool verify_frame_at(uint32_t total_bits, uint32_t body_bit, uint16_t* len_out) {
    if (body_bit + 72U > total_bits) { return false; }
    for (uint32_t i = 0U; i < 5U; ++i) {
        g_crcScratch[i] = read_byte_at(body_bit + (i * 8U));
    }
    const uint16_t len = static_cast<uint16_t>(
        (static_cast<uint16_t>(g_crcScratch[3]) << 8U) | g_crcScratch[4]);
    if (len == 0U || len > 2048U) { return false; }
    const uint32_t frame_bits = (5U + static_cast<uint32_t>(len) + 4U) * 8U;
    if (body_bit + frame_bits > total_bits) { return false; }
    for (uint16_t i = 0U; i < len; ++i) {
        g_crcScratch[5U + i] = read_byte_at(body_bit + ((5U + i) * 8U));
    }
    const uint32_t want = starcom::ccsds::crc32(
        std::as_bytes(std::span<const uint8_t>{g_crcScratch, 5U + len}));
    const uint32_t crc_bit = body_bit + ((5U + len) * 8U);
    uint32_t got = 0U;
    for (uint32_t i = 0U; i < 4U; ++i) {
        got = (got << 8U) | static_cast<uint32_t>(read_byte_at(crc_bit + (i * 8U)));
    }
    *len_out = len;
    return got == want;
}

void record_asm_hit(uint32_t b, uint32_t total_bits, RxStats* st,
                    int64_t* prev_asm, uint32_t* prev_stride_bits) {
    ++st->asm_cnt;
    uint16_t len = 0U;
    if (!verify_frame_at(total_bits, b + 1U, &len)) {
        ++st->crc_err;
        return;
    }
    ++st->ok;
    if (*prev_asm >= 0) {
        const uint32_t delta = static_cast<uint32_t>(b - *prev_asm);
        if ((delta % 8U) != 0U || delta != *prev_stride_bits) { ++st->slips; }
    }
    *prev_asm = b;
    *prev_stride_bits = (3U + 5U + static_cast<uint32_t>(len) + 4U + 4U) * 8U;
}

void analyze_rx(uint32_t words, RxStats* st) {
    const uint32_t total_bits = words * 32U;
    uint32_t win = 0U;
    uint32_t cur_z = 0U;
    uint32_t cur_o = 0U;
    int64_t prev_asm = -1;
    uint32_t prev_stride_bits = 0U;

    for (uint32_t b = 0U; b < total_bits; ++b) {
        const uint8_t bit = get_bit(b);
        win = (win << 1U) | bit;
        cur_z = (bit == 0U) ? (cur_z + 1U) : 0U;
        cur_o = (bit == 1U) ? (cur_o + 1U) : 0U;
        if (cur_z > st->max_z) { st->max_z = cur_z; }
        if (cur_o > st->max_o) { st->max_o = cur_o; }
        if (b >= 31U && win == kAcqWord) { ++st->acq; }
        if (b >= 23U && (win & 0xFFFFFFU) == kAsm24) {
            record_asm_hit(b, total_bits, st, &prev_asm, &prev_stride_bits);
        }
    }
}

void cleanup_hw(const pio_program_t* prog) {
    if (g_rt.dma_ch >= 0) {
        dma_channel_abort(static_cast<uint>(g_rt.dma_ch));
        dma_channel_unclaim(static_cast<uint>(g_rt.dma_ch));
        g_rt.dma_ch = -1;
    }
    if (g_rt.sm < 4U) {
        pio_sm_set_enabled(pio1, g_rt.sm, false);
        pio_sm_clear_fifos(pio1, g_rt.sm);
        pio_remove_program_and_unclaim_sm(prog, pio1, g_rt.sm, g_rt.off);
        g_rt.sm = 0xFFU;
    }
    park_dio_inputs();
}

bool claim_pio_and_dma(const pio_program_t* prog) {
    const uint base = (board::kRadioDio1Pin >= 32U || board::kRadioDio2Pin >= 32U)
        ? 16U : 0U;
    pio_set_gpio_base(pio1, base);
    const int sm = pio_claim_unused_sm(pio1, false);
    const int ch = dma_claim_unused_channel(false);
    if (sm < 0 || ch < 0 || !pio_can_add_program(pio1, prog)) {
        if (ch >= 0) { dma_channel_unclaim(static_cast<uint>(ch)); }
        if (sm >= 0) { pio_sm_unclaim(pio1, static_cast<uint>(sm)); }
        return false;
    }
    g_rt.sm = static_cast<uint>(sm);
    g_rt.off = pio_add_program(pio1, prog);
    g_rt.dma_ch = ch;
    return true;
}

void start_dma_tx(uint ch, uint sm, uint32_t words) {
    dma_channel_config cfg = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&cfg, true);
    channel_config_set_write_increment(&cfg, false);
    channel_config_set_dreq(&cfg, pio_get_dreq(pio1, sm, true));
    dma_channel_configure(ch, &cfg, &pio1->txf[sm], g_spikeWords, words, true);
}

void start_dma_rx(uint ch, uint sm, uint32_t words) {
    dma_channel_config cfg = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_32);
    channel_config_set_read_increment(&cfg, false);
    channel_config_set_write_increment(&cfg, true);
    channel_config_set_dreq(&cfg, pio_get_dreq(pio1, sm, false));
    dma_channel_configure(ch, &cfg, g_spikeWords, &pio1->rxf[sm], words, true);
}

bool start_tx(uint8_t cs, const uint32_t* args, uint32_t nargs) {
    if (nargs < 7U) {
        rc::rc_log("FSK_TX: ERR bad_args\n");
        return false;
    }
    const FskParams fp{args[0], args[1], args[2]};
    const uint32_t total_words = build_tx_words(args[3], args[5], args[6]);
    if (total_words == 0U || !configure_sx1276_fsk(cs, fp, 0U)) {
        rc::rc_log("FSK_TX: ERR invalid_cfg_or_too_long\n");
        return false;
    }
    const uint32_t bit_ms = ((total_words * 32U * 1000U) / fp.bps) + 25U;
    const uint32_t planned_ms = args[4] + bit_ms;
    if (planned_ms > kMaxDurationMs || !claim_pio_and_dma(&fsk_spike_tx_program)) {
        rc::rc_log("FSK_TX: ERR cap_or_hw_busy\n");
        return false;
    }

    rc::rf_tx_kill_clear_fault();
    if (!rc::rf_tx_kill_arm(planned_ms + 100U, 2)) {
        cleanup_hw(&fsk_spike_tx_program);
        rc::rc_log("FSK_TX: ERR rf_kill_arm\n");
        return false;
    }
    if (args[4] > 0U) {
        gpio_init(board::kRadioDio2Pin);
        gpio_set_dir(board::kRadioDio2Pin, GPIO_OUT);
        gpio_put(board::kRadioDio2Pin, 1);
        spi_bus_write_reg(cs, kRegOpMode, kOpTxOok);
        busy_wait_ms(args[4]);
    }

    fsk_spike_tx_program_init(pio1, g_rt.sm, g_rt.off, board::kRadioDio1Pin, board::kRadioDio2Pin);
    start_dma_tx(static_cast<uint>(g_rt.dma_ch), g_rt.sm, total_words);
    spi_bus_write_reg(cs, kRegOpMode, kOpTxFsk);
    pio_sm_set_enabled(pio1, g_rt.sm, true);

    g_rt.cs = cs;
    g_rt.fp = fp;
    g_rt.pat = args[5];
    g_rt.cnt = args[6];
    g_rt.tx_words = total_words;
    g_rt.deadline_us = time_us_64() + static_cast<uint64_t>(planned_ms + 150U) * 1000ULL;
    g_rt.state = SpikeState::kTx;
    return true;
}

bool start_rx(uint8_t cs, const uint32_t* args, uint32_t nargs) {
    if (nargs < 6U || args[4] == 0U || args[4] > kMaxDurationMs) {
        rc::rc_log("FSK_RX: ERR bad_args\n");
        return false;
    }
    const FskParams fp{args[0], args[1], args[2]};
    const uint8_t rx_afc_mode = static_cast<uint8_t>((args[3] > 2U) ? 2U : args[3]);
    if (!configure_sx1276_fsk(cs, fp, rx_afc_mode) ||
        !claim_pio_and_dma(&fsk_spike_rx_program)) {
        rc::rc_log("FSK_RX: ERR cfg_or_hw_busy\n");
        return false;
    }

    fsk_spike_rx_program_init(pio1, g_rt.sm, g_rt.off, board::kRadioDio1Pin, board::kRadioDio2Pin);
    start_dma_rx(static_cast<uint>(g_rt.dma_ch), g_rt.sm, kMaxWords);
    pio_sm_set_enabled(pio1, g_rt.sm, true);
    spi_bus_write_reg(cs, kRegOpMode, kOpRxFsk);
    if (rx_afc_mode == 0U) {
        spi_bus_write_reg(cs, kRegAfcFei, 0x02U);
    }

    g_rt.cs = cs;
    g_rt.fp = fp;
    g_rt.rx_st = {};
    g_rt.rx_st.best_rssi = 0xFFU;
    g_rt.dump_pos = 0U;
    const uint32_t want = (args[5] > kMaxDumpBytes) ? kMaxDumpBytes : args[5];
    g_rt.dump_words = (want + 3U) / 4U;
    g_rt.deadline_us = time_us_64() + static_cast<uint64_t>(args[4]) * 1000ULL;
    g_rt.state = SpikeState::kRx;
    return true;
}

bool finish_tx_tick() {
    const uint ch = static_cast<uint>(g_rt.dma_ch);
    const bool done_dma = !dma_channel_is_busy(ch) && pio_sm_is_tx_fifo_empty(pio1, g_rt.sm);
    if (!done_dma && !rc::rf_tx_kill_fired() && time_us_64() < g_rt.deadline_us) {
        return false;
    }
    const uint32_t rem = dma_channel_hw_addr(ch)->transfer_count;
    const uint32_t sent = (rem <= g_rt.tx_words) ? (g_rt.tx_words - rem) : g_rt.tx_words;
    if (done_dma && !rc::rf_tx_kill_fired() && g_rt.fp.bps > 0U) {
        busy_wait_us((32000000U / g_rt.fp.bps) + 200U);
    }
    spi_bus_write_reg(g_rt.cs, kRegOpMode, kOpStandbyFsk);
    const bool kill_fired = rc::rf_tx_kill_fired();
    rc::rf_tx_kill_disarm();
    rc::rf_tx_kill_clear_fault();
    cleanup_hw(&fsk_spike_tx_program);

    rc::rc_log("FSK_TX: bps=%lu pat=%lu cnt=%lu words=%lu sent=%lu kill=%u\n",
               static_cast<unsigned long>(g_rt.fp.bps), static_cast<unsigned long>(g_rt.pat),
               static_cast<unsigned long>(g_rt.cnt), static_cast<unsigned long>(g_rt.tx_words),
               static_cast<unsigned long>(sent), kill_fired ? 1U : 0U);
    g_rt.state = SpikeState::kIdle;
    return true;
}

bool finish_rx_tick() {
    const uint ch = static_cast<uint>(g_rt.dma_ch);
    const uint8_t irq1 = spi_bus_read_reg(g_rt.cs, kRegIrqFlags1);
    g_rt.rx_st.irq1_or |= irq1;
    const uint8_t rssi = spi_bus_read_reg(g_rt.cs, kRegRssiValue);
    if (rssi < g_rt.rx_st.best_rssi) { g_rt.rx_st.best_rssi = rssi; }
    if ((irq1 & 0x0AU) != 0U) {
        const uint8_t msb = spi_bus_read_reg(g_rt.cs, kRegFeiMsb);
        const uint8_t lsb = spi_bus_read_reg(g_rt.cs, kRegFeiLsb);
        g_rt.rx_st.fei_raw = static_cast<int16_t>((static_cast<uint16_t>(msb) << 8U) | lsb);
    }

    if (dma_channel_is_busy(ch) && time_us_64() < g_rt.deadline_us) {
        return false;
    }
    spi_bus_write_reg(g_rt.cs, kRegOpMode, kOpStandbyFsk);
    const uint32_t rem = dma_channel_hw_addr(ch)->transfer_count;
    const uint32_t words = (rem <= kMaxWords) ? (kMaxWords - rem) : kMaxWords;
    cleanup_hw(&fsk_spike_rx_program);
    analyze_rx(words, &g_rt.rx_st);

    rc::rc_log("FSK_RX: w=%lu acq=%lu asm=%lu ok=%lu err=%lu slp=%lu\n",
               static_cast<unsigned long>(words), static_cast<unsigned long>(g_rt.rx_st.acq),
               static_cast<unsigned long>(g_rt.rx_st.asm_cnt), static_cast<unsigned long>(g_rt.rx_st.ok),
               static_cast<unsigned long>(g_rt.rx_st.crc_err), static_cast<unsigned long>(g_rt.rx_st.slips));
    rc::rc_log("FSK_RF: z=%lu o=%lu rssi_x2=%u fei=%d irq1=0x%02x\n",
               static_cast<unsigned long>(g_rt.rx_st.max_z), static_cast<unsigned long>(g_rt.rx_st.max_o),
               static_cast<unsigned>(g_rt.rx_st.best_rssi), static_cast<int>(g_rt.rx_st.fei_raw),
               static_cast<unsigned>(g_rt.rx_st.irq1_or));
    if (g_rt.dump_words > words) { g_rt.dump_words = words; }
    if (g_rt.dump_words > 0U) {
        g_rt.state = SpikeState::kDumpHex;
        return false;
    }
    g_rt.state = SpikeState::kIdle;
    return true;
}

bool dump_hex_tick() {
    char line[80] = {};
    for (uint32_t n = 0U; n < 4U && g_rt.dump_pos < g_rt.dump_words; ++n) {
        const uint32_t chunk = (g_rt.dump_words - g_rt.dump_pos > 8U) ? 8U : (g_rt.dump_words - g_rt.dump_pos);
        int idx = 0;
        for (uint32_t i = 0U; i < chunk; ++i) {
            const uint32_t w = g_spikeWords[g_rt.dump_pos + i];
            for (int shift = 28; shift >= 0; shift -= 4) {
                const uint32_t nib = (w >> static_cast<uint32_t>(shift)) & 0xFU;
                line[idx++] = static_cast<char>((nib < 10U) ? ('0' + nib) : ('a' + (nib - 10U)));
            }
        }
        line[idx] = '\0';
        rc::rc_log("FSK_HEX: %s\n", line);
        g_rt.dump_pos += chunk;
    }
    if (g_rt.dump_pos >= g_rt.dump_words) {
        g_rt.state = SpikeState::kIdle;
        return true;
    }
    return false;
}

uint32_t parse_u32_list(const char* s, uint32_t* out, uint32_t max_out) {
    uint32_t n = 0U;
    while (*s != '\0' && n < max_out) {
        while (*s == ' ' || *s == '\t') { ++s; }
        if (*s < '0' || *s > '9') { break; }
        uint32_t v = 0U;
        while (*s >= '0' && *s <= '9') {
            v = (v * 10U) + static_cast<uint32_t>(*s - '0');
            ++s;
        }
        out[n++] = v;
    }
    return n;
}

}  // namespace

bool fsk_spike_start(uint8_t cs_pin, const char* cmd_line) {
    if (g_rt.state != SpikeState::kIdle || cmd_line == nullptr) {
        return false;
    }
    while (*cmd_line == ' ') { ++cmd_line; }
    uint32_t args[8] = {};
    if (cmd_line[0] == 't' && cmd_line[1] == 'x' && cmd_line[2] == ' ') {
        return start_tx(cs_pin, args, parse_u32_list(cmd_line + 3, args, 8U));
    }
    if (cmd_line[0] == 'r' && cmd_line[1] == 'x' && cmd_line[2] == ' ') {
        return start_rx(cs_pin, args, parse_u32_list(cmd_line + 3, args, 8U));
    }
    rc::rc_log("FSK_SPIKE: ERR unknown_cmd\n");
    return false;
}

bool fsk_spike_active() {
    return g_rt.state != SpikeState::kIdle;
}

bool fsk_spike_tick() {
    if (g_rt.state == SpikeState::kTx) { return finish_tx_tick(); }
    if (g_rt.state == SpikeState::kRx) { return finish_rx_tick(); }
    if (g_rt.state == SpikeState::kDumpHex) { return dump_hex_tick(); }
    return false;
}

}  // namespace rc

#endif  // ROCKETCHIP_DEV_MODE
