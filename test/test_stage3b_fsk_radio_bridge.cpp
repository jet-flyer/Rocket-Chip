// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Stage 3b Host Tests:
//   - ao_radio_fsk_start_tx -> PIO word pack/unpack -> ao_radio_fsk_poll_rx loopback
//     across all 8 FSK rates (2..256 ksym/s), 16 bit/symbol phases, and leading noise
//   - Asymmetric TX/RX rate switching & no-op SPI skip when chip_idx matches
//   - Forced PIO2 SM3 TX timeout recovery + chip POR re-init
//   - Sticky RegIrqFlags1 W1C, short 3.1 ms burst @ 256k, carrier_hold_ticks -> csRxReset
//   - Caller vs Responder OD-3 / §B1.2.6 CommCatalogSelection mapping

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "active_objects/ao_radio_fsk.h"
#include "drivers/spi_bus.h"
#include "drivers/sx1276_fsk.h"
#include "drivers/sx1276_pio_dma.h"
#include "host_stub_counters.h"
#include "rocketchip/fsk_catalog_gen.h"
#include "rocketchip/fsk_time_cal.h"
#include "safety/rf_tx_kill.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/spdu.h"
#include "starcom/ccsds/v3.h"
#include "starcom_adapt/comm_catalog_map.h"

namespace {

uint8_t g_regs[256] = {};
uint32_t g_bitrate_writes = 0U;
bool g_capture_tx_words = false;
std::vector<uint32_t> g_captured_tx_words;
constexpr uint8_t kCs = 10U;
constexpr uint8_t kRst = 11U;
constexpr uint8_t kIrq = 12U;

rc::RadioFskBridge g_tx_bridge{};
rc::RadioFskBridge g_rx_bridge{};

void reset_hw(bool capture_words = false) {
    host_stub::reset();
    rc::sx1276_pio_test_reset();
    rc::rf_tx_kill_test_reset();
    for (uint8_t& r : g_regs) { r = 0U; }
    g_bitrate_writes = 0U;
    g_capture_tx_words = capture_words;
    g_captured_tx_words.clear();
    g_regs[sx1276::reg::kVersion] = sx1276::kVersionExpected;
}

std::vector<uint8_t> build_test_pltu(uint8_t seq, uint16_t scid_val, uint8_t user_len) {
    std::vector<std::byte> user(user_len);
    for (size_t i = 0U; i < user.size(); ++i) {
        user[i] = std::byte{static_cast<uint8_t>((seq + (i * 17U)) & 0xFFU)};
    }
    starcom::ccsds::V3Fields v3{};
    v3.scid = starcom::ccsds::Scid{scid_val};
    v3.fsn = seq;
    std::array<std::byte, 255U> frame{};
    const auto fn = starcom::ccsds::encodeV3(frame, v3, user);
    EXPECT_TRUE(fn.has_value());
    std::array<std::byte, 255U> pltu{};
    const auto pn = starcom::ccsds::encodePltu(
        pltu, std::span<const std::byte>(frame.data(), *fn));
    EXPECT_TRUE(pn.has_value());
    std::vector<uint8_t> out(*pn);
    for (size_t i = 0U; i < *pn; ++i) {
        out[i] = std::to_integer<uint8_t>(pltu[i]);
    }
    return out;
}

void shift_bytes_to_rx_words(const uint8_t* octets, size_t nbytes,
                             uint8_t bit_shift, bool add_noise_prefix,
                             std::vector<uint32_t>& words_out) {
    std::vector<uint8_t> bits;
    if (add_noise_prefix) {
        for (int b = 7; b >= 0; --b) { bits.push_back(static_cast<uint8_t>((0xA5U >> b) & 1U)); }
        for (int b = 7; b >= 0; --b) { bits.push_back(static_cast<uint8_t>((0x3CU >> b) & 1U)); }
    }
    for (uint8_t i = 0U; i < bit_shift; ++i) {
        bits.push_back(static_cast<uint8_t>(i & 1U));
    }
    for (size_t i = 0U; i < nbytes; ++i) {
        for (int b = 7; b >= 0; --b) {
            bits.push_back(static_cast<uint8_t>((octets[i] >> b) & 1U));
        }
    }
    // Tail padding so decoder finishes flushing traceback past last frame bit.
    for (size_t i = 0U; i < 64U; ++i) {
        bits.push_back(static_cast<uint8_t>((rc::kFskDefaultAcqInfoBits + i) & 1U));
    }
    while ((bits.size() % 32U) != 0U) {
        bits.push_back(0U);
    }
    words_out.clear();
    for (size_t w = 0U; w < bits.size(); w += 32U) {
        uint32_t word = 0U;
        for (size_t k = 0U; k < 32U; ++k) {
            word = (word << 1U) | static_cast<uint32_t>(bits[w + k]);
        }
        words_out.push_back(word);
    }
}

struct CaptureCtx {
    std::vector<std::vector<uint8_t>> pltus;
    std::vector<uint64_t> asm_us;
};

void on_pltu_cb(void* ctx, const uint8_t* pltu, uint16_t len, uint64_t rx_asm_us) {
    auto* c = static_cast<CaptureCtx*>(ctx);
    c->pltus.emplace_back(pltu, pltu + len);
    c->asm_us.push_back(rx_asm_us);
}

}  // namespace

std::atomic<uint32_t> g_spi_error_count{0};
bool spi_bus_init(void) { return true; }
bool spi_bus_ready(void) { return true; }
uint8_t spi_bus_read_reg(uint8_t cs_pin, uint8_t reg) {
    (void)cs_pin;
    return g_regs[reg];
}
void spi_bus_write_reg(uint8_t cs_pin, uint8_t reg, uint8_t val) {
    (void)cs_pin;
    if (reg == sx1276::reg::kImageCal) {
        g_regs[reg] = static_cast<uint8_t>(val & static_cast<uint8_t>(~sx1276::kImageCalRunningMask));
    } else if (reg == sx1276::reg::kLna) {
        g_regs[reg] = static_cast<uint8_t>(val & sx1276::kLnaReadbackMask);
    } else if (reg == sx1276::reg::kIrqFlags1) {
        g_regs[reg] = static_cast<uint8_t>(g_regs[reg] & static_cast<uint8_t>(~val));
    } else {
        if (reg == sx1276::reg::kBitrateMsb) {
            ++g_bitrate_writes;
        }
        g_regs[reg] = val;
    }
}
void spi_bus_read_burst(uint8_t cs_pin, uint8_t reg, uint8_t* buf, size_t len) {
    (void)cs_pin; (void)reg;
    for (size_t i = 0U; i < len; ++i) { buf[i] = 0U; }
}
void spi_bus_write_burst(uint8_t cs_pin, uint8_t reg, const uint8_t* buf, size_t len) {
    (void)cs_pin; (void)reg; (void)buf; (void)len;
}

TEST(Stage3bFskRadioBridge, LoopbackAll8RatesAcross16SymbolPhasesWithNoise) {
    for (uint8_t rate_idx = 0U; rate_idx < rc::kFskCatalogSize; ++rate_idx) {
        for (uint8_t shift = 0U; shift < 16U; ++shift) {
            reset_hw(false);
            Sx1276Fsk fsk{};
            ASSERT_EQ(sx1276_fsk_init(&fsk, kCs, kRst, kIrq,
                                      rc::ao_radio_fsk_cfg_from_idx(rate_idx)),
                      Sx1276Status::kOk);
            rc::ao_radio_fsk_bridge_init(g_tx_bridge, rate_idx, rate_idx);
            g_tx_bridge.chip_idx = rate_idx;

            const std::vector<uint8_t> tx_pltu =
                build_test_pltu(static_cast<uint8_t>(rate_idx * 16U + shift), 1U, 57U);
            ASSERT_TRUE(rc::ao_radio_fsk_start_tx(
                fsk, g_tx_bridge, tx_pltu.data(),
                static_cast<uint16_t>(tx_pltu.size()), false))
                << "rate_idx=" << static_cast<int>(rate_idx)
                << " shift=" << static_cast<int>(shift);
            EXPECT_GT(g_tx_bridge.tx_last_air_us, 0U);
            EXPECT_EQ(rc::ao_radio_fsk_poll_tx(fsk, g_tx_bridge),
                      Sx1276TxPollResult::kBusy);
            rc::sx1276_pio_test_advance_tx_words(g_tx_bridge.tx_expected_words, 20000ULL);
            rc::sx1276_pio_test_tx_dma_complete();
            EXPECT_EQ(rc::ao_radio_fsk_poll_tx(fsk, g_tx_bridge),
                      Sx1276TxPollResult::kDone);

            // Feed exact TX channel octets (skipping raw 8B 0x55 preamble) shifted by 0..15 bits + noise.
            std::vector<uint8_t> chan_octets(
                reinterpret_cast<const uint8_t*>(g_tx_bridge.tx_octets) +
                    rc::kFskDefaultPreambleOctets,
                reinterpret_cast<const uint8_t*>(g_tx_bridge.tx_octets) +
                    (g_tx_bridge.tx_expected_words * 4U));
            // Strip any word-alignment trailing 0x55 pad octets only by size: compute exact pull len.
            std::vector<uint32_t> rx_words;
            shift_bytes_to_rx_words(chan_octets.data(), chan_octets.size(),
                                    shift, true, rx_words);

            rc::ao_radio_fsk_bridge_init(g_rx_bridge, rate_idx, rate_idx);
            g_rx_bridge.chip_idx = rate_idx;
            ASSERT_EQ(sx1276_fsk_start_rx(&fsk), Sx1276Status::kOk);
            g_regs[sx1276::reg::kIrqFlags1] =
                sx1276::fsk_irq1::kPreambleDetect | sx1276::fsk_irq1::kRssi;
            g_regs[sx1276::reg::kRssiValue] = 156U;  // -78 dBm

            CaptureCtx cap{};
            rc::radio_top::ModemSample ms{};
            size_t fed = 0U;
            while (fed < rx_words.size()) {
                const size_t chunk = std::min<size_t>(16U, rx_words.size() - fed);
                rc::sx1276_pio_test_push_rx_words(
                    &rx_words[fed], static_cast<uint32_t>(chunk), 50000ULL + fed);
                fed += chunk;
                (void)rc::ao_radio_fsk_poll_rx(fsk, g_rx_bridge, ms, &on_pltu_cb, &cap);
            }
            for (int flush = 0; flush < 3 && cap.pltus.empty(); ++flush) {
                (void)rc::ao_radio_fsk_poll_rx(fsk, g_rx_bridge, ms, &on_pltu_cb, &cap);
            }
            ASSERT_EQ(cap.pltus.size(), 1U)
                << "rate_idx=" << static_cast<int>(rate_idx)
                << " shift=" << static_cast<int>(shift);
            EXPECT_EQ(cap.pltus[0U], tx_pltu);
            EXPECT_EQ(g_rx_bridge.rx_overruns, 0U);
        }
    }
}

TEST(Stage3bFskRadioBridge, AsymmetricRatesAndChipCacheSkipRedundantSpiWrites) {
    reset_hw(false);
    Sx1276Fsk fsk{};
    ASSERT_EQ(sx1276_fsk_init(&fsk, kCs, kRst, kIrq,
                              rc::ao_radio_fsk_cfg_from_idx(4U)),
              Sx1276Status::kOk);
    rc::ao_radio_fsk_bridge_init(g_tx_bridge, 7U, 3U);
    g_tx_bridge.chip_idx = 4U;

    const uint32_t bw_after_init = g_bitrate_writes;
    ASSERT_TRUE(rc::ao_radio_fsk_ensure_rate(fsk, g_tx_bridge, 4U, true));
    EXPECT_EQ(g_bitrate_writes, bw_after_init);  // chip_idx already 4 -> zero SPI rate writes

    const std::vector<uint8_t> tx_pltu = build_test_pltu(1U, 1U, 51U);
    ASSERT_TRUE(rc::ao_radio_fsk_start_tx(fsk, g_tx_bridge, tx_pltu.data(),
                                          static_cast<uint16_t>(tx_pltu.size()), false));
    EXPECT_EQ(g_tx_bridge.chip_idx, 7U);
    EXPECT_GT(g_bitrate_writes, bw_after_init);
    rc::sx1276_pio_test_advance_tx_words(g_tx_bridge.tx_expected_words, 10000ULL);
    rc::sx1276_pio_test_tx_dma_complete();
    EXPECT_EQ(rc::ao_radio_fsk_poll_tx(fsk, g_tx_bridge), Sx1276TxPollResult::kDone);

    const uint32_t bw_before_rx = g_bitrate_writes;
    ASSERT_TRUE(rc::ao_radio_fsk_ensure_rate(fsk, g_tx_bridge, 3U, true));
    EXPECT_EQ(g_tx_bridge.chip_idx, 3U);
    EXPECT_GT(g_bitrate_writes, bw_before_rx);

    const uint32_t bw_repeat_rx = g_bitrate_writes;
    g_tx_bridge.rx_sync.stream_locked = true;
    g_tx_bridge.carrier_hold_ticks = 3U;
    ASSERT_TRUE(rc::ao_radio_fsk_ensure_rate(fsk, g_tx_bridge, 3U, true));
    EXPECT_EQ(g_bitrate_writes, bw_repeat_rx);  // no redundant SPI rewrite
    EXPECT_FALSE(starcom::ccsds::csRxStreamLocked(g_tx_bridge.rx_sync));
    EXPECT_EQ(g_tx_bridge.carrier_hold_ticks, 0U);
}

TEST(Stage3bFskRadioBridge, ForcedPio2Sm3TimeoutRecoversAndResumesTxRx) {
    reset_hw(false);
    Sx1276Fsk fsk{};
    ASSERT_EQ(sx1276_fsk_init(&fsk, kCs, kRst, kIrq,
                              rc::ao_radio_fsk_cfg_from_idx(5U)),
              Sx1276Status::kOk);
    rc::ao_radio_fsk_bridge_init(g_tx_bridge, 5U, 4U);
    g_tx_bridge.chip_idx = 5U;

    const std::vector<uint8_t> tx_pltu = build_test_pltu(9U, 1U, 51U);
    host_stub::g_nowUs = 10000ULL;
    ASSERT_TRUE(rc::ao_radio_fsk_start_tx(fsk, g_tx_bridge, tx_pltu.data(),
                                          static_cast<uint16_t>(tx_pltu.size()), true));
    EXPECT_TRUE(g_tx_bridge.force_hang);

    // DMA finishes in software, yet force_hang withholds stop_tx until PIO2 SM3 fires.
    rc::sx1276_pio_test_advance_tx_words(g_tx_bridge.tx_expected_words, 20000ULL);
    rc::sx1276_pio_test_tx_dma_complete();
    EXPECT_EQ(rc::ao_radio_fsk_poll_tx(fsk, g_tx_bridge), Sx1276TxPollResult::kBusy);

    // Simulate PIO2 SM3 autonomous POR kill -> poll_tx returns kTimeout & re-inits RX rate.
    rc::rf_tx_kill_test_simulate_expiry();
    g_regs[sx1276::reg::kOpMode] = 0x09U;  // Chip was reset to POR defaults
    EXPECT_EQ(rc::ao_radio_fsk_poll_tx(fsk, g_tx_bridge), Sx1276TxPollResult::kTimeout);
    EXPECT_FALSE(g_tx_bridge.force_hang);
    EXPECT_EQ(g_tx_bridge.chip_idx, 4U);
    EXPECT_EQ(fsk.core.tx_hard_timeout_faults, 1U);
    EXPECT_EQ(g_regs[sx1276::reg::kPacketConfig2], 0x00U);  // Re-configured Continuous Mode
    rc::rf_tx_kill_clear_fault();

    // Subsequent TX & RX succeed cleanly after timeout recovery.
    ASSERT_TRUE(rc::ao_radio_fsk_start_tx(fsk, g_tx_bridge, tx_pltu.data(),
                                          static_cast<uint16_t>(tx_pltu.size()), false));
    rc::sx1276_pio_test_advance_tx_words(g_tx_bridge.tx_expected_words, 30000ULL);
    rc::sx1276_pio_test_tx_dma_complete();
    EXPECT_EQ(rc::ao_radio_fsk_poll_tx(fsk, g_tx_bridge), Sx1276TxPollResult::kDone);
}

TEST(Stage3bFskRadioBridge, StickyIrqShort256kBurstAndCarrierHoldReset) {
    reset_hw(false);
    Sx1276Fsk fsk{};
    ASSERT_EQ(sx1276_fsk_init(&fsk, kCs, kRst, kIrq,
                              rc::ao_radio_fsk_cfg_from_idx(7U)),
              Sx1276Status::kOk);
    rc::ao_radio_fsk_bridge_init(g_tx_bridge, 7U, 7U);
    rc::ao_radio_fsk_bridge_init(g_rx_bridge, 7U, 7U);
    g_tx_bridge.chip_idx = 7U;
    g_rx_bridge.chip_idx = 7U;

    const std::vector<uint8_t> short_pltu = build_test_pltu(3U, 2U, 4U);
    ASSERT_TRUE(rc::ao_radio_fsk_start_tx(fsk, g_tx_bridge, short_pltu.data(),
                                          static_cast<uint16_t>(short_pltu.size()), false));
    rc::sx1276_pio_test_advance_tx_words(g_tx_bridge.tx_expected_words, 10000ULL);
    rc::sx1276_pio_test_tx_dma_complete();
    ASSERT_EQ(rc::ao_radio_fsk_poll_tx(fsk, g_tx_bridge), Sx1276TxPollResult::kDone);

    ASSERT_EQ(sx1276_fsk_start_rx(&fsk), Sx1276Status::kOk);
    // Short 256k burst already ended before poll tick, leaving sticky IrqFlags1=0x0A and low live RSSI.
    g_regs[sx1276::reg::kIrqFlags1] =
        sx1276::fsk_irq1::kPreambleDetect | sx1276::fsk_irq1::kRssi;
    g_regs[sx1276::reg::kRssiValue] = 200U;  // -100 dBm (carrier already ended)

    std::vector<uint8_t> chan_octets(
        reinterpret_cast<const uint8_t*>(g_tx_bridge.tx_octets) +
            rc::kFskDefaultPreambleOctets,
        reinterpret_cast<const uint8_t*>(g_tx_bridge.tx_octets) +
            (g_tx_bridge.tx_expected_words * 4U));
    std::vector<uint32_t> rx_words;
    shift_bytes_to_rx_words(chan_octets.data(), chan_octets.size(), 3U, false, rx_words);
    rc::sx1276_pio_test_push_rx_words(
        rx_words.data(), static_cast<uint32_t>(rx_words.size()), 12000ULL);

    CaptureCtx cap{};
    rc::radio_top::ModemSample ms{};
    const uint8_t n = rc::ao_radio_fsk_poll_rx(fsk, g_rx_bridge, ms, &on_pltu_cb, &cap);
    EXPECT_TRUE(ms.carrier_seen);
    EXPECT_EQ(g_regs[sx1276::reg::kIrqFlags1], 0U);  // Sticky flags cleared
    EXPECT_EQ(n, 1U);
    ASSERT_EQ(cap.pltus.size(), 1U);
    EXPECT_EQ(cap.pltus[0U], short_pltu);
    EXPECT_EQ(g_rx_bridge.carrier_hold_ticks, rc::kRadioFskCarrierHoldTicks);

    // 5 silent ticks count down carrier_hold_ticks -> resets rx_sync cleanly.
    for (uint8_t tick = 0U; tick < rc::kRadioFskCarrierHoldTicks; ++tick) {
        (void)rc::ao_radio_fsk_poll_rx(fsk, g_rx_bridge, ms, &on_pltu_cb, &cap);
        EXPECT_FALSE(ms.carrier_seen);
    }
    EXPECT_EQ(g_rx_bridge.carrier_hold_ticks, 0U);
    EXPECT_FALSE(starcom::ccsds::csRxStreamLocked(g_rx_bridge.rx_sync));
}

TEST(Stage3bFskRadioBridge, CallerVsResponderAsymmetricDirectionMapping) {
    // Caller (Station) requests Remote TX = idx 7 (256k), Remote RX = idx 3 (16k).
    const auto cv = rc::starcom_adapt::comm_value_for_fsk_rates(7U, 3U);
    std::array<std::byte, 8> dirs{};
    ASSERT_TRUE(starcom::ccsds::encodeSetPlExt(std::span<std::byte>(dirs).subspan(0, 2), cv.pl_tx));
    ASSERT_TRUE(starcom::ccsds::encodeSetPhy(std::span<std::byte>(dirs).subspan(2, 2), cv.tx, true));
    ASSERT_TRUE(starcom::ccsds::encodeSetPlExt(std::span<std::byte>(dirs).subspan(4, 2), cv.pl_rx));
    ASSERT_TRUE(starcom::ccsds::encodeSetPhy(std::span<std::byte>(dirs).subspan(6, 2), cv.rx, false));

    std::array<std::byte, 16> spdu{};
    const auto enc = starcom::ccsds::encodeType1Spdus(spdu, dirs);
    ASSERT_TRUE(enc.has_value());

    rc::starcom_adapt::CommCatalogSelection sel{};
    ASSERT_TRUE(rc::starcom_adapt::decode_comm_directives(
        starcom::ccsds::extractType1Directives(std::span<const std::byte>(spdu.data(), *enc)),
        sel));
    EXPECT_TRUE(sel.is_fsk);
    // Remote / Responder (Vehicle): TX = sel.tx_idx (256k), RX = sel.rx_idx (16k).
    EXPECT_EQ(sel.tx_idx, 7U);
    EXPECT_EQ(sel.rx_idx, 3U);
    // Caller (Station): TX = sel.rx_idx (16k), RX = sel.tx_idx (256k).
    EXPECT_EQ(rc::kFskCatalogTable[sel.rx_idx].symbol_rate_bps, 16000U);
    EXPECT_EQ(rc::kFskCatalogTable[sel.tx_idx].symbol_rate_bps, 256000U);
}

TEST(Stage3bFskRadioBridge, K7SurvivorRenormalizationAndPhaseFlipRecovery) {
    reset_hw(false);
    Sx1276Fsk fsk{};
    ASSERT_EQ(sx1276_fsk_init(&fsk, kCs, kRst, kIrq,
                              rc::ao_radio_fsk_cfg_from_idx(7U)),
              Sx1276Status::kOk);
    rc::ao_radio_fsk_bridge_init(g_tx_bridge, 7U, 7U);
    rc::ao_radio_fsk_bridge_init(g_rx_bridge, 7U, 7U);
    g_tx_bridge.chip_idx = 7U;
    g_rx_bridge.chip_idx = 7U;
    ASSERT_EQ(sx1276_fsk_start_rx(&fsk), Sx1276Status::kOk);

    // Encode 8 long PLTUs (> 1600 info bytes -> > 12800 bits) and inject 1-symbol slip + periodic
    // channel bit errors to trigger multiple uint8_t metric >= 128 renormalizations and phase flip.
    std::vector<std::vector<uint8_t>> expected_pltus;
    std::vector<uint8_t> combined_chan;
    for (uint8_t f = 0U; f < 8U; ++f) {
        std::vector<uint8_t> pltu = build_test_pltu(static_cast<uint8_t>(20U + f), 1U, 200U);
        expected_pltus.push_back(pltu);
        ASSERT_TRUE(rc::ao_radio_fsk_start_tx(fsk, g_tx_bridge, pltu.data(),
                                              static_cast<uint16_t>(pltu.size()), false));
        rc::sx1276_pio_test_advance_tx_words(g_tx_bridge.tx_expected_words, 10000ULL + f);
        rc::sx1276_pio_test_tx_dma_complete();
        ASSERT_EQ(rc::ao_radio_fsk_poll_tx(fsk, g_tx_bridge), Sx1276TxPollResult::kDone);
        const size_t nbytes = g_tx_bridge.tx_expected_words * 4U;
        const uint8_t* raw = reinterpret_cast<const uint8_t*>(g_tx_bridge.tx_octets);
        combined_chan.insert(combined_chan.end(),
                             raw + rc::kFskDefaultPreambleOctets, raw + nbytes);
    }

    // Inject sparse channel errors (1 bit every 29 bytes) inside stream to force >= 128 renorm.
    for (size_t i = 40U; i < combined_chan.size(); i += 29U) {
        combined_chan[i] ^= 0x04U;
    }

    // Shift by 1 symbol (odd phase) with leading noise word to force auto node-sync flip.
    std::vector<uint32_t> rx_words;
    shift_bytes_to_rx_words(combined_chan.data(), combined_chan.size(), 1U, true, rx_words);
    ASSERT_EQ(sx1276_fsk_start_rx(&fsk), Sx1276Status::kOk);
    g_regs[sx1276::reg::kIrqFlags1] =
        sx1276::fsk_irq1::kPreambleDetect | sx1276::fsk_irq1::kRssi;
    g_regs[sx1276::reg::kRssiValue] = 150U;

    CaptureCtx cap{};
    rc::radio_top::ModemSample ms{};
    size_t fed = 0U;
    while (fed < rx_words.size()) {
        const size_t chunk = std::min<size_t>(16U, rx_words.size() - fed);
        rc::sx1276_pio_test_push_rx_words(
            &rx_words[fed], static_cast<uint32_t>(chunk), 20000ULL + fed);
        fed += chunk;
        g_regs[sx1276::reg::kRssiValue] = 150U;
        (void)rc::ao_radio_fsk_poll_rx(fsk, g_rx_bridge, ms, &on_pltu_cb, &cap);
    }
    for (int flush = 0; flush < 4; ++flush) {
        (void)rc::ao_radio_fsk_poll_rx(fsk, g_rx_bridge, ms, &on_pltu_cb, &cap);
    }
    EXPECT_GT(g_rx_bridge.rx_sync.conv.phase_flips, 0U);
    EXPECT_GE(cap.pltus.size(), 6U);
    EXPECT_EQ(g_rx_bridge.rx_overruns, 0U);
}

TEST(Stage3bFskRadioBridge, LowRateFskUsesCompactIdleBitsAndFitsTokenWindow) {
    EXPECT_EQ(rc::ao_radio_fsk_idle_info_bits(2000U), 64U);
    EXPECT_EQ(rc::ao_radio_fsk_idle_info_bits(4000U), 64U);
    EXPECT_EQ(rc::ao_radio_fsk_idle_info_bits(8000U), 128U);
    EXPECT_LE(rc::ao_radio_fsk_frame_air_ms(2000U, 15U), 300U);

    reset_hw();
    Sx1276Fsk fsk{};
    ASSERT_EQ(sx1276_fsk_init(&fsk, kCs, kRst, kIrq, rc::ao_radio_fsk_cfg_from_idx(0U)),
              Sx1276Status::kOk);
    rc::ao_radio_fsk_bridge_init(g_tx_bridge, 0U, 0U);
    rc::ao_radio_fsk_bridge_init(g_rx_bridge, 0U, 0U);
    g_tx_bridge.chip_idx = 0U;
    g_rx_bridge.chip_idx = 0U;

    const std::vector<uint8_t> pltu = build_test_pltu(91U, 0U, 3U);
    EXPECT_EQ(pltu.size(), 15U);
    ASSERT_TRUE(rc::ao_radio_fsk_start_tx(fsk, g_tx_bridge, pltu.data(),
                                          static_cast<uint16_t>(pltu.size()), false));
    EXPECT_LE(g_tx_bridge.tx_last_air_us, 310000U);
    rc::sx1276_pio_test_advance_tx_words(g_tx_bridge.tx_expected_words, 1000ULL);
    rc::sx1276_pio_test_tx_dma_complete();
    ASSERT_EQ(rc::ao_radio_fsk_poll_tx(fsk, g_tx_bridge), Sx1276TxPollResult::kDone);

    std::vector<uint32_t> rx_words;
    const size_t nbytes = g_tx_bridge.tx_expected_words * 4U;
    const uint8_t* raw = reinterpret_cast<const uint8_t*>(g_tx_bridge.tx_octets);
    shift_bytes_to_rx_words(raw + rc::kFskDefaultPreambleOctets,
                            nbytes - rc::kFskDefaultPreambleOctets, 0U, false, rx_words);
    ASSERT_EQ(sx1276_fsk_start_rx(&fsk), Sx1276Status::kOk);
    g_regs[sx1276::reg::kIrqFlags1] =
        sx1276::fsk_irq1::kPreambleDetect | sx1276::fsk_irq1::kRssi;
    g_regs[sx1276::reg::kRssiValue] = 156U;

    CaptureCtx cap{};
    rc::radio_top::ModemSample ms{};
    rc::sx1276_pio_test_push_rx_words(rx_words.data(), static_cast<uint32_t>(rx_words.size()),
                                      2000ULL);
    (void)rc::ao_radio_fsk_poll_rx(fsk, g_rx_bridge, ms, &on_pltu_cb, &cap);
    for (int flush = 0; flush < 3 && cap.pltus.empty(); ++flush) {
        (void)rc::ao_radio_fsk_poll_rx(fsk, g_rx_bridge, ms, &on_pltu_cb, &cap);
    }
    ASSERT_EQ(cap.pltus.size(), 1U);
    EXPECT_EQ(cap.pltus[0], pltu);
}

TEST(Stage4aTimingBridge, PioTxRxAsmCorrelationAt2kAnd256kAcrossIdleGaps) {
    for (uint8_t rate_idx : {uint8_t{0U}, uint8_t{7U}}) {
        reset_hw();
        Sx1276Fsk fsk{};
        ASSERT_EQ(sx1276_fsk_init(&fsk, kCs, kRst, kIrq,
                                  rc::ao_radio_fsk_cfg_from_idx(rate_idx)),
                  Sx1276Status::kOk);
        rc::ao_radio_fsk_bridge_init(g_tx_bridge, rate_idx, rate_idx);
        rc::ao_radio_fsk_bridge_init(g_rx_bridge, rate_idx, rate_idx);
        g_tx_bridge.chip_idx = rate_idx;
        g_rx_bridge.chip_idx = rate_idx;

        const uint32_t rate = rc::kFskCatalogTable[rate_idx].symbol_rate_bps;
        const std::vector<uint8_t> pltu = build_test_pltu(53U, 1U, 32U);
        ASSERT_TRUE(rc::ao_radio_fsk_start_tx(fsk, g_tx_bridge, pltu.data(),
                                              static_cast<uint16_t>(pltu.size()), false));
        const uint64_t t_tx_start_us = 1000000ULL;
        const uint64_t expected_tx_end_us = t_tx_start_us +
            ((static_cast<uint64_t>(g_tx_bridge.tx_expected_words) * 32ULL * 1000000ULL +
              (rate / 2ULL)) /
             rate);
        rc::sx1276_pio_test_advance_tx_words(g_tx_bridge.tx_expected_words, expected_tx_end_us);
        rc::sx1276_pio_test_tx_dma_complete();
        ASSERT_EQ(rc::ao_radio_fsk_poll_tx(fsk, g_tx_bridge), Sx1276TxPollResult::kDone);
        ASSERT_TRUE(g_tx_bridge.last_tx_asm_valid);
        EXPECT_EQ(g_tx_bridge.last_tx_asm_fsn, 53U);
        const uint64_t expected_tx_ref_us = t_tx_start_us +
            rc::fsk_expected_pre_asm_air_us(
                rate_idx, rc::kFskDefaultPreambleOctets,
                rc::ao_radio_fsk_idle_info_bits(rate), true) -
            ((1000000ULL + (rate / 2ULL)) / rate) +
            rc::fsk_tx_modem_delay_us(rate_idx);
        const int64_t tx_err = static_cast<int64_t>(g_tx_bridge.last_tx_asm_ref_us) -
                               static_cast<int64_t>(expected_tx_ref_us);
        EXPECT_LE(tx_err < 0 ? -tx_err : tx_err, static_cast<int64_t>(1000000ULL / rate + 50ULL));

        // Build RX stream with 4 words of unaligned prior idle (at exact start_rx + 0us),
        // then feed TX octets starting at known RF time t_rf_tx_start_us.
        ASSERT_EQ(sx1276_fsk_start_rx(&fsk), Sx1276Status::kOk);
        CaptureCtx cap{};
        rc::radio_top::ModemSample ms{};
        std::vector<uint32_t> idle_words(8U, 0xAAAAAAAAU);
        rc::sx1276_pio_test_push_rx_words(idle_words.data(),
                                          static_cast<uint32_t>(idle_words.size()),
                                          t_tx_start_us - 1000ULL);
        // Poll RX with decode_active == false (zero carrier) so those idle words are skipped.
        g_regs[sx1276::reg::kIrqFlags1] = 0U;
        (void)rc::ao_radio_fsk_poll_rx(fsk, g_rx_bridge, ms, &on_pltu_cb, &cap);
        EXPECT_TRUE(cap.pltus.empty());

        std::vector<uint32_t> rx_words;
        const size_t nbytes = g_tx_bridge.tx_expected_words * 4U;
        const uint8_t* raw = reinterpret_cast<const uint8_t*>(g_tx_bridge.tx_octets);
        shift_bytes_to_rx_words(raw, nbytes, 3U, false, rx_words);
        // Anchor the last word's timestamp including TX + RX modem delay + 3-bit shift.
        const uint64_t wire_bits = static_cast<uint64_t>(rx_words.size()) * 32ULL - 3ULL;
        const uint64_t rx_end_us = g_tx_bridge.last_tx_asm_ref_us -
            (static_cast<uint64_t>(rc::fsk_expected_pre_asm_air_us(
                rate_idx, rc::kFskDefaultPreambleOctets,
                rc::ao_radio_fsk_idle_info_bits(rate), true))) +
            rc::fsk_rx_modem_delay_us(rate_idx) +
            ((wire_bits * 1000000ULL + (rate / 2ULL)) / rate);
        g_regs[sx1276::reg::kIrqFlags1] =
            sx1276::fsk_irq1::kPreambleDetect | sx1276::fsk_irq1::kRssi;
        g_regs[sx1276::reg::kRssiValue] = 156U;
        rc::sx1276_pio_test_push_rx_words(rx_words.data(),
                                          static_cast<uint32_t>(rx_words.size()),
                                          rx_end_us);
        (void)rc::ao_radio_fsk_poll_rx(fsk, g_rx_bridge, ms, &on_pltu_cb, &cap);
        for (int flush = 0; flush < 3 && cap.pltus.empty(); ++flush) {
            (void)rc::ao_radio_fsk_poll_rx(fsk, g_rx_bridge, ms, &on_pltu_cb, &cap);
        }
        ASSERT_EQ(cap.pltus.size(), 1U);
        ASSERT_EQ(cap.asm_us.size(), 1U);
        const int64_t corr_err = static_cast<int64_t>(g_tx_bridge.last_tx_asm_ref_us) -
                                 static_cast<int64_t>(cap.asm_us[0]);
        EXPECT_LE(corr_err < 0 ? -corr_err : corr_err, 600LL)
            << "rate=" << rate << " corr_err=" << corr_err;
    }
}
