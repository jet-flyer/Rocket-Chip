// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Stage 2b Host Tests: OEM Hardware Safety Bounds (kHardCeilingUs, +20 dBm
// 99x 1% duty-cycle cooldown), Sleep LongRangeMode switch, 915 MHz
// RegImageCal, FSK DS Table 7 bounds, §3.6(1) Part 15 guard, and
// OOK->FSK Continuous Mode TX/RX/ModemSample integration.

#include <gtest/gtest.h>
#include <stdint.h>

#include <atomic>
#include <vector>

#include "drivers/spi_bus.h"
#include "drivers/sx1276_fsk.h"
#include "drivers/sx1276_lora.h"
#include "host_stub_counters.h"
#include "rocketchip/fsk_catalog_gen.h"
#include "safety/rf_tx_kill.h"

namespace {

struct RegWrite {
    uint8_t reg;
    uint8_t val;
};

uint8_t g_regs[256] = {};
std::vector<RegWrite> g_writes;
bool g_image_cal_stuck = false;
bool g_force_opmode_readback = false;
uint8_t g_forced_opmode_val = 0U;
constexpr uint8_t kCs = 10U;
constexpr uint8_t kRst = 11U;
constexpr uint8_t kIrq = 12U;

void reset_fake() {
    host_stub::reset();
    rc::sx1276_pio_test_reset();
    rc::rf_tx_kill_test_reset();
    for (uint8_t& r : g_regs) { r = 0U; }
    g_writes.clear();
    g_image_cal_stuck = false;
    g_force_opmode_readback = false;
    g_forced_opmode_val = 0U;
    g_regs[sx1276::reg::kVersion] = sx1276::kVersionExpected;
}

Sx1276FskConfig make_256k_h05_cfg() {
    Sx1276FskConfig cfg{};
    cfg.freq_hz = 915000000U;
    cfg.bitrate_bps = 256000U;
    cfg.fdev_hz = 64000U;  // h = 0.5, 64 + 128 = 192 <= 250 kHz
    cfg.rxbw_reg = 0x01U;  // 250 kHz
    cfg.afcbw_reg = 0x01U;
    cfg.bt_shaping = 2U;   // BT = 0.5
    cfg.power_dbm = 2;
    cfg.preamble_detect_afc = true;
    return cfg;
}

}  // namespace

std::atomic<uint32_t> g_spi_error_count{0};
bool spi_bus_init(void) { return true; }
bool spi_bus_ready(void) { return true; }
uint8_t spi_bus_read_reg(uint8_t cs_pin, uint8_t reg) {
    (void)cs_pin;
    if ((reg == sx1276::reg::kOpMode) && g_force_opmode_readback) {
        return g_forced_opmode_val;
    }
    return g_regs[reg];
}
void spi_bus_write_reg(uint8_t cs_pin, uint8_t reg, uint8_t val) {
    (void)cs_pin;
    if (reg == sx1276::reg::kImageCal) {
        g_regs[reg] = g_image_cal_stuck
            ? static_cast<uint8_t>(val | sx1276::kImageCalRunningMask)
            : static_cast<uint8_t>(val & static_cast<uint8_t>(~sx1276::kImageCalRunningMask));
    } else if (reg == sx1276::reg::kLna) {
        g_regs[reg] = static_cast<uint8_t>(val & sx1276::kLnaReadbackMask);
    } else if (reg == sx1276::reg::kIrqFlags1) {
        g_regs[reg] = static_cast<uint8_t>(g_regs[reg] & static_cast<uint8_t>(~val));
    } else {
        g_regs[reg] = val;
    }
    g_writes.push_back({reg, val});
}
void spi_bus_read_burst(uint8_t cs_pin, uint8_t reg, uint8_t* buf, size_t len) {
    (void)cs_pin;
    (void)reg;
    for (size_t i = 0; i < len; ++i) { buf[i] = 0U; }
}
void spi_bus_write_burst(uint8_t cs_pin, uint8_t reg, const uint8_t* buf, size_t len) {
    (void)cs_pin;
    (void)reg;
    (void)buf;
    (void)len;
}

TEST(Sx1276OemAndFsk, HardCeilingClampsCannotBeBypassed) {
    reset_fake();
    Sx1276Core core{};
    ASSERT_EQ(sx1276_core_detect(&core, kCs, kRst, kIrq), Sx1276Status::kOk);

    uint64_t clamped_us = 0ULL;
    ASSERT_EQ(sx1276_core_tx_begin(&core, 30000000ULL, 17, &clamped_us), Sx1276Status::kOk);
    EXPECT_EQ(clamped_us, 10000000ULL);
    EXPECT_EQ(rc::rf_tx_kill_test_last_ticks(), 1000000U);  // 10.0 s @ 100 kHz
    sx1276_core_tx_abort(&core);

    ASSERT_EQ(sx1276_core_tx_begin(&core, 5000000ULL, 20, &clamped_us), Sx1276Status::kOk);
    EXPECT_EQ(clamped_us, 100000ULL);
    EXPECT_EQ(rc::rf_tx_kill_test_last_ticks(), 10000U);  // 100 ms @ 100 kHz
    sx1276_core_tx_abort(&core);
}

TEST(Sx1276OemAndFsk, Plus20DbmCooldownEnforces99xAndCannotBeBypassed) {
    reset_fake();
    Sx1276LoRa dev{};
    ASSERT_TRUE(sx1276_lora_init(&dev, kCs, kRst, kIrq));
    sx1276_lora_set_tx_high_power(&dev, true);
    ASSERT_EQ(sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw125, 7U, 5U, 20), 20);
    sx1276_lora_set_tx_timeout_us(&dev, 500000U);
    EXPECT_EQ(dev.tx_timeout_us, 100000U);  // Clamped to +20 dBm OEM ceiling (100 ms)

    host_stub::g_nowUs = 1000000ULL;
    const uint8_t payload[4] = {1U, 2U, 3U, 4U};
    ASSERT_EQ(sx1276_lora_send_start_status(&dev, payload, 4U), Sx1276Status::kOk);

    // Finish TX after 50 ms on air.
    host_stub::g_nowUs = 1050000ULL;
    g_regs[sx1276::reg::kIrqFlags] = sx1276::lora_irq::kTxDone;
    ASSERT_EQ(sx1276_lora_send_poll(&dev), Sx1276TxPollResult::kDone);
    EXPECT_EQ(dev.core.next_tx_allowed_us, 1050000ULL + (99ULL * 50000ULL));

    // Drop power to +2 dBm and even reinit — cooldown must NOT be bypassed.
    sx1276_lora_hold_tx_settings(&dev, sx1276::kLoRaBw125, 7U, 5U, 2);
    host_stub::g_nowUs = 2000000ULL;
    const std::size_t before_reject = g_writes.size();
    EXPECT_EQ(sx1276_lora_send_start_status(&dev, payload, 4U),
              Sx1276Status::kErrDutyCycleLimit);
    EXPECT_EQ(dev.core.duty_cycle_rejects, 1U);
    EXPECT_EQ(g_writes.size(), before_reject);

    // Even re-init preserves cooldown and fault telemetry.
    ASSERT_TRUE(sx1276_lora_init(&dev, kCs, kRst, kIrq));
    EXPECT_EQ(sx1276_lora_send_start_status(&dev, payload, 4U),
              Sx1276Status::kErrDutyCycleLimit);

    // Advance past 99x cooldown window -> TX allowed.
    host_stub::g_nowUs = 1050000ULL + (99ULL * 50000ULL);
    EXPECT_EQ(sx1276_lora_send_start_status(&dev, payload, 4U), Sx1276Status::kOk);
}

TEST(Sx1276OemAndFsk, ModemSwitchUsesSleepAndRuns915MHzImageCal) {
    reset_fake();
    g_regs[sx1276::reg::kOpMode] = sx1276::kLoRaMode | sx1276::mode::kStandby;

    Sx1276Fsk fsk{};
    ASSERT_EQ(sx1276_fsk_init(&fsk, kCs, kRst, kIrq, make_256k_h05_cfg()), Sx1276Status::kOk);
    EXPECT_TRUE(fsk.core.image_cal_done);

    // Verify LongRangeMode switched only in Sleep: 0x80 (LoRa Sleep) -> 0x00 (FSK Sleep) -> 0x01 (FSK Standby).
    int idx_lora_sleep = -1;
    int idx_fsk_sleep = -1;
    int idx_img_cal = -1;
    for (int i = 0; i < static_cast<int>(g_writes.size()); ++i) {
        if ((g_writes[i].reg == sx1276::reg::kOpMode) &&
            (g_writes[i].val == 0x80U) && (idx_lora_sleep < 0)) {
            idx_lora_sleep = i;
        }
        if ((g_writes[i].reg == sx1276::reg::kOpMode) &&
            (g_writes[i].val == 0x00U) && (idx_fsk_sleep < 0)) {
            idx_fsk_sleep = i;
        }
        if ((g_writes[i].reg == sx1276::reg::kImageCal) && (idx_img_cal < 0)) {
            idx_img_cal = i;
        }
    }
    ASSERT_GE(idx_lora_sleep, 0);
    ASSERT_GT(idx_fsk_sleep, idx_lora_sleep);
    ASSERT_GT(idx_img_cal, idx_fsk_sleep);

    EXPECT_EQ(g_regs[sx1276::reg::kPacketConfig2], 0x00U);  // DataMode = 0 Continuous
    EXPECT_EQ(g_regs[sx1276::reg::kRxConfig], 0x1EU);
    EXPECT_EQ(g_regs[sx1276::reg::kPreambleDetect], 0xC4U);
    EXPECT_EQ(g_regs[sx1276::reg::kAfcFei], 0x01U);
    EXPECT_EQ(g_regs[sx1276::reg::kPaRamp], 0x49U);         // BT = 0.5 + 40 us
    EXPECT_EQ(g_regs[sx1276::reg::kOcp], sx1276::kOcpRegFor20dBm);

    // Timeout if RegImageCal bit 5 never clears.
    reset_fake();
    g_image_cal_stuck = true;
    Sx1276Fsk fsk_timeout{};
    EXPECT_EQ(sx1276_fsk_init(&fsk_timeout, kCs, kRst, kIrq, make_256k_h05_cfg()),
              Sx1276Status::kErrTimeout);
}

TEST(Sx1276OemAndFsk, FskRejectsTable7OverflowAndPart15Power) {
    reset_fake();
    Sx1276FskConfig bad_h = make_256k_h05_cfg();
    bad_h.fdev_hz = 128000U;  // h = 1.0 @ 256 kb/s -> 128 + 128 = 256 > 250 kHz
    EXPECT_EQ(sx1276_fsk_validate_config(bad_h), Sx1276Status::kErrTable7Bounds);

    Sx1276Fsk fsk{};
    EXPECT_EQ(sx1276_fsk_init(&fsk, kCs, kRst, kIrq, bad_h), Sx1276Status::kErrTable7Bounds);

    for (const int8_t pwr : {int8_t{3}, int8_t{10}, int8_t{17}, int8_t{20}}) {
        Sx1276FskConfig bad_pwr = make_256k_h05_cfg();
        bad_pwr.power_dbm = pwr;
        EXPECT_EQ(sx1276_fsk_validate_config(bad_pwr), Sx1276Status::kErrRegulatoryLocked);
        EXPECT_EQ(sx1276_fsk_init(&fsk, kCs, kRst, kIrq, bad_pwr),
                  Sx1276Status::kErrRegulatoryLocked);
    }

    for (size_t i = 0U; i < rc::kFskCatalogSize; ++i) {
        const auto& e = rc::kFskCatalogTable[i];
        Sx1276FskConfig cat_cfg{};
        cat_cfg.freq_hz = 915000000U;
        cat_cfg.bitrate_bps = e.symbol_rate_bps;
        cat_cfg.fdev_hz = e.fdev_hz;
        cat_cfg.rxbw_reg = e.rxbw_reg;
        cat_cfg.afcbw_reg = e.afcbw_reg;
        cat_cfg.bt_shaping = e.bt_shaping;
        cat_cfg.power_dbm = e.power_dbm;
        cat_cfg.preamble_detect_afc = e.preamble_detect_afc;
        EXPECT_EQ(sx1276_fsk_validate_config(cat_cfg), Sx1276Status::kOk);
    }
}

TEST(Sx1276OemAndFsk, FskContinuousTxOokTransitionKillAndRxSample) {
    reset_fake();
    Sx1276Fsk fsk{};
    ASSERT_EQ(sx1276_fsk_init(&fsk, kCs, kRst, kIrq, make_256k_h05_cfg()), Sx1276Status::kOk);

    // S51 OOK carrier-only -> RegOpMode = 0x23 and PIO2 SM3 armed.
    host_stub::g_nowUs = 10000ULL;
    ASSERT_EQ(sx1276_fsk_start_carrier_only(&fsk, 20000ULL), Sx1276Status::kOk);
    EXPECT_TRUE(fsk.carrier_only_active);
    EXPECT_TRUE(rc::rf_tx_kill_is_armed());
    EXPECT_EQ(g_regs[sx1276::reg::kOpMode], 0x23U);

    // S50 Continuous FSK stream -> transitions 0x23 -> 0x03 without Standby.
    const uint32_t words[2] = {0x352EF853U, 0xFAF32000U};
    ASSERT_EQ(sx1276_fsk_start_tx_stream(&fsk, words, 2U, 40000ULL), Sx1276Status::kOk);
    EXPECT_FALSE(fsk.carrier_only_active);
    EXPECT_TRUE(fsk.tx_streaming);
    EXPECT_EQ(g_regs[sx1276::reg::kOpMode], 0x03U);

    rc::sx1276_pio_test_tx_dma_complete();
    EXPECT_EQ(sx1276_fsk_feed_tx_words(&fsk, words, 2U), Sx1276Status::kOk);

    // Fault-injection stop (disarm_kill=false): simulate PIO2 SM3 autonomous expiry.
    ASSERT_EQ(sx1276_fsk_stop_tx(&fsk, false), Sx1276Status::kOk);
    EXPECT_TRUE(rc::rf_tx_kill_is_armed());
    rc::rf_tx_kill_test_simulate_expiry();
    EXPECT_TRUE(rc::rf_tx_kill_fired());
    EXPECT_TRUE(sx1276_core_tx_hard_expired(&fsk.core));
    sx1276_core_tx_end(&fsk.core, true);
    EXPECT_EQ(fsk.core.tx_hard_timeout_faults, 1U);
    rc::rf_tx_kill_clear_fault();

    // Continuous RX + circular drain + ModemSample mapping.
    ASSERT_EQ(sx1276_fsk_start_rx(&fsk), Sx1276Status::kOk);
    EXPECT_TRUE(fsk.rx_streaming);
    EXPECT_EQ(g_regs[sx1276::reg::kOpMode], 0x05U);

    const uint32_t rx_words[2] = {0x352EF853U, 0x11223344U};
    rc::sx1276_pio_test_push_rx_words(rx_words, 2U, 50000ULL);
    uint8_t out_bytes[8] = {};
    const rc::Sx1276RxDrainResult drain = sx1276_fsk_drain_rx(&fsk, out_bytes, sizeof(out_bytes));
    EXPECT_FALSE(drain.overrun);
    EXPECT_EQ(drain.bytes_read, 8U);
    EXPECT_EQ(out_bytes[0], 0x35U);
    EXPECT_EQ(out_bytes[7], 0x44U);

    // 1. Fresh RX with raw_rssi = 0x00 (FsRx pre-measurement) must not assert carrier_seen.
    g_regs[sx1276::reg::kIrqFlags1] = 0U;
    g_regs[sx1276::reg::kRssiValue] = 0x00U;
    const rc::radio_top::ModemSample ms_zero_rssi = sx1276_fsk_read_modem_sample(&fsk, false);
    EXPECT_FALSE(ms_zero_rssi.carrier_seen);
    EXPECT_EQ(fsk.last_rssi_dbm, -127);

    // 2. Fresh RX with off-mode wideband RSSI (no PreambleDetect) stays false.
    g_regs[sx1276::reg::kIrqFlags1] = sx1276::fsk_irq1::kRssi;
    g_regs[sx1276::reg::kRssiValue] = 140U;  // -70 dBm LoRa/ISM energy
    const rc::radio_top::ModemSample ms_rssi_only = sx1276_fsk_read_modem_sample(&fsk, false);
    EXPECT_FALSE(ms_rssi_only.carrier_seen);
    EXPECT_EQ(g_regs[sx1276::reg::kIrqFlags1], 0U);

    // 3. Fresh RX with PreambleDetect alone below RSSI threshold stays false.
    g_regs[sx1276::reg::kIrqFlags1] = sx1276::fsk_irq1::kPreambleDetect;
    g_regs[sx1276::reg::kRssiValue] = 200U;  // -100 dBm
    const rc::radio_top::ModemSample ms_pre_only = sx1276_fsk_read_modem_sample(&fsk, false);
    EXPECT_FALSE(ms_pre_only.carrier_seen);

    // 4. Qualified FSK preamble (kPreambleDetect | kRssi, -80 dBm) latches carrier_seen.
    g_regs[sx1276::reg::kIrqFlags1] =
        sx1276::fsk_irq1::kPreambleDetect | sx1276::fsk_irq1::kRssi;
    g_regs[sx1276::reg::kRssiValue] = 160U;  // -80 dBm
    g_regs[sx1276::reg::kFskFeiMsb] = 0xFFU;
    g_regs[sx1276::reg::kFskFeiLsb] = 0x5CU;  // -164 * 61.035 = -10010 Hz
    const rc::radio_top::ModemSample ms = sx1276_fsk_read_modem_sample(&fsk, true);
    EXPECT_TRUE(ms.carrier_seen);
    EXPECT_TRUE(ms.lock_seen);
    EXPECT_EQ(fsk.last_rssi_dbm, -80);
    EXPECT_EQ(fsk.last_fei_hz, -10010);
    EXPECT_EQ(g_regs[sx1276::reg::kIrqFlags1], 0U);

    // 5. While latched, live RSSI above -90 dBm sustains carrier_seen with flags cleared.
    g_regs[sx1276::reg::kRssiValue] = 140U;  // -70 dBm
    const rc::radio_top::ModemSample ms_live = sx1276_fsk_read_modem_sample(&fsk, false);
    EXPECT_TRUE(ms_live.carrier_seen);

    // 6. Below-threshold RSSI drops carrier_seen and clears rx_carrier_active.
    g_regs[sx1276::reg::kRssiValue] = 200U;  // -100 dBm < -90 dBm threshold
    const rc::radio_top::ModemSample ms_quiet = sx1276_fsk_read_modem_sample(&fsk, false);
    EXPECT_FALSE(ms_quiet.carrier_seen);
    EXPECT_FALSE(ms_quiet.lock_seen);

    // 7. Subsequent raw RSSI without a new PreambleDetect stays false.
    g_regs[sx1276::reg::kIrqFlags1] = sx1276::fsk_irq1::kRssi;
    g_regs[sx1276::reg::kRssiValue] = 140U;  // -70 dBm
    const rc::radio_top::ModemSample ms_after_drop = sx1276_fsk_read_modem_sample(&fsk, false);
    EXPECT_FALSE(ms_after_drop.carrier_seen);

    // 8. Short burst already ended before poll: qualified sticky flags report true once, then drop.
    g_regs[sx1276::reg::kIrqFlags1] =
        sx1276::fsk_irq1::kPreambleDetect | sx1276::fsk_irq1::kRssi;
    g_regs[sx1276::reg::kRssiValue] = 200U;  // -100 dBm
    const rc::radio_top::ModemSample ms_short_burst = sx1276_fsk_read_modem_sample(&fsk, false);
    EXPECT_TRUE(ms_short_burst.carrier_seen);
    const rc::radio_top::ModemSample ms_post_burst = sx1276_fsk_read_modem_sample(&fsk, false);
    EXPECT_FALSE(ms_post_burst.carrier_seen);

    ASSERT_EQ(sx1276_fsk_stop_rx(&fsk), Sx1276Status::kOk);
    EXPECT_FALSE(fsk.rx_streaming);
}

TEST(Sx1276OemAndFsk, FskStartRxAcceptsFsRxPreCarrierAndRejectsBadMode) {
    reset_fake();
    Sx1276Fsk fsk{};
    ASSERT_EQ(sx1276_fsk_init(&fsk, kCs, kRst, kIrq, make_256k_h05_cfg()), Sx1276Status::kOk);

    // Pre-carrier SX1276 continuous FSK with RxTrigger=PreambleDetect reads 0x04 (FsRx).
    g_force_opmode_readback = true;
    g_forced_opmode_val = static_cast<uint8_t>(sx1276::kFskMode | sx1276::mode::kFsRx);
    EXPECT_EQ(sx1276_fsk_start_rx(&fsk), Sx1276Status::kOk);
    EXPECT_TRUE(fsk.rx_streaming);
    EXPECT_TRUE(fsk.core.reg_write_ok);
    EXPECT_EQ(fsk.core.op_mode, sx1276::mode::kRxContinuous);
    EXPECT_EQ(fsk.core.active_modem, Sx1276Modem::kFsk);
    g_force_opmode_readback = false;
    ASSERT_EQ(sx1276_fsk_stop_rx(&fsk), Sx1276Status::kOk);

    // Standby, LoRa mode, or 0xFF bus glitch must fail kErrSpiVerify and stop PIO RX.
    for (uint8_t bad_val : {uint8_t{0x01U}, uint8_t{0x85U}, uint8_t{0xFFU}}) {
        g_force_opmode_readback = true;
        g_forced_opmode_val = bad_val;
        EXPECT_EQ(sx1276_fsk_start_rx(&fsk), Sx1276Status::kErrSpiVerify);
        EXPECT_FALSE(fsk.rx_streaming);
        EXPECT_FALSE(fsk.core.reg_write_ok);
        EXPECT_EQ(rc::sx1276_pio_mode(), rc::Sx1276PioMode::kIdle);
    }
    g_force_opmode_readback = false;
}
