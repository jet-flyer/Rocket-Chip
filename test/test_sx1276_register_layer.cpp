// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Register read-back, LDRO, airtime, RegOcp, OpMode polling, and FEI math tests.

#include <gtest/gtest.h>
#include <stdint.h>

#include <atomic>
#include <string>
#include <vector>

#include "drivers/spi_bus.h"
#include "drivers/sx1276_lora.h"
#include "rocketchip/radio_config_airtime.h"
#include "rocketchip/radio_config_table.h"
#include "rocketchip/rc_log.h"

namespace rc { namespace rc_log_test {
extern "C" const char* host_capture_data();
extern "C" size_t host_capture_size();
extern "C" void host_capture_reset();
} }

static std::string captured_log() {
    return std::string(rc::rc_log_test::host_capture_data(),
                       rc::rc_log_test::host_capture_size());
}

namespace {

struct RegWrite {
    uint8_t reg;
    uint8_t val;
};

uint8_t g_regs[256] = {};
std::vector<RegWrite> g_writes;
uint8_t g_mismatch_reg = 0xFF;
uint8_t g_opmode_stale_left = 0;
uint8_t g_opmode_stale_value = 0;
bool g_opmode_hold = false;
constexpr uint8_t kOpModeStaleReads = 9;
constexpr uint8_t kOpModeModeMask = 0x07;
constexpr uint8_t kCs = 10U;
constexpr uint8_t kRst = 11U;
constexpr uint8_t kIrq = 12U;

Sx1276LoRa make_dev(uint8_t mode) {
    Sx1276LoRa dev{};
    dev.core.cs_pin = kCs;
    dev.core.initialized = true;
    dev.core.active_modem = Sx1276Modem::kLoRa;
    dev.core.op_mode = mode;
    dev.core.reg_write_ok = true;
    return dev;
}

void reset_fake() {
    for (uint8_t& r : g_regs) { r = 0U; }
    g_writes.clear();
    g_mismatch_reg = 0xFF;
    g_opmode_stale_left = 0;
    g_opmode_stale_value = 0;
    g_opmode_hold = false;
}

void seed_version() {
    g_regs[sx1276::reg::kVersion] = sx1276::kVersionExpected;
}

}  // namespace

std::atomic<uint32_t> g_spi_error_count{0};
bool spi_bus_init(void) { return true; }
bool spi_bus_ready(void) { return true; }
uint8_t spi_bus_read_reg(uint8_t cs_pin, uint8_t reg) {
    (void)cs_pin;
    if (reg == sx1276::reg::kOpMode && g_opmode_stale_left > 0U) {
        if (!g_opmode_hold) {
            --g_opmode_stale_left;
        }
        return g_opmode_stale_value;
    }
    return g_regs[reg];
}
void spi_bus_write_reg(uint8_t cs_pin, uint8_t reg, uint8_t val) {
    (void)cs_pin;
    if (reg == sx1276::reg::kOpMode) {
        const uint8_t old_mode =
            static_cast<uint8_t>(g_regs[reg] & kOpModeModeMask);
        const uint8_t new_mode = static_cast<uint8_t>(val & kOpModeModeMask);
        g_regs[reg] = (reg == g_mismatch_reg)
            ? static_cast<uint8_t>(val ^ 0xFFU)
            : val;
        if (new_mode != old_mode) {
            g_opmode_stale_value = static_cast<uint8_t>(
                (val & static_cast<uint8_t>(~kOpModeModeMask)) | old_mode);
            g_opmode_stale_left = kOpModeStaleReads;
        } else {
            g_opmode_stale_left = 0;
        }
        g_writes.push_back({reg, val});
        return;
    }
    g_regs[reg] = (reg == g_mismatch_reg)
        ? static_cast<uint8_t>(val ^ 0xFFU)
        : val;
    if (reg == sx1276::reg::kLna) {
        g_regs[reg] = static_cast<uint8_t>(g_regs[reg] & sx1276::kLnaReadbackMask);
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

TEST(Sx1276RegisterLayer, ReadbackMismatchIsDetectedAndReported) {
    reset_fake();
    Sx1276LoRa dev = make_dev(sx1276::mode::kStandby);
    g_mismatch_reg = sx1276::reg::kModemConfig1;

    const int8_t applied =
        sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw250, 7U, 5U, 15);

    EXPECT_EQ(applied, -1);
    EXPECT_FALSE(dev.core.reg_write_ok);
}

TEST(Sx1276RegisterLayer, LdroRequiredMatchesSymbolTimeRule) {
    EXPECT_FALSE(sx1276::ldro_required(7, 125));
    EXPECT_FALSE(sx1276::ldro_required(10, 125));
    EXPECT_TRUE(sx1276::ldro_required(11, 125));
    EXPECT_FALSE(sx1276::ldro_required(11, 250));
    EXPECT_TRUE(sx1276::ldro_required(12, 125));
    EXPECT_TRUE(sx1276::ldro_required(12, 250));
    EXPECT_FALSE(sx1276::ldro_required(12, 500));
}

TEST(Sx1276RegisterLayer, ApplySetsLdroFromSfAndBw) {
    reset_fake();
    Sx1276LoRa dev = make_dev(sx1276::mode::kStandby);
    (void)sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw125, 12U, 5U, 15);
    EXPECT_TRUE(dev.core.reg_write_ok);
    EXPECT_NE((g_regs[sx1276::reg::kModemConfig3] & 0x08U), 0U);
    EXPECT_NE((g_regs[sx1276::reg::kModemConfig3] & 0x04U), 0U);

    (void)sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw500, 7U, 5U, 15);
    EXPECT_EQ((g_regs[sx1276::reg::kModemConfig3] & 0x08U), 0U);
    EXPECT_NE((g_regs[sx1276::reg::kModemConfig3] & 0x04U), 0U);
}

TEST(Sx1276RegisterLayer, OcpRegisterWrittenForHighestPower) {
    reset_fake();
    Sx1276LoRa dev = make_dev(sx1276::mode::kStandby);
    const int8_t applied =
        sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw125, 7U, 5U, 15);
    EXPECT_EQ(applied, 15);
    EXPECT_TRUE(dev.core.reg_write_ok);
    EXPECT_EQ(g_regs[sx1276::reg::kOcp], sx1276::kOcpRegFor20dBm);
    EXPECT_EQ(sx1276_core_read_ocp_reg(&dev.core), sx1276::kOcpRegFor20dBm);
    EXPECT_EQ(sx1276::ocp_imax_ma(sx1276::kOcpRegFor20dBm), 140U);
    EXPECT_EQ(sx1276::ocp_imax_ma(0x2B), 100U);
}

TEST(Sx1276RegisterLayer, AirtimeMatchesDatasheetGoldens) {
    EXPECT_EQ(sx1276::lora_airtime_us(7, 125, 69, 5), 128256U);
    EXPECT_EQ(sx1276::lora_airtime_us(7, 250, 69, 5), 64128U);
    EXPECT_EQ(sx1276::lora_airtime_us(7, 500, 69, 5), 32064U);
    EXPECT_EQ(sx1276::lora_airtime_us(7, 125, 14, 5), 46336U);
    EXPECT_EQ(sx1276::lora_airtime_us(7, 125, 69), 128256U);
    EXPECT_EQ(sx1276::lora_airtime_us(7, 125, 69, 6), 149760U);
    EXPECT_EQ(sx1276::lora_airtime_us(7, 125, 69, 7), 171264U);
    EXPECT_EQ(sx1276::lora_airtime_us(7, 125, 69, 8), 192768U);
    EXPECT_EQ(sx1276::lora_airtime_us(12, 125, 14, 5), 1155072U);
}

TEST(Sx1276RegisterLayer, AirtimeMatchesRateTablePresets) {
    for (size_t i = 0; i < rc::kRadioConfigTableSize; ++i) {
        const auto& e = rc::kRadioConfigTable[i];
        const uint32_t us =
            rc::radio_preset_airtime_us(e, rc::kRadioConfigNavPltuBytes);
        const uint32_t want = rc::radio_config_lora_airtime_us(
            e.sf, e.bw_khz, rc::kRadioConfigNavPltuBytes, e.cr);
        EXPECT_EQ(us, want) << "preset " << i;
    }
}

TEST(Sx1276RegisterLayer, InitPassesWhenLnaGainReadsZero) {
    reset_fake();
    seed_version();
    Sx1276LoRa dev{};
    rc::rc_log_test::host_capture_reset();

    EXPECT_TRUE(sx1276_lora_init(&dev, kCs, kRst, kIrq));
    EXPECT_TRUE(dev.core.chip_present);
    EXPECT_TRUE(dev.core.reg_write_ok);
    EXPECT_TRUE(dev.core.initialized);
    EXPECT_EQ(g_regs[sx1276::reg::kLna] & sx1276::kLnaReadbackMask,
              static_cast<uint8_t>(0x23U & sx1276::kLnaReadbackMask));
    EXPECT_EQ(g_regs[sx1276::reg::kLna] & static_cast<uint8_t>(~sx1276::kLnaReadbackMask), 0U);
    EXPECT_EQ(captured_log().find("config read-back failed"), std::string::npos);
    EXPECT_EQ(captured_log().find("not detected"), std::string::npos);
}

TEST(Sx1276RegisterLayer, InitDetectsLnaBoostMismatch) {
    reset_fake();
    seed_version();
    g_mismatch_reg = sx1276::reg::kLna;
    Sx1276LoRa dev{};
    rc::rc_log_test::host_capture_reset();

    EXPECT_FALSE(sx1276_lora_init(&dev, kCs, kRst, kIrq));
    EXPECT_TRUE(dev.core.chip_present);
    EXPECT_FALSE(dev.core.reg_write_ok);
    EXPECT_FALSE(dev.core.initialized);
    const std::string log = captured_log();
    EXPECT_NE(log.find("register read-back mismatch reg=0x0c"), std::string::npos);
    EXPECT_NE(log.find("RADIO: config read-back failed"), std::string::npos);
    EXPECT_EQ(log.find("not detected"), std::string::npos);
}

TEST(Sx1276RegisterLayer, ConfigReadbackFailureLogsDistinctMessage) {
    reset_fake();
    seed_version();
    g_mismatch_reg = sx1276::reg::kModemConfig1;
    Sx1276LoRa dev{};
    rc::rc_log_test::host_capture_reset();

    EXPECT_FALSE(sx1276_lora_init(&dev, kCs, kRst, kIrq));
    EXPECT_TRUE(dev.core.chip_present);
    EXPECT_FALSE(dev.core.reg_write_ok);
    const std::string log = captured_log();
    EXPECT_NE(log.find("RADIO: config read-back failed"), std::string::npos);
    EXPECT_EQ(log.find("not detected"), std::string::npos);
}

TEST(Sx1276RegisterLayer, MissingChipDoesNotLogConfigReadbackFailed) {
    reset_fake();
    Sx1276LoRa dev{};
    rc::rc_log_test::host_capture_reset();

    EXPECT_FALSE(sx1276_lora_init(&dev, kCs, kRst, kIrq));
    EXPECT_FALSE(dev.core.chip_present);
    EXPECT_FALSE(dev.core.initialized);
    const std::string log = captured_log();
    EXPECT_EQ(log.find("config read-back failed"), std::string::npos);
    EXPECT_EQ(log.find("register read-back mismatch"), std::string::npos);
}

TEST(Sx1276RegisterLayer, ImmediateOpModeCompareSeesOldModeBits) {
    reset_fake();
    g_regs[sx1276::reg::kOpMode] = sx1276::kLoRaMode;
    spi_bus_write_reg(kCs, sx1276::reg::kOpMode,
                      static_cast<uint8_t>(sx1276::kLoRaMode | sx1276::mode::kStandby));
    const uint8_t first = spi_bus_read_reg(kCs, sx1276::reg::kOpMode);
    EXPECT_EQ(first, sx1276::kLoRaMode);

    reset_fake();
    seed_version();
    Sx1276LoRa dev{};
    rc::rc_log_test::host_capture_reset();
    EXPECT_TRUE(sx1276_lora_init(&dev, kCs, kRst, kIrq));
    EXPECT_TRUE(dev.core.chip_present);
    EXPECT_TRUE(dev.core.reg_write_ok);
    EXPECT_TRUE(dev.core.initialized);
    EXPECT_EQ(g_regs[sx1276::reg::kOpMode] & 0x87U,
              static_cast<uint8_t>(sx1276::kLoRaMode | sx1276::mode::kStandby));
    EXPECT_EQ(captured_log().find("config read-back failed"), std::string::npos);
}

TEST(Sx1276RegisterLayer, OpModeTransitionTimeoutFailsInit) {
    reset_fake();
    seed_version();
    g_opmode_hold = true;
    Sx1276LoRa dev{};
    rc::rc_log_test::host_capture_reset();

    EXPECT_FALSE(sx1276_lora_init(&dev, kCs, kRst, kIrq));
    EXPECT_TRUE(dev.core.chip_present);
    EXPECT_FALSE(dev.core.reg_write_ok);
    EXPECT_FALSE(dev.core.initialized);
    const std::string log = captured_log();
    EXPECT_NE(log.find("register read-back mismatch reg=0x01"), std::string::npos);
    EXPECT_NE(log.find("RADIO: config read-back failed"), std::string::npos);
    EXPECT_EQ(log.find("not detected"), std::string::npos);
}

TEST(Sx1276RegisterLayer, FeiSignExtensionAndScaleMath) {
    EXPECT_EQ(sx1276::fei_raw_to_signed20(0x00, 0x00, 0x00), 0);
    EXPECT_EQ(sx1276::fei_raw_to_signed20(0xF0, 0x00, 0x01), 1);
    EXPECT_EQ(sx1276::fei_raw_to_signed20(0x0F, 0xFF, 0xFF), -1);
    EXPECT_EQ(sx1276::fei_raw_to_signed20(0xA7, 0xFF, 0xFF), 524287);
    EXPECT_EQ(sx1276::fei_raw_to_signed20(0x08, 0x00, 0x00), -524288);

    EXPECT_EQ(sx1276::fei_error_hz(0, 250), 0);
    EXPECT_EQ(sx1276::fei_error_hz(1000, 0), 0);
    EXPECT_EQ(sx1276::fei_error_ppm_x10(1000, 0, 915000000U), 0);
    EXPECT_EQ(sx1276::fei_error_ppm_x10(1000, 250, 0U), 0);

    EXPECT_EQ(sx1276::fei_error_hz(38147, 125), 5000);
    EXPECT_EQ(sx1276::fei_error_hz(38147, 250), 10000);
    EXPECT_EQ(sx1276::fei_error_hz(38147, 500), 20000);
    EXPECT_EQ(sx1276::fei_error_hz(-38147, 250), -10000);
    EXPECT_EQ(sx1276::fei_error_ppm_x10(38147, 125, 915000000U), 55);
    EXPECT_EQ(sx1276::fei_error_ppm_x10(38147, 250, 915000000U), 109);
    EXPECT_EQ(sx1276::fei_error_ppm_x10(38147, 500, 915000000U), 219);
    EXPECT_EQ(sx1276::fei_error_ppm_x10(-38147, 250, 915000000U), -109);
}

TEST(Sx1276RegisterLayer, RecvReadsFeiOnValidPacketOnly) {
    reset_fake();
    seed_version();
    Sx1276LoRa dev{};
    EXPECT_TRUE(sx1276_lora_init(&dev, kCs, kRst, kIrq));
    EXPECT_FALSE(dev.last_fei_valid);
    EXPECT_EQ(dev.last_fei_raw, 0);

    g_regs[sx1276::reg::kIrqFlags] = sx1276::lora_irq::kRxDone;
    g_regs[sx1276::reg::kRxNbBytes] = 4;
    g_regs[sx1276::reg::kFifoRxCurrent] = 0;
    g_regs[sx1276::reg::kFeiMsb] = 0xAF;
    g_regs[sx1276::reg::kFeiMid] = 0x6A;
    g_regs[sx1276::reg::kFeiLsb] = 0xFD;
    uint8_t buf[16] = {};
    EXPECT_EQ(sx1276_lora_recv(&dev, buf, sizeof(buf)), 4U);
    EXPECT_TRUE(dev.last_fei_valid);
    EXPECT_EQ(dev.last_fei_raw, -38147);

    g_regs[sx1276::reg::kIrqFlags] = static_cast<uint8_t>(
        sx1276::lora_irq::kRxDone | sx1276::lora_irq::kPayloadCrcErr);
    g_regs[sx1276::reg::kFeiMsb] = 0x01;
    g_regs[sx1276::reg::kFeiMid] = 0x23;
    g_regs[sx1276::reg::kFeiLsb] = 0x45;
    EXPECT_EQ(sx1276_lora_recv(&dev, buf, sizeof(buf)), 0U);
    EXPECT_TRUE(dev.last_crc_err);
    EXPECT_TRUE(dev.last_fei_valid);
    EXPECT_EQ(dev.last_fei_raw, -38147);
}
