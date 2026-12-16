// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Item 3 phase 3.2: register read-back, LDRO, airtime (CR and LDRO), RegOcp.
// Real src/drivers/rfm95w.cpp against a register-recording spi_bus fake,
// same style as test_rfm95w_config_standby.cpp. Host-only; no DEV_MODE gate.
// The fake models SX1276 LnaGain (0x0C bits 7:5) as chip-owned: a write
// of 0x23 reads back 0x03 (Buzz bench 2026-11-29). Old unmasked compare
// would fail init on that behavior.

#include <gtest/gtest.h>
#include <stdint.h>

#include <atomic>
#include <string>
#include <vector>

#include "drivers/rfm95w.h"
#include "drivers/spi_bus.h"
#include "rocketchip/radio_config_table.h"
#include "rocketchip/radio_config_airtime.h"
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
// After a RegOpMode write that changes Mode[2:0], those bits stay at the
// previous value for this many reads (LongRangeMode updates immediately).
// 9 is one more than the a2ba0336 8-read spin, so that old poll would fail
// the same way an immediate compare does (Buzz: wrote 0x81, read 0x80).
uint8_t g_opmode_stale_left = 0;
uint8_t g_opmode_stale_value = 0;
bool g_opmode_hold = false;
static constexpr uint8_t kOpModeStaleReads = 9;
static constexpr uint8_t kOpModeModeMask = 0x07;

constexpr uint8_t kCs = 10U;

rfm95w_t make_dev(uint8_t mode) {
    rfm95w_t dev{};
    dev.cs_pin = kCs;
    dev.initialized = true;
    dev.mode = mode;
    dev.reg_write_ok = true;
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

}  // namespace

std::atomic<uint32_t> g_spi_error_count{0};
bool spi_bus_init(void) { return true; }
bool spi_bus_ready(void) { return true; }
uint8_t spi_bus_read_reg(uint8_t cs_pin, uint8_t reg) {
    (void)cs_pin;
    if (reg == rfm95w::reg::kOpMode && g_opmode_stale_left > 0U) {
        // Hold keeps Mode[2:0] at the pre-write value forever (timeout path).
        if (!g_opmode_hold) {
            --g_opmode_stale_left;
        }
        return g_opmode_stale_value;
    }
    return g_regs[reg];
}
void spi_bus_write_reg(uint8_t cs_pin, uint8_t reg, uint8_t val) {
    (void)cs_pin;
    if (reg == rfm95w::reg::kOpMode) {
        const uint8_t old_mode =
            static_cast<uint8_t>(g_regs[reg] & kOpModeModeMask);
        const uint8_t new_mode = static_cast<uint8_t>(val & kOpModeModeMask);
        if (reg == g_mismatch_reg) {
            g_regs[reg] = static_cast<uint8_t>(val ^ 0xFFU);
        } else {
            g_regs[reg] = val;
        }
        if (new_mode != old_mode) {
            // LongRangeMode (and other non-Mode bits) follow the write;
            // Mode[2:0] stay at the old value for kOpModeStaleReads.
            g_opmode_stale_value = static_cast<uint8_t>(
                (val & static_cast<uint8_t>(~kOpModeModeMask)) | old_mode);
            g_opmode_stale_left = kOpModeStaleReads;
        } else {
            g_opmode_stale_left = 0;
        }
        g_writes.push_back({reg, val});
        return;
    }
    if (reg == g_mismatch_reg) {
        g_regs[reg] = static_cast<uint8_t>(val ^ 0xFFU);
    } else {
        g_regs[reg] = val;
    }
    // Chip-owned LnaGain 7:5 reads 000 in standby (wrote 0x23, read 0x03).
    // Boost / reserved bits 4:0 stay as stored (including a forced mismatch).
    if (reg == rfm95w::reg::kLna) {
        g_regs[reg] = static_cast<uint8_t>(
            g_regs[reg] & rfm95w::kLnaReadbackMask);
    }
    g_writes.push_back({reg, val});
}
void spi_bus_read_burst(uint8_t cs_pin, uint8_t reg, uint8_t* buf, size_t len) {
    (void)cs_pin;
    (void)reg;
    for (size_t i = 0; i < len; ++i) { buf[i] = 0U; }
}
void spi_bus_write_burst(uint8_t cs_pin, uint8_t reg, const uint8_t* buf,
                         size_t len) {
    (void)cs_pin;
    (void)reg;
    (void)buf;
    (void)len;
}

TEST(Rfm95wRegisterLayer, ReadbackMismatchIsDetectedAndReported) {
    reset_fake();
    rfm95w_t dev = make_dev(rfm95w::mode::kStandby);
    g_mismatch_reg = rfm95w::reg::kModemConfig1;

    const int8_t applied =
        rfm95w_apply_modem_config(&dev, rfm95w::kBw250, 7U, 5U, 15);

    EXPECT_EQ(applied, -1);
    EXPECT_FALSE(rfm95w_reg_writes_ok(&dev));
}

TEST(Rfm95wRegisterLayer, LdroRequiredMatchesSymbolTimeRule) {
    // SX1276 Rev 7 section 4.1.1.6: LDRO on when T_sym > 16 ms. LoRa-only.
    EXPECT_FALSE(rfm95w::ldro_required(7, 125));
    EXPECT_FALSE(rfm95w::ldro_required(10, 125));   // 8.192 ms
    EXPECT_TRUE(rfm95w::ldro_required(11, 125));    // 16.384 ms
    EXPECT_FALSE(rfm95w::ldro_required(11, 250));   // 8.192 ms
    EXPECT_TRUE(rfm95w::ldro_required(12, 125));    // 32.768 ms
    EXPECT_TRUE(rfm95w::ldro_required(12, 250));    // 16.384 ms
    EXPECT_FALSE(rfm95w::ldro_required(12, 500));   // 8.192 ms
}

TEST(Rfm95wRegisterLayer, ApplySetsLdroFromSfAndBw) {
    reset_fake();
    rfm95w_t dev = make_dev(rfm95w::mode::kStandby);
    (void)rfm95w_apply_modem_config(&dev, rfm95w::kBw125, 12U, 5U, 15);
    EXPECT_TRUE(rfm95w_reg_writes_ok(&dev));
    EXPECT_NE((g_regs[rfm95w::reg::kModemConfig3] & 0x08U), 0U);
    EXPECT_NE((g_regs[rfm95w::reg::kModemConfig3] & 0x04U), 0U);  // AgcAutoOn kept

    (void)rfm95w_apply_modem_config(&dev, rfm95w::kBw500, 7U, 5U, 15);
    EXPECT_EQ((g_regs[rfm95w::reg::kModemConfig3] & 0x08U), 0U);
    EXPECT_NE((g_regs[rfm95w::reg::kModemConfig3] & 0x04U), 0U);
}

TEST(Rfm95wRegisterLayer, OcpRegisterWrittenForHighestPower) {
    reset_fake();
    rfm95w_t dev = make_dev(rfm95w::mode::kStandby);
    const int8_t applied =
        rfm95w_apply_modem_config(&dev, rfm95w::kBw125, 7U, 5U, 15);
    EXPECT_EQ(applied, 15);
    EXPECT_TRUE(rfm95w_reg_writes_ok(&dev));
    EXPECT_EQ(g_regs[rfm95w::reg::kOcp], rfm95w::kOcpRegFor20dBm);
    EXPECT_EQ(rfm95w_read_ocp_reg(&dev), rfm95w::kOcpRegFor20dBm);
    EXPECT_EQ(rfm95w::ocp_imax_ma(rfm95w::kOcpRegFor20dBm), 140U);
    EXPECT_EQ(rfm95w::ocp_imax_ma(0x2B), 100U);  // reset Imax
}

TEST(Rfm95wRegisterLayer, AirtimeMatchesDatasheetGoldens) {
    // Explicit header, CRC on, 8-sym preamble, SX1276 Rev 7 section 4.1.1.6.
    // Existing CR 4/5, LDRO-off goldens (must not move):
    EXPECT_EQ(rfm95w_airtime_us(7, 125, 69, 5), 128256U);
    EXPECT_EQ(rfm95w_airtime_us(7, 250, 69, 5), 64128U);
    EXPECT_EQ(rfm95w_airtime_us(7, 500, 69, 5), 32064U);
    EXPECT_EQ(rfm95w_airtime_us(7, 125, 14, 5), 46336U);
    // Default cr stays 4/5 so the 3-argument form is unchanged:
    EXPECT_EQ(rfm95w_airtime_us(7, 125, 69), 128256U);

    // CR other than 4/5, same SF7/BW125/69, LDRO off:
    // chunks = ceil((8*69 - 4*7 + 44) / 28) = 21; n = 8 + 21*cr.
    EXPECT_EQ(rfm95w_airtime_us(7, 125, 69, 6), 149760U);
    EXPECT_EQ(rfm95w_airtime_us(7, 125, 69, 7), 171264U);
    EXPECT_EQ(rfm95w_airtime_us(7, 125, 69, 8), 192768U);

    // LDRO on: SF12 / BW125, T_sym = 32768 us, DE=1, PL=14, CR 4/5.
    EXPECT_EQ(rfm95w_airtime_us(12, 125, 14, 5), 1155072U);
}

TEST(Rfm95wRegisterLayer, AirtimeMatchesRateTablePresets) {
    for (size_t i = 0; i < rc::kRadioConfigTableSize; ++i) {
        const auto& e = rc::kRadioConfigTable[i];
        const uint32_t us =
            rc::radio_preset_airtime_us(e, rc::kRadioConfigNavPltuBytes);
        const uint32_t want = rc::radio_config_lora_airtime_us(
            e.sf, e.bw_khz, rc::kRadioConfigNavPltuBytes, e.cr);
        EXPECT_EQ(us, want) << "preset " << i;
        if ((e.sf == 7U) && (e.cr == 5U) && (e.bw_khz == 125U)) {
            EXPECT_EQ(us, 128256U) << "preset " << i;
        }
        if ((e.sf == 7U) && (e.cr == 5U) && (e.bw_khz == 250U)) {
            EXPECT_EQ(us, 64128U) << "preset " << i;
        }
        if ((e.sf == 7U) && (e.cr == 5U) && (e.bw_khz == 500U)) {
            EXPECT_EQ(us, 32064U) << "preset " << i;
        }
    }
}

constexpr uint8_t kRst = 11U;
constexpr uint8_t kIrq = 12U;

static void seed_version() {
    g_regs[rfm95w::reg::kVersion] = rfm95w::kVersionExpected;
}

TEST(Rfm95wRegisterLayer, InitPassesWhenLnaGainReadsZero) {
    // Models Buzz 2026-11-29: LnaGain 7:5 reads 000 after writing 0x23.
    // Unmasked compare would fail init here (wrote 0x23, read 0x03).
    reset_fake();
    seed_version();
    rfm95w_t dev{};
    rc::rc_log_test::host_capture_reset();

    EXPECT_TRUE(rfm95w_init(&dev, kCs, kRst, kIrq));
    EXPECT_TRUE(rfm95w_chip_present(&dev));
    EXPECT_TRUE(rfm95w_reg_writes_ok(&dev));
    EXPECT_TRUE(dev.initialized);
    EXPECT_EQ(g_regs[rfm95w::reg::kLna] & rfm95w::kLnaReadbackMask,
              static_cast<uint8_t>(0x23 & rfm95w::kLnaReadbackMask));
    EXPECT_EQ(g_regs[rfm95w::reg::kLna] & static_cast<uint8_t>(~rfm95w::kLnaReadbackMask),
              0U);
    EXPECT_EQ(captured_log().find("config read-back failed"), std::string::npos);
    EXPECT_EQ(captured_log().find("not detected"), std::string::npos);
}

TEST(Rfm95wRegisterLayer, InitDetectsLnaBoostMismatch) {
    // Forced mismatch on RegLna flips all bits, then the fake still
    // clears LnaGain 7:5, so the remaining error is in bits 4:0 (boost).
    reset_fake();
    seed_version();
    g_mismatch_reg = rfm95w::reg::kLna;
    rfm95w_t dev{};
    rc::rc_log_test::host_capture_reset();

    EXPECT_FALSE(rfm95w_init(&dev, kCs, kRst, kIrq));
    EXPECT_TRUE(rfm95w_chip_present(&dev));
    EXPECT_FALSE(rfm95w_reg_writes_ok(&dev));
    EXPECT_FALSE(dev.initialized);
    const std::string log = captured_log();
    EXPECT_NE(log.find("register read-back mismatch reg=0x0c"), std::string::npos);
    EXPECT_NE(log.find("RADIO: config read-back failed"), std::string::npos);
    EXPECT_EQ(log.find("not detected"), std::string::npos);
}

TEST(Rfm95wRegisterLayer, ConfigReadbackFailureLogsDistinctMessage) {
    reset_fake();
    seed_version();
    g_mismatch_reg = rfm95w::reg::kModemConfig1;
    rfm95w_t dev{};
    rc::rc_log_test::host_capture_reset();

    EXPECT_FALSE(rfm95w_init(&dev, kCs, kRst, kIrq));
    EXPECT_TRUE(rfm95w_chip_present(&dev));
    EXPECT_FALSE(rfm95w_reg_writes_ok(&dev));
    const std::string log = captured_log();
    EXPECT_NE(log.find("RADIO: config read-back failed"), std::string::npos);
    EXPECT_EQ(log.find("not detected"), std::string::npos);
}

TEST(Rfm95wRegisterLayer, MissingChipDoesNotLogConfigReadbackFailed) {
    reset_fake();  // RegVersion stays 0x00
    rfm95w_t dev{};
    rc::rc_log_test::host_capture_reset();

    EXPECT_FALSE(rfm95w_init(&dev, kCs, kRst, kIrq));
    EXPECT_FALSE(rfm95w_chip_present(&dev));
    EXPECT_FALSE(dev.initialized);
    const std::string log = captured_log();
    EXPECT_EQ(log.find("config read-back failed"), std::string::npos);
    EXPECT_EQ(log.find("register read-back mismatch"), std::string::npos);
}

TEST(Rfm95wRegisterLayer, ImmediateOpModeCompareSeesOldModeBits) {
    // Models Buzz 2026-11-29 a2ba0336: Sleep (0x80) -> Standby (0x81) reads
    // 0x80 on the first access. An immediate write_reg compare fails.
    // The a2ba0336 8-read spin also fails: the fake holds Mode[2:0] for 9
    // reads. The polled write_opmode path in this tree must still pass init.
    reset_fake();
    g_regs[rfm95w::reg::kOpMode] = rfm95w::kLoRaMode;  // already LoRa Sleep
    spi_bus_write_reg(kCs, rfm95w::reg::kOpMode,
                      static_cast<uint8_t>(rfm95w::kLoRaMode | rfm95w::mode::kStandby));
    const uint8_t first = spi_bus_read_reg(kCs, rfm95w::reg::kOpMode);
    EXPECT_EQ(first, rfm95w::kLoRaMode);  // 0x80: immediate compare would fail
    EXPECT_NE(first, static_cast<uint8_t>(rfm95w::kLoRaMode | rfm95w::mode::kStandby));

    reset_fake();
    seed_version();
    rfm95w_t dev{};
    rc::rc_log_test::host_capture_reset();
    EXPECT_TRUE(rfm95w_init(&dev, kCs, kRst, kIrq));
    EXPECT_TRUE(rfm95w_chip_present(&dev));
    EXPECT_TRUE(rfm95w_reg_writes_ok(&dev));
    EXPECT_TRUE(dev.initialized);
    EXPECT_EQ(g_regs[rfm95w::reg::kOpMode] & 0x87U,
              static_cast<uint8_t>(rfm95w::kLoRaMode | rfm95w::mode::kStandby));
    EXPECT_EQ(captured_log().find("config read-back failed"), std::string::npos);
}

TEST(Rfm95wRegisterLayer, OpModeTransitionTimeoutFailsInit) {
    reset_fake();
    seed_version();
    g_opmode_hold = true;
    rfm95w_t dev{};
    rc::rc_log_test::host_capture_reset();

    EXPECT_FALSE(rfm95w_init(&dev, kCs, kRst, kIrq));
    EXPECT_TRUE(rfm95w_chip_present(&dev));
    EXPECT_FALSE(rfm95w_reg_writes_ok(&dev));
    EXPECT_FALSE(dev.initialized);
    const std::string log = captured_log();
    EXPECT_NE(log.find("register read-back mismatch reg=0x01"), std::string::npos);
    EXPECT_NE(log.find("RADIO: config read-back failed"), std::string::npos);
    EXPECT_EQ(log.find("not detected"), std::string::npos);
}

TEST(Rfm95wRegisterLayer, FeiSignExtensionAndScaleMath) {
    // 20-bit signed values; upper nibble [7:4] of RegFeiMsb must be ignored.
    EXPECT_EQ(rfm95w::fei_raw_to_signed20(0x00, 0x00, 0x00), 0);
    EXPECT_EQ(rfm95w::fei_raw_to_signed20(0xF0, 0x00, 0x01), 1);
    EXPECT_EQ(rfm95w::fei_raw_to_signed20(0x0F, 0xFF, 0xFF), -1);
    EXPECT_EQ(rfm95w::fei_raw_to_signed20(0xA7, 0xFF, 0xFF), 524287);
    EXPECT_EQ(rfm95w::fei_raw_to_signed20(0x08, 0x00, 0x00), -524288);

    // Zero / invalid guards
    EXPECT_EQ(rfm95w::fei_error_hz(0, 250), 0);
    EXPECT_EQ(rfm95w::fei_error_hz(1000, 0), 0);
    EXPECT_EQ(rfm95w::fei_error_ppm_x10(1000, 0, 915000000U), 0);
    EXPECT_EQ(rfm95w::fei_error_ppm_x10(1000, 250, 0U), 0);

    // Exact proportionality across BW125 / BW250 / BW500 and sign symmetry.
    // raw = 38147 @ BW250 -> ~10000 Hz -> ~10.9 ppm @ 915 MHz (109 tenths).
    EXPECT_EQ(rfm95w::fei_error_hz(38147, 125), 5000);
    EXPECT_EQ(rfm95w::fei_error_hz(38147, 250), 10000);
    EXPECT_EQ(rfm95w::fei_error_hz(38147, 500), 20000);
    EXPECT_EQ(rfm95w::fei_error_hz(-38147, 250), -10000);
    EXPECT_EQ(rfm95w::fei_error_ppm_x10(38147, 125, 915000000U), 55);
    EXPECT_EQ(rfm95w::fei_error_ppm_x10(38147, 250, 915000000U), 109);
    EXPECT_EQ(rfm95w::fei_error_ppm_x10(38147, 500, 915000000U), 219);
    EXPECT_EQ(rfm95w::fei_error_ppm_x10(-38147, 250, 915000000U), -109);
}

TEST(Rfm95wRegisterLayer, RecvReadsFeiOnValidPacketOnly) {
    reset_fake();
    seed_version();
    rfm95w_t dev{};
    EXPECT_TRUE(rfm95w_init(&dev, kCs, kRst, kIrq));
    EXPECT_FALSE(dev.last_fei_valid);
    EXPECT_EQ(dev.last_fei_raw, 0);

    // Valid packet: RegFei = -38147 (0xF6AFD -> msb=0x0F, mid=0x6A, lsb=0xFD).
    g_regs[rfm95w::reg::kIrqFlags] = rfm95w::irq::kRxDone;
    g_regs[rfm95w::reg::kRxNbBytes] = 4;
    g_regs[rfm95w::reg::kFifoRxCurrent] = 0;
    g_regs[rfm95w::reg::kFeiMsb] = 0xAF;  // upper nibble noise must be masked
    g_regs[rfm95w::reg::kFeiMid] = 0x6A;
    g_regs[rfm95w::reg::kFeiLsb] = 0xFD;
    uint8_t buf[16] = {};
    EXPECT_EQ(rfm95w_recv(&dev, buf, sizeof(buf)), 4U);
    EXPECT_TRUE(dev.last_fei_valid);
    EXPECT_EQ(dev.last_fei_raw, -38147);

    // CRC error path must leave last_fei_raw/last_fei_valid untouched.
    g_regs[rfm95w::reg::kIrqFlags] =
        static_cast<uint8_t>(rfm95w::irq::kRxDone | rfm95w::irq::kPayloadCrcErr);
    g_regs[rfm95w::reg::kFeiMsb] = 0x01;
    g_regs[rfm95w::reg::kFeiMid] = 0x23;
    g_regs[rfm95w::reg::kFeiLsb] = 0x45;
    EXPECT_EQ(rfm95w_recv(&dev, buf, sizeof(buf)), 0U);
    EXPECT_TRUE(dev.last_crc_err);
    EXPECT_TRUE(dev.last_fei_valid);
    EXPECT_EQ(dev.last_fei_raw, -38147);
}
