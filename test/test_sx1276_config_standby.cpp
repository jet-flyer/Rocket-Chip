// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// R-35: sx1276_lora_apply_modem_config() never writes LoRa config in RX.
// SX1276 Rev. 4 p.38: config writes need Sleep, Standby or FSTX.

#include <gtest/gtest.h>
#include <stdint.h>

#include <atomic>
#include <vector>

#include "drivers/spi_bus.h"
#include "drivers/sx1276_lora.h"

namespace {

struct RegWrite {
    uint8_t reg;
    uint8_t val;
};

uint8_t g_regs[256] = {};
std::vector<RegWrite> g_writes;

constexpr uint8_t kCs = 10U;
constexpr uint8_t kOpModeStandby = sx1276::kLoRaMode | sx1276::mode::kStandby;
constexpr uint8_t kOpModeRx = sx1276::kLoRaMode | sx1276::mode::kRxContinuous;

bool is_config_reg(uint8_t reg) {
    return reg == sx1276::reg::kModemConfig1 ||
           reg == sx1276::reg::kModemConfig2 ||
           reg == sx1276::reg::kModemConfig3 ||
           reg == sx1276::reg::kOcp ||
           reg == sx1276::reg::kPaDac ||
           reg == sx1276::reg::kPaConfig;
}

Sx1276LoRa make_dev(uint8_t mode) {
    Sx1276LoRa dev{};
    dev.core.cs_pin = kCs;
    dev.core.initialized = true;
    dev.core.active_modem = Sx1276Modem::kLoRa;
    dev.core.op_mode = mode;
    return dev;
}

void reset_fake() {
    for (uint8_t& r : g_regs) { r = 0U; }
    g_writes.clear();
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
    g_regs[reg] = val;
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

TEST(Sx1276ConfigStandby, FromRxWritesStandbyFirstThenRestoresRx) {
    reset_fake();
    Sx1276LoRa dev = make_dev(sx1276::mode::kRxContinuous);
    g_regs[sx1276::reg::kOpMode] = kOpModeRx;

    const int8_t applied =
        sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw500, 9U, 6U, 10);

    ASSERT_FALSE(g_writes.empty());
    EXPECT_EQ(g_writes.front().reg, sx1276::reg::kOpMode);
    EXPECT_EQ(g_writes.front().val, kOpModeStandby);
    EXPECT_EQ(g_writes.back().reg, sx1276::reg::kOpMode);
    EXPECT_EQ(g_writes.back().val, kOpModeRx);

    uint8_t op_mode = kOpModeRx;
    uint32_t config_writes = 0U;
    for (const RegWrite& w : g_writes) {
        if (w.reg == sx1276::reg::kOpMode) {
            op_mode = w.val;
        } else if (is_config_reg(w.reg)) {
            EXPECT_EQ(op_mode, kOpModeStandby)
                << "config reg 0x" << std::hex << static_cast<int>(w.reg);
            ++config_writes;
        }
    }
    EXPECT_EQ(config_writes, 6U);

    EXPECT_EQ(dev.core.op_mode, sx1276::mode::kRxContinuous);
    EXPECT_EQ(g_regs[sx1276::reg::kModemConfig1] >> 4U, sx1276::kLoRaBw500);
    EXPECT_EQ((g_regs[sx1276::reg::kModemConfig1] >> 1U) & 0x07U, 2U);
    EXPECT_EQ(g_regs[sx1276::reg::kModemConfig2] >> 4U, 9U);
    EXPECT_EQ(applied, 10);
    EXPECT_TRUE(dev.core.reg_write_ok);
    EXPECT_EQ(g_regs[sx1276::reg::kOcp], sx1276::kOcpRegFor20dBm);
    EXPECT_EQ((g_regs[sx1276::reg::kModemConfig3] & 0x08U), 0U);
}

TEST(Sx1276ConfigStandby, FromStandbyLeavesModeAlone) {
    reset_fake();
    Sx1276LoRa dev = make_dev(sx1276::mode::kStandby);

    (void)sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw125, 7U, 5U, 2);

    uint32_t config_writes = 0U;
    for (const RegWrite& w : g_writes) {
        EXPECT_NE(w.reg, sx1276::reg::kOpMode);
        if (is_config_reg(w.reg)) { ++config_writes; }
    }
    EXPECT_EQ(config_writes, 6U);
    EXPECT_EQ(dev.core.op_mode, sx1276::mode::kStandby);
}

TEST(Sx1276ConfigStandby, NotInitializedNoModeOrModemWrite) {
    reset_fake();
    Sx1276LoRa dev = make_dev(sx1276::mode::kRxContinuous);
    dev.core.initialized = false;

    (void)sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw500, 9U, 6U, 10);

    for (const RegWrite& w : g_writes) {
        EXPECT_NE(w.reg, sx1276::reg::kOpMode);
        EXPECT_NE(w.reg, sx1276::reg::kModemConfig1);
        EXPECT_NE(w.reg, sx1276::reg::kModemConfig2);
    }
}
