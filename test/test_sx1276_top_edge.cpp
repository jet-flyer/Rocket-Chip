// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// SX1276 top edge, CCSDS 211.1-B-4 §3.2.

#include <gtest/gtest.h>
#include <stdint.h>

#include <atomic>
#include <vector>

#include "drivers/spi_bus.h"
#include "drivers/sx1276_lora.h"
#include "host_stub_counters.h"
#include "safety/rf_tx_kill.h"

namespace {

struct RegAccess {
    uint8_t reg;
    uint8_t val;
};

uint8_t g_regs[256] = {};
std::vector<RegAccess> g_writes;
std::vector<uint8_t> g_reads;
bool g_rx_entry_clears_counters = false;

void clear_counters() {
    for (uint8_t r = sx1276::reg::kRxHeaderCntMsb;
         r <= sx1276::reg::kRxPacketCntLsb; ++r) {
        g_regs[r] = 0U;
    }
}

void set_counters(uint16_t headers, uint16_t packets) {
    g_regs[sx1276::reg::kRxHeaderCntMsb] = static_cast<uint8_t>(headers >> 8U);
    g_regs[sx1276::reg::kRxHeaderCntLsb] = static_cast<uint8_t>(headers);
    g_regs[sx1276::reg::kRxPacketCntMsb] = static_cast<uint8_t>(packets >> 8U);
    g_regs[sx1276::reg::kRxPacketCntLsb] = static_cast<uint8_t>(packets);
}

void fake_op_mode(uint8_t val) {
    const uint8_t m = static_cast<uint8_t>(val & 0x07U);
    if ((m == sx1276::mode::kSleep) ||
        (g_rx_entry_clears_counters && (m == sx1276::mode::kRxContinuous))) {
        clear_counters();
    }
}

constexpr uint8_t kCs = 10U;

Sx1276LoRa make_dev(bool initialized) {
    Sx1276LoRa dev{};
    dev.core.cs_pin = kCs;
    dev.core.rst_pin = 11U;
    dev.core.irq_pin = 12U;
    dev.core.initialized = initialized;
    dev.core.active_modem = Sx1276Modem::kLoRa;
    dev.core.op_mode = sx1276::mode::kRxContinuous;
    return dev;
}

void reset_fake() {
    host_stub::reset();
    rc::rf_tx_kill_test_reset();
    for (uint8_t& r : g_regs) { r = 0U; }
    g_writes.clear();
    g_reads.clear();
    g_rx_entry_clears_counters = false;
}

uint32_t writes_to(uint8_t reg) {
    uint32_t n = 0U;
    for (const RegAccess& w : g_writes) {
        if (w.reg == reg) { ++n; }
    }
    return n;
}

}  // namespace

std::atomic<uint32_t> g_spi_error_count{0};
bool spi_bus_init(void) { return true; }
bool spi_bus_ready(void) { return true; }
uint8_t spi_bus_read_reg(uint8_t cs_pin, uint8_t reg) {
    (void)cs_pin;
    g_reads.push_back(reg);
    return g_regs[reg];
}
void spi_bus_write_reg(uint8_t cs_pin, uint8_t reg, uint8_t val) {
    (void)cs_pin;
    g_regs[reg] = val;
    g_writes.push_back({reg, val});
    if (reg == sx1276::reg::kOpMode) { fake_op_mode(val); }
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

static_assert(sx1276::reg::kModemStat == 0x18, "SX1276 RegModemStat");
static_assert(sx1276::modem_stat::kSignalDetected == 0x01, "bit 0");
static_assert(sx1276::modem_stat::kSignalSynchronized == 0x02, "bit 1");
static_assert(sx1276::lora_irq::kValidHeader == 0x10, "RegIrqFlags ValidHeader");

TEST(Sx1276TopEdge, ModemStatBit0IsSignalDetected) {
    reset_fake();
    Sx1276LoRa dev = make_dev(true);
    g_regs[sx1276::reg::kModemStat] = sx1276::modem_stat::kSignalDetected;

    const rc::radio_top::ModemSample s = sx1276_lora_read_modem_sample(&dev);

    EXPECT_TRUE(s.carrier_seen);
    EXPECT_FALSE(s.lock_seen);
    EXPECT_FALSE(s.header_seen);
    EXPECT_FALSE(s.packet_ok);
    EXPECT_TRUE(rc::radio_top::carrier_evidence(s));
    EXPECT_FALSE(rc::radio_top::lock_evidence(s));
    EXPECT_TRUE(g_writes.empty());
}

TEST(Sx1276TopEdge, ModemStatBit1IsSignalSynchronized) {
    reset_fake();
    Sx1276LoRa dev = make_dev(true);
    g_regs[sx1276::reg::kModemStat] = sx1276::modem_stat::kSignalSynchronized;

    const rc::radio_top::ModemSample s = sx1276_lora_read_modem_sample(&dev);

    EXPECT_FALSE(s.carrier_seen);
    EXPECT_TRUE(s.lock_seen);
    EXPECT_TRUE(rc::radio_top::lock_evidence(s));
    EXPECT_TRUE(rc::radio_top::carrier_evidence(s));
}

TEST(Sx1276TopEdge, OtherModemStatBitsIgnored) {
    reset_fake();
    Sx1276LoRa dev = make_dev(true);
    g_regs[sx1276::reg::kModemStat] = 0xFCU;

    const rc::radio_top::ModemSample s = sx1276_lora_read_modem_sample(&dev);

    EXPECT_FALSE(s.carrier_seen);
    EXPECT_FALSE(s.lock_seen);
}

TEST(Sx1276TopEdge, ValidHeaderFallbackClearsOnlyItsFlag) {
    reset_fake();
    Sx1276LoRa dev = make_dev(true);
    g_regs[sx1276::reg::kIrqFlags] = sx1276::lora_irq::kValidHeader;

    const rc::radio_top::ModemSample s = sx1276_lora_read_modem_sample(&dev);

    EXPECT_TRUE(s.header_seen);
    EXPECT_FALSE(s.carrier_seen);
    EXPECT_FALSE(s.lock_seen);
    EXPECT_TRUE(rc::radio_top::lock_evidence(s));
    ASSERT_EQ(g_writes.size(), 1U);
    EXPECT_EQ(g_writes[0].reg, sx1276::reg::kIrqFlags);
    EXPECT_EQ(g_writes[0].val, sx1276::lora_irq::kValidHeader);
}

TEST(Sx1276TopEdge, ValidHeaderWithRxDoneNotCleared) {
    reset_fake();
    Sx1276LoRa dev = make_dev(true);
    g_regs[sx1276::reg::kIrqFlags] = static_cast<uint8_t>(
        sx1276::lora_irq::kValidHeader | sx1276::lora_irq::kRxDone);

    const rc::radio_top::ModemSample s = sx1276_lora_read_modem_sample(&dev);

    EXPECT_TRUE(s.header_seen);
    EXPECT_TRUE(rc::radio_top::lock_evidence(s));
    EXPECT_EQ(writes_to(sx1276::reg::kIrqFlags), 0U);
}

TEST(Sx1276TopEdge, NoValidHeaderNoWrite) {
    reset_fake();
    Sx1276LoRa dev = make_dev(true);
    g_regs[sx1276::reg::kIrqFlags] = sx1276::lora_irq::kRxDone;

    const rc::radio_top::ModemSample s = sx1276_lora_read_modem_sample(&dev);

    EXPECT_FALSE(s.header_seen);
    EXPECT_EQ(writes_to(sx1276::reg::kIrqFlags), 0U);
}

TEST(Sx1276TopEdge, UninitializedGivesNothing) {
    reset_fake();
    Sx1276LoRa dev = make_dev(false);
    g_regs[sx1276::reg::kModemStat] = 0x03U;
    g_regs[sx1276::reg::kIrqFlags] = sx1276::lora_irq::kValidHeader;

    const rc::radio_top::ModemSample s = sx1276_lora_read_modem_sample(&dev);

    EXPECT_FALSE(rc::radio_top::carrier_evidence(s));
    EXPECT_TRUE(g_reads.empty());
    EXPECT_TRUE(g_writes.empty());
}

TEST(Sx1276TopEdge, ControlsDriveTables) {
    reset_fake();
    Sx1276LoRa dev = make_dev(true);
    EXPECT_FALSE(sx1276_lora_receiver_on(&dev));
    EXPECT_FALSE(sx1276_lora_transmitter_on(&dev));

    EXPECT_TRUE(sx1276_lora_set_mode(&dev, rc::radio_top::Mode::active));
    EXPECT_TRUE(sx1276_lora_set_duplex(&dev, rc::radio_top::Duplex::half));
    EXPECT_TRUE(sx1276_lora_receiver_on(&dev));
    EXPECT_FALSE(sx1276_lora_transmitter_on(&dev));

    EXPECT_TRUE(sx1276_lora_set_modulation(&dev, true));
    EXPECT_TRUE(sx1276_lora_set_transmit(&dev, true));
    EXPECT_FALSE(sx1276_lora_receiver_on(&dev));
    EXPECT_TRUE(sx1276_lora_transmitter_on(&dev));

    EXPECT_TRUE(g_reads.empty());
    EXPECT_TRUE(g_writes.empty());
}

TEST(Sx1276TopEdge, CarrierOnlyRefusedButStored) {
    reset_fake();
    Sx1276LoRa dev = make_dev(true);
    EXPECT_TRUE(sx1276_lora_set_mode(&dev, rc::radio_top::Mode::active));
    EXPECT_TRUE(sx1276_lora_set_duplex(&dev, rc::radio_top::Duplex::half));
    EXPECT_TRUE(sx1276_lora_set_modulation(&dev, false));
    EXPECT_FALSE(sx1276_lora_set_transmit(&dev, true));
    EXPECT_TRUE(dev.top.transmit);
    EXPECT_TRUE(sx1276_lora_transmitter_on(&dev));
    EXPECT_FALSE(sx1276_lora_receiver_on(&dev));
    EXPECT_TRUE(sx1276_lora_set_modulation(&dev, true));
}

TEST(Sx1276TopEdge, ModeInactiveTurnsBothOff) {
    reset_fake();
    Sx1276LoRa dev = make_dev(true);
    (void)sx1276_lora_set_duplex(&dev, rc::radio_top::Duplex::full);
    (void)sx1276_lora_set_transmit(&dev, true);
    (void)sx1276_lora_set_modulation(&dev, true);
    EXPECT_TRUE(sx1276_lora_set_mode(&dev, rc::radio_top::Mode::inactive));
    EXPECT_FALSE(sx1276_lora_receiver_on(&dev));
    EXPECT_FALSE(sx1276_lora_transmitter_on(&dev));
}

TEST(Sx1276TopEdge, ModemSampleMapsEveryLoRaSource) {
    reset_fake();
    Sx1276LoRa dev = make_dev(true);
    g_regs[sx1276::reg::kModemStat] = 0x03U;
    g_regs[sx1276::reg::kIrqFlags] = sx1276::lora_irq::kValidHeader;
    set_counters(0x0102U, 5U);

    const rc::radio_top::ModemSample s = sx1276_lora_read_modem_sample(&dev);

    EXPECT_TRUE(s.carrier_seen);
    EXPECT_TRUE(s.lock_seen);
    EXPECT_TRUE(s.header_seen);
    EXPECT_FALSE(s.packet_ok);
    EXPECT_EQ(s.header_count, 0x0102U);
    EXPECT_EQ(s.packet_count, 5U);
    ASSERT_EQ(g_writes.size(), 1U);
    EXPECT_EQ(g_writes[0].reg, sx1276::reg::kIrqFlags);
    EXPECT_EQ(dev.rx_hdr_pending, 0U);
    EXPECT_EQ(dev.rx_pkt_pending, 0U);

    set_counters(0x0104U, 5U);
    const rc::radio_top::ModemSample s2 = sx1276_lora_read_modem_sample(&dev);
    EXPECT_EQ(s2.header_count, 2U);
    EXPECT_EQ(s2.packet_count, 0U);
}

TEST(Sx1276TopEdge, RxEntryTakesNewBase) {
    reset_fake();
    Sx1276LoRa dev = make_dev(true);
    dev.core.op_mode = sx1276::mode::kStandby;
    set_counters(10U, 6U);
    sx1276_lora_start_rx(&dev);
    set_counters(13U, 7U);

    const rc::radio_top::ModemSample s = sx1276_lora_read_modem_sample(&dev);

    EXPECT_EQ(s.header_count, 3U);
    EXPECT_EQ(s.packet_count, 1U);
}

TEST(Sx1276TopEdge, CountsSurviveRetune) {
    for (const bool clears : {false, true}) {
        reset_fake();
        g_rx_entry_clears_counters = clears;
        Sx1276LoRa dev = make_dev(true);
        set_counters(5U, 4U);

        (void)sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw500, 9U, 6U, 10);
        ASSERT_EQ(dev.core.op_mode, sx1276::mode::kRxContinuous);
        const uint16_t h = static_cast<uint16_t>(clears ? 2U : 7U);
        const uint16_t p = static_cast<uint16_t>(clears ? 1U : 5U);
        set_counters(h, p);

        const rc::radio_top::ModemSample s = sx1276_lora_read_modem_sample(&dev);
        EXPECT_EQ(s.header_count, 7U) << "rx entry clears=" << clears;
        EXPECT_EQ(s.packet_count, 5U) << "rx entry clears=" << clears;
    }
}

TEST(Sx1276TopEdge, CountsSurviveSend) {
    reset_fake();
    Sx1276LoRa dev = make_dev(true);
    dev.tx_timeout_us = sx1276::kDefaultLoRaTxTimeoutUs;
    set_counters(3U, 3U);
    const uint8_t payload[4] = {1U, 2U, 3U, 4U};
    ASSERT_TRUE(sx1276_lora_send_start(&dev, payload, 4U));
    EXPECT_EQ(dev.rx_hdr_pending, 3U);
    sx1276_lora_start_rx(&dev);

    const rc::radio_top::ModemSample s = sx1276_lora_read_modem_sample(&dev);

    EXPECT_EQ(s.header_count, 3U);
    EXPECT_EQ(s.packet_count, 3U);
}

TEST(Sx1276TopEdge, CountsSurviveSleepReinit) {
    reset_fake();
    Sx1276LoRa dev = make_dev(true);
    set_counters(3U, 2U);
    g_regs[sx1276::reg::kVersion] = sx1276::kVersionExpected;

    ASSERT_TRUE(sx1276_lora_init(&dev, kCs, 11U, 12U));
    EXPECT_EQ(dev.rx_hdr_pending, 3U);
    EXPECT_EQ(dev.rx_pkt_pending, 2U);
    sx1276_lora_start_rx(&dev);
    set_counters(1U, 1U);

    const rc::radio_top::ModemSample s = sx1276_lora_read_modem_sample(&dev);

    EXPECT_EQ(s.header_count, 4U);
    EXPECT_EQ(s.packet_count, 3U);
}

TEST(Sx1276TopEdge, CounterWrapCounts) {
    reset_fake();
    Sx1276LoRa dev = make_dev(true);
    dev.rx_hdr_base = 0xFFFEU;
    dev.rx_pkt_base = 0xFFFFU;
    set_counters(1U, 0U);

    const rc::radio_top::ModemSample s = sx1276_lora_read_modem_sample(&dev);

    EXPECT_EQ(s.header_count, 3U);
    EXPECT_EQ(s.packet_count, 1U);
}

TEST(Sx1276TopEdge, NoCounterReadOutsideRx) {
    reset_fake();
    Sx1276LoRa dev = make_dev(true);
    dev.core.op_mode = sx1276::mode::kStandby;
    dev.rx_hdr_pending = 2U;
    set_counters(9U, 9U);

    const rc::radio_top::ModemSample s = sx1276_lora_read_modem_sample(&dev);

    EXPECT_EQ(s.header_count, 2U);
    EXPECT_EQ(s.packet_count, 0U);
    for (const uint8_t r : g_reads) {
        EXPECT_FALSE((r >= sx1276::reg::kRxHeaderCntMsb) &&
                     (r <= sx1276::reg::kRxPacketCntLsb));
    }
}
