// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Item 3 phase 3.1: RFM95W (SX1276) top edge, CCSDS 211.1-B-4 §3.2.
// Real src/drivers/rfm95w.cpp against a register-recording spi_bus fake.
// One test per signal source (plan §8 row 3.1): RegModemStat bit 0 (C2),
// bit 1 (C3), ValidHeader fallback (C3). Plus the four controls down and
// the carrier-only refusal (C6).

#include <gtest/gtest.h>
#include <stdint.h>

#include <atomic>
#include <vector>

#include "drivers/rfm95w.h"
#include "drivers/spi_bus.h"

namespace {

struct RegAccess {
    uint8_t reg;
    uint8_t val;
};

uint8_t g_regs[256] = {};
std::vector<RegAccess> g_writes;
std::vector<uint8_t> g_reads;
// Fake chip counters: Sleep clears them (SX1276 Rev. 4 p.111). Whether entry
// to RX Continuous clears them too is not settled, so tests run both ways.
bool g_rx_entry_clears_counters = false;

void clear_counters() {
    for (uint8_t r = rfm95w::reg::kRxHeaderCntMsb;
         r <= rfm95w::reg::kRxPacketCntLsb; ++r) {
        g_regs[r] = 0U;
    }
}

void set_counters(uint16_t headers, uint16_t packets) {
    g_regs[rfm95w::reg::kRxHeaderCntMsb] = static_cast<uint8_t>(headers >> 8);
    g_regs[rfm95w::reg::kRxHeaderCntLsb] = static_cast<uint8_t>(headers);
    g_regs[rfm95w::reg::kRxPacketCntMsb] = static_cast<uint8_t>(packets >> 8);
    g_regs[rfm95w::reg::kRxPacketCntLsb] = static_cast<uint8_t>(packets);
}

void fake_op_mode(uint8_t val) {
    const uint8_t m = static_cast<uint8_t>(val & 0x07U);
    if ((m == rfm95w::mode::kSleep) ||
        (g_rx_entry_clears_counters && (m == rfm95w::mode::kRxContinuous))) {
        clear_counters();
    }
}

constexpr uint8_t kCs = 10U;

rfm95w_t make_dev(bool initialized) {
    rfm95w_t dev{};
    dev.cs_pin = kCs;
    dev.initialized = initialized;
    dev.mode = rfm95w::mode::kRxContinuous;
    return dev;
}

void reset_fake() {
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

// Register fake for spi_bus.h. Reads return the last value set.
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
    if (reg == rfm95w::reg::kOpMode) { fake_op_mode(val); }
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

static_assert(rfm95w::reg::kModemStat == 0x18, "SX1276 RegModemStat");
static_assert(rfm95w::modem_stat::kSignalDetected == 0x01, "bit 0");
static_assert(rfm95w::modem_stat::kSignalSynchronized == 0x02, "bit 1");
static_assert(rfm95w::irq::kValidHeader == 0x10, "RegIrqFlags ValidHeader");

// C2: bit 0 'signal detected' is CARRIER_ACQUIRED evidence only.
TEST(Rfm95wTopEdge, ModemStatBit0IsSignalDetected) {
    reset_fake();
    rfm95w_t dev = make_dev(true);
    g_regs[rfm95w::reg::kModemStat] = rfm95w::modem_stat::kSignalDetected;

    const rc::radio_top::ModemSample s = rfm95w_read_modem_sample(&dev);

    EXPECT_TRUE(s.carrier_seen);
    EXPECT_FALSE(s.lock_seen);
    EXPECT_FALSE(s.header_seen);
    EXPECT_FALSE(s.packet_ok);
    EXPECT_TRUE(rc::radio_top::carrier_evidence(s));
    EXPECT_FALSE(rc::radio_top::lock_evidence(s));
    EXPECT_TRUE(g_writes.empty());
}

// C3: bit 1 'signal synchronized' is SYMBOL_INLOCK_STATUS evidence.
TEST(Rfm95wTopEdge, ModemStatBit1IsSignalSynchronized) {
    reset_fake();
    rfm95w_t dev = make_dev(true);
    g_regs[rfm95w::reg::kModemStat] = rfm95w::modem_stat::kSignalSynchronized;

    const rc::radio_top::ModemSample s = rfm95w_read_modem_sample(&dev);

    EXPECT_FALSE(s.carrier_seen);
    EXPECT_TRUE(s.lock_seen);
    EXPECT_TRUE(rc::radio_top::lock_evidence(s));
    EXPECT_TRUE(rc::radio_top::carrier_evidence(s));
}

// Other RegModemStat bits (RX on-going, header info valid, modem clear,
// RxCodingRate) are not read as either signal.
TEST(Rfm95wTopEdge, OtherModemStatBitsIgnored) {
    reset_fake();
    rfm95w_t dev = make_dev(true);
    g_regs[rfm95w::reg::kModemStat] = 0xFCU;

    const rc::radio_top::ModemSample s = rfm95w_read_modem_sample(&dev);

    EXPECT_FALSE(s.carrier_seen);
    EXPECT_FALSE(s.lock_seen);
}

// C3 fallback: a ValidHeader flag is lock evidence. Only that flag is
// cleared (write 1 to bit 4).
TEST(Rfm95wTopEdge, ValidHeaderFallbackClearsOnlyItsFlag) {
    reset_fake();
    rfm95w_t dev = make_dev(true);
    g_regs[rfm95w::reg::kIrqFlags] = rfm95w::irq::kValidHeader;

    const rc::radio_top::ModemSample s = rfm95w_read_modem_sample(&dev);

    EXPECT_TRUE(s.header_seen);
    EXPECT_FALSE(s.carrier_seen);
    EXPECT_FALSE(s.lock_seen);
    EXPECT_TRUE(rc::radio_top::lock_evidence(s));
    ASSERT_EQ(g_writes.size(), 1U);
    EXPECT_EQ(g_writes[0].reg, rfm95w::reg::kIrqFlags);
    EXPECT_EQ(g_writes[0].val, rfm95w::irq::kValidHeader);
}

// ValidHeader and RxDone both set: no IRQ flag write, so RxDone cannot be
// lost before rfm95w_recv reads the packet. The header is still evidence.
TEST(Rfm95wTopEdge, ValidHeaderWithRxDoneNotCleared) {
    reset_fake();
    rfm95w_t dev = make_dev(true);
    g_regs[rfm95w::reg::kIrqFlags] =
        static_cast<uint8_t>(rfm95w::irq::kValidHeader | rfm95w::irq::kRxDone);

    const rc::radio_top::ModemSample s = rfm95w_read_modem_sample(&dev);

    EXPECT_TRUE(s.header_seen);
    EXPECT_TRUE(rc::radio_top::lock_evidence(s));
    EXPECT_EQ(writes_to(rfm95w::reg::kIrqFlags), 0U);
}

// No ValidHeader flag: no write, so no IRQ flag is touched.
TEST(Rfm95wTopEdge, NoValidHeaderNoWrite) {
    reset_fake();
    rfm95w_t dev = make_dev(true);
    g_regs[rfm95w::reg::kIrqFlags] = rfm95w::irq::kRxDone;

    const rc::radio_top::ModemSample s = rfm95w_read_modem_sample(&dev);

    EXPECT_FALSE(s.header_seen);
    EXPECT_EQ(writes_to(rfm95w::reg::kIrqFlags), 0U);
}

// An absent radio gives no evidence and no SPI traffic.
TEST(Rfm95wTopEdge, UninitializedGivesNothing) {
    reset_fake();
    rfm95w_t dev = make_dev(false);
    g_regs[rfm95w::reg::kModemStat] = 0x03U;
    g_regs[rfm95w::reg::kIrqFlags] = rfm95w::irq::kValidHeader;

    const rc::radio_top::ModemSample s = rfm95w_read_modem_sample(&dev);

    EXPECT_FALSE(rc::radio_top::carrier_evidence(s));
    EXPECT_TRUE(g_reads.empty());
    EXPECT_TRUE(g_writes.empty());
}

// The four controls down are stored with no SPI, and the Table 3-2 / 3-3
// states follow them (half duplex, MODE active).
TEST(Rfm95wTopEdge, ControlsDriveTables) {
    reset_fake();
    rfm95w_t dev = make_dev(true);
    EXPECT_FALSE(rfm95w_receiver_on(&dev));  // zeroed = MODE inactive
    EXPECT_FALSE(rfm95w_transmitter_on(&dev));

    EXPECT_TRUE(rfm95w_set_mode(&dev, rc::radio_top::Mode::active));
    EXPECT_TRUE(rfm95w_set_duplex(&dev, rc::radio_top::Duplex::half));
    EXPECT_TRUE(rfm95w_receiver_on(&dev));
    EXPECT_FALSE(rfm95w_transmitter_on(&dev));

    EXPECT_TRUE(rfm95w_set_modulation(&dev, true));
    EXPECT_TRUE(rfm95w_set_transmit(&dev, true));
    EXPECT_FALSE(rfm95w_receiver_on(&dev));
    EXPECT_TRUE(rfm95w_transmitter_on(&dev));

    EXPECT_TRUE(g_reads.empty());
    EXPECT_TRUE(g_writes.empty());
}

// C6: the carrier-only state is refused on LoRa but still stored, so the
// tables report the book state (transmitter on, receiver off in half duplex).
TEST(Rfm95wTopEdge, CarrierOnlyRefusedButStored) {
    reset_fake();
    rfm95w_t dev = make_dev(true);
    EXPECT_TRUE(rfm95w_set_mode(&dev, rc::radio_top::Mode::active));
    EXPECT_TRUE(rfm95w_set_duplex(&dev, rc::radio_top::Duplex::half));
    EXPECT_TRUE(rfm95w_set_modulation(&dev, false));
    EXPECT_FALSE(rfm95w_set_transmit(&dev, true));
    EXPECT_TRUE(dev.top.transmit);
    EXPECT_TRUE(rfm95w_transmitter_on(&dev));
    EXPECT_FALSE(rfm95w_receiver_on(&dev));
    EXPECT_TRUE(rfm95w_set_modulation(&dev, true));
}

// MODE inactive turns both ends off whatever the other three say.
TEST(Rfm95wTopEdge, ModeInactiveTurnsBothOff) {
    reset_fake();
    rfm95w_t dev = make_dev(true);
    (void)rfm95w_set_duplex(&dev, rc::radio_top::Duplex::full);
    (void)rfm95w_set_transmit(&dev, true);
    (void)rfm95w_set_modulation(&dev, true);
    EXPECT_TRUE(rfm95w_set_mode(&dev, rc::radio_top::Mode::inactive));
    EXPECT_FALSE(rfm95w_receiver_on(&dev));
    EXPECT_FALSE(rfm95w_transmitter_on(&dev));
}

static_assert(rfm95w::reg::kRxHeaderCntMsb == 0x14, "RegRxHeaderCntValueMsb");
static_assert(rfm95w::reg::kRxHeaderCntLsb == 0x15, "RegRxHeaderCntValueLsb");
static_assert(rfm95w::reg::kRxPacketCntMsb == 0x16, "RegRxPacketCntValueMsb");
static_assert(rfm95w::reg::kRxPacketCntLsb == 0x17, "RegRxPacketCntValueLsb");

// FSK seam: every LoRa source lands in its modem-neutral ModemSample field.
// Clearing the ValidHeader flag does not touch the header counter.
TEST(Rfm95wTopEdge, ModemSampleMapsEveryLoRaSource) {
    reset_fake();
    rfm95w_t dev = make_dev(true);
    g_regs[rfm95w::reg::kModemStat] = 0x03U;
    g_regs[rfm95w::reg::kIrqFlags] = rfm95w::irq::kValidHeader;
    set_counters(0x0102U, 5U);

    const rc::radio_top::ModemSample s = rfm95w_read_modem_sample(&dev);

    EXPECT_TRUE(s.carrier_seen);
    EXPECT_TRUE(s.lock_seen);
    EXPECT_TRUE(s.header_seen);
    EXPECT_FALSE(s.packet_ok);  // the frame path reports packets
    EXPECT_EQ(s.header_count, 0x0102U);
    EXPECT_EQ(s.packet_count, 5U);
    ASSERT_EQ(g_writes.size(), 1U);
    EXPECT_EQ(g_writes[0].reg, rfm95w::reg::kIrqFlags);
    EXPECT_EQ(dev.rx_hdr_pending, 0U);
    EXPECT_EQ(dev.rx_pkt_pending, 0U);

    // The next poll sees only what is new.
    set_counters(0x0104U, 5U);
    const rc::radio_top::ModemSample s2 = rfm95w_read_modem_sample(&dev);
    EXPECT_EQ(s2.header_count, 2U);
    EXPECT_EQ(s2.packet_count, 0U);
}

// Entering RX takes a new base, so counts from before it are not counted
// again when the chip keeps them.
TEST(Rfm95wTopEdge, RxEntryTakesNewBase) {
    reset_fake();
    rfm95w_t dev = make_dev(true);
    dev.mode = rfm95w::mode::kStandby;
    set_counters(10U, 6U);
    rfm95w_start_rx(&dev);
    set_counters(13U, 7U);

    const rc::radio_top::ModemSample s = rfm95w_read_modem_sample(&dev);

    EXPECT_EQ(s.header_count, 3U);
    EXPECT_EQ(s.packet_count, 1U);
}

// A retune (RX -> Standby -> writes -> RX) folds the counts first, so the
// contact keeps them whether or not RX entry clears the chip counters.
TEST(Rfm95wTopEdge, CountsSurviveRetune) {
    for (const bool clears : {false, true}) {
        reset_fake();
        g_rx_entry_clears_counters = clears;
        rfm95w_t dev = make_dev(true);
        set_counters(5U, 4U);

        (void)rfm95w_apply_modem_config(&dev, rfm95w::kBw500, 9U, 6U, 10);
        ASSERT_EQ(dev.mode, rfm95w::mode::kRxContinuous);
        // Two more headers and one more packet on the new settings.
        const uint16_t h = static_cast<uint16_t>(clears ? 2U : 7U);
        const uint16_t p = static_cast<uint16_t>(clears ? 1U : 5U);
        set_counters(h, p);

        const rc::radio_top::ModemSample s = rfm95w_read_modem_sample(&dev);
        EXPECT_EQ(s.header_count, 7U) << "rx entry clears=" << clears;
        EXPECT_EQ(s.packet_count, 5U) << "rx entry clears=" << clears;
    }
}

// A send leaves RX for Standby and TX: the counts are folded on the way out
// and handed on by the next poll back in RX.
TEST(Rfm95wTopEdge, CountsSurviveSend) {
    reset_fake();
    rfm95w_t dev = make_dev(true);
    dev.tx_timeout_us = rfm95w::kTxTimeoutUs;
    set_counters(3U, 3U);
    const uint8_t payload[4] = {1U, 2U, 3U, 4U};
    ASSERT_TRUE(rfm95w_send_start(&dev, payload, 4U));
    EXPECT_EQ(dev.rx_hdr_pending, 3U);
    rfm95w_start_rx(&dev);

    const rc::radio_top::ModemSample s = rfm95w_read_modem_sample(&dev);

    EXPECT_EQ(s.header_count, 3U);
    EXPECT_EQ(s.packet_count, 3U);
}

// rfm95w_init (TX-fail reinit) goes through a reset and Sleep, which clear
// the chip counters. The counts are folded first and kept.
TEST(Rfm95wTopEdge, CountsSurviveSleepReinit) {
    reset_fake();
    rfm95w_t dev = make_dev(true);
    set_counters(3U, 2U);
    g_regs[rfm95w::reg::kVersion] = rfm95w::kVersionExpected;

    ASSERT_TRUE(rfm95w_init(&dev, kCs, 11U, 12U));
    EXPECT_EQ(dev.rx_hdr_pending, 3U);
    EXPECT_EQ(dev.rx_pkt_pending, 2U);
    rfm95w_start_rx(&dev);
    set_counters(1U, 1U);

    const rc::radio_top::ModemSample s = rfm95w_read_modem_sample(&dev);

    EXPECT_EQ(s.header_count, 4U);
    EXPECT_EQ(s.packet_count, 3U);
}

// One wrap of a 16-bit chip counter between two reads still counts right.
TEST(Rfm95wTopEdge, CounterWrapCounts) {
    reset_fake();
    rfm95w_t dev = make_dev(true);
    dev.rx_hdr_base = 0xFFFEU;
    dev.rx_pkt_base = 0xFFFFU;
    set_counters(1U, 0U);

    const rc::radio_top::ModemSample s = rfm95w_read_modem_sample(&dev);

    EXPECT_EQ(s.header_count, 3U);
    EXPECT_EQ(s.packet_count, 1U);
}

// Out of RX the counters do not move and are not read; pending counts from
// the last fold are still handed on.
TEST(Rfm95wTopEdge, NoCounterReadOutsideRx) {
    reset_fake();
    rfm95w_t dev = make_dev(true);
    dev.mode = rfm95w::mode::kStandby;
    dev.rx_hdr_pending = 2U;
    set_counters(9U, 9U);

    const rc::radio_top::ModemSample s = rfm95w_read_modem_sample(&dev);

    EXPECT_EQ(s.header_count, 2U);
    EXPECT_EQ(s.packet_count, 0U);
    for (const uint8_t r : g_reads) {
        EXPECT_FALSE((r >= rfm95w::reg::kRxHeaderCntMsb) &&
                     (r <= rfm95w::reg::kRxPacketCntLsb));
    }
}
