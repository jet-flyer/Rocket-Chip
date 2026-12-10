// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Item 3 phase 3.3 step 1: AO_Radio QEP (idle/tx/rx/retune-in-progress)
// and split RX/TX modem holds in rfm95w. Real src/drivers/rfm95w.cpp
// against a register-recording spi_bus fake (same style as
// test_rfm95w_register_layer.cpp). Host-only.

#include <gtest/gtest.h>
#include <stdint.h>

#include <atomic>
#include <vector>

#include "active_objects/ao_radio_qstate.h"
#include "drivers/rfm95w.h"
#include "drivers/spi_bus.h"

namespace {

struct RegWrite {
    uint8_t reg;
    uint8_t val;
};

uint8_t g_regs[256] = {};
std::vector<RegWrite> g_writes;
uint8_t g_opmode_stale_left = 0;
uint8_t g_opmode_stale_value = 0;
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
    g_opmode_stale_left = 0;
    g_opmode_stale_value = 0;
}

uint8_t cfg1_bw(uint8_t v) {
    return static_cast<uint8_t>((v >> 4) & 0x0FU);
}

std::size_t modem_cfg_writes_since(std::size_t from) {
    std::size_t n = 0;
    for (std::size_t i = from; i < g_writes.size(); ++i) {
        const uint8_t r = g_writes[i].reg;
        if ((r == rfm95w::reg::kModemConfig1) ||
            (r == rfm95w::reg::kModemConfig2) ||
            (r == rfm95w::reg::kModemConfig3)) {
            ++n;
        }
    }
    return n;
}

}  // namespace

std::atomic<uint32_t> g_spi_error_count{0};
bool spi_bus_init(void) { return true; }
bool spi_bus_ready(void) { return true; }
uint8_t spi_bus_read_reg(uint8_t cs_pin, uint8_t reg) {
    (void)cs_pin;
    if (reg == rfm95w::reg::kOpMode && g_opmode_stale_left > 0U) {
        --g_opmode_stale_left;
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
        g_regs[reg] = val;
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
    g_regs[reg] = val;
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

TEST(AoRadioStates, NextQstateFollowsIdleTxRxRetune) {
    EXPECT_EQ(radio_ao_next_qstate(false, false, true, false),
              RadioAoQState::idle);
    EXPECT_EQ(radio_ao_next_qstate(true, true, true, true),
              RadioAoQState::tx);
    EXPECT_EQ(radio_ao_next_qstate(true, false, true, true),
              RadioAoQState::retune_in_progress);
    EXPECT_EQ(radio_ao_next_qstate(true, false, true, false),
              RadioAoQState::rx);
    EXPECT_EQ(radio_ao_next_qstate(true, false, false, false),
              RadioAoQState::idle);
    EXPECT_EQ(radio_ao_next_qstate(true, false, false, true),
              RadioAoQState::idle);
}

TEST(AoRadioStates, SwitchToRxWritesHeldRxSet) {
    reset_fake();
    rfm95w_t dev = make_dev(rfm95w::mode::kStandby);
    ASSERT_GE(rfm95w_apply_modem_config(&dev, rfm95w::kBw125, 7U, 5U, 15), 0);
    const std::size_t after_apply = g_writes.size();

    rfm95w_hold_rx_settings(&dev, rfm95w::kBw500, 7U, 5U, 15);
    EXPECT_EQ(modem_cfg_writes_since(after_apply), 0U);
    EXPECT_EQ(rfm95w_rx_settings(&dev)->bw, rfm95w::kBw500);
    EXPECT_EQ(rfm95w_tx_settings(&dev)->bw, rfm95w::kBw125);
    EXPECT_EQ(rfm95w_chip_settings(&dev)->bw, rfm95w::kBw125);
    EXPECT_TRUE(rfm95w_rx_write_pending(&dev));
    EXPECT_FALSE(rfm95w_tx_write_pending(&dev));

    ASSERT_TRUE(rfm95w_start_rx(&dev));
    EXPECT_EQ(cfg1_bw(g_regs[rfm95w::reg::kModemConfig1]), rfm95w::kBw500);
    EXPECT_EQ(rfm95w_chip_settings(&dev)->bw, rfm95w::kBw500);
    EXPECT_EQ(rfm95w_tx_settings(&dev)->bw, rfm95w::kBw125);
    EXPECT_FALSE(rfm95w_rx_write_pending(&dev));
    EXPECT_GE(modem_cfg_writes_since(after_apply), 1U);
}

TEST(AoRadioStates, RxRetuneWhileTxPendingLeavesTxSetIntact) {
    reset_fake();
    rfm95w_t dev = make_dev(rfm95w::mode::kStandby);
    ASSERT_GE(rfm95w_apply_modem_config(&dev, rfm95w::kBw125, 7U, 5U, 15), 0);

    // Active-hold retune: new RX (500 kHz) while a send is still going
    // out on the old TX (125 kHz). E63/E64 themselves stage a pending
    // set (see E63E64StagesPendingRxUntilEcho) and do not use this path.
    rfm95w_hold_rx_settings(&dev, rfm95w::kBw500, 7U, 5U, 15);
    uint8_t payload[4] = {1, 2, 3, 4};
    ASSERT_TRUE(rfm95w_send_start(&dev, payload, sizeof(payload)));

    EXPECT_EQ(rfm95w_tx_settings(&dev)->bw, rfm95w::kBw125);
    EXPECT_EQ(rfm95w_chip_settings(&dev)->bw, rfm95w::kBw125);
    EXPECT_EQ(cfg1_bw(g_regs[rfm95w::reg::kModemConfig1]), rfm95w::kBw125);
    EXPECT_EQ(rfm95w_rx_settings(&dev)->bw, rfm95w::kBw500);
    EXPECT_TRUE(rfm95w_rx_write_pending(&dev));
    EXPECT_FALSE(rfm95w_tx_write_pending(&dev));
}

TEST(AoRadioStates, SwitchToTxWritesHeldTxSet) {
    reset_fake();
    rfm95w_t dev = make_dev(rfm95w::mode::kStandby);
    ASSERT_GE(rfm95w_apply_modem_config(&dev, rfm95w::kBw125, 7U, 5U, 15), 0);
    rfm95w_hold_tx_settings(&dev, rfm95w::kBw250, 7U, 5U, 15);
    rfm95w_hold_rx_settings(&dev, rfm95w::kBw500, 7U, 5U, 15);
    EXPECT_TRUE(rfm95w_tx_write_pending(&dev));
    EXPECT_TRUE(rfm95w_rx_write_pending(&dev));

    uint8_t payload[4] = {1, 2, 3, 4};
    ASSERT_TRUE(rfm95w_send_start(&dev, payload, sizeof(payload)));
    EXPECT_EQ(cfg1_bw(g_regs[rfm95w::reg::kModemConfig1]), rfm95w::kBw250);
    EXPECT_EQ(rfm95w_chip_settings(&dev)->bw, rfm95w::kBw250);
    EXPECT_EQ(rfm95w_tx_settings(&dev)->bw, rfm95w::kBw250);
    EXPECT_EQ(rfm95w_rx_settings(&dev)->bw, rfm95w::kBw500);
    EXPECT_FALSE(rfm95w_tx_write_pending(&dev));
    EXPECT_TRUE(rfm95w_rx_write_pending(&dev));
}

TEST(AoRadioStates, ApplyModemConfigSeedsBothHolds) {
    reset_fake();
    rfm95w_t dev = make_dev(rfm95w::mode::kStandby);
    ASSERT_GE(rfm95w_apply_modem_config(&dev, rfm95w::kBw250, 7U, 6U, 15), 0);
    EXPECT_EQ(rfm95w_rx_settings(&dev)->bw, rfm95w::kBw250);
    EXPECT_EQ(rfm95w_tx_settings(&dev)->bw, rfm95w::kBw250);
    EXPECT_EQ(rfm95w_chip_settings(&dev)->bw, rfm95w::kBw250);
    EXPECT_EQ(rfm95w_rx_settings(&dev)->cr, 6U);
    EXPECT_FALSE(rfm95w_rx_write_pending(&dev));
    EXPECT_FALSE(rfm95w_tx_write_pending(&dev));
}

TEST(AoRadioStates, ErrataRegsFollowBandwidthAt915MHz) {
    // Semtech SX1276/77/78 Errata Note Rev 1 §2.1. Bandwidth dependence is
    // Buzz's room note: at 862-1020 MHz (default 915 MHz), BW500 writes
    // 0x36=0x02 and 0x3A=0x64; any other BW writes 0x36=0x03.
    reset_fake();
    rfm95w_t dev = make_dev(rfm95w::mode::kStandby);
    ASSERT_GE(rfm95w_apply_modem_config(&dev, rfm95w::kBw125, 7U, 5U, 15), 0);
    EXPECT_EQ(g_regs[rfm95w::reg::kErrataDetectOptimize], 0x03U);
    EXPECT_EQ(rfm95w_rx_settings(&dev)->errata_0x36, 0x03U);
    EXPECT_EQ(rfm95w_tx_settings(&dev)->errata_0x36, 0x03U);

    rfm95w_hold_rx_settings(&dev, rfm95w::kBw500, 7U, 5U, 15);
    ASSERT_TRUE(rfm95w_start_rx(&dev));
    EXPECT_EQ(g_regs[rfm95w::reg::kErrataDetectOptimize], 0x02U);
    EXPECT_EQ(g_regs[rfm95w::reg::kErrataIfFreq2], 0x64U);
    EXPECT_EQ(rfm95w_rx_settings(&dev)->errata_0x36, 0x02U);
    EXPECT_EQ(rfm95w_rx_settings(&dev)->errata_0x3A, 0x64U);
    EXPECT_EQ(rfm95w_tx_settings(&dev)->errata_0x36, 0x03U);
}

TEST(AoRadioStates, SwitchGoesViaStandbyNeverSleep) {
    reset_fake();
    rfm95w_t dev = make_dev(rfm95w::mode::kRxContinuous);
    g_regs[rfm95w::reg::kOpMode] =
        static_cast<uint8_t>(rfm95w::kLoRaMode | rfm95w::mode::kRxContinuous);
    ASSERT_GE(rfm95w_apply_modem_config(&dev, rfm95w::kBw125, 7U, 5U, 15), 0);
    rfm95w_hold_tx_settings(&dev, rfm95w::kBw250, 7U, 5U, 15);
    const std::size_t after_hold = g_writes.size();
    uint8_t payload[4] = {1, 2, 3, 4};
    ASSERT_TRUE(rfm95w_send_start(&dev, payload, sizeof(payload)));
    const uint8_t sleep = static_cast<uint8_t>(
        rfm95w::kLoRaMode | rfm95w::mode::kSleep);
    bool saw_standby = false;
    for (std::size_t i = after_hold; i < g_writes.size(); ++i) {
        if (g_writes[i].reg == rfm95w::reg::kOpMode) {
            EXPECT_NE(g_writes[i].val, sleep);
            if ((g_writes[i].val & 0x07U) == rfm95w::mode::kStandby) {
                saw_standby = true;
            }
        }
    }
    EXPECT_TRUE(saw_standby);
}

// E63/E64 must not change the caller's live RX. Stage a pending RX set
// only; the active RX hold and the next tx->rx turnaround stay on the
// old settings. Both holds switch when apply_modem_config runs (echo).
TEST(AoRadioStates, E63E64StagesPendingRxUntilEcho) {
    reset_fake();
    rfm95w_t dev = make_dev(rfm95w::mode::kStandby);
    ASSERT_GE(rfm95w_apply_modem_config(&dev, rfm95w::kBw250, 7U, 5U, 15), 0);
    const std::size_t after_apply = g_writes.size();

    rfm95w_stage_pending_rx_settings(&dev, rfm95w::kBw500, 7U, 5U, 15);
    EXPECT_EQ(modem_cfg_writes_since(after_apply), 0U);
    EXPECT_TRUE(rfm95w_pending_rx_valid(&dev));
    ASSERT_NE(rfm95w_pending_rx_settings(&dev), nullptr);
    EXPECT_EQ(rfm95w_pending_rx_settings(&dev)->bw, rfm95w::kBw500);
    EXPECT_EQ(rfm95w_rx_settings(&dev)->bw, rfm95w::kBw250);
    EXPECT_EQ(rfm95w_tx_settings(&dev)->bw, rfm95w::kBw250);
    EXPECT_EQ(rfm95w_chip_settings(&dev)->bw, rfm95w::kBw250);
    EXPECT_FALSE(rfm95w_rx_write_pending(&dev));

    const std::size_t before_turnaround = g_writes.size();
    ASSERT_TRUE(rfm95w_start_rx(&dev));
    EXPECT_EQ(cfg1_bw(g_regs[rfm95w::reg::kModemConfig1]), rfm95w::kBw250);
    EXPECT_EQ(rfm95w_chip_settings(&dev)->bw, rfm95w::kBw250);
    EXPECT_EQ(rfm95w_rx_settings(&dev)->bw, rfm95w::kBw250);
    EXPECT_EQ(rfm95w_tx_settings(&dev)->bw, rfm95w::kBw250);
    EXPECT_TRUE(rfm95w_pending_rx_valid(&dev));
    EXPECT_EQ(rfm95w_pending_rx_settings(&dev)->bw, rfm95w::kBw500);
    for (std::size_t i = before_turnaround; i < g_writes.size(); ++i) {
        if (g_writes[i].reg == rfm95w::reg::kModemConfig1) {
            EXPECT_EQ(cfg1_bw(g_writes[i].val), rfm95w::kBw250);
        }
    }

    ASSERT_GE(rfm95w_apply_modem_config(&dev, rfm95w::kBw500, 7U, 5U, 15), 0);
    EXPECT_FALSE(rfm95w_pending_rx_valid(&dev));
    EXPECT_EQ(rfm95w_rx_settings(&dev)->bw, rfm95w::kBw500);
    EXPECT_EQ(rfm95w_tx_settings(&dev)->bw, rfm95w::kBw500);
    EXPECT_EQ(rfm95w_chip_settings(&dev)->bw, rfm95w::kBw500);
    EXPECT_EQ(cfg1_bw(g_regs[rfm95w::reg::kModemConfig1]), rfm95w::kBw500);
}

// W4. Receiver off (211.1-B-4 Table 3-3): the chip leaves RX Continuous for
// Standby. Out of RX already, nothing is written.
TEST(AoRadioStates, ReceiverOffLeavesRxForStandby) {
    reset_fake();
    rfm95w_t dev = make_dev(rfm95w::mode::kRxContinuous);
    g_regs[rfm95w::reg::kOpMode] = static_cast<uint8_t>(
        rfm95w::kLoRaMode | rfm95w::mode::kRxContinuous);
    EXPECT_TRUE(rfm95w_receiver_off(&dev));
    EXPECT_EQ(dev.mode, rfm95w::mode::kStandby);
    EXPECT_EQ(g_regs[rfm95w::reg::kOpMode] & kOpModeModeMask,
              rfm95w::mode::kStandby);

    g_writes.clear();
    EXPECT_TRUE(rfm95w_receiver_off(&dev));
    EXPECT_TRUE(g_writes.empty());
}

// Semtech SX1276/77/78 Errata Note Rev 1 §2.3: below 500 kHz clear bit 7 of
// RegDetectOptimize (0x31) and write 0x2F=0x40, 0x30=0x00; at 500 kHz set
// bit 7 of 0x31. Follows split RX/TX holds across switches.
TEST(AoRadioStates, Errata23AutomaticIfFollowsBandwidth) {
    reset_fake();
    g_regs[rfm95w::reg::kDetectOptimize] = 0x83U;
    rfm95w_t dev = make_dev(rfm95w::mode::kStandby);

    ASSERT_GE(rfm95w_apply_modem_config(&dev, rfm95w::kBw250, 7U, 5U, 15), 0);
    EXPECT_EQ(g_regs[rfm95w::reg::kDetectOptimize] & rfm95w::kDetectOptimizeAutoIfBit,
              0x00U);
    EXPECT_EQ(g_regs[rfm95w::reg::kDetectOptimize], 0x03U);
    EXPECT_EQ(g_regs[rfm95w::reg::kErrataIfFreq1], 0x40U);
    EXPECT_EQ(g_regs[rfm95w::reg::kErrataIfFreq2Spur], 0x00U);

    // Split RX hold at BW500 enables AutomaticIFOn only when entering RX;
    // TX hold at BW125 clears it back and writes 0x2F/0x30 on send_start.
    rfm95w_hold_rx_settings(&dev, rfm95w::kBw500, 7U, 5U, 15);
    rfm95w_hold_tx_settings(&dev, rfm95w::kBw125, 7U, 5U, 15);
    ASSERT_TRUE(rfm95w_start_rx(&dev));
    EXPECT_EQ(g_regs[rfm95w::reg::kDetectOptimize] & rfm95w::kDetectOptimizeAutoIfBit,
              rfm95w::kDetectOptimizeAutoIfBit);

    uint8_t payload[4] = {1, 2, 3, 4};
    ASSERT_TRUE(rfm95w_send_start(&dev, payload, sizeof(payload)));
    EXPECT_EQ(g_regs[rfm95w::reg::kDetectOptimize] & rfm95w::kDetectOptimizeAutoIfBit,
              0x00U);
    EXPECT_EQ(g_regs[rfm95w::reg::kErrataIfFreq1], 0x40U);
    EXPECT_EQ(g_regs[rfm95w::reg::kErrataIfFreq2Spur], 0x00U);
}

// R-45 / W11: 211.1-B-4 Tables 3-2 & 3-3 hold across EVERY MODE (inactive,
// connecting_l, connecting_t, active) for Prox-1 endpoints.
TEST(AoRadioStates, GateEnforcesTable32And33AcrossEveryMode) {
    using namespace rc::radio_top;
    const Mode modes[] = {
        Mode::inactive, Mode::connecting_l, Mode::connecting_t, Mode::active};
    const Duplex duplexes[] = {
        Duplex::full, Duplex::half,
        Duplex::simplex_transmit, Duplex::simplex_receive};
    for (Mode m : modes) {
        for (Duplex d : duplexes) {
            for (bool tx : {false, true}) {
                for (bool mod : {false, true}) {
                    const Controls c{m, d, tx, mod};
                    EXPECT_EQ(radio_ao_gate_rx_allowed(c, false),
                              receiver_on(c));
                    EXPECT_EQ(radio_ao_gate_tx_allowed(c, false),
                              transmitter_state(c) != TxState::off);
                }
            }
        }
    }
    // Explicit 211.0-B-6 §6.2.2.1(b) / Table 6-4 / Table 6-10 connecting checks:
    EXPECT_FALSE(radio_ao_gate_rx_allowed(
        Controls{Mode::inactive, Duplex::half, false, false}, false));
    EXPECT_FALSE(radio_ao_gate_tx_allowed(
        Controls{Mode::inactive, Duplex::half, true, true}, false));
    // S2 (connecting_l, half, !tx): RX on, TX off.
    EXPECT_TRUE(radio_ao_gate_rx_allowed(
        Controls{Mode::connecting_l, Duplex::half, false, false}, false));
    EXPECT_FALSE(radio_ao_gate_tx_allowed(
        Controls{Mode::connecting_l, Duplex::half, false, false}, false));
    // S11-S14 (connecting_t, half, tx): RX off, TX on.
    EXPECT_FALSE(radio_ao_gate_rx_allowed(
        Controls{Mode::connecting_t, Duplex::half, true, true}, false));
    EXPECT_TRUE(radio_ao_gate_tx_allowed(
        Controls{Mode::connecting_t, Duplex::half, true, true}, false));
    // S36 (connecting_t, half, !tx): RX on, TX off.
    EXPECT_TRUE(radio_ao_gate_rx_allowed(
        Controls{Mode::connecting_t, Duplex::half, false, false}, false));
    EXPECT_FALSE(radio_ao_gate_tx_allowed(
        Controls{Mode::connecting_t, Duplex::half, false, false}, false));
}

// Explicit non-Prox-1 Relay role policy: keeps RX/TX enabled in Mode::inactive.
TEST(AoRadioStates, RelayRoleAllowsRxAndTxOutsideProx1) {
    using namespace rc::radio_top;
    const Controls inactive{Mode::inactive, Duplex::half, false, false};
    EXPECT_TRUE(radio_ao_gate_rx_allowed(inactive, true));
    EXPECT_TRUE(radio_ao_gate_tx_allowed(inactive, true));
}
