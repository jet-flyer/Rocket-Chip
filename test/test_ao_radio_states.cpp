// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Item 3 phase 3.3 step 1: AO_Radio QEP (idle/tx/rx/retune-in-progress)
// and split RX/TX modem holds in sx1276_lora.

#include <gtest/gtest.h>
#include <stdint.h>

#include <atomic>
#include <vector>

#include "active_objects/ao_radio_qstate.h"
#include "drivers/spi_bus.h"
#include "drivers/sx1276_lora.h"
#include "host_stub_counters.h"
#include "safety/rf_tx_kill.h"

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

Sx1276LoRa make_dev(uint8_t mode) {
    Sx1276LoRa dev{};
    dev.core.cs_pin = kCs;
    dev.core.rst_pin = 11U;
    dev.core.irq_pin = 12U;
    dev.core.initialized = true;
    dev.core.active_modem = Sx1276Modem::kLoRa;
    dev.core.op_mode = mode;
    dev.core.reg_write_ok = true;
    return dev;
}

void reset_fake() {
    host_stub::reset();
    rc::rf_tx_kill_test_reset();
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
        if ((r == sx1276::reg::kModemConfig1) ||
            (r == sx1276::reg::kModemConfig2) ||
            (r == sx1276::reg::kModemConfig3)) {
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
    if (reg == sx1276::reg::kOpMode && g_opmode_stale_left > 0U) {
        --g_opmode_stale_left;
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
    if (reg == sx1276::reg::kLna) {
        g_regs[reg] = static_cast<uint8_t>(
            g_regs[reg] & sx1276::kLnaReadbackMask);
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
    Sx1276LoRa dev = make_dev(sx1276::mode::kStandby);
    ASSERT_GE(sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw125, 7U, 5U, 15), 0);
    const std::size_t after_apply = g_writes.size();

    sx1276_lora_hold_rx_settings(&dev, sx1276::kLoRaBw500, 7U, 5U, 15);
    EXPECT_EQ(modem_cfg_writes_since(after_apply), 0U);
    EXPECT_EQ(sx1276_lora_rx_settings(&dev)->bw, sx1276::kLoRaBw500);
    EXPECT_EQ(sx1276_lora_tx_settings(&dev)->bw, sx1276::kLoRaBw125);
    EXPECT_EQ(sx1276_lora_chip_settings(&dev)->bw, sx1276::kLoRaBw125);
    EXPECT_TRUE(sx1276_lora_rx_write_pending(&dev));
    EXPECT_FALSE(sx1276_lora_tx_write_pending(&dev));

    ASSERT_TRUE(sx1276_lora_start_rx(&dev));
    EXPECT_EQ(cfg1_bw(g_regs[sx1276::reg::kModemConfig1]), sx1276::kLoRaBw500);
    EXPECT_EQ(sx1276_lora_chip_settings(&dev)->bw, sx1276::kLoRaBw500);
    EXPECT_EQ(sx1276_lora_tx_settings(&dev)->bw, sx1276::kLoRaBw125);
    EXPECT_FALSE(sx1276_lora_rx_write_pending(&dev));
    EXPECT_GE(modem_cfg_writes_since(after_apply), 1U);
}

TEST(AoRadioStates, RxRetuneWhileTxPendingLeavesTxSetIntact) {
    reset_fake();
    Sx1276LoRa dev = make_dev(sx1276::mode::kStandby);
    ASSERT_GE(sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw125, 7U, 5U, 15), 0);

    sx1276_lora_hold_rx_settings(&dev, sx1276::kLoRaBw500, 7U, 5U, 15);
    uint8_t payload[4] = {1, 2, 3, 4};
    ASSERT_TRUE(sx1276_lora_send_start(&dev, payload, sizeof(payload)));

    EXPECT_EQ(sx1276_lora_tx_settings(&dev)->bw, sx1276::kLoRaBw125);
    EXPECT_EQ(sx1276_lora_chip_settings(&dev)->bw, sx1276::kLoRaBw125);
    EXPECT_EQ(cfg1_bw(g_regs[sx1276::reg::kModemConfig1]), sx1276::kLoRaBw125);
    EXPECT_EQ(sx1276_lora_rx_settings(&dev)->bw, sx1276::kLoRaBw500);
    EXPECT_TRUE(sx1276_lora_rx_write_pending(&dev));
    EXPECT_FALSE(sx1276_lora_tx_write_pending(&dev));
}

TEST(AoRadioStates, SwitchToTxWritesHeldTxSet) {
    reset_fake();
    Sx1276LoRa dev = make_dev(sx1276::mode::kStandby);
    ASSERT_GE(sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw125, 7U, 5U, 15), 0);
    sx1276_lora_hold_tx_settings(&dev, sx1276::kLoRaBw250, 7U, 5U, 15);
    sx1276_lora_hold_rx_settings(&dev, sx1276::kLoRaBw500, 7U, 5U, 15);
    EXPECT_TRUE(sx1276_lora_tx_write_pending(&dev));
    EXPECT_TRUE(sx1276_lora_rx_write_pending(&dev));

    uint8_t payload[4] = {1, 2, 3, 4};
    ASSERT_TRUE(sx1276_lora_send_start(&dev, payload, sizeof(payload)));
    EXPECT_EQ(cfg1_bw(g_regs[sx1276::reg::kModemConfig1]), sx1276::kLoRaBw250);
    EXPECT_EQ(sx1276_lora_chip_settings(&dev)->bw, sx1276::kLoRaBw250);
    EXPECT_EQ(sx1276_lora_tx_settings(&dev)->bw, sx1276::kLoRaBw250);
    EXPECT_EQ(sx1276_lora_rx_settings(&dev)->bw, sx1276::kLoRaBw500);
    EXPECT_FALSE(sx1276_lora_tx_write_pending(&dev));
    EXPECT_TRUE(sx1276_lora_rx_write_pending(&dev));
}

TEST(AoRadioStates, ApplyModemConfigSeedsBothHolds) {
    reset_fake();
    Sx1276LoRa dev = make_dev(sx1276::mode::kStandby);
    ASSERT_GE(sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw250, 7U, 6U, 15), 0);
    EXPECT_EQ(sx1276_lora_rx_settings(&dev)->bw, sx1276::kLoRaBw250);
    EXPECT_EQ(sx1276_lora_tx_settings(&dev)->bw, sx1276::kLoRaBw250);
    EXPECT_EQ(sx1276_lora_chip_settings(&dev)->bw, sx1276::kLoRaBw250);
    EXPECT_EQ(sx1276_lora_rx_settings(&dev)->cr, 6U);
    EXPECT_FALSE(sx1276_lora_rx_write_pending(&dev));
    EXPECT_FALSE(sx1276_lora_tx_write_pending(&dev));
}

TEST(AoRadioStates, ErrataRegsFollowBandwidthAt915MHz) {
    reset_fake();
    Sx1276LoRa dev = make_dev(sx1276::mode::kStandby);
    ASSERT_GE(sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw125, 7U, 5U, 15), 0);
    EXPECT_EQ(g_regs[sx1276::reg::kErrataDetectOptimize], 0x03U);
    EXPECT_EQ(sx1276_lora_rx_settings(&dev)->errata_0x36, 0x03U);
    EXPECT_EQ(sx1276_lora_tx_settings(&dev)->errata_0x36, 0x03U);

    sx1276_lora_hold_rx_settings(&dev, sx1276::kLoRaBw500, 7U, 5U, 15);
    ASSERT_TRUE(sx1276_lora_start_rx(&dev));
    EXPECT_EQ(g_regs[sx1276::reg::kErrataDetectOptimize], 0x02U);
    EXPECT_EQ(g_regs[sx1276::reg::kErrataIfFreq2], 0x64U);
    EXPECT_EQ(sx1276_lora_rx_settings(&dev)->errata_0x36, 0x02U);
    EXPECT_EQ(sx1276_lora_rx_settings(&dev)->errata_0x3A, 0x64U);
    EXPECT_EQ(sx1276_lora_tx_settings(&dev)->errata_0x36, 0x03U);
}

TEST(AoRadioStates, SwitchGoesViaStandbyNeverSleep) {
    reset_fake();
    Sx1276LoRa dev = make_dev(sx1276::mode::kRxContinuous);
    g_regs[sx1276::reg::kOpMode] =
        static_cast<uint8_t>(sx1276::kLoRaMode | sx1276::mode::kRxContinuous);
    ASSERT_GE(sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw125, 7U, 5U, 15), 0);
    sx1276_lora_hold_tx_settings(&dev, sx1276::kLoRaBw250, 7U, 5U, 15);
    const std::size_t after_hold = g_writes.size();
    uint8_t payload[4] = {1, 2, 3, 4};
    ASSERT_TRUE(sx1276_lora_send_start(&dev, payload, sizeof(payload)));
    const uint8_t sleep = static_cast<uint8_t>(
        sx1276::kLoRaMode | sx1276::mode::kSleep);
    bool saw_standby = false;
    for (std::size_t i = after_hold; i < g_writes.size(); ++i) {
        if (g_writes[i].reg == sx1276::reg::kOpMode) {
            EXPECT_NE(g_writes[i].val, sleep);
            if ((g_writes[i].val & 0x07U) == sx1276::mode::kStandby) {
                saw_standby = true;
            }
        }
    }
    EXPECT_TRUE(saw_standby);
}

TEST(AoRadioStates, E63E64StagesPendingRxUntilEcho) {
    reset_fake();
    Sx1276LoRa dev = make_dev(sx1276::mode::kStandby);
    ASSERT_GE(sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw250, 7U, 5U, 15), 0);
    const std::size_t after_apply = g_writes.size();

    sx1276_lora_stage_pending_rx_settings(&dev, sx1276::kLoRaBw500, 7U, 5U, 15);
    EXPECT_EQ(modem_cfg_writes_since(after_apply), 0U);
    EXPECT_TRUE(sx1276_lora_pending_rx_valid(&dev));
    ASSERT_NE(sx1276_lora_pending_rx_settings(&dev), nullptr);
    EXPECT_EQ(sx1276_lora_pending_rx_settings(&dev)->bw, sx1276::kLoRaBw500);
    EXPECT_EQ(sx1276_lora_rx_settings(&dev)->bw, sx1276::kLoRaBw250);
    EXPECT_EQ(sx1276_lora_tx_settings(&dev)->bw, sx1276::kLoRaBw250);
    EXPECT_EQ(sx1276_lora_chip_settings(&dev)->bw, sx1276::kLoRaBw250);
    EXPECT_FALSE(sx1276_lora_rx_write_pending(&dev));

    const std::size_t before_turnaround = g_writes.size();
    ASSERT_TRUE(sx1276_lora_start_rx(&dev));
    EXPECT_EQ(cfg1_bw(g_regs[sx1276::reg::kModemConfig1]), sx1276::kLoRaBw250);
    EXPECT_EQ(sx1276_lora_chip_settings(&dev)->bw, sx1276::kLoRaBw250);
    EXPECT_EQ(sx1276_lora_rx_settings(&dev)->bw, sx1276::kLoRaBw250);
    EXPECT_EQ(sx1276_lora_tx_settings(&dev)->bw, sx1276::kLoRaBw250);
    EXPECT_TRUE(sx1276_lora_pending_rx_valid(&dev));
    EXPECT_EQ(sx1276_lora_pending_rx_settings(&dev)->bw, sx1276::kLoRaBw500);
    for (std::size_t i = before_turnaround; i < g_writes.size(); ++i) {
        if (g_writes[i].reg == sx1276::reg::kModemConfig1) {
            EXPECT_EQ(cfg1_bw(g_writes[i].val), sx1276::kLoRaBw250);
        }
    }

    ASSERT_GE(sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw500, 7U, 5U, 15), 0);
    EXPECT_FALSE(sx1276_lora_pending_rx_valid(&dev));
    EXPECT_EQ(sx1276_lora_rx_settings(&dev)->bw, sx1276::kLoRaBw500);
    EXPECT_EQ(sx1276_lora_tx_settings(&dev)->bw, sx1276::kLoRaBw500);
    EXPECT_EQ(sx1276_lora_chip_settings(&dev)->bw, sx1276::kLoRaBw500);
    EXPECT_EQ(cfg1_bw(g_regs[sx1276::reg::kModemConfig1]), sx1276::kLoRaBw500);
}

TEST(AoRadioStates, ReceiverOffLeavesRxForStandby) {
    reset_fake();
    Sx1276LoRa dev = make_dev(sx1276::mode::kRxContinuous);
    g_regs[sx1276::reg::kOpMode] = static_cast<uint8_t>(
        sx1276::kLoRaMode | sx1276::mode::kRxContinuous);
    EXPECT_TRUE(sx1276_lora_receiver_off(&dev));
    EXPECT_EQ(dev.core.op_mode, sx1276::mode::kStandby);
    EXPECT_EQ(g_regs[sx1276::reg::kOpMode] & kOpModeModeMask,
              sx1276::mode::kStandby);

    g_writes.clear();
    EXPECT_TRUE(sx1276_lora_receiver_off(&dev));
    EXPECT_TRUE(g_writes.empty());
}

TEST(AoRadioStates, Errata23AutomaticIfFollowsBandwidth) {
    reset_fake();
    g_regs[sx1276::reg::kDetectOptimize] = 0x83U;
    Sx1276LoRa dev = make_dev(sx1276::mode::kStandby);

    ASSERT_GE(sx1276_lora_apply_modem_config(&dev, sx1276::kLoRaBw250, 7U, 5U, 15), 0);
    EXPECT_EQ(g_regs[sx1276::reg::kDetectOptimize] & sx1276::kDetectOptimizeAutoIfBit,
              0x00U);
    EXPECT_EQ(g_regs[sx1276::reg::kDetectOptimize], 0x03U);
    EXPECT_EQ(g_regs[sx1276::reg::kErrataIfFreq1], 0x40U);
    EXPECT_EQ(g_regs[sx1276::reg::kErrataIfFreq2Spur], 0x00U);

    sx1276_lora_hold_rx_settings(&dev, sx1276::kLoRaBw500, 7U, 5U, 15);
    sx1276_lora_hold_tx_settings(&dev, sx1276::kLoRaBw125, 7U, 5U, 15);
    ASSERT_TRUE(sx1276_lora_start_rx(&dev));
    EXPECT_EQ(g_regs[sx1276::reg::kDetectOptimize] & sx1276::kDetectOptimizeAutoIfBit,
              sx1276::kDetectOptimizeAutoIfBit);

    uint8_t payload[4] = {1, 2, 3, 4};
    ASSERT_TRUE(sx1276_lora_send_start(&dev, payload, sizeof(payload)));
    EXPECT_EQ(g_regs[sx1276::reg::kDetectOptimize] & sx1276::kDetectOptimizeAutoIfBit,
              0x00U);
    EXPECT_EQ(g_regs[sx1276::reg::kErrataIfFreq1], 0x40U);
    EXPECT_EQ(g_regs[sx1276::reg::kErrataIfFreq2Spur], 0x00U);
}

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
                    EXPECT_EQ(radio_ao_gate_rx_allowed(c, false), receiver_on(c));
                    EXPECT_EQ(radio_ao_gate_tx_allowed(c, false),
                              transmitter_state(c) != TxState::off);
                }
            }
        }
    }
    EXPECT_FALSE(radio_ao_gate_rx_allowed(
        Controls{Mode::inactive, Duplex::half, false, false}, false));
    EXPECT_FALSE(radio_ao_gate_tx_allowed(
        Controls{Mode::inactive, Duplex::half, true, true}, false));
    EXPECT_TRUE(radio_ao_gate_rx_allowed(
        Controls{Mode::connecting_l, Duplex::half, false, false}, false));
    EXPECT_FALSE(radio_ao_gate_tx_allowed(
        Controls{Mode::connecting_l, Duplex::half, false, false}, false));
    EXPECT_FALSE(radio_ao_gate_rx_allowed(
        Controls{Mode::connecting_t, Duplex::half, true, true}, false));
    EXPECT_TRUE(radio_ao_gate_tx_allowed(
        Controls{Mode::connecting_t, Duplex::half, true, true}, false));
    EXPECT_TRUE(radio_ao_gate_rx_allowed(
        Controls{Mode::connecting_t, Duplex::half, false, false}, false));
    EXPECT_FALSE(radio_ao_gate_tx_allowed(
        Controls{Mode::connecting_t, Duplex::half, false, false}, false));
}

TEST(AoRadioStates, RelayRoleAllowsRxAndTxOutsideProx1) {
    using namespace rc::radio_top;
    const Controls inactive{Mode::inactive, Duplex::half, false, false};
    EXPECT_TRUE(radio_ao_gate_rx_allowed(inactive, true));
    EXPECT_TRUE(radio_ao_gate_tx_allowed(inactive, true));
}
