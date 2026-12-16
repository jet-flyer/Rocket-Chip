// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Register-level host unit tests for src/drivers/i2c_master.cpp (R-75):
//   1. clock_sda_stuck() early-exit on SDA release & zero clocks when SDA=1
//   2. Probe-filtered sticky i2c_master_last_abort_source() / last_abort_addr()
//   3. 255 B async read FIFO bound (queued - got <= 16) + watermark restore
//   4. TX_ABRT (0x07800001) waits for STOP_DET without asserting IC_ENABLE.ABORT
//   5. Byte-255 STOP_DET + tail RX byte final async_drain() race fix
//   6. Mid-read blocking i2c_master_probe() joins async read and latches result

#include <gtest/gtest.h>
#include <stdint.h>
#include <vector>

#include "drivers/i2c_master.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/irq.h"
#include "host_stub_counters.h"
#include "pico/error.h"

namespace {

class I2cMasterAsyncTest : public ::testing::Test {
protected:
    i2c_hw_t* hw_ = nullptr;
    static uint8_t s_rxNextByte_;
    static bool s_nackCurrentAddr_;

    void SetUp() override {
        host_stub::reset();
        gpio_stub::g_gpio.reset(kI2cMasterSdaPin, kI2cMasterSclPin);
        irq_stub::reset();
        g_i2c0_hw.reset_sim();
        g_i2c1_hw.reset_sim();
        g_i2c0_inst.restart_on_next = false;
        g_i2c1_inst.restart_on_next = false;
        i2c_master_test_reset_state();
        hw_ = I2C_MASTER_INSTANCE->hw;
        s_rxNextByte_ = 0U;
        s_nackCurrentAddr_ = false;
    }

    // Simulates DW_apb_i2c shifting one queued read command onto the wire:
    // consumes 1 TX command, pushes 1 RX byte, and raises STOP_DET if the
    // command carried the STOP bit.
    void shift_all_pending_read_cmds() {
        while (hw_->txflr > 0U) {
            const size_t idx = hw_->tx_cmds.size() - hw_->txflr;
            const uint32_t cmd = hw_->tx_cmds[idx];
            hw_->txflr--;
            if ((cmd & I2C_IC_DATA_CMD_CMD_BITS) != 0U) {
                hw_->push_rx(s_rxNextByte_++);
            }
            if ((cmd & I2C_IC_DATA_CMD_STOP_BITS) != 0U) {
                hw_->raw_intr_stat |= I2C_IC_RAW_INTR_STAT_STOP_DET_BITS;
                hw_->status &= ~I2C_IC_STATUS_MST_ACTIVITY_BITS;
            }
        }
        if (hw_->txflr <= hw_->tx_tl) {
            hw_->raw_intr_stat |= I2C_IC_RAW_INTR_STAT_TX_EMPTY_BITS;
        }
    }

    static void instant_nack_hook(i2c_hw_t* hw, uint32_t /*cmd*/) {
        hw->txflr = 0U;
        hw->tx_abrt_source = 0x07800000U | I2C_IC_TX_ABRT_SOURCE_ABRT_7B_ADDR_NOACK_BITS;
        hw->raw_intr_stat |= I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS |
                             I2C_IC_RAW_INTR_STAT_STOP_DET_BITS;
        hw->status &= ~I2C_IC_STATUS_MST_ACTIVITY_BITS;
    }

    static void selective_read_or_probe_nack_hook(i2c_hw_t* hw, uint32_t cmd) {
        if ((hw->tar & I2C_IC_TAR_IC_TAR_BITS) == 0x69U) {
            instant_nack_hook(hw, cmd);
            return;
        }
        hw->txflr--;
        if ((cmd & I2C_IC_DATA_CMD_CMD_BITS) != 0U) {
            hw->push_rx(s_rxNextByte_++);
        }
        if ((cmd & I2C_IC_DATA_CMD_STOP_BITS) != 0U) {
            hw->raw_intr_stat |= I2C_IC_RAW_INTR_STAT_STOP_DET_BITS;
            hw->status &= ~I2C_IC_STATUS_MST_ACTIVITY_BITS;
        }
    }
};

uint8_t I2cMasterAsyncTest::s_rxNextByte_ = 0U;
bool I2cMasterAsyncTest::s_nackCurrentAddr_ = false;

TEST_F(I2cMasterAsyncTest, SdaStuckClocksNineAndNeverClocksIdleBus) {
    // Case A: Bus idle (SDA=1, SCL=1) -> 0 bit-banged SCL clocks on init or reset.
    ASSERT_TRUE(i2c_master_init());
    EXPECT_EQ(gpio_stub::g_gpio.scl_pulses, 0U);
    ASSERT_TRUE(i2c_master_reset());
    EXPECT_EQ(gpio_stub::g_gpio.scl_pulses, 0U);

    // Case B: Slave holding SDA=0 releases on pulse 3 -> still clocks all 9 recovery
    // clocks (UM10204 §3.1.16 master NACK) + 1 STOP clock = 10.
    gpio_stub::g_gpio.scl_pulses = 0U;
    gpio_stub::g_gpio.ext_high[kI2cMasterSdaPin] = false;
    gpio_stub::g_gpio.ext_high[kI2cMasterSclPin] = true;
    gpio_stub::g_gpio.release_sda_on_pulse = 3U;
    i2c_master_abort_and_idle();
    EXPECT_EQ(gpio_stub::g_gpio.scl_pulses, 10U);
    EXPECT_TRUE(i2c_master_lines_idle());

    // Case C: Slave holds SDA=0 past 9 clocks -> capped at 9 recovery clocks + 1 STOP clock = 10.
    gpio_stub::g_gpio.scl_pulses = 0U;
    gpio_stub::g_gpio.ext_high[kI2cMasterSdaPin] = false;
    gpio_stub::g_gpio.ext_high[kI2cMasterSclPin] = true;
    gpio_stub::g_gpio.release_sda_on_pulse = 0U;
    i2c_master_abort_and_idle();
    EXPECT_EQ(gpio_stub::g_gpio.scl_pulses, 10U);
}

TEST_F(I2cMasterAsyncTest, SdaStuckMidByteReadStartBeforeStopPreventsReLatch) {
    ASSERT_TRUE(i2c_master_init());

    // Slave mid-read holds SDA=0, then upcoming bits on falling SCL are 1, 0, then release.
    // clock_sda_stuck() runs 9 clocks to clear the byte, and bitbang_stop() issues START
    // before driving SCL low so the bus returns idle with slave_tx_active cleared.
    gpio_stub::g_gpio.scl_pulses = 0U;
    gpio_stub::g_gpio.ext_high[kI2cMasterSdaPin] = false;
    gpio_stub::g_gpio.ext_high[kI2cMasterSclPin] = true;
    gpio_stub::g_gpio.prev_scl_low = false;
    gpio_stub::g_gpio.prev_sda_low = true;
    gpio_stub::g_gpio.slave_tx_bits = {true, false, true};
    gpio_stub::g_gpio.slave_tx_idx = 0U;
    gpio_stub::g_gpio.slave_tx_active = true;

    i2c_master_abort_and_idle();
    EXPECT_TRUE(i2c_master_lines_idle());
    EXPECT_FALSE(gpio_stub::g_gpio.slave_tx_active);
    EXPECT_EQ(gpio_stub::g_gpio.scl_pulses, 10U);
}

TEST_F(I2cMasterAsyncTest, ProbeAddrNoackDoesNotPolluteStickyAbortTelemetry) {
    ASSERT_TRUE(i2c_master_init());
    hw_->on_data_cmd = &I2cMasterAsyncTest::instant_nack_hook;

    // Probing absent sensors (e.g. 0x0C, 0x69, 0x77 on Station) must not pollute sticky abort state.
    EXPECT_FALSE(i2c_master_probe(0x69U, 2000U));
    EXPECT_EQ(i2c_master_last_abort_source(), 0U);
    EXPECT_EQ(i2c_master_last_abort_addr(), 0U);

    // A real transfer NACK on 0x10 must record both reason and 7-bit target address.
    uint8_t byte = 0U;
    EXPECT_EQ(i2c_master_read(0x10U, &byte, 1U, 2000U), PICO_ERROR_GENERIC);
    EXPECT_EQ(i2c_master_last_abort_source(), 0x07800001U);
    EXPECT_EQ(i2c_master_last_abort_addr(), 0x10U);

    // Subsequent probe NACK on 0x77 must preserve the 0x10 abort record.
    EXPECT_FALSE(i2c_master_probe(0x77U, 2000U));
    EXPECT_EQ(i2c_master_last_abort_source(), 0x07800001U);
    EXPECT_EQ(i2c_master_last_abort_addr(), 0x10U);
}

TEST_F(I2cMasterAsyncTest, AsyncRead255BoundsFifoDepthAndRestoresWatermarks) {
    ASSERT_TRUE(i2c_master_init());
    std::vector<uint8_t> buf(255U, 0U);

    ASSERT_TRUE(i2c_master_read_async_start(0x10U, buf.data(), buf.size(), 50000U));
    EXPECT_EQ(hw_->tx_tl, 8U);
    EXPECT_EQ(hw_->rx_tl, 7U);
    EXPECT_EQ(hw_->tx_cmds.size(), 16U);

    // Worst-case ISR latency simulation: let all queued TX commands shift into
    // the RX FIFO before firing each ISR tick. Must never exceed 16 bytes or RX_OVER.
    int poll_rc = 0;
    int result = 0;
    for (int step = 0; step < 40; ++step) {
        shift_all_pending_read_cmds();
        EXPECT_EQ(hw_->raw_intr_stat & I2C_IC_RAW_INTR_STAT_RX_OVER_BITS, 0U);
        i2c_master_test_fire_irq();
        poll_rc = i2c_master_read_async_poll(&result);
        if (poll_rc != 0) {
            break;
        }
    }

    EXPECT_EQ(poll_rc, 1);
    EXPECT_EQ(result, 255);
    EXPECT_LE(hw_->max_outstanding, 16U);
    EXPECT_EQ(hw_->clr_rx_over_reads, 1U);  // Only the initial clear at start
    EXPECT_EQ(hw_->tx_tl, 0U);
    EXPECT_EQ(hw_->rx_tl, 0U);
    EXPECT_EQ(hw_->intr_mask, 0U);
    for (size_t i = 0; i < buf.size(); ++i) {
        EXPECT_EQ(buf[i], static_cast<uint8_t>(i));
    }
}

TEST_F(I2cMasterAsyncTest, TxAbrtWaitsForStopDetWithoutAssertingUserAbort) {
    ASSERT_TRUE(i2c_master_init());
    uint8_t buf[32]{};

    ASSERT_TRUE(i2c_master_read_async_start(0x10U, buf, sizeof(buf), 50000U));

    // Simulate MT3333 busy NACK (0x07800001) while DW_apb is still issuing its STOP
    // (MST_ACTIVITY=1, STOP_DET=0 on the first ISR entry).
    hw_->txflr = 0U;
    hw_->tx_abrt_source = 0x07800001U;
    hw_->raw_intr_stat = I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS;
    hw_->status = I2C_IC_STATUS_MST_ACTIVITY_BITS;

    i2c_master_test_fire_irq();
    EXPECT_EQ(hw_->user_abort_writes, 0U);
    EXPECT_EQ(hw_->intr_mask, I2C_IC_INTR_MASK_M_STOP_DET_BITS);

    int result = 0;
    EXPECT_EQ(i2c_master_read_async_poll(&result), 0);

    // Hardware finishes STOP condition on the wire.
    hw_->status = 0U;
    hw_->raw_intr_stat |= I2C_IC_RAW_INTR_STAT_STOP_DET_BITS;
    i2c_master_test_fire_irq();

    EXPECT_EQ(i2c_master_read_async_poll(&result), -1);
    EXPECT_EQ(result, PICO_ERROR_GENERIC);
    EXPECT_EQ(hw_->user_abort_writes, 0U);
    EXPECT_EQ(i2c_master_last_abort_source(), 0x07800001U);
    EXPECT_EQ(i2c_master_last_abort_addr(), 0x10U);
}

TEST_F(I2cMasterAsyncTest, Byte255StopDetDrainsTailRxByteBeforeCompletionCheck) {
    ASSERT_TRUE(i2c_master_init());
    std::vector<uint8_t> buf(255U, 0U);

    ASSERT_TRUE(i2c_master_read_async_start(0x10U, buf.data(), buf.size(), 50000U));

    // Pump up to 254 bytes drained, with command #255 (carrying STOP) still shifting.
    while (hw_->tx_cmds.size() < 255U) {
        shift_all_pending_read_cmds();
        i2c_master_test_fire_irq();
    }
    ASSERT_EQ(hw_->tx_cmds.size(), 255U);
    ASSERT_GT(hw_->txflr, 0U);

    // Drain all except the very last command, then fire ISR so got == 254 and
    // queued == 255.
    while (hw_->txflr > 1U) {
        const size_t idx = hw_->tx_cmds.size() - hw_->txflr;
        const uint32_t cmd = hw_->tx_cmds[idx];
        hw_->txflr--;
        if ((cmd & I2C_IC_DATA_CMD_CMD_BITS) != 0U) {
            hw_->push_rx(s_rxNextByte_++);
        }
    }
    i2c_master_test_fire_irq();

    int result = 0;
    EXPECT_EQ(i2c_master_read_async_poll(&result), 0);

    // Final byte (255) lands in RX FIFO at the exact same moment STOP_DET asserts.
    shift_all_pending_read_cmds();
    ASSERT_NE(hw_->raw_intr_stat & I2C_IC_RAW_INTR_STAT_STOP_DET_BITS, 0U);
    ASSERT_EQ(hw_->rx_fifo.size(), 1U);

    i2c_master_test_fire_irq();
    EXPECT_EQ(i2c_master_read_async_poll(&result), 1);
    EXPECT_EQ(result, 255);
    EXPECT_EQ(buf[254], 254U);
}

TEST_F(I2cMasterAsyncTest, MidReadBlockingProbeJoinsAsyncAndPreservesReadyResult) {
    ASSERT_TRUE(i2c_master_init());
    std::vector<uint8_t> buf(64U, 0U);

    hw_->on_data_cmd = &I2cMasterAsyncTest::selective_read_or_probe_nack_hook;
    ASSERT_TRUE(i2c_master_read_async_start(0x10U, buf.data(), buf.size(), 50000U));

    // Before gps_pa1010d polls, a CLI command (e.g. `q -> b`) probes absent 0x69.
    // take_lock() must join_async() to completion, run the probe, and preserve
    // the completed 64-byte read result for the next async poll.
    EXPECT_FALSE(i2c_master_probe(0x69U, 2000U));
    EXPECT_EQ(i2c_master_last_abort_source(), 0U);
    EXPECT_EQ(i2c_master_last_abort_addr(), 0U);

    int result = 0;
    EXPECT_EQ(i2c_master_read_async_poll(&result), 1);
    EXPECT_EQ(result, 64);
    for (size_t i = 0; i < buf.size(); ++i) {
        EXPECT_EQ(buf[i], static_cast<uint8_t>(i));
    }

    // Subsequent poll after consuming ready result returns 0 (idle).
    EXPECT_EQ(i2c_master_read_async_poll(&result), 0);
}

}  // namespace
