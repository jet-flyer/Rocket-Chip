// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Register-level DW_apb_i2c host stub for test_i2c_master_async.

#ifndef ROCKETCHIP_TEST_I2C_MASTER_STUBS_HARDWARE_I2C_H
#define ROCKETCHIP_TEST_I2C_MASTER_STUBS_HARDWARE_I2C_H

#include <stddef.h>
#include <stdint.h>
#include <deque>
#include <vector>
#include "pico/stdlib.h"

constexpr uint32_t I2C_IC_RAW_INTR_STAT_RX_OVER_BITS  = 0x00000002U;
constexpr uint32_t I2C_IC_RAW_INTR_STAT_RX_FULL_BITS  = 0x00000004U;
constexpr uint32_t I2C_IC_RAW_INTR_STAT_TX_EMPTY_BITS = 0x00000010U;
constexpr uint32_t I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS  = 0x00000040U;
constexpr uint32_t I2C_IC_RAW_INTR_STAT_STOP_DET_BITS = 0x00000200U;

constexpr uint32_t I2C_IC_INTR_MASK_M_RX_OVER_BITS    = 0x00000002U;
constexpr uint32_t I2C_IC_INTR_MASK_M_RX_FULL_BITS    = 0x00000004U;
constexpr uint32_t I2C_IC_INTR_MASK_M_TX_EMPTY_BITS   = 0x00000010U;
constexpr uint32_t I2C_IC_INTR_MASK_M_TX_ABRT_BITS    = 0x00000040U;
constexpr uint32_t I2C_IC_INTR_MASK_M_STOP_DET_BITS   = 0x00000200U;

constexpr uint32_t I2C_IC_TX_ABRT_SOURCE_ABRT_7B_ADDR_NOACK_BITS = 0x00000001U;
constexpr uint32_t I2C_IC_TX_ABRT_SOURCE_ABRT_TXDATA_NOACK_BITS  = 0x00000008U;
constexpr uint32_t I2C_IC_TX_ABRT_SOURCE_ABRT_USER_ABRT_BITS     = 0x00010000U;

constexpr uint32_t I2C_IC_ENABLE_ENABLE_BITS          = 0x00000001U;
constexpr uint32_t I2C_IC_ENABLE_ABORT_BITS           = 0x00000002U;
constexpr uint32_t I2C_IC_ENABLE_STATUS_IC_EN_BITS    = 0x00000001U;
constexpr uint32_t I2C_IC_STATUS_MST_ACTIVITY_BITS    = 0x00000020U;
constexpr uint32_t I2C_IC_TAR_IC_TAR_BITS             = 0x000003FFU;

constexpr uint32_t I2C_IC_DATA_CMD_CMD_BITS           = 0x00000100U;
constexpr uint32_t I2C_IC_DATA_CMD_STOP_LSB           = 9U;
constexpr uint32_t I2C_IC_DATA_CMD_STOP_BITS          = (1U << I2C_IC_DATA_CMD_STOP_LSB);
constexpr uint32_t I2C_IC_DATA_CMD_RESTART_LSB        = 10U;

inline uint32_t bool_to_bit(bool b) {
    return b ? 1U : 0U;
}

struct i2c_hw_t;

namespace i2c_stub {
using DataCmdHook = void (*)(i2c_hw_t* hw, uint32_t cmd);
}  // namespace i2c_stub

struct i2c_hw_t {
    struct EnableReg {
        i2c_hw_t* owner = nullptr;
        uint32_t value = 0U;
        EnableReg& operator=(uint32_t v) {
            value = v;
            if ((v & I2C_IC_ENABLE_ABORT_BITS) != 0U) {
                owner->user_abort_writes++;
                if (owner->auto_clear_user_abort) {
                    value &= ~I2C_IC_ENABLE_ABORT_BITS;
                    owner->status &= ~I2C_IC_STATUS_MST_ACTIVITY_BITS;
                    owner->raw_intr_stat |= I2C_IC_RAW_INTR_STAT_STOP_DET_BITS;
                }
            }
            if ((v & I2C_IC_ENABLE_ENABLE_BITS) != 0U) {
                owner->enable_status = I2C_IC_ENABLE_STATUS_IC_EN_BITS;
            } else {
                owner->enable_status = 0U;
                owner->status &= ~I2C_IC_STATUS_MST_ACTIVITY_BITS;
            }
            return *this;
        }
        operator uint32_t() const { return value; }
    };

    struct DataCmdReg {
        i2c_hw_t* owner = nullptr;
        DataCmdReg& operator=(uint32_t cmd) {
            owner->tx_cmds.push_back(cmd);
            if (owner->txflr < 16U) {
                owner->txflr++;
            }
            const size_t in_flight = owner->txflr + owner->rx_fifo.size();
            if (in_flight > owner->max_outstanding) {
                owner->max_outstanding = in_flight;
            }
            if (owner->on_data_cmd != nullptr) {
                owner->on_data_cmd(owner, cmd);
            }
            return *this;
        }
        operator uint32_t() {
            if (owner->rx_fifo.empty()) {
                return 0U;
            }
            const uint8_t b = owner->rx_fifo.front();
            owner->rx_fifo.pop_front();
            owner->rxflr = static_cast<uint32_t>(owner->rx_fifo.size());
            return b;
        }
    };

    struct ClrTxAbrtReg {
        i2c_hw_t* owner = nullptr;
        operator uint32_t() {
            owner->clr_tx_abrt_reads++;
            owner->raw_intr_stat &= ~I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS;
            owner->tx_abrt_source = 0U;
            return 0U;
        }
    };

    struct ClrStopDetReg {
        i2c_hw_t* owner = nullptr;
        operator uint32_t() {
            owner->clr_stop_det_reads++;
            owner->raw_intr_stat &= ~I2C_IC_RAW_INTR_STAT_STOP_DET_BITS;
            return 0U;
        }
    };

    struct ClrRxOverReg {
        i2c_hw_t* owner = nullptr;
        operator uint32_t() {
            owner->clr_rx_over_reads++;
            owner->raw_intr_stat &= ~I2C_IC_RAW_INTR_STAT_RX_OVER_BITS;
            return 0U;
        }
    };

    uint32_t con = 0U;
    uint32_t tar = 0U;
    DataCmdReg data_cmd{this};
    uint32_t raw_intr_stat = I2C_IC_RAW_INTR_STAT_TX_EMPTY_BITS;
    uint32_t intr_mask = 0U;
    uint32_t rx_tl = 0U;
    uint32_t tx_tl = 0U;
    ClrTxAbrtReg clr_tx_abrt{this};
    ClrRxOverReg clr_rx_over{this};
    ClrStopDetReg clr_stop_det{this};
    EnableReg enable{this, 0U};
    uint32_t status = 0U;
    uint32_t txflr = 0U;
    uint32_t rxflr = 0U;
    uint32_t tx_abrt_source = 0U;
    uint32_t enable_status = 0U;

    // Simulation state
    std::vector<uint32_t> tx_cmds;
    std::deque<uint8_t> rx_fifo;
    size_t max_outstanding = 0U;
    uint32_t user_abort_writes = 0U;
    uint32_t clr_tx_abrt_reads = 0U;
    uint32_t clr_stop_det_reads = 0U;
    uint32_t clr_rx_over_reads = 0U;
    uint32_t init_calls = 0U;
    bool auto_clear_user_abort = true;
    i2c_stub::DataCmdHook on_data_cmd = nullptr;

    void push_rx(uint8_t b) {
        if (rx_fifo.size() >= 16U) {
            raw_intr_stat |= I2C_IC_RAW_INTR_STAT_RX_OVER_BITS;
            return;
        }
        rx_fifo.push_back(b);
        rxflr = static_cast<uint32_t>(rx_fifo.size());
    }

    void reset_sim() {
        con = 0U;
        tar = 0U;
        raw_intr_stat = I2C_IC_RAW_INTR_STAT_TX_EMPTY_BITS;
        intr_mask = 0U;
        rx_tl = 0U;
        tx_tl = 0U;
        enable.value = 0U;
        status = 0U;
        txflr = 0U;
        rxflr = 0U;
        tx_abrt_source = 0U;
        enable_status = 0U;
        tx_cmds.clear();
        rx_fifo.clear();
        max_outstanding = 0U;
        user_abort_writes = 0U;
        clr_tx_abrt_reads = 0U;
        clr_stop_det_reads = 0U;
        clr_rx_over_reads = 0U;
        init_calls = 0U;
        auto_clear_user_abort = true;
        on_data_cmd = nullptr;
    }
};

struct i2c_inst_t {
    i2c_hw_t* hw;
    bool restart_on_next;
};

inline i2c_hw_t g_i2c0_hw{};
inline i2c_hw_t g_i2c1_hw{};
inline i2c_inst_t g_i2c0_inst{&g_i2c0_hw, false};
inline i2c_inst_t g_i2c1_inst{&g_i2c1_hw, false};

#define i2c0 (&g_i2c0_inst)
#define i2c1 (&g_i2c1_inst)

inline uint i2c_init(i2c_inst_t* i2c, uint baudrate) {
    i2c->hw->init_calls++;
    i2c->hw->txflr = 0U;
    i2c->hw->rx_fifo.clear();
    i2c->hw->rxflr = 0U;
    i2c->hw->raw_intr_stat = I2C_IC_RAW_INTR_STAT_TX_EMPTY_BITS;
    i2c->hw->intr_mask = 0U;
    i2c->hw->tx_tl = 0U;
    i2c->hw->rx_tl = 0U;
    i2c->hw->enable = I2C_IC_ENABLE_ENABLE_BITS;
    i2c->restart_on_next = false;
    return baudrate;
}

inline size_t i2c_get_read_available(i2c_inst_t* i2c) {
    return i2c->hw->rx_fifo.size();
}

inline size_t i2c_get_write_available(i2c_inst_t* i2c) {
    return (i2c->hw->txflr < 16U) ? (16U - i2c->hw->txflr) : 0U;
}

#endif  // ROCKETCHIP_TEST_I2C_MASTER_STUBS_HARDWARE_I2C_H
