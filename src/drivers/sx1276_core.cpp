// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Shared SX1276 Hardware Core implementation.

#include "drivers/sx1276_core.h"

#include "drivers/spi_bus.h"
#include "hardware/gpio.h"
#include "pico/time.h"
#include "rocketchip/rc_log.h"
#include "safety/rf_tx_kill.h"

namespace {

constexpr uint32_t kResetPulseLowMs = 10U;
constexpr uint32_t kResetPulseHighMs = 10U;
constexpr uint32_t kModeSettleMs = 10U;

constexpr uint8_t kOpModeCompareMask = 0x87U;
constexpr uint8_t kOpModePollMax = 64U;
constexpr uint32_t kOpModePollUs = 3000U;
constexpr uint64_t kOpModePollStepUs = 50ULL;
constexpr uint64_t kFskRxFsRxSettleUs = 500ULL;

constexpr uint8_t kImageCalPollMax = 128U;
constexpr uint32_t kImageCalTimeoutUs = 20000U;
constexpr uint64_t kImageCalPollStepUs = 200ULL;

#if defined(ROCKETCHIP_RADIO_FREQ_HZ)
constexpr uint32_t kDefaultFreqHz = ROCKETCHIP_RADIO_FREQ_HZ;
#else
constexpr uint32_t kDefaultFreqHz = 915000000U;
#endif
static_assert((kDefaultFreqHz >= 902300000U) && (kDefaultFreqHz <= 927700000U),
              "RC_RADIO_FREQ_HZ outside 902.3-927.7 MHz (902-928 MHz ISM, BW500 edge)");

void log_write_mismatch(uint8_t reg, uint8_t wrote, uint8_t got) {
    rc::rc_log("RADIO: register read-back mismatch reg=0x%02x wrote=0x%02x read=0x%02x\n",
               static_cast<unsigned>(reg), static_cast<unsigned>(wrote),
               static_cast<unsigned>(got));
}

uint8_t readback_mask_for(uint8_t reg) {
    return (reg == sx1276::reg::kLna) ? sx1276::kLnaReadbackMask : 0xFFU;
}

uint8_t modem_lrm_bit(Sx1276Modem modem) {
    return (modem == Sx1276Modem::kLoRa) ? sx1276::kLoRaMode : sx1276::kFskMode;
}

void record_opmode_state(Sx1276Core* core, uint8_t opmode_val) {
    core->op_mode = static_cast<uint8_t>(opmode_val & sx1276::kModeMask);
    core->active_modem = ((opmode_val & sx1276::kLoRaMode) != 0U)
        ? Sx1276Modem::kLoRa
        : Sx1276Modem::kFsk;
}

}  // namespace

uint8_t sx1276_read_version(uint8_t cs) {
    return spi_bus_read_reg(cs, sx1276::reg::kVersion);
}

uint32_t sx1276_default_carrier_hz() {
    return kDefaultFreqHz;
}

void sx1276_core_init_gpio_and_reset(uint8_t cs, uint8_t rst, uint8_t irq) {
    gpio_init(cs);
    gpio_set_dir(cs, GPIO_OUT);
    gpio_put(cs, 1);

    gpio_init(rst);
    gpio_set_dir(rst, GPIO_OUT);

    gpio_init(irq);
    gpio_set_dir(irq, GPIO_IN);
    gpio_disable_pulls(irq);

    gpio_put(rst, 0);
    sleep_ms(kResetPulseLowMs);
    gpio_put(rst, 1);
    sleep_ms(kResetPulseHighMs);
}

Sx1276Status sx1276_core_detect(Sx1276Core* core, uint8_t cs, uint8_t rst, uint8_t irq) {
    if (core == nullptr) {
        return Sx1276Status::kErrInvalidArg;
    }
    core->cs_pin = cs;
    core->rst_pin = rst;
    core->irq_pin = irq;
    core->initialized = false;
    core->chip_present = false;
    core->reg_write_ok = true;
    core->op_mode = sx1276::mode::kSleep;
    core->active_modem = Sx1276Modem::kFsk;
    core->tx_power_allow_20 = sx1276::kSx1276Allow20DbmDefault;
    core->active_tx_power_dbm = 0;
    core->tx_in_flight = false;
    core->tx_start_us = 0ULL;
    core->tx_hard_deadline_us = 0ULL;
    core->image_cal_done = false;

    sx1276_core_init_gpio_and_reset(cs, rst, irq);

    if (spi_bus_read_reg(cs, sx1276::reg::kVersion) != sx1276::kVersionExpected) {
        return Sx1276Status::kErrNotInit;
    }
    core->chip_present = true;
    return Sx1276Status::kOk;
}

void sx1276_core_begin_writes(Sx1276Core* core) {
    if (core != nullptr) {
        core->reg_write_ok = true;
    }
}

bool sx1276_core_write_opmode(Sx1276Core* core, uint8_t val) {
    if (core == nullptr) {
        return false;
    }
    spi_bus_write_reg(core->cs_pin, sx1276::reg::kOpMode, val);
    const uint64_t t0 = time_us_64();
    uint8_t got = 0U;
    for (uint8_t i = 0U; i < kOpModePollMax; ++i) {
        got = spi_bus_read_reg(core->cs_pin, sx1276::reg::kOpMode);
        if ((got & kOpModeCompareMask) == (val & kOpModeCompareMask)) {
            record_opmode_state(core, val);
            return true;
        }
        if ((time_us_64() - t0) >= kOpModePollUs) {
            break;
        }
        busy_wait_us(kOpModePollStepUs);
    }
    log_write_mismatch(sx1276::reg::kOpMode, val, got);
    core->reg_write_ok = false;
    return false;
}

bool sx1276_core_enter_fsk_rx(Sx1276Core* core) {
    if (core == nullptr) {
        return false;
    }
    constexpr uint8_t want =
        static_cast<uint8_t>(sx1276::kFskMode | sx1276::mode::kRxContinuous);
    constexpr uint8_t fsrx =
        static_cast<uint8_t>(sx1276::kFskMode | sx1276::mode::kFsRx);
    spi_bus_write_reg(core->cs_pin, sx1276::reg::kOpMode, want);
    const uint64_t t0 = time_us_64();
    uint8_t got = 0U;
    for (uint8_t i = 0U; i < kOpModePollMax; ++i) {
        got = spi_bus_read_reg(core->cs_pin, sx1276::reg::kOpMode);
        const uint8_t masked = static_cast<uint8_t>(got & kOpModeCompareMask);
        if (masked == want) {
            record_opmode_state(core, want);
            return true;
        }
        const uint64_t elapsed_us = time_us_64() - t0;
        if ((masked == fsrx) && (elapsed_us >= kFskRxFsRxSettleUs)) {
            record_opmode_state(core, want);
            return true;
        }
        if (elapsed_us >= kOpModePollUs) {
            break;
        }
        busy_wait_us(kOpModePollStepUs);
    }
    if ((got & kOpModeCompareMask) == fsrx) {
        record_opmode_state(core, want);
        return true;
    }
    log_write_mismatch(sx1276::reg::kOpMode, want, got);
    core->reg_write_ok = false;
    return false;
}

bool sx1276_core_write_reg(Sx1276Core* core, uint8_t reg, uint8_t val) {
    if (core == nullptr) {
        return false;
    }
    if (reg == sx1276::reg::kOpMode) {
        return sx1276_core_write_opmode(core, val);
    }
    spi_bus_write_reg(core->cs_pin, reg, val);
    const uint8_t got = spi_bus_read_reg(core->cs_pin, reg);
    const uint8_t mask = readback_mask_for(reg);
    if ((got & mask) != (val & mask)) {
        log_write_mismatch(reg, val, got);
        core->reg_write_ok = false;
        return false;
    }
    return true;
}

Sx1276Status sx1276_core_switch_modem(Sx1276Core* core, Sx1276Modem target) {
    if (core == nullptr) {
        return Sx1276Status::kErrInvalidArg;
    }
    const uint8_t cur_reg = spi_bus_read_reg(core->cs_pin, sx1276::reg::kOpMode);
    const uint8_t cur_lrm = static_cast<uint8_t>(cur_reg & sx1276::kLoRaMode);
    const uint8_t dst_lrm = modem_lrm_bit(target);

    if (!sx1276_core_write_opmode(core, static_cast<uint8_t>(cur_lrm | sx1276::mode::kSleep))) {
        return Sx1276Status::kErrSpiVerify;
    }
    sleep_ms(kModeSettleMs);

    if (cur_lrm != dst_lrm) {
        if (!sx1276_core_write_opmode(core, static_cast<uint8_t>(dst_lrm | sx1276::mode::kSleep))) {
            return Sx1276Status::kErrSpiVerify;
        }
        sleep_ms(kModeSettleMs);
    }

    if (!sx1276_core_write_opmode(core, static_cast<uint8_t>(dst_lrm | sx1276::mode::kStandby))) {
        return Sx1276Status::kErrSpiVerify;
    }
    return Sx1276Status::kOk;
}

Sx1276Status sx1276_core_set_frequency(Sx1276Core* core, uint32_t freq_hz) {
    if ((core == nullptr) || (freq_hz == 0U)) {
        return Sx1276Status::kErrInvalidArg;
    }
    const uint32_t frf = sx1276::frf_from_hz(freq_hz);
    bool ok = sx1276_core_write_reg(core, sx1276::reg::kFrMsb,
                                    static_cast<uint8_t>((frf >> 16U) & 0xFFU));
    ok = sx1276_core_write_reg(core, sx1276::reg::kFrMid,
                               static_cast<uint8_t>((frf >> 8U) & 0xFFU)) && ok;
    ok = sx1276_core_write_reg(core, sx1276::reg::kFrLsb,
                               static_cast<uint8_t>(frf & 0xFFU)) && ok;
    if (!ok) {
        return Sx1276Status::kErrSpiVerify;
    }
    core->freq_hz = freq_hz;
    return Sx1276Status::kOk;
}

int8_t sx1276_core_program_tx_power(Sx1276Core* core, int8_t dbm) {
    if (core == nullptr) {
        return -1;
    }
    const sx1276::TxPowerPlan prog =
        sx1276::plan_tx_power(dbm, core->tx_power_allow_20);
    bool ok = sx1276_core_write_reg(core, sx1276::reg::kOcp, sx1276::kOcpRegFor20dBm);
    ok = sx1276_core_write_reg(core, sx1276::reg::kPaDac, prog.pa_dac) && ok;
    ok = sx1276_core_write_reg(core, sx1276::reg::kPaConfig, prog.pa_config) && ok;
    if (!ok) {
        return -1;
    }
    core->active_tx_power_dbm = prog.applied_dbm;
    if (prog.clamped) {
        rc::rc_log("RADIO: TX power clamp %d -> %d dBm\n",
                   static_cast<int>(prog.requested_dbm),
                   static_cast<int>(prog.applied_dbm));
    }
    return prog.applied_dbm;
}

int8_t sx1276_core_read_tx_power_dbm(const Sx1276Core* core) {
    if (core == nullptr) {
        return -1;
    }
    const uint8_t pa_cfg = spi_bus_read_reg(core->cs_pin, sx1276::reg::kPaConfig);
    const uint8_t pa_dac = spi_bus_read_reg(core->cs_pin, sx1276::reg::kPaDac);
    return sx1276::decode_tx_power_dbm(pa_cfg, pa_dac);
}

uint8_t sx1276_core_read_ocp_reg(const Sx1276Core* core) {
    return (core != nullptr) ? spi_bus_read_reg(core->cs_pin, sx1276::reg::kOcp) : 0U;
}

Sx1276Status sx1276_core_run_image_cal(Sx1276Core* core) {
    if (core == nullptr) {
        return Sx1276Status::kErrInvalidArg;
    }
    if ((core->active_modem != Sx1276Modem::kFsk) ||
        (core->op_mode != sx1276::mode::kStandby)) {
        return Sx1276Status::kErrBusy;
    }
    // RegImageCal bit 5 auto-clears when calibration completes, so write directly
    // rather than using immediate read-back compare.
    spi_bus_write_reg(core->cs_pin, sx1276::reg::kImageCal, sx1276::kImageCalStartCmd);
    const uint64_t t0 = time_us_64();
    for (uint8_t i = 0U; i < kImageCalPollMax; ++i) {
        const uint8_t reg_val = spi_bus_read_reg(core->cs_pin, sx1276::reg::kImageCal);
        if ((reg_val & sx1276::kImageCalRunningMask) == 0U) {
            core->image_cal_done = true;
            return Sx1276Status::kOk;
        }
        if ((time_us_64() - t0) >= kImageCalTimeoutUs) {
            break;
        }
        busy_wait_us(kImageCalPollStepUs);
    }
    return Sx1276Status::kErrTimeout;
}

Sx1276Status sx1276_core_tx_begin(Sx1276Core* core, uint64_t planned_turn_us,
                                  int8_t power_dbm, uint64_t* clamped_turn_us_out) {
    if (core == nullptr) {
        return Sx1276Status::kErrInvalidArg;
    }
    const uint64_t now = time_us_64();
    if (!core->tx_in_flight && (core->next_tx_allowed_us > 0ULL) &&
        (now < core->next_tx_allowed_us)) {
        ++core->duty_cycle_rejects;
        return Sx1276Status::kErrDutyCycleLimit;
    }

    uint64_t effective_us = sx1276::clamp_tx_duration_us(planned_turn_us, power_dbm);
    if (core->tx_in_flight) {
        const uint64_t ceil_us = sx1276::hard_ceiling_us(power_dbm);
        const uint64_t elapsed = (now >= core->tx_start_us) ? (now - core->tx_start_us) : 0ULL;
        const uint64_t rem = (ceil_us > elapsed) ? (ceil_us - elapsed) : sx1276::kMinTxTurnUs;
        if (effective_us > rem) {
            effective_us = rem;
        }
    } else {
        core->tx_start_us = now;
        core->tx_in_flight = true;
    }
    core->tx_hard_deadline_us = core->tx_start_us + effective_us;
    if (clamped_turn_us_out != nullptr) {
        *clamped_turn_us_out = effective_us;
    }

    if (!rc::rf_tx_kill_is_initialized() && !rc::rf_tx_kill_init(core->rst_pin)) {
        core->tx_in_flight = false;
        return Sx1276Status::kErrNotInit;
    }
    const uint32_t planned_ms = static_cast<uint32_t>((effective_us + 999ULL) / 1000ULL);
    if (!rc::rf_tx_kill_arm(planned_ms, power_dbm)) {
        core->tx_in_flight = false;
        return Sx1276Status::kErrBusy;
    }
    return Sx1276Status::kOk;
}

void sx1276_core_tx_end(Sx1276Core* core, bool disarm_kill) {
    if (core == nullptr) {
        return;
    }
    const uint64_t now = time_us_64();
    const uint64_t actual_us = (now > core->tx_start_us) ? (now - core->tx_start_us) : 1ULL;
    if (core->active_tx_power_dbm > sx1276::kHiPowerThresholdDbm) {
        const uint64_t allowed =
            now + sx1276::hi_power_cooldown_us(actual_us, core->active_tx_power_dbm);
        if (allowed > core->next_tx_allowed_us) {
            core->next_tx_allowed_us = allowed;
        }
    }
    core->tx_in_flight = false;
    if (disarm_kill) {
        rc::rf_tx_kill_disarm();
    }
    if (rc::rf_tx_kill_fired()) {
        ++core->tx_hard_timeout_faults;
    }
}

void sx1276_core_tx_abort(Sx1276Core* core) {
    if (core == nullptr) {
        return;
    }
    core->tx_in_flight = false;
    rc::rf_tx_kill_disarm();
}

bool sx1276_core_tx_hard_expired(const Sx1276Core* core) {
    if (core == nullptr) {
        return true;
    }
    if (rc::rf_tx_kill_fired()) {
        return true;
    }
    return core->tx_in_flight && (time_us_64() >= core->tx_hard_deadline_us);
}
