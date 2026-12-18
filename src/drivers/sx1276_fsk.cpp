// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Clean-Slate SX1276 Continuous-Mode (DataMode = 0) FSK/GFSK & OOK Driver.

#include "drivers/sx1276_fsk.h"

#include "drivers/spi_bus.h"
#include "hardware/gpio.h"

namespace {

constexpr uint8_t kPaRamp40Us = 0x09U;
constexpr uint8_t kOokPeakBitSyncOn = 0x28U;
constexpr uint8_t kRssiThreshMinus90dBm = 0xB4U;
constexpr int16_t kRssiCarrierLiveMinDbm = -90;
constexpr uint8_t kRssiInvalidZero = 0x00U;
constexpr uint8_t kRssiInvalidRaw = 0xFFU;
constexpr uint8_t kRxCfgPreambleAfcAgc = 0x1EU;
constexpr uint8_t kRxCfgFixedAgc = 0x09U;
// RegPreambleDetect (0x1F): On=1, Size=3 bytes (24 bits / 96 chips), Tol=15 chips
// (15.625%, matching Semtech's 10/64 default for pre-AFC pull-in at 2k fdev=2 kHz
// while requiring 24 alternating bits to reject off-mode LoRa chirps).
constexpr uint8_t kPreDetThreeBytesOn = 0xCFU;
constexpr uint8_t kPreDetDisabled = 0x2AU;
constexpr uint8_t kAfcAutoClearOn = 0x01U;
constexpr uint8_t kAfcClearStrobe = 0x02U;

uint32_t resolve_fsk_freq(const Sx1276FskConfig& cfg) {
    return (cfg.freq_hz != 0U) ? cfg.freq_hz : sx1276_default_carrier_hz();
}

bool program_fsk_rate_and_dev(Sx1276Core* core, const Sx1276FskConfig& cfg) {
    const uint32_t br = static_cast<uint32_t>(sx1276::kFxoscHz / cfg.bitrate_bps);
    const uint32_t fdev_reg = static_cast<uint32_t>(
        ((static_cast<uint64_t>(cfg.fdev_hz) << sx1276::kFreqRegShift) +
         (sx1276::kFxoscHz / 2ULL)) /
        sx1276::kFxoscHz);
    bool ok = sx1276_core_write_reg(core, sx1276::reg::kBitrateMsb,
                                    static_cast<uint8_t>((br >> 8U) & 0xFFU));
    ok = sx1276_core_write_reg(core, sx1276::reg::kBitrateLsb,
                               static_cast<uint8_t>(br & 0xFFU)) && ok;
    ok = sx1276_core_write_reg(core, sx1276::reg::kFdevMsb,
                               static_cast<uint8_t>((fdev_reg >> 8U) & 0x3FU)) && ok;
    ok = sx1276_core_write_reg(core, sx1276::reg::kFdevLsb,
                               static_cast<uint8_t>(fdev_reg & 0xFFU)) && ok;
    return ok;
}

bool program_fsk_rx_chain(Sx1276Core* core, const Sx1276FskConfig& cfg) {
    const uint8_t rx_cfg = cfg.preamble_detect_afc ? kRxCfgPreambleAfcAgc : kRxCfgFixedAgc;
    const uint8_t pre_det = cfg.preamble_detect_afc ? kPreDetThreeBytesOn : kPreDetDisabled;
    const uint8_t afc_fei = cfg.preamble_detect_afc ? kAfcAutoClearOn : 0x00U;

    bool ok = sx1276_core_write_reg(core, sx1276::reg::kRxBw, cfg.rxbw_reg);
    ok = sx1276_core_write_reg(core, sx1276::reg::kAfcBw, cfg.afcbw_reg) && ok;
    ok = sx1276_core_write_reg(core, sx1276::reg::kPacketConfig2, 0x00U) && ok;
    ok = sx1276_core_write_reg(core, sx1276::reg::kOokPeak, kOokPeakBitSyncOn) && ok;
    ok = sx1276_core_write_reg(core, sx1276::reg::kRssiThresh, kRssiThreshMinus90dBm) && ok;
    ok = sx1276_core_write_reg(core, sx1276::reg::kRxConfig, rx_cfg) && ok;
    ok = sx1276_core_write_reg(core, sx1276::reg::kAfcFei, afc_fei) && ok;
    ok = sx1276_core_write_reg(core, sx1276::reg::kPreambleDetect, pre_det) && ok;
    ok = sx1276_core_write_reg(core, sx1276::reg::kDioMapping1, 0x00U) && ok;
    return ok;
}

Sx1276Status program_fsk_all(Sx1276Fsk* dev, const Sx1276FskConfig& cfg) {
    bool ok = (sx1276_core_set_frequency(&dev->core, resolve_fsk_freq(cfg)) == Sx1276Status::kOk);
    if (sx1276_core_program_tx_power(&dev->core, cfg.power_dbm) < 0) {
        ok = false;
    }
    const uint8_t pa_ramp = static_cast<uint8_t>((cfg.bt_shaping << 5U) | kPaRamp40Us);
    ok = sx1276_core_write_reg(&dev->core, sx1276::reg::kPaRamp, pa_ramp) && ok;
    ok = program_fsk_rate_and_dev(&dev->core, cfg) && ok;
    ok = program_fsk_rx_chain(&dev->core, cfg) && ok;
    if (!ok || !dev->core.reg_write_ok) {
        return Sx1276Status::kErrSpiVerify;
    }
    dev->cfg = cfg;
    return Sx1276Status::kOk;
}

}  // namespace

Sx1276Status sx1276_fsk_validate_config(const Sx1276FskConfig& cfg) {
    if ((cfg.bt_shaping > 3U) || (cfg.bitrate_bps == 0U)) {
        return Sx1276Status::kErrInvalidArg;
    }
    if (!sx1276::fsk_table7_valid(cfg.bitrate_bps, cfg.fdev_hz)) {
        return Sx1276Status::kErrTable7Bounds;
    }
    if (cfg.power_dbm > sx1276::kPart15FskMaxPowerDbm) {
        return Sx1276Status::kErrRegulatoryLocked;
    }
    return Sx1276Status::kOk;
}

Sx1276Status sx1276_fsk_init(Sx1276Fsk* dev, uint8_t cs, uint8_t rst, uint8_t irq,
                             const Sx1276FskConfig& cfg) {
    if (dev == nullptr) {
        return Sx1276Status::kErrInvalidArg;
    }
    const Sx1276Status valid = sx1276_fsk_validate_config(cfg);
    if (valid != Sx1276Status::kOk) {
        return valid;
    }
    dev->carrier_only_active = false;
    dev->tx_streaming = false;
    dev->rx_streaming = false;
    dev->rx_carrier_active = false;
    dev->last_rssi_dbm = 0;
    dev->last_fei_raw = 0;
    dev->last_fei_hz = 0;

    const Sx1276Status det = sx1276_core_detect(&dev->core, cs, rst, irq);
    if (det != Sx1276Status::kOk) {
        return det;
    }
    sx1276_core_begin_writes(&dev->core);
    const Sx1276Status sw = sx1276_core_switch_modem(&dev->core, Sx1276Modem::kFsk);
    if (sw != Sx1276Status::kOk) {
        return sw;
    }
    if (sx1276_core_set_frequency(&dev->core, resolve_fsk_freq(cfg)) != Sx1276Status::kOk) {
        return Sx1276Status::kErrSpiVerify;
    }
    const Sx1276Status cal = sx1276_core_run_image_cal(&dev->core);
    if (cal != Sx1276Status::kOk) {
        return cal;
    }
    const Sx1276Status prog = program_fsk_all(dev, cfg);
    if (prog != Sx1276Status::kOk) {
        return prog;
    }
    if (!rc::sx1276_pio_init(rc::sx1276_pio_default_pins())) {
        return Sx1276Status::kErrNotInit;
    }
    dev->core.initialized = true;
    return Sx1276Status::kOk;
}

Sx1276Status sx1276_fsk_apply_config(Sx1276Fsk* dev, const Sx1276FskConfig& cfg) {
    if (dev == nullptr) {
        return Sx1276Status::kErrInvalidArg;
    }
    if (!dev->core.initialized) {
        return Sx1276Status::kErrNotInit;
    }
    const Sx1276Status valid = sx1276_fsk_validate_config(cfg);
    if (valid != Sx1276Status::kOk) {
        return valid;
    }
    if (dev->tx_streaming || dev->carrier_only_active) {
        return Sx1276Status::kErrBusy;
    }
    const bool was_rx = dev->rx_streaming;
    if (was_rx) {
        const Sx1276Status stop_st = sx1276_fsk_stop_rx(dev);
        if (stop_st != Sx1276Status::kOk) {
            return stop_st;
        }
    }
    sx1276_core_begin_writes(&dev->core);
    const Sx1276Status prog = program_fsk_all(dev, cfg);
    if (prog != Sx1276Status::kOk) {
        return prog;
    }
    return was_rx ? sx1276_fsk_start_rx(dev) : Sx1276Status::kOk;
}

Sx1276Status sx1276_fsk_start_carrier_only(Sx1276Fsk* dev, uint64_t planned_turn_us) {
    if (dev == nullptr) {
        return Sx1276Status::kErrInvalidArg;
    }
    if (!dev->core.initialized) {
        return Sx1276Status::kErrNotInit;
    }
    if (dev->tx_streaming) {
        return Sx1276Status::kErrBusy;
    }
    if (dev->cfg.power_dbm > sx1276::kPart15FskMaxPowerDbm) {
        return Sx1276Status::kErrRegulatoryLocked;
    }
    if (dev->rx_streaming) {
        (void)sx1276_fsk_stop_rx(dev);
    }
    const Sx1276Status safety =
        sx1276_core_tx_begin(&dev->core, planned_turn_us, dev->cfg.power_dbm, nullptr);
    if (safety != Sx1276Status::kOk) {
        return safety;
    }
    const rc::Sx1276PioPins pins = rc::sx1276_pio_default_pins();
    gpio_init(pins.data_pin);
    gpio_set_dir(pins.data_pin, GPIO_OUT);
    gpio_put(pins.data_pin, 1);

    const uint8_t op =
        static_cast<uint8_t>(sx1276::kFskMode | sx1276::kOokModulation | sx1276::mode::kTx);
    sx1276_core_begin_writes(&dev->core);
    if (!sx1276_core_write_opmode(&dev->core, op)) {
        sx1276_core_tx_abort(&dev->core);
        return Sx1276Status::kErrSpiVerify;
    }
    dev->carrier_only_active = true;
    return Sx1276Status::kOk;
}

Sx1276Status sx1276_fsk_start_tx_stream(Sx1276Fsk* dev, const uint32_t* words,
                                        uint32_t word_count, uint64_t planned_turn_us) {
    if (dev == nullptr) {
        return Sx1276Status::kErrInvalidArg;
    }
    if (!dev->core.initialized) {
        return Sx1276Status::kErrNotInit;
    }
    const Sx1276Status valid = sx1276_fsk_validate_config(dev->cfg);
    if (valid != Sx1276Status::kOk) {
        return valid;
    }
    if ((words == nullptr) || (word_count == 0U) ||
        (word_count > rc::kSx1276MaxTxTurnWords)) {
        return Sx1276Status::kErrInvalidArg;
    }
    if (dev->rx_streaming) {
        (void)sx1276_fsk_stop_rx(dev);
    }

    uint64_t clamped_us = 0ULL;
    const Sx1276Status safety =
        sx1276_core_tx_begin(&dev->core, planned_turn_us, dev->cfg.power_dbm, &clamped_us);
    if (safety != Sx1276Status::kOk) {
        return safety;
    }
    const uint32_t planned_ms = static_cast<uint32_t>((clamped_us + 999ULL) / 1000ULL);
    if (!rc::sx1276_pio_tx_start(words, word_count, planned_ms, dev->cfg.power_dbm,
                                 dev->cfg.bitrate_bps)) {
        sx1276_core_tx_abort(&dev->core);
        return Sx1276Status::kErrBusy;
    }
    sx1276_core_begin_writes(&dev->core);
    const uint8_t op = static_cast<uint8_t>(sx1276::kFskMode | sx1276::mode::kTx);
    if (!sx1276_core_write_opmode(&dev->core, op)) {
        rc::sx1276_pio_tx_stop(true);
        sx1276_core_tx_abort(&dev->core);
        return Sx1276Status::kErrSpiVerify;
    }
    dev->carrier_only_active = false;
    dev->tx_streaming = true;
    return Sx1276Status::kOk;
}

Sx1276Status sx1276_fsk_feed_tx_words(Sx1276Fsk* dev, const uint32_t* words,
                                      uint32_t word_count) {
    if ((dev == nullptr) || !dev->core.initialized) {
        return Sx1276Status::kErrNotInit;
    }
    if (!dev->tx_streaming) {
        return Sx1276Status::kErrBusy;
    }
    return rc::sx1276_pio_tx_feed_slice(words, word_count)
        ? Sx1276Status::kOk
        : Sx1276Status::kErrBusy;
}

Sx1276Status sx1276_fsk_stop_tx(Sx1276Fsk* dev, bool disarm_kill) {
    if (dev == nullptr) {
        return Sx1276Status::kErrInvalidArg;
    }
    if (!dev->core.initialized) {
        return Sx1276Status::kErrNotInit;
    }
    sx1276_core_begin_writes(&dev->core);
    const bool op_ok = sx1276_core_write_opmode(
        &dev->core, static_cast<uint8_t>(sx1276::kFskMode | sx1276::mode::kStandby));
    rc::sx1276_pio_tx_stop(disarm_kill);
    sx1276_core_tx_end(&dev->core, disarm_kill);
    dev->carrier_only_active = false;
    dev->tx_streaming = false;
    return op_ok ? Sx1276Status::kOk : Sx1276Status::kErrSpiVerify;
}

Sx1276Status sx1276_fsk_start_rx(Sx1276Fsk* dev) {
    if (dev == nullptr) {
        return Sx1276Status::kErrInvalidArg;
    }
    if (!dev->core.initialized) {
        return Sx1276Status::kErrNotInit;
    }
    if (dev->tx_streaming || dev->carrier_only_active) {
        return Sx1276Status::kErrBusy;
    }
    dev->rx_carrier_active = false;
    if (!rc::sx1276_pio_rx_start(dev->cfg.bitrate_bps)) {
        return Sx1276Status::kErrBusy;
    }
    sx1276_core_begin_writes(&dev->core);
    if (!sx1276_core_enter_fsk_rx(&dev->core)) {
        rc::sx1276_pio_rx_stop();
        return Sx1276Status::kErrSpiVerify;
    }
    spi_bus_write_reg(
        dev->core.cs_pin, sx1276::reg::kIrqFlags1,
        static_cast<uint8_t>(sx1276::fsk_irq1::kPreambleDetect |
                             sx1276::fsk_irq1::kRssi));
    if (dev->cfg.preamble_detect_afc) {
        // Strobe AfcClear (bit 1, self-clearing) alongside AfcAutoClearOn so a
        // stale wideband AFC offset from a higher rate cannot park a narrow
        // receiver (e.g. 2k RxBw=10.4 kHz) off-channel on RX entry.
        spi_bus_write_reg(
            dev->core.cs_pin, sx1276::reg::kAfcFei,
            static_cast<uint8_t>(kAfcAutoClearOn | kAfcClearStrobe));
    }
    dev->rx_streaming = true;
    return Sx1276Status::kOk;
}

Sx1276Status sx1276_fsk_stop_rx(Sx1276Fsk* dev) {
    if (dev == nullptr) {
        return Sx1276Status::kErrInvalidArg;
    }
    if (!dev->core.initialized) {
        return Sx1276Status::kErrNotInit;
    }
    sx1276_core_begin_writes(&dev->core);
    const bool op_ok = sx1276_core_write_opmode(
        &dev->core, static_cast<uint8_t>(sx1276::kFskMode | sx1276::mode::kStandby));
    rc::sx1276_pio_rx_stop();
    dev->rx_streaming = false;
    dev->rx_carrier_active = false;
    return op_ok ? Sx1276Status::kOk : Sx1276Status::kErrSpiVerify;
}

rc::Sx1276RxDrainResult sx1276_fsk_drain_rx(Sx1276Fsk* dev, uint8_t* bytes_out,
                                            uint32_t max_bytes) {
    if ((dev == nullptr) || !dev->core.initialized || !dev->rx_streaming) {
        return rc::Sx1276RxDrainResult{0U, false};
    }
    return rc::sx1276_pio_rx_drain(bytes_out, max_bytes);
}

rc::radio_top::ModemSample sx1276_fsk_read_modem_sample(Sx1276Fsk* dev, bool stream_locked) {
    rc::radio_top::ModemSample s{};
    if ((dev == nullptr) || !dev->core.initialized) {
        return s;
    }
    const uint8_t irq1 = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kIrqFlags1);
    const uint8_t raw_rssi = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kRssiValue);
    const uint8_t fei_msb = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kFskFeiMsb);
    const uint8_t fei_lsb = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kFskFeiLsb);

    const bool rssi_valid = (raw_rssi != kRssiInvalidZero) && (raw_rssi != kRssiInvalidRaw);
    dev->last_rssi_dbm = rssi_valid
        ? -static_cast<int16_t>(raw_rssi / 2U)
        : static_cast<int16_t>(-127);
    dev->last_fei_raw = static_cast<int16_t>((static_cast<uint16_t>(fei_msb) << 8U) | fei_lsb);
    dev->last_fei_hz = sx1276::fsk_fei_error_hz(dev->last_fei_raw);

    const uint8_t rx_flags = static_cast<uint8_t>(
        irq1 & (sx1276::fsk_irq1::kPreambleDetect | sx1276::fsk_irq1::kRssi));
    if (rx_flags != 0U) {
        // RegIrqFlags1 bits Rssi (0x08) and PreambleDetect (0x02) are sticky latches
        // (DS Rev. 4 p.103): write 1 to clear so silent ticks drop carrier_seen cleanly.
        spi_bus_write_reg(dev->core.cs_pin, sx1276::reg::kIrqFlags1, rx_flags);
    }
    const bool has_preamble = (rx_flags & sx1276::fsk_irq1::kPreambleDetect) != 0U;
    const bool has_rssi_irq = (rx_flags & sx1276::fsk_irq1::kRssi) != 0U;
    const bool live_rssi = rssi_valid && (dev->last_rssi_dbm >= kRssiCarrierLiveMinDbm);
    const bool preamble_qualified = has_preamble && (has_rssi_irq || live_rssi);
    if (preamble_qualified) {
        dev->rx_carrier_active = live_rssi;
        s.carrier_seen = true;
    } else if (dev->rx_carrier_active && live_rssi) {
        s.carrier_seen = true;
    } else {
        dev->rx_carrier_active = false;
        s.carrier_seen = false;
    }
    s.lock_seen = stream_locked;
    return s;
}
