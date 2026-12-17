// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Clean-Slate SX1276 LoRa Packet Modem Driver implementation.

#include "drivers/sx1276_lora.h"

#include "drivers/spi_bus.h"
#include "hardware/gpio.h"
#include "pico/time.h"
#include "rocketchip/board.h"
#include "rocketchip/rc_log.h"

namespace {

constexpr uint8_t kModemCfg1Default = 0x72U;
constexpr uint8_t kModemCfg2Default = 0x74U;
constexpr uint8_t kLnaDefault = 0x23U;
constexpr uint8_t kModemCfg3Default = 0x04U;
constexpr int8_t kDefaultTxPowerDbm = 15;
constexpr uint8_t kSyncWordDefault = 0x12U;
constexpr int16_t kRssiOffsetHf = -157;
constexpr uint8_t kBwLowerNibbleMask = 0x0FU;
constexpr int8_t kSnrDivisor = 4;

void write_irq_flags(uint8_t cs, uint8_t mask) {
    spi_bus_write_reg(cs, sx1276::reg::kIrqFlags, mask);
}

uint16_t read_counter(uint8_t cs, uint8_t msb_reg, uint8_t lsb_reg) {
    uint8_t hi = spi_bus_read_reg(cs, msb_reg);
    uint8_t lo = spi_bus_read_reg(cs, lsb_reg);
    const uint8_t hi2 = spi_bus_read_reg(cs, msb_reg);
    if (hi2 != hi) {
        hi = hi2;
        lo = spi_bus_read_reg(cs, lsb_reg);
    }
    return static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8U) | lo);
}

void fold_rx_counts(Sx1276LoRa* dev) {
    if (!dev->core.initialized || (dev->core.op_mode != sx1276::mode::kRxContinuous)) {
        return;
    }
    const uint16_t hdr = read_counter(dev->core.cs_pin, sx1276::reg::kRxHeaderCntMsb,
                                      sx1276::reg::kRxHeaderCntLsb);
    const uint16_t pkt = read_counter(dev->core.cs_pin, sx1276::reg::kRxPacketCntMsb,
                                      sx1276::reg::kRxPacketCntLsb);
    dev->rx_hdr_pending = rc::radio_top::sat_add(
        dev->rx_hdr_pending, static_cast<uint16_t>(hdr - dev->rx_hdr_base));
    dev->rx_pkt_pending = rc::radio_top::sat_add(
        dev->rx_pkt_pending, static_cast<uint16_t>(pkt - dev->rx_pkt_base));
    dev->rx_hdr_base = hdr;
    dev->rx_pkt_base = pkt;
}

void rebase_rx_counts(Sx1276LoRa* dev) {
    if (dev->core.op_mode == sx1276::mode::kSleep) {
        dev->rx_hdr_base = 0U;
        dev->rx_pkt_base = 0U;
        return;
    }
    if (!dev->core.initialized || (dev->core.op_mode != sx1276::mode::kRxContinuous)) {
        return;
    }
    dev->rx_hdr_base = read_counter(dev->core.cs_pin, sx1276::reg::kRxHeaderCntMsb,
                                    sx1276::reg::kRxHeaderCntLsb);
    dev->rx_pkt_base = read_counter(dev->core.cs_pin, sx1276::reg::kRxPacketCntMsb,
                                    sx1276::reg::kRxPacketCntLsb);
}

bool set_lora_mode(Sx1276LoRa* dev, uint8_t mode) {
    fold_rx_counts(dev);
    if (!sx1276_core_write_opmode(&dev->core, static_cast<uint8_t>(sx1276::kLoRaMode | mode))) {
        return false;
    }
    rebase_rx_counts(dev);
    return true;
}

bool apply_ldro(Sx1276LoRa* dev) {
    const uint8_t cfg1 = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kModemConfig1);
    const uint8_t cfg2 = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kModemConfig2);
    const uint8_t sf = static_cast<uint8_t>(cfg2 >> 4U);
    const uint16_t bw_khz = sx1276::bw_reg_to_khz(static_cast<uint8_t>(cfg1 >> 4U));
    uint8_t cfg3 = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kModemConfig3);
    cfg3 = sx1276::ldro_required(sf, bw_khz)
        ? static_cast<uint8_t>(cfg3 | 0x08U)
        : static_cast<uint8_t>(cfg3 & static_cast<uint8_t>(~0x08U));
    cfg3 = static_cast<uint8_t>(cfg3 | 0x04U);
    return sx1276_core_write_reg(&dev->core, sx1276::reg::kModemConfig3, cfg3);
}

bool finish_tx(Sx1276LoRa* dev) {
    write_irq_flags(dev->core.cs_pin, sx1276::lora_irq::kAll);
    const bool dio_ok = sx1276_core_write_reg(&dev->core, sx1276::reg::kDioMapping1, 0x00U);
    const bool mode_ok = set_lora_mode(dev, sx1276::mode::kStandby);
    sx1276_core_tx_end(&dev->core, true);
    return dio_ok && mode_ok;
}

void clamp_modem_fields(uint8_t& bw, uint8_t& sf, uint8_t& cr) {
    if (bw < sx1276::kLoRaBw125) { bw = sx1276::kLoRaBw125; }
    if (bw > sx1276::kLoRaBw500) { bw = sx1276::kLoRaBw500; }
    if (sf < 6U) { sf = 6U; }
    if (sf > 12U) { sf = 12U; }
    if (cr < 5U) { cr = 5U; }
    if (cr > 8U) { cr = 8U; }
}

uint32_t device_freq_hz(const Sx1276LoRa* dev) {
    return (dev->core.freq_hz != 0U) ? dev->core.freq_hz : sx1276_default_carrier_hz();
}

void assign_modem_set_at(const Sx1276LoRa* dev, Sx1276LoRaModemSet* set, uint8_t bw,
                         uint8_t sf, uint8_t cr, int8_t power_dbm) {
    set->bw = bw;
    set->sf = sf;
    set->cr = cr;
    set->power_dbm = power_dbm;
    set->held = true;
    const uint32_t f_hz = device_freq_hz(dev);
    const bool bw500_hf = (bw == sx1276::kLoRaBw500) &&
                          (f_hz >= 862000000U) && (f_hz <= 1020000000U);
    set->errata_0x36 = bw500_hf ? 0x02U : 0x03U;
    set->errata_0x3A = bw500_hf ? 0x64U : 0U;
}

bool modem_sets_equal(const Sx1276LoRaModemSet& a, const Sx1276LoRaModemSet& b) {
    return a.held && b.held && (a.bw == b.bw) && (a.sf == b.sf) &&
           (a.cr == b.cr) && (a.power_dbm == b.power_dbm) &&
           (a.errata_0x36 == b.errata_0x36) && (a.errata_0x3A == b.errata_0x3A);
}

void apply_lora_errata(Sx1276LoRa* dev, uint8_t bw, const Sx1276LoRaModemSet& set) {
    (void)sx1276_core_write_reg(&dev->core, sx1276::reg::kErrataDetectOptimize,
                                set.errata_0x36);
    if (set.errata_0x36 == 0x02U) {
        (void)sx1276_core_write_reg(&dev->core, sx1276::reg::kErrataIfFreq2, set.errata_0x3A);
    }
    const uint8_t detect_opt =
        spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kDetectOptimize);
    if (bw == sx1276::kLoRaBw500) {
        (void)sx1276_core_write_reg(
            &dev->core, sx1276::reg::kDetectOptimize,
            static_cast<uint8_t>(detect_opt | sx1276::kDetectOptimizeAutoIfBit));
        return;
    }
    (void)sx1276_core_write_reg(
        &dev->core, sx1276::reg::kDetectOptimize,
        static_cast<uint8_t>(detect_opt &
                             static_cast<uint8_t>(~sx1276::kDetectOptimizeAutoIfBit)));
    (void)sx1276_core_write_reg(&dev->core, sx1276::reg::kErrataIfFreq1, 0x40U);
    (void)sx1276_core_write_reg(&dev->core, sx1276::reg::kErrataIfFreq2Spur, 0x00U);
}

bool start_rx_core(Sx1276LoRa* dev) {
    write_irq_flags(dev->core.cs_pin, sx1276::lora_irq::kAll);
    const uint8_t rx_base = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kFifoRxBase);
    if (!sx1276_core_write_reg(&dev->core, sx1276::reg::kFifoAddrPtr, rx_base)) {
        return false;
    }
    if (!set_lora_mode(dev, sx1276::mode::kRxContinuous)) {
        return false;
    }
    return dev->core.reg_write_ok;
}

bool write_held_set(Sx1276LoRa* dev, const Sx1276LoRaModemSet& set, bool resume_rx) {
    if (!set.held || modem_sets_equal(set, dev->chip_set)) {
        return true;
    }
    uint8_t bw = set.bw;
    uint8_t sf = set.sf;
    uint8_t cr = set.cr;
    clamp_modem_fields(bw, sf, cr);

    const bool was_rx = dev->core.initialized &&
                        (dev->core.op_mode == sx1276::mode::kRxContinuous);
    if (was_rx && !set_lora_mode(dev, sx1276::mode::kStandby)) {
        return false;
    }
    if (dev->core.initialized) {
        uint8_t cfg1 = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kModemConfig1);
        const uint8_t cr_bits = static_cast<uint8_t>(cr - 4U);
        cfg1 = static_cast<uint8_t>((cfg1 & 0x01U) | (bw << 4U) | (cr_bits << 1U));
        uint8_t cfg2 = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kModemConfig2);
        cfg2 = static_cast<uint8_t>((cfg2 & 0x0FU) | (sf << 4U));
        (void)sx1276_core_write_reg(&dev->core, sx1276::reg::kModemConfig1, cfg1);
        (void)sx1276_core_write_reg(&dev->core, sx1276::reg::kModemConfig2, cfg2);
        (void)apply_ldro(dev);
        apply_lora_errata(dev, bw, set);
    }
    const int8_t applied = sx1276_core_program_tx_power(&dev->core, set.power_dbm);
    if (resume_rx && was_rx && !start_rx_core(dev)) {
        return false;
    }
    if (!dev->core.reg_write_ok || (applied < 0)) {
        return false;
    }
    assign_modem_set_at(dev, &dev->chip_set, bw, sf, cr, applied);
    return true;
}

bool configure_lora_defaults(Sx1276LoRa* dev) {
    bool ok = (sx1276_core_set_frequency(&dev->core, sx1276_default_carrier_hz()) ==
               Sx1276Status::kOk);
    ok = sx1276_core_write_reg(&dev->core, sx1276::reg::kFifoTxBase, 0x80U) && ok;
    ok = sx1276_core_write_reg(&dev->core, sx1276::reg::kFifoRxBase, 0x00U) && ok;
    ok = sx1276_core_write_reg(&dev->core, sx1276::reg::kModemConfig1, kModemCfg1Default) && ok;
    ok = sx1276_core_write_reg(&dev->core, sx1276::reg::kModemConfig2, kModemCfg2Default) && ok;
    ok = sx1276_core_write_reg(&dev->core, sx1276::reg::kLna, kLnaDefault) && ok;
    ok = sx1276_core_write_reg(&dev->core, sx1276::reg::kModemConfig3, kModemCfg3Default) && ok;
    ok = apply_ldro(dev) && ok;
    ok = sx1276_core_write_reg(&dev->core, sx1276::reg::kPreambleMsb, 0x00U) && ok;
    ok = sx1276_core_write_reg(&dev->core, sx1276::reg::kPreambleLsb, 0x08U) && ok;
    if (sx1276_core_program_tx_power(&dev->core, kDefaultTxPowerDbm) < 0) {
        ok = false;
    }
    ok = sx1276_core_write_reg(&dev->core, sx1276::reg::kSyncWord, kSyncWordDefault) && ok;
    ok = sx1276_core_write_reg(&dev->core, sx1276::reg::kDioMapping1, 0x00U) && ok;
    if (ok) {
        assign_modem_set_at(dev, &dev->rx_set, sx1276::kLoRaBw125, 7U, 5U, kDefaultTxPowerDbm);
        dev->tx_set = dev->rx_set;
        dev->chip_set = dev->rx_set;
    }
    return ok;
}

void read_rx_fei(Sx1276LoRa* dev) {
    const uint8_t msb = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kFeiMsb);
    const uint8_t mid = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kFeiMid);
    const uint8_t lsb = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kFeiLsb);
    dev->last_fei_raw = sx1276::fei_raw_to_signed20(msb, mid, lsb);
    dev->last_fei_valid = true;
}

}  // namespace

bool sx1276_lora_init(Sx1276LoRa* dev, uint8_t cs, uint8_t rst, uint8_t irq) {
    if (dev == nullptr) {
        return false;
    }
    fold_rx_counts(dev);
    dev->rx_hdr_base = 0U;
    dev->rx_pkt_base = 0U;
    dev->last_rssi = 0;
    dev->last_snr = 0;
    dev->last_fei_raw = 0;
    dev->last_fei_valid = false;
    dev->last_crc_err = false;
    dev->crc_err_rssi = 0;
    dev->crc_err_snr = 0;
#if defined(ROCKETCHIP_DEV_MODE)
    dev->force_tx_timeout = false;
#endif

    if (sx1276_core_detect(&dev->core, cs, rst, irq) != Sx1276Status::kOk) {
        return false;
    }
    sx1276_core_begin_writes(&dev->core);
    if (sx1276_core_switch_modem(&dev->core, Sx1276Modem::kLoRa) != Sx1276Status::kOk) {
        rc::rc_log("RADIO: config read-back failed\n");
        return false;
    }
    if (!configure_lora_defaults(dev) ||
        !set_lora_mode(dev, sx1276::mode::kStandby) ||
        !dev->core.reg_write_ok) {
        rc::rc_log("RADIO: config read-back failed\n");
        return false;
    }
    dev->core.initialized = true;
    return true;
}

void sx1276_lora_read_audit(Sx1276LoRa* dev, Sx1276Audit* audit) {
    if ((dev == nullptr) || (audit == nullptr)) {
        return;
    }
    const uint8_t cs = dev->core.cs_pin;
    audit->invert_iq = spi_bus_read_reg(cs, sx1276::reg::kInvertIQ);
    audit->modem_config2 = spi_bus_read_reg(cs, sx1276::reg::kModemConfig2);
    audit->lna = spi_bus_read_reg(cs, sx1276::reg::kLna);
    audit->modem_config3 = spi_bus_read_reg(cs, sx1276::reg::kModemConfig3);
}

Sx1276Status sx1276_lora_send_start_status(Sx1276LoRa* dev, const uint8_t* data, uint8_t len) {
    if (dev == nullptr) {
        return Sx1276Status::kErrInvalidArg;
    }
    if (!dev->core.initialized) {
        return Sx1276Status::kErrNotInit;
    }
    if ((data == nullptr) || (len == 0U) || (len > sx1276::kLoRaMaxPayload)) {
        return Sx1276Status::kErrInvalidArg;
    }

    const int8_t eff_power = dev->tx_set.held
        ? sx1276::plan_tx_power(dev->tx_set.power_dbm, dev->core.tx_power_allow_20).applied_dbm
        : dev->core.active_tx_power_dbm;
    const uint64_t planned_us = (dev->tx_timeout_us != 0U)
        ? static_cast<uint64_t>(dev->tx_timeout_us)
        : static_cast<uint64_t>(sx1276::kDefaultLoRaTxTimeoutUs);
    const Sx1276Status safety = sx1276_core_tx_begin(&dev->core, planned_us, eff_power, nullptr);
    if (safety != Sx1276Status::kOk) {
        return safety;
    }

    sx1276_core_begin_writes(&dev->core);
    bool ok = set_lora_mode(dev, sx1276::mode::kStandby);
    ok = ok && write_held_set(dev, dev->tx_set, false);
    const uint8_t tx_base = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kFifoTxBase);
    ok = ok && sx1276_core_write_reg(&dev->core, sx1276::reg::kFifoAddrPtr, tx_base);
    if (ok) {
        spi_bus_write_burst(dev->core.cs_pin, sx1276::reg::kFifo, data, len);
    }
    ok = ok && sx1276_core_write_reg(&dev->core, sx1276::reg::kPayloadLength, len);
    if (ok) {
        write_irq_flags(dev->core.cs_pin, sx1276::lora_irq::kAll);
    }
    ok = ok && sx1276_core_write_reg(&dev->core, sx1276::reg::kDioMapping1, 0x40U);
    ok = ok && set_lora_mode(dev, sx1276::mode::kTx);
    if (!ok || !dev->core.reg_write_ok) {
        sx1276_core_tx_abort(&dev->core);
        return Sx1276Status::kErrSpiVerify;
    }
    return Sx1276Status::kOk;
}

bool sx1276_lora_send_start(Sx1276LoRa* dev, const uint8_t* data, uint8_t len) {
    return sx1276_lora_send_start_status(dev, data, len) == Sx1276Status::kOk;
}

Sx1276TxPollResult sx1276_lora_send_poll(Sx1276LoRa* dev) {
    if ((dev == nullptr) || !dev->core.initialized) {
        return Sx1276TxPollResult::kTimeout;
    }
#if defined(ROCKETCHIP_DEV_MODE)
    const bool forced = dev->force_tx_timeout;
    dev->force_tx_timeout = false;
#else
    constexpr bool forced = false;
#endif
    const uint8_t irq_flags = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kIrqFlags);
    if (!forced && ((irq_flags & sx1276::lora_irq::kTxDone) != 0U)) {
        (void)finish_tx(dev);
        return Sx1276TxPollResult::kDone;
    }
    const uint32_t threshold = (dev->tx_timeout_us != 0U)
        ? dev->tx_timeout_us
        : sx1276::kDefaultLoRaTxTimeoutUs;
    const bool sw_timeout = (time_us_64() - dev->core.tx_start_us) > threshold;
    if (forced || sw_timeout || sx1276_core_tx_hard_expired(&dev->core)) {
        (void)finish_tx(dev);
        return Sx1276TxPollResult::kTimeout;
    }
    return Sx1276TxPollResult::kBusy;
}

uint8_t sx1276_lora_recv(Sx1276LoRa* dev, uint8_t* buf, uint8_t max_len) {
    if ((dev == nullptr) || !dev->core.initialized || (buf == nullptr)) {
        return 0U;
    }
    const uint8_t irq_flags = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kIrqFlags);
    write_irq_flags(dev->core.cs_pin, sx1276::lora_irq::kAll);

    dev->last_crc_err = (irq_flags & sx1276::lora_irq::kPayloadCrcErr) != 0U;
    if (dev->last_crc_err) {
        const uint8_t bad_rssi = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kPktRssiValue);
        const int8_t bad_snr =
            static_cast<int8_t>(spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kPktSnrValue));
        dev->crc_err_rssi = static_cast<int16_t>(kRssiOffsetHf + bad_rssi);
        dev->crc_err_snr = static_cast<int8_t>(bad_snr / kSnrDivisor);
        return 0U;
    }

    uint8_t nb_bytes = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kRxNbBytes);
    if (nb_bytes > max_len) {
        nb_bytes = max_len;
    }
    const uint8_t rx_addr = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kFifoRxCurrent);
    (void)sx1276_core_write_reg(&dev->core, sx1276::reg::kFifoAddrPtr, rx_addr);
    spi_bus_read_burst(dev->core.cs_pin, sx1276::reg::kFifo, buf, nb_bytes);

    const uint8_t raw_rssi = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kPktRssiValue);
    dev->last_rssi = static_cast<int16_t>(kRssiOffsetHf + raw_rssi);
    const int8_t raw_snr =
        static_cast<int8_t>(spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kPktSnrValue));
    dev->last_snr = static_cast<int8_t>(raw_snr / kSnrDivisor);
    read_rx_fei(dev);
    return nb_bytes;
}

bool sx1276_lora_available(Sx1276LoRa* dev) {
    if ((dev == nullptr) || !dev->core.initialized) {
        return false;
    }
    if (board::kRadioTrustDio0) {
        return gpio_get(dev->core.irq_pin);
    }
    const uint8_t irq_flags = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kIrqFlags);
    return (irq_flags & sx1276::lora_irq::kRxDone) != 0U;
}

bool sx1276_lora_poll_irq(Sx1276LoRa* dev) {
    return (dev != nullptr) && gpio_get(dev->core.irq_pin);
}

bool sx1276_lora_set_frequency(Sx1276LoRa* dev, uint32_t freq_hz) {
    if (dev == nullptr) {
        return false;
    }
    sx1276_core_begin_writes(&dev->core);
    return sx1276_core_set_frequency(&dev->core, freq_hz) == Sx1276Status::kOk;
}

int8_t sx1276_lora_set_tx_power(Sx1276LoRa* dev, int8_t dbm) {
    if (dev == nullptr) {
        return -1;
    }
    sx1276_core_begin_writes(&dev->core);
    return sx1276_core_program_tx_power(&dev->core, dbm);
}

void sx1276_lora_set_tx_high_power(Sx1276LoRa* dev, bool enable) {
    if (dev != nullptr) {
        dev->core.tx_power_allow_20 = enable;
    }
}

bool sx1276_lora_set_bandwidth(Sx1276LoRa* dev, uint8_t bw) {
    if ((dev == nullptr) || !dev->core.initialized) {
        return false;
    }
    sx1276_core_begin_writes(&dev->core);
    uint8_t sf = 7U;
    uint8_t cr = 5U;
    clamp_modem_fields(bw, sf, cr);
    uint8_t cfg1 = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kModemConfig1);
    cfg1 = static_cast<uint8_t>((cfg1 & kBwLowerNibbleMask) | (bw << 4U));
    const bool ok = sx1276_core_write_reg(&dev->core, sx1276::reg::kModemConfig1, cfg1);
    return apply_ldro(dev) && ok;
}

bool sx1276_lora_set_spreading_factor(Sx1276LoRa* dev, uint8_t sf) {
    if ((dev == nullptr) || !dev->core.initialized) {
        return false;
    }
    sx1276_core_begin_writes(&dev->core);
    uint8_t bw = sx1276::kLoRaBw125;
    uint8_t cr = 5U;
    clamp_modem_fields(bw, sf, cr);
    uint8_t cfg2 = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kModemConfig2);
    cfg2 = static_cast<uint8_t>((cfg2 & 0x0FU) | (sf << 4U));
    const bool ok = sx1276_core_write_reg(&dev->core, sx1276::reg::kModemConfig2, cfg2);
    return apply_ldro(dev) && ok;
}

bool sx1276_lora_set_coding_rate(Sx1276LoRa* dev, uint8_t cr) {
    if ((dev == nullptr) || !dev->core.initialized) {
        return false;
    }
    sx1276_core_begin_writes(&dev->core);
    uint8_t bw = sx1276::kLoRaBw125;
    uint8_t sf = 7U;
    clamp_modem_fields(bw, sf, cr);
    const uint8_t cr_bits = static_cast<uint8_t>(cr - 4U);
    uint8_t cfg1 = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kModemConfig1);
    cfg1 = static_cast<uint8_t>((cfg1 & 0xF1U) | (cr_bits << 1U));
    return sx1276_core_write_reg(&dev->core, sx1276::reg::kModemConfig1, cfg1);
}

void sx1276_lora_hold_rx_settings(Sx1276LoRa* dev, uint8_t bw, uint8_t sf,
                                  uint8_t cr, int8_t power_dbm) {
    clamp_modem_fields(bw, sf, cr);
    assign_modem_set_at(dev, &dev->rx_set, bw, sf, cr, power_dbm);
}

void sx1276_lora_hold_tx_settings(Sx1276LoRa* dev, uint8_t bw, uint8_t sf,
                                  uint8_t cr, int8_t power_dbm) {
    clamp_modem_fields(bw, sf, cr);
    assign_modem_set_at(dev, &dev->tx_set, bw, sf, cr, power_dbm);
}

void sx1276_lora_stage_pending_rx_settings(Sx1276LoRa* dev, uint8_t bw, uint8_t sf,
                                           uint8_t cr, int8_t power_dbm) {
    clamp_modem_fields(bw, sf, cr);
    assign_modem_set_at(dev, &dev->pending_rx_set, bw, sf, cr, power_dbm);
    dev->pending_rx_valid = true;
}

const Sx1276LoRaModemSet* sx1276_lora_rx_settings(const Sx1276LoRa* dev) {
    return (dev != nullptr) ? &dev->rx_set : nullptr;
}

const Sx1276LoRaModemSet* sx1276_lora_tx_settings(const Sx1276LoRa* dev) {
    return (dev != nullptr) ? &dev->tx_set : nullptr;
}

const Sx1276LoRaModemSet* sx1276_lora_chip_settings(const Sx1276LoRa* dev) {
    return (dev != nullptr) ? &dev->chip_set : nullptr;
}

const Sx1276LoRaModemSet* sx1276_lora_pending_rx_settings(const Sx1276LoRa* dev) {
    return ((dev != nullptr) && dev->pending_rx_valid) ? &dev->pending_rx_set : nullptr;
}

bool sx1276_lora_pending_rx_valid(const Sx1276LoRa* dev) {
    return (dev != nullptr) && dev->pending_rx_valid;
}

bool sx1276_lora_rx_write_pending(const Sx1276LoRa* dev) {
    return (dev != nullptr) && dev->rx_set.held && !modem_sets_equal(dev->rx_set, dev->chip_set);
}

bool sx1276_lora_tx_write_pending(const Sx1276LoRa* dev) {
    return (dev != nullptr) && dev->tx_set.held && !modem_sets_equal(dev->tx_set, dev->chip_set);
}

int8_t sx1276_lora_apply_modem_config(Sx1276LoRa* dev, uint8_t bw, uint8_t sf,
                                      uint8_t cr, int8_t power_dbm) {
    if (dev == nullptr) {
        return -1;
    }
    sx1276_core_begin_writes(&dev->core);
    clamp_modem_fields(bw, sf, cr);
    Sx1276LoRaModemSet want{};
    assign_modem_set_at(dev, &want, bw, sf, cr, power_dbm);
    if (!write_held_set(dev, want, true)) {
        return -1;
    }
    dev->rx_set = dev->chip_set;
    dev->tx_set = dev->chip_set;
    dev->pending_rx_valid = false;
    return dev->chip_set.power_dbm;
}

void sx1276_lora_set_tx_timeout_us(Sx1276LoRa* dev, uint32_t timeout_us) {
    if (dev == nullptr) {
        return;
    }
    if (timeout_us < 10000U) {
        timeout_us = 10000U;
    }
    const uint64_t ceil_us = sx1276::hard_ceiling_us(dev->core.active_tx_power_dbm);
    if (static_cast<uint64_t>(timeout_us) > ceil_us) {
        timeout_us = static_cast<uint32_t>(ceil_us);
    }
    dev->tx_timeout_us = timeout_us;
}

bool sx1276_lora_start_rx(Sx1276LoRa* dev) {
    if ((dev == nullptr) || !dev->core.initialized) {
        return false;
    }
    sx1276_core_begin_writes(&dev->core);
    if (!write_held_set(dev, dev->rx_set, false)) {
        return false;
    }
    return start_rx_core(dev);
}

bool sx1276_lora_set_mode(Sx1276LoRa* dev, rc::radio_top::Mode mode) {
    dev->top.mode = mode;
    return rc::radio_top::lora_supports(dev->top);
}

bool sx1276_lora_set_duplex(Sx1276LoRa* dev, rc::radio_top::Duplex duplex) {
    dev->top.duplex = duplex;
    return rc::radio_top::lora_supports(dev->top);
}

bool sx1276_lora_set_transmit(Sx1276LoRa* dev, bool transmit) {
    dev->top.transmit = transmit;
    return rc::radio_top::lora_supports(dev->top);
}

bool sx1276_lora_set_modulation(Sx1276LoRa* dev, bool modulation) {
    dev->top.modulation = modulation;
    return rc::radio_top::lora_supports(dev->top);
}

bool sx1276_lora_receiver_on(const Sx1276LoRa* dev) {
    return (dev != nullptr) && rc::radio_top::receiver_on(dev->top);
}

bool sx1276_lora_receiver_off(Sx1276LoRa* dev) {
    if ((dev == nullptr) || !dev->core.initialized) {
        return false;
    }
    if (dev->core.op_mode != sx1276::mode::kRxContinuous) {
        return true;
    }
    sx1276_core_begin_writes(&dev->core);
    return set_lora_mode(dev, sx1276::mode::kStandby) && dev->core.reg_write_ok;
}

bool sx1276_lora_transmitter_on(const Sx1276LoRa* dev) {
    return (dev != nullptr) &&
           (rc::radio_top::transmitter_state(dev->top) != rc::radio_top::TxState::off);
}

rc::radio_top::ModemSample sx1276_lora_read_modem_sample(Sx1276LoRa* dev) {
    rc::radio_top::ModemSample s{};
    if ((dev == nullptr) || !dev->core.initialized) {
        return s;
    }
    const uint8_t stat = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kModemStat);
    s.carrier_seen = (stat & sx1276::modem_stat::kSignalDetected) != 0U;
    s.lock_seen = (stat & sx1276::modem_stat::kSignalSynchronized) != 0U;
    const uint8_t irq_flags = spi_bus_read_reg(dev->core.cs_pin, sx1276::reg::kIrqFlags);
    s.header_seen = (irq_flags & sx1276::lora_irq::kValidHeader) != 0U;
    if (s.header_seen && ((irq_flags & sx1276::lora_irq::kRxDone) == 0U)) {
        write_irq_flags(dev->core.cs_pin, sx1276::lora_irq::kValidHeader);
    }
    fold_rx_counts(dev);
    s.header_count = dev->rx_hdr_pending;
    s.packet_count = dev->rx_pkt_pending;
    dev->rx_hdr_pending = 0U;
    dev->rx_pkt_pending = 0U;
    return s;
}
