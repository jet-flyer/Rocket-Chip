// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// RFM95W (SX1276) LoRa radio driver implementation
// Prior Art:
// - SX1276 datasheet Rev. 4, March 2015
//   (docs/hardware/datasheets/SX1276-datasheet.pdf).
//   An older line named Semtech DS_SX1276-7-8-9_W_APP_V7.
// - RadioHead RH_RF95 (airspayce.com)
// - Adafruit CircuitPython adafruit_rfm9x

#include "rfm95w.h"
#include "spi_bus.h"
#include "rocketchip/rc_debug.h"
#include "rocketchip/rc_log.h"
#include "hardware/gpio.h"
#include "pico/time.h"

// ============================================================================
// Named constants (datasheet-cited below)
// ============================================================================

// Hardware reset timing (SX1276 datasheet Section 7.2.2)
static constexpr uint32_t kResetPulseLowMs  = 10;  // RST low duration
static constexpr uint32_t kResetPulseHighMs = 10;  // RST high settle

// Mode transition settling time
static constexpr uint32_t kModeSettleMs = 10;

// Default 915 MHz. Power default is kDefaultTxPowerDbm.
// Operator/legal SSOT is standards/RF_COMPLIANCE.md
// (FCC Part 15.247 US ISM). Not a compliance guarantee.
// Bench override: CMake -DRC_RADIO_FREQ_HZ=<Hz> (CRC-burst channel A/B).
// Limits keep a BW500 channel (+/-250 kHz) plus 50 kHz inside 902-928 MHz.
#if defined(ROCKETCHIP_RADIO_FREQ_HZ)
static constexpr uint32_t kDefaultFreqHz = ROCKETCHIP_RADIO_FREQ_HZ;
#else
static constexpr uint32_t kDefaultFreqHz = 915000000U;
#endif
static_assert((kDefaultFreqHz >= 902300000U) && (kDefaultFreqHz <= 927700000U),
              "RC_RADIO_FREQ_HZ outside 902.3-927.7 MHz (902-928 MHz ISM, BW500 edge)");

// SX1276 32 MHz crystal oscillator, FXOSC (Rev. 4 §5.3.1 p.81)
static constexpr uint64_t kFxoscHz = 32000000ULL;

// Frequency register shift (2^19 per SX1276 datasheet Section 4.1.4)
static constexpr uint32_t kFreqRegShift = 19;

// ModemConfig1: BW=125kHz[7:4]=0111, CR=4/5[3:1]=001, ImplicitHdr=0
static constexpr uint8_t kModemCfg1Default = 0x72;

// ModemConfig2: SF7[7:4]=0111, CRC on[2]=1
static constexpr uint8_t kModemCfg2Default = 0x74;

// IVP-T11: RegLna (0x0C). LnaGain[7:5]=001 (G1 max), LnaBoostLf[4:3]=00,
// LnaBoostHf[1:0]=11: boost on, 150% LNA current on the HF port (RFI_HF,
// 868/915 MHz). RegLna register table, Rev. 4 p.110. The datasheet gives no
// on-vs-off sensitivity figure; its typical sensitivity tables assume boost on.
// Matches ArduPilot AP_Radio default since 2018.
static constexpr uint8_t kLnaDefault = 0x23;

// IVP-T11: RegModemConfig3 (0x26). LowDataRateOptimize[3]=0 (off for SF<=10 at
// BW>=125), AgcAutoOn[2]=1 (LNA gain set by the internal AGC loop).
// RegModemConfig3 bit 2, Rev. 4 p.114.
static constexpr uint8_t kModemCfg3Default = 0x04;

// Init value is +15 dBm. That is at or below +17 dBm, so RegPaDac stays 0x84.
// +20 dBm needs rfm95w_set_tx_high_power or RC_RFM95_ALLOW_20DBM.
// A value above +17 dBm does not by itself select +20 dBm.
// The caller keeps +20 dBm at <= 1% duty and VSWR <= 3:1 (Rev. 4 Table 35 p.84).
// This driver does not enforce those limits.
static constexpr int8_t kDefaultTxPowerDbm = 15;

// Private sync word (SX1276 default LoRa sync)
static constexpr uint8_t kSyncWordDefault = 0x12;

// RSSI offset for HF port (868/915 MHz) per SX1276 datasheet Section 5.5.5
static constexpr int16_t kRssiOffsetHf = -157;

// Bandwidth register mask: lower nibble preserved (CR + header bits)
static constexpr uint8_t kBwLowerNibbleMask = 0x0F;

// SNR register divisor (SX1276: SNR = RegPktSnrValue / 4)
static constexpr int8_t kSnrDivisor = 4;

// ============================================================================
// Internal Helpers
// ============================================================================

// One 16-bit chip counter, MSB register first. The MSB is read again so a
// count that carries into the MSB between the two reads is not misread.
static uint16_t read_counter(uint8_t cs, uint8_t msb_reg, uint8_t lsb_reg) {
    uint8_t hi = spi_bus_read_reg(cs, msb_reg);
    uint8_t lo = spi_bus_read_reg(cs, lsb_reg);
    const uint8_t hi2 = spi_bus_read_reg(cs, msb_reg);
    if (hi2 != hi) {
        hi = hi2;
        lo = spi_bus_read_reg(cs, lsb_reg);
    }
    return static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8) | lo);
}

// Adds the counter change since the base to *_pending. 16-bit subtraction,
// so one wrap of a chip counter between reads still counts right. Only in
// RX Continuous: the counters only move there.
static void fold_rx_counts(rfm95w_t* dev) {
    if (!dev->initialized || (dev->mode != rfm95w::mode::kRxContinuous)) {
        return;
    }
    const uint16_t hdr = read_counter(dev->cs_pin, rfm95w::reg::kRxHeaderCntMsb,
                                      rfm95w::reg::kRxHeaderCntLsb);
    const uint16_t pkt = read_counter(dev->cs_pin, rfm95w::reg::kRxPacketCntMsb,
                                      rfm95w::reg::kRxPacketCntLsb);
    dev->rx_hdr_pending = rc::radio_top::sat_add(
        dev->rx_hdr_pending, static_cast<uint16_t>(hdr - dev->rx_hdr_base));
    dev->rx_pkt_pending = rc::radio_top::sat_add(
        dev->rx_pkt_pending, static_cast<uint16_t>(pkt - dev->rx_pkt_base));
    dev->rx_hdr_base = hdr;
    dev->rx_pkt_base = pkt;
}

// New base after a mode write. Entering RX Continuous: read it, since the
// chip may or may not have cleared the counters on that transition. Sleep
// clears them (Rev. 4 p.111), so the base is 0.
static void rebase_rx_counts(rfm95w_t* dev) {
    if (dev->mode == rfm95w::mode::kSleep) {
        dev->rx_hdr_base = 0U;
        dev->rx_pkt_base = 0U;
        return;
    }
    if (!dev->initialized || (dev->mode != rfm95w::mode::kRxContinuous)) {
        return;
    }
    dev->rx_hdr_base = read_counter(dev->cs_pin, rfm95w::reg::kRxHeaderCntMsb,
                                    rfm95w::reg::kRxHeaderCntLsb);
    dev->rx_pkt_base = read_counter(dev->cs_pin, rfm95w::reg::kRxPacketCntMsb,
                                    rfm95w::reg::kRxPacketCntLsb);
}

static void set_mode(rfm95w_t* dev, uint8_t mode) {
    fold_rx_counts(dev);  // before leaving RX: a retune or Sleep may clear them
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kOpMode,
                      rfm95w::kLoRaMode | mode);
    dev->mode = mode;
    rebase_rx_counts(dev);
}

// Configure GPIO pins for CS (output high), RST (output), IRQ (input),
// then hardware reset the SX1276 (10ms low, 10ms high).
static void init_gpio_and_reset(uint8_t cs, uint8_t rst, uint8_t irq) {
    gpio_init(cs);
    gpio_set_dir(cs, GPIO_OUT);
    gpio_put(cs, 1);

    gpio_init(rst);
    gpio_set_dir(rst, GPIO_OUT);

    gpio_init(irq);
    gpio_set_dir(irq, GPIO_IN);
    gpio_disable_pulls(irq);  // No internal pulls — SX1276 DIO0 is push-pull

    // SX1276 datasheet Section 7.2.2 — POR after reset
    gpio_put(rst, 0);
    sleep_ms(kResetPulseLowMs);
    gpio_put(rst, 1);
    sleep_ms(kResetPulseHighMs);
}

// Configure LoRa modem parameters: SF7, BW 125kHz, CR 4/5, CRC on,
// preamble 8, sync word 0x12, kDefaultTxPowerDbm on PA_BOOST, 915 MHz.
static void configure_modem(rfm95w_t* dev) {
    uint8_t cs = dev->cs_pin;

    rfm95w_set_frequency(dev, kDefaultFreqHz);

    // FIFO base addresses: TX at 0x80, RX at 0x00 (RadioHead default)
    spi_bus_write_reg(cs, rfm95w::reg::kFifoTxBase, 0x80);
    spi_bus_write_reg(cs, rfm95w::reg::kFifoRxBase, 0x00);

    // RegModemConfig1: BW[7:4]=0111 (125kHz), CR[3:1]=001 (4/5), ImplicitHeader=0
    spi_bus_write_reg(cs, rfm95w::reg::kModemConfig1, kModemCfg1Default);
    // RegModemConfig2: SF7[7:4]=0111, CRC on[2]=1
    spi_bus_write_reg(cs, rfm95w::reg::kModemConfig2, kModemCfg2Default);

    // IVP-T11: RegLna LnaBoostHf=11 (150% LNA current on the HF port).
    spi_bus_write_reg(cs, rfm95w::reg::kLna, kLnaDefault);
    // IVP-T11: RegModemConfig3 bit 2 AgcAutoOn=1 (adaptive LNA gain).
    spi_bus_write_reg(cs, rfm95w::reg::kModemConfig3, kModemCfg3Default);

    spi_bus_write_reg(cs, rfm95w::reg::kPreambleMsb, 0x00);
    spi_bus_write_reg(cs, rfm95w::reg::kPreambleLsb, 0x08);

    rfm95w_set_tx_power(dev, kDefaultTxPowerDbm);
    spi_bus_write_reg(cs, rfm95w::reg::kSyncWord, kSyncWordDefault);
    spi_bus_write_reg(cs, rfm95w::reg::kDioMapping1, 0x00);
}

// ============================================================================
// Public API
// ============================================================================

uint8_t rfm95w_read_version(uint8_t cs) {
    // Raw SPI read of RegVersion (0x42). No state, no setup beyond
    // whatever SPI bus init already happened. Used as T=0 precondition
    // check — "is the radio physically reachable and SPI wiring correct?"
    return spi_bus_read_reg(cs, rfm95w::reg::kVersion);
}

void rfm95w_read_audit(rfm95w_t* dev, rfm95w_audit_t* audit) {
    // IVP-T11: caller logs and compares against kAudit*Expected in rfm95w.h.
    uint8_t cs = dev->cs_pin;
    audit->invert_iq     = spi_bus_read_reg(cs, rfm95w::reg::kInvertIQ);
    audit->modem_config2 = spi_bus_read_reg(cs, rfm95w::reg::kModemConfig2);
    audit->lna           = spi_bus_read_reg(cs, rfm95w::reg::kLna);
    audit->modem_config3 = spi_bus_read_reg(cs, rfm95w::reg::kModemConfig3);
}

bool rfm95w_init(rfm95w_t* dev, uint8_t cs, uint8_t rst, uint8_t irq) {
    fold_rx_counts(dev);  // the reset below clears the chip counters
    dev->rx_hdr_base = 0U;
    dev->rx_pkt_base = 0U;
    dev->cs_pin      = cs;
    dev->rst_pin     = rst;
    dev->irq_pin     = irq;
    dev->initialized = false;
    dev->mode        = rfm95w::mode::kSleep;
    dev->last_rssi   = 0;
    dev->last_snr    = 0;
    dev->last_crc_err = false;
    dev->crc_err_rssi = 0;
    dev->crc_err_snr  = 0;
    dev->tx_power_allow_20 = kRfm95Allow20DbmDefault;
#if defined(ROCKETCHIP_DEV_MODE)
    dev->force_tx_timeout = false;
#endif

    init_gpio_and_reset(cs, rst, irq);

    // Read RegVersion — expect 0x12 for SX1276
    // If 0x00 or 0xFF, FeatherWing is not stacked (Council #3)
    uint8_t version = spi_bus_read_reg(cs, rfm95w::reg::kVersion);
    if (version != rfm95w::kVersionExpected) {
        return false;
    }

    // Enter Sleep → LoRa mode (must set LoRa bit while in Sleep)
    spi_bus_write_reg(cs, rfm95w::reg::kOpMode, rfm95w::mode::kSleep);
    sleep_ms(kModeSettleMs);
    set_mode(dev, rfm95w::mode::kSleep);
    sleep_ms(kModeSettleMs);

    configure_modem(dev);
    set_mode(dev, rfm95w::mode::kStandby);

    dev->initialized = true;
    return true;
}

// ============================================================================
// Non-Blocking TX
// ============================================================================

bool rfm95w_send_start(rfm95w_t* dev, const uint8_t* data, uint8_t len) {
    if (!dev->initialized || len == 0 || len > rfm95w::kMaxPayload) {
        return false;
    }

    // Set Standby before writing FIFO
    set_mode(dev, rfm95w::mode::kStandby);

    // Council #4: Set FIFO pointer to TX base before every write
    uint8_t tx_base = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kFifoTxBase);
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kFifoAddrPtr, tx_base);

    // Write payload to FIFO
    spi_bus_write_burst(dev->cs_pin, rfm95w::reg::kFifo, data, len);

    // Set payload length
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kPayloadLength, len);

    // Clear all IRQ flags before TX
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kIrqFlags, rfm95w::irq::kAll);

    // Map DIO0 to TxDone (bits [7:6] = 01)
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kDioMapping1, 0x40);

    // Record start time for timeout detection in send_poll()
    dev->tx_start_us = time_us_64();

    // Set TX mode — returns immediately, radio transmits autonomously
    set_mode(dev, rfm95w::mode::kTx);

    return true;
}

TxPollResult rfm95w_send_poll(rfm95w_t* dev) {
    if (!dev->initialized) {
        return TxPollResult::kTimeout;
    }

#if defined(ROCKETCHIP_DEV_MODE)
    // One forced radio HW timeout. Cleared here, before TxDone can win.
    const bool forced = dev->force_tx_timeout;
    dev->force_tx_timeout = false;
#endif

    // Read IRQ flags register (latched — Council C3-R3: not GPIO DIO0)
    uint8_t irq_flags = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kIrqFlags);

#if defined(ROCKETCHIP_DEV_MODE)
    if (!forced && (irq_flags & rfm95w::irq::kTxDone)) {
#else
    if (irq_flags & rfm95w::irq::kTxDone) {
#endif
        // TX complete — clear flags, restore DIO0 mapping, return to Standby
        spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kIrqFlags, rfm95w::irq::kAll);
        spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kDioMapping1, 0x00);
        set_mode(dev, rfm95w::mode::kStandby);
        return TxPollResult::kDone;
    }

    // Check timeout. Per-device timeout is set airtime-aware via
    // rfm95w_set_tx_timeout_us(); falls back to kTxTimeoutUs if never set.
    uint32_t threshold = (dev->tx_timeout_us != 0) ? dev->tx_timeout_us
                                                    : rfm95w::kTxTimeoutUs;
#if defined(ROCKETCHIP_DEV_MODE)
    if (forced || ((time_us_64() - dev->tx_start_us) > threshold)) {
#else
    if ((time_us_64() - dev->tx_start_us) > threshold) {
#endif
        // Timeout — clear flags, restore DIO0 mapping, return to Standby
        spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kIrqFlags, rfm95w::irq::kAll);
        spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kDioMapping1, 0x00);
        set_mode(dev, rfm95w::mode::kStandby);
        return TxPollResult::kTimeout;
    }

    return TxPollResult::kBusy;
}

// ============================================================================
// Blocking TX (convenience wrapper — calls send_start + busy-waits send_poll)
// ============================================================================

bool rfm95w_send(rfm95w_t* dev, const uint8_t* data, uint8_t len) {
    if (!rfm95w_send_start(dev, data, len)) {
        return false;
    }

    for (;;) {
        TxPollResult result = rfm95w_send_poll(dev);
        if (result == TxPollResult::kDone) {
            return true;
        }
        if (result == TxPollResult::kTimeout) {
            return false;
        }
        // kBusy — continue polling
    }
}

uint8_t rfm95w_recv(rfm95w_t* dev, uint8_t* buf, uint8_t max_len) {
    if (!dev->initialized) {
        return 0;
    }

    // Read IRQ flags
    uint8_t irq_flags = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kIrqFlags);

    // Clear all IRQ flags
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kIrqFlags, rfm95w::irq::kAll);

    // Check for CRC error. The packet RSSI/SNR registers hold the values
    // of this packet (SX1276 5.5.5); read them for the CRC-fail stats.
    dev->last_crc_err = (irq_flags & rfm95w::irq::kPayloadCrcErr) != 0;
    if (dev->last_crc_err) {
        const uint8_t bad_rssi = spi_bus_read_reg(dev->cs_pin,
                                                  rfm95w::reg::kPktRssiValue);
        const int8_t bad_snr = static_cast<int8_t>(
            spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kPktSnrValue));
        dev->crc_err_rssi = static_cast<int16_t>(kRssiOffsetHf + bad_rssi);
        dev->crc_err_snr = static_cast<int8_t>(bad_snr / kSnrDivisor);
        return 0;
    }

    // Read payload length
    uint8_t nb_bytes = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kRxNbBytes);
    if (nb_bytes > max_len) {
        nb_bytes = max_len;
    }

    // Set FIFO pointer to current RX address
    uint8_t rx_addr = spi_bus_read_reg(dev->cs_pin,
                                       rfm95w::reg::kFifoRxCurrent);
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kFifoAddrPtr, rx_addr);

    // Read payload from FIFO
    spi_bus_read_burst(dev->cs_pin, rfm95w::reg::kFifo, buf, nb_bytes);

    // Record RSSI: RSSI(dBm) = -157 + RegPktRssiValue (for HF port, 868/915 MHz)
    // (SX1276 datasheet Section 5.5.5)
    uint8_t raw_rssi = spi_bus_read_reg(dev->cs_pin,
                                        rfm95w::reg::kPktRssiValue);
    dev->last_rssi = static_cast<int16_t>(kRssiOffsetHf + raw_rssi);

    // Record SNR: SNR(dB) = RegPktSnrValue / 4 (signed, 2's complement)
    int8_t raw_snr = static_cast<int8_t>(
        spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kPktSnrValue));
    dev->last_snr = static_cast<int8_t>(raw_snr / kSnrDivisor);

    return nb_bytes;
}

bool rfm95w_available(rfm95w_t* dev) {
    if (!dev->initialized) {
        return false;
    }

    if (board::kRadioTrustDio0) {
        return gpio_get(dev->irq_pin) != 0;
    }
    // IRQ-register path (packs that cannot trust DIO0, WN-102).
    uint8_t irq_flags = spi_bus_read_reg(dev->cs_pin,
                                         rfm95w::reg::kIrqFlags);
    return (irq_flags & rfm95w::irq::kRxDone) != 0;
}

bool rfm95w_poll_irq(rfm95w_t* dev) {
    return gpio_get(dev->irq_pin) != 0;
}

void rfm95w_set_frequency(rfm95w_t* dev, uint32_t freq_hz) {
    // Out-of-band values are operator/legal, not clamped here. RF_COMPLIANCE.md.
    // 64-bit: 32-bit overflows at 915 MHz. Frf = (freq_hz * 2^19) / F_XOSC.
    uint64_t frf = (static_cast<uint64_t>(freq_hz) << kFreqRegShift) / kFxoscHz;

    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kFrMsb,
                      static_cast<uint8_t>((frf >> 16) & 0xFF));
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kFrMid,
                      static_cast<uint8_t>((frf >> 8) & 0xFF));
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kFrLsb,
                      static_cast<uint8_t>(frf & 0xFF));
}

int8_t rfm95w_set_tx_power(rfm95w_t* dev, int8_t dbm) {
    // Cap is +17 dBm unless the +20 dBm opt-in is on. RF_COMPLIANCE.md.
    // A value above +17 dBm does not by itself select +20 dBm.
    // TODO: RegOcp (0x0B) is not written. A bench supply-current check
    // comes first. Rev. 4 §5.4.2 p.83: set OcpTrim for the highest power.
    // Register table p.109. Reset value is 0x2B (100 mA).
    const rfm95w_tx_power_prog prog =
        rfm95w_plan_tx_power(dbm, dev->tx_power_allow_20);
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kPaDac, prog.pa_dac);
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kPaConfig, prog.pa_config);
    if (prog.clamped) {
        rc::rc_log("RADIO: TX power clamp %d -> %d dBm\n",
                   static_cast<int>(prog.requested_dbm),
                   static_cast<int>(prog.applied_dbm));
    }
    return prog.applied_dbm;
}

void rfm95w_set_tx_high_power(rfm95w_t* dev, bool enable) {
    dev->tx_power_allow_20 = enable;
}

int8_t rfm95w_read_tx_power_dbm(const rfm95w_t* dev) {
    const uint8_t pa_config = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kPaConfig);
    const uint8_t pa_dac = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kPaDac);
    return rfm95w_decode_tx_power_dbm(pa_config, pa_dac);
}

uint32_t rfm95w_carrier_hz() {
    return kDefaultFreqHz;
}

int16_t rfm95w_rssi(const rfm95w_t* dev) {
    return dev->last_rssi;
}

void rfm95w_set_bandwidth(rfm95w_t* dev, uint8_t bw) {
    if (!dev->initialized) { return; }

    // Read current RegModemConfig1, replace BW bits [7:4], preserve CR and header bits
    uint8_t cfg1 = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kModemConfig1);
    cfg1 = static_cast<uint8_t>((cfg1 & kBwLowerNibbleMask) | (bw << 4));
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kModemConfig1, cfg1);
}

void rfm95w_set_spreading_factor(rfm95w_t* dev, uint8_t sf) {
    if (!dev->initialized) { return; }
    if (sf < 6) { sf = 6; }
    if (sf > 12) { sf = 12; }

    // RegModemConfig2[7:4] = SF, preserve CRC and other bits [3:0]
    uint8_t cfg2 = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kModemConfig2);
    cfg2 = static_cast<uint8_t>((cfg2 & 0x0F) | (sf << 4));
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kModemConfig2, cfg2);
}

void rfm95w_set_coding_rate(rfm95w_t* dev, uint8_t cr) {
    if (!dev->initialized) { return; }
    // cr = denominator: 5-8 (CR 4/5 through 4/8)
    if (cr < 5) { cr = 5; }
    if (cr > 8) { cr = 8; }

    // RegModemConfig1[3:1] = CR (1=4/5, 2=4/6, 3=4/7, 4=4/8)
    // Encoding: register value = cr - 4
    uint8_t cr_bits = static_cast<uint8_t>(cr - 4);
    uint8_t cfg1 = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kModemConfig1);
    cfg1 = static_cast<uint8_t>((cfg1 & 0xF1) | (cr_bits << 1));
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kModemConfig1, cfg1);
}

int8_t rfm95w_apply_modem_config(rfm95w_t* dev, uint8_t bw, uint8_t sf,
                                 uint8_t cr, int8_t power_dbm) {
    // R-35: no config write while in RX (SX1276 Rev. 4 p.38).
    const bool resume_rx = dev->initialized &&
                           (dev->mode == rfm95w::mode::kRxContinuous);
    if (resume_rx) {
        set_mode(dev, rfm95w::mode::kStandby);
    }
    rfm95w_set_bandwidth(dev, bw);
    rfm95w_set_spreading_factor(dev, sf);
    rfm95w_set_coding_rate(dev, cr);
    const int8_t applied = rfm95w_set_tx_power(dev, power_dbm);
    if (resume_rx) {
        rfm95w_start_rx(dev);
    }
    return applied;
}

void rfm95w_start_rx(rfm95w_t* dev) {
    if (!dev->initialized) {
        return;
    }

    // Clear all IRQ flags
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kIrqFlags, rfm95w::irq::kAll);

    // Set FIFO pointer to RX base
    uint8_t rx_base = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kFifoRxBase);
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kFifoAddrPtr, rx_base);

    // Set RX Continuous mode
    set_mode(dev, rfm95w::mode::kRxContinuous);
}

// ============================================================================
// Top edge, 211.1-B-4 §3.2 (item 3 phase 3.1)
// ============================================================================

bool rfm95w_set_mode(rfm95w_t* dev, rc::radio_top::Mode mode) {
    dev->top.mode = mode;
    return rc::radio_top::lora_supports(dev->top);
}

bool rfm95w_set_duplex(rfm95w_t* dev, rc::radio_top::Duplex duplex) {
    dev->top.duplex = duplex;
    return rc::radio_top::lora_supports(dev->top);
}

bool rfm95w_set_transmit(rfm95w_t* dev, bool transmit) {
    dev->top.transmit = transmit;
    return rc::radio_top::lora_supports(dev->top);
}

bool rfm95w_set_modulation(rfm95w_t* dev, bool modulation) {
    dev->top.modulation = modulation;
    return rc::radio_top::lora_supports(dev->top);
}

bool rfm95w_receiver_on(const rfm95w_t* dev) {
    return rc::radio_top::receiver_on(dev->top);
}

bool rfm95w_transmitter_on(const rfm95w_t* dev) {
    return rc::radio_top::transmitter_state(dev->top) !=
           rc::radio_top::TxState::off;
}

rc::radio_top::ModemSample rfm95w_read_modem_sample(rfm95w_t* dev) {
    rc::radio_top::ModemSample s{};
    if (!dev->initialized) {
        return s;
    }
    const uint8_t stat = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kModemStat);
    s.carrier_seen = (stat & rfm95w::modem_stat::kSignalDetected) != 0U;
    s.lock_seen = (stat & rfm95w::modem_stat::kSignalSynchronized) != 0U;
    const uint8_t irq_flags = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kIrqFlags);
    s.header_seen = (irq_flags & rfm95w::irq::kValidHeader) != 0U;
    // Clear ValidHeader only when RxDone is not set yet. On the bench, a
    // write that found both flags set lost RxDone, and with DIO0 not used
    // the packet was never read (2026-12-05 hop fault). When RxDone is set,
    // ValidHeader is left for rfm95w_recv, which clears all flags.
    if (s.header_seen && ((irq_flags & rfm95w::irq::kRxDone) == 0U)) {
        // RegIrqFlags bits clear on write 1. Only ValidHeader is written.
        spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kIrqFlags,
                          rfm95w::irq::kValidHeader);
    }
    fold_rx_counts(dev);
    s.header_count = dev->rx_hdr_pending;
    s.packet_count = dev->rx_pkt_pending;
    dev->rx_hdr_pending = 0U;
    dev->rx_pkt_pending = 0U;
    return s;
}

void rfm95w_set_tx_timeout_us(rfm95w_t* dev, uint32_t timeout_us) {
    // Sanity: don't accept absurdly small values (< 10 ms = 10000 us covers
    // even BW500/SF7/small-payload). No upper limit — caller is responsible
    // for airtime-aware sizing.
    if (timeout_us < 10000U) { timeout_us = 10000U; }
    dev->tx_timeout_us = timeout_us;
}
