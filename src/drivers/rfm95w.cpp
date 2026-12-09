// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// RFM95W (SX1276) LoRa radio driver implementation
// Prior Art:
// - SX1276 datasheet Rev 7, May 2020, for item 3 phase 3.2 chip claims
//   (OCP, LDRO, airtime, +20 dBm conditions). In-tree PDF is still Rev. 4,
//   March 2015 (docs/hardware/datasheets/SX1276-datasheet.pdf).
//   2019-07-02 errata is not in the tree; 500 kHz HighBWOptimize is untouched.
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

// IVP-T11: RegModemConfig3 (0x26). AgcAutoOn[2]=1 (LNA gain set by the
// internal AGC loop). LowDataRateOptimize[3] is computed from SF/BW
// (Rev 7 §4.1.1.6 p.31, T_sym > 16 ms). Default is off for SF7/BW125.
// RegModemConfig3, Rev 7 p.114.
static constexpr uint8_t kModemCfg3Default = 0x04;

// Init value is +15 dBm. That is at or below +17 dBm, so RegPaDac stays 0x84.
// +20 dBm needs rfm95w_set_tx_high_power or RC_RFM95_ALLOW_20DBM.
// A value above +17 dBm does not by itself select +20 dBm.
// The caller keeps +20 dBm at <= 1% duty and VSWR <= 3:1 (Rev 7 Table 35 p.84).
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

// Mode-agnostic checked write (LoRa and FSK share this SPI map).
// Not used for RegIrqFlags (write-1-to-clear; a new flag can rise before
// the read) or for FIFO burst (the pointer advances).
//
// Read-back uses a per-register compare mask so bits the chip owns are
// not compared. The rule is the SX1276 `rwx` / `rwt` marking (p.108:
// t = trigger), or a note that a read returns live state, on registers
// this driver writes. RegLna LnaGain is `rwx` and is masked below.
// RegOpMode Mode[2:0] is `rwt` (LoRa map, Rev 7 p.108) and is not
// compared here: write_reg redirects 0x01 to write_opmode, which polls
// until Mode and LongRangeMode match. Detection still uses a raw read
// of RegVersion (0x42), never this path.
//
// RegLna (0x0C) bits 7:5 LnaGain: LoRa register map, SX1276 Rev 7
// p.110, marked `rwx` (LnaBoostLf / reserved / LnaBoostHf are `rw`).
// FSK/OOK map, Rev 7 p.95, marks the same field `rw` but notes:
// "Reading this address always returns the current LNA gain (which
// may be different from what had been previously selected if AGC
// is enabled." Mask bits 7:5 unconditionally (compare 4:0 only), not
// only when AgcAutoOn is set. The `rwx` wording is LoRa-map; the
// field is the same in both modes.
//
// Audit of every other register written at init or apply (Frf,
// PaConfig, Ocp, FifoAddrPtr, FifoTx/RxBase, ModemConfig1/2/3,
// Preamble, PayloadLength, SyncWord, DioMapping1, PaDac): none is
// marked `rwx` and none is documented as reading live state.
// RegOpMode Mode[2:0] is `rwt` (LoRa map p.108), not immediate `rw`.
// write_reg(0x01) is redirected to write_opmode. RegIrqFlags is
// already excluded (write-1-to-clear).
//
// AgcAutoOn (RegModemConfig3 bit 2, Rev 7 p.114) selects LnaGain vs
// the AGC loop. Section 5.5.3 (p.85 in this pagination) is FSK/OOK
// AGC performance; it does not say what LnaGain reads in LoRa
// standby. The LoRa table lists 000 as "not used" (p.110). The 000
// read after writing 001 (wrote 0x23, read 0x03) is observed board
// behavior from Buzz's bench 2026-11-29. Page numbers follow the
// Goddard / claims audit Rev 7 cites; the in-tree PDF is Rev 4 with
// the same pagination and wording on these tables.
static void note_write_mismatch(uint8_t reg, uint8_t wrote, uint8_t got) {
    rc::rc_log("RADIO: register read-back mismatch reg=0x%02x wrote=0x%02x read=0x%02x\n",
               static_cast<unsigned>(reg), static_cast<unsigned>(wrote),
               static_cast<unsigned>(got));
}

static uint8_t readback_compare_mask(uint8_t reg) {
    if (reg == rfm95w::reg::kLna) {
        return rfm95w::kLnaReadbackMask;
    }
    return 0xFF;
}

static void begin_writes(rfm95w_t* dev) {
    dev->reg_write_ok = true;
}

static bool fail_config_readback() {
    rc::rc_log("RADIO: config read-back failed\n");
    return false;
}

// LongRangeMode (bit 7) plus Mode (bits 2:0). AccessSharedReg, reserved,
// and LowFrequencyModeOn are not compared (we write them as 0; LF reset
// is 1). LoRa map, SX1276 Rev 7 p.108: Mode is `rwt` (t = trigger).
// Sleep->Standby is bounded by TS_OSC typ 250 us (Rev 7 Table 7,
// section 2.5.2 p.14). No max is given; typ depends on the crystal
// (section 5.3.1 p.81). 1 ms is a short bounded spin (4x typ), used in
// init and in flight (send/RX/apply). Host time_us_64 is stuck at 0, so
// kOpModePollMax is the host bound. Compare is not a full-byte match:
// a tight 8-read spin of the full byte was too short on Buzz's
// 2026-11-29 a2ba0336 bench (wrote 0x81, read 0x80).
static constexpr uint8_t kOpModeCompareMask = 0x87;
static constexpr uint8_t kOpModePollMax = 64;
static constexpr uint32_t kOpModePollUs = 1000;

static bool write_opmode(rfm95w_t* dev, uint8_t val) {
    spi_bus_write_reg(dev->cs_pin, rfm95w::reg::kOpMode, val);
    const uint64_t t0 = time_us_64();
    uint8_t got = 0;
    for (uint8_t i = 0; i < kOpModePollMax; ++i) {
        got = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kOpMode);
        if ((got & kOpModeCompareMask) == (val & kOpModeCompareMask)) {
            return true;
        }
        if ((time_us_64() - t0) >= kOpModePollUs) {
            break;
        }
    }
    note_write_mismatch(rfm95w::reg::kOpMode, val, got);
    dev->reg_write_ok = false;
    return false;
}

static bool write_reg(rfm95w_t* dev, uint8_t reg, uint8_t val) {
    // Every RegOpMode write polls; an immediate compare sees the old
    // Mode bits during a transition (a2ba0336: wrote 0x81, read 0x80).
    if (reg == rfm95w::reg::kOpMode) {
        return write_opmode(dev, val);
    }
    spi_bus_write_reg(dev->cs_pin, reg, val);
    const uint8_t got = spi_bus_read_reg(dev->cs_pin, reg);
    const uint8_t mask = readback_compare_mask(reg);
    if ((got & mask) != (val & mask)) {
        note_write_mismatch(reg, val, got);
        dev->reg_write_ok = false;
        return false;
    }
    return true;
}

// Write-1-to-clear. LoRa RegIrqFlags (0x12). FSK uses 0x3E/0x3F.
static void write_irq_flags(uint8_t cs, uint8_t mask) {
    spi_bus_write_reg(cs, rfm95w::reg::kIrqFlags, mask);
}

static int8_t program_tx_power(rfm95w_t* dev, int8_t dbm);
static bool write_frf(rfm95w_t* dev, uint32_t freq_hz);
static bool start_rx_core(rfm95w_t* dev);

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

static bool set_mode(rfm95w_t* dev, uint8_t mode) {
    fold_rx_counts(dev);  // before leaving RX: a retune or Sleep may clear them
    if (!write_opmode(dev, static_cast<uint8_t>(rfm95w::kLoRaMode | mode))) {
        return false;
    }
    dev->mode = mode;
    rebase_rx_counts(dev);
    return true;
}

// LoRa-only: RegModemConfig3 LowDataRateOptimize (bit 3). AgcAutoOn (bit 2)
// is kept. FSK has no LDRO bit.
static bool apply_ldro(rfm95w_t* dev) {
    const uint8_t cfg1 = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kModemConfig1);
    const uint8_t cfg2 = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kModemConfig2);
    const uint8_t sf = static_cast<uint8_t>(cfg2 >> 4);
    const uint16_t bw_khz = rfm95w::bw_reg_to_khz(static_cast<uint8_t>(cfg1 >> 4));
    uint8_t cfg3 = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kModemConfig3);
    if (rfm95w::ldro_required(sf, bw_khz)) {
        cfg3 = static_cast<uint8_t>(cfg3 | 0x08U);
    } else {
        cfg3 = static_cast<uint8_t>(cfg3 & static_cast<uint8_t>(~0x08U));
    }
    cfg3 = static_cast<uint8_t>(cfg3 | 0x04U);  // keep AgcAutoOn
    return write_reg(dev, rfm95w::reg::kModemConfig3, cfg3);
}

// One TX-complete cleanup (TxDone and TX-timeout were copies of this).
static bool finish_tx(rfm95w_t* dev) {
    write_irq_flags(dev->cs_pin, rfm95w::irq::kAll);
    const bool dio_ok = write_reg(dev, rfm95w::reg::kDioMapping1, 0x00);
    const bool mode_ok = set_mode(dev, rfm95w::mode::kStandby);
    return dio_ok && mode_ok;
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
static void assign_modem_set(rfm95w_modem_set* set, uint8_t bw, uint8_t sf,
                             uint8_t cr, int8_t power_dbm);
static void assign_modem_set_at(rfm95w_t* dev, rfm95w_modem_set* set, uint8_t bw,
                                uint8_t sf, uint8_t cr, int8_t power_dbm);
static bool write_held_set(rfm95w_t* dev, const rfm95w_modem_set& set,
                           bool resume_rx);

static bool configure_modem(rfm95w_t* dev) {
    bool ok = write_frf(dev, kDefaultFreqHz);

    // FIFO base addresses: TX at 0x80, RX at 0x00 (RadioHead default)
    ok = write_reg(dev, rfm95w::reg::kFifoTxBase, 0x80) && ok;
    ok = write_reg(dev, rfm95w::reg::kFifoRxBase, 0x00) && ok;

    // RegModemConfig1: BW[7:4]=0111 (125kHz), CR[3:1]=001 (4/5), ImplicitHeader=0
    ok = write_reg(dev, rfm95w::reg::kModemConfig1, kModemCfg1Default) && ok;
    // RegModemConfig2: SF7[7:4]=0111, CRC on[2]=1
    ok = write_reg(dev, rfm95w::reg::kModemConfig2, kModemCfg2Default) && ok;

    // IVP-T11: RegLna LnaBoostHf=11 (150% LNA current on the HF port).
    ok = write_reg(dev, rfm95w::reg::kLna, kLnaDefault) && ok;
    // IVP-T11: RegModemConfig3 bit 2 AgcAutoOn=1; LDRO off at SF7/BW125.
    ok = write_reg(dev, rfm95w::reg::kModemConfig3, kModemCfg3Default) && ok;
    ok = apply_ldro(dev) && ok;

    ok = write_reg(dev, rfm95w::reg::kPreambleMsb, 0x00) && ok;
    ok = write_reg(dev, rfm95w::reg::kPreambleLsb, 0x08) && ok;

    if (program_tx_power(dev, kDefaultTxPowerDbm) < 0) {
        ok = false;
    }
    ok = write_reg(dev, rfm95w::reg::kSyncWord, kSyncWordDefault) && ok;
    ok = write_reg(dev, rfm95w::reg::kDioMapping1, 0x00) && ok;
    if (ok) {
        assign_modem_set_at(dev, &dev->rx_set, rfm95w::kBw125, 7U, 5U,
                            kDefaultTxPowerDbm);
        dev->tx_set = dev->rx_set;
        dev->chip_set = dev->rx_set;
    }
    return ok;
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
    dev->reg_write_ok = true;
    dev->chip_present = false;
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
    dev->chip_present = true;

    // Enter Sleep → LoRa mode (must set LoRa bit while in Sleep)
    begin_writes(dev);
    if (!write_opmode(dev, rfm95w::mode::kSleep)) {
        return fail_config_readback();
    }
    sleep_ms(kModeSettleMs);
    if (!set_mode(dev, rfm95w::mode::kSleep)) {
        return fail_config_readback();
    }
    sleep_ms(kModeSettleMs);

    if (!configure_modem(dev)) {
        return fail_config_readback();
    }
    if (!set_mode(dev, rfm95w::mode::kStandby)) {
        return fail_config_readback();
    }
    if (!dev->reg_write_ok) {
        return fail_config_readback();
    }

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

    begin_writes(dev);
    // Set Standby before writing FIFO
    if (!set_mode(dev, rfm95w::mode::kStandby)) {
        return false;
    }

    // 3.3 step 1: write the held TX set before the FIFO. A pending RX hold
    // is left intact (E63/E64 may have loaded new RX during this send).
    if (!write_held_set(dev, dev->tx_set, false)) {
        return false;
    }

    // Council #4: Set FIFO pointer to TX base before every write
    uint8_t tx_base = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kFifoTxBase);
    if (!write_reg(dev, rfm95w::reg::kFifoAddrPtr, tx_base)) {
        return false;
    }

    // FIFO burst: pointer advances; not a checked register write.
    spi_bus_write_burst(dev->cs_pin, rfm95w::reg::kFifo, data, len);

    if (!write_reg(dev, rfm95w::reg::kPayloadLength, len)) {
        return false;
    }

    // Clear all IRQ flags before TX (W1C, not read-back checked)
    write_irq_flags(dev->cs_pin, rfm95w::irq::kAll);

    // Map DIO0 to TxDone (bits [7:6] = 01). LoRa DIO map.
    if (!write_reg(dev, rfm95w::reg::kDioMapping1, 0x40)) {
        return false;
    }

    // Record start time for timeout detection in send_poll()
    dev->tx_start_us = time_us_64();

    // Set TX mode — returns immediately, radio transmits autonomously
    if (!set_mode(dev, rfm95w::mode::kTx)) {
        return false;
    }

    return dev->reg_write_ok;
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
        // TX complete — one cleanup path (also used on timeout).
        (void)finish_tx(dev);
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
        // Timeout — same cleanup as TxDone.
        (void)finish_tx(dev);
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

    // Clear all IRQ flags (W1C, not read-back checked)
    write_irq_flags(dev->cs_pin, rfm95w::irq::kAll);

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
    (void)write_reg(dev, rfm95w::reg::kFifoAddrPtr, rx_addr);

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

static bool write_frf(rfm95w_t* dev, uint32_t freq_hz) {
    // Out-of-band values are operator/legal, not clamped here. RF_COMPLIANCE.md.
    // 64-bit: 32-bit overflows at 915 MHz. Frf = (freq_hz * 2^19) / F_XOSC.
    uint64_t frf = (static_cast<uint64_t>(freq_hz) << kFreqRegShift) / kFxoscHz;

    bool ok = write_reg(dev, rfm95w::reg::kFrMsb,
                        static_cast<uint8_t>((frf >> 16) & 0xFF));
    ok = write_reg(dev, rfm95w::reg::kFrMid,
                   static_cast<uint8_t>((frf >> 8) & 0xFF)) && ok;
    ok = write_reg(dev, rfm95w::reg::kFrLsb,
                   static_cast<uint8_t>(frf & 0xFF)) && ok;
    if (ok) {
        dev->freq_hz = freq_hz;
    }
    return ok;
}

bool rfm95w_set_frequency(rfm95w_t* dev, uint32_t freq_hz) {
    begin_writes(dev);
    return write_frf(dev, freq_hz);
}

int8_t rfm95w_set_tx_power(rfm95w_t* dev, int8_t dbm) {
    // Cap is +17 dBm unless the +20 dBm opt-in is on. RF_COMPLIANCE.md.
    // A value above +17 dBm does not by itself select +20 dBm.
    begin_writes(dev);
    return program_tx_power(dev, dbm);
}

void rfm95w_set_tx_high_power(rfm95w_t* dev, bool enable) {
    dev->tx_power_allow_20 = enable;
}

int8_t rfm95w_read_tx_power_dbm(const rfm95w_t* dev) {
    const uint8_t pa_config = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kPaConfig);
    const uint8_t pa_dac = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kPaDac);
    return rfm95w_decode_tx_power_dbm(pa_config, pa_dac);
}

uint8_t rfm95w_read_ocp_reg(const rfm95w_t* dev) {
    return spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kOcp);
}

bool rfm95w_reg_writes_ok(const rfm95w_t* dev) {
    return dev->reg_write_ok;
}

bool rfm95w_chip_present(const rfm95w_t* dev) {
    return dev->chip_present;
}

uint32_t rfm95w_carrier_hz() {
    return kDefaultFreqHz;
}

int16_t rfm95w_rssi(const rfm95w_t* dev) {
    return dev->last_rssi;
}

// One validation layer for the three LoRa modem fields. Clamps SF and CR
// to the chip ranges this driver programs. BW is the RegModemConfig1[7:4]
// encoding (7/8/9). Catalog policy stays in radio_config_sx1276_legal.
static void clamp_modem_fields(uint8_t& bw, uint8_t& sf, uint8_t& cr) {
    if (bw < rfm95w::kBw125) { bw = rfm95w::kBw125; }
    if (bw > rfm95w::kBw500) { bw = rfm95w::kBw500; }
    if (sf < 6U) { sf = 6U; }
    if (sf > 12U) { sf = 12U; }
    if (cr < 5U) { cr = 5U; }
    if (cr > 8U) { cr = 8U; }
}

bool rfm95w_set_bandwidth(rfm95w_t* dev, uint8_t bw) {
    if (!dev->initialized) { return false; }
    begin_writes(dev);
    uint8_t sf = 7U;
    uint8_t cr = 5U;
    clamp_modem_fields(bw, sf, cr);
    uint8_t cfg1 = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kModemConfig1);
    cfg1 = static_cast<uint8_t>((cfg1 & kBwLowerNibbleMask) | (bw << 4));
    bool ok = write_reg(dev, rfm95w::reg::kModemConfig1, cfg1);
    return apply_ldro(dev) && ok;
}

bool rfm95w_set_spreading_factor(rfm95w_t* dev, uint8_t sf) {
    if (!dev->initialized) { return false; }
    begin_writes(dev);
    uint8_t bw = rfm95w::kBw125;
    uint8_t cr = 5U;
    clamp_modem_fields(bw, sf, cr);

    // RegModemConfig2[7:4] = SF, preserve CRC and other bits [3:0]
    uint8_t cfg2 = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kModemConfig2);
    cfg2 = static_cast<uint8_t>((cfg2 & 0x0F) | (sf << 4));
    bool ok = write_reg(dev, rfm95w::reg::kModemConfig2, cfg2);
    return apply_ldro(dev) && ok;
}

bool rfm95w_set_coding_rate(rfm95w_t* dev, uint8_t cr) {
    if (!dev->initialized) { return false; }
    begin_writes(dev);
    uint8_t bw = rfm95w::kBw125;
    uint8_t sf = 7U;
    clamp_modem_fields(bw, sf, cr);

    // RegModemConfig1[3:1] = CR (1=4/5, 2=4/6, 3=4/7, 4=4/8)
    uint8_t cr_bits = static_cast<uint8_t>(cr - 4);
    uint8_t cfg1 = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kModemConfig1);
    cfg1 = static_cast<uint8_t>((cfg1 & 0xF1) | (cr_bits << 1));
    return write_reg(dev, rfm95w::reg::kModemConfig1, cfg1);
}

static int8_t program_tx_power(rfm95w_t* dev, int8_t dbm) {
    const rfm95w_tx_power_prog prog =
        rfm95w_plan_tx_power(dbm, dev->tx_power_allow_20);
    // OcpTrim 17 (0x31, Imax 140 mA) for the highest PA_BOOST power.
    // Rev 7 Table 37 p.85, typ +20 dBm 120 mA (Table 6 p.14). See header.
    bool ok = write_reg(dev, rfm95w::reg::kOcp, rfm95w::kOcpRegFor20dBm);
    ok = write_reg(dev, rfm95w::reg::kPaDac, prog.pa_dac) && ok;
    ok = write_reg(dev, rfm95w::reg::kPaConfig, prog.pa_config) && ok;
    if (!ok) {
        return -1;
    }
    if (prog.clamped) {
        rc::rc_log("RADIO: TX power clamp %d -> %d dBm\n",
                   static_cast<int>(prog.requested_dbm),
                   static_cast<int>(prog.applied_dbm));
    }
    return prog.applied_dbm;
}

static bool start_rx_core(rfm95w_t* dev);


static uint32_t device_freq_hz(const rfm95w_t* dev) {
    return (dev->freq_hz != 0U) ? dev->freq_hz : kDefaultFreqHz;
}

// Semtech SX1276/77/78 Errata Note Rev 1 §2.1. Bandwidth dependence is
// Buzz's room note (2026-11-29).
static void fill_errata(rfm95w_modem_set* set, uint32_t freq_hz) {
    const bool bw500_hf = (set->bw == rfm95w::kBw500) &&
                          (freq_hz >= 862000000U) && (freq_hz <= 1020000000U);
    if (bw500_hf) {
        set->errata_0x36 = 0x02U;
        set->errata_0x3A = 0x64U;
    } else {
        set->errata_0x36 = 0x03U;
        set->errata_0x3A = 0U;
    }
}

static void assign_modem_set(rfm95w_modem_set* set, uint8_t bw, uint8_t sf,
                             uint8_t cr, int8_t power_dbm) {
    set->bw = bw;
    set->sf = sf;
    set->cr = cr;
    set->power_dbm = power_dbm;
    set->held = true;
}

static void assign_modem_set_at(rfm95w_t* dev, rfm95w_modem_set* set, uint8_t bw,
                                uint8_t sf, uint8_t cr, int8_t power_dbm) {
    assign_modem_set(set, bw, sf, cr, power_dbm);
    fill_errata(set, device_freq_hz(dev));
}

static bool modem_sets_equal(const rfm95w_modem_set& a,
                             const rfm95w_modem_set& b) {
    return a.held && b.held && (a.bw == b.bw) && (a.sf == b.sf) &&
           (a.cr == b.cr) && (a.power_dbm == b.power_dbm) &&
           (a.errata_0x36 == b.errata_0x36) && (a.errata_0x3A == b.errata_0x3A);
}

// Write one held set if it differs from chip_set. Does not call begin_writes.
// If the chip is in RX Continuous, go to Standby for the writes (R-35).
// The TX/RX switch goes via Standby, never Sleep: Sleep clears
// RegRxHeaderCnt / RegRxPacketCnt (0x14-0x17).
// resume_rx returns to RX Continuous when we left it.
static bool write_held_set(rfm95w_t* dev, const rfm95w_modem_set& set,
                           bool resume_rx) {
    if (!set.held || modem_sets_equal(set, dev->chip_set)) {
        return true;
    }
    uint8_t bw = set.bw;
    uint8_t sf = set.sf;
    uint8_t cr = set.cr;
    const bool was_rx = dev->initialized &&
                        (dev->mode == rfm95w::mode::kRxContinuous);
    if (was_rx) {
        if (!set_mode(dev, rfm95w::mode::kStandby)) {
            return false;
        }
    }
    clamp_modem_fields(bw, sf, cr);
    if (dev->initialized) {
        uint8_t cfg1 = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kModemConfig1);
        cfg1 = static_cast<uint8_t>((cfg1 & kBwLowerNibbleMask) | (bw << 4));
        const uint8_t cr_bits = static_cast<uint8_t>(cr - 4);
        cfg1 = static_cast<uint8_t>((cfg1 & 0xF1) | (cr_bits << 1));
        uint8_t cfg2 = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kModemConfig2);
        cfg2 = static_cast<uint8_t>((cfg2 & 0x0F) | (sf << 4));
        (void)write_reg(dev, rfm95w::reg::kModemConfig1, cfg1);
        (void)write_reg(dev, rfm95w::reg::kModemConfig2, cfg2);
        (void)apply_ldro(dev);
        // Semtech SX1276/77/78 Errata Note Rev 1 §2.1; written at every switch.
        (void)write_reg(dev, rfm95w::reg::kErrataDetectOptimize, set.errata_0x36);
        if (set.errata_0x36 == 0x02U) {
            (void)write_reg(dev, rfm95w::reg::kErrataIfFreq2, set.errata_0x3A);
        }
        // Semtech SX1276/77/78/79 Errata Note Rev 1 §2.3 (spurious reception).
        const uint8_t detect_opt =
            spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kDetectOptimize);
        if (bw == rfm95w::kBw500) {
            (void)write_reg(dev, rfm95w::reg::kDetectOptimize,
                            static_cast<uint8_t>(detect_opt |
                                                 rfm95w::kDetectOptimizeAutoIfBit));
        } else {
            (void)write_reg(dev, rfm95w::reg::kDetectOptimize,
                            static_cast<uint8_t>(detect_opt &
                                                 static_cast<uint8_t>(~rfm95w::kDetectOptimizeAutoIfBit)));
            (void)write_reg(dev, rfm95w::reg::kErrataIfFreq1, 0x40U);
            (void)write_reg(dev, rfm95w::reg::kErrataIfFreq2Spur, 0x00U);
        }
    }
    const int8_t applied = program_tx_power(dev, set.power_dbm);
    if (resume_rx && was_rx) {
        if (!start_rx_core(dev)) {
            return false;
        }
    }
    if (!dev->reg_write_ok || (applied < 0)) {
        return false;
    }
    assign_modem_set_at(dev, &dev->chip_set, bw, sf, cr, applied);
    return true;
}

int8_t rfm95w_apply_modem_config(rfm95w_t* dev, uint8_t bw, uint8_t sf,
                                 uint8_t cr, int8_t power_dbm) {
    // R-35: no config write while in RX (SX1276 Rev 7, same rule as Rev. 4 p.38).
    begin_writes(dev);
    clamp_modem_fields(bw, sf, cr);
    rfm95w_modem_set want{};
    assign_modem_set_at(dev, &want, bw, sf, cr, power_dbm);
    if (!write_held_set(dev, want, true)) {
        return -1;
    }
    dev->rx_set = dev->chip_set;
    dev->tx_set = dev->chip_set;
    dev->pending_rx_valid = false;
    return dev->chip_set.power_dbm;
}

void rfm95w_hold_rx_settings(rfm95w_t* dev, uint8_t bw, uint8_t sf,
                             uint8_t cr, int8_t power_dbm) {
    clamp_modem_fields(bw, sf, cr);
    assign_modem_set_at(dev, &dev->rx_set, bw, sf, cr, power_dbm);
}

void rfm95w_hold_tx_settings(rfm95w_t* dev, uint8_t bw, uint8_t sf,
                             uint8_t cr, int8_t power_dbm) {
    clamp_modem_fields(bw, sf, cr);
    assign_modem_set_at(dev, &dev->tx_set, bw, sf, cr, power_dbm);
}

void rfm95w_stage_pending_rx_settings(rfm95w_t* dev, uint8_t bw, uint8_t sf,
                                      uint8_t cr, int8_t power_dbm) {
    clamp_modem_fields(bw, sf, cr);
    assign_modem_set_at(dev, &dev->pending_rx_set, bw, sf, cr, power_dbm);
    dev->pending_rx_valid = true;
}

const rfm95w_modem_set* rfm95w_rx_settings(const rfm95w_t* dev) {
    return &dev->rx_set;
}

const rfm95w_modem_set* rfm95w_tx_settings(const rfm95w_t* dev) {
    return &dev->tx_set;
}

const rfm95w_modem_set* rfm95w_chip_settings(const rfm95w_t* dev) {
    return &dev->chip_set;
}

const rfm95w_modem_set* rfm95w_pending_rx_settings(const rfm95w_t* dev) {
    return (dev != nullptr && dev->pending_rx_valid) ? &dev->pending_rx_set
                                                     : nullptr;
}

bool rfm95w_pending_rx_valid(const rfm95w_t* dev) {
    return dev != nullptr && dev->pending_rx_valid;
}

bool rfm95w_rx_write_pending(const rfm95w_t* dev) {
    return dev->rx_set.held && !modem_sets_equal(dev->rx_set, dev->chip_set);
}

bool rfm95w_tx_write_pending(const rfm95w_t* dev) {
    return dev->tx_set.held && !modem_sets_equal(dev->tx_set, dev->chip_set);
}

#if defined(ROCKETCHIP_DEV_MODE)
// Raw RegRxHeaderCnt / RegRxPacketCnt (0x14-0x17), no wait. Compiled
// out of field images. Used only around an actual RX entry.
static void read_rx_cnt_raw(const rfm95w_t* dev, uint8_t out[4]) {
    const uint8_t cs = dev->cs_pin;
    out[0] = spi_bus_read_reg(cs, rfm95w::reg::kRxHeaderCntMsb);
    out[1] = spi_bus_read_reg(cs, rfm95w::reg::kRxHeaderCntLsb);
    out[2] = spi_bus_read_reg(cs, rfm95w::reg::kRxPacketCntMsb);
    out[3] = spi_bus_read_reg(cs, rfm95w::reg::kRxPacketCntLsb);
}

static void log_rx_entry_counts(const uint8_t before[4], const uint8_t after[4]) {
    rc::rc_log("RADIO: rx-entry 0x14-0x17 before=%02x %02x %02x %02x "
               "after=%02x %02x %02x %02x\n",
               before[0], before[1], before[2], before[3],
               after[0], after[1], after[2], after[3]);
}
#endif

static bool start_rx_core(rfm95w_t* dev) {
#if defined(ROCKETCHIP_DEV_MODE)
    uint8_t before[4] = {};
    uint8_t after[4] = {};
    read_rx_cnt_raw(dev, before);
#endif
    write_irq_flags(dev->cs_pin, rfm95w::irq::kAll);

    uint8_t rx_base = spi_bus_read_reg(dev->cs_pin, rfm95w::reg::kFifoRxBase);
    if (!write_reg(dev, rfm95w::reg::kFifoAddrPtr, rx_base)) {
#if defined(ROCKETCHIP_DEV_MODE)
        read_rx_cnt_raw(dev, after);
        log_rx_entry_counts(before, after);
#endif
        return false;
    }

    if (!set_mode(dev, rfm95w::mode::kRxContinuous)) {
#if defined(ROCKETCHIP_DEV_MODE)
        read_rx_cnt_raw(dev, after);
        log_rx_entry_counts(before, after);
#endif
        return false;
    }
#if defined(ROCKETCHIP_DEV_MODE)
    read_rx_cnt_raw(dev, after);
    log_rx_entry_counts(before, after);
#endif
    return dev->reg_write_ok;
}

bool rfm95w_start_rx(rfm95w_t* dev) {
    if (!dev->initialized) {
        return false;
    }
    begin_writes(dev);
    if (!write_held_set(dev, dev->rx_set, false)) {
        return false;
    }
    return start_rx_core(dev);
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

bool rfm95w_receiver_off(rfm95w_t* dev) {
    if (!dev->initialized) {
        return false;
    }
    if (dev->mode != rfm95w::mode::kRxContinuous) {
        return true;
    }
    begin_writes(dev);
    return set_mode(dev, rfm95w::mode::kStandby) && dev->reg_write_ok;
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
        write_irq_flags(dev->cs_pin, rfm95w::irq::kValidHeader);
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
