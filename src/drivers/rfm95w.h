// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// RFM95W (SX1276) LoRa radio driver
// SPI-based driver for Adafruit LoRa Radio FeatherWing #3231.
// GPIO-controlled CS for burst FIFO access (see spi_bus.h).
// Register addresses and init sequence from the SX1276 datasheet
// and RadioHead RH_RF95.
// The PDF in docs/hardware/datasheets/SX1276-datasheet.pdf is Rev. 4,
// March 2015. Item 3 phase 3.2 chip claims cite SX1276 Rev 7, May 2020
// (Goddard / claims audit 2026-11-29). The 2019-07-02 errata PDF is not
// in the tree; Rev 7 flags HighBWOptimize for 500 kHz LoRa (around p.107)
// as "see errata." That path is not changed here.
// Optional peripheral — absent FeatherWing detected at init time
// via RegVersion read (returns 0x00/0xFF when not present).

#ifndef ROCKETCHIP_RFM95W_H
#define ROCKETCHIP_RFM95W_H

#include <stdint.h>
#include <stdbool.h>

#include "rocketchip/radio_top_edge.h"

// ============================================================================
// Register Constants (SX1276 datasheet Table 41)
// Only registers this driver uses.
// ============================================================================

namespace rfm95w {
namespace reg {
    constexpr uint8_t kFifo           = 0x00;
    constexpr uint8_t kOpMode         = 0x01;
    constexpr uint8_t kFrMsb          = 0x06;
    constexpr uint8_t kFrMid          = 0x07;
    constexpr uint8_t kFrLsb          = 0x08;
    constexpr uint8_t kPaConfig       = 0x09;
    constexpr uint8_t kOcp           = 0x0B;  // OcpOn / OcpTrim (Rev 7 p.109)
    constexpr uint8_t kLna            = 0x0C;  // LnaBoostHf: 150% LNA current
    constexpr uint8_t kFifoAddrPtr    = 0x0D;
    constexpr uint8_t kFifoTxBase     = 0x0E;
    constexpr uint8_t kFifoRxBase     = 0x0F;
    constexpr uint8_t kFifoRxCurrent  = 0x10;
    constexpr uint8_t kIrqFlagsMask   = 0x11;
    constexpr uint8_t kIrqFlags       = 0x12;
    constexpr uint8_t kRxNbBytes      = 0x13;
    // Valid header / valid packet counters, MSB then LSB (Rev. 4 p.111).
    constexpr uint8_t kRxHeaderCntMsb = 0x14;
    constexpr uint8_t kRxHeaderCntLsb = 0x15;
    constexpr uint8_t kRxPacketCntMsb = 0x16;
    constexpr uint8_t kRxPacketCntLsb = 0x17;
    constexpr uint8_t kPktSnrValue    = 0x19;
    constexpr uint8_t kModemStat      = 0x18;  // 3.1 top edge (C2, C3)
    constexpr uint8_t kPktRssiValue   = 0x1A;
    constexpr uint8_t kModemConfig1   = 0x1D;
    constexpr uint8_t kModemConfig2   = 0x1E;
    constexpr uint8_t kPreambleMsb    = 0x20;
    constexpr uint8_t kPreambleLsb    = 0x21;
    constexpr uint8_t kPayloadLength  = 0x22;
    constexpr uint8_t kModemConfig3   = 0x26;  // AgcAutoOn adaptive LNA
    // SX1276 Rev. 4 §4.1.5 p.37 / Table 41 p.114: LoRa 20-bit signed FEI.
    constexpr uint8_t kFeiMsb         = 0x28;  // bits 3:0 = FreqError[19:16]
    constexpr uint8_t kFeiMid         = 0x29;  // FreqError[15:8]
    constexpr uint8_t kFeiLsb         = 0x2A;  // FreqError[7:0]
    constexpr uint8_t kSyncWord       = 0x39;
    // Semtech SX1276/77/78 Errata Note Rev 1 §2.1 (500 kHz HighBWOptimize).
    constexpr uint8_t kErrataDetectOptimize = 0x36;
    constexpr uint8_t kErrataIfFreq2        = 0x3A;
    // Semtech SX1276/77/78/79 Errata Note Rev 1 §2.3 (spurious reception).
    constexpr uint8_t kErrataIfFreq1        = 0x2F;
    constexpr uint8_t kErrataIfFreq2Spur    = 0x30;
    constexpr uint8_t kDetectOptimize       = 0x31;
    constexpr uint8_t kInvertIQ       = 0x33;  // boot-time audit only
    constexpr uint8_t kDioMapping1    = 0x40;
    constexpr uint8_t kVersion        = 0x42;
    constexpr uint8_t kPaDac          = 0x4D;
} // namespace reg

namespace mode {
    constexpr uint8_t kSleep          = 0x00;
    constexpr uint8_t kStandby        = 0x01;
    constexpr uint8_t kTx             = 0x03;
    constexpr uint8_t kRxContinuous   = 0x05;
} // namespace mode

// LoRa mode bit (set in RegOpMode to select LoRa vs FSK)
constexpr uint8_t kLoRaMode           = 0x80;

// Expected RegVersion value for SX1276
constexpr uint8_t kVersionExpected    = 0x12;

// RegLna (0x0C) read-back compare mask: bits 4:0 only. LnaGain 7:5 is
// `rwx` on the LoRa map (SX1276 Rev 7 p.110); other RegLna fields are
// `rw`. The FSK/OOK map (Rev 7 p.95) marks LnaGain `rw` but notes that
// a read always returns the current LNA gain, which may differ from the
// value written if AGC is enabled. Mask unconditionally, not only when
// AgcAutoOn is set. The exact 000 (LoRa table: "not used") read in
// standby is observed board behavior (Buzz 2026-11-29), not explained
// by the datasheet or by AgcAutoOn (RegModemConfig3, Rev 7 p.114).
constexpr uint8_t kLnaReadbackMask    = 0x1F;

namespace irq {
    constexpr uint8_t kRxDone         = 0x40;
    constexpr uint8_t kPayloadCrcErr  = 0x20;
    constexpr uint8_t kValidHeader    = 0x10;  // C3 fallback
    constexpr uint8_t kTxDone         = 0x08;
    constexpr uint8_t kAll            = 0xFF;
} // namespace irq

// RegModemStat (0x18) bits, SX1276 Rev. 4 register table (LoRa mode).
namespace modem_stat {
    constexpr uint8_t kSignalDetected     = 0x01;  // bit 0 (C2)
    constexpr uint8_t kSignalSynchronized = 0x02;  // bit 1 (C3)
} // namespace modem_stat

// Max payload size (SX1276 FIFO is 256 bytes total, split TX/RX)
constexpr uint8_t kMaxPayload         = 128;

// TX timeout: SF7/BW250 airtime ~90ms for 105B; 150ms ≈ 1.7× margin.
constexpr uint32_t kTxTimeoutUs       = 150000;

// Bandwidth constants for rfm95w_set_bandwidth()
// SX1276 RegModemConfig1[7:4] bandwidth encoding
constexpr uint8_t kBw125  = 0x07;    // 125 kHz
constexpr uint8_t kBw250  = 0x08;    // 250 kHz
constexpr uint8_t kBw500  = 0x09;    // 500 kHz
// RegDetectOptimize (0x31) bit 7: AutomaticIFOn (Errata §2.3).
constexpr uint8_t kDetectOptimizeAutoIfBit = 0x80;

// LoRa-only: map RegModemConfig1[7:4] to kHz. FSK has no these bits.
inline constexpr uint16_t bw_reg_to_khz(uint8_t bw_reg) {
    if (bw_reg == kBw500) { return 500; }
    if (bw_reg == kBw250) { return 250; }
    return 125;
}

// LoRa-only (SX1276 Rev 7 §4.1.1.6 p.31, RegModemConfig3 p.114):
// LowDataRateOptimize is required when T_sym > 16 ms. FSK has no LDRO.
inline constexpr bool ldro_required(uint8_t sf, uint16_t bw_khz) {
    if (bw_khz == 0U) { bw_khz = 125; }
    if (sf < 6U) { sf = 6U; }
    if (sf > 12U) { sf = 12U; }
    const uint32_t t_sym_us =
        (static_cast<uint32_t>(1U) << sf) * 1000U / bw_khz;
    return t_sym_us > 16000U;
}

// RegOcp (0x0B). Mode-agnostic: same register in LoRa and FSK.
// Rev 7 Table 37 p.85 and register map p.109: OcpOn bit 5, OcpTrim bits 4-0.
// Imax = 45 + 5*OcpTrim mA (0-15), or -30 + 10*OcpTrim mA (16-27).
// Reset is 0x2B (OcpOn, OcpTrim 11, Imax 100 mA).
constexpr uint8_t kOcpOnBit = 0x20;
// Plan 3.2d: OcpTrim 17 -> Imax 140 mA, covers typ +20 dBm 120 mA (Table 6
// p.14) plus IDDFS typ 5.8 mA. Not a board measurement; see set_tx_power.
constexpr uint8_t kOcpTrimFor20dBm = 17;
constexpr uint8_t kOcpRegFor20dBm =
    static_cast<uint8_t>(kOcpOnBit | kOcpTrimFor20dBm);  // 0x31

inline constexpr uint16_t ocp_imax_ma(uint8_t ocp_reg) {
    const uint8_t trim = static_cast<uint8_t>(ocp_reg & 0x1F);
    if (trim <= 15U) {
        return static_cast<uint16_t>(45U + (5U * trim));
    }
    if (trim <= 27U) {
        return static_cast<uint16_t>((10U * trim) - 30U);
    }
    return 240;
}

// SX1276 Rev. 4 §4.1.5 p.37: 20-bit two's-complement FreqError sign extension.
inline constexpr int32_t fei_raw_to_signed20(uint8_t msb,
                                             uint8_t mid,
                                             uint8_t lsb) {
    const uint32_t u = (static_cast<uint32_t>(msb & 0x0FU) << 16U)
                     | (static_cast<uint32_t>(mid) << 8U)
                     | static_cast<uint32_t>(lsb);
    return ((u & 0x00080000U) != 0U)
               ? static_cast<int32_t>(u | 0xFFF00000U)
               : static_cast<int32_t>(u);
}

// SX1276 Rev. 4 §4.1.5 p.37: F_Error = (FreqError * 2^24 / 32e6) * (BW_kHz / 500).
// Reduced exact ratio: 2^24 / 32,000,000 = 8192 / 15625.
inline constexpr int32_t fei_error_hz(int32_t fei_raw, uint16_t bw_khz) {
    if (bw_khz == 0U) {
        return 0;
    }
    const int64_t num =
        static_cast<int64_t>(fei_raw) * 8192LL * static_cast<int64_t>(bw_khz);
    constexpr int64_t den = 15625LL * 500LL;
    return static_cast<int32_t>((num >= 0) ? ((num + den / 2) / den)
                                           : ((num - den / 2) / den));
}

// Frequency error in tenths of ppm (e.g. -125 = -12.5 ppm).
inline constexpr int32_t fei_error_ppm_x10(int32_t fei_raw,
                                           uint16_t bw_khz,
                                           uint32_t freq_hz) {
    if ((bw_khz == 0U) || (freq_hz == 0U)) {
        return 0;
    }
    const int64_t num_mhz =
        static_cast<int64_t>(fei_raw) * 8192LL * static_cast<int64_t>(bw_khz) * 1000LL;
    constexpr int64_t den_mhz = 15625LL * 500LL;
    const int64_t f_err_mhz = (num_mhz >= 0) ? ((num_mhz + den_mhz / 2) / den_mhz)
                                             : ((num_mhz - den_mhz / 2) / den_mhz);
    const int64_t num = f_err_mhz * 10000LL;
    const int64_t den = static_cast<int64_t>(freq_hz);
    return static_cast<int32_t>((num >= 0) ? ((num + den / 2) / den)
                                           : ((num - den / 2) / den));
}

} // namespace rfm95w

// ============================================================================
// Boot-time register snapshot (vehicle vs station must match)
// ============================================================================

// Logged by the caller after init. Driver does not print.
struct rfm95w_audit_t {
    uint8_t invert_iq;        // RegInvertIQ (0x33) — expect 0x27 (non-inverted)
    uint8_t modem_config2;    // RegModemConfig2 — bit 2 (RxPayloadCrcOn) must be 1
    uint8_t lna;              // RegLna (0x0C) — written 0x23; compare bits 4:0
    uint8_t modem_config3;    // RegModemConfig3 (0x26) — post-T11 expect 0x04
};

// Expected values (for caller's compare-and-log).
constexpr uint8_t kAuditInvertIqExpected     = 0x27;
constexpr uint8_t kAuditModemCfg2CrcBitMask  = 0x04;   // RxPayloadCrcOn
constexpr uint8_t kAuditLnaExpected          = 0x23;  // written value
constexpr uint8_t kAuditModemCfg3Expected    = 0x04;

// ============================================================================
// TX Poll Result (non-blocking send)
// ============================================================================

enum class TxPollResult : uint8_t {
    kBusy    = 0,   // TX still in progress
    kDone    = 1,   // TX complete (TxDone IRQ flag set)
    kTimeout = 2,   // TX exceeded expected airtime (150ms)
};

// ============================================================================
// Device Handle
// ============================================================================

// One LoRa modem setting held for a half-duplex direction (3.3 step 1).
// bw is the SX1276 RegModemConfig1 BW field (kBw125 / kBw250 / kBw500).
struct rfm95w_modem_set {
    uint8_t bw;
    uint8_t sf;
    uint8_t cr;
    int8_t  power_dbm;
    bool    held;
    // Semtech SX1276/77/78 Errata Note Rev 1 §2.1. Stored in each hold and
    // written at every TX/RX switch. Bandwidth dependence is Buzz's room
    // note (2026-11-29): at 862-1020 MHz, BW500 uses 0x36=0x02, 0x3A=0x64;
    // any other BW uses 0x36=0x03.
    uint8_t errata_0x36;
    uint8_t errata_0x3A;  // written only when errata_0x36 == 0x02
};

struct rfm95w_t {
    uint8_t  cs_pin;
    uint8_t  rst_pin;
    uint8_t  irq_pin;        // DIO0
    bool     initialized;
    uint8_t  mode;           // Current operating mode
    int16_t  last_rssi;      // RSSI of last received packet (dBm)
    int8_t   last_snr;       // SNR of last received packet (dB)
    // Last RxDone with PayloadCrcErr (FSK open item C). Packet RSSI/SNR
    // registers read on the CRC-error path; last_rssi/last_snr do not
    // change there (they stay good-packet only).
    bool     last_crc_err;   // Last rfm95w_recv saw PayloadCrcErr
    int16_t  crc_err_rssi;   // Packet RSSI of that packet (dBm)
    int8_t   crc_err_snr;    // Packet SNR of that packet (dB)
    uint64_t tx_start_us;    // Timestamp of send_start() for timeout
    uint32_t tx_timeout_us;  // Abort threshold for TX polling. Scales with
                             // SF/BW/payload via rfm95w_set_tx_timeout_us().
                             // Default kTxTimeoutUs until configured.
#if defined(ROCKETCHIP_DEV_MODE)
    bool force_tx_timeout;   // One poll takes the timeout branch, then clears.
#endif
    bool     tx_power_allow_20; // +20 dBm PA_DAC opt-in. Off unless set.
    bool     reg_write_ok;      // false after a register read-back mismatch
    bool     chip_present;      // RegVersion was 0x12 on the last init
    // 211.1-B-4 §3.2 control variables from the MAC (3.1 top edge).
    // rfm95w_init does not reset them: they belong to the MAC, not the chip.
    rc::radio_top::Controls top;
    // Chip receive counters, RegRxHeaderCnt (0x14/0x15) and RegRxPacketCnt
    // (0x16/0x17), LoRa mode. Rev. 4 p.111: counts since the last transition
    // into Rx mode, reset in Sleep. The driver folds the change since the
    // last read into *_pending before every mode change out of RX Continuous
    // (send, retune via Standby, Sleep) and takes a new base right after
    // entering RX Continuous, so no change of mode loses a count.
    // rfm95w_read_modem_sample hands the pending counts on and clears them.
    // rfm95w_init does not clear *_pending (TX-fail reinit keeps them).
    uint16_t rx_hdr_base;
    uint16_t rx_pkt_base;
    uint32_t rx_hdr_pending;
    uint32_t rx_pkt_pending;
    // 3.3 step 1: RX and TX modem settings are held separately. The chip
    // can store only one set; start_rx / send_start write the matching hold.
    rfm95w_modem_set rx_set;
    rfm95w_modem_set tx_set;
    rfm95w_modem_set chip_set;
    // E63/E64: pending RX set only. Not written at turnaround. Both
    // active holds switch when apply_modem_config runs (the echo).
    rfm95w_modem_set pending_rx_set;
    bool pending_rx_valid;
    // Last frequency programmed (write_frf). 0: use the build default.
    uint32_t freq_hz;
    // Last valid LoRa RX RegFei (0x28-0x2A) reading.
    int32_t  last_fei_raw;
    bool     last_fei_valid;
};

// ============================================================================
// Public API
// ============================================================================

// Performs hardware reset, checks RegVersion (0x12 expected), configures
// LoRa SF7 / BW125 / CR 4/5 / +15 dBm PA_BOOST. Freq/power: RF_COMPLIANCE.md.
// If the FeatherWing is not stacked (RegVersion != 0x12), returns false,
// chip_present is false, and the caller logs 'not detected' (Council #3:
// optional peripheral). If version matches but a checked register write
// does not read back (masked compare), returns false, chip_present is
// true, and the driver logs 'RADIO: config read-back failed'.
bool rfm95w_init(rfm95w_t* dev, uint8_t cs, uint8_t rst, uint8_t irq);

// GDB-callable diagnostic helper (IVP-132a.4 re-eval). Reads RegVersion
// over SPI using the given CS pin. Returns 0x12 if an SX1276 is
// physically present and responding; 0x00 or 0xFF if SPI line is dead
// or no chip present. Does NOT require rfm95w_init() to have been
// called first — uses the raw SPI bus.
// Use from GDB as the T=0 precondition "is the radio physically
// reachable" check:
// (gdb) call rfm95w_read_version(10)  // Fruit Jam CS pin
uint8_t rfm95w_read_version(uint8_t cs);

// Reads RegInvertIQ, RegModemConfig2, RegLna, RegModemConfig3 over SPI and
// returns their values in audit. Caller is expected to log them and
// compare against kAudit*Expected constants. Driver stays stdio-free.
// Call after rfm95w_init(). If the radio is absent, values will be 0x00 or
// 0xFF — caller should skip the comparison when radio is not initialized.
void rfm95w_read_audit(rfm95w_t* dev, rfm95w_audit_t* audit);

// ============================================================================
// Non-Blocking TX API
//
// Split start + poll for use inside AO handlers where blocking for 50-150ms
// causes QP/C queue overflow (LL Entry 32).
//
// Usage:
//   if (rfm95w_send_start(dev, data, len)) {
//       // ... on subsequent ticks:
//       TxPollResult r = rfm95w_send_poll(dev);
//       if (r == TxPollResult::kDone)    { /* success */ }
//       if (r == TxPollResult::kTimeout) { /* handle failure */ }
//   }
// ============================================================================

// Writes payload to FIFO, sets TX mode, returns immediately (~200µs).
// Call rfm95w_send_poll() on subsequent ticks to check completion.
bool rfm95w_send_start(rfm95w_t* dev, const uint8_t* data, uint8_t len);

// Reads RegIrqFlags register (latched, not GPIO DIO0 — Council C3-R3).
// Returns kBusy until TxDone flag sets, or kTimeout after 150ms.
// On kDone/kTimeout: clears IRQ flags, restores Standby mode.
TxPollResult rfm95w_send_poll(rfm95w_t* dev);

// Reads payload from FIFO, records RSSI and SNR.
uint8_t rfm95w_recv(rfm95w_t* dev, uint8_t* buf, uint8_t max_len);

// RxDone. Reads RegIrqFlags. board::kRadioTrustDio0 reads GPIO DIO0.
bool rfm95w_available(rfm95w_t* dev);

// Poll DIO0 (GPIO). Not an ISR.
bool rfm95w_poll_irq(rfm95w_t* dev);

// 64-bit Frf so 915 MHz does not overflow.
bool rfm95w_set_frequency(rfm95w_t* dev, uint32_t freq_hz);

// PA_BOOST continuous range is +2 to +17 dBm (SX1276 datasheet §5.4.2).
// Pout = OutputPower + 2 with RegPaDac 0x84.
// +20 dBm is RegPaDac 0x87 and OutputPower = 15 (§5.4.3).
// Default cap is +17 dBm. RC_RFM95_ALLOW_20DBM raises the init opt-in.
inline constexpr int8_t kRfm95TxPowerMinDbm = 2;
inline constexpr int8_t kRfm95TxPowerContinuousMaxDbm = 17;
inline constexpr int8_t kRfm95TxPowerPeakMaxDbm = 20;
inline constexpr uint8_t kRfm95PaDacNormal = 0x84;
inline constexpr uint8_t kRfm95PaDacHigh = 0x87;
inline constexpr uint8_t kRfm95PaSelectBoost = 0x80;
inline constexpr uint8_t kRfm95PaMaxPower7 = 0x70;
inline constexpr int8_t kRfm95PaOffsetNormal = 2;
inline constexpr int8_t kRfm95PaOffsetHigh = 5;

#if defined(RC_RFM95_ALLOW_20DBM)
inline constexpr bool kRfm95Allow20DbmDefault = true;
#else
inline constexpr bool kRfm95Allow20DbmDefault = false;
#endif

static_assert((kRfm95PaDacNormal & 0x07) == 0x04, "default PaDac field");
static_assert((kRfm95PaDacHigh & 0x07) == 0x07, "+20 PaDac field");
static_assert(kRfm95PaOffsetNormal == 2, "default PaDac dBm offset");
static_assert(kRfm95PaOffsetHigh == 5, "datasheet +20 dBm offset");
static_assert(kRfm95TxPowerContinuousMaxDbm == 17, "continuous PA_BOOST cap");
static_assert(kRfm95TxPowerPeakMaxDbm == 20, "PA_DAC peak");

// Register bytes for one rfm95w_set_tx_power call. No SPI.
struct rfm95w_tx_power_prog {
    int8_t requested_dbm;
    int8_t applied_dbm;
    bool clamped;             // True when requested_dbm is above the cap.
    uint8_t pa_dac;
    uint8_t pa_config;
};

inline rfm95w_tx_power_prog rfm95w_plan_tx_power(int8_t requested_dbm,
                                                 bool allow_20) {
    const int8_t cap = allow_20 ? kRfm95TxPowerPeakMaxDbm
                                : kRfm95TxPowerContinuousMaxDbm;
    int8_t applied = requested_dbm;
    if (applied < kRfm95TxPowerMinDbm) {
        applied = kRfm95TxPowerMinDbm;
    }
    bool clamped = requested_dbm > cap;
    if (applied > cap) {
        applied = cap;
    }
    // 18 and 19 have no PA code. Rev. 4 p.105: 0x87 is +20 dBm
    // only when OutputPower is 15. Step those requests to +17 dBm.
    if ((applied == 18) || (applied == 19)) {
        applied = kRfm95TxPowerContinuousMaxDbm;
        clamped = true;
    }

    rfm95w_tx_power_prog prog{};
    prog.requested_dbm = requested_dbm;
    prog.applied_dbm = applied;
    prog.clamped = clamped;
    if (applied == kRfm95TxPowerPeakMaxDbm) {
        prog.pa_dac = kRfm95PaDacHigh;
        prog.pa_config = static_cast<uint8_t>(
            kRfm95PaSelectBoost | kRfm95PaMaxPower7 | 0x0F);
    } else {
        prog.pa_dac = kRfm95PaDacNormal;
        const int8_t out = static_cast<int8_t>(applied - kRfm95PaOffsetNormal);
        prog.pa_config = static_cast<uint8_t>(
            kRfm95PaSelectBoost | kRfm95PaMaxPower7 |
            static_cast<uint8_t>(out));
    }
    return prog;
}

// Writes RegPaDac then RegPaConfig on PA_BOOST.
// Cap is +17 dBm unless dev->tx_power_allow_20 is true. Then the cap is +20 dBm.
// A request above +17 dBm does not by itself select +20 dBm.
// 18 dBm and 19 dBm step to +17 dBm. Only +20 dBm uses RegPaDac 0x87.
// A request above the cap is clamped and logged.
// A request below +2 dBm is raised to +2 dBm. That raise is quiet.
// Returns the dBm written, or -1 if a register write did not read back.
// Writes RegOcp (0x0B) to OcpTrim 17, OcpOn (0x31, Imax 140 mA) for the
// highest PA_BOOST power. SX1276 Rev 7 §3.4.2 / Table 37 p.85, register
// map p.109: set OcpTrim for the highest power. Typ +20 dBm is 120 mA
// (Table 6 p.14); Imax is PA-only, so Imax 140 mA covers 120 mA + typ
// IDDFS 5.8 mA with margin. Plan 3.2d value, not a Nathan decision.
// Board note (Goddard 2026-11-29): #3231 Feather 3.3 V is 500 mA peak;
// #3072 Vin is specified to supply 150 mA. Neither is a measured board
// current. Whether the reset 100 mA limit was clipping is still unmeasured.
int8_t rfm95w_set_tx_power(rfm95w_t* dev, int8_t dbm);

// Arms or clears the +20 dBm opt-in. Does not write the PA registers.
// The next rfm95w_set_tx_power call uses the flag.
// RC_RFM95_ALLOW_20DBM sets the flag in rfm95w_init.
// +20 dBm requires the caller to keep duty cycle <= 1% and VSWR <= 3:1
// (SX1276 Rev 7 §3.4.3 p.84 Table 35). This driver does not enforce that.
void rfm95w_set_tx_high_power(rfm95w_t* dev, bool enable);

// RegPaConfig + RegPaDac -> dBm. No SPI. PaDac is bits 2-0 (mask 0x07).
// PA_BOOST (bit 0x80) clear -> -1 (unread).
// Rev. 4 Table 33 p.83: PaDac 0x04, dBm = OutputPower + 2.
// Rev. 4 p.105: PaDac 0x07 and OutputPower 15 -> 20 dBm.
// Any other PaDac, or PaDac 0x07 with OutputPower != 15 -> -2 (unverified).
inline int8_t rfm95w_decode_tx_power_dbm(uint8_t pa_config, uint8_t pa_dac) {
    constexpr uint8_t kBoostBit = 0x80;
    constexpr uint8_t kDacMask = 0x07;
    constexpr uint8_t kDacDefault = 0x04;
    constexpr uint8_t kDac20 = 0x07;
    constexpr uint8_t kOutMask = 0x0F;
    constexpr uint8_t kOut20 = 0x0F;
    constexpr int8_t kOffsetDefault = 2;

    if ((pa_config & kBoostBit) == 0U) {
        return -1;
    }
    const uint8_t dac = static_cast<uint8_t>(pa_dac & kDacMask);
    const uint8_t out = static_cast<uint8_t>(pa_config & kOutMask);
    if (dac == kDacDefault) {
        return static_cast<int8_t>(static_cast<int>(out) + kOffsetDefault);
    }
    if ((dac == kDac20) && (out == kOut20)) {
        return 20;
    }
    return -2;
}

// Read RegPaConfig and RegPaDac on the radio HW, then decode. SPI is in the .cpp.
int8_t rfm95w_read_tx_power_dbm(const rfm95w_t* dev);

// Read RegOcp (0x0B). No decode. Use rfm95w::ocp_imax_ma for Imax.
uint8_t rfm95w_read_ocp_reg(const rfm95w_t* dev);

// True if the last public write API had every checked register read back.
bool rfm95w_reg_writes_ok(const rfm95w_t* dev);

// True if the last rfm95w_init saw RegVersion 0x12. Independent of
// whether later config writes read back. Detection stays on 0x42 only.
bool rfm95w_chip_present(const rfm95w_t* dev);

// RSSI in dBm (negative value, e.g., -80)
int16_t rfm95w_rssi(const rfm95w_t* dev);

// Carrier frequency the driver sets at init (Hz). Build-time value:
// CMake RC_RADIO_FREQ_HZ (default 915000000).
uint32_t rfm95w_carrier_hz();

// Modifies RegModemConfig1[7:4]. Must be called while in Standby or Sleep.
// Both TX and RX must use the same bandwidth to communicate.
bool rfm95w_set_bandwidth(rfm95w_t* dev, uint8_t bw);

// Modifies RegModemConfig2[7:4]. Must be called while in Standby or Sleep.
// Both TX and RX must use the same SF to communicate.
bool rfm95w_set_spreading_factor(rfm95w_t* dev, uint8_t sf);

// Modifies RegModemConfig1[3:1]. Must be called while in Standby or Sleep.
bool rfm95w_set_coding_rate(rfm95w_t* dev, uint8_t cr);

// R-35: writes BW, SF, CR, LDRO, then TX power and RegOcp (power last).
// SX1276 Rev 7: config writes need Sleep, Standby or FSTX (same rule as
// Rev. 4 p.38; R-35). From RX Continuous this goes to Standby first and
// starts RX Continuous again after the writes. From Sleep or Standby the
// mode does not change (boot, reinit, after TxDone). TX mode is not
// changed: callers defer while TX is active.
// Returns the dBm written, or -1 if a register write did not read back.
// Hold the active RX or TX settings without writing the chip. The next
// start_rx / send_start writes the matching active hold. E63/E64 use
// rfm95w_stage_pending_rx_settings instead, so turnaround still writes
// the old RX set until the echo applies both holds.
void rfm95w_hold_rx_settings(rfm95w_t* dev, uint8_t bw, uint8_t sf,
                             uint8_t cr, int8_t power_dbm);
void rfm95w_hold_tx_settings(rfm95w_t* dev, uint8_t bw, uint8_t sf,
                             uint8_t cr, int8_t power_dbm);
// E63/E64: store a pending RX set only. Does not change the active RX
// hold or the chip. Cleared when apply_modem_config seeds both holds.
void rfm95w_stage_pending_rx_settings(rfm95w_t* dev, uint8_t bw, uint8_t sf,
                                      uint8_t cr, int8_t power_dbm);
const rfm95w_modem_set* rfm95w_rx_settings(const rfm95w_t* dev);
const rfm95w_modem_set* rfm95w_tx_settings(const rfm95w_t* dev);
const rfm95w_modem_set* rfm95w_chip_settings(const rfm95w_t* dev);
const rfm95w_modem_set* rfm95w_pending_rx_settings(const rfm95w_t* dev);
bool rfm95w_pending_rx_valid(const rfm95w_t* dev);
bool rfm95w_rx_write_pending(const rfm95w_t* dev);
bool rfm95w_tx_write_pending(const rfm95w_t* dev);

int8_t rfm95w_apply_modem_config(rfm95w_t* dev, uint8_t bw, uint8_t sf,
                                 uint8_t cr, int8_t power_dbm);

// Caller sets ~2× max packet airtime at current {SF, BW, CR, payload}.
void rfm95w_set_tx_timeout_us(rfm95w_t* dev, uint32_t timeout_us);

// Implements SX1276 Rev 7 §4.1.1.6 p.31: T_preamble + T_payload.
// Returns microseconds. Explicit header, CRC on, 8-symbol preamble.
// cr is the denominator (5 = 4/5 ... 8 = 4/8). LDRO (DE) is taken from
// T_sym > 16 ms (same rule as ldro_required). LoRa-only.
// Defined in rfm95w_airtime.cpp (no SPI or SDK calls; host tests link it).
uint32_t rfm95w_airtime_us(uint8_t sf, uint16_t bw_khz, uint8_t payload_bytes,
                           uint8_t cr = 5);

bool rfm95w_start_rx(rfm95w_t* dev);

// ============================================================================
// Top edge, 211.1-B-4 §3.2 (item 3 phase 3.1)
// ============================================================================

// The four control variables down from the MAC. Each call stores one
// variable; no SPI. Returns false when the new combination is the Table 3-2
// carrier-only state, which LoRa cannot radiate (C6). The value is stored
// either way, so the tables below still report the book state.
bool rfm95w_set_mode(rfm95w_t* dev, rc::radio_top::Mode mode);
bool rfm95w_set_duplex(rfm95w_t* dev, rc::radio_top::Duplex duplex);
bool rfm95w_set_transmit(rfm95w_t* dev, bool transmit);
bool rfm95w_set_modulation(rfm95w_t* dev, bool modulation);

// Table 3-3 receiver state from the stored controls. No SPI.
bool rfm95w_receiver_on(const rfm95w_t* dev);
// W4. Takes the chip out of RX Continuous into Standby (receiver off,
// 211.1-B-4 Table 3-3, §3.2.3.1). The caller reads out any frame whose
// RxDone is already set first: Standby abandons a frame still coming in.
// True when the chip is now out of RX (or was not in RX).
bool rfm95w_receiver_off(rfm95w_t* dev);
// Table 3-2: true when the transmitter is on (modulated, or carrier-only,
// which LoRa runs as on with no frame, C6). No SPI.
bool rfm95w_transmitter_on(const rfm95w_t* dev);

// One poll of the receiver, mapped onto the modem-neutral ModemSample (the
// FSK seam; mapping table in rocketchip/radio_top_edge.h). LoRa:
//   carrier_seen  RegModemStat (0x18) bit 0 'signal detected'     (C2)
//   lock_seen     RegModemStat bit 1 'signal synchronized'        (C3)
//   header_seen   RegIrqFlags (0x12) ValidHeader (0x10)  (C3 fallback)
//   header_count, packet_count: RegRxHeaderCnt / RegRxPacketCnt change
//                 since the last call, with any counts folded before a
//                 mode change. The pending counts are cleared.
// A set ValidHeader flag is cleared (write 1 to that bit only), so each
// header is seen once and RxDone is left for rfm95w_recv. If RxDone is
// already set, ValidHeader is not cleared: that write lost RxDone on the
// bench, and rfm95w_recv clears both flags. Clearing the flag
// does not touch RegRxHeaderCnt, so header_count still counts a header that
// fell between two polls. packet_ok is always false here: the frame path
// reports a received packet. Returns an empty sample, with no SPI, when the
// radio is not initialized.
// FSK (comment only, not built): carrier_seen = RegIrqFlags1 (0x3E)
// PreambleDetect (0x02), lock_seen = RegIrqFlags1 SyncAddressMatch (0x01).
rc::radio_top::ModemSample rfm95w_read_modem_sample(rfm95w_t* dev);

#endif // ROCKETCHIP_RFM95W_H
