// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// SX1276 Rev. 4/7 Register Map, Status Codes, OEM Bounds, and Pure Math.
// Header-only (zero SPI/GPIO/SDK dependencies).

#ifndef ROCKETCHIP_DRIVERS_SX1276_REGS_H
#define ROCKETCHIP_DRIVERS_SX1276_REGS_H

#include <stdbool.h>
#include <stdint.h>

#include "rocketchip/radio_config_table.h"

enum class Sx1276Status : uint8_t {
    kOk = 0,
    kErrInvalidArg,
    kErrNotInit,
    kErrSpiVerify,
    kErrDutyCycleLimit,
    kErrTable7Bounds,
    kErrRegulatoryLocked,
    kErrBusy,
    kErrTimeout,
};

enum class Sx1276Modem : uint8_t {
    kLoRa = 0,
    kFsk = 1,
};

enum class Sx1276TxPollResult : uint8_t {
    kBusy = 0,
    kDone = 1,
    kTimeout = 2,
};

namespace sx1276 {
namespace reg {
    // Common registers (shared across LoRa and FSK/OOK maps)
    constexpr uint8_t kFifo                 = 0x00;
    constexpr uint8_t kOpMode               = 0x01;
    constexpr uint8_t kFrMsb                = 0x06;
    constexpr uint8_t kFrMid                = 0x07;
    constexpr uint8_t kFrLsb                = 0x08;
    constexpr uint8_t kPaConfig             = 0x09;
    constexpr uint8_t kPaRamp               = 0x0A;
    constexpr uint8_t kOcp                  = 0x0B;
    constexpr uint8_t kLna                  = 0x0C;
    constexpr uint8_t kDioMapping1          = 0x40;
    constexpr uint8_t kDioMapping2          = 0x41;
    constexpr uint8_t kVersion              = 0x42;
    constexpr uint8_t kPaDac                = 0x4D;

    // LoRa page registers
    constexpr uint8_t kFifoAddrPtr          = 0x0D;
    constexpr uint8_t kFifoTxBase           = 0x0E;
    constexpr uint8_t kFifoRxBase           = 0x0F;
    constexpr uint8_t kFifoRxCurrent        = 0x10;
    constexpr uint8_t kIrqFlagsMask         = 0x11;
    constexpr uint8_t kIrqFlags             = 0x12;
    constexpr uint8_t kRxNbBytes            = 0x13;
    constexpr uint8_t kRxHeaderCntMsb       = 0x14;
    constexpr uint8_t kRxHeaderCntLsb       = 0x15;
    constexpr uint8_t kRxPacketCntMsb       = 0x16;
    constexpr uint8_t kRxPacketCntLsb       = 0x17;
    constexpr uint8_t kModemStat            = 0x18;
    constexpr uint8_t kPktSnrValue          = 0x19;
    constexpr uint8_t kPktRssiValue         = 0x1A;
    constexpr uint8_t kModemConfig1         = 0x1D;
    constexpr uint8_t kModemConfig2         = 0x1E;
    constexpr uint8_t kPreambleMsb          = 0x20;
    constexpr uint8_t kPreambleLsb          = 0x21;
    constexpr uint8_t kPayloadLength        = 0x22;
    constexpr uint8_t kModemConfig3         = 0x26;
    constexpr uint8_t kFeiMsb               = 0x28;
    constexpr uint8_t kFeiMid               = 0x29;
    constexpr uint8_t kFeiLsb               = 0x2A;
    constexpr uint8_t kErrataIfFreq1        = 0x2F;
    constexpr uint8_t kErrataIfFreq2Spur    = 0x30;
    constexpr uint8_t kDetectOptimize       = 0x31;
    constexpr uint8_t kInvertIQ             = 0x33;
    constexpr uint8_t kErrataDetectOptimize = 0x36;
    constexpr uint8_t kSyncWord             = 0x39;
    constexpr uint8_t kErrataIfFreq2        = 0x3A;

    // FSK/OOK page registers
    constexpr uint8_t kBitrateMsb           = 0x02;
    constexpr uint8_t kBitrateLsb           = 0x03;
    constexpr uint8_t kFdevMsb              = 0x04;
    constexpr uint8_t kFdevLsb              = 0x05;
    constexpr uint8_t kRxConfig             = 0x0D;
    constexpr uint8_t kRssiConfig           = 0x0E;
    constexpr uint8_t kRssiThresh           = 0x10;
    constexpr uint8_t kRssiValue            = 0x11;
    constexpr uint8_t kRxBw                 = 0x12;
    constexpr uint8_t kAfcBw                = 0x13;
    constexpr uint8_t kOokPeak              = 0x14;
    constexpr uint8_t kAfcFei               = 0x1A;
    constexpr uint8_t kAfcMsb               = 0x1B;
    constexpr uint8_t kAfcLsb               = 0x1C;
    constexpr uint8_t kFskFeiMsb            = 0x1D;
    constexpr uint8_t kFskFeiLsb            = 0x1E;
    constexpr uint8_t kPreambleDetect       = 0x1F;
    constexpr uint8_t kPacketConfig1        = 0x30;
    constexpr uint8_t kPacketConfig2        = 0x31;
    constexpr uint8_t kImageCal             = 0x3B;
    constexpr uint8_t kIrqFlags1            = 0x3E;
    constexpr uint8_t kIrqFlags2            = 0x3F;
}  // namespace reg

namespace mode {
    constexpr uint8_t kSleep        = 0x00;
    constexpr uint8_t kStandby      = 0x01;
    constexpr uint8_t kFsTx         = 0x02;
    constexpr uint8_t kTx           = 0x03;
    constexpr uint8_t kFsRx         = 0x04;
    constexpr uint8_t kRxContinuous = 0x05;
    constexpr uint8_t kRxSingle     = 0x06;
}  // namespace mode

constexpr uint8_t kLoRaMode      = 0x80;
constexpr uint8_t kFskMode       = 0x00;
constexpr uint8_t kOokModulation = 0x20;
constexpr uint8_t kModeMask      = 0x07;

namespace lora_irq {
    constexpr uint8_t kRxTimeout     = 0x80;
    constexpr uint8_t kRxDone        = 0x40;
    constexpr uint8_t kPayloadCrcErr = 0x20;
    constexpr uint8_t kValidHeader   = 0x10;
    constexpr uint8_t kTxDone        = 0x08;
    constexpr uint8_t kCadDone       = 0x04;
    constexpr uint8_t kAll           = 0xFF;
}  // namespace lora_irq

namespace fsk_irq1 {
    constexpr uint8_t kModeReady        = 0x80;
    constexpr uint8_t kRxReady          = 0x40;
    constexpr uint8_t kTxReady          = 0x20;
    constexpr uint8_t kPllLock          = 0x10;
    constexpr uint8_t kRssi             = 0x08;
    constexpr uint8_t kTimeout          = 0x04;
    constexpr uint8_t kPreambleDetect   = 0x02;
    constexpr uint8_t kSyncAddressMatch = 0x01;
}  // namespace fsk_irq1

namespace modem_stat {
    constexpr uint8_t kSignalDetected     = 0x01;
    constexpr uint8_t kSignalSynchronized = 0x02;
}  // namespace modem_stat

// Hardware constants
constexpr uint64_t kFxoscHz              = 32000000ULL;
constexpr uint32_t kFreqRegShift         = 19U;
constexpr uint8_t kVersionExpected       = 0x12U;
constexpr uint8_t kLnaReadbackMask       = 0x1FU;
constexpr uint8_t kDetectOptimizeAutoIfBit = 0x80U;

// OCP & PA constants (SX1276 Rev. 7 §3.4.2 / §5.4.2 / §5.4.3 / Table 37)
constexpr uint8_t kOcpOnBit              = 0x20U;
constexpr uint8_t kOcpTrimFor20dBm       = 17U;
constexpr uint8_t kOcpRegFor20dBm        = static_cast<uint8_t>(kOcpOnBit | kOcpTrimFor20dBm);  // 0x31 (140 mA)
constexpr int8_t kTxPowerMinDbm          = 2;
constexpr int8_t kTxPowerContinuousMaxDbm = 17;
constexpr int8_t kTxPowerPeakMaxDbm      = 20;
constexpr uint8_t kPaDacNormal           = 0x84U;
constexpr uint8_t kPaDacHigh             = 0x87U;
constexpr uint8_t kPaSelectBoost         = 0x80U;
constexpr uint8_t kPaMaxPower7           = 0x70U;
constexpr int8_t kPaOffsetNormal         = 2;
constexpr int8_t kPaOffsetHigh           = 5;

#if defined(RC_SX1276_ALLOW_20DBM) || defined(RC_RFM95_ALLOW_20DBM)
inline constexpr bool kSx1276Allow20DbmDefault = true;
#else
inline constexpr bool kSx1276Allow20DbmDefault = false;
#endif

// Unconditional OEM continuous/packet TX safety bounds (§3.5, K1.2)
constexpr uint64_t kHardCeilingLoPowerUs  = 10000000ULL;  // 10.0 s for <= +17 dBm
constexpr uint64_t kHardCeilingHiPowerUs  = 100000ULL;    // 100 ms for +20 dBm
constexpr uint64_t kMinTxTurnUs           = 1000ULL;
constexpr int8_t kHiPowerThresholdDbm     = 17;
constexpr uint64_t kHiPowerCooldownMult   = 99ULL;        // 1% max duty cycle at +20 dBm

// Strict §3.6(1) Part 15 narrowband FSK guard (no Part 97 unlock compiled in)
constexpr int8_t kPart15FskMaxPowerDbm    = 2;

// FSK DS Table 7 & 915 MHz RegImageCal constants
constexpr uint32_t kFskBitrateMinBps      = 1200U;
constexpr uint32_t kFskBitrateMaxBps      = 300000U;
constexpr uint32_t kFskTable7MaxSumHz     = 250000U;      // FDA + BRF/2 <= 250 kHz
constexpr uint8_t kImageCalStartCmd       = 0x41U;        // TempMonitorOff=1, AutoImageCalOn=0
constexpr uint8_t kImageCalRunningMask    = 0x20U;

// LoRa operational constants & per-modem V-3 Maximum_Frame_Length (DLL-167)
constexpr uint8_t kLoRaMaxPayload         = 128U;
constexpr uint8_t kLoRaChipMaxPayload     = 255U;
constexpr uint16_t kLoRaMaxV3FrameLen     = 248U;   // 255 B PLTU - 7 B ASM/CRC32
constexpr uint16_t kFskMaxV3FrameLen      = 2048U;  // 2055 B PLTU
constexpr uint32_t kDefaultLoRaTxTimeoutUs = 150000U;

inline constexpr uint16_t max_frame_length_for_modem(Sx1276Modem modem) {
    return (modem == Sx1276Modem::kFsk) ? kFskMaxV3FrameLen : kLoRaMaxV3FrameLen;
}
constexpr uint8_t kLoRaBw125              = 0x07U;
constexpr uint8_t kLoRaBw250              = 0x08U;
constexpr uint8_t kLoRaBw500              = 0x09U;

// Boot-time LoRa register audit constants
constexpr uint8_t kAuditInvertIqExpected    = 0x27U;
constexpr uint8_t kAuditModemCfg2CrcBitMask = 0x04U;
constexpr uint8_t kAuditLnaExpected         = 0x23U;
constexpr uint8_t kAuditModemCfg3Expected   = 0x04U;

struct TxPowerPlan {
    int8_t requested_dbm;
    int8_t applied_dbm;
    bool clamped;
    uint8_t pa_dac;
    uint8_t pa_config;
};

inline constexpr uint16_t bw_reg_to_khz(uint8_t bw_reg) {
    if (bw_reg == kLoRaBw500) {
        return 500U;
    }
    if (bw_reg == kLoRaBw250) {
        return 250U;
    }
    return 125U;
}

inline constexpr bool ldro_required(uint8_t sf, uint16_t bw_khz) {
    if (bw_khz == 0U) {
        bw_khz = 125U;
    }
    if (sf < 6U) {
        sf = 6U;
    }
    if (sf > 12U) {
        sf = 12U;
    }
    const uint32_t t_sym_us = (static_cast<uint32_t>(1U) << sf) * 1000U / bw_khz;
    return t_sym_us > 16000U;
}

inline constexpr uint16_t ocp_imax_ma(uint8_t ocp_reg) {
    const uint8_t trim = static_cast<uint8_t>(ocp_reg & 0x1FU);
    if (trim <= 15U) {
        return static_cast<uint16_t>(45U + (5U * trim));
    }
    if (trim <= 27U) {
        return static_cast<uint16_t>((10U * trim) - 30U);
    }
    return 240U;
}

inline constexpr uint32_t frf_from_hz(uint32_t freq_hz) {
    return static_cast<uint32_t>((static_cast<uint64_t>(freq_hz) << kFreqRegShift) /
                                 kFxoscHz);
}

inline constexpr int32_t fei_raw_to_signed20(uint8_t msb, uint8_t mid, uint8_t lsb) {
    const uint32_t u = (static_cast<uint32_t>(msb & 0x0FU) << 16U) |
                       (static_cast<uint32_t>(mid) << 8U) |
                       static_cast<uint32_t>(lsb);
    return ((u & 0x00080000U) != 0U)
        ? static_cast<int32_t>(u | 0xFFF00000U)
        : static_cast<int32_t>(u);
}

inline constexpr int32_t fei_error_hz(int32_t fei_raw, uint16_t bw_khz) {
    if (bw_khz == 0U) {
        return 0;
    }
    const int64_t num =
        static_cast<int64_t>(fei_raw) * 8192LL * static_cast<int64_t>(bw_khz);
    constexpr int64_t kDen = 15625LL * 500LL;
    return static_cast<int32_t>((num >= 0) ? ((num + kDen / 2) / kDen)
                                           : ((num - kDen / 2) / kDen));
}

inline constexpr int32_t fei_error_ppm_x10(int32_t fei_raw, uint16_t bw_khz,
                                           uint32_t freq_hz) {
    if ((bw_khz == 0U) || (freq_hz == 0U)) {
        return 0;
    }
    const int64_t num_mhz =
        static_cast<int64_t>(fei_raw) * 8192LL * static_cast<int64_t>(bw_khz) * 1000LL;
    constexpr int64_t kDenMhz = 15625LL * 500LL;
    const int64_t f_err_mhz = (num_mhz >= 0)
        ? ((num_mhz + kDenMhz / 2) / kDenMhz)
        : ((num_mhz - kDenMhz / 2) / kDenMhz);
    const int64_t num = f_err_mhz * 10000LL;
    const int64_t den = static_cast<int64_t>(freq_hz);
    return static_cast<int32_t>((num >= 0) ? ((num + den / 2) / den)
                                           : ((num - den / 2) / den));
}

inline constexpr int32_t fsk_fei_error_hz(int16_t fei_raw) {
    // SX1276 DS Rev. 4 §4.2.5 / §3.1 Fstep = 32e6 / 2^19 = 15625 / 256 Hz
    const int64_t num = static_cast<int64_t>(fei_raw) * 15625LL;
    constexpr int64_t kDen = 256LL;
    return static_cast<int32_t>((num >= 0) ? ((num + kDen / 2) / kDen)
                                           : ((num - kDen / 2) / kDen));
}

inline constexpr bool fsk_table7_valid(uint32_t bitrate_bps, uint32_t fdev_hz) {
    if ((bitrate_bps < kFskBitrateMinBps) || (bitrate_bps > kFskBitrateMaxBps)) {
        return false;
    }
    return (static_cast<uint64_t>(fdev_hz) +
            (static_cast<uint64_t>(bitrate_bps) / 2ULL)) <=
           static_cast<uint64_t>(kFskTable7MaxSumHz);
}

inline constexpr uint64_t hard_ceiling_us(int8_t power_dbm) {
    return (power_dbm <= kHiPowerThresholdDbm)
        ? kHardCeilingLoPowerUs
        : kHardCeilingHiPowerUs;
}

inline constexpr uint64_t clamp_tx_duration_us(uint64_t planned_us, int8_t power_dbm) {
    const uint64_t ceil_us = hard_ceiling_us(power_dbm);
    if (planned_us < kMinTxTurnUs) {
        return kMinTxTurnUs;
    }
    if (planned_us > ceil_us) {
        return ceil_us;
    }
    return planned_us;
}

inline constexpr uint64_t hi_power_cooldown_us(uint64_t actual_tx_us, int8_t power_dbm) {
    return (power_dbm > kHiPowerThresholdDbm)
        ? (kHiPowerCooldownMult * actual_tx_us)
        : 0ULL;
}

inline constexpr TxPowerPlan plan_tx_power(int8_t requested_dbm, bool allow_20dbm) {
    const int8_t cap = allow_20dbm ? kTxPowerPeakMaxDbm : kTxPowerContinuousMaxDbm;
    int8_t applied = requested_dbm;
    if (applied < kTxPowerMinDbm) {
        applied = kTxPowerMinDbm;
    }
    bool clamped = requested_dbm > cap;
    if (applied > cap) {
        applied = cap;
    }
    if ((applied == 18) || (applied == 19)) {
        applied = kTxPowerContinuousMaxDbm;
        clamped = true;
    }

    TxPowerPlan prog{};
    prog.requested_dbm = requested_dbm;
    prog.applied_dbm = applied;
    prog.clamped = clamped;
    if (applied == kTxPowerPeakMaxDbm) {
        prog.pa_dac = kPaDacHigh;
        prog.pa_config = static_cast<uint8_t>(kPaSelectBoost | kPaMaxPower7 | 0x0FU);
    } else {
        prog.pa_dac = kPaDacNormal;
        const int8_t out = static_cast<int8_t>(applied - kPaOffsetNormal);
        prog.pa_config = static_cast<uint8_t>(kPaSelectBoost | kPaMaxPower7 |
                                              static_cast<uint8_t>(out));
    }
    return prog;
}

inline constexpr int8_t decode_tx_power_dbm(uint8_t pa_config, uint8_t pa_dac) {
    constexpr uint8_t kDacMask = 0x07U;
    constexpr uint8_t kDacDefault = 0x04U;
    constexpr uint8_t kDac20 = 0x07U;
    constexpr uint8_t kOutMask = 0x0FU;
    constexpr uint8_t kOut20 = 0x0FU;

    if ((pa_config & kPaSelectBoost) == 0U) {
        return -1;
    }
    const uint8_t dac = static_cast<uint8_t>(pa_dac & kDacMask);
    const uint8_t out = static_cast<uint8_t>(pa_config & kOutMask);
    if (dac == kDacDefault) {
        return static_cast<int8_t>(static_cast<int>(out) + kPaOffsetNormal);
    }
    if ((dac == kDac20) && (out == kOut20)) {
        return 20;
    }
    return -2;
}

inline constexpr uint32_t lora_airtime_us(uint8_t sf, uint16_t bw_khz,
                                          uint8_t payload_bytes, uint8_t cr = 5U) {
    return rc::radio_config_lora_airtime_us(sf, bw_khz, payload_bytes, cr);
}

static_assert((kPaDacNormal & 0x07U) == 0x04U, "default PaDac field");
static_assert((kPaDacHigh & 0x07U) == 0x07U, "+20 PaDac field");
static_assert(kTxPowerContinuousMaxDbm == 17, "continuous PA_BOOST cap");
static_assert(kTxPowerPeakMaxDbm == 20, "PA_DAC peak");
static_assert(fsk_table7_valid(256000U, 64000U), "256 kbps h=0.5 fits Table 7");
static_assert(!fsk_table7_valid(256000U, 128000U), "256 kbps h=1.0 breaks Table 7");

}  // namespace sx1276

#endif  // ROCKETCHIP_DRIVERS_SX1276_REGS_H
