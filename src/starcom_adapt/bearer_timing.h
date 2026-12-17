// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Bearer-parameterized Proximity-1 MAC timing profile (T1-A).
// Separates modulation/airtime numbers from CCSDS 211.0-B-6 Annex C session
// window derivation so LoRa and future FSK bearers share one MAC MIB builder.

#ifndef ROCKETCHIP_STARCOM_BEARER_TIMING_H
#define ROCKETCHIP_STARCOM_BEARER_TIMING_H

#include "flight_director/mission_profile.h"
#include "flight_director/mission_profile_data.h"
#include "rocketchip/fsk_catalog_gen.h"
#include "rocketchip/radio_config_table.h"
#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/cs_stream.h"
#include "starcom/ccsds/mac.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/spdu.h"
#include "starcom/ccsds/types.h"
#include "starcom/ccsds/v3.h"
#include "starcom_adapt/prox/prox_config.h"

#include <cstddef>
#include <cstdint>

namespace rc::starcom_adapt {

// SX1276 FIFO is 255 octets. Consumer MTU, not a Starcom book cap.
inline constexpr std::size_t kAirMtu = 255;
// Maximum Version-3 Transfer Frame Data Field that fits inside one kAirMtu PLTU:
// 255 - 3 (ASM) - 5 (V-3 header) - 4 (CRC-32) = 243 octets (211.0-B-6 §4.4.2.1 b).
inline constexpr std::size_t kMaxAirSduBytes =
    kAirMtu - starcom::ccsds::kPltuAsmSize - starcom::ccsds::kV3HeaderSize -
    starcom::ccsds::kPltuCrcSize;

// ASM 3 + Version-3 header 5 + 2-octet SPDU + CRC-32 4.
// CCSDS 211.2-B-3 3.2.3 and 3.2.5, and 211.0-B-6 3.2.1.
inline constexpr std::uint8_t kReportPltuBytes = 14;
inline constexpr std::uint8_t kTokenPltuBytes = kReportPltuBytes + 1U;  // + Type 1 SPDU header

static_assert(
    static_cast<std::size_t>(kReportPltuBytes) ==
        starcom::ccsds::kPltuAsmSize + starcom::ccsds::kV3HeaderSize +
            starcom::ccsds::kSpduFixedOctets + starcom::ccsds::kPltuCrcSize,
    "report PLTU layout drifted");

inline constexpr starcom::ccsds::Pcid kSoakPcid{0};
inline constexpr starcom::ccsds::PortId kSoakPort{1};

// Carrier_Only_Duration, Acquisition_Idle_Duration and Tail_Idle_Duration:
// parameters per CCSDS 211.0-B-6 6.2.4.3, 6.2.4.4 and 6.2.4.5.
inline constexpr starcom::ccsds::Tick kMacIdleTickMs = 10;
inline constexpr starcom::ccsds::Tick kAoTickMs = 10;
inline constexpr starcom::ccsds::Tick kPeerDeafWindowMs =
    kAoTickMs + kMacIdleTickMs + kAoTickMs + kAoTickMs;

// Receiver preamble detect margin: 5 LoRa symbols at the slowest table preset.
// SX1276 datasheet, RegSymbTimeout: 4 symbols minimum; 5 is one above.
inline constexpr std::uint32_t kPreambleDetectSymbols = 5;

constexpr std::uint32_t slowest_symbol_us() noexcept {
  std::uint32_t worst = 0;
  for (std::size_t i = 0; i < rc::kRadioConfigTableSize; ++i) {
    const auto& e = rc::kRadioConfigTable[i];
    const std::uint32_t us = ((1UL << e.sf) * 1000UL) / e.bw_khz;
    worst = (us > worst) ? us : worst;
  }
  return worst;
}

inline constexpr starcom::ccsds::Tick kPreambleDetectMs =
    static_cast<starcom::ccsds::Tick>(
        ((kPreambleDetectSymbols * slowest_symbol_us()) + 999U) / 1000U);

inline constexpr starcom::ccsds::Tick kCarrierOnlyMs = kMacIdleTickMs;
inline constexpr starcom::ccsds::Tick kAcquisitionIdleMs =
    ((kPeerDeafWindowMs + kPreambleDetectMs - kCarrierOnlyMs + kAoTickMs - 1U) /
     kAoTickMs) *
    kAoTickMs;
static_assert(kCarrierOnlyMs + kAcquisitionIdleMs >=
                  kPeerDeafWindowMs + kPreambleDetectMs,
              "MAC lead-in shorter than the peer TX to RX turnaround");

inline constexpr starcom::ccsds::Tick kHailWaitSlackMs = 20;

constexpr starcom::ccsds::Tick hail_wait_for_preset_ms(
    rc::RadioConfigEntry const& e) noexcept {
  if (e.nav_rate_hz == 0U) {
    return 0U;
  }
  const starcom::ccsds::Tick nav_ms = 1000U / e.nav_rate_hz;
  const starcom::ccsds::Tick nav_air_ms =
      (rc::radio_config_nav_airtime_us(e.sf, e.bw_khz,
                                       rc::kRadioConfigNavPltuBytes) +
       999U) /
      1000U;
  return nav_ms + (2U * (kCarrierOnlyMs + kAcquisitionIdleMs + nav_air_ms)) +
         kPeerDeafWindowMs + kHailWaitSlackMs;
}

constexpr starcom::ccsds::Tick worst_hail_wait_ms() noexcept {
  starcom::ccsds::Tick worst = 0;
  for (std::size_t i = 0; i < rc::kRadioConfigTableSize; ++i) {
    const auto& e = rc::kRadioConfigTable[i];
    if (rc::radio_config_nav_fits_hz(e.bw_khz, e.nav_rate_hz, e.sf,
                                     rc::kRadioConfigNavPltuBytes)) {
      const starcom::ccsds::Tick t = hail_wait_for_preset_ms(e);
      worst = (t > worst) ? t : worst;
    }
  }
  return worst;
}

inline constexpr starcom::ccsds::Tick kHailWaitMs = worst_hail_wait_ms();
static_assert(kHailWaitMs == 918U,
              "Hail_Wait_Duration drifted from 918 ms (push 1 option B')");

inline constexpr std::uint8_t kCommChangeLifetime = prox::kCommChangeLifetime;
inline constexpr starcom::ccsds::Tick kHailLifetimeMs = 20000;

inline constexpr starcom::ccsds::Tick kLosTimeoutMs =
    static_cast<starcom::ccsds::Tick>(
        (rc::kDefaultRocketProfile.los_timeout_s * 1000.0F) + 0.5F);
static_assert(kLosTimeoutMs == 7000U,
              "Default rocket profile LOS_TIMEOUT_S drifted from 7.0 s");

// Rocket Chip project decision (not a CCSDS 211.0-B-6 mandate):
// Derive 211.0-B-6 Annex C Maximum_Failed_Token_Passes (Optional, no book default)
// from active LOS timeout and token cycle = ceil(los_timeout_ms / token_cycle_ms),
// clamped to [2, 255] so Comm_Change_Lifetime + 1 < Maximum_Failed_Token_Passes remains valid.
constexpr std::uint8_t derive_max_failed_token_passes(
    starcom::ccsds::Tick los_timeout_ms,
    starcom::ccsds::Tick token_cycle_ms) noexcept {
  if (token_cycle_ms == 0U || los_timeout_ms == 0U) {
    return 2U;
  }
  const starcom::ccsds::Tick turns =
      (los_timeout_ms + token_cycle_ms - 1U) / token_cycle_ms;
  if (turns < 2U) {
    return 2U;
  }
  if (turns > 255U) {
    return 255U;
  }
  return static_cast<std::uint8_t>(turns);
}

// Bearer-agnostic timing inputs for Proximity-1 MAC session window derivation.
struct BearerTimingProfile {
  starcom::ccsds::Tick carrier_only_ms = 0;
  starcom::ccsds::Tick acquisition_idle_ms = 0;
  starcom::ccsds::Tick tail_idle_ms = 0;
  starcom::ccsds::Tick hail_wait_ms = 0;
  starcom::ccsds::Tick hail_lifetime_ms = 0;
  starcom::ccsds::Tick los_timeout_ms = 0;
  starcom::ccsds::Tick nav_interval_ms = 0;
  starcom::ccsds::Tick hail_nav_air_ms = 0;
  starcom::ccsds::Tick worst_nav_air_ms = 0;
  starcom::ccsds::Tick worst_report_air_ms = 0;
  starcom::ccsds::Tick worst_token_air_ms = 0;
  std::uint8_t comm_change_lifetime = 0;
  std::size_t air_mtu_bytes = 0;
};

// Derived CCSDS 211.0-B-6 Annex C session-static MAC windows in ms.
struct MacSessionWindows {
  starcom::ccsds::Tick stn_send = 0;
  starcom::ccsds::Tick veh_send = 0;
  starcom::ccsds::Tick stn_recv = 0;
  starcom::ccsds::Tick veh_recv = 0;
  starcom::ccsds::Tick carrier_loss = 0;
  starcom::ccsds::Tick token_cycle = 0;
  starcom::ccsds::Tick reconnect_wait = 0;
  starcom::ccsds::Tick synch_timeout = 0;
  std::uint8_t max_failed_token_passes = 2;
};

constexpr starcom::ccsds::Tick lora_preset_airtime_ms(
    rc::RadioConfigEntry const& e, std::uint8_t octets) noexcept {
  const std::uint32_t us =
      rc::radio_config_lora_airtime_us(e.sf, e.bw_khz, octets, e.cr);
  return static_cast<starcom::ccsds::Tick>((us + 999U) / 1000U);
}

constexpr starcom::ccsds::Tick lora_worst_airtime_ms(
    std::uint8_t octets) noexcept {
  starcom::ccsds::Tick worst = 0;
  for (std::size_t i = 0; i < rc::kRadioConfigTableSize; ++i) {
    const auto t = lora_preset_airtime_ms(rc::kRadioConfigTable[i], octets);
    if (t > worst) {
      worst = t;
    }
  }
  return worst;
}

// Active LoRa bearer timing profile (derived from kRadioConfigTable + MissionProfile).
constexpr BearerTimingProfile lora_bearer_timing() noexcept {
  BearerTimingProfile p{};
  const uint8_t hz = rc::kDefaultRocketRadioConfig.nav_rate_hz;
  p.carrier_only_ms = kCarrierOnlyMs;
  p.acquisition_idle_ms = kAcquisitionIdleMs;
  p.tail_idle_ms = kMacIdleTickMs;
  p.hail_wait_ms = kHailWaitMs;
  p.hail_lifetime_ms = kHailLifetimeMs;
  p.los_timeout_ms = kLosTimeoutMs;
  p.nav_interval_ms =
      (hz == 0U) ? 200U : static_cast<starcom::ccsds::Tick>(1000U / hz);
  p.hail_nav_air_ms = lora_preset_airtime_ms(
      rc::kRadioConfigTable[prox::kHailingCatalogIdx],
      rc::kRadioConfigNavPltuBytes);
  p.worst_nav_air_ms = lora_worst_airtime_ms(rc::kRadioConfigNavPltuBytes);
  p.worst_report_air_ms = lora_worst_airtime_ms(kReportPltuBytes);
  p.worst_token_air_ms = lora_worst_airtime_ms(kTokenPltuBytes);
  p.comm_change_lifetime = kCommChangeLifetime;
  p.air_mtu_bytes = kAirMtu;
  return p;
}

// T1-A FSK stub bearer timing profile (50 kbps GFSK placeholder for bearer-independence proof).
constexpr BearerTimingProfile fsk_stub_bearer_timing() noexcept {
  BearerTimingProfile p{};
  p.carrier_only_ms = 10U;
  p.acquisition_idle_ms = 40U;
  p.tail_idle_ms = 10U;
  // 50 kbps GFSK (~0.16 ms/byte + preamble/sync): 69 B nav ~12 ms, 14 B report ~3 ms, 15 B token ~3 ms.
  p.hail_nav_air_ms = 12U;
  p.worst_nav_air_ms = 12U;
  p.worst_report_air_ms = 3U;
  p.worst_token_air_ms = 3U;
  p.nav_interval_ms = 100U;  // 10 Hz nav
  p.hail_wait_ms = p.nav_interval_ms +
                   (2U * (p.carrier_only_ms + p.acquisition_idle_ms + p.worst_nav_air_ms)) +
                   kPeerDeafWindowMs + kHailWaitSlackMs;
  p.hail_lifetime_ms = kHailLifetimeMs;
  p.los_timeout_ms = kLosTimeoutMs;
  p.comm_change_lifetime = kCommChangeLifetime;
  p.air_mtu_bytes = 255U;
  return p;
}

constexpr starcom::ccsds::Tick fsk_preset_airtime_ms(
    rc::FskCatalogEntry const& e, std::uint16_t octets) noexcept {
  const std::uint32_t us = rc::fsk_pltu_airtime_us(e, octets);
  const starcom::ccsds::Tick ms =
      static_cast<starcom::ccsds::Tick>((us + 999U) / 1000U);
  return (ms == 0U) ? 1U : ms;
}

// Production FSK bearer timing profile derived from generated fsk_catalog_gen.h.
constexpr BearerTimingProfile fsk_bearer_timing(
    std::uint8_t hail_fsk_idx = rc::kFskHailingCatalogIdx,
    std::uint8_t worst_fsk_idx = rc::kFskHailingCatalogIdx) noexcept {
  const std::uint8_t hail_i =
      (hail_fsk_idx < rc::kFskCatalogSize) ? hail_fsk_idx
                                           : rc::kFskHailingCatalogIdx;
  const std::uint8_t worst_i =
      (worst_fsk_idx < rc::kFskCatalogSize) ? worst_fsk_idx
                                            : rc::kFskHailingCatalogIdx;
  const rc::FskCatalogEntry& hail = rc::kFskCatalogTable[hail_i];
  const rc::FskCatalogEntry& worst = rc::kFskCatalogTable[worst_i];

  BearerTimingProfile p{};
  p.carrier_only_ms = kCarrierOnlyMs;
  p.acquisition_idle_ms = kPeerDeafWindowMs;
  p.tail_idle_ms = kMacIdleTickMs;
  p.nav_interval_ms = (hail.nav_rate_hz == 0U)
      ? 200U
      : static_cast<starcom::ccsds::Tick>(1000U / hail.nav_rate_hz);
  p.hail_nav_air_ms =
      fsk_preset_airtime_ms(hail, rc::kRadioConfigNavPltuBytes);
  p.worst_nav_air_ms =
      fsk_preset_airtime_ms(worst, rc::kRadioConfigNavPltuBytes);
  p.worst_report_air_ms = fsk_preset_airtime_ms(worst, kReportPltuBytes);
  p.worst_token_air_ms = fsk_preset_airtime_ms(worst, kTokenPltuBytes);
  p.hail_wait_ms =
      p.nav_interval_ms +
      (2U * (p.carrier_only_ms + p.acquisition_idle_ms + p.worst_nav_air_ms)) +
      kPeerDeafWindowMs + kHailWaitSlackMs;
  p.hail_lifetime_ms = kHailLifetimeMs;
  p.los_timeout_ms = kLosTimeoutMs;
  p.comm_change_lifetime = kCommChangeLifetime;
  p.air_mtu_bytes = starcom::ccsds::kCsMaxPltuBytes;
  return p;
}

constexpr MacSessionWindows compute_mac_windows(
    BearerTimingProfile const& prof) noexcept {
  const starcom::ccsds::Tick turn_ms =
      prof.carrier_only_ms + prof.acquisition_idle_ms + prof.tail_idle_ms;
  const starcom::ccsds::Tick nav_ms =
      (prof.nav_interval_ms == 0U) ? 200U : prof.nav_interval_ms;

  MacSessionWindows w{};
  // 211.0 6.2.4.17: each side's Send_Duration is local. N = ceil(9 * tax / nav), ~90% packing.
  w.stn_send = prof.hail_nav_air_ms;
  const starcom::ccsds::Tick tax_ms = w.stn_send + (2U * turn_ms);
  w.veh_send = ((9U * tax_ms) + (nav_ms - 1U)) / nav_ms * nav_ms;

  // R-37: Receive_Duration (6.2.4.18) backup for missed token (table 6-10 E48/E50).
  const starcom::ccsds::Tick contact_tail =
      turn_ms + prof.worst_nav_air_ms + prof.worst_report_air_ms +
      prof.worst_token_air_ms;
  w.veh_recv = w.stn_send + (2U * contact_tail);
  w.stn_recv = w.veh_recv + turn_ms + w.veh_send + contact_tail;
  w.carrier_loss = w.veh_send + contact_tail;
  w.token_cycle = w.carrier_loss + w.veh_recv;
  w.max_failed_token_passes =
      derive_max_failed_token_passes(prof.los_timeout_ms, w.token_cycle);
  w.reconnect_wait =
      (static_cast<starcom::ccsds::Tick>(w.max_failed_token_passes) + 1U) *
      w.token_cycle;
  w.synch_timeout = 2U * w.token_cycle;
  return w;
}

inline constexpr BearerTimingProfile kLoraBearerTiming = lora_bearer_timing();
inline constexpr MacSessionWindows kLoraMacWindows =
    compute_mac_windows(kLoraBearerTiming);
inline constexpr BearerTimingProfile kFskBearerTiming = fsk_bearer_timing();
inline constexpr MacSessionWindows kFskMacWindows =
    compute_mac_windows(kFskBearerTiming);

static_assert(kLoraBearerTiming.hail_wait_ms == 918U,
              "LoRa bearer Hail_Wait_Duration drifted from 918 ms");
static_assert(kLoraMacWindows.token_cycle == 2614U,
              "LoRa bearer token cycle drifted from 2614 ms");
static_assert(kLoraMacWindows.max_failed_token_passes == 3U,
              "Derived Maximum_Failed_Token_Passes drifted from 3 turns at default cycle");
static_assert(static_cast<unsigned>(kCommChangeLifetime) + 1U <
                  static_cast<unsigned>(kLoraMacWindows.max_failed_token_passes),
              "Comm_Change_Lifetime + 1 must stay strictly below Maximum_Failed_Token_Passes");

static_assert(kFskBearerTiming.air_mtu_bytes == 2055U,
              "FSK bearer air MTU must support 2055 B continuous PLTUs");
static_assert(kFskBearerTiming.hail_wait_ms < kLoraBearerTiming.hail_wait_ms,
              "FSK hail wait should be shorter than LoRa hail wait");
static_assert(kFskMacWindows.token_cycle < kLoraMacWindows.token_cycle,
              "FSK token cycle should be shorter than LoRa token cycle");
static_assert(static_cast<unsigned>(kCommChangeLifetime) + 1U <
                  static_cast<unsigned>(kFskMacWindows.max_failed_token_passes),
              "FSK Comm_Change_Lifetime + 1 must stay strictly below Maximum_Failed_Token_Passes");

// Compatibility aliases preserving existing constant names.
inline constexpr starcom::ccsds::Tick kDefaultTokenCycleMs =
    kLoraMacWindows.token_cycle;
inline constexpr std::uint8_t kMaxFailedTokenPasses =
    kLoraMacWindows.max_failed_token_passes;

// Build a complete CCSDS 211.0-B-6 MacMib from a BearerTimingProfile and local SCID.
starcom::ccsds::MacMib build_prox_mib(BearerTimingProfile const& prof,
                                      starcom::ccsds::Scid local) noexcept;

// Convenience wrapper using the active LoRa bearer profile.
starcom::ccsds::MacMib flight_mac_mib(starcom::ccsds::Scid local) noexcept;

// Modem-selected MacMib wrapper (LoRa or FSK).
starcom::ccsds::MacMib flight_mac_mib_for_modem(
    starcom::ccsds::Scid local, bool fsk) noexcept;

}  // namespace rc::starcom_adapt

#endif  // ROCKETCHIP_STARCOM_BEARER_TIMING_H
