// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// T1-A deciding test: verifies BearerTimingProfile separates modulation timing
// from CCSDS 211.0-B-6 Annex C MAC MIB derivation for both LoRa (918 ms hail
// wait, 2614 ms token cycle) and an FSK stub profile with zero LoRa coupling.

#include <gtest/gtest.h>

#include "starcom_adapt/bearer_timing.h"

namespace {

namespace sa = rc::starcom_adapt;
namespace sc = starcom::ccsds;

// T1-A FSK stub bearer timing profile (50 kbps GFSK placeholder for bearer-independence proof).
constexpr sa::BearerTimingProfile fsk_stub_bearer_timing() noexcept {
  sa::BearerTimingProfile p{};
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
                   sa::kPeerDeafWindowMs + sa::kHailWaitSlackMs;
  p.hail_lifetime_ms = sa::kHailLifetimeMs;
  p.los_timeout_ms = sa::kLosTimeoutMs;
  p.comm_change_lifetime = sa::kCommChangeLifetime;
  p.air_mtu_bytes = 255U;
  return p;
}

TEST(BearerTimingT1A, LoraProfileMatchesBaselineConstants) {
  constexpr auto prof = sa::lora_bearer_timing();
  constexpr auto win = sa::compute_mac_windows(prof);

  EXPECT_EQ(prof.hail_wait_ms, 918U);
  EXPECT_EQ(prof.carrier_only_ms, 10U);
  EXPECT_EQ(prof.acquisition_idle_ms, 40U);
  EXPECT_EQ(prof.tail_idle_ms, 10U);
  EXPECT_EQ(win.token_cycle, 2614U);
  EXPECT_EQ(win.max_failed_token_passes, 3U);
  EXPECT_EQ(win.reconnect_wait, 4U * 2614U);
  EXPECT_EQ(win.synch_timeout, 2U * 2614U);

  const sc::MacMib veh = sa::build_prox_mib(prof, sc::Scid{1});
  const sc::MacMib stn = sa::build_prox_mib(prof, sc::Scid{2});
  EXPECT_EQ(veh.send_duration, win.veh_send);
  EXPECT_EQ(veh.receive_duration, win.veh_recv);
  EXPECT_EQ(stn.send_duration, win.stn_send);
  EXPECT_EQ(stn.receive_duration, win.stn_recv);
  EXPECT_EQ(veh.hail_wait_duration, 918U);
  EXPECT_EQ(stn.drop_carrier_duration, win.reconnect_wait);
  EXPECT_EQ(stn.reconnect_wait_duration, win.reconnect_wait);
  EXPECT_EQ(veh.carrier_loss_timer_duration, win.carrier_loss);
  EXPECT_EQ(veh.carrier_loss_timer_duration + veh.receive_duration, 2614U);
  EXPECT_EQ(stn.maximum_failed_token_passes, 3U);
}

TEST(BearerTimingT1A, FskStubProfileDerivesTighterIndependentWindows) {
  constexpr auto lora_prof = sa::lora_bearer_timing();
  constexpr auto lora_win = sa::compute_mac_windows(lora_prof);
  constexpr auto fsk_prof = fsk_stub_bearer_timing();
  constexpr auto fsk_win = sa::compute_mac_windows(fsk_prof);

  // FSK airtimes are much shorter than LoRa -> shorter hail wait, shorter cycle,
  // and proportionally more token passes inside the same 7.0 s LOS timeout.
  EXPECT_LT(fsk_prof.hail_wait_ms, lora_prof.hail_wait_ms);
  EXPECT_LT(fsk_win.token_cycle, lora_win.token_cycle);
  EXPECT_GT(fsk_win.max_failed_token_passes, lora_win.max_failed_token_passes);

  const sc::MacMib fsk_veh = sa::build_prox_mib(fsk_prof, sc::Scid{1});
  const sc::MacMib fsk_stn = sa::build_prox_mib(fsk_prof, sc::Scid{2});

  // Invariants required by CCSDS 211.0-B-6 half-duplex MAC + Rocket Chip rulings:
  EXPECT_GT(fsk_veh.send_duration, 0U);
  EXPECT_GT(fsk_stn.send_duration, 0U);
  EXPECT_GT(fsk_stn.receive_duration, fsk_veh.receive_duration + fsk_veh.send_duration);
  EXPECT_EQ(fsk_stn.drop_carrier_duration, fsk_stn.reconnect_wait_duration);
  EXPECT_EQ(fsk_veh.carrier_loss_timer_duration + fsk_veh.receive_duration,
            fsk_win.token_cycle);
  EXPECT_GT(fsk_stn.maximum_failed_token_passes,
            static_cast<std::uint8_t>(fsk_stn.comm_change_lifetime + 1U));
  EXPECT_GE(fsk_stn.reconnect_wait_duration, fsk_prof.los_timeout_ms);
  EXPECT_EQ(fsk_veh.resync_waiting_period, fsk_win.token_cycle);
  EXPECT_EQ(fsk_veh.resync_lifetime, fsk_win.reconnect_wait);
}

}  // namespace
