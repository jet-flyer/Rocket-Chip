// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Stage 3a Host Tests:
//   - Generated 8-rate FSK catalog & DS Table 7 / §B1.2.6 / §B1.7.10 checks
//   - OD-3 1-bit modem selector (LoRa <-> FSK) & asymmetric §B1.2.6 COMM_CHANGE
//   - K2.4 Vehicle RX <= 32 ksym/s cap
//   - K3 E85 fade-hold vs PA4 hail-revert from non-hailing FSK rate
//   - FSK BearerTimingProfile & §9.5 Station listen-before-hail
//   - §3.6(1) Part 15 FSK power lock across config table and VehicleCmdDispatch

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "rocketchip/fsk_catalog_gen.h"
#include "rocketchip/radio_config_table.h"
#include "starcom/ccsds/mac.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/spdu.h"
#include "starcom/ccsds/v3.h"
#include "starcom_adapt/bearer_timing.h"
#include "starcom_adapt/comm_catalog_map.h"
#include "starcom_adapt/prox/prox_comm.h"
#include "starcom_adapt/prox_link_session.h"
#include "telemetry/vehicle_cmd_dispatch.h"

namespace {

namespace sc = starcom::ccsds;
namespace sa = rc::starcom_adapt;

struct FskSide {
  sa::ProxLinkSession p{};
  bool station = false;
  sa::CommCatalogSelection active_sel{true, rc::kFskHailingCatalogIdx,
                                      rc::kFskHailingCatalogIdx};
  sa::CommCatalogSelection rx_sel{true, rc::kFskHailingCatalogIdx,
                                  rc::kFskHailingCatalogIdx};
  int comm_ok_n = 0;
  int remote_apply_n = 0;
  int token_limit_n = 0;
  int carrier_loss_n = 0;
};

void init_fsk_side(FskSide& s, bool station, sc::Tick t) {
  s.station = station;
  const sc::Scid local = station ? sc::Scid{2} : sc::Scid{1};
  const sc::Scid remote = station ? sc::Scid{1} : sc::Scid{2};
  sa::pump_init(s.p, local, remote);
  sc::macInit(s.p.mac, sa::flight_mac_mib_for_modem(local, true),
              sc::MacDuplex::half, &s.p.copp);
  sa::proxBindMacChart(s.p.mac);
  sc::macLoadHailCommValue(
      s.p.mac, sa::comm_value_for_fsk_rates(rc::kFskHailingCatalogIdx,
                                            rc::kFskHailingCatalogIdx));
  ASSERT_TRUE(sa::pump_set_max_frame_length(s.p, sa::kFskMaxFrameLength));
  s.p.defer_spdu_fifo_empty = false;
  s.active_sel = sa::CommCatalogSelection{true, rc::kFskHailingCatalogIdx,
                                          rc::kFskHailingCatalogIdx};
  s.rx_sel = s.active_sel;
  sa::pump_start_session(s.p, station, t);
}

void poll_fsk_side(FskSide& s) {
  for (;;) {
    const auto n = sa::pump_poll_mac_notify(s.p);
    if (n == sc::MacNotify::none) {
      break;
    }
    if (n == sc::MacNotify::comm_change_apply_rx && s.p.pending_catalog_valid) {
      s.rx_sel = s.p.pending_selection;
    } else if (n == sc::MacNotify::comm_change_ok) {
      s.p.local_comm_change = false;
      s.active_sel = s.p.pending_selection;
      s.rx_sel = s.active_sel;
      sa::pump_on_phy_applied(s.p);
      ++s.comm_ok_n;
    } else if (n == sc::MacNotify::token_pass_limit) {
      ++s.token_limit_n;
      sa::pump_cancel_comm_change(s.p);
      s.active_sel = sa::CommCatalogSelection{true, rc::kFskHailingCatalogIdx,
                                              rc::kFskHailingCatalogIdx};
      s.rx_sel = s.active_sel;
    } else if (n == sc::MacNotify::carrier_loss_timer) {
      ++s.carrier_loss_n;
    }
  }
  if (s.p.remote_apply_now && s.p.pending_catalog_valid) {
    s.p.remote_apply_now = false;
    s.active_sel = s.p.pending_selection;
    s.rx_sel = s.active_sel;
    sa::pump_on_phy_applied(s.p);
    ++s.remote_apply_n;
  }
}

bool same_channel_for_send(FskSide const& tx_side, FskSide const& rx_side) {
  const std::uint8_t tx_rate =
      tx_side.station ? tx_side.active_sel.tx_idx : tx_side.active_sel.rx_idx;
  const std::uint8_t rx_rate =
      rx_side.station ? rx_side.rx_sel.rx_idx : rx_side.rx_sel.tx_idx;
  return tx_rate == rx_rate;
}

void step_fsk_pair(FskSide& stn, FskSide& veh, sc::Tick t) {
  const rc::radio_top::ModemSample quiet{};
  sa::pump_note_modem_sample(stn.p, quiet, t);
  sa::pump_note_modem_sample(veh.p, quiet, t);
  sa::pump_tick(stn.p, t);
  sa::pump_tick(veh.p, t);
  poll_fsk_side(stn);
  poll_fsk_side(veh);

  auto pump_tx = [](FskSide& tx_end, FskSide& rx_end, sc::Tick now) {
    const auto phy = sa::pump_mac_phy(tx_end.p);
    if (!phy.transmit || !phy.modulation) {
      return;
    }
    std::array<std::byte, 256> frame{};
    const auto n = sa::pump_air_to_send(tx_end.p, frame);
    if (!n || *n == 0U) {
      return;
    }
    if (sa::pump_mac_phy(rx_end.p).transmit) {
      return;
    }
    if (!same_channel_for_send(tx_end, rx_end)) {
      return;
    }
    rc::radio_top::ModemSample sig{};
    sig.carrier_seen = true;
    sig.lock_seen = true;
    sig.packet_ok = true;
    sa::pump_note_modem_sample(rx_end.p, sig, now);
    sa::pump_handle_air(rx_end.p, std::span<const std::byte>(frame.data(), *n));
  };

  pump_tx(stn, veh, t);
  pump_tx(veh, stn, t);
  poll_fsk_side(stn);
  poll_fsk_side(veh);
}

TEST(Stage3aFskCatalog, AllEightRatesRoundTripAndBeatLoraAirtime) {
  const uint32_t expected_sym[rc::kFskCatalogSize] = {
      2000U, 4000U, 8000U, 16000U, 32000U, 64000U, 128000U, 256000U};
  const uint32_t lora_sf7_125_us =
      rc::radio_config_lora_airtime_us(7U, 125U, rc::kRadioConfigNavPltuBytes, 5U);

  for (std::size_t i = 0; i < rc::kFskCatalogSize; ++i) {
    const auto& e = rc::kFskCatalogTable[i];
    EXPECT_EQ(e.symbol_rate_bps, expected_sym[i]);
    EXPECT_EQ(e.info_rate_bps * 2U, e.symbol_rate_bps);
    EXPECT_LE(e.power_dbm, 2);
    EXPECT_TRUE(rc::fsk_table7_check(e));
    EXPECT_EQ(rc::fsk_catalog_find_by_symbol_rate(e.symbol_rate_bps), i);
    EXPECT_EQ(rc::fsk_catalog_find_by_phy(e.rate_code, e.phy_encoding,
                                          e.extended_rate_table),
              i);
    EXPECT_TRUE(rc::fsk_nav_fits_hz(e, e.nav_rate_hz,
                                    rc::kRadioConfigNavPltuBytes));
    if (e.symbol_rate_bps >= 32000U) {
      EXPECT_LT(rc::fsk_pltu_airtime_us(e, rc::kRadioConfigNavPltuBytes),
                lora_sf7_125_us);
    }
  }
  EXPECT_EQ(rc::kFskHailingCatalogIdx, 4U);
  EXPECT_TRUE(rc::kFskCatalogTable[0].extended_rate_table);
  EXPECT_TRUE(rc::kFskCatalogTable[4].vehicle_rx_ok);
  EXPECT_FALSE(rc::kFskCatalogTable[5].vehicle_rx_ok);
  EXPECT_FALSE(rc::kFskCatalogTable[7].vehicle_rx_ok);
}

TEST(Stage3aCommMap, AllFskRatesAsymmetricAndOd3ModemBitRoundTrip) {
  for (std::uint8_t i = 0; i < rc::kFskCatalogSize; ++i) {
    const auto cv = sa::comm_value_for_fsk_rates(i, 4U);
    EXPECT_TRUE(sa::pl_ext_is_fsk(cv.pl_tx));
    EXPECT_TRUE(sa::pl_ext_is_fsk(cv.pl_rx));
    EXPECT_EQ(cv.tx.encoding, sc::kPhyEncodingConv);
    EXPECT_EQ(cv.rx.encoding, sc::kPhyEncodingConv);
    EXPECT_EQ(cv.pl_tx.rate_table, (i == 0U));
    EXPECT_FALSE(cv.pl_rx.rate_table);

    std::array<std::byte, 8> dirs{};
    ASSERT_TRUE(sc::encodeSetPlExt(std::span<std::byte>(dirs).subspan(0, 2), cv.pl_tx));
    ASSERT_TRUE(sc::encodeSetPhy(std::span<std::byte>(dirs).subspan(2, 2), cv.tx, true));
    ASSERT_TRUE(sc::encodeSetPlExt(std::span<std::byte>(dirs).subspan(4, 2), cv.pl_rx));
    ASSERT_TRUE(sc::encodeSetPhy(std::span<std::byte>(dirs).subspan(6, 2), cv.rx, false));

    std::array<std::byte, 16> spdu{};
    const auto enc = sc::encodeType1Spdus(spdu, dirs);
    ASSERT_TRUE(enc.has_value());

    const auto fd = sc::extractType1Directives(
        std::span<const std::byte>(spdu.data(), *enc));
    sa::CommCatalogSelection sel{};
    ASSERT_TRUE(sa::decode_comm_directives(fd, sel));
    EXPECT_TRUE(sel.is_fsk);
    EXPECT_EQ(sel.tx_idx, i);
    EXPECT_EQ(sel.rx_idx, 4U);
  }

  // K2.4: Vehicle RX above 32 ksym/s (idx >= 5) must be rejected.
  EXPECT_TRUE(sa::fsk_rate_pair_valid(7U, 4U, true));
  EXPECT_FALSE(sa::fsk_rate_pair_valid(7U, 5U, true));
  EXPECT_FALSE(sa::fsk_rate_pair_valid(7U, 7U, true));
  EXPECT_FALSE(sa::fsk_rate_pair_valid(8U, 4U, true));

  // OD-3: LoRa catalog indices 0..7 preserve carrier_mod bit 0 = 0 (LoRa).
  for (std::uint8_t idx = 0; idx < rc::kRadioConfigTableSize; ++idx) {
    const auto cv = sa::comm_value_for_catalog_idx(idx);
    EXPECT_FALSE(sa::pl_ext_is_fsk(cv.pl_tx));
    std::array<std::byte, 8> dirs{};
    ASSERT_TRUE(sc::encodeSetPlExt(std::span<std::byte>(dirs).subspan(0, 2), cv.pl_tx));
    ASSERT_TRUE(sc::encodeSetPhy(std::span<std::byte>(dirs).subspan(2, 2), cv.tx, true));
    std::array<std::byte, 16> spdu{};
    const auto enc = sc::encodeType1Spdus(spdu, dirs);
    ASSERT_TRUE(enc.has_value());
    sa::CommCatalogSelection sel{};
    ASSERT_TRUE(sa::decode_comm_directives(
        sc::extractType1Directives(std::span<const std::byte>(spdu.data(), *enc)),
        sel));
    EXPECT_FALSE(sel.is_fsk);
    EXPECT_EQ(sel.tx_idx, idx);
    EXPECT_EQ(sel.rx_idx, idx);
  }
}

TEST(Stage3aBearerTiming, FskProfileAndListenBeforeHailBehavior) {
  EXPECT_EQ(sa::kFskBearerTiming.air_mtu_bytes, 2055U);
  EXPECT_LT(sa::kFskBearerTiming.hail_wait_ms, sa::kLoraBearerTiming.hail_wait_ms);
  EXPECT_LT(sa::kFskMacWindows.token_cycle, sa::kLoraMacWindows.token_cycle);
  EXPECT_GT(sa::kFskMacWindows.max_failed_token_passes,
            static_cast<std::uint8_t>(sa::kCommChangeLifetime + 1U));

  // §9.5 Case 1: Quiet channel -> caller leaves S80 and starts hail immediately.
  sa::ProxLinkSession quiet_stn{};
  sa::pump_init(quiet_stn, sc::Scid{2}, sc::Scid{1});
  sc::macInit(quiet_stn.mac, sa::flight_mac_mib_for_modem(sc::Scid{2}, true),
              sc::MacDuplex::half, &quiet_stn.copp);
  sa::proxBindMacChart(quiet_stn.mac);
  const sc::Tick listen_ms = sa::kFskMacWindows.token_cycle;
  sa::pump_power_on_listen_before_hail(quiet_stn, true, 0U, listen_ms);
  EXPECT_EQ(quiet_stn.mac.state, sc::MacState::s80);
  EXPECT_EQ(quiet_stn.mac.mode, sc::MacMode::active);

  for (sc::Tick t = 10U; t <= listen_ms + 10U; t += 10U) {
    sa::pump_note_modem_sample(quiet_stn, rc::radio_top::ModemSample{}, t);
    sa::pump_tick(quiet_stn, t);
  }
  EXPECT_EQ(quiet_stn.mac.mode, sc::MacMode::connecting_t);

  // §9.5 Case 2: Carrier heard during listen window -> stays in S80 for full reconnect_wait.
  sa::ProxLinkSession busy_stn{};
  sa::pump_init(busy_stn, sc::Scid{2}, sc::Scid{1});
  sc::macInit(busy_stn.mac, sa::flight_mac_mib_for_modem(sc::Scid{2}, true),
              sc::MacDuplex::half, &busy_stn.copp);
  sa::proxBindMacChart(busy_stn.mac);
  sa::pump_power_on_listen_before_hail(busy_stn, true, 0U, listen_ms);

  rc::radio_top::ModemSample carrier{};
  carrier.carrier_seen = true;
  sa::pump_note_modem_sample(busy_stn, carrier, 200U);
  for (sc::Tick t = 10U; t <= listen_ms + 500U; t += 10U) {
    sa::pump_tick(busy_stn, t);
  }
  EXPECT_EQ(busy_stn.mac.state, sc::MacState::s80);
  EXPECT_EQ(busy_stn.mac.mode, sc::MacMode::active);
}

TEST(Stage3aFskMac, AsymmetricCommChangeFadeHoldE85AndPa4HailRevert) {
  FskSide stn{};
  FskSide veh{};
  init_fsk_side(stn, true, 0U);
  init_fsk_side(veh, false, 0U);

  sc::Tick t = 0U;
  for (; t < 3000U; t += 10U) {
    step_fsk_pair(stn, veh, t);
    if (stn.p.mac.mode == sc::MacMode::active &&
        veh.p.mac.mode == sc::MacMode::active &&
        stn.p.copp.fop.plcw_heard) {
      break;
    }
  }
  ASSERT_EQ(stn.p.mac.mode, sc::MacMode::active);
  ASSERT_EQ(veh.p.mac.mode, sc::MacMode::active);

  // Asymmetric FSK COMM_CHANGE: station TX (veh RX) = 16 ksym/s (idx 3),
  // vehicle TX (stn RX) = 256 ksym/s (idx 7).
  ASSERT_TRUE(sa::pump_begin_fsk_comm_change(stn.p, 7U, 3U, t));
  for (sc::Tick end_t = t + 4000U; t < end_t; t += 10U) {
    step_fsk_pair(stn, veh, t);
    if (stn.comm_ok_n > 0 && veh.remote_apply_n > 0) {
      break;
    }
  }
  EXPECT_EQ(stn.comm_ok_n, 1);
  EXPECT_EQ(veh.remote_apply_n, 1);
  EXPECT_EQ(stn.active_sel.tx_idx, 7U);
  EXPECT_EQ(stn.active_sel.rx_idx, 3U);
  EXPECT_EQ(veh.active_sel.tx_idx, 7U);
  EXPECT_EQ(veh.active_sel.rx_idx, 3U);

  // K3 Part A (PA4): Station disappears while vehicle is in S50 on non-hailing FSK {7, 3}.
  // Vehicle cycles S50 -> S58 -> S62 -> E50 -> S51 -> S50 and hits PA4 -> hail (idx 4).
  for (sc::Tick end_t = t + 20000U; t < end_t; t += 10U) {
    sa::pump_note_modem_sample(veh.p, rc::radio_top::ModemSample{}, t);
    sa::pump_tick(veh.p, t);
    const auto phy = sa::pump_mac_phy(veh.p);
    if (phy.transmit && phy.modulation) {
      std::array<std::byte, 256> frame{};
      (void)sa::pump_air_to_send(veh.p, frame);
    }
    sa::pump_check_no_frames_pending(veh.p, t, false);
    poll_fsk_side(veh);
    if (veh.token_limit_n > 0) {
      break;
    }
  }
  EXPECT_EQ(veh.token_limit_n, 1);
  EXPECT_EQ(veh.active_sel.tx_idx, rc::kFskHailingCatalogIdx);
  EXPECT_EQ(veh.active_sel.rx_idx, rc::kFskHailingCatalogIdx);
  EXPECT_EQ(veh.p.mac.state, sc::MacState::s2);

  // K3 Part B (E85): Re-establish on hail, hop to {7, 3}, wait until vehicle is in S60,
  // then simulate brief carrier fade -> E85 moves S60 -> S2 while holding {7, 3}.
  init_fsk_side(stn, true, t);
  for (sc::Tick end_t = t + 4000U; t < end_t; t += 10U) {
    step_fsk_pair(stn, veh, t);
    if (stn.p.mac.mode == sc::MacMode::active &&
        veh.p.mac.mode == sc::MacMode::active &&
        stn.p.copp.fop.plcw_heard) {
      break;
    }
  }
  ASSERT_TRUE(sa::pump_begin_fsk_comm_change(stn.p, 7U, 3U, t));
  for (sc::Tick end_t = t + 4000U; t < end_t; t += 10U) {
    step_fsk_pair(stn, veh, t);
    if (stn.comm_ok_n > 0 && veh.remote_apply_n > 1 &&
        veh.p.mac.state == sc::MacState::s60) {
      break;
    }
  }
  ASSERT_EQ(veh.p.mac.state, sc::MacState::s60);
  ASSERT_EQ(veh.active_sel.tx_idx, 7U);
  ASSERT_EQ(veh.active_sel.rx_idx, 3U);

  // K3 Part B (Brief fade ride-out): Station drops out for 1200 ms (< PA4 limit) while
  // vehicle is on non-hailing FSK {7, 3}, then resumes -> vehicle holds {7, 3} with 0 reverts.
  for (sc::Tick end_t = t + 1200U; t < end_t; t += 10U) {
    sa::pump_note_modem_sample(veh.p, rc::radio_top::ModemSample{}, t);
    sa::pump_tick(veh.p, t);
    const auto phy = sa::pump_mac_phy(veh.p);
    if (phy.transmit && phy.modulation) {
      std::array<std::byte, 256> frame{};
      (void)sa::pump_air_to_send(veh.p, frame);
    }
    sa::pump_check_no_frames_pending(veh.p, t, false);
    poll_fsk_side(veh);
  }
  EXPECT_EQ(veh.token_limit_n, 1);  // Unchanged from Part A (no new PA4 revert)
  EXPECT_EQ(veh.active_sel.tx_idx, 7U);
  EXPECT_EQ(veh.active_sel.rx_idx, 3U);

  // K3 Part C (Book-pure E85): Bring vehicle back to S60 via link, then when E85
  // (CARRIER_LOSS_TIMER) fires in S60, it moves S60 -> S2 WITHOUT reverting {7, 3}.
  for (sc::Tick end_t = t + 3000U; t < end_t; t += 10U) {
    step_fsk_pair(stn, veh, t);
    if (veh.p.mac.state == sc::MacState::s60) {
      break;
    }
  }
  ASSERT_EQ(veh.p.mac.state, sc::MacState::s60);
  veh.p.mac.mib.receive_duration = 500U;
  veh.p.mac.mib.carrier_loss_timer_duration = 100U;
  veh.p.mac.wait_left = 500U;
  veh.p.mac.wait_armed = true;
  veh.p.mac.carrier_loss_left = 0U;
  for (sc::Tick end_t = t + 500U; t < end_t; t += 10U) {
    sa::pump_note_modem_sample(veh.p, rc::radio_top::ModemSample{}, t);
    sa::pump_tick(veh.p, t);
    poll_fsk_side(veh);
    if (veh.carrier_loss_n > 0) {
      break;
    }
  }
  EXPECT_GT(veh.carrier_loss_n, 0);
  EXPECT_EQ(veh.token_limit_n, 1);
  EXPECT_EQ(veh.p.mac.state, sc::MacState::s2);
  EXPECT_EQ(veh.active_sel.tx_idx, 7U);
  EXPECT_EQ(veh.active_sel.rx_idx, 3U);
}

TEST(Stage3aPart15Guard, VehicleDispatchAndConfigTableEnforce2DbmOnFsk) {
  EXPECT_EQ(rc::radio_power_reject_for_modem(2U, false, true),
            rc::RadioPowerReject::kOk);
  for (std::uint8_t pwr : {std::uint8_t{3U}, std::uint8_t{10U},
                           std::uint8_t{17U}, std::uint8_t{20U}}) {
    EXPECT_EQ(rc::radio_power_reject_for_modem(pwr, true, true),
              rc::RadioPowerReject::kRegulatoryLocked);
  }
  EXPECT_EQ(rc::radio_power_reject_for_modem(17U, false, false),
            rc::RadioPowerReject::kOk);

  struct MockEnv {
    bool is_fsk = true;
    rc::RadioConfig cur{rc::RadioRole::kTx, rc::EncoderType::kCcsds,
                        10U, 2U, 7U, 250U, 5U};
    int req_calls = 0;
  } mock{};

  rc::VehicleCmdEnv env{};
  env.ctx = &mock;
  env.is_ground_state = [](void*) { return true; };
  env.tx_high_power_enabled = [](void*) { return true; };
  env.is_fsk_modem = [](void* c) { return static_cast<MockEnv*>(c)->is_fsk; };
  env.get_runtime_config = [](void* c) -> const rc::RadioConfig* {
    return &static_cast<MockEnv*>(c)->cur;
  };
  env.request_radio_config = [](const rc::RadioConfig&, void* c) {
    static_cast<MockEnv*>(c)->req_calls++;
  };

  rc::VehicleCmdState st{};
  rc::CmdSduFields bad_pwr{rc::kVehicleCmdSetRadioConfig, 1U,
                           {250.0F, 10.0F, 7.0F, 5.0F, 10.0F}};
  EXPECT_EQ(rc::vehicle_dispatch_command(st, env, bad_pwr),
            static_cast<uint8_t>(rc::ccsds::CmdAckResult::kDenied));
  EXPECT_EQ(st.reject_reason,
            static_cast<uint8_t>(rc::RadioPowerReject::kRegulatoryLocked));
  EXPECT_EQ(mock.req_calls, 0);

  rc::CmdSduFields ok_pwr{rc::kVehicleCmdSetRadioConfig, 2U,
                          {250.0F, 10.0F, 7.0F, 5.0F, 2.0F}};
  EXPECT_EQ(rc::vehicle_dispatch_command(st, env, ok_pwr),
            static_cast<uint8_t>(rc::ccsds::CmdAckResult::kAccepted));
}

}  // namespace
