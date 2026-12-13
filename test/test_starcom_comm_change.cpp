// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// R-37: station-started COMM_CHANGE (211.0 table 6-11) through two byte pumps.
// The Side model copies the ao_telemetry adapter: starcom_poll_mac_radio and
// AO_Radio_apply_config_now (a PHY change keeps the session since W6; hail stays the boot default, ruling HC1).
// Each frame stays on air for its preset airtime (radio port query). A side
// that sends does not receive (half duplex), and does not start a new frame
// before TxDone (AO_Radio_tx_active). A frame reaches the peer at its end of
// air, only on the same catalog, and only if the peer did not send while it
// was on air. No CRC loss.

#include <gtest/gtest.h>

#include "starcom_adapt/prox_link_session.h"
#include "starcom_adapt/rc_sdu_codecs.h"
#include "starcom/ccsds/mac.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/v3.h"
#include "rocketchip/radio_config_table.h"
#include "rocketchip/radio_config_airtime.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>

namespace {

namespace sc = starcom::ccsds;
namespace sa = rc::starcom_adapt;

constexpr std::uint8_t kIdx250 = 2;  // kRadioConfigTable 250/10 (hail)
constexpr std::uint8_t kIdx500 = 3;  // 500/10
constexpr std::uint8_t kIdx125 = 4;  // 125/2
constexpr sc::Tick kStep = 10;        // kMacIdleTickMs
constexpr sc::Tick kNavPeriod = 100;  // 10 Hz nav submit
constexpr sc::Tick kSessionUp = 2000; // hail and first contacts are done

// One frame on air from one end.
struct Air {
  bool busy = false;
  bool lost = false;  // the peer does not hear this frame
  sc::Tick end = 0;   // end of air (TxDone)
  std::uint8_t phy = 0;
  std::size_t n = 0;
  std::array<std::byte, 255> buf{};
};

// One end and the adapter state that ao_telemetry.cpp keeps for it.
struct Side {
  sa::BytePump p{};
  Air air{};
  bool station = false;
  std::uint8_t phy = kIdx250;     // active TX hold (and agreed PHY)
  std::uint8_t rx_phy = kIdx250;  // active RX hold (switches at E63/E64)
  bool armed = false;
  std::uint8_t pend = 0;
  int ok = 0;
  int revert = 0;
  int cancelled = 0;
  int remote_armed = 0;
  int remote_apply = 0;
  int token_limit = 0;
};

void boot(Side& s, sc::Tick t) {
  if (s.station) {
    sa::pump_init(s.p, sc::Scid{2}, sc::Scid{1});
  } else {
    sa::pump_init(s.p, sc::Scid{1}, sc::Scid{2});
  }
  // boot_starcom_session: pump_init already loaded the boot-default hail value (ruling HC1).
  // pump_init_for_this_job: the firmware runs FIFO-empty at PHY TxDone.
  s.p.defer_spdu_fifo_empty = true;
  sa::pump_start_session(s.p, s.station, t);
}

// Frame airtime in whole sim steps (ceil), from the radio port query.
sc::Tick air_steps_ms(std::uint8_t phy, std::size_t octets) {
  const auto us = rc::radio_preset_airtime_us(
      rc::kRadioConfigTable[phy], static_cast<std::uint8_t>(octets));
  const sc::Tick ms = static_cast<sc::Tick>((us + 999U) / 1000U);
  return ((ms + kStep - 1U) / kStep) * kStep;
}

// AO_Radio_apply_config_now, then AO_Telemetry_on_radio_phy_applied: only a PHY change
// reaches the pump, and since W6 the session carries on (no pump_init, no
// pump_start_session). Unused: t, kept for the callers.
void apply(Side& s, std::uint8_t idx, sc::Tick t) {
  (void)t;
  if (idx == s.phy && idx == s.rx_phy) {
    return;
  }
  s.phy = idx;
  s.rx_phy = idx;
  s.armed = false;
  sa::pump_on_phy_applied(s.p);
}

// starcom_poll_mac_radio.
void poll(Side& s, sc::Tick t) {
  for (;;) {
    const auto n = sa::pump_poll_mac_notify(s.p);
    if (n == sc::MacNotify::none) {
      break;
    }
    if (n == sc::MacNotify::comm_change_apply_rx && s.p.pending_catalog_valid) {
      s.pend = s.p.pending_catalog_idx;
      s.rx_phy = s.pend;  // E63/E64: live caller RX hold retunes before E67
      s.armed = true;
    } else if (n == sc::MacNotify::comm_change_ok) {
      s.p.local_comm_change = false;
      s.armed = false;
      ++s.ok;
      apply(s, s.pend, t);
    } else if (n == sc::MacNotify::comm_change_revert) {
      s.armed = false;
      s.p.local_comm_change = false;
      ++s.revert;
      apply(s, sa::pump_hail_catalog_idx(s.p), t);
    } else if (n == sc::MacNotify::token_pass_limit) {
      // E83 (caller) or PA4 (responder): back to the initial Hail settings.
      s.armed = false;
      sa::pump_cancel_comm_change(s.p);
      ++s.token_limit;
      apply(s, sa::pump_hail_catalog_idx(s.p), t);
    } else if (n == sc::MacNotify::hail_fail) {
      sa::pump_start_session(s.p, s.station, t);
    } else if (n == sc::MacNotify::comm_change_failed) {
      sa::pump_cancel_comm_change(s.p);
      s.armed = false;
      ++s.cancelled;
    } else {
      /* other notifies: no adapter action */
    }
  }
  if (s.armed && !s.p.local_comm_change) {
    s.armed = false;
  }
  // E69 (ruling J4): responder applies TX and RX immediately upon receipt.
  if (s.p.remote_apply_now && s.p.pending_catalog_valid) {
    s.p.remote_apply_now = false;
    s.pend = s.p.pending_catalog_idx;
    ++s.remote_armed;
    ++s.remote_apply;
    apply(s, s.pend, t);
  }
}

struct Sim {
  Side stn{};
  Side veh{};
  sc::Tick t = 0;
  int drop_station_requests = 0;  // lose this many station request frames
  int drop_vehicle_responses = 0; // lose this many vehicle response frames on new PHY
  int requests_aired = 0;
  int echoes_aired = 0;
  // How the station got the send turn for each request it aired.
  std::array<sa::TurnCause, 8> request_turns{};
  sc::MacState veh_state_at_request = sc::MacState::s1;
  rc::TelemetryState telem{};
  // Operator `n` is taken after the ticks of a step, before the sends, the
  // same place as a CLI key between AO events.
  bool press_pending = false;
  std::uint8_t press_idx = 0;
  bool press_any_state = true;
  sc::MacState press_state = sc::MacState::s1;
  bool press_done = false;
  bool press_accepted = false;
  bool veh_deaf = false;  // the vehicle hears nothing, so it never answers a station frame

  void start() {
    stn.station = true;
    veh.station = false;
    boot(stn, 0);
    boot(veh, 0);
    telem.q_w = 32767;
  }

  void step() {
    t += kStep;
    sa::pump_tick(stn.p, t, stn.air.busy);
    poll(stn, t);
    sa::pump_tick(veh.p, t, veh.air.busy);
    poll(veh, t);
    if (press_pending && stn.p.mac.mode == sc::MacMode::active &&
        (press_any_state || stn.p.mac.state == press_state)) {
      press_pending = false;
      press_done = true;
      // AO_Telemetry_request_comm_change.
      press_accepted = sa::pump_begin_comm_change(stn.p, press_idx, t, stn.air.busy);
      poll(stn, t);
    }
    if ((t % kNavPeriod) == 0) {
      std::array<std::byte, 64> pkt{};
      const auto pn = sa::pump_pack_nav_packet(veh.p, pkt, telem);
      if (pn) {
        (void)sa::pump_submit_sdu(
            veh.p, std::span<const std::byte>(pkt.data(), *pn), true);
      }
    }
    end_air(stn, veh);
    end_air(veh, stn);
    start_station_air();
    start_vehicle_air();
  }

  // TxDone of a frame on air: the peer hears it if nothing spoiled it.
  void end_air(Side& tx, Side& rx) {
    if (!tx.air.busy || t < tx.air.end) {
      return;
    }
    tx.air.busy = false;
    sa::pump_spdu_air_complete(tx.p, t);
    sa::pump_check_no_frames_pending(tx.p, t, tx.air.busy);
    poll(tx, t);
    if (!tx.air.lost && rx.rx_phy == tx.air.phy && !(veh_deaf && !rx.station)) {
      sa::pump_handle_air(rx.p,
                          std::span<const std::byte>(tx.air.buf.data(),
                                                     tx.air.n));
      poll(rx, t);
    }
  }

  // 211.1-B-4 Table 3-3 receiver gate across every MODE (R-45).
  static bool rx_closed(Side const& s) {
    return !rc::radio_top::receiver_on(sa::pump_radio_controls(s.p));
  }

  // A new frame from tx, if its radio is free. Half duplex: if the peer is
  // on air, neither frame is heard.
  bool start_air(Side& tx, Side& rx) {
    if (tx.air.busy) {
      return false;
    }
    const auto n = sa::pump_air_to_send(tx.p, tx.air.buf);
    if (!n.has_value() || *n == 0) {
      return false;
    }
    poll(tx, t);
    tx.air.busy = true;
    tx.air.n = *n;
    tx.air.phy = tx.phy;
    tx.air.end = t + air_steps_ms(tx.phy, *n);
    tx.air.lost = rx.air.busy || rx_closed(rx) || rx.rx_phy != tx.phy;
    if (rx.air.busy) {
      rx.air.lost = true;
    }
    return true;
  }

  void start_station_air() {
    const bool request = stn.p.local_comm_change && stn.p.mac.y == 2 &&
                         sa::pump_fifo_source(stn.p) == sc::MacFifoSource::spdu;
    const sa::TurnCause turn = stn.p.turn_cause;
    // Count only a request on the vehicle RX PHY (a repeat on the old PHY
    // after the vehicle retuned does not reach it).
    if (!start_air(stn, veh) || !request || veh.rx_phy != stn.phy) {
      return;
    }
    if (static_cast<std::size_t>(requests_aired) < request_turns.size()) {
      request_turns[static_cast<std::size_t>(requests_aired)] = turn;
    }
    ++requests_aired;
    veh_state_at_request = veh.p.mac.state;
    if (drop_station_requests > 0) {
      --drop_station_requests;
      stn.air.lost = true;
    }
  }

  void start_vehicle_air() {
    // No echo: track if an E65 COMM_CHANGE were ever mistakenly sent by responder.
    const bool unexpected_echo = !veh.p.local_comm_change && veh.p.mac.y == 2 &&
                                 sa::pump_fifo_source(veh.p) == sc::MacFifoSource::spdu;
    if (!start_air(veh, stn)) {
      return;
    }
    if (unexpected_echo) {
      ++echoes_aired;
    }
    if (drop_vehicle_responses > 0 && stn.p.mac.y == 3 && veh.phy == stn.rx_phy) {
      --drop_vehicle_responses;
      veh.air.lost = true;
    }
  }

  void run_until(sc::Tick end) {
    while (t < end) {
      step();
    }
  }

  // Queue operator `n` for the next step (any state) or for state s.
  void arm_press(std::uint8_t idx) {
    press_pending = true;
    press_idx = idx;
    press_any_state = true;
    press_done = false;
    press_accepted = false;
  }

  void arm_press_in(std::uint8_t idx, sc::MacState s) {
    arm_press(idx);
    press_any_state = false;
    press_state = s;
  }

  // Step until the queued press is taken. False if it is not taken in time.
  bool run_until_pressed(sc::Tick limit) {
    while (t < limit && !press_done) {
      step();
    }
    return press_done;
  }

  // One hop: press in state s, then run long enough to finish.
  bool hop(std::uint8_t idx, sc::MacState s) {
    arm_press_in(idx, s);
    if (!run_until_pressed(t + 5000)) {
      return false;
    }
    run_until(t + 6500);
    return press_accepted;
  }
};

sc::Tick relock_ms(Sim& sim, sc::Tick t0, sc::Tick limit_ms);

// Station COMM_CHANGE P-frame, the same SPDU order as queueFromCv.
std::size_t station_request(std::uint8_t idx, std::span<std::byte> wire) {
  const auto cv = sa::pump_comm_value_for_catalog(idx);
  std::array<std::byte, 8> spdu{};
  std::size_t n = 0;
  std::array<std::byte, 2> b{};
  const auto add = [&](sc::Result<std::size_t> r) {
    if (r && *r == b.size()) {
      spdu[n] = b[0];
      spdu[n + 1] = b[1];
      n += b.size();
    }
  };
  add(sc::encodeSetPlExt(b, cv.pl_tx));
  add(sc::encodeSetPhy(b, cv.tx, true));
  add(sc::encodeSetPlExt(b, cv.pl_rx));
  add(sc::encodeSetPhy(b, cv.rx, false));
  sc::V3Fields hdr{};
  hdr.p_frame = true;
  hdr.qos_expedited = true;
  hdr.pcid = sa::kSoakPcid;
  hdr.scid = sc::Scid{1};
  hdr.destination = true;
  // 211.0-B-6 3.2.4.2.2: the directives go behind a Type 1 SPDU header.
  std::array<std::byte, 9> p_data{};
  const auto dn = sc::encodeType1Spdus(
      p_data, std::span<const std::byte>(spdu.data(), n));
  if (!dn) {
    return 0;
  }
  std::array<std::byte, 32> frame{};
  const auto vn =
      sc::encodeV3(frame, hdr, std::span<const std::byte>(p_data.data(), *dn));
  if (!vn) {
    return 0;
  }
  const auto pn =
      sc::encodePltu(wire, std::span<const std::byte>(frame.data(), *vn));
  return pn ? *pn : 0;
}

// Vehicle after its own send contact: token passed, S62, receive on.
void vehicle_in_s62(sa::BytePump& v) {
  sa::pump_init(v, sc::Scid{1}, sc::Scid{2});
  sa::pump_start_session(v, false, 0);
  sc::macOnHailReceived(v.mac, 1);
  (void)sa::pump_poll_mac_notify(v);
  const sc::Tick t_end = v.mac.mib.send_duration + 200;
  for (sc::Tick t = kStep; t <= t_end; t += kStep) {
    sa::pump_tick(v, t);
    std::array<std::byte, 255> dump{};
    (void)sa::pump_air_to_send(v, dump);
    if (sa::pump_mac_phy(v).receive && v.mac.state == sc::MacState::s62) {
      return;
    }
  }
}

// Airtime in whole ms (ceil), the same rounding as flight_mac_mib.
sc::Tick airtime_ms(rc::RadioConfigEntry const& e, std::uint8_t octets) {
  const auto us = rc::radio_config_nav_airtime_us(e.sf, e.bw_khz, octets);
  return static_cast<sc::Tick>((us + 999U) / 1000U);
}

// Station P-frame with SET CONTROL PARAMETERS Token = Transmit (E39 token).
std::size_t token_frame(std::span<std::byte> wire) {
  std::array<std::byte, 2> b{};
  sc::MacControlParams cp{};
  cp.pass = true;
  if (!sc::encodeSetControl(b, cp)) {
    return 0;
  }
  std::array<std::byte, 3> p_data{};
  if (!sc::encodeType1Spdus(p_data, b)) {  // 211.0-B-6 3.2.4.2.2
    return 0;
  }
  sc::V3Fields hdr{};
  hdr.p_frame = true;
  hdr.qos_expedited = true;
  hdr.pcid = sa::kSoakPcid;
  hdr.scid = sc::Scid{2};
  hdr.destination = true;
  std::array<std::byte, 16> frame{};
  const auto vn = sc::encodeV3(frame, hdr, p_data);
  if (!vn) {
    return 0;
  }
  const auto pn =
      sc::encodePltu(wire, std::span<const std::byte>(frame.data(), *vn));
  return pn ? *pn : 0;
}

// Step the Sim until the station opens a new receive window (E67 or E43:
// S58 to S62, WT = Receive_Duration). Returns false on timeout.
bool run_to_station_rx_open(Sim& sim, sc::Tick limit) {
  sc::MacState prev = sim.stn.p.mac.state;
  while (sim.t < limit) {
    sim.step();
    const auto now = sim.stn.p.mac.state;
    if (now == sc::MacState::s62 && prev == sc::MacState::s58) {
      return true;
    }
    prev = now;
  }
  return false;
}

struct ContactResult {
  bool held = false;  // station stayed in receive until the token arrived
  sc::MacState end = sc::MacState::s1;
  sa::TurnCause cause = sa::TurnCause::none;
};

// One worst-case vehicle contact on preset e, against the station receive
// window (211.0-B-6 6.2.4.17 and 6.2.4.18). The vehicle got the token when
// the station FIFO went empty, Tail_Idle_Duration before the window opened.
// It sends nav PLTUs at the preset rate. The last one starts lead ms before
// its Send_Duration ends (E38 does not cut a frame on air). Then the PLCW and
// the E39 token leave. Frames reach the station at their end of air. The
// station runs alone at 1 ms steps from the window open.
ContactResult run_contact(Sim& sim, rc::RadioConfigEntry const& e,
                          sc::Tick lead) {
  ContactResult r{};
  if (!run_to_station_rx_open(sim, sim.t + 10000)) {
    return r;
  }
  sa::BytePump& stn = sim.stn.p;
  const sc::Tick t0 = sim.t;
  const auto& vm = sim.veh.p.mac.mib;
  const sc::Tick nav_ms = 1000U / e.nav_rate_hz;
  const sc::Tick frame_ms = airtime_ms(e, rc::kRadioConfigNavPltuBytes);
  const sc::Tick report_ms = airtime_ms(e, sa::kReportPltuBytes);
  const sc::Tick s50 = t0 - stn.mac.mib.tail_idle_duration +
                       vm.carrier_only_duration +
                       vm.acquisition_idle_duration;
  const sc::Tick e38 = s50 + vm.send_duration;
  const sc::Tick last_start = e38 - lead;
  const sc::Tick plcw_done = last_start + frame_ms + report_ms;
  const sc::Tick token_done = plcw_done + report_ms;
  std::array<std::byte, 255> nav{};
  const auto nn = sa::pump_encode_nav(sim.veh.p, nav, sim.telem);
  std::array<std::byte, 32> tok{};
  const auto tn = token_frame(tok);
  if (!nn || *nn == 0 || tn == 0) {
    return r;
  }
  const auto nav_span = std::span<const std::byte>(nav.data(), *nn);
  // End-of-air times of the nav PLTUs, last one first.
  std::array<sc::Tick, 64> nav_done{};
  std::size_t n_nav = 0;
  for (sc::Tick start = last_start; start >= s50 && n_nav < nav_done.size();
       start -= nav_ms) {
    nav_done[n_nav++] = start + frame_ms;
    if (start < nav_ms) {
      break;
    }
  }
  r.held = true;
  for (sc::Tick t = t0 + 1U; t <= token_done + 50U; ++t) {
    sa::pump_tick(stn, t);
    bool nav_end = false;
    for (std::size_t k = 0; k < n_nav; ++k) {
      nav_end = nav_end || (nav_done[k] == t);
    }
    if (nav_end || t == plcw_done) {
      sa::pump_handle_air(stn, nav_span);
    }
    if (t == token_done) {
      sa::pump_handle_air(stn, std::span<const std::byte>(tok.data(), tn));
      r.end = stn.mac.state;
      r.cause = stn.turn_cause;
      break;
    }
    const auto st = stn.mac.state;
    if (st != sc::MacState::s60 && st != sc::MacState::s61 &&
        st != sc::MacState::s62) {
      r.held = false;
    }
  }
  return r;
}

}  // namespace

// fe197949 put macOnValidFrame after dispatch. A request heard in S62 then
// fell into the S62 branch and E69 did not run. Fix: 211.0 table 6-10 E47
// (S62 to S61) before dispatch, then table 6-11 E69 in S61.
TEST(StarcomCommChange, VehicleInS62TakesStationRequest) {
  static sa::BytePump veh{};
  vehicle_in_s62(veh);
  ASSERT_EQ(veh.mac.state, sc::MacState::s62);
  ASSERT_EQ(veh.mac.y, 0);
  std::array<std::byte, 255> wire{};
  const auto n = station_request(kIdx500, wire);
  ASSERT_GT(n, 0U);
  sa::pump_handle_air(veh, std::span<const std::byte>(wire.data(), n));
  EXPECT_TRUE(veh.remote_apply_now);
  EXPECT_TRUE(veh.pending_catalog_valid);
  EXPECT_EQ(veh.pending_catalog_idx, kIdx500);
  EXPECT_EQ(veh.mac.state, sc::MacState::s51);  // E69
  EXPECT_EQ(veh.mac.y, 0);                      // no echo
  // Table 6-11 E69 loads the TX and the RX values in one event. The first
  // SPDU (SET PL) triggers E69 -> S51; remaining SPDUs in the same frame are
  // skipped without spurious drop events.
  ASSERT_TRUE(veh.mac.pending_cv_valid);
  EXPECT_TRUE(veh.mac.pending_cv.has_pl_tx);
  EXPECT_TRUE(veh.mac.pending_cv.has_pl_rx);
  EXPECT_EQ(sa::pump_catalog_from_pl(veh.mac.pending_cv.pl_tx), kIdx500);
  EXPECT_EQ(sa::pump_catalog_from_pl(veh.mac.pending_cv.pl_rx), kIdx500);
  EXPECT_EQ(veh.cc_drop_n, 0U);
}

TEST(StarcomCommChange, VehicleInS60TakesStationRequest) {
  static sa::BytePump veh{};
  vehicle_in_s62(veh);
  sc::macOnValidFrame(veh.mac, veh.mac.last_now);
  ASSERT_EQ(veh.mac.state, sc::MacState::s60);
  std::array<std::byte, 255> wire{};
  const auto n = station_request(kIdx500, wire);
  sa::pump_handle_air(veh, std::span<const std::byte>(wire.data(), n));
  EXPECT_TRUE(veh.remote_apply_now);
  EXPECT_EQ(veh.mac.state, sc::MacState::s51);
}

// 211.0-B-6 6.3.3.2.1 and 6.3.3.1.3: the same SET PL / TX / RX directives
// carry a hail and a COMM_CHANGE, so the state tells them apart, not the
// preset (Duke, 2026-11-28). The hail value is the boot default (ruling HC1),
// so a request for that preset in an established session is an ordinary
// COMM_CHANGE: table 6-11 E69 (load the Comm Value Buffer, NEED_PLCW).
void expect_e69_to(sa::BytePump const& veh, std::uint8_t idx) {
  EXPECT_TRUE(veh.remote_apply_now);
  EXPECT_TRUE(veh.pending_catalog_valid);
  EXPECT_EQ(veh.pending_catalog_idx, idx);
  EXPECT_EQ(veh.mac.state, sc::MacState::s51);  // E69
  EXPECT_EQ(veh.mac.y, 0);                      // no echo
  EXPECT_TRUE(veh.copp.sys.need_plcw);
  EXPECT_EQ(veh.turn_cause, sa::TurnCause::remote_comm_change);
  EXPECT_EQ(sa::pump_hail_catalog_idx(veh), kIdx250);  // HC1: unchanged
}

// Heard in S62: E47 (S62 to S61) runs first, then E69 in S61.
TEST(StarcomCommChange, HailPresetInS62IsE69) {
  static sa::BytePump veh{};
  vehicle_in_s62(veh);
  ASSERT_EQ(veh.mac.state, sc::MacState::s62);
  ASSERT_EQ(sa::pump_hail_catalog_idx(veh), kIdx250);
  std::array<std::byte, 255> wire{};
  const auto n = station_request(kIdx250, wire);
  ASSERT_GT(n, 0U);
  sa::pump_handle_air(veh, std::span<const std::byte>(wire.data(), n));
  expect_e69_to(veh, kIdx250);
  EXPECT_NE(sa::pump_poll_mac_notify(veh), sc::MacNotify::hail_ok);
}

// A hop back to the default preset, heard in S60.
TEST(StarcomCommChange, HopBackToDefaultInS60IsE69) {
  static sa::BytePump veh{};
  vehicle_in_s62(veh);
  sc::macOnValidFrame(veh.mac, veh.mac.last_now);
  ASSERT_EQ(veh.mac.state, sc::MacState::s60);
  std::array<std::byte, 255> wire{};
  const auto n = station_request(kIdx250, wire);
  ASSERT_GT(n, 0U);
  sa::pump_handle_air(veh, std::span<const std::byte>(wire.data(), n));
  expect_e69_to(veh, kIdx250);
  EXPECT_NE(sa::pump_poll_mac_notify(veh), sc::MacNotify::hail_ok);
}

// A hop back to the default preset, heard in S61.
TEST(StarcomCommChange, HopBackToDefaultInS61IsE69) {
  static sa::BytePump veh{};
  vehicle_in_s62(veh);
  sc::macSetCarrierAcquired(veh.mac, true, veh.mac.last_now);  // E47
  ASSERT_EQ(veh.mac.state, sc::MacState::s61);
  std::array<std::byte, 255> wire{};
  const auto n = station_request(kIdx250, wire);
  ASSERT_GT(n, 0U);
  sa::pump_handle_air(veh, std::span<const std::byte>(wire.data(), n));
  expect_e69_to(veh, kIdx250);
  EXPECT_NE(sa::pump_poll_mac_notify(veh), sc::MacNotify::hail_ok);
}

// The same directives in S2 Waiting for Hail (MODE connecting-L) are a hail,
// table 6-10 E30, whatever preset they name. No E69, no remote apply.
TEST(StarcomCommChange, DirectivesInS2AreHail) {
  for (const std::uint8_t idx : {kIdx250, kIdx500}) {
    SCOPED_TRACE(idx);
    static sa::BytePump veh{};
    sa::pump_init(veh, sc::Scid{1}, sc::Scid{2});
    sa::pump_start_session(veh, false, 0);
    ASSERT_EQ(veh.mac.state, sc::MacState::s2);
    ASSERT_EQ(veh.mac.mode, sc::MacMode::connecting_l);
    std::array<std::byte, 255> wire{};
    const auto n = station_request(idx, wire);
    ASSERT_GT(n, 0U);
    sa::pump_handle_air(veh, std::span<const std::byte>(wire.data(), n));
    EXPECT_EQ(sa::pump_poll_mac_notify(veh), sc::MacNotify::hail_ok);
    EXPECT_EQ(veh.mac.state, sc::MacState::s51);  // E30
    EXPECT_EQ(veh.mac.y, 0);
    EXPECT_FALSE(veh.remote_apply_now);
    EXPECT_FALSE(veh.pending_catalog_valid);
    EXPECT_EQ(sa::pump_hail_catalog_idx(veh), kIdx250);
  }
}

// In S50 to S52 this side holds the send turn. The directives are neither a
// hail (only S2) nor E69 (only S60 or S61), even when they name the hail
// preset: they are dropped and logged, and the session stays as it was.
TEST(StarcomCommChange, HailPresetInS51IsDropped) {
  static sa::BytePump veh{};
  sa::pump_init(veh, sc::Scid{1}, sc::Scid{2});
  sa::pump_start_session(veh, false, 0);
  sc::macOnHailReceived(veh.mac, 1);
  ASSERT_EQ(sa::pump_poll_mac_notify(veh), sc::MacNotify::hail_ok);
  ASSERT_EQ(veh.mac.state, sc::MacState::s51);
  const auto drops = veh.cc_drop_n;
  std::array<std::byte, 255> wire{};
  const auto n = station_request(kIdx250, wire);
  ASSERT_GT(n, 0U);
  sa::pump_handle_air(veh, std::span<const std::byte>(wire.data(), n));
  EXPECT_NE(sa::pump_poll_mac_notify(veh), sc::MacNotify::hail_ok);
  EXPECT_EQ(veh.mac.state, sc::MacState::s51);
  EXPECT_FALSE(veh.remote_apply_now);
  EXPECT_EQ(veh.cc_drop_why, sa::CommChangeDrop::not_s60_61);
  EXPECT_EQ(veh.cc_drop_n, drops + 4U);
}

// Operator `n` while the station receives (the usual case), three hops.
TEST(StarcomCommChange, StationInitiatedHopEndToEnd) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp);
  const std::array<std::uint8_t, 3> path{kIdx500, kIdx125, kIdx250};
  int hops = 0;
  for (const std::uint8_t idx : path) {
    ASSERT_TRUE(sim.hop(idx, sc::MacState::s60));
    ++hops;
    EXPECT_EQ(sim.stn.phy, idx);
    EXPECT_EQ(sim.veh.phy, idx);
    EXPECT_EQ(sim.stn.ok, hops);
    EXPECT_EQ(sim.veh.remote_apply, hops);
    EXPECT_FALSE(sim.stn.armed);
    EXPECT_EQ(sa::pump_hail_catalog_idx(sim.stn.p), kIdx250);
    EXPECT_EQ(sa::pump_hail_catalog_idx(sim.veh.p), kIdx250);
  }
  EXPECT_TRUE(sim.veh_state_at_request == sc::MacState::s60 ||
              sim.veh_state_at_request == sc::MacState::s62);
  EXPECT_EQ(sim.echoes_aired, 0);
  EXPECT_EQ(sim.stn.revert, 0);
  EXPECT_EQ(sim.stn.cancelled, 0);
}

// Same path with `n` in the station send contact (E63).
TEST(StarcomCommChange, StationInitiatedHopFromS50) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp);
  const std::array<std::uint8_t, 3> path{kIdx500, kIdx125, kIdx250};
  for (const std::uint8_t idx : path) {
    ASSERT_TRUE(sim.hop(idx, sc::MacState::s50));
    EXPECT_EQ(sim.stn.phy, idx);
    EXPECT_EQ(sim.veh.phy, idx);
  }
  EXPECT_EQ(sim.stn.ok, 3);
  EXPECT_EQ(sim.veh.remote_apply, 3);
}

// Bench 2026-11-25 shape: hop 1 then more hops pressed while receiving.
TEST(StarcomCommChange, SecondHopAfterFirstCompletes) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp);
  ASSERT_TRUE(sim.hop(kIdx500, sc::MacState::s50));
  ASSERT_EQ(sim.veh.phy, kIdx500);
  ASSERT_TRUE(sim.hop(kIdx125, sc::MacState::s60));
  EXPECT_EQ(sim.stn.phy, kIdx125);
  EXPECT_EQ(sim.veh.phy, kIdx125);
  EXPECT_EQ(sim.veh.remote_armed, 2);
  EXPECT_EQ(sim.echoes_aired, 0);
}

// Press time over one full contact cycle. Every accepted press completes.
TEST(StarcomCommChange, PressTimeSweep) {
  constexpr sc::Tick kCycleSpan = 1500;
  int accepted = 0;
  int completed = 0;
  int refused = 0;
  for (sc::Tick off = 0; off < kCycleSpan; off += kStep) {
    SCOPED_TRACE(off);
    static Sim sim{};
    sim = Sim{};
    sim.start();
    sim.run_until(kSessionUp + off);
    sim.arm_press(kIdx500);
    ASSERT_TRUE(sim.run_until_pressed(sim.t + 5000));
    if (sim.press_accepted) {
      ++accepted;
      sim.run_until(sim.t + 3000);
      if (sim.stn.phy == kIdx500 && sim.veh.phy == kIdx500) {
        ++completed;
      }
    } else {
      ++refused;
      // A refused press leaves the link up and unchanged.
      sim.run_until(sim.t + 3000);
      EXPECT_EQ(sim.stn.phy, kIdx250);
      EXPECT_FALSE(sim.stn.armed);
    }
  }
  EXPECT_EQ(completed, accepted);
  // A press in S56 with Y=0 is held, not refused (PressInS56IsHeldUntilS56Ends), so no press in the cycle is refused.
  EXPECT_EQ(refused, 0);
  EXPECT_EQ(accepted, static_cast<int>(kCycleSpan / kStep));
}

// Step until the station waits for the echo (S62, Y=3).
void run_until_station_waits(Sim& sim) {
  const sc::Tick limit = sim.t + 10000;
  while (!(sim.stn.p.mac.state == sc::MacState::s62 &&
           sim.stn.p.mac.y == 3) &&
         sim.t < limit) {
    sim.step();
  }
}

// One P-frame or U-frame from the vehicle (SCID 2 to the station).
std::size_t vehicle_frame(bool p_frame, std::span<const std::byte> data,
                          std::span<std::byte> wire) {
  sc::V3Fields hdr{};
  hdr.p_frame = p_frame;
  hdr.qos_expedited = true;
  hdr.pcid = sa::kSoakPcid;
  hdr.scid = sc::Scid{2};
  hdr.destination = true;
  std::array<std::byte, 64> frame{};
  const auto fn = sc::encodeV3(frame, hdr, data);
  if (!fn) {
    return 0;
  }
  const auto n =
      sc::encodePltu(wire, std::span<const std::byte>(frame.data(), *fn));
  return n ? *n : 0;
}

// 211.0-B-6 §6.2.4.8 / Table 6-11 E68: with caller RX already on the new
// settings (E63/E64), any valid frame (including a SET CONTROL token) confirms
// E68 first (E47 -> E68 -> S60 Y=0) and then delivers E49 -> S51.
TEST(StarcomCommChange, TokenOnNewRxRunsE68ThenE49) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp);
  sim.arm_press_in(kIdx500, sc::MacState::s60);
  ASSERT_TRUE(sim.run_until_pressed(sim.t + 5000));
  ASSERT_TRUE(sim.press_accepted);
  run_until_station_waits(sim);
  ASSERT_EQ(sim.stn.p.mac.y, 3);
  sc::MacControlParams ctl{};
  ctl.pass = true;
  std::array<std::byte, 2> spdu{};
  ASSERT_TRUE(sc::encodeSetControl(spdu, ctl).has_value());
  std::array<std::byte, 3> p_data{};  // 211.0-B-6 3.2.4.2.2: Type 1 SPDU
  ASSERT_TRUE(sc::encodeType1Spdus(p_data, spdu).has_value());
  std::array<std::byte, 255> wire{};
  const auto n = vehicle_frame(true, p_data, wire);
  ASSERT_GT(n, 0U);
  sa::pump_handle_air(sim.stn.p, std::span<const std::byte>(wire.data(), n));
  EXPECT_EQ(sim.stn.p.mac.y, 0);
  EXPECT_EQ(sim.stn.p.mac.state, sc::MacState::s51);  // E68 (S60) then E49 (S51)
  EXPECT_EQ(sa::pump_poll_mac_notify(sim.stn.p),
            sc::MacNotify::comm_change_ok);
}

// 211.0-B-6 §6.2.4.8: any valid data frame on the new RX settings confirms E68.
TEST(StarcomCommChange, AnyValidFrameOnNewRxConfirmsHop) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp);
  sim.arm_press_in(kIdx500, sc::MacState::s60);
  ASSERT_TRUE(sim.run_until_pressed(sim.t + 5000));
  run_until_station_waits(sim);
  ASSERT_EQ(sim.stn.p.mac.y, 3);
  const std::array<std::byte, 8> nav{};
  std::array<std::byte, 255> wire{};
  const auto n = vehicle_frame(false, nav, wire);
  ASSERT_GT(n, 0U);
  sa::pump_handle_air(sim.stn.p, std::span<const std::byte>(wire.data(), n));
  EXPECT_EQ(sim.stn.p.mac.y, 0);
  EXPECT_EQ(sim.stn.p.mac.state, sc::MacState::s60);  // E47 then E68
  EXPECT_EQ(sa::pump_poll_mac_notify(sim.stn.p),
            sc::MacNotify::comm_change_ok);
}

// The request is lost; the vehicle stays on the old PHY while caller listens on
// the new RX settings (no frame arrives on new RX). With Comm_Change_Lifetime 0
// and no frame on new RX, S62 expires (E50) and reverts (comm_change_revert)
// back to the hail preset, then the next press completes.
TEST(StarcomCommChange, LostRequestRevertsToHailAndRecovers) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp);
  sim.stn.p.mac.mib.comm_change_lifetime = 0;  // send once, no repeat
  sim.drop_station_requests = 1;
  ASSERT_TRUE(sim.hop(kIdx500, sc::MacState::s60));
  EXPECT_EQ(sim.requests_aired, 1);
  EXPECT_EQ(sim.stn.revert, 1);
  EXPECT_EQ(sim.stn.ok, 0);
  EXPECT_FALSE(sim.stn.armed);
  EXPECT_FALSE(sim.stn.p.local_comm_change);
  EXPECT_EQ(sim.stn.p.mac.y, 0);
  EXPECT_EQ(sim.stn.phy, kIdx250);
  EXPECT_EQ(sim.stn.rx_phy, kIdx250);
  EXPECT_EQ(sim.veh.phy, kIdx250);
  EXPECT_EQ(sa::pump_catalog_from_pl(sim.stn.p.mac.hail_cv.pl_tx), kIdx250);
  // Step 3c: S80 Reconnect holds caller silent for Reconnect_Wait_Duration until
  // the responder reaches S2, so E84 re-hail does not trigger E69 on kIdx250.
  EXPECT_EQ(sim.veh.remote_armed, 0);
  ASSERT_NE(relock_ms(sim, sim.t, 20000), 0U);
  ASSERT_TRUE(sim.hop(kIdx500, sc::MacState::s60));
  EXPECT_EQ(sim.stn.phy, kIdx500);
  EXPECT_EQ(sim.veh.phy, kIdx500);
}

// 211.0 6.2.4.10.2: with Comm_Change_Lifetime 1 (one repeat), caller keeps TX on
// the old PHY so after E50 -> S51 -> S52 -> S50 -> E65 the repeat still goes out
// on the old PHY and reaches the responder if the first request was lost.
TEST(StarcomCommChange, LostRequestRepeatsOnOldTxAndCompletes) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp);
  sim.stn.p.mac.mib.comm_change_lifetime = 1;
  sim.drop_station_requests = 1;
  ASSERT_TRUE(sim.hop(kIdx500, sc::MacState::s60));
  EXPECT_EQ(sim.requests_aired, 2);
  EXPECT_EQ(sim.stn.revert, 0);
  EXPECT_EQ(sim.stn.ok, 1);
  EXPECT_EQ(sim.echoes_aired, 0);
  EXPECT_EQ(sim.stn.phy, kIdx500);
  EXPECT_EQ(sim.stn.rx_phy, kIdx500);
  EXPECT_EQ(sim.veh.phy, kIdx500);
}

// R-71 eliminated: without COMM_CHANGE echo, losing the first frame the vehicle
// sends on the new PHY (PLCW or nav) does not break the hop; the next frame
// on the new PHY confirms E68 and completes the hop cleanly.
TEST(StarcomCommChange, LostFirstResponseFrameStillCompletesHop) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp);
  sim.drop_vehicle_responses = 1;
  ASSERT_TRUE(sim.hop(kIdx500, sc::MacState::s60));
  EXPECT_EQ(sim.requests_aired, 1);
  EXPECT_EQ(sim.echoes_aired, 0);
  EXPECT_EQ(sim.veh.remote_apply, 1);
  EXPECT_EQ(sim.stn.revert, 0);
  EXPECT_EQ(sim.stn.cancelled, 0);
  EXPECT_EQ(sim.stn.ok, 1);
  EXPECT_EQ(sim.stn.phy, kIdx500);
  EXPECT_EQ(sim.stn.rx_phy, kIdx500);
  EXPECT_EQ(sim.veh.phy, kIdx500);
  EXPECT_EQ(sim.stn.p.mac.mode, sc::MacMode::active);
  EXPECT_EQ(sim.veh.p.mac.mode, sc::MacMode::active);
}

// 211.0 table 6-10 E42 leaves S56 only with Y=0, and the book has no row that takes Y=1 out of S56 (the chart reproduces
// the book; plan ITEM3_STARS_CODEGEN_ROUTE_PLAN_2026-11-28.md section 7). A press in S56 is accepted and held. E62 runs
// when S56 ends, and the hop completes. This replaces the refusal of R-37.
TEST(StarcomCommChange, PressInS56IsHeldUntilS56Ends) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp);
  sim.arm_press_in(kIdx500, sc::MacState::s56);
  ASSERT_TRUE(sim.run_until_pressed(sim.t + 5000));
  EXPECT_TRUE(sim.press_accepted);
  EXPECT_TRUE(sim.stn.p.cc_held);
  EXPECT_TRUE(sim.stn.p.local_comm_change);
  EXPECT_EQ(sim.stn.p.mac.y, 0);  // E62 has not run: Y=1 in S56 would have no exit
  // PA2: a second press while the first waits is refused and does not replace it.
  EXPECT_FALSE(sa::pump_begin_comm_change(sim.stn.p, kIdx125, sim.t));
  EXPECT_EQ(sim.stn.p.cc_held_idx, kIdx500);
  // S56 ends, E62 runs, and the hop completes with the first press's value.
  sim.run_until(sim.t + 3000);
  EXPECT_FALSE(sim.stn.p.cc_held);
  EXPECT_EQ(sim.stn.phy, kIdx500);
  EXPECT_EQ(sim.veh.phy, kIdx500);
  EXPECT_NE(sim.stn.p.mac.state, sc::MacState::s56);
  // The next press completes too.
  ASSERT_TRUE(sim.hop(kIdx125, sc::MacState::s60));
  EXPECT_EQ(sim.veh.phy, kIdx125);
}

// PA2 (CONFORMANCE C8): a press while a change is in progress (Y != 0) is refused. The first press is not replaced:
// before this, the second press overwrote the Comm Value Buffer.
TEST(StarcomCommChange, PressWhileChangeInProgressIsRefused) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp);
  sim.arm_press_in(kIdx500, sc::MacState::s60);
  ASSERT_TRUE(sim.run_until_pressed(sim.t + 5000));
  ASSERT_TRUE(sim.press_accepted);
  ASSERT_NE(sim.stn.p.mac.y, 0);
  EXPECT_FALSE(sa::pump_begin_comm_change(sim.stn.p, kIdx125, sim.t));
  EXPECT_EQ(sim.stn.p.pending_catalog_idx, kIdx500);
  EXPECT_TRUE(sim.stn.p.local_comm_change);
  sim.run_until(sim.t + 3000);
  EXPECT_EQ(sim.stn.phy, kIdx500);
  EXPECT_EQ(sim.veh.phy, kIdx500);
}

// PA3 (Duke, 2026-11-28; extends PA2): a press in S56 with Y=2, the state E65 leaves S50 in, gets the same refusal as
// in S50. It is not held (a press in S56 with Y=0 is held, PressInS56IsHeldUntilS56Ends).
TEST(StarcomCommChange, PressInS56WithY2IsRefusedNotHeld) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp);
  ASSERT_FALSE(sim.stn.p.local_comm_change);
  sim.stn.p.mac.state = sc::MacState::s56;
  sim.stn.p.mac.y = 2;
  EXPECT_FALSE(sa::pump_begin_comm_change(sim.stn.p, kIdx125, sim.t));
  EXPECT_FALSE(sim.stn.p.cc_held);
  EXPECT_FALSE(sim.stn.p.local_comm_change);
  EXPECT_EQ(sim.stn.p.mac.y, 2);
  EXPECT_EQ(sim.stn.p.mac.state, sc::MacState::s56);
}

// A new session ends a hop in flight.
TEST(StarcomCommChange, StartSessionClearsHop) {
  static sa::BytePump stn{};
  sa::pump_init(stn, sc::Scid{2}, sc::Scid{1});
  stn.local_comm_change = true;
  stn.cc_held = true;
  stn.remote_apply_now = true;
  sa::pump_start_session(stn, true, 0);
  EXPECT_FALSE(stn.local_comm_change);
  EXPECT_FALSE(stn.cc_held);
  EXPECT_FALSE(stn.remote_apply_now);
}

// R-37 log: a COMM_CHANGE that reaches the vehicle while it holds the send
// turn (S50) does not start E69 (211.0-B-6 table 6-11). The pump records
// the drop and its state for the AO log.
TEST(StarcomCommChange, DropInS50IsRecorded) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp);
  while (sim.veh.p.mac.state != sc::MacState::s50 && sim.t < kSessionUp + 5000) {
    sim.step();
  }
  ASSERT_EQ(sim.veh.p.mac.state, sc::MacState::s50);
  std::array<std::byte, 255> wire{};
  const auto n = station_request(kIdx500, wire);
  ASSERT_GT(n, 0U);
  sim.veh.p.cc_drop_new = false;
  sa::pump_handle_air(sim.veh.p, std::span<const std::byte>(wire.data(), n));
  EXPECT_TRUE(sim.veh.p.cc_drop_new);
  EXPECT_EQ(sim.veh.p.cc_drop_state, sc::MacState::s50);
  EXPECT_EQ(sim.veh.p.cc_drop_why, sa::CommChangeDrop::not_s60_61);
  EXPECT_FALSE(sim.veh.p.remote_apply_now);
  EXPECT_EQ(sim.veh.p.mac.y, 0);
}

// R-37 log: each dropped SPDU is one event with the frame catalog idx, its
// position and its directive type (queueFromCv order), and the device ms.
TEST(StarcomCommChange, DropEventsNameEachSpdu) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp);
  while (sim.veh.p.mac.state != sc::MacState::s50 && sim.t < kSessionUp + 5000) {
    sim.step();
  }
  ASSERT_EQ(sim.veh.p.mac.state, sc::MacState::s50);
  sa::PumpEvent e{};
  while (sa::pump_take_event(sim.veh.p, e)) {
  }
  std::array<std::byte, 255> wire{};
  const auto n = station_request(kIdx500, wire);
  ASSERT_GT(n, 0U);
  sa::pump_handle_air(sim.veh.p, std::span<const std::byte>(wire.data(), n));
  const std::array<std::uint8_t, 4> types{
      sc::kSetPlExtDirectiveType, sc::kSetTxDirectiveType,
      sc::kSetPlExtDirectiveType, sc::kSetRxDirectiveType};
  for (std::size_t i = 0; i < types.size(); ++i) {
    ASSERT_TRUE(sa::pump_take_event(sim.veh.p, e));
    EXPECT_EQ(e.turn, sa::TurnEvent::none);
    EXPECT_EQ(e.state, sc::MacState::s50);
    EXPECT_EQ(e.why, sa::CommChangeDrop::not_s60_61);
    EXPECT_EQ(e.idx, kIdx500);
    EXPECT_EQ(e.cmd_pos, i + 1U);
    EXPECT_EQ(e.cmd_n, 4U);
    EXPECT_EQ(e.cmd_type, types[i]);
    EXPECT_EQ(e.t, sim.veh.p.mac.last_now);
  }
  EXPECT_FALSE(sa::pump_take_event(sim.veh.p, e));
}

// R-37 log: the ring keeps the turn events of a contact cycle in order.
// A full ring counts the events it does not keep.
TEST(StarcomCommChange, TurnEventsReachTheRing) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp);
  sa::PumpEvent e{};
  while (sa::pump_take_event(sim.stn.p, e)) {
  }
  const std::uint32_t lost0 = sim.stn.p.ev_lost;
  bool e49 = false;
  bool s50 = false;
  bool s62 = false;
  sc::Tick last_t = 0;
  for (int k = 0; k < 400; ++k) {
    sim.step();
    while (sa::pump_take_event(sim.stn.p, e)) {
      EXPECT_GE(e.t, last_t);
      last_t = e.t;
      e49 = e49 || e.turn == sa::TurnEvent::e49;
      s50 = s50 || e.turn == sa::TurnEvent::enter_s50;
      s62 = s62 || e.turn == sa::TurnEvent::enter_s62;
    }
  }
  EXPECT_TRUE(e49);
  EXPECT_TRUE(s50);
  EXPECT_TRUE(s62);
  EXPECT_EQ(sim.stn.p.ev_lost, lost0);
  sim.run_until(sim.t + 30000);  // no drain: the ring fills
  EXPECT_EQ(sim.stn.p.ev_len, sa::kPumpEventCap);
  EXPECT_GT(sim.stn.p.ev_lost, lost0);
}

// R-37 log: the station records the COMM_CHANGE send (table 6-11 E65), its
// state and how it got the send turn. A press in S60 can land anywhere in
// the station receive window; the request leaves when that window ends
// (E49, then the lead-in). So wait for the send, bounded by one window and
// the lead-in, not for a fixed time. Sweep where the press lands.
TEST(StarcomCommChange, SendIsRecorded) {
  for (sc::Tick settle = 3000; settle <= 8000; settle += 500) {
    for (sc::Tick phase = 0; phase < kNavPeriod; phase += kStep) {
      static Sim sim{};
      sim = Sim{};
      sim.start();
      sim.run_until(kSessionUp);
      sim.arm_press_in(kIdx500, sc::MacState::s60);
      ASSERT_TRUE(sim.run_until_pressed(sim.t + 5000));
      sim.run_until(sim.t + settle + phase);
      ASSERT_EQ(sim.stn.phy, kIdx500) << settle << " " << phase;
      // The hop re-inits the pump. Check the record from a hop that fails.
      sim.drop_station_requests = 1;
      sim.stn.p.mac.mib.comm_change_lifetime = 0;
      sim.stn.p.cc_sent_new = false;
      sim.arm_press_in(kIdx250, sc::MacState::s60);
      ASSERT_TRUE(sim.run_until_pressed(sim.t + 5000));
      ASSERT_TRUE(sim.press_accepted);
      const sc::Tick limit = sim.t + sim.stn.p.mac.mib.receive_duration +
                             sa::kCarrierOnlyMs + sa::kAcquisitionIdleMs +
                             kStep;
      while (sim.t < limit && !sim.stn.p.cc_sent_new) {
        sim.step();
      }
      EXPECT_TRUE(sim.stn.p.cc_sent_new) << settle << " " << phase;
      EXPECT_EQ(sim.stn.p.cc_sent_n, 0U);
      EXPECT_EQ(sim.stn.p.cc_sent_state, sc::MacState::s56);
      EXPECT_NE(sim.stn.p.cc_sent_turn, sa::TurnCause::none);
    }
  }
}

// R-37 overrun. The station receive window must hold one worst-case vehicle
// contact on every preset in the rate table, so the timer back-up (E48 or
// E50) does not take the turn while the vehicle still sends. 211.0-B-6
// 6.2.4.18; 210.0-G-2 4.1.6.5.3 (the token is the primary turnaround).
// Bench 134db12d: hops from 125/5 and 250/10 failed.
// R-37 hop 12 (bench 2026-11-25): the window must also hold a vehicle
// timer contact after a lost station frame. That is the vehicle
// Receive_Duration (from its own S62 entry, before the station E67), E48 or
// E50, S51 and S52, Send_Duration, one nav PLTU still on air, the PLCW and
// the token.
TEST(StarcomCommChange, StationWindowHoldsWorstContactAllPresets) {
  {
    static Sim sim{};
    sim = Sim{};
    sim.start();
    const auto& sm = sim.stn.p.mac.mib;
    const auto& vm = sim.veh.p.mac.mib;
    for (std::size_t i = 0; i < rc::kRadioConfigTableSize; ++i) {
      const auto& e = rc::kRadioConfigTable[i];
      const sc::Tick timer_contact =
          vm.receive_duration + vm.carrier_only_duration +
          vm.acquisition_idle_duration + vm.send_duration +
          airtime_ms(e, rc::kRadioConfigNavPltuBytes) +
          (2U * airtime_ms(e, sa::kReportPltuBytes));
      EXPECT_GE(sm.receive_duration, timer_contact) << "preset idx " << i;
      RecordProperty("margin_ms_idx" + std::to_string(i),
                     static_cast<int>(sm.receive_duration) -
                         static_cast<int>(timer_contact));
    }
  }
  // The phase of the last nav PLTU against E38 sets where the gaps fall,
  // so sweep it over one nav period (lead 1 ms .. one period).
  constexpr sc::Tick kLeadStep = 3;
  for (std::size_t i = 0; i < rc::kRadioConfigTableSize; ++i) {
    const auto& e = rc::kRadioConfigTable[i];
    const sc::Tick nav_ms = 1000U / e.nav_rate_hz;
    int bad = 0;
    for (sc::Tick lead = 1; lead <= nav_ms && bad < 3; lead += kLeadStep) {
      static Sim sim{};
      sim = Sim{};
      sim.start();
      sim.run_until(kSessionUp);
      const auto r = run_contact(sim, e, lead);
      const bool ok = r.held && r.end == sc::MacState::s51 &&
                      r.cause == sa::TurnCause::token;
      if (!ok) {
        ++bad;
        ADD_FAILURE() << "preset idx " << i << " lead " << lead
                      << " ms: held=" << r.held
                      << " end=S" << static_cast<unsigned>(r.end)
                      << " cause=" << static_cast<unsigned>(r.cause);
      }
    }
  }
}

// 211.0-B-6 table 6-10. Receive_Duration ends with carrier lock true: E44,
// stay in S60 and keep receiving. With carrier lock false: E48, take the
// turn. The RC carrier input is "a frame ended inside Tail_Idle_Duration".
TEST(StarcomCommChange, TimeoutCarrierTrueIsE44CarrierFalseIsE48) {
  for (int carrier = 0; carrier < 2; ++carrier) {
    static Sim sim{};
    sim = Sim{};
    sim.start();
    sim.run_until(kSessionUp);
    ASSERT_TRUE(run_to_station_rx_open(sim, sim.t + 10000));
    sa::BytePump& stn = sim.stn.p;
    std::array<std::byte, 255> nav{};
    const auto nn = sa::pump_encode_nav(sim.veh.p, nav, sim.telem);
    ASSERT_TRUE(nn && *nn > 0);
    const auto nav_span = std::span<const std::byte>(nav.data(), *nn);
    const sc::Tick t0 = sim.t;
    const sc::Tick rd = stn.mac.mib.receive_duration;
    const sc::Tick last = (carrier != 0) ? (t0 + rd - 2U) : (t0 + rd - 50U);
    (void)sa::pump_poll_mac_notify(stn);
    sc::MacNotify seen = sc::MacNotify::none;
    for (sc::Tick t = t0 + 1U; t <= t0 + rd + 1U; ++t) {
      sa::pump_tick(stn, t);
      if (t == t0 + 100U || t == last) {
        sa::pump_handle_air(stn, nav_span);
      }
      const auto n = sa::pump_poll_mac_notify(stn);
      if (n != sc::MacNotify::none) {
        seen = n;
      }
    }
    if (carrier != 0) {
      EXPECT_EQ(stn.mac.state, sc::MacState::s60);  // E44
      EXPECT_EQ(seen, sc::MacNotify::sender_overran);
    } else {
      EXPECT_EQ(stn.mac.state, sc::MacState::s51);  // E48
      EXPECT_EQ(stn.turn_cause, sa::TurnCause::timer_e48);
    }
  }
}

// R-37 hop 12 (bench 2026-11-25): a lost request on any preset. With E63/E64
// split RX/TX, the caller listens on the new RX while the vehicle stays on the
// old PHY, so the caller cannot hear the vehicle token (E49); its repeat
// follows E50 (Receive_Duration expiry), and with widened vehicle Receive_Duration
// it lands inside the vehicle S62 window. The hop completes at the flight
// Comm_Change_Lifetime (211.0-B-6 6.2.4.10).
TEST(StarcomCommChange, LostRequestRecoversAtFlightLifetime) {
  for (std::size_t i = 0; i < rc::kRadioConfigTableSize; ++i) {
    const auto from = static_cast<std::uint8_t>(i);
    if (!sa::pump_catalog_fits(from)) {
      continue;  // 125/10: no nav fit, NAV_PRESET skips it
    }
    SCOPED_TRACE(static_cast<unsigned>(from));
    const std::uint8_t to = (from == kIdx125) ? kIdx500 : kIdx125;
    static Sim sim{};
    sim = Sim{};
    sim.start();
    sim.run_until(kSessionUp);
    ASSERT_EQ(sim.stn.p.mac.mib.comm_change_lifetime, sa::kCommChangeLifetime);
    if (from != sim.stn.phy) {
      ASSERT_TRUE(sim.hop(from, sc::MacState::s60));
      ASSERT_EQ(sim.stn.phy, from);
      ASSERT_EQ(sim.veh.phy, from);
    }
    const int ok0 = sim.stn.ok;
    sim.requests_aired = 0;
    sim.drop_station_requests = 1;
    ASSERT_TRUE(sim.hop(to, sc::MacState::s60));
    sim.run_until(sim.t + 3000);
    EXPECT_EQ(sim.requests_aired, 2);
    EXPECT_EQ(sim.request_turns[0], sa::TurnCause::token);
    EXPECT_EQ(sim.request_turns[1], sa::TurnCause::timer_e50);  // E50 on split RX/TX
    EXPECT_EQ(sim.stn.cancelled, 0);
    EXPECT_EQ(sim.stn.revert, 0);
    EXPECT_EQ(sim.stn.ok, ok0 + 1);
    EXPECT_EQ(sim.stn.phy, to);
    EXPECT_EQ(sim.veh.phy, to);
  }
}

// R-37: Send_Duration and Receive_Duration are session static (211.0-B-6
// annex C; 210.0-G-2 2.3.4.3). They are sized once for the slowest preset
// and do not change when a hop re-inits the pumps.
TEST(StarcomCommChange, SessionWindowsStayConstantAcrossHops) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp);
  const sc::MacMib s0 = sim.stn.p.mac.mib;
  const sc::MacMib v0 = sim.veh.p.mac.mib;
  // Golden values (ms) for the rate table at 134db12d: worst nav PLTU
  // 129 ms and report PLTU 47 ms (125 kHz SF7), hail preset 250/10.
  // Vehicle receive: 65 + 2 * 283 = 631 ms (split-RX E50 repeat margin).
  // Station: vehicle receive 631 + turn 60 + vehicle send 1700 + contact
  // tail 283 = 2674 ms. Turn 60 = 10 + 40 + 10 (kAcquisitionIdleMs).
  EXPECT_EQ(s0.receive_duration, 2674U);
  EXPECT_EQ(v0.receive_duration, 631U);
  EXPECT_EQ(s0.send_duration, 65U);
  EXPECT_EQ(v0.send_duration, 1700U);
  ASSERT_TRUE(sim.hop(kIdx500, sc::MacState::s60));
  ASSERT_EQ(sim.stn.phy, kIdx500);
  ASSERT_TRUE(sim.hop(kIdx125, sc::MacState::s60));
  ASSERT_EQ(sim.stn.phy, kIdx125);
  EXPECT_EQ(sim.stn.p.mac.mib.receive_duration, s0.receive_duration);
  EXPECT_EQ(sim.stn.p.mac.mib.send_duration, s0.send_duration);
  EXPECT_EQ(sim.veh.p.mac.mib.receive_duration, v0.receive_duration);
  EXPECT_EQ(sim.veh.p.mac.mib.send_duration, v0.send_duration);
  // The fast preset traffic also fits: one worst contact on 500/10.
  const auto r = run_contact(sim, rc::kRadioConfigTable[kIdx500], 1U);
  EXPECT_TRUE(r.held);
  EXPECT_EQ(r.cause, sa::TurnCause::token);
}

namespace {

// One end reboots: a new pump, and the radio comes up on the boot default, which is the hail preset (ruling HC1).
void reboot(Side& s, bool station, sc::Tick t) {
  s = Side{};
  s.station = station;
  s.phy = kIdx250;
  boot(s, t);
}

// One end powers on as the firmware does (power_on_starcom_session): the station (caller) holds TX off in S80 for
// Reconnect_Wait_Duration (Table 6-2 S80 / E84), then hails. reboot() above starts at once via pump_start_session.
void power_on(Side& s, bool station, sc::Tick t) {
  s = Side{};
  s.station = station;
  s.phy = kIdx250;
  if (station) {
    sa::pump_init(s.p, sc::Scid{2}, sc::Scid{1});
  } else {
    sa::pump_init(s.p, sc::Scid{1}, sc::Scid{2});
  }
  s.p.defer_spdu_fifo_empty = true;
  sa::pump_power_on_session(s.p, station, t);
}

// Steps until both ends are active (not in S80 Reconnect wait) on the same preset. The ms from t0, or 0 if not within limit_ms.
sc::Tick relock_ms(Sim& sim, sc::Tick t0, sc::Tick limit_ms) {
  while (sim.t < t0 + limit_ms) {
    sim.step();
    if (sim.veh.phy == sim.stn.phy && sim.stn.p.mac.mode == sc::MacMode::active &&
        sim.veh.p.mac.mode == sc::MacMode::active &&
        sim.stn.p.mac.state != sc::MacState::s80 &&
        sim.veh.p.mac.state != sc::MacState::s80) {
      return sim.t - t0;
    }
  }
  return 0;
}

// After a relock the link carries frames both ways: each end heard the other within the last 3 s. One half-duplex
// cycle (vehicle send contact, then the station's) is about 1.4 s at 250/10.
void expect_link_carries(Sim& sim) {
  sim.run_until(sim.t + 5000);
  EXPECT_EQ(sim.stn.p.mac.mode, sc::MacMode::active);
  EXPECT_EQ(sim.veh.p.mac.mode, sc::MacMode::active);
  EXPECT_EQ(sim.stn.phy, sim.veh.phy);
  EXPECT_GE(sim.stn.p.last_air_tick + 3000U, sim.t);
  EXPECT_GE(sim.veh.p.last_air_tick + 3000U, sim.t);
}

// One sequence-controlled command from the station (COP-P), then 3 s for the vehicle FARM-P to take it.
void send_command(Sim& sim, std::uint8_t seq) {
  std::array<std::byte, 64> pkt{};
  const auto pn = sa::pump_pack_cmd_packet(sim.stn.p, pkt, rc::CmdSduFields{400, seq, {1.0F, 0.0F, 0.0F, 0.0F, 0.0F}});
  ASSERT_TRUE(pn.has_value());
  ASSERT_TRUE(sa::pump_submit_sdu(sim.stn.p, std::span<const std::byte>(pkt.data(), *pn), false).has_value());
  sim.run_until(sim.t + 3000);
}

// Before the reboot: three commands, so the station V(S) and the vehicle V(R) are 3, not the reset value 0.
void commands_before_reboot(Sim& sim) {
  for (std::uint8_t k = 1; k <= 3; ++k) {
    send_command(sim, k);
  }
  const sc::Tick limit = sim.t + 20000;
  while (sim.stn.p.copp.fop.sent_n != 0 && sim.t < limit) {
    sim.step();
  }
  ASSERT_EQ(sim.veh.p.copp.farm.v_r, 3U);
  ASSERT_EQ(sim.stn.p.copp.fop.v_s, 3U);
}

// After the relock a sequence-controlled command from the station is accepted by the vehicle FARM-P and acknowledged:
// the station gives it the next V(S), the vehicle V(R) equals the station V(S), the station Sent queue empties and
// NN(R) reaches V(S). This is the COP-P half of the relock.
// If one end rebooted, its counters start at 0 and the other end keeps its own (no reset at E30, E83, E85 or PA4).
// The book then resynchronizes (211.0-B-6 7.2.3.2, 7.2.3.3): the vehicle PLCWs are invalid at the station (SE3
// starts SYNCH_TIMER), SE4 comes Synch_Timeout later, and the station SET V(R) sets the vehicle V(R) to the station
// NN(R). FOP-P sends no data frame in S2 (SE1 N/A), so the command waits for the Resync_Response (a valid PLCW with
// N(R) = NN(R) and R(R) = false, 7.2.3.2.1 c). After a station reboot the vehicle V(R) therefore goes to the new
// station's NN(R), not forward from its old value.
void expect_command_delivered(Sim& sim) {
  const std::uint8_t vs0 = sim.stn.p.copp.fop.v_s;
  send_command(sim, 9);
  const sc::Tick limit = sim.t + sa::pump_synch_timeout_ms() + 20000;
  while ((sim.stn.p.copp.fop.sent_n != 0 || sim.stn.p.copp.seq_n != 0 ||
          sim.stn.p.copp.fop.state != sc::FopPState::s1_active) &&
         sim.t < limit) {
    sim.step();
  }
  EXPECT_EQ(sim.stn.p.copp.fop.state, sc::FopPState::s1_active);
  EXPECT_FALSE(sim.stn.p.copp.fop.resync);
  EXPECT_EQ(sim.stn.p.copp.seq_n, 0U);
  EXPECT_EQ(sim.stn.p.copp.fop.v_s, static_cast<std::uint8_t>(vs0 + 1U));
  EXPECT_EQ(sim.stn.p.copp.fop.v_s, sim.veh.p.copp.farm.v_r);
  EXPECT_EQ(sim.stn.p.copp.fop.sent_n, 0U);
  EXPECT_EQ(sim.stn.p.copp.fop.nn_r, sim.stn.p.copp.fop.v_s);
}

// The counters did not match after the reboot, so the station FOP-P ran SE4 (Annex D #8) at least once.
void expect_station_resynced(Sim const& sim) {
  EXPECT_GE(sim.stn.p.copp.sync_loss_n, 1U);
}

// Session on 250/10 (the hail preset, no hop), then k sequence-controlled commands, all acknowledged.
void session_on_250_with_commands(Sim& sim, std::uint8_t k) {
  sim.start();
  sim.run_until(kSessionUp + 3000);
  ASSERT_EQ(sim.stn.p.mac.mode, sc::MacMode::active);
  ASSERT_EQ(sim.veh.p.mac.mode, sc::MacMode::active);
  for (std::uint8_t i = 1; i <= k; ++i) {
    send_command(sim, i);
  }
  const sc::Tick limit = sim.t + 20000;
  while (sim.stn.p.copp.fop.sent_n != 0 && sim.t < limit) {
    sim.step();
  }
  ASSERT_EQ(sim.veh.p.copp.farm.v_r, k);
  ASSERT_EQ(sim.stn.p.copp.fop.v_s, k);
}

// What a station power-on did: the ms from power-on to the relock (0 if none in 30 s), and the vehicle state when
// the station's post-boot wait ended (its first hail).
struct PowerOnResult {
  sc::Tick relock_ms = 0;
  sc::MacState veh_at_first_hail = sc::MacState::s1;
};

PowerOnResult station_power_on(Sim& sim) {
  PowerOnResult r{};
  const sc::Tick t0 = sim.t;
  power_on(sim.stn, true, sim.t);
  while (sim.stn.p.mac.state == sc::MacState::s80 && sim.t < t0 + 30000) {
    sim.step();
  }
  r.veh_at_first_hail = sim.veh.p.mac.state;
  const sc::Tick ms = relock_ms(sim, t0, 30000);
  r.relock_ms = ms;
  return r;
}

// Session on 500/10, then hop done and settled.
void session_on_500(Sim& sim) {
  sim.start();
  sim.run_until(kSessionUp);
  ASSERT_TRUE(sim.hop(kIdx500, sc::MacState::s60));
  ASSERT_EQ(sim.stn.phy, kIdx500);
  ASSERT_EQ(sim.veh.phy, kIdx500);
  sim.run_until(sim.t + 3000);
}

}  // namespace

// Bench a1beaa83 (Buzz, 2026-11-28): a station-only reboot with the session on 500/10 never relocked. The station
// comes back on the hail preset and hails; the vehicle on 500 hears nothing. 211.0-B-6 Annex C: the failed token
// passes reach Maximum_Failed_Token_Passes, and the responder takes PA4 (Duke, 2026-11-28; trigger as Table 6-10
// E83): S2, the transceiver back to the hailing channel and rate (E83), TRANSMIT off. Then E30 on the next hail.
TEST(StarcomCommChange, StationRebootOn500Relocks) {
  static Sim sim{};
  sim = Sim{};
  session_on_500(sim);
  commands_before_reboot(sim);
  reboot(sim.stn, true, sim.t);
  const sc::Tick ms = relock_ms(sim, sim.t, 30000);
  EXPECT_NE(ms, 0U);
  EXPECT_LT(ms, 15000U);
  EXPECT_EQ(sim.veh.token_limit, 1);  // PA4 on the vehicle
  EXPECT_EQ(sim.stn.token_limit, 0);
  EXPECT_EQ(sim.veh.phy, kIdx250);
  EXPECT_EQ(sim.stn.phy, kIdx250);
  expect_link_carries(sim);
  expect_command_delivered(sim);
  expect_station_resynced(sim);
}

// The mirror case: the vehicle reboots onto the hail preset and waits for a hail (S2). The station on 500 loses
// it, the failed token passes reach the limit, and Table 6-10 E83 takes the caller to S80 with the transceiver back
// to the initial Hail settings. The station then holds S80 for Reconnect_Wait_Duration before E84 hails on 250.
TEST(StarcomCommChange, VehicleRebootOn500Relocks) {
  static Sim sim{};
  sim = Sim{};
  session_on_500(sim);
  commands_before_reboot(sim);
  reboot(sim.veh, false, sim.t);
  const sc::Tick ms = relock_ms(sim, sim.t, 30000);
  EXPECT_NE(ms, 0U);
  EXPECT_LT(ms, 25000U);
  EXPECT_EQ(sim.stn.token_limit, 1);  // E83 on the station
  EXPECT_EQ(sim.veh.token_limit, 0);
  EXPECT_EQ(sim.stn.phy, kIdx250);
  EXPECT_EQ(sim.veh.phy, kIdx250);
  expect_link_carries(sim);
  expect_command_delivered(sim);
  expect_station_resynced(sim);
}

// Bench a1beaa83 (Buzz, 2026-11-28): the 4th sequence-controlled command hung. After the 3rd command the vehicle
// PLCW carries Report Value 3. Without a Format ID check (211.0-B-6 3.2.4) the station read it as SET V(R) (directive
// type '011' in the second octet, B1.5): its FARM-P took V(R) = 128 and its FOP-P never saw N(R) = 3. With SPDUs read
// by Format ID first, every command is acknowledged and the station FARM-P (no sequence-controlled frames from the
// vehicle) stays at 0.
TEST(StarcomCommChange, SequencedCommandsFourAndLaterDelivered) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp + 3000);
  ASSERT_EQ(sim.stn.p.mac.mode, sc::MacMode::active);
  ASSERT_EQ(sim.veh.p.mac.mode, sc::MacMode::active);
  for (std::uint8_t k = 1; k <= 8; ++k) {
    send_command(sim, k);
    const sc::Tick limit = sim.t + 20000;
    while (sim.stn.p.copp.fop.sent_n != 0 && sim.t < limit) {
      sim.step();
    }
    EXPECT_EQ(sim.veh.p.copp.farm.v_r, k) << "command " << static_cast<int>(k);
    EXPECT_EQ(sim.stn.p.copp.fop.nn_r, k) << "command " << static_cast<int>(k);
  }
  EXPECT_EQ(sim.stn.p.copp.farm.v_r, 0U);
}

// Bench a1beaa83: with the session on 250/10 (the hail preset) a station-only reboot relocked in 2.1 s. The vehicle
// hears the new hail on its own preset, so the token pass limit is not needed.
TEST(StarcomCommChange, StationRebootOn250RelocksFast) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp + 3000);
  ASSERT_EQ(sim.stn.p.mac.mode, sc::MacMode::active);
  ASSERT_EQ(sim.veh.p.mac.mode, sc::MacMode::active);
  reboot(sim.stn, true, sim.t);
  const sc::Tick ms = relock_ms(sim, sim.t, 30000);
  EXPECT_NE(ms, 0U);
  EXPECT_LE(ms, 2500U);
  EXPECT_EQ(sim.veh.token_limit, 0);
  EXPECT_EQ(sim.stn.token_limit, 0);
  expect_link_carries(sim);
}

// Bench 96e59d5e (Buzz, 2026-11-28): a vehicle-only reboot with the session on 250/10 relocked in 5.4 s, and then
// DISARM got no ACK. The vehicle came back in S2 on the hail preset and the station's next frames reached it (E30,
// or E83 and E84 if the station first ran out of token passes). Either way there is no PHY change, so nothing
// re-initialized the station COP-P: it kept V(S) = 3 while the new vehicle FARM-P came up with V(R) = 0 (211.0-B-6
// 7.3.1, RE0). With Synch_Timeout 0 nothing resynchronizes (7.2.3.1.3), so every later command was out of sequence.
// Now Synch_Timeout > 0: the vehicle PLCW reports N(R) < NN(R) ('Invalid N(R)-too small', 7.2.3.3 note 5 b), SE3
// and SE4 run at the station, and its SET V(R) sets the vehicle V(R) to 3 (7.2.3.2). The station keeps V(S) = 3.
TEST(StarcomCommChange, VehicleRebootOn250CommandDelivered) {
  static Sim sim{};
  sim = Sim{};
  sim.start();
  sim.run_until(kSessionUp + 3000);
  ASSERT_EQ(sim.stn.p.mac.mode, sc::MacMode::active);
  ASSERT_EQ(sim.veh.p.mac.mode, sc::MacMode::active);
  commands_before_reboot(sim);
  reboot(sim.veh, false, sim.t);
  const sc::Tick ms = relock_ms(sim, sim.t, 30000);
  EXPECT_NE(ms, 0U);
  EXPECT_LT(ms, 25000U);
  EXPECT_EQ(sim.veh.token_limit, 0);
  EXPECT_EQ(sim.stn.phy, kIdx250);
  EXPECT_EQ(sim.veh.phy, kIdx250);
  expect_link_carries(sim);
  expect_command_delivered(sim);
  expect_station_resynced(sim);
}

// Why the bench station reboot on 250/10 took DISARM and the sim (with three commands first) did not, before W6: a
// COMM_CHANGE was a PHY change at both ends, and each end re-initialized its pump on a PHY change
// (AO_Radio_apply_config_now), so a hop to 500 and back left V(S) = V(R) = 0 at both ends. A station reboot then met a
// vehicle at V(R) = 0, the value the new station FOP-P starts from.
// Since W6 the hops keep the session: after the hops both ends still hold V(S) = V(R) = 3. The station then powers on
// as the firmware does (post-boot wait, ruling PA6). The vehicle gives up and waits for a hail in S2; the first hail
// (E30) keeps its V(R) = 3. The new station FOP-P resynchronizes it to its NN(R) = 0 (SE3, SE4, SET V(R), 211.0-B-6
// 7.2.3.2), and the next command is delivered and acknowledged.
// R-43: sweep the reboot moment over 150 points 10 ms apart (one vehicle cycle and more). A vehicle in S60/S61 takes
// the new hail as E69 and echoes it; that directive-only P-frame is the station Hail_Response (E37, S36 to S60). The
// bound: within one vehicle cycle (Send_Duration, then Receive_Duration) the vehicle either radiates a frame the
// station hears in S36 or listens long enough to hear a hail and echo it; one Hail_Wait_Duration is the station's
// own hail cycle.
TEST(StarcomCommChange, StationRebootOn250AfterHopBackMatchesCounters) {
  for (sc::Tick k = 0; k < 1500; k += kStep) {
    SCOPED_TRACE(k);
    static Sim sim{};
    sim = Sim{};
    session_on_500(sim);
    commands_before_reboot(sim);
    ASSERT_TRUE(sim.hop(kIdx250, sc::MacState::s60));
    ASSERT_EQ(sim.stn.phy, kIdx250);
    ASSERT_EQ(sim.veh.phy, kIdx250);
    sim.run_until(sim.t + 3000 + k);
    // W6: the hops keep the session, so both ends still hold the three commands.
    EXPECT_EQ(sim.veh.p.copp.farm.v_r, 3U);
    EXPECT_EQ(sim.stn.p.copp.fop.v_s, 3U);
    power_on(sim.stn, true, sim.t);
    // The station powers on into S80 Reconnect for Reconnect_Wait_Duration, then E84 hails.
    const sc::Tick bound = sa::pump_reconnect_wait_ms() + 3000U;
    const sc::Tick ms = relock_ms(sim, sim.t, 30000);
    ASSERT_NE(ms, 0U);
    EXPECT_GE(ms, sa::pump_reconnect_wait_ms());
    EXPECT_LT(ms, bound);
    expect_link_carries(sim);
    expect_command_delivered(sim);
    expect_station_resynced(sim);
  }
}

// Duke option b (ruling PA6), bench a1beaa83: a station reboot on 250/10 after sequence-controlled commands, with no
// hop. Without a wait the new station hails at once; the vehicle, still in its session, reads each hail in S60/S61 as
// a COMM_CHANGE (Table 6-11 E69) and drops it in S50-S52, so a relock depends on timing. With the post-boot wait the
// station stays off the air until the vehicle gives up (PA4 or E85, to S2); its first hail then meets the vehicle in
// S2 (Table 6-10 E30). PA4, E85 and E30 keep the vehicle FARM-P values ('Utilize (do not reset)'). The new station
// FOP-P finds the mismatch (SE3, SE4) and its SET V(R) sets the vehicle V(R) to the station NN(R) = 0 (211.0-B-6
// 7.2.3.2); then the next command is delivered and acknowledged.
TEST(StarcomCommChange, StationPowerOnOn250AfterCommandsRelocks) {
  static Sim sim{};
  sim = Sim{};
  session_on_250_with_commands(sim, 3);
  const sc::Tick wait = sa::pump_reconnect_wait_ms();
  const PowerOnResult r = station_power_on(sim);
  ::testing::Test::RecordProperty("relock_ms", static_cast<int>(r.relock_ms));
  ::testing::Test::RecordProperty("reconnect_wait_ms", static_cast<int>(wait));
  EXPECT_EQ(r.veh_at_first_hail, sc::MacState::s2);
  EXPECT_NE(r.relock_ms, 0U);
  EXPECT_GE(r.relock_ms, wait);
  EXPECT_LT(r.relock_ms, wait + 3000U);
  EXPECT_EQ(sim.stn.phy, kIdx250);
  EXPECT_EQ(sim.veh.phy, kIdx250);
  expect_link_carries(sim);
  expect_command_delivered(sim);
  expect_station_resynced(sim);
}

// The vehicle is in S60 (Data Services Receive) when the station dies.
// The vehicle loses the carrier and Table 6-10 E85 (Responder's CARRIER_LOSS_TIMER expires) takes it to S2 with its
// FARM-P and FOP-P values kept; it never reaches the token pass limit, so PA4 does not run. The station powers on
// (post-boot wait, PA6) and hails; the hail meets the vehicle in S2 (E30), which keeps V(R) = 3. The station SET V(R)
// then sets it to the station NN(R) (211.0-B-6 7.2.3.2), and the next command is delivered and acknowledged.
// With the project windows the vehicle Receive_Duration (the WT of S60) is shorter than its CARRIER_LOSS_TIMER
// duration, so a dead station is first seen by E48 (WT expires with no carrier, S60 to S51) and the vehicle reaches
// S2 by PA4. To reach S2 by E85, as the book row allows, this test gives the vehicle a CARRIER_LOSS_TIMER of 100 ms.
TEST(StarcomCommChange, StationDiesWhileVehicleInS60E85ThenCommandDelivered) {
  static Sim sim{};
  sim = Sim{};
  session_on_250_with_commands(sim, 3);
  sim.veh.p.mac.mib.carrier_loss_timer_duration = 100;
  // A fresh S60 contact, so the timer runs with the new duration.
  const sc::Tick limit = sim.t + 10000;
  while (sim.veh.p.mac.state == sc::MacState::s60 && sim.t < limit) {
    sim.step();
  }
  while (sim.veh.p.mac.state != sc::MacState::s60 && sim.t < limit) {
    sim.step();
  }
  ASSERT_EQ(sim.veh.p.mac.state, sc::MacState::s60);
  const sc::Tick t0 = sim.t;
  power_on(sim.stn, true, sim.t);
  bool e85 = false;
  sc::MacState prev = sim.veh.p.mac.state;
  while (sim.stn.p.mac.state == sc::MacState::s80 && sim.t < t0 + 30000) {
    sim.step();
    const sc::MacState now = sim.veh.p.mac.state;
    if (prev == sc::MacState::s60 && now == sc::MacState::s2) {
      e85 = true;
    }
    prev = now;
  }
  EXPECT_TRUE(e85);
  EXPECT_EQ(sim.veh.p.mac.state, sc::MacState::s2);
  EXPECT_EQ(sim.veh.token_limit, 0);  // E85, not PA4
  EXPECT_EQ(sim.veh.p.copp.farm.v_r, 3U);  // E85 keeps the FARM-P values
  EXPECT_NE(relock_ms(sim, t0, 30000), 0U);
  EXPECT_EQ(sim.veh.p.copp.farm.v_r, 3U);  // E30 keeps the FARM-P values too
  EXPECT_EQ(sim.stn.phy, kIdx250);
  EXPECT_EQ(sim.veh.phy, kIdx250);
  expect_link_carries(sim);
  expect_command_delivered(sim);
  expect_station_resynced(sim);
}

// The same at every phase of the vehicle's contact cycle and with 0 to 3 commands first: the timing-dependent
// no-relock (the station looping S11-S14-S36 while the vehicle reads each hail as a COMM_CHANGE) does not happen,
// because the vehicle is in S2 when the first hail comes. The phase step is 150 ms over one vehicle token cycle.
// After each relock the next command is delivered and acknowledged (the station SET V(R) resynchronizes the vehicle
// V(R), whether it reached S2 by PA4 or by E85; 211.0-B-6 7.2.3.2).
TEST(StarcomCommChange, StationPowerOnOn250EveryPhaseRelocks) {
  static Sim sim{};
  const sc::Tick wait = sa::pump_reconnect_wait_ms();
  for (std::uint8_t k = 0; k <= 3; ++k) {
    for (sc::Tick off = 0; off < 5000U; off += 150U) {
      SCOPED_TRACE(::testing::Message() << "commands " << static_cast<int>(k) << " phase " << off << " ms");
      sim = Sim{};
      session_on_250_with_commands(sim, k);
      const sc::Tick cycle = sim.veh.p.mac.mib.carrier_loss_timer_duration + sim.veh.p.mac.mib.receive_duration;
      if (off >= cycle) {
        break;
      }
      sim.run_until(sim.t + off);
      const PowerOnResult r = station_power_on(sim);
      EXPECT_EQ(r.veh_at_first_hail, sc::MacState::s2);
      EXPECT_NE(r.relock_ms, 0U);
      EXPECT_LT(r.relock_ms, wait + 3000U);
      // Table 3-3 RX-off during inactive/connecting_t stops boot-wait PLCW eavesdropping,
      // so the active link exchanges an initial PLCW cycle before submitting a command.
      expect_link_carries(sim);
      expect_command_delivered(sim);
      if (k > 0U) {
        expect_station_resynced(sim);
      }
    }
  }
}

// W6 (G1): a radio settings change keeps the session. The COP-P values a
// settings change must not reset, and the MAC state, read at one end.
struct W6Snapshot {
  std::uint8_t fop_v_s = 0;
  std::uint8_t fop_vv_s = 0;
  std::uint8_t fop_nn_r = 0;
  std::uint8_t fop_sent_n = 0;
  std::uint8_t farm_v_r = 0;
  sc::MacMode mode = sc::MacMode::inactive;
  sc::MacState state = sc::MacState::s1;
};

W6Snapshot w6_snapshot(Side const& s) {
  W6Snapshot o{};
  o.fop_v_s = s.p.copp.fop.v_s;
  o.fop_vv_s = s.p.copp.fop.vv_s;
  o.fop_nn_r = s.p.copp.fop.nn_r;
  o.fop_sent_n = s.p.copp.fop.sent_n;
  o.farm_v_r = s.p.copp.farm.v_r;
  o.mode = s.p.mac.mode;
  o.state = s.p.mac.state;
  return o;
}

void w6_expect_kept(W6Snapshot const& before, Side const& after) {
  const W6Snapshot now = w6_snapshot(after);
  EXPECT_EQ(now.fop_v_s, before.fop_v_s);
  EXPECT_EQ(now.fop_vv_s, before.fop_vv_s);
  EXPECT_EQ(now.fop_nn_r, before.fop_nn_r);
  EXPECT_EQ(now.fop_sent_n, before.fop_sent_n);
  EXPECT_EQ(now.farm_v_r, before.farm_v_r);
  EXPECT_EQ(now.mode, sc::MacMode::active);
  EXPECT_EQ(before.mode, sc::MacMode::active);
}

// The pump call behind AO_Telemetry_on_radio_phy_applied. One end, mid-session,
// after three acknowledged commands. Before W6 this path was pump_init and
// pump_start_session, which reset COP-P (coppReset) and restarted the MAC.
TEST(StarcomCommChange, W6PhyAppliedKeepsCoppAndMacState) {
  static Sim sim{};
  sim = Sim{};
  session_on_250_with_commands(sim, 3);
  const W6Snapshot stn = w6_snapshot(sim.stn);
  const W6Snapshot veh = w6_snapshot(sim.veh);
  ASSERT_EQ(stn.fop_v_s, 3U);
  ASSERT_EQ(veh.farm_v_r, 3U);
  sa::pump_on_phy_applied(sim.stn.p);
  sa::pump_on_phy_applied(sim.veh.p);
  w6_expect_kept(stn, sim.stn);
  w6_expect_kept(veh, sim.veh);
  EXPECT_EQ(sim.stn.p.mac.state, stn.state);
  EXPECT_EQ(sim.veh.p.mac.state, veh.state);
  // The adapter hop flags end, as they did at the old re-init.
  EXPECT_FALSE(sim.stn.p.local_comm_change);
  EXPECT_FALSE(sim.stn.p.pending_catalog_valid);
}

// A station COMM_CHANGE hop to 500 end to end: both radios run the new
// preset, both ends stay in the active session, the COP-P values carry over
// (211.0-B-6 Table 6-11: the change runs inside the session), and the next
// sequence-controlled command is delivered and acknowledged.
TEST(StarcomCommChange, W6HopKeepsSessionAndCounters) {
  static Sim sim{};
  sim = Sim{};
  session_on_250_with_commands(sim, 3);
  ASSERT_TRUE(sim.hop(kIdx500, sc::MacState::s60));
  EXPECT_EQ(sim.stn.phy, kIdx500);
  EXPECT_EQ(sim.veh.phy, kIdx500);
  EXPECT_EQ(sim.stn.ok, 1);
  sim.run_until(sim.t + 3000);
  EXPECT_EQ(sim.stn.p.mac.mode, sc::MacMode::active);
  EXPECT_EQ(sim.veh.p.mac.mode, sc::MacMode::active);
  EXPECT_EQ(sim.stn.p.copp.fop.v_s, 3U);
  EXPECT_EQ(sim.veh.p.copp.farm.v_r, 3U);
  expect_link_carries(sim);
  expect_command_delivered(sim);
}

// The E83 retune to the hail preset, at the station (caller): the vehicle
// reboots on 500, the station's failed token passes reach the limit, and E83
// takes it to S80 with the radio back on 250. The station keeps its session
// (Table 6-10 E83 "Utilize (do not reset)", Table 6-2 S80, the reconnect
// defined in §1.5.1.2). The new vehicle starts COP-P from 0; the station SET V(R)
// (SE3, SE4, 211.0-B-6 7.2.3.2) makes the counters match.
TEST(StarcomCommChange, W6TokenPassLimitRetuneKeepsCallerSession) {
  static Sim sim{};
  sim = Sim{};
  session_on_500(sim);
  commands_before_reboot(sim);
  reboot(sim.veh, false, sim.t);
  const sc::Tick ms = relock_ms(sim, sim.t, 30000);
  EXPECT_NE(ms, 0U);
  EXPECT_EQ(sim.stn.token_limit, 1);  // E83 on the station
  EXPECT_EQ(sim.stn.phy, kIdx250);
  EXPECT_EQ(sim.veh.phy, kIdx250);
  expect_link_carries(sim);
  expect_command_delivered(sim);
  expect_station_resynced(sim);
}

// Resync_Lifetime runs out (211.0-B-6 4.2.2.5.4 and 4.2.2.5.5): the SET V(R) activity fails and ends, and FOP-P has
// no S2 exit on failure (7.2.3.3: SE2 or SE7 only). The controller (the byte pump) issues the Reset Request (SE7),
// so FOP-P returns to S1 and data can flow again. A later invalid PLCW starts SE3 and SE4 again, and the resync
// then succeeds. Here the vehicle hears nothing for a while, so it never answers the SET V(R).
TEST(StarcomCommChange, ResyncLifetimeExpiryLeavesS2ThenResyncSucceeds) {
  static Sim sim{};
  sim = Sim{};
  session_on_250_with_commands(sim, 3);
  const PowerOnResult r = station_power_on(sim);
  ASSERT_NE(r.relock_ms, 0U);
  sim.veh_deaf = true;
  const sc::Tick limit_s2 = sim.t + sa::pump_synch_timeout_ms() + 20000;
  while (sim.stn.p.copp.fop.state != sc::FopPState::s2_resync && sim.t < limit_s2) {
    sim.step();
  }
  ASSERT_EQ(sim.stn.p.copp.fop.state, sc::FopPState::s2_resync);  // SE4
  const std::uint32_t se4_first = sim.stn.p.copp.sync_loss_n;
  // A command queued while FOP-P is in S2 waits in the Seq queue: FOP-P sends no data frame in S2 (SE1 N/A).
  {
    std::array<std::byte, 64> pkt{};
    const auto pn = sa::pump_pack_cmd_packet(sim.stn.p, pkt,
        rc::CmdSduFields{400, 7, {1.0F, 0.0F, 0.0F, 0.0F, 0.0F}});
    ASSERT_TRUE(pn.has_value());
    ASSERT_TRUE(sa::pump_submit_sdu(sim.stn.p, std::span<const std::byte>(pkt.data(), *pn), false).has_value());
  }
  sim.run_until(sim.t + 3000);
  ASSERT_EQ(sim.stn.p.copp.fop.state, sc::FopPState::s2_resync);
  ASSERT_EQ(sim.stn.p.copp.seq_n, 1U);
  // The lifetime is the longest the activity runs; the failure then resets FOP-P (SE7).
  const sc::Tick limit_life = sim.t + sim.stn.p.mac.mib.resync_lifetime + 20000;
  while (sim.stn.p.copp.fop.state == sc::FopPState::s2_resync && sim.t < limit_life) {
    sim.step();
  }
  EXPECT_EQ(sim.stn.p.copp.fop.state, sc::FopPState::s1_active);
  EXPECT_FALSE(sim.stn.p.copp.fop.resync);
  EXPECT_FALSE(sim.stn.p.mac.resync_running);
  EXPECT_FALSE(sim.stn.p.mac.resync_abort);
  EXPECT_FALSE(sim.stn.p.mac.persistence);
  EXPECT_EQ(sim.stn.p.copp.fop.v_s, 0U);  // SE7 Initialize
  EXPECT_EQ(sim.veh.p.copp.farm.v_r, 3U);  // the vehicle never heard the SET V(R)
  EXPECT_EQ(sim.stn.p.copp.fop.sent_n, 0U);  // 7.2.3.1.1 d: CLEAR QUEUE (Sent queue)
  EXPECT_EQ(sim.stn.p.copp.seq_n, 0U);  // 7.2.3.1.1 d: CLEAR QUEUE (Seq queue)
  // The vehicle comes back: its PLCWs are invalid again (it keeps V(R) = 3), SE3 and SE4 run again.
  sim.veh_deaf = false;
  const sc::Tick limit_s2b = sim.t + sa::pump_synch_timeout_ms() + 20000;
  while (sim.stn.p.copp.sync_loss_n == se4_first && sim.t < limit_s2b) {
    sim.step();
  }
  EXPECT_GT(sim.stn.p.copp.sync_loss_n, se4_first);
  EXPECT_EQ(sim.veh.p.copp.farm.v_r, 3U);  // still the old V(R): the new resync has not finished
  EXPECT_NE(relock_ms(sim, sim.t, 120000), 0U);
  expect_link_carries(sim);
  // The resync sets the vehicle V(R) to the station NN(R) = 0. No command was sent after SE7, so the command
  // queued in S2 was dropped by SE7.
  EXPECT_EQ(sim.veh.p.copp.farm.v_r, 0U);
  EXPECT_EQ(sim.stn.p.copp.fop.v_s, 0U);
  expect_command_delivered(sim);  // a new command: V(S) 0 -> 1, delivered and acknowledged
}

// Step 3c: Verify flight_mac_mib() time-first LOS derivation and project invariant
// comm_change_lifetime + 1 < maximum_failed_token_passes, plus Drop_Carrier_Duration /
// Reconnect_Wait_Duration separation.
TEST(StarcomCommChange, FlightMibTimeFirstLosAndReconnectWait) {
  static sa::BytePump stn{};
  sa::pump_init(stn, sc::Scid{2}, sc::Scid{1});
  const sc::Tick cycle = sa::kDefaultTokenCycleMs;
  EXPECT_EQ(stn.mac.mib.maximum_failed_token_passes, 3U);
  EXPECT_EQ(stn.mac.mib.comm_change_lifetime, 1U);
  EXPECT_LT(static_cast<unsigned>(stn.mac.mib.comm_change_lifetime) + 1U,
            static_cast<unsigned>(stn.mac.mib.maximum_failed_token_passes));
  EXPECT_EQ(stn.mac.mib.drop_carrier_duration, 4U * cycle);
  EXPECT_EQ(stn.mac.mib.reconnect_wait_duration, 4U * cycle);
  EXPECT_EQ(sa::pump_reconnect_wait_ms(), 4U * cycle);
}
