// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Radio hop (COMM_CHANGE) through the TX to RX turnaround, 1 ms time steps.
// Two byte pumps and the adapter steps of test_starcom_comm_change.cpp, with
// the firmware tick shape added: each end runs AO_Radio and AO_Telemetry on
// its own 10 ms QF tick (kAoTickMs); the station tick is offset 0-9 ms from
// the vehicle tick. The fake radio polls TxDone and RxDone only on its tick
// (ao_radio.cpp handle_radio_tick), opens RX at TxDone only when the cached
// MAC TRANSMIT is off (handle_tx_done), else on the first radio tick after
// TRANSMIT goes off. A frame is heard only if the receiver was armed at least
// 5 LoRa symbols (preamble detect) before the frame started, stayed armed,
// did not transmit, and is on the same preset. Delivery is on the receiver's
// first radio tick at or after the end of air.

#include <gtest/gtest.h>

#include "starcom_adapt/prox_link_session.h"
#include "starcom_adapt/rc_sdu_codecs.h"
#include "starcom/ccsds/mac.h"
#include "rocketchip/radio_config_table.h"
#include "rocketchip/radio_config_airtime.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace {

namespace sc = starcom::ccsds;
namespace sa = rc::starcom_adapt;

constexpr std::uint8_t kIdx250 = 2;
constexpr std::uint8_t kIdx500 = 3;
constexpr std::uint8_t kIdx125 = 4;
constexpr sc::Tick kTick = sa::kAoTickMs;
constexpr sc::Tick kNavPeriod = 100;
constexpr sc::Tick kSessionUp = 3000;

sc::Tick air_ms(std::uint8_t phy, std::size_t octets) {
  const auto us = rc::radio_preset_airtime_us(
      rc::kRadioConfigTable[phy], static_cast<std::uint8_t>(octets));
  return static_cast<sc::Tick>((us + 999U) / 1000U);
}

sc::Tick detect_ms(std::uint8_t phy) {
  const auto& e = rc::kRadioConfigTable[phy];
  const std::uint32_t sym_us = ((1UL << e.sf) * 1000UL) / e.bw_khz;
  return static_cast<sc::Tick>((5U * sym_us + 999U) / 1000U);
}

struct Air {
  bool busy = false;
  bool lost = false;
  sc::Tick start = 0;
  sc::Tick end = 0;
  std::uint8_t phy = 0;
  std::size_t n = 0;
  std::array<std::byte, 255> buf{};
};

struct Side {
  sa::BytePump p{};
  Air air{};
  bool station = false;
  sc::Tick phase = 0;
  std::uint8_t phy = kIdx250;     // active TX hold
  std::uint8_t rx_phy = kIdx250;  // active RX hold (switches at E63/E64)
  // AO_Radio state. tx_active stays set until the radio tick polls TxDone.
  bool tx_active = false;
  bool rx_on = false;
  sc::Tick rx_arm = 0;
  bool rx_pending = false;
  std::size_t rx_n = 0;
  std::array<std::byte, 255> rx_buf{};
  rc::radio_top::Controls controls{};  // pump_radio_controls (AO_Radio_set_controls)
  // Adapter state (ao_telemetry.cpp).
  bool armed = false;
  std::uint8_t pend = 0;
  int ok = 0;
  int revert = 0;
  int cancelled = 0;
  int remote_apply = 0;
};

void boot(Side& s, sc::Tick t) {
  if (s.station) {
    sa::pump_init(s.p, sc::Scid{2}, sc::Scid{1});
  } else {
    sa::pump_init(s.p, sc::Scid{1}, sc::Scid{2});
  }
  // boot_starcom_session: the hail catalog is the runtime PHY.
  sc::macLoadHailCommValue(s.p.mac, sa::pump_comm_value_for_catalog(s.phy));
  s.p.defer_spdu_fifo_empty = true;
  sa::pump_start_session(s.p, s.station, t);
  s.controls = sa::pump_radio_controls(s.p);
}

// AO_Radio_request_config, then AO_Telemetry_on_radio_phy_applied: PHY change, session kept (W6).
void apply(Side& s, std::uint8_t idx, sc::Tick t) {
  if (idx == s.phy && idx == s.rx_phy) {
    return;
  }
  s.phy = idx;
  s.rx_phy = idx;
  s.armed = false;
  sa::pump_on_phy_applied(s.p);
  if (rc::radio_top::receiver_on(s.controls)) {
    s.rx_on = true;
    s.rx_arm = t;
    s.rx_pending = false;
  }
}

// starcom_poll_mac_radio, including AO_Radio_set_controls.
void poll(Side& s, sc::Tick t) {
  for (;;) {
    const auto n = sa::pump_poll_mac_notify(s.p);
    if (n == sc::MacNotify::none) {
      break;
    }
    if (n == sc::MacNotify::comm_change_apply_rx && s.p.pending_catalog_valid) {
      s.pend = s.p.pending_catalog_idx;
      s.rx_phy = s.pend;  // E63/E64: live RX hold retuned before TX->RX turnaround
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
  s.controls = sa::pump_radio_controls(s.p);
  if (!rc::radio_top::receiver_on(s.controls)) {
    s.rx_on = false;
  }
  if (s.p.remote_apply_now && s.p.pending_catalog_valid) {
    s.p.remote_apply_now = false;
    s.pend = s.p.pending_catalog_idx;
    ++s.remote_apply;
    apply(s, s.pend, t);
  }
}

struct Sim {
  Side stn{};
  Side veh{};
  sc::Tick t = 0;
  bool radio_first = true;  // order of the two AOs inside one QF tick
  rc::TelemetryState telem{};
  bool press_pending = false;
  std::uint8_t press_idx = 0;
  bool press_done = false;
  bool press_accepted = false;

  void start(sc::Tick stn_phase, bool radio_before_telem) {
    stn.station = true;
    stn.phase = stn_phase;
    radio_first = radio_before_telem;
    boot(stn, 0);
    boot(veh, 0);
    stn.rx_on = true;
    veh.rx_on = true;
    telem.q_w = 32767;
  }

  // The frame from tx ends on air now; mark whether rx heard it.
  void finish_air(Side& tx, Side& rx) {
    tx.air.busy = false;
    const bool heard = !tx.air.lost && rx.rx_on && !rx.air.busy &&
                       rx.rx_phy == tx.air.phy &&
                       (rx.rx_arm + detect_ms(tx.air.phy) <= tx.air.start);
    if (heard) {
      rx.rx_pending = true;
      rx.rx_n = tx.air.n;
      rx.rx_buf = tx.air.buf;
    }
  }

  // AO_Radio_send while idle: TX starts now, RX off.
  bool start_air(Side& tx, Side& rx, sc::Tick now) {
    if (tx.tx_active) {
      return false;
    }
    const auto n = sa::pump_air_to_send(tx.p, tx.air.buf);
    if (!n.has_value() || *n == 0) {
      return false;
    }
    tx.tx_active = true;
    tx.air.busy = true;
    tx.air.lost = rx.air.busy;
    if (rx.air.busy) {
      rx.air.lost = true;
    }
    tx.air.n = *n;
    tx.air.phy = tx.phy;
    tx.air.start = now;
    tx.air.end = now + air_ms(tx.phy, *n);
    tx.rx_on = false;
    tx.rx_pending = false;
    return true;
  }

  // ao_radio.cpp handle_radio_tick (+ handle_tx_done).
  void radio_tick(Side& s, Side& peer, sc::Tick now) {
    if (s.tx_active) {
      if (now < s.air.end) {
        return;
      }
      s.tx_active = false;
      // handle_tx_done: AO_Telemetry_drain_after_tx.
      sa::pump_spdu_air_complete(s.p, now);
      if (!start_air(s, peer, now)) {
        sa::pump_check_no_frames_pending(s.p, now, s.tx_active);
        poll(s, now);
      } else {
        poll(s, now);
        return;
      }
      if (!rc::radio_top::receiver_on(s.controls)) {
        s.rx_on = false;
        return;
      }
      if (!s.rx_on) {
        s.rx_on = true;
        s.rx_arm = now;
      }
      return;
    }
    if (rc::radio_top::receiver_on(s.controls)) {
      if (!s.rx_on) {
        s.rx_on = true;
        s.rx_arm = now;
      }
      if (s.rx_pending) {
        s.rx_pending = false;
        sa::pump_handle_air(s.p, std::span<const std::byte>(s.rx_buf.data(),
                                                            s.rx_n));
        poll(s, now);
      }
    }
  }

  // AO_Telemetry SIG_TELEM_TICK: pump_tick, poll, nav submit, drain.
  void telem_tick(Side& s, Side& peer, sc::Tick now, sc::Tick qf) {
    sa::pump_tick(s.p, now, s.tx_active);
    poll(s, now);
    if (s.station && press_pending && s.p.mac.mode == sc::MacMode::active &&
        s.p.mac.state == sc::MacState::s60) {
      press_pending = false;
      press_done = true;
      press_accepted = sa::pump_begin_comm_change(s.p, press_idx, now, s.tx_active);
      poll(s, now);
    }
    if (!s.station && ((qf - s.phase) % kNavPeriod) == 0) {
      std::array<std::byte, 64> pkt{};
      const auto pn = sa::pump_pack_nav_packet(s.p, pkt, telem);
      if (pn) {
        (void)sa::pump_submit_sdu(
            s.p, std::span<const std::byte>(pkt.data(), *pn), true);
      }
    }
    (void)start_air(s, peer, now);
  }

  // The second AO in a QF tick reads now_ms() 1 ms later.
  void qf_tick(Side& s, Side& peer) {
    if (radio_first) {
      radio_tick(s, peer, t);
      telem_tick(s, peer, t + 1U, t);
    } else {
      telem_tick(s, peer, t, t);
      radio_tick(s, peer, t + 1U);
    }
  }

  void step_ms() {
    ++t;
    if (stn.air.busy && t == stn.air.end) {
      finish_air(stn, veh);
    }
    if (veh.air.busy && t == veh.air.end) {
      finish_air(veh, stn);
    }
    if ((t % kTick) == veh.phase) {
      qf_tick(veh, stn);
    }
    if ((t % kTick) == stn.phase) {
      qf_tick(stn, veh);
    }
  }

  void run_until(sc::Tick end) {
    while (t < end) {
      step_ms();
    }
  }

  bool hop(std::uint8_t idx) {
    press_pending = true;
    press_idx = idx;
    press_done = false;
    press_accepted = false;
    const sc::Tick limit = t + 10000U;
    while (t < limit && !press_done) {
      step_ms();
    }
    if (!press_done) {
      return false;
    }
    run_until(t + 8000U);
    return press_accepted;
  }
};

// 211.0-B-6 6.2.4.3 and 6.2.4.4: the lead-in covers the peer turnaround.
static_assert(sa::kCarrierOnlyMs + sa::kAcquisitionIdleMs >=
              sa::kPeerDeafWindowMs + sa::kPreambleDetectMs);

TEST(StarcomHopTurnaround, MibLeadInIsTheNamedValue) {
  sa::BytePump p{};
  sa::pump_init(p, sc::Scid{2}, sc::Scid{1});
  EXPECT_EQ(p.mac.mib.carrier_only_duration, sa::kCarrierOnlyMs);
  EXPECT_EQ(p.mac.mib.acquisition_idle_duration, sa::kAcquisitionIdleMs);
  sa::pump_init(p, sc::Scid{1}, sc::Scid{2});
  EXPECT_EQ(p.mac.mib.carrier_only_duration, sa::kCarrierOnlyMs);
  EXPECT_EQ(p.mac.mib.acquisition_idle_duration, sa::kAcquisitionIdleMs);
}

// Hops 250 -> 500 -> 125 -> 250 at every station tick offset, both AO orders.
TEST(StarcomHopTurnaround, HopCompletesAtEveryTickPhase) {
  const std::array<std::uint8_t, 3> path{kIdx500, kIdx125, kIdx250};
  for (int order = 0; order < 2; ++order) {
    for (sc::Tick phase = 0; phase < kTick; ++phase) {
      static Sim sim{};
      sim = Sim{};
      sim.start(phase, order == 0);
      sim.run_until(kSessionUp);
      ASSERT_EQ(sim.stn.p.mac.mode, sc::MacMode::active)
          << "phase " << phase << " order " << order;
      int hops = 0;
      for (const std::uint8_t idx : path) {
        const bool pressed = sim.hop(idx);
        ++hops;
        EXPECT_TRUE(pressed) << "phase " << phase << " order " << order;
        EXPECT_EQ(sim.stn.phy, idx)
            << "phase " << phase << " order " << order << " hop " << hops;
        EXPECT_EQ(sim.veh.phy, idx)
            << "phase " << phase << " order " << order << " hop " << hops;
        EXPECT_EQ(sim.stn.ok, hops)
            << "phase " << phase << " order " << order << " hop " << hops;
        if (sim.stn.phy != idx || sim.veh.phy != idx) {
          break;
        }
      }
      EXPECT_EQ(sim.stn.cancelled, 0) << "phase " << phase << " order " << order;
      EXPECT_EQ(sim.stn.revert, 0) << "phase " << phase << " order " << order;
    }
  }
}

}  // namespace
