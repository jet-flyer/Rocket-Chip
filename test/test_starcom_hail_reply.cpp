// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Station hail and the vehicle's first reply, 1 ms time steps (push 1 Hail_Wait
// regression after the R-40 lead-in change).
// Its own fake radio; it does not use the link-sim harness. Each end runs
// AO_Radio and AO_Telemetry on its own 10 ms QF tick (kAoTickMs); the station
// tick is offset 0-9 ms from the vehicle tick. TxDone and RxDone are polled
// only on the radio tick. A frame starts on air a TX-start latency after the
// post and is heard if the receiver was on when the frame started, stayed on,
// and is on the same preset. There is no preamble lock rule. The reply starts
// at least one lead-in (50 ms) after the hail ends, and the station RX opens
// at most two ticks after the hail ends, so no lock rule is needed.
// The vehicle's nav slot is empty when the hail lands (its last nav frame
// just left), so its next nav frame comes up to one nav interval later.

#include <gtest/gtest.h>

#include "starcom_adapt/prox_link_session.h"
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

constexpr sc::Tick kTick = sa::kAoTickMs;
// TX-start latency budget: post to the first symbol on air. Not measured.
// About the 30 ms that the WIP link sim fits to the bench logs; firmware TX
// timestamps replace it later (test value, project choice).
constexpr sc::Tick kTxStartBudgetMs = 30;
constexpr sc::Tick kTxStartStepMs = 10;
// idx4, 125 kHz / 2 Hz: the slowest fitting preset (largest Hail_Wait term).
constexpr std::uint8_t kIdxSlowest = 4;

sc::Tick air_ms(std::uint8_t phy, std::size_t octets) {
  const auto us = rc::radio_preset_airtime_us(
      rc::kRadioConfigTable[phy], static_cast<std::uint8_t>(octets));
  return static_cast<sc::Tick>((us + 999U) / 1000U);
}

sc::Tick nav_interval_ms(std::uint8_t phy) {
  return 1000U / rc::kRadioConfigTable[phy].nav_rate_hz;
}

bool fits(std::size_t i) {
  const auto& e = rc::kRadioConfigTable[i];
  return rc::radio_config_nav_fits_hz(e.bw_khz, e.nav_rate_hz, e.sf,
                                      rc::kRadioConfigNavPltuBytes);
}

// Worst time from E35 to delivery of the first vehicle frame after a lost
// PLCW: lead-in, vehicle RxDone poll and station RxDone poll (one tick each),
// TX-start budget, PLCW on air, one nav interval, and one nav frame on air.
constexpr sc::Tick reply_budget_ms(rc::RadioConfigEntry const& e) {
  const sc::Tick report_ms =
      (rc::radio_config_nav_airtime_us(e.sf, e.bw_khz, sa::kReportPltuBytes) +
       999U) / 1000U;
  const sc::Tick nav_ms =
      (rc::radio_config_nav_airtime_us(e.sf, e.bw_khz,
                                       rc::kRadioConfigNavPltuBytes) + 999U) /
      1000U;
  return sa::kCarrierOnlyMs + sa::kAcquisitionIdleMs + (2U * kTick) +
         kTxStartBudgetMs + report_ms + (1000U / e.nav_rate_hz) + nav_ms;
}

constexpr bool hail_wait_covers_every_fitting_preset() {
  for (std::size_t i = 0; i < rc::kRadioConfigTableSize; ++i) {
    const auto& e = rc::kRadioConfigTable[i];
    if (rc::radio_config_nav_fits_hz(e.bw_khz, e.nav_rate_hz, e.sf,
                                     rc::kRadioConfigNavPltuBytes) &&
        sa::kHailWaitMs < reply_budget_ms(e)) {
      return false;
    }
  }
  return true;
}
static_assert(hail_wait_covers_every_fitting_preset(),
              "Hail_Wait_Duration shorter than lead-in + first reply + one "
              "nav repeat at a fitting preset");

struct Air {
  bool busy = false;
  bool lost = false;
  sc::Tick start = 0;
  sc::Tick end = 0;
  std::size_t n = 0;
  std::array<std::byte, 255> buf{};
};

struct Side {
  sa::BytePump p{};
  Air air{};
  bool station = false;
  sc::Tick phase = 0;
  bool tx_active = false;
  bool rx_on = true;
  sc::Tick rx_arm = 0;
  bool rx_pending = false;
  std::size_t rx_n = 0;
  std::array<std::byte, 255> rx_buf{};
  std::size_t last_rx_n = 0;
  bool mac_tx = false;
  bool mac_session = false;
  bool nav_on = false;
};

void poll(Side& s) {
  (void)sa::pump_poll_mac_notify(s.p);
  s.mac_tx = sa::pump_mac_phy(s.p).transmit;
  s.mac_session = (s.p.mac.mode == sc::MacMode::active);
}

struct Sim {
  Side stn{};
  Side veh{};
  bool with_vehicle = true;
  std::uint8_t phy = 0;
  sc::Tick t = 0;
  sc::Tick tx_start_ms = 0;
  sc::Tick nav_phase = 0;
  bool radio_first = true;
  bool drop_first_vehicle_frame = false;
  std::size_t vehicle_frames = 0;
  std::size_t dropped_n = 0;
  rc::TelemetryState telem{};
  // Station events seen from its state changes.
  sc::MacState prev{};
  int rehail = 0;
  bool e37 = false;
  std::size_t e37_n = 0;
  sc::Tick e35_t = 0;
  sc::Tick e36_t = 0;

  void boot(Side& s, bool station) {
    s.station = station;
    if (station) {
      sa::pump_init(s.p, sc::Scid{2}, sc::Scid{1});
    } else {
      sa::pump_init(s.p, sc::Scid{1}, sc::Scid{2});
    }
    sc::macLoadHailCommValue(s.p.mac, sa::pump_comm_value_for_catalog(phy));
    s.p.defer_spdu_fifo_empty = true;
    sa::pump_start_session(s.p, station, 0);
  }

  void start(std::uint8_t idx, sc::Tick stn_phase, bool radio_before_telem) {
    phy = idx;
    stn.phase = stn_phase;
    radio_first = radio_before_telem;
    boot(stn, true);
    boot(veh, false);
    telem.q_w = 32767;
    prev = stn.p.mac.state;
  }

  void finish_air(Side& tx, Side& rx) {
    tx.air.busy = false;
    if (!tx.station) {
      ++vehicle_frames;
      if (drop_first_vehicle_frame && vehicle_frames == 1U) {
        dropped_n = tx.air.n;
        return;
      }
    }
    const bool heard = !tx.air.lost && rx.rx_on && !rx.tx_active &&
                       (rx.rx_arm <= tx.air.start);
    if (heard) {
      rx.rx_pending = true;
      rx.rx_n = tx.air.n;
      rx.rx_buf = tx.air.buf;
    }
  }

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
    tx.air.start = now + tx_start_ms;
    tx.air.end = tx.air.start + air_ms(phy, *n);
    tx.rx_on = false;
    tx.rx_pending = false;
    return true;
  }

  void radio_tick(Side& s, Side& peer, sc::Tick now) {
    if (s.tx_active) {
      if (s.air.busy) {
        return;
      }
      s.tx_active = false;
      sa::pump_spdu_air_complete(s.p, now);
      poll(s);
      if (start_air(s, peer, now)) {
        return;
      }
      if (s.mac_session && s.mac_tx) {
        return;
      }
      if (!s.rx_on) {
        s.rx_on = true;
        s.rx_arm = now;
      }
      return;
    }
    if (!(s.mac_session && s.mac_tx)) {
      if (!s.rx_on) {
        s.rx_on = true;
        s.rx_arm = now;
      }
      if (s.rx_pending) {
        s.rx_pending = false;
        s.last_rx_n = s.rx_n;
        sa::pump_handle_air(s.p, std::span<const std::byte>(s.rx_buf.data(),
                                                            s.rx_n));
        poll(s);
        if (!s.station && s.p.mac.state == sc::MacState::s51) {
          s.nav_on = true;  // the hail landed with an empty nav slot
        }
      }
    }
  }

  void telem_tick(Side& s, Side& peer, sc::Tick now, sc::Tick qf) {
    sa::pump_tick(s.p, now);
    poll(s);
    if (!s.station && s.nav_on &&
        ((qf + nav_interval_ms(phy) - nav_phase) % nav_interval_ms(phy)) ==
            0U) {
      std::array<std::byte, 64> pkt{};
      const auto pn = sa::pump_pack_nav_packet(s.p, pkt, telem);
      if (pn) {
        (void)sa::pump_submit_sdu(
            s.p, std::span<const std::byte>(pkt.data(), *pn), true);
      }
    }
    (void)start_air(s, peer, now);
  }

  void qf_tick(Side& s, Side& peer) {
    if (radio_first) {
      radio_tick(s, peer, t);
      telem_tick(s, peer, t + 1U, t);
    } else {
      telem_tick(s, peer, t, t);
      radio_tick(s, peer, t + 1U);
    }
  }

  void observe() {
    const sc::MacState now = stn.p.mac.state;
    if (prev != sc::MacState::s36 && now == sc::MacState::s36) {  // E35
      e35_t = t;
    } else if (prev == sc::MacState::s36 && now == sc::MacState::s11) {
      ++rehail;
      e36_t = t;
    } else if (prev == sc::MacState::s36 && now == sc::MacState::s60) {
      e37 = true;
      e37_n = stn.last_rx_n;
    } else {
      /* other station changes: not checked here */
    }
    prev = now;
  }

  void step_ms() {
    ++t;
    if (stn.air.busy && t == stn.air.end) {
      finish_air(stn, veh);
    }
    if (with_vehicle && veh.air.busy && t == veh.air.end) {
      finish_air(veh, stn);
    }
    if (with_vehicle && (t % kTick) == veh.phase) {
      qf_tick(veh, stn);
    }
    if ((t % kTick) == stn.phase) {
      qf_tick(stn, veh);
    }
    observe();
  }

  // Run until E37 or the first re-hail.
  void run_first_hail() {
    const sc::Tick limit = t + (3U * sa::kHailWaitMs) + 2000U;
    while (t < limit && !e37 && rehail == 0) {
      step_ms();
    }
  }
};

TEST(StarcomHailReply, MibHailWaitIsTheFixedValue) {
  sa::BytePump p{};
  sa::pump_init(p, sc::Scid{2}, sc::Scid{1});
  EXPECT_EQ(p.mac.mib.hail_wait_duration, sa::kHailWaitMs);
  sa::pump_init(p, sc::Scid{1}, sc::Scid{2});
  EXPECT_EQ(p.mac.mib.hail_wait_duration, sa::kHailWaitMs);
}

// The budget again, with the radio port airtime (the value the firmware uses).
TEST(StarcomHailReply, HailWaitCoversFirstReplyAndOneRepeat) {
  sa::BytePump p{};
  sa::pump_init(p, sc::Scid{2}, sc::Scid{1});
  const sc::Tick hw = p.mac.mib.hail_wait_duration;
  for (std::uint8_t i = 0; i < rc::kRadioConfigTableSize; ++i) {
    if (!fits(i)) {
      continue;
    }
    const sc::Tick need = sa::kCarrierOnlyMs + sa::kAcquisitionIdleMs +
                          (2U * kTick) + kTxStartBudgetMs +
                          air_ms(i, sa::kReportPltuBytes) +
                          nav_interval_ms(i) +
                          air_ms(i, rc::kRadioConfigNavPltuBytes);
    EXPECT_GE(hw, need) << "preset " << static_cast<int>(i);
  }
}

// No vehicle: E36 (hail_repeat) runs one Hail_Wait after E35, to the tick.
TEST(StarcomHailReply, HailWaitExpiresWithNoResponder) {
  Sim sim{};
  sim.with_vehicle = false;
  sim.start(kIdxSlowest, 0, true);
  sim.run_first_hail();
  ASSERT_EQ(sim.rehail, 1);
  ASSERT_GT(sim.e35_t, 0U);
  EXPECT_GE(sim.e36_t - sim.e35_t, sa::kHailWaitMs);
  EXPECT_LT(sim.e36_t - sim.e35_t, sa::kHailWaitMs + kTick);
}

// First reply heard: E37 on the first hail, no re-hail.
TEST(StarcomHailReply, FirstHailCompletesWithNoRehail) {
  for (std::uint8_t idx = 0; idx < rc::kRadioConfigTableSize; ++idx) {
    if (!fits(idx)) {
      continue;
    }
    for (int order = 0; order < 2; ++order) {
      for (sc::Tick phase = 0; phase < kTick; ++phase) {
        for (sc::Tick l = 0; l <= kTxStartBudgetMs; l += kTxStartStepMs) {
          static Sim sim{};
          sim = Sim{};
          sim.tx_start_ms = l;
          sim.start(idx, phase, order == 0);
          sim.run_first_hail();
          EXPECT_TRUE(sim.e37) << "preset " << static_cast<int>(idx)
                               << " phase " << phase << " order " << order
                               << " L " << l;
          EXPECT_EQ(sim.rehail, 0) << "preset " << static_cast<int>(idx)
                                   << " phase " << phase << " order "
                                   << order << " L " << l;
        }
      }
    }
  }
}

// First PLCW lost: E37 runs on the vehicle's next nav frame, no re-hail.
TEST(StarcomHailReply, LostFirstPlcwCompletesOnNextNavFrame) {
  for (std::uint8_t idx = 0; idx < rc::kRadioConfigTableSize; ++idx) {
    if (!fits(idx)) {
      continue;
    }
    const sc::Tick r = nav_interval_ms(idx);
    for (int order = 0; order < 2; ++order) {
      for (sc::Tick phase = 0; phase < kTick; ++phase) {
        for (sc::Tick l = 0; l <= kTxStartBudgetMs; l += kTxStartStepMs) {
          for (sc::Tick nav = 0; nav < r; nav += kTick) {
            static Sim sim{};
            sim = Sim{};
            sim.tx_start_ms = l;
            sim.nav_phase = nav;
            sim.drop_first_vehicle_frame = true;
            sim.start(idx, phase, order == 0);
            sim.run_first_hail();
            ASSERT_EQ(sim.dropped_n, sa::kReportPltuBytes)
                << "preset " << static_cast<int>(idx);
            EXPECT_TRUE(sim.e37 && sim.rehail == 0 &&
                        sim.e37_n == rc::kRadioConfigNavPltuBytes)
                << "preset " << static_cast<int>(idx) << " phase " << phase
                << " order " << order << " L " << l << " nav " << nav
                << " rehail " << sim.rehail << " n " << sim.e37_n;
          }
        }
      }
    }
  }
}

}  // namespace
