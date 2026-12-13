// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Host tests for R-70 (C2b): AO_Telemetry per-post ScTxRing + cap (ao_telemetry_tx.h)
// and AO_Radio RadioTxHold retry / FIFO order (ao_radio_tx_hold.h).

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <vector>

#include "active_objects/ao_radio_tx_hold.h"
#include "active_objects/ao_telemetry_tx.h"
#include "rocketchip/telemetry_state.h"
#include "starcom/ccsds/copp.h"
#include "starcom/ccsds/pltu.h"
#include "starcom/ccsds/v3.h"
#include "starcom_adapt/prox_link_session.h"
#include "starcom_adapt/rc_sdu_codecs.h"
#include "starcom_enter_s50.h"

namespace {

using rc::starcom_adapt::BytePump;
using rc::starcom_adapt::pump_air_to_send;
using rc::starcom_adapt::pump_init;
using rc::starcom_adapt::pump_pack_ack_packet;
using rc::starcom_adapt::pump_pack_cmd_packet;
using rc::starcom_adapt::pump_pack_nav_packet;
using rc::starcom_adapt::pump_submit_sdu;
using rc::starcom_adapt::pump_tick;

using Bytes = std::vector<std::byte>;

Bytes to_bytes(const std::uint8_t* data, std::uint8_t len) {
    Bytes out(len);
    for (std::uint8_t i = 0U; i < len; ++i) {
        out[i] = static_cast<std::byte>(data[i]);
    }
    return out;
}

bool is_p_frame(const Bytes& wire) {
    const auto pltu = starcom::ccsds::decodePltu(
        std::span<const std::byte>(wire.data(), wire.size()));
    if (!pltu.has_value()) {
        return false;
    }
    const auto v3 = starcom::ccsds::decodeV3(pltu->frame);
    return v3.has_value() && v3->fields.p_frame;
}

bool is_u_frame(const Bytes& wire) {
    const auto pltu = starcom::ccsds::decodePltu(
        std::span<const std::byte>(wire.data(), wire.size()));
    if (!pltu.has_value()) {
        return false;
    }
    const auto v3 = starcom::ccsds::decodeV3(pltu->frame);
    return v3.has_value() && !v3->fields.p_frame;
}

// Mirrors AO_Radio's handle_tx_event / handle_tx_done / handle_tx_timeout /
// handle_radio_tick (src/active_objects/ao_radio.cpp) using RadioTxHold.
// Stores event pointers only, matching QP cooperative delivery.
struct FakeRadio {
    std::vector<const rc::RadioTxEvt*> queue;
    std::vector<Bytes> posted;
    std::vector<Bytes> air;
    rc::RadioTxHold hold;
    bool initialized = true;
    bool tx_active = false;
    bool tx_allowed = true;
    bool start_fails = false;
    int start_fail_count = 0;
    int dropped = 0;

    bool radio_tx_active() const {
        return tx_active || hold.has_frame();
    }

    bool start_tx(const std::uint8_t* data, std::uint8_t len) {
        if (len == 0U || !initialized || start_fails) {
            return false;
        }
        tx_active = true;
        air.push_back(to_bytes(data, len));
        return true;
    }

    bool try_start_held() {
        if (!hold.has_frame() || tx_active || !tx_allowed) {
            return false;
        }
        if (start_tx(hold.buf, hold.len)) {
            hold.commit_started();
            return true;
        }
        ++start_fail_count;
        if (hold.note_start_failed()) {
            ++dropped;
        }
        return false;
    }

    void post(rc::RadioTxEvt* evt) {
        queue.push_back(evt);
        posted.push_back(to_bytes(evt->buf, evt->len));
    }

    void run_queue(rc::ScTxRing& ring) {
        const auto batch = queue;
        queue.clear();
        for (const rc::RadioTxEvt* evt : batch) {
            ring.note_taken();
            if (!tx_allowed) {
                if (evt->len > 0U && !hold.store(evt->buf, evt->len)) {
                    ++dropped;
                }
                continue;
            }
            if (tx_active) {
                if (evt->len > 0U && !hold.store(evt->buf, evt->len)) {
                    ++dropped;
                }
                continue;
            }
            if (!initialized || evt->len == 0U) {
                continue;
            }
            if (hold.has_frame()) {
                if (try_start_held()) {
                    (void)hold.store(evt->buf, evt->len);
                    continue;
                }
                if (hold.has_frame()) {
                    ++dropped;
                    continue;
                }
            }
            if (!start_tx(evt->buf, evt->len)) {
                ++start_fail_count;
                if (!hold.store(evt->buf, evt->len, 1U)) {
                    ++dropped;
                }
            }
        }
    }

    void tx_done() {
        tx_active = false;
        (void)try_start_held();
    }

    void tx_timeout() {
        tx_active = false;
        (void)try_start_held();
    }

    void radio_tick() {
        (void)try_start_held();
    }
};

// Mirrors AO_Telemetry's drain_frames wrapper and encode_and_send nav guard
// (src/active_objects/ao_telemetry.cpp:615-643, 720-770, 1455-1467).
bool drain_once(BytePump& pump, rc::ScTxRing& ring, FakeRadio& radio) {
    if (radio.radio_tx_active()) {
        return false;
    }
    const auto post = [&](rc::RadioTxEvt* evt) { radio.post(evt); };
    const auto noop = []() {};
    return rc::drain_frames(pump, ring, 2U, post, noop);
}

void vehicle_tick(BytePump& pump,
                  rc::ScTxRing& ring,
                  FakeRadio& radio,
                  starcom::ccsds::Tick now_ms,
                  bool& nav_due) {
    pump_tick(pump, now_ms);
    (void)drain_once(pump, ring, radio);
    if (pump.copp.seq_n != 0U || pump.copp.exp_full ||
        pump.copp.sys.need_plcw) {
        (void)drain_once(pump, ring, radio);
        if (pump.copp.seq_n != 0U || pump.copp.exp_full) {
            return;
        }
    }
    if (!nav_due) {
        return;
    }
    if (!ring.room()) {
        return;
    }
    nav_due = false;
    rc::TelemetryState telem{};
    telem.met_ms = static_cast<std::uint32_t>(now_ms);
    std::array<std::byte, 96> pkt{};
    const auto pn = pump_pack_nav_packet(pump, pkt, telem);
    ASSERT_TRUE(pn.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    pump, std::span<const std::byte>(pkt.data(), *pn), true)
                    .has_value());
    (void)drain_once(pump, ring, radio);
}

void submit_exp_ack(BytePump& vehicle) {
    rc::ccsds::CommandAckPayload ack{};
    ack.cmd_id = 400;
    ack.cmd_seq = 0;
    ack.result = 0;
    std::array<std::byte, 64> pkt{};
    const auto n = pump_pack_ack_packet(vehicle, pkt, ack);
    ASSERT_TRUE(n.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    vehicle, std::span<const std::byte>(pkt.data(), *n), true)
                    .has_value());
}

}  // namespace

// X1: PLCW + expedited ACK + nav due in one vehicle tick.
TEST(AoTelemetryTx, VehiclePlcwAckNavDueOneTick) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(vehicle);
    submit_exp_ack(vehicle);
    vehicle.copp.sys.need_plcw = true;

    rc::ScTxRing ring;
    FakeRadio radio;
    bool nav_due = true;

    vehicle_tick(vehicle, ring, radio, 100U, nav_due);
    ASSERT_LE(radio.posted.size(), 2U);
    ASSERT_EQ(radio.posted.size(), 2U);
    EXPECT_TRUE(is_p_frame(radio.posted[0]));
    EXPECT_TRUE(is_u_frame(radio.posted[1]));
    EXPECT_TRUE(nav_due);

    radio.run_queue(ring);
    ASSERT_EQ(radio.air.size(), 1U);
    EXPECT_EQ(radio.air[0], radio.posted[0]);
    EXPECT_TRUE(radio.hold.has_frame());
    EXPECT_EQ(to_bytes(radio.hold.buf, radio.hold.len), radio.posted[1]);
    EXPECT_EQ(radio.dropped, 0);

    radio.tx_done();
    ASSERT_EQ(radio.air.size(), 2U);
    EXPECT_EQ(radio.air[1], radio.posted[1]);

    radio.tx_done();
    vehicle_tick(vehicle, ring, radio, 110U, nav_due);
    EXPECT_FALSE(nav_due);
    ASSERT_EQ(radio.posted.size(), 3U);

    radio.run_queue(ring);
    ASSERT_EQ(radio.air.size(), 3U);
    EXPECT_EQ(radio.air, radio.posted);
    EXPECT_EQ(radio.dropped, 0);
}

// X2: Two-post aliasing check: PLCW + nav due in the same tick.
TEST(AoTelemetryTx, VehiclePlcwThenNavSameTick) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(vehicle);
    vehicle.copp.sys.need_plcw = true;

    rc::ScTxRing ring;
    FakeRadio radio;
    bool nav_due = true;

    vehicle_tick(vehicle, ring, radio, 100U, nav_due);
    ASSERT_EQ(radio.posted.size(), 2U);
    EXPECT_TRUE(is_p_frame(radio.posted[0]));
    EXPECT_TRUE(is_u_frame(radio.posted[1]));
    EXPECT_FALSE(nav_due);

    radio.run_queue(ring);
    ASSERT_EQ(radio.air.size(), 1U);
    EXPECT_EQ(radio.air[0], radio.posted[0]);
    EXPECT_TRUE(radio.hold.has_frame());
    EXPECT_EQ(to_bytes(radio.hold.buf, radio.hold.len), radio.posted[1]);
    EXPECT_EQ(radio.dropped, 0);

    radio.tx_done();
    ASSERT_EQ(radio.air.size(), 2U);
    EXPECT_EQ(radio.air, radio.posted);
}

// X3: Station drain posts PLCW then Sequence Controlled command without alias.
TEST(AoTelemetryTx, StationPlcwThenSeqCommand) {
    static BytePump station{};
    pump_init(station, starcom::ccsds::Scid{2}, starcom::ccsds::Scid{1});
    enter_s50(station);
    std::array<std::byte, 64> cmd{};
    const auto cn = pump_pack_cmd_packet(
        station, cmd, rc::CmdSduFields{400, 1, {1.0F, 0.0F, 0.0F, 0.0F, 0.0F}});
    ASSERT_TRUE(cn.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    station, std::span<const std::byte>(cmd.data(), *cn), false)
                    .has_value());
    station.copp.sys.need_plcw = true;

    rc::ScTxRing ring;
    FakeRadio radio;
    ASSERT_TRUE(drain_once(station, ring, radio));
    ASSERT_EQ(radio.posted.size(), 2U);
    EXPECT_TRUE(is_p_frame(radio.posted[0]));
    EXPECT_TRUE(is_u_frame(radio.posted[1]));

    radio.run_queue(ring);
    ASSERT_EQ(radio.air.size(), 1U);
    EXPECT_EQ(radio.air[0], radio.posted[0]);
    EXPECT_TRUE(radio.hold.has_frame());
    EXPECT_EQ(to_bytes(radio.hold.buf, radio.hold.len), radio.posted[1]);
    EXPECT_EQ(radio.dropped, 0);

    radio.tx_done();
    ASSERT_EQ(radio.air.size(), 2U);
    EXPECT_EQ(radio.air, radio.posted);
}

// X4: ScTxRing slot separation, capacity cap, saturation, and size bounds.
TEST(AoTelemetryTx, RingSlotsAndCap) {
    rc::ScTxRing ring;
    EXPECT_TRUE(ring.room());

    const std::array<std::byte, 3> a{std::byte{0x11}, std::byte{0x22}, std::byte{0x33}};
    const std::array<std::byte, 4> b{std::byte{0x44}, std::byte{0x55}, std::byte{0x66}, std::byte{0x77}};
    const std::array<std::byte, 2> c{std::byte{0x88}, std::byte{0x99}};

    rc::RadioTxEvt* e1 = ring.stage(a);
    ASSERT_NE(e1, nullptr);
    rc::RadioTxEvt* e2 = ring.stage(b);
    ASSERT_NE(e2, nullptr);
    EXPECT_NE(e1, e2);
    EXPECT_EQ(e1->len, 3U);
    EXPECT_EQ(e2->len, 4U);
    EXPECT_EQ(e1->buf[0], 0x11U);
    EXPECT_EQ(e2->buf[0], 0x44U);

    EXPECT_FALSE(ring.room());
    EXPECT_EQ(ring.stage(c), nullptr);

    ring.note_taken();
    EXPECT_TRUE(ring.room());
    rc::RadioTxEvt* e3 = ring.stage(c);
    ASSERT_NE(e3, nullptr);
    EXPECT_EQ(e3, e1);
    EXPECT_EQ(e3->len, 2U);
    EXPECT_EQ(e3->buf[0], 0x88U);
    EXPECT_EQ(e2->buf[0], 0x44U);

    ring.note_taken();
    ring.note_taken();
    ring.note_taken();
    EXPECT_EQ(ring.pending(), 0U);
    EXPECT_TRUE(ring.room());

    EXPECT_EQ(ring.stage(std::span<const std::byte>{}), nullptr);
    std::array<std::byte, 257> oversize{};
    EXPECT_EQ(ring.stage(oversize), nullptr);
}

// X5: Selection is suppressed when the ring has no room (COP-P state unchanged).
TEST(AoTelemetryTx, DrainWithNoRoomSelectsNothing) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(vehicle);
    vehicle.copp.sys.need_plcw = true;

    rc::ScTxRing ring;
    const std::array<std::byte, 2> fill{std::byte{0x01}, std::byte{0x02}};
    ASSERT_NE(ring.stage(fill), nullptr);
    ASSERT_NE(ring.stage(fill), nullptr);

    const std::uint8_t vs_before = vehicle.copp.fop.v_s;
    const bool exp_before = vehicle.copp.exp_full;
    FakeRadio radio;

    const bool drained = drain_once(vehicle, ring, radio);
    EXPECT_FALSE(drained);
    EXPECT_TRUE(radio.posted.empty());
    EXPECT_TRUE(vehicle.copp.sys.need_plcw);
    EXPECT_EQ(vehicle.copp.fop.v_s, vs_before);
    EXPECT_EQ(vehicle.copp.exp_full, exp_before);

    ring.note_taken();
    ring.note_taken();
    EXPECT_TRUE(drain_once(vehicle, ring, radio));
    EXPECT_FALSE(vehicle.copp.sys.need_plcw);
    EXPECT_EQ(radio.posted.size(), 1U);
}

// X6a: R-70 path (ii) — held frame survives TX timeout and preserves FIFO order.
TEST(AoTelemetryTx, TimeoutWithHeldFramePreservesFifoOrder) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(vehicle);
    submit_exp_ack(vehicle);
    vehicle.copp.sys.need_plcw = true;

    rc::ScTxRing ring;
    FakeRadio radio;
    ASSERT_TRUE(drain_once(vehicle, ring, radio));
    ASSERT_EQ(radio.posted.size(), 2U);
    radio.run_queue(ring);
    ASSERT_EQ(radio.air.size(), 1U);
    ASSERT_TRUE(radio.hold.has_frame());

    // Case 1: timeout while tx_allowed is true releases held ACK immediately.
    radio.tx_timeout();
    ASSERT_EQ(radio.air.size(), 2U);
    EXPECT_EQ(radio.air[1], radio.posted[1]);
    EXPECT_FALSE(radio.hold.has_frame());
    EXPECT_EQ(radio.dropped, 0);

    // Case 2: timeout while tx_allowed was false keeps held ACK until idle TX.
    radio.tx_done();
    submit_exp_ack(vehicle);
    vehicle.copp.sys.need_plcw = true;
    ASSERT_TRUE(drain_once(vehicle, ring, radio));
    radio.run_queue(ring);
    const Bytes held_ack = radio.posted.back();
    ASSERT_EQ(radio.air.size(), 3U);

    // Park a second frame via receive-contact timeout, then post a new nav frame.
    radio.tx_allowed = false;
    radio.tx_timeout();
    EXPECT_TRUE(radio.hold.has_frame());
    radio.tx_allowed = true;

    rc::TelemetryState telem{};
    std::array<std::byte, 96> pkt{};
    const auto pn = pump_pack_nav_packet(vehicle, pkt, telem);
    ASSERT_TRUE(pn.has_value());
    ASSERT_TRUE(pump_submit_sdu(
                    vehicle, std::span<const std::byte>(pkt.data(), *pn), true)
                    .has_value());
    // Force drain_once directly to exercise idle-path deferral in FakeRadio.
    const auto post = [&](rc::RadioTxEvt* evt) { radio.post(evt); };
    const auto noop = []() {};
    ASSERT_TRUE(rc::drain_frames(vehicle, ring, 1U, post, noop));
    const Bytes nav_wire = radio.posted.back();
    radio.run_queue(ring);

    // Held ACK must air before the newly posted nav frame.
    ASSERT_EQ(radio.air.size(), 4U);
    EXPECT_EQ(radio.air[3], held_ack);
    EXPECT_TRUE(radio.hold.has_frame());
    radio.tx_done();
    ASSERT_EQ(radio.air.size(), 5U);
    EXPECT_EQ(radio.air[4], nav_wire);
    EXPECT_EQ(radio.dropped, 0);
}

// X6b: R-70 path (i) — failed radio_start_tx keeps held frame and retries on tick.
TEST(AoTelemetryTx, FailedHeldStartKeepsFrameAndRetriesOnTick) {
    static BytePump vehicle{};
    pump_init(vehicle, starcom::ccsds::Scid{1}, starcom::ccsds::Scid{2});
    enter_s50(vehicle);
    submit_exp_ack(vehicle);
    vehicle.copp.sys.need_plcw = true;

    rc::ScTxRing ring;
    FakeRadio radio;
    ASSERT_TRUE(drain_once(vehicle, ring, radio));
    radio.run_queue(ring);
    ASSERT_EQ(radio.air.size(), 1U);
    ASSERT_TRUE(radio.hold.has_frame());

    radio.start_fails = true;
    radio.tx_done();
    EXPECT_EQ(radio.start_fail_count, 1);
    EXPECT_TRUE(radio.hold.has_frame());
    EXPECT_EQ(radio.hold.start_fails, 1U);
    EXPECT_EQ(radio.air.size(), 1U);
    EXPECT_EQ(radio.dropped, 0);

    radio.start_fails = false;
    radio.radio_tick();
    ASSERT_EQ(radio.air.size(), 2U);
    EXPECT_EQ(radio.air, radio.posted);
    EXPECT_FALSE(radio.hold.has_frame());
    EXPECT_EQ(radio.dropped, 0);
}

// X6c: Held frame drops cleanly after kHeldTxMaxStartFails (3) failed starts.
TEST(AoTelemetryTx, FailedHeldStartDropsAfterRetryLimit) {
    rc::ScTxRing ring;
    FakeRadio radio;
    const std::array<std::byte, 4> f1{std::byte{0xA1}, std::byte{0xA2}, std::byte{0xA3}, std::byte{0xA4}};
    const std::array<std::byte, 4> f2{std::byte{0xB1}, std::byte{0xB2}, std::byte{0xB3}, std::byte{0xB4}};
    const std::array<std::byte, 4> f3{std::byte{0xC1}, std::byte{0xC2}, std::byte{0xC3}, std::byte{0xC4}};

    radio.post(ring.stage(f1));
    radio.post(ring.stage(f2));
    radio.run_queue(ring);
    ASSERT_EQ(radio.air.size(), 1U);
    ASSERT_TRUE(radio.hold.has_frame());

    radio.start_fails = true;
    radio.tx_done();   // fail 1
    radio.radio_tick();  // fail 2
    EXPECT_TRUE(radio.hold.has_frame());
    EXPECT_EQ(radio.dropped, 0);

    radio.radio_tick();  // fail 3 -> drop
    EXPECT_EQ(radio.start_fail_count, 3);
    EXPECT_FALSE(radio.hold.has_frame());
    EXPECT_EQ(radio.dropped, 1);

    radio.start_fails = false;
    radio.post(ring.stage(f3));
    radio.run_queue(ring);
    ASSERT_EQ(radio.air.size(), 2U);
    EXPECT_EQ(radio.air[1], Bytes(f3.begin(), f3.end()));
}

// X6d: Idle start failure stages the frame into hold with start_fails=1 for retry.
TEST(AoTelemetryTx, IdleStartFailStagesIntoHoldForRetry) {
    rc::ScTxRing ring;
    FakeRadio radio;
    const std::array<std::byte, 4> f1{std::byte{0xD1}, std::byte{0xD2}, std::byte{0xD3}, std::byte{0xD4}};

    radio.start_fails = true;
    radio.post(ring.stage(f1));
    radio.run_queue(ring);
    EXPECT_EQ(radio.start_fail_count, 1);
    EXPECT_TRUE(radio.hold.has_frame());
    EXPECT_EQ(radio.hold.start_fails, 1U);
    EXPECT_TRUE(radio.air.empty());

    radio.start_fails = false;
    radio.radio_tick();
    ASSERT_EQ(radio.air.size(), 1U);
    EXPECT_EQ(radio.air[0], Bytes(f1.begin(), f1.end()));
    EXPECT_FALSE(radio.hold.has_frame());
    EXPECT_EQ(radio.dropped, 0);
}
