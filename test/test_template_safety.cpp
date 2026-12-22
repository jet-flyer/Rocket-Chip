// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Host tests for JSF AV Rules 101-106 remediation (T-4 and T-7):
//   - rc::evt_cast<E> across all concrete QP/C event structs
//   - DBG_PRINT / DBG_ERROR / DBG_STATE with DEBUG enabled

#include <gtest/gtest.h>
#include <cstdint>
#include <string>

#include "host_stub_counters.h"
#include "rocketchip/ao_signals.h"
#include "rocketchip/rc_debug.h"

namespace rc { namespace rc_log_test {
extern "C" const char* host_capture_data();
extern "C" size_t host_capture_size();
extern "C" void host_capture_reset();
} }  // namespace rc::rc_log_test

namespace {

// Mirror structs matching ao_notify.cpp internal QP/C event definitions.
struct StationLinkEvtMirror {
    QEvt super;
    uint8_t mode;
    int16_t rssi;
    uint8_t apply;
};

struct CalIntentEvtMirror {
    QEvt super;
    uint8_t intent;
};

std::string captured() {
    return std::string(rc::rc_log_test::host_capture_data(),
                       rc::rc_log_test::host_capture_size());
}

}  // namespace

TEST(TemplateSafety, EvtCastAllPublicEventStructs) {
    rc::PhaseChangeEvt phase{};
    phase.phase = 3U;
    phase.timestamp_ms = 1234U;
    const auto* p_phase = rc::evt_cast<rc::PhaseChangeEvt>(&phase.super);
    EXPECT_EQ(p_phase, &phase);
    EXPECT_EQ(p_phase->phase, 3U);
    EXPECT_EQ(p_phase->timestamp_ms, 1234U);

    rc::LedPatternEvt led{};
    led.pattern = 5U;
    led.bar_level = 4U;
    const auto* p_led = rc::evt_cast<rc::LedPatternEvt>(&led.super);
    EXPECT_EQ(p_led, &led);
    EXPECT_EQ(p_led->pattern, 5U);
    EXPECT_EQ(p_led->bar_level, 4U);

    rc::SensorDataEvt sd{};
    sd.eskf_epoch = 77U;
    const auto* p_sd = rc::evt_cast<rc::SensorDataEvt>(&sd.super);
    EXPECT_EQ(p_sd, &sd);
    EXPECT_EQ(p_sd->eskf_epoch, 77U);

    rc::RadioTxEvt tx{};
    tx.len = 2U;
    tx.buf[0] = 0xAAU;
    tx.buf[1] = 0x55U;
    const auto* p_tx = rc::evt_cast<rc::RadioTxEvt>(&tx.super);
    EXPECT_EQ(p_tx, &tx);
    EXPECT_EQ(p_tx->len, 2U);
    EXPECT_EQ(p_tx->buf[0], 0xAAU);
    EXPECT_EQ(p_tx->buf[1], 0x55U);

    rc::RadioRxEvt rx{};
    rx.len = 1U;
    rx.buf[0] = 0x42U;
    rx.rssi = -72;
    rx.snr = 9;
    rx.rx_asm_us = 99999ULL;
    const auto* p_rx = rc::evt_cast<rc::RadioRxEvt>(&rx.super);
    EXPECT_EQ(p_rx, &rx);
    EXPECT_EQ(p_rx->len, 1U);
    EXPECT_EQ(p_rx->buf[0], 0x42U);
    EXPECT_EQ(p_rx->rssi, -72);
    EXPECT_EQ(p_rx->snr, 9);
    EXPECT_EQ(p_rx->rx_asm_us, 99999ULL);

    rc::RadioStatusEvt rs{};
    rs.link_quality = 3U;
    const auto* p_rs = rc::evt_cast<rc::RadioStatusEvt>(&rs.super);
    EXPECT_EQ(p_rs, &rs);
    EXPECT_EQ(p_rs->link_quality, 3U);

    rc::GcsCmdEvt gcs{};
    gcs.cmd_type = 4U;
    gcs.param = 0x1234U;
    const auto* p_gcs = rc::evt_cast<rc::GcsCmdEvt>(&gcs.super);
    EXPECT_EQ(p_gcs, &gcs);
    EXPECT_EQ(p_gcs->cmd_type, 4U);
    EXPECT_EQ(p_gcs->param, 0x1234U);

    rc::HealthStatusEvt hs{};
    hs.primary = 0xF0U;
    hs.secondary = 0x0FU;
    const auto* p_hs = rc::evt_cast<rc::HealthStatusEvt>(&hs.super);
    EXPECT_EQ(p_hs, &hs);
    EXPECT_EQ(p_hs->primary, 0xF0U);
    EXPECT_EQ(p_hs->secondary, 0x0FU);

    rc::PyroFiredEvt pf{};
    pf.channel = 1U;
    pf.source = 0U;
    const auto* p_pf = rc::evt_cast<rc::PyroFiredEvt>(&pf.super);
    EXPECT_EQ(p_pf, &pf);
    EXPECT_EQ(p_pf->channel, 1U);
    EXPECT_EQ(p_pf->source, 0U);

    StationLinkEvtMirror sl{};
    sl.mode = 2U;
    sl.rssi = -58;
    sl.apply = 1U;
    const auto* p_sl = rc::evt_cast<StationLinkEvtMirror>(&sl.super);
    EXPECT_EQ(p_sl, &sl);
    EXPECT_EQ(p_sl->mode, 2U);
    EXPECT_EQ(p_sl->rssi, -58);
    EXPECT_EQ(p_sl->apply, 1U);

    CalIntentEvtMirror ci{};
    ci.intent = 6U;
    const auto* p_ci = rc::evt_cast<CalIntentEvtMirror>(&ci.super);
    EXPECT_EQ(p_ci, &ci);
    EXPECT_EQ(p_ci->intent, 6U);
}

TEST(TemplateSafety, DebugMacrosEmitWithDebugEnabled) {
    host_stub::reset();
    host_stub::g_nowUs = 123456ULL;

    rc::rc_log_test::host_capture_reset();
    DBG_PRINT("val=%d", 42);
    EXPECT_EQ(captured(), "[123456] val=42\n");

    rc::rc_log_test::host_capture_reset();
    DBG_PRINT("plain");
    EXPECT_EQ(captured(), "[123456] plain\n");

    rc::rc_log_test::host_capture_reset();
    DBG_ERROR("code=%u", 7U);
    EXPECT_EQ(captured(), "[123456] ERROR: code=7\n");

    rc::rc_log_test::host_capture_reset();
    DBG_STATE("IDLE", "ARMED");
    EXPECT_EQ(captured(), "[123456] State: IDLE -> ARMED\n");
}
