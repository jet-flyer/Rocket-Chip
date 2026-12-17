// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Unified PA1010D GPS state machine tests (init, polling, and $PMTK010 self-heal).
// Links the real src/drivers/gps_pa1010d.cpp against an i2c_master link seam.

#include <gtest/gtest.h>
#include <stdint.h>
#include <string.h>

#include <deque>
#include <string>
#include <vector>

#include "drivers/gps_pa1010d.h"
#include "drivers/i2c_master.h"
#include "host_stub_counters.h"

namespace {

struct AsyncOutcome {
    int poll_rc;   // 1 = done, -1 = error
    int result;    // byte count or Pico error
    std::vector<uint8_t> rx_bytes;
};

struct FakeI2cBus {
    bool lines_idle = true;
    int reset_calls = 0;
    int read_async_starts = 0;
    int write_async_starts = 0;
    int blocking_reads = 0;
    bool fail_next_read_start = false;
    bool busy_once = false;
    bool in_flight = false;
    bool in_flight_write = false;
    uint32_t last_abort = 0U;
    uint8_t* active_rx = nullptr;
    size_t active_len = 0;
    std::vector<std::string> written_payloads;
    std::deque<AsyncOutcome> read_outcomes;
    std::deque<AsyncOutcome> write_outcomes;

    void reset() {
        lines_idle = true;
        reset_calls = 0;
        read_async_starts = 0;
        write_async_starts = 0;
        blocking_reads = 0;
        fail_next_read_start = false;
        busy_once = false;
        in_flight = false;
        in_flight_write = false;
        last_abort = 0U;
        active_rx = nullptr;
        active_len = 0;
        written_payloads.clear();
        read_outcomes.clear();
        write_outcomes.clear();
    }
};

FakeI2cBus g_bus;

void advance_us(uint64_t dt_us) {
    host_stub::g_nowUs += dt_us;
}

std::vector<uint8_t> make_nmea_packet(const char* text) {
    std::vector<uint8_t> pkt(255U, 0x0AU);
    const size_t n = strlen(text);
    const size_t copy_n = (n < pkt.size()) ? n : pkt.size();
    memcpy(pkt.data(), text, copy_n);
    return pkt;
}

void push_happy_init_outcomes() {
    g_bus.read_outcomes.push_back({1, 1, {0x0AU}});
    g_bus.write_outcomes.push_back({1, 51, {}});
    g_bus.write_outcomes.push_back({1, 18, {}});
    g_bus.write_outcomes.push_back({1, 51, {}});
    g_bus.read_outcomes.push_back({1, 255, {'$'}});
}

GpsPa1010dInitStatus run_until_terminal(int max_steps = 200) {
    for (int i = 0; i < max_steps; ++i) {
        const GpsPa1010dInitStatus st = gps_pa1010d_init_service();
        if (st == GpsPa1010dInitStatus::kDone || st == GpsPa1010dInitStatus::kFailed) {
            return st;
        }
        advance_us(10000ULL);
    }
    return GpsPa1010dInitStatus::kBusy;
}

bool pump_poll_cycle(int max_steps = 40) {
    for (int i = 0; i < max_steps; ++i) {
        if (gps_pa1010d_service()) {
            return true;
        }
        advance_us(1000ULL);
    }
    return false;
}

}  // namespace

// --- i2c_master link seam ---

bool i2c_master_lines_idle() {
    return g_bus.lines_idle;
}

uint32_t i2c_master_last_abort_source() {
    return g_bus.last_abort;
}

bool i2c_master_reset() {
    g_bus.reset_calls++;
    g_bus.lines_idle = true;
    return true;
}

int i2c_master_write(uint8_t /*addr*/, const uint8_t* /*data*/, size_t len, uint32_t /*timeout_us*/) {
    return static_cast<int>(len);
}

int i2c_master_read(uint8_t /*addr*/, uint8_t* data, size_t len, uint32_t /*timeout_us*/) {
    g_bus.blocking_reads++;
    if (!g_bus.read_outcomes.empty()) {
        AsyncOutcome out = g_bus.read_outcomes.front();
        g_bus.read_outcomes.pop_front();
        if (out.result > 0 && data != nullptr) {
            memset(data, 0x0A, len);
            const size_t n = (out.rx_bytes.size() < len) ? out.rx_bytes.size() : len;
            if (n > 0U) {
                memcpy(data, out.rx_bytes.data(), n);
            }
        }
        return out.result;
    }
    return static_cast<int>(len);
}

bool i2c_master_read_async_start(uint8_t addr, uint8_t* data, size_t len, uint32_t /*timeout_us*/) {
    EXPECT_EQ(addr, kGpsPa1010dAddr);
    g_bus.read_async_starts++;
    if (g_bus.fail_next_read_start) {
        g_bus.fail_next_read_start = false;
        return false;
    }
    g_bus.in_flight = true;
    g_bus.in_flight_write = false;
    g_bus.active_rx = data;
    g_bus.active_len = len;
    return true;
}

int i2c_master_read_async_poll(int* result) {
    if (!g_bus.in_flight || g_bus.in_flight_write) {
        return 0;
    }
    if (g_bus.busy_once) {
        g_bus.busy_once = false;
        return 0;
    }
    g_bus.in_flight = false;
    AsyncOutcome out{1, static_cast<int>(g_bus.active_len), {}};
    if (!g_bus.read_outcomes.empty()) {
        out = g_bus.read_outcomes.front();
        g_bus.read_outcomes.pop_front();
    }
    if (out.poll_rc > 0 && out.result > 0 && g_bus.active_rx != nullptr) {
        memset(g_bus.active_rx, 0xFF, g_bus.active_len);
        const size_t n = (out.rx_bytes.size() < g_bus.active_len)
            ? out.rx_bytes.size() : g_bus.active_len;
        if (n > 0) {
            memcpy(g_bus.active_rx, out.rx_bytes.data(), n);
        }
    }
    *result = out.result;
    return out.poll_rc;
}

bool i2c_master_write_async_start(uint8_t addr, const uint8_t* data, size_t len, uint32_t /*timeout_us*/) {
    EXPECT_EQ(addr, kGpsPa1010dAddr);
    g_bus.write_async_starts++;
    if (data != nullptr && len > 0U) {
        g_bus.written_payloads.emplace_back(reinterpret_cast<const char*>(data), len);
    }
    g_bus.in_flight = true;
    g_bus.in_flight_write = true;
    g_bus.active_rx = nullptr;
    g_bus.active_len = len;
    return true;
}

int i2c_master_write_async_poll(int* result) {
    if (!g_bus.in_flight || !g_bus.in_flight_write) {
        return 0;
    }
    g_bus.in_flight = false;
    AsyncOutcome out{1, static_cast<int>(g_bus.active_len), {}};
    if (!g_bus.write_outcomes.empty()) {
        out = g_bus.write_outcomes.front();
        g_bus.write_outcomes.pop_front();
    }
    *result = out.result;
    return out.poll_rc;
}

class GpsPa1010dInitServiceTest : public ::testing::Test {
protected:
    void SetUp() override {
        host_stub::reset();
        g_bus.reset();
    }
};

TEST_F(GpsPa1010dInitServiceTest, HappyPathCompletesNonBlocking) {
    push_happy_init_outcomes();

    gps_pa1010d_init_start();
    EXPECT_EQ(run_until_terminal(), GpsPa1010dInitStatus::kDone);
    EXPECT_TRUE(gps_pa1010d_ready());
    EXPECT_TRUE(gps_pa1010d_init_probe_acked());
    EXPECT_EQ(gps_pa1010d_reboot_count(), 0U);
    EXPECT_EQ(host_stub::g_sleepCalls, 0U);
    EXPECT_EQ(host_stub::g_busyWaitCalls, 0U);

    char dbg[128] = {};
    gps_pa1010d_get_debug_status(dbg, sizeof(dbg));
    EXPECT_NE(strstr(dbg, "PMTK writes: [51,18,51]"), nullptr);
    EXPECT_NE(strstr(dbg, "window_hit:1"), nullptr);
    EXPECT_NE(strstr(dbg, "init:1"), nullptr);
    EXPECT_NE(strstr(dbg, "rst:0"), nullptr);
}

TEST_F(GpsPa1010dInitServiceTest, ProbeNackWithIdleLinesDoesNotResetOrBitbang) {
    g_bus.read_outcomes.push_back({-1, -1, {}});

    gps_pa1010d_init_start();
    EXPECT_EQ(gps_pa1010d_init_service(), GpsPa1010dInitStatus::kFailed);
    EXPECT_FALSE(gps_pa1010d_ready());
    EXPECT_FALSE(gps_pa1010d_init_probe_acked());
    EXPECT_EQ(g_bus.reset_calls, 0);
    EXPECT_EQ(host_stub::g_gpioCalls, 0U);
    EXPECT_EQ(host_stub::g_sleepCalls, 0U);
    EXPECT_EQ(host_stub::g_busyWaitCalls, 0U);
}

TEST_F(GpsPa1010dInitServiceTest, ProbeStartFailureDoesNotResetIdleBus) {
    g_bus.fail_next_read_start = true;

    gps_pa1010d_init_start();
    EXPECT_EQ(gps_pa1010d_init_service(), GpsPa1010dInitStatus::kFailed);
    EXPECT_FALSE(gps_pa1010d_ready());
    EXPECT_EQ(g_bus.reset_calls, 0);
}

TEST_F(GpsPa1010dInitServiceTest, FirstPmtkPassFailRetriesAndSucceeds) {
    g_bus.read_outcomes.push_back({1, 1, {0x0AU}});
    // Pass 1: second write fails
    g_bus.write_outcomes.push_back({1, 51, {}});
    g_bus.write_outcomes.push_back({-1, -1, {}});
    g_bus.write_outcomes.push_back({1, 51, {}});
    // Retry wake read + pass 2 writes + NMEA hunt
    g_bus.read_outcomes.push_back({1, 1, {0x0AU}});
    g_bus.write_outcomes.push_back({1, 51, {}});
    g_bus.write_outcomes.push_back({1, 18, {}});
    g_bus.write_outcomes.push_back({1, 51, {}});
    g_bus.read_outcomes.push_back({1, 255, {'$'}});

    gps_pa1010d_init_start();
    EXPECT_EQ(run_until_terminal(), GpsPa1010dInitStatus::kDone);
    EXPECT_TRUE(gps_pa1010d_ready());
    EXPECT_EQ(g_bus.write_async_starts, 6);
    EXPECT_EQ(host_stub::g_sleepCalls, 0U);
    EXPECT_EQ(host_stub::g_busyWaitCalls, 0U);
}

TEST_F(GpsPa1010dInitServiceTest, BothPmtkPassesFailReportsFailed) {
    g_bus.read_outcomes.push_back({1, 1, {0x0AU}});
    g_bus.write_outcomes.push_back({-1, -1, {}});
    g_bus.write_outcomes.push_back({-1, -1, {}});
    g_bus.write_outcomes.push_back({-1, -1, {}});
    g_bus.read_outcomes.push_back({1, 1, {0x0AU}});
    g_bus.write_outcomes.push_back({-1, -1, {}});
    g_bus.write_outcomes.push_back({-1, -1, {}});
    g_bus.write_outcomes.push_back({-1, -1, {}});

    gps_pa1010d_init_start();
    EXPECT_EQ(run_until_terminal(), GpsPa1010dInitStatus::kFailed);
    EXPECT_FALSE(gps_pa1010d_ready());
    EXPECT_TRUE(gps_pa1010d_init_probe_acked());
    EXPECT_EQ(host_stub::g_sleepCalls, 0U);
}

TEST_F(GpsPa1010dInitServiceTest, NmeaHuntBoundedAtFourPacketsWithoutDollar) {
    g_bus.read_outcomes.push_back({1, 1, {0x0AU}});
    g_bus.write_outcomes.push_back({1, 51, {}});
    g_bus.write_outcomes.push_back({1, 18, {}});
    g_bus.write_outcomes.push_back({1, 51, {}});
    for (int i = 0; i < 4; ++i) {
        g_bus.read_outcomes.push_back({1, 255, {0x0AU}});
    }

    gps_pa1010d_init_start();
    EXPECT_EQ(run_until_terminal(), GpsPa1010dInitStatus::kDone);
    EXPECT_TRUE(gps_pa1010d_ready());
    EXPECT_EQ(g_bus.read_async_starts, 5);  // 1 probe + 4 hunt reads

    char dbg[128] = {};
    gps_pa1010d_get_debug_status(dbg, sizeof(dbg));
    EXPECT_NE(strstr(dbg, "window_hit:0"), nullptr);
    EXPECT_NE(strstr(dbg, "init:1"), nullptr);
}

TEST_F(GpsPa1010dInitServiceTest, LinesNotIdleResetsBusBeforeProbe) {
    g_bus.lines_idle = false;
    push_happy_init_outcomes();

    gps_pa1010d_init_start();
    EXPECT_EQ(g_bus.reset_calls, 1);
    EXPECT_EQ(run_until_terminal(), GpsPa1010dInitStatus::kDone);
    EXPECT_EQ(host_stub::g_sleepCalls, 0U);
}

TEST_F(GpsPa1010dInitServiceTest, MidSessionPmtk010AcrossBoundaryWaits100msAndReappliesPmtk) {
    push_happy_init_outcomes();
    gps_pa1010d_init_start();
    ASSERT_EQ(run_until_terminal(), GpsPa1010dInitStatus::kDone);
    const int writes_after_init = g_bus.write_async_starts;
    ASSERT_EQ(writes_after_init, 3);

    // Poll 1: ends with split "$PMTK" at tail of filtered stream.
    advance_us(600000ULL);
    g_bus.read_outcomes.push_back({1, 255, make_nmea_packet("$PMTK011,MTKGPS*08\r\n$PMTK")});
    ASSERT_TRUE(pump_poll_cycle());
    EXPECT_TRUE(gps_pa1010d_consume_read_ok());
    EXPECT_EQ(gps_pa1010d_reboot_count(), 0U);

    // Poll 2: begins with "010,001*2E\r\n", completing "$PMTK010" across reads.
    advance_us(600000ULL);
    g_bus.read_outcomes.push_back({1, 255, make_nmea_packet("010,001*2E\r\n")});
    // Queue outcomes for the automatic re-init (1B wake + 3 PMTK writes + 1 hunt).
    g_bus.read_outcomes.push_back({1, 1, {0x0AU}});
    g_bus.write_outcomes.push_back({1, 51, {}});
    g_bus.write_outcomes.push_back({1, 18, {}});
    g_bus.write_outcomes.push_back({1, 51, {}});
    g_bus.read_outcomes.push_back({1, 255, make_nmea_packet("$GNGGA,161050.000,,,,,0,00,,,M,,M,,*5B\r\n")});

    ASSERT_TRUE(pump_poll_cycle());
    EXPECT_EQ(gps_pa1010d_reboot_count(), 1U);

    // During the 100 ms quiet settle gap, service() must send NO I2C traffic.
    const int reads_before_settle = g_bus.read_async_starts;
    for (int i = 0; i < 9; ++i) {
        advance_us(10000ULL);  // 90 ms elapsed (< 100 ms)
        EXPECT_FALSE(gps_pa1010d_service());
    }
    EXPECT_EQ(g_bus.read_async_starts, reads_before_settle);
    EXPECT_EQ(g_bus.write_async_starts, writes_after_init);

    // Advance past 100 ms + PMTK gaps until re-init completes back to kRunning.
    for (int i = 0; i < 40; ++i) {
        advance_us(15000ULL);
        (void)gps_pa1010d_service();
    }
    EXPECT_EQ(g_bus.write_async_starts, writes_after_init + 3);
    EXPECT_TRUE(gps_pa1010d_ready());

    char dbg[128] = {};
    gps_pa1010d_get_debug_status(dbg, sizeof(dbg));
    EXPECT_NE(strstr(dbg, "rst:1"), nullptr);

    // Rate-limit check: a second $PMTK010 within 5 s increments rst:2,
    // but does NOT launch another PMTK write burst.
    advance_us(600000ULL);  // < 5 s since first re-init
    g_bus.read_outcomes.push_back({1, 255, make_nmea_packet("$PMTK010,001*2E\r\n")});
    ASSERT_TRUE(pump_poll_cycle());
    EXPECT_EQ(gps_pa1010d_reboot_count(), 2U);
    for (int i = 0; i < 30; ++i) {
        advance_us(15000ULL);
        (void)gps_pa1010d_service();
    }
    EXPECT_EQ(g_bus.write_async_starts, writes_after_init + 3);
}

TEST_F(GpsPa1010dInitServiceTest, Pmtk010Subtype002DoesNotTriggerReinitOrIncrementRst) {
    push_happy_init_outcomes();
    gps_pa1010d_init_start();
    ASSERT_EQ(run_until_terminal(), GpsPa1010dInitStatus::kDone);
    const int writes_after_init = g_bus.write_async_starts;

    advance_us(600000ULL);
    g_bus.read_outcomes.push_back({1, 255, make_nmea_packet("$PMTK010,002*2D\r\n")});
    ASSERT_TRUE(pump_poll_cycle());
    EXPECT_EQ(gps_pa1010d_reboot_count(), 0U);

    for (int i = 0; i < 25; ++i) {
        advance_us(15000ULL);
        (void)gps_pa1010d_service();
    }
    EXPECT_EQ(g_bus.write_async_starts, writes_after_init);

    char trace[96] = {};
    gps_pa1010d_get_event_trace(trace, sizeof(trace));
    EXPECT_NE(strstr(trace, "010=@"), nullptr);
    EXPECT_NE(strstr(trace, "(002)"), nullptr);
    EXPECT_NE(strstr(trace, "o010=1"), nullptr);
}

TEST_F(GpsPa1010dInitServiceTest, FirstErrorRecordsTimestampStateAndAbortSnapshot) {
    push_happy_init_outcomes();
    gps_pa1010d_init_start();
    ASSERT_EQ(run_until_terminal(), GpsPa1010dInitStatus::kDone);

    advance_us(600000ULL);
    g_bus.last_abort = 0x07800001U;
    g_bus.read_outcomes.push_back({-1, -1, {}});
    ASSERT_TRUE(pump_poll_cycle());
    EXPECT_FALSE(gps_pa1010d_consume_read_ok());

    char trace1[96] = {};
    gps_pa1010d_get_event_trace(trace1, sizeof(trace1));
    EXPECT_NE(strstr(trace1, "err0=@"), nullptr);
    EXPECT_NE(strstr(trace1, "st=10"), nullptr);
    EXPECT_NE(strstr(trace1, "ab=0x07800001"), nullptr);

    advance_us(600000ULL);
    g_bus.last_abort = 0x00010000U;
    g_bus.read_outcomes.push_back({-1, -1, {}});
    ASSERT_TRUE(pump_poll_cycle());

    char trace2[96] = {};
    gps_pa1010d_get_event_trace(trace2, sizeof(trace2));
    EXPECT_STREQ(trace1, trace2);
}
