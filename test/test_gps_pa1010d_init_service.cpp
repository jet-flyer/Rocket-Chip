// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Non-blocking PA1010D GPS init state machine tests.
// Links the real src/drivers/gps_pa1010d.cpp against an i2c_master link seam.

#include <gtest/gtest.h>
#include <stdint.h>
#include <string.h>

#include <deque>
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
    int recover_calls = 0;
    int read_async_starts = 0;
    int write_async_starts = 0;
    bool fail_next_read_start = false;
    bool busy_once = false;
    bool in_flight = false;
    bool in_flight_write = false;
    uint8_t* active_rx = nullptr;
    size_t active_len = 0;
    std::deque<AsyncOutcome> read_outcomes;
    std::deque<AsyncOutcome> write_outcomes;

    void reset() {
        lines_idle = true;
        reset_calls = 0;
        recover_calls = 0;
        read_async_starts = 0;
        write_async_starts = 0;
        fail_next_read_start = false;
        busy_once = false;
        in_flight = false;
        in_flight_write = false;
        active_rx = nullptr;
        active_len = 0;
        read_outcomes.clear();
        write_outcomes.clear();
    }
};

FakeI2cBus g_bus;

void advance_us(uint64_t dt_us) {
    host_stub::g_nowUs += dt_us;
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

}  // namespace

// --- i2c_master link seam ---

bool i2c_master_lines_idle() {
    return g_bus.lines_idle;
}

bool i2c_master_reset() {
    g_bus.reset_calls++;
    g_bus.lines_idle = true;
    return true;
}

bool i2c_master_recover_bus() {
    g_bus.recover_calls++;
    g_bus.lines_idle = true;
    return true;
}

int i2c_master_write(uint8_t /*addr*/, const uint8_t* /*data*/, size_t len, uint32_t /*timeout_us*/) {
    return static_cast<int>(len);
}

int i2c_master_read(uint8_t /*addr*/, uint8_t* /*data*/, size_t len, uint32_t /*timeout_us*/) {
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

bool i2c_master_write_async_start(uint8_t addr, const uint8_t* /*data*/, size_t len, uint32_t /*timeout_us*/) {
    EXPECT_EQ(addr, kGpsPa1010dAddr);
    g_bus.write_async_starts++;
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
    g_bus.read_outcomes.push_back({1, 1, {0x0AU}});
    g_bus.write_outcomes.push_back({1, 51, {}});
    g_bus.write_outcomes.push_back({1, 18, {}});
    g_bus.write_outcomes.push_back({1, 51, {}});
    g_bus.read_outcomes.push_back({1, 255, {'$'}});

    gps_pa1010d_init_start();
    EXPECT_EQ(run_until_terminal(), GpsPa1010dInitStatus::kDone);
    EXPECT_TRUE(gps_pa1010d_ready());
    EXPECT_TRUE(gps_pa1010d_init_probe_acked());
    EXPECT_EQ(host_stub::g_sleepCalls, 0U);
    EXPECT_EQ(host_stub::g_busyWaitCalls, 0U);

    char dbg[128] = {};
    gps_pa1010d_get_debug_status(dbg, sizeof(dbg));
    EXPECT_NE(strstr(dbg, "PMTK writes: [51,18,51]"), nullptr);
    EXPECT_NE(strstr(dbg, "window_hit:1"), nullptr);
    EXPECT_NE(strstr(dbg, "init:1"), nullptr);
}

TEST_F(GpsPa1010dInitServiceTest, ProbeNackRecoversBusAndFails) {
    g_bus.read_outcomes.push_back({-1, -1, {}});

    gps_pa1010d_init_start();
    EXPECT_EQ(gps_pa1010d_init_service(), GpsPa1010dInitStatus::kFailed);
    EXPECT_FALSE(gps_pa1010d_ready());
    EXPECT_FALSE(gps_pa1010d_init_probe_acked());
    EXPECT_EQ(g_bus.recover_calls, 1);
    EXPECT_EQ(host_stub::g_sleepCalls, 0U);
    EXPECT_EQ(host_stub::g_busyWaitCalls, 0U);
}

TEST_F(GpsPa1010dInitServiceTest, ProbeTimeoutRecoversBusAndFails) {
    g_bus.read_outcomes.push_back({-1, -2, {}});

    gps_pa1010d_init_start();
    EXPECT_EQ(gps_pa1010d_init_service(), GpsPa1010dInitStatus::kFailed);
    EXPECT_FALSE(gps_pa1010d_ready());
    EXPECT_EQ(g_bus.recover_calls, 1);
    EXPECT_EQ(host_stub::g_sleepCalls, 0U);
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
    EXPECT_EQ(host_stub::g_sleepCalls, 0U);
    EXPECT_EQ(host_stub::g_busyWaitCalls, 0U);

    char dbg[128] = {};
    gps_pa1010d_get_debug_status(dbg, sizeof(dbg));
    EXPECT_NE(strstr(dbg, "window_hit:0"), nullptr);
    EXPECT_NE(strstr(dbg, "init:1"), nullptr);
}

TEST_F(GpsPa1010dInitServiceTest, LinesNotIdleResetsBusBeforeProbe) {
    g_bus.lines_idle = false;
    g_bus.read_outcomes.push_back({1, 1, {0x0AU}});
    g_bus.write_outcomes.push_back({1, 51, {}});
    g_bus.write_outcomes.push_back({1, 18, {}});
    g_bus.write_outcomes.push_back({1, 51, {}});
    g_bus.read_outcomes.push_back({1, 255, {'$'}});

    gps_pa1010d_init_start();
    EXPECT_EQ(g_bus.reset_calls, 1);
    EXPECT_EQ(run_until_terminal(), GpsPa1010dInitStatus::kDone);
    EXPECT_EQ(host_stub::g_sleepCalls, 0U);
}
