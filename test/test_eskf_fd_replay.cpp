// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// ESKF-into-FlightDirector Host Flight Replay (SITL/HITL Step 1)
//
// Wires real rc::ESKF -> rc::FusedState (mirroring
// AO_Logger_populate_fused_state) -> real rc::FlightDirector across 6 host
// flight scenarios and checks every phase transition plus fd_effect_host_*
// action calls.
//
// Scenarios:
//   1. OpenRocketNominalEskfToFd
//   2. HighAltitudeDualDeployNominal
//   3. BallisticCrashImpact
//   4. MidFlightBrownoutReentry
//   5. BaroFreezeDuringAscent
//   6. PadAbortBeforeLiftoff
//============================================================================

#include <gtest/gtest.h>

#include <algorithm>
#include <cctype>
#include <clocale>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include "flight_director/flight_director.h"
#include "flight_director/mission_profile_data.h"
#include "fusion/eskf.h"
#include "fusion/eskf_state.h"
#include "math/vec3.h"
#include "rocketchip/fused_state.h"
#include "safety/health_monitor.h"

namespace rc {
extern void flight_director_test_set_time(FlightDirector* me, uint32_t ms);
extern void flight_director_test_reset_launch_abort();
}

namespace {

constexpr uint32_t kTickMs = 10U;
constexpr float kDtSec = 0.01F;
constexpr float kG = rc::ESKF::kGravity;

struct OrSample {
    float time_s = 0.0F;
    float altitude_m = 0.0F;       // Up positive AGL
    float vert_vel_mps = 0.0F;     // Up positive
    float vert_accel_mps2 = 0.0F;  // Up positive
    float pressure_pa = 101325.0F;
};

struct ColMap {
    int time = -1;
    int altitude = -1;
    int vert_vel = -1;
    int vert_accel = -1;
    int pressure = -1;
};

static std::string to_lower(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        out.push_back(static_cast<char>(
            std::tolower(static_cast<unsigned char>(c))));
    }
    return out;
}

static std::vector<std::string> split_csv_line(const std::string& line) {
    std::vector<std::string> out;
    std::string cur;
    for (char c : line) {
        if (c == ',') {
            out.push_back(cur);
            cur.clear();
        } else {
            cur.push_back(c);
        }
    }
    out.push_back(cur);
    return out;
}

static bool find_or_header(std::ifstream& f, ColMap& cm) {
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        size_t comma = line.find(',');
        if (comma == std::string::npos) continue;
        std::string first = line.substr(0, comma);
        size_t start = 0;
        while (start < first.size() &&
               (first[start] == '#' || first[start] == ' ')) {
            ++start;
        }
        if (to_lower(first.substr(start)).find("time") == std::string::npos) {
            continue;
        }
        std::string normalized = first.substr(start) + line.substr(comma);
        auto cols = split_csv_line(normalized);
        for (int i = 0; i < static_cast<int>(cols.size()); ++i) {
            std::string lc = to_lower(cols[i]);
            size_t s0 = 0;
            while (s0 < lc.size() && (lc[s0] == '#' || lc[s0] == ' ')) ++s0;
            lc = lc.substr(s0);
            if (lc.find("time") == 0 && cm.time < 0) cm.time = i;
            else if (lc.find("altitude") == 0 && cm.altitude < 0) cm.altitude = i;
            else if (lc.find("vertical velocity") == 0 && cm.vert_vel < 0) cm.vert_vel = i;
            else if (lc.find("vertical acceleration") == 0 && cm.vert_accel < 0) cm.vert_accel = i;
            else if (lc.find("air pressure") == 0 && cm.pressure < 0) cm.pressure = i;
        }
        return cm.time >= 0 && cm.altitude >= 0 && cm.vert_vel >= 0 &&
               cm.vert_accel >= 0 && cm.pressure >= 0;
    }
    return false;
}

static float parse_or_float(const std::string& s) {
    if (s.empty()) return std::numeric_limits<float>::quiet_NaN();
    return std::strtof(s.c_str(), nullptr);
}

static bool load_or_trajectory(const std::string& path,
                               std::vector<OrSample>& out) {
    std::ifstream f(path);
    if (!f.is_open()) return false;
    ColMap cm;
    if (!find_or_header(f, cm)) return false;

    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        auto cols = split_csv_line(line);
        if (static_cast<int>(cols.size()) <= cm.pressure) continue;
        OrSample s{};
        s.time_s = parse_or_float(cols[cm.time]);
        s.altitude_m = parse_or_float(cols[cm.altitude]);
        s.vert_vel_mps = parse_or_float(cols[cm.vert_vel]);
        s.vert_accel_mps2 = parse_or_float(cols[cm.vert_accel]);
        s.pressure_pa = parse_or_float(cols[cm.pressure]) * 100.0F;
        if (!std::isfinite(s.time_s)) continue;
        out.push_back(s);
    }
    return !out.empty();
}

static OrSample interpolate_or(const std::vector<OrSample>& traj,
                               float t_or_s, size_t& cursor) {
    while (cursor + 1 < traj.size() && traj[cursor + 1].time_s <= t_or_s) {
        ++cursor;
    }
    if (cursor + 1 >= traj.size()) {
        OrSample ground = traj.back();
        ground.altitude_m = 0.0F;
        ground.vert_vel_mps = 0.0F;
        ground.vert_accel_mps2 = 0.0F;
        ground.pressure_pa = 101325.0F;
        return ground;
    }
    const OrSample& a = traj[cursor];
    const OrSample& b = traj[cursor + 1];
    const float span = b.time_s - a.time_s;
    const float u = (span > 0.0F)
        ? std::clamp((t_or_s - a.time_s) / span, 0.0F, 1.0F)
        : 0.0F;
    OrSample s{};
    s.time_s = t_or_s;
    s.altitude_m = a.altitude_m + u * (b.altitude_m - a.altitude_m);
    s.vert_vel_mps = a.vert_vel_mps + u * (b.vert_vel_mps - a.vert_vel_mps);
    s.vert_accel_mps2 =
        a.vert_accel_mps2 + u * (b.vert_accel_mps2 - a.vert_accel_mps2);
    s.pressure_pa = a.pressure_pa + u * (b.pressure_pa - a.pressure_pa);
    return s;
}

static float pressure_from_alt_m(float alt_m) {
    const float ratio = std::max(0.1F, 1.0F - 2.25577e-5F * alt_m);
    return 101325.0F * std::pow(ratio, 5.25588F);
}

static uint8_t health_bits(bool eskf_ok, bool baro_ok) {
    const uint8_t imu = rc::kHealthOk;
    const uint8_t baro = static_cast<uint8_t>((baro_ok ? rc::kHealthOk : rc::kHealthFault) << 2U);
    const uint8_t eskf = static_cast<uint8_t>((eskf_ok ? rc::kHealthOk : rc::kHealthFault) << 4U);
    const uint8_t gps = static_cast<uint8_t>(rc::kHealthOk << 6U);
    return static_cast<uint8_t>(imu | baro | eskf | gps);
}

struct ReplayHarness {
    rc::ESKF eskf{};
    rc::FlightDirector fd{};
    std::vector<rc::FlightPhase> phases{};
    std::vector<uint32_t> phase_times_ms{};
    rc::FlightPhase last_phase = rc::FlightPhase::kIdle;
    float prev_baro_alt_m = 0.0F;
    uint32_t prev_baro_ms = 0U;
    float baro_rate_mps = 0.0F;
    bool initialized = false;

    void init(const rc::MissionProfile* profile = &rc::kDefaultRocketProfile,
              bool pyro_hardware = true) {
        setlocale(LC_NUMERIC, "C");
        rc::fd_effect_host_reset();
        rc::flight_director_test_reset_launch_abort();
        phases.clear();
        phase_times_ms.clear();
        prev_baro_alt_m = 0.0F;
        prev_baro_ms = 0U;
        baro_rate_mps = 0.0F;

        eskf = rc::ESKF{};
        const rc::Vec3 accel_stat(0.0F, 0.0F, -kG);
        const rc::Vec3 gyro_zero(0.0F, 0.0F, 0.0F);
        initialized = eskf.init(accel_stat, gyro_zero);
        eskf.set_phase_qr(&profile->phase_qr);

        rc::flight_director_ctor(&fd, profile, pyro_hardware);
        rc::flight_director_init(&fd);
        last_phase = rc::flight_director_phase(&fd);
        phases.push_back(last_phase);
        phase_times_ms.push_back(0U);
    }

    rc::FusedState populate_fused(float baro_alt_agl, float baro_pressure_pa,
                                  uint32_t now_ms, bool baro_ok = true) {
        // 2-point baro rate mirror of AO_Logger_populate_fused_state.
        if (prev_baro_ms == 0U && now_ms > 0U) {
            prev_baro_alt_m = baro_alt_agl;
            prev_baro_ms = now_ms;
            baro_rate_mps = 0.0F;
        } else if (now_ms >= prev_baro_ms + 50U) {
            const float dt_s = static_cast<float>(now_ms - prev_baro_ms) * 0.001F;
            baro_rate_mps = (baro_alt_agl - prev_baro_alt_m) / dt_s;
            prev_baro_alt_m = baro_alt_agl;
            prev_baro_ms = now_ms;
        }

        rc::FusedState f{};
        f.q_w = eskf.q.w;
        f.q_x = eskf.q.x;
        f.q_y = eskf.q.y;
        f.q_z = eskf.q.z;
        f.pos_n = eskf.p.x;
        f.pos_e = eskf.p.y;
        f.pos_d = eskf.p.z;
        f.vel_n = eskf.v.x;
        f.vel_e = eskf.v.y;
        f.vel_d = eskf.v.z;
        f.accel_bias_x = eskf.accel_bias.x;
        f.accel_bias_y = eskf.accel_bias.y;
        f.accel_bias_z = eskf.accel_bias.z;
        f.gyro_bias_x = eskf.gyro_bias.x;
        f.gyro_bias_y = eskf.gyro_bias.y;
        f.gyro_bias_z = eskf.gyro_bias.z;
        f.baro_alt_agl = baro_alt_agl;
        f.vert_vel_eskf = eskf.v.z;
        f.baro_pressure_pa = baro_pressure_pa;
        f.baro_alt_rate_mps = baro_rate_mps;
        f.health_primary = health_bits(eskf.healthy(), baro_ok);
        f.zupt_active = eskf.last_zupt_active_;
        f.confident = eskf.healthy();
        f.met_ms = now_ms;
        return f;
    }

    void step(uint32_t now_ms, float up_accel_mps2, float baro_alt_m,
              float baro_pressure_pa, bool do_baro = true,
              bool do_zupt = false, bool baro_ok = true) {
        const rc::Vec3 accel_meas(0.0F, 0.0F, -(up_accel_mps2 + kG));
        const rc::Vec3 gyro_zero(0.0F, 0.0F, 0.0F);
        eskf.predict(accel_meas, gyro_zero, kDtSec);
        if (do_zupt) {
            (void)eskf.update_zupt(accel_meas, gyro_zero, true);
        }
        if (do_baro && (now_ms % 20U == 0U)) {
            (void)eskf.update_baro(baro_alt_m);
        }

        rc::flight_director_dispatch_tick(&fd, now_ms);
        const rc::FusedState fused =
            populate_fused(baro_alt_m, baro_pressure_pa, now_ms, baro_ok);
        const float accel_mag = accel_meas.norm();
        rc::flight_director_evaluate_guards(&fd, fused, accel_meas.z, accel_mag);

        const rc::FlightPhase cur = rc::flight_director_phase(&fd);
        if (cur != last_phase) {
            eskf.notify_phase_change(static_cast<uint8_t>(cur));
            phases.push_back(cur);
            phase_times_ms.push_back(now_ms);
            last_phase = cur;
        }
    }

    bool saw_phase(rc::FlightPhase p) const {
        return std::find(phases.begin(), phases.end(), p) != phases.end();
    }

    int phase_index(rc::FlightPhase p) const {
        auto it = std::find(phases.begin(), phases.end(), p);
        if (it == phases.end()) return -1;
        return static_cast<int>(it - phases.begin());
    }

    bool eskf_finite() const {
        return std::isfinite(eskf.p.x) && std::isfinite(eskf.p.y) &&
               std::isfinite(eskf.p.z) && std::isfinite(eskf.v.x) &&
               std::isfinite(eskf.v.y) && std::isfinite(eskf.v.z) &&
               std::isfinite(eskf.q.w) && std::isfinite(eskf.q.x) &&
               std::isfinite(eskf.q.y) && std::isfinite(eskf.q.z);
    }
};

static uint32_t arm_at(ReplayHarness& h, uint32_t start_ms, uint32_t pad_ms) {
    uint32_t t = start_ms;
    for (uint32_t end = start_ms + pad_ms; t < end; t += kTickMs) {
        h.step(t, 0.0F, 0.0F, 101325.0F, true, true);
    }
    rc::flight_director_dispatch_signal(&h.fd, rc::SIG_ARM);
    const rc::FlightPhase cur = rc::flight_director_phase(&h.fd);
    if (cur != h.last_phase) {
        h.eskf.notify_phase_change(static_cast<uint8_t>(cur));
        h.phases.push_back(cur);
        h.phase_times_ms.push_back(t);
        h.last_phase = cur;
    }
    return t;
}

TEST(EskfFdReplayTest, OpenRocketNominalEskfToFd) {
    std::vector<OrSample> traj;
    const std::string csv =
        "tests/replay_profiles/openrocket_export/big_daddy_f15_6_nominal.csv";
    ASSERT_TRUE(load_or_trajectory(csv, traj)) << "Missing OR CSV: " << csv;

    ReplayHarness h;
    h.init();
    ASSERT_TRUE(h.initialized);

    uint32_t t_ms = arm_at(h, 0U, 200U);
    ASSERT_EQ(rc::flight_director_phase(&h.fd), rc::FlightPhase::kArmed);

    const uint32_t launch_offset_ms = t_ms;
    const float t_end_s = traj.back().time_s + 20.0F;
    const uint32_t total_steps =
        static_cast<uint32_t>(t_end_s * 1000.0F) / kTickMs;
    size_t cursor = 0;

    for (uint32_t i = 0; i <= total_steps; ++i) {
        const float t_or_s = static_cast<float>(i * kTickMs) * 0.001F;
        const OrSample s = interpolate_or(traj, t_or_s, cursor);
        const bool on_ground = (t_or_s >= traj.back().time_s);
        h.step(launch_offset_ms + i * kTickMs, s.vert_accel_mps2,
               s.altitude_m, s.pressure_pa, true, on_ground);
        ASSERT_TRUE(h.eskf_finite()) << "ESKF diverged at t_or=" << t_or_s;
    }

    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kBoost));
    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kCoast));
    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kDrogueDescent));
    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kLanded));
    EXPECT_LT(h.phase_index(rc::FlightPhase::kArmed),
              h.phase_index(rc::FlightPhase::kBoost));
    EXPECT_LT(h.phase_index(rc::FlightPhase::kBoost),
              h.phase_index(rc::FlightPhase::kCoast));
    EXPECT_LT(h.phase_index(rc::FlightPhase::kCoast),
              h.phase_index(rc::FlightPhase::kDrogueDescent));
    EXPECT_LT(h.phase_index(rc::FlightPhase::kDrogueDescent),
              h.phase_index(rc::FlightPhase::kLanded));
    EXPECT_GE(rc::fd_effect_host_pyro_calls(), 1);
    EXPECT_GE(rc::fd_effect_host_led_calls(), 4);
}

TEST(EskfFdReplayTest, HighAltitudeDualDeployNominal) {
    ReplayHarness h;
    h.init();
    ASSERT_TRUE(h.initialized);

    // 1D ballistic + dual-deploy synthetic kinematics (~600 m apogee).
    uint32_t t_ms = arm_at(h, 0U, 200U);
    float alt_m = 0.0F;
    float vel_up = 0.0F;
    bool drogue_out = false;
    bool main_out = false;

    for (uint32_t i = 0; i < 6500U; ++i) {  // 65 s at 100 Hz
        const float t_s = static_cast<float>(i) * kDtSec;
        float accel_up = 0.0F;
        if (t_s < 2.2F) {
            accel_up = 45.0F;  // Boost (~100 m/s burnout)
        } else if (alt_m > 0.0F || vel_up > 0.0F) {
            const rc::FlightPhase p = rc::flight_director_phase(&h.fd);
            if (p == rc::FlightPhase::kDrogueDescent) drogue_out = true;
            if (p == rc::FlightPhase::kMainDescent) main_out = true;
            if (!drogue_out) {
                accel_up = -kG - 0.002F * vel_up * std::fabs(vel_up);
            } else if (!main_out) {
                const float target_v = -22.0F;
                accel_up = std::clamp((target_v - vel_up) * 2.0F, -25.0F, 25.0F);
            } else {
                const float target_v = -6.0F;
                accel_up = std::clamp((target_v - vel_up) * 3.0F, -25.0F, 25.0F);
            }
        }
        vel_up += accel_up * kDtSec;
        alt_m += vel_up * kDtSec;
        if (alt_m <= 0.0F && t_s > 3.0F) {
            alt_m = 0.0F;
            vel_up = 0.0F;
            accel_up = 0.0F;
        }
        const bool on_ground = (alt_m == 0.0F && t_s > 3.0F);
        h.step(t_ms + i * kTickMs, accel_up, alt_m, pressure_from_alt_m(alt_m),
               true, on_ground);
        ASSERT_TRUE(h.eskf_finite()) << "ESKF diverged at t=" << t_s;
    }

    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kBoost));
    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kCoast));
    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kDrogueDescent));
    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kMainDescent));
    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kLanded));
    EXPECT_LT(h.phase_index(rc::FlightPhase::kDrogueDescent),
              h.phase_index(rc::FlightPhase::kMainDescent));
    EXPECT_LT(h.phase_index(rc::FlightPhase::kMainDescent),
              h.phase_index(rc::FlightPhase::kLanded));
    EXPECT_EQ(rc::fd_effect_host_pyro_calls(), 2);
    EXPECT_EQ(rc::fd_effect_host_last_pyro(), rc::PyroChannel::kMain);
}

TEST(EskfFdReplayTest, BallisticCrashImpact) {
    ReplayHarness h;
    h.init();
    ASSERT_TRUE(h.initialized);

    uint32_t t_ms = arm_at(h, 0U, 200U);
    float alt_m = 0.0F;
    float vel_up = 0.0F;
    bool impacted = false;
    uint32_t impact_step = 0U;

    for (uint32_t i = 0; i < 4000U; ++i) {  // 40 s
        const float t_s = static_cast<float>(i) * kDtSec;
        float accel_up = 0.0F;
        if (t_s < 1.5F) {
            accel_up = 38.0F;
        } else if (!impacted) {
            accel_up = -kG;
            if (alt_m + vel_up * kDtSec <= 0.0F) {
                impacted = true;
                impact_step = i;
                alt_m = 0.0F;
                vel_up = 0.0F;
                accel_up = 120.0F;  // Brief impact deceleration spike
            }
        } else if (i == impact_step + 1U) {
            accel_up = 60.0F;
        } else {
            accel_up = 0.0F;
            alt_m = 0.0F;
            vel_up = 0.0F;
        }
        if (!impacted) {
            vel_up += accel_up * kDtSec;
            alt_m = std::max(0.0F, alt_m + vel_up * kDtSec);
        }
        const bool settled = impacted && (i > impact_step + 10U);
        h.step(t_ms + i * kTickMs, accel_up, alt_m, pressure_from_alt_m(alt_m),
               true, settled);
        ASSERT_TRUE(h.eskf_finite()) << "ESKF diverged on crash at t=" << t_s;
    }

    EXPECT_TRUE(impacted);
    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kBoost));
    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kCoast));
    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kDrogueDescent));
    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kLanded));
}

TEST(EskfFdReplayTest, MidFlightBrownoutReentry) {
    ReplayHarness h;
    h.init();
    ASSERT_TRUE(h.initialized);

    // Simulate reboot mid-descent: fresh ESKF + fresh FD at 300 m, descending.
    EXPECT_EQ(rc::flight_director_phase(&h.fd), rc::FlightPhase::kIdle);
    float alt_m = 300.0F;
    const float vel_up = -15.0F;
    for (uint32_t i = 0; i < 1500U; ++i) {
        alt_m = std::max(0.0F, alt_m + vel_up * kDtSec);
        const float accel_up = (alt_m > 0.0F) ? 0.0F : 0.0F;
        h.step(i * kTickMs, accel_up, alt_m, pressure_from_alt_m(alt_m),
               true, alt_m == 0.0F);
        ASSERT_TRUE(h.eskf_finite());
        ASSERT_EQ(rc::flight_director_phase(&h.fd), rc::FlightPhase::kIdle);
    }
    EXPECT_EQ(rc::fd_effect_host_pyro_calls(), 0);
}

TEST(EskfFdReplayTest, BaroFreezeDuringAscent) {
    ReplayHarness h;
    h.init();
    ASSERT_TRUE(h.initialized);

    uint32_t t_ms = arm_at(h, 0U, 200U);
    float alt_m = 0.0F;
    float vel_up = 0.0F;
    float frozen_alt_m = 0.0F;
    bool frozen = false;

    for (uint32_t i = 0; i < 3000U; ++i) {  // 30 s
        const float t_s = static_cast<float>(i) * kDtSec;
        float accel_up = 0.0F;
        if (t_s < 2.0F) {
            accel_up = 40.0F;
        } else if (alt_m > 0.0F || vel_up > 0.0F) {
            accel_up = -kG;
        }
        vel_up += accel_up * kDtSec;
        alt_m = std::max(0.0F, alt_m + vel_up * kDtSec);
        if (!frozen && t_s >= 1.0F) {
            frozen = true;
            frozen_alt_m = alt_m;
        }
        const float reported_baro = frozen ? frozen_alt_m : alt_m;
        h.step(t_ms + i * kTickMs, accel_up, reported_baro,
               pressure_from_alt_m(reported_baro), true, false, !frozen);
        ASSERT_TRUE(h.eskf_finite()) << "ESKF diverged under baro freeze at t=" << t_s;
    }

    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kBoost));
    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kCoast));
    EXPECT_TRUE(h.saw_phase(rc::FlightPhase::kDrogueDescent));
}

TEST(EskfFdReplayTest, PadAbortBeforeLiftoff) {
    ReplayHarness h;
    h.init();
    ASSERT_TRUE(h.initialized);

    uint32_t t_ms = arm_at(h, 0U, 200U);
    ASSERT_EQ(rc::flight_director_phase(&h.fd), rc::FlightPhase::kArmed);

    // Abort on pad before liftoff: zero pyro fired.
    rc::flight_director_dispatch_signal(&h.fd, rc::SIG_ABORT);
    ASSERT_EQ(rc::flight_director_phase(&h.fd), rc::FlightPhase::kAbort);
    h.phases.push_back(rc::FlightPhase::kAbort);
    h.phase_times_ms.push_back(t_ms);
    h.last_phase = rc::FlightPhase::kAbort;
    EXPECT_EQ(rc::fd_effect_host_pyro_calls(), 0);

    // Pad abort timeout returns ABORT -> IDLE and resets subsystems.
    const uint32_t timeout_end = t_ms + rc::kDefaultRocketProfile.abort_timeout_ms + 1000U;
    for (uint32_t t = t_ms + 1000U; t <= timeout_end; t += 1000U) {
        rc::flight_director_dispatch_tick(&h.fd, t);
        if (rc::flight_director_phase(&h.fd) == rc::FlightPhase::kIdle) {
            break;
        }
    }
    EXPECT_EQ(rc::flight_director_phase(&h.fd), rc::FlightPhase::kIdle);
    EXPECT_EQ(rc::fd_effect_host_pyro_calls(), 0);
    EXPECT_GE(rc::fd_effect_host_reset_calls(), 1);
}

}  // namespace
