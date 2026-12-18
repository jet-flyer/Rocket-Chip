// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// IVP-42c: Replay regression test.
// Re-runs ESKF replay on each canonical trajectory and compares output
// against committed reference CSVs. Any behavioral change in the ESKF
// produces a diff, catching regressions automatically.
//
// Uses combined relative+absolute tolerance (council CR-2):
//   |a - b| <= max(1e-4, 1e-4 * max(|a|, |b|))
// This gives absolute tolerance near zero and relative for large values.

#include <gtest/gtest.h>

#include <algorithm>
#include <clocale>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

#if defined(__GLIBC__)
#include <gnu/libc-version.h>
#endif
#if defined(__MINGW32__)
#include <_mingw.h>
#endif

#include "replay/sensor_log.h"
#include "fusion/eskf.h"
#include "fusion/eskf_state.h"
#include "fusion/phase_qr.h"
#include "math/quat.h"
#include "math/vec3.h"

namespace {

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr float kRadToDeg = 180.0f / 3.14159265f;

// Council CR-2: combined relative+absolute tolerance
bool approx_eq(float a, float b) {
    return std::fabs(a - b) <=
           std::max(1e-4f, 1e-4f * std::max(std::fabs(a), std::fabs(b)));
}

void dispatch_baro_gps(rc::ESKF& eskf, const rc::test::SensorSample& sample) {
    if (!std::isnan(sample.baro_alt_m)) {
        eskf.update_baro(sample.baro_alt_m);
    }
    if (!std::isnan(sample.gps_fix) && sample.gps_fix >= 3.0f &&
        !std::isnan(sample.gps_lat_1e7) &&
        !std::isnan(sample.gps_lon_1e7) &&
        !std::isnan(sample.gps_alt_m)) {
        const double lat_rad =
            static_cast<double>(sample.gps_lat_1e7) * 1e-7 * kDegToRad;
        const double lon_rad =
            static_cast<double>(sample.gps_lon_1e7) * 1e-7 * kDegToRad;
        if (!eskf.has_origin_) {
            eskf.set_origin(lat_rad, lon_rad, sample.gps_alt_m, 1.0f);
        }
        const rc::Vec3 gps_ned =
            eskf.geodetic_to_ned(lat_rad, lon_rad, sample.gps_alt_m);
        eskf.update_gps_position(gps_ned, 1.0f, 1.0f);
        if (!std::isnan(sample.gps_vn) && !std::isnan(sample.gps_ve)) {
            eskf.update_gps_velocity(sample.gps_vn, sample.gps_ve);
        }
    }
}

// Parse one row of reference CSV into float array.
// Returns number of columns parsed, or 0 on failure.
struct RefRow {
    uint64_t timestamp_us;
    float cols[40];  // qw..P23 (columns 1-40)
    int32_t ncols;
};

bool parse_ref_row(const std::string& line, RefRow& row) {
    const char* p = line.c_str();
    int32_t col = 0;

    // Column 0: timestamp
    row.timestamp_us = strtoull(p, nullptr, 10);
    while (*p && *p != ',') ++p;
    if (*p == ',') ++p;
    ++col;

    // Columns 1-40: float values (states + 24 P diagonals)
    int32_t float_idx = 0;
    while (*p && float_idx < 40) {
        row.cols[float_idx] = std::strtof(p, nullptr);
        while (*p && *p != ',') ++p;
        if (*p == ',') ++p;
        ++float_idx;
        ++col;
    }

    row.ncols = float_idx;
    return float_idx >= 31;
}

// Run replay on input CSV, return output rows as RefRow vector.
std::vector<RefRow> run_replay(const std::string& input_path) {
    std::vector<RefRow> result;

    rc::test::SensorLog log(input_path);
    if (!log.is_open()) return result;

    rc::test::SensorSample sample{};
    if (!log.read_next(sample)) return result;

    rc::ESKF eskf;
    const rc::Vec3 accel_stationary(0.0f, 0.0f, -rc::ESKF::kGravity);
    const rc::Vec3 gyro_zero(0.0f, 0.0f, 0.0f);
    if (!eskf.init(accel_stationary, gyro_zero)) return result;

    // Row 0: initial state
    auto make_row = [](uint64_t ts, const rc::ESKF& e) -> RefRow {
        RefRow r{};
        r.timestamp_us = ts;
        r.cols[0]  = e.q.w;
        r.cols[1]  = e.q.x;
        r.cols[2]  = e.q.y;
        r.cols[3]  = e.q.z;
        r.cols[4]  = e.p.x;
        r.cols[5]  = e.p.y;
        r.cols[6]  = e.p.z;
        r.cols[7]  = e.v.x;
        r.cols[8]  = e.v.y;
        r.cols[9]  = e.v.z;
        r.cols[10] = e.accel_bias.x;
        r.cols[11] = e.accel_bias.y;
        r.cols[12] = e.accel_bias.z;
        r.cols[13] = e.gyro_bias.x;
        r.cols[14] = e.gyro_bias.y;
        r.cols[15] = e.gyro_bias.z;
        for (int32_t i = 0; i < rc::eskf::kStateSize; ++i) {
            r.cols[16 + i] = e.P(i, i);
        }
        r.ncols = 40;
        return r;
    };

    eskf.sync_dense_covariance();
    result.push_back(make_row(sample.timestamp_us, eskf));

    uint64_t prev_ts = sample.timestamp_us;
    while (log.read_next(sample)) {
        float dt = static_cast<float>(sample.timestamp_us - prev_ts) * 1e-6f;
        prev_ts = sample.timestamp_us;

        rc::Vec3 accel(sample.ax, sample.ay, sample.az);
        rc::Vec3 gyro(sample.gx, sample.gy, sample.gz);
        eskf.predict(accel, gyro, dt);

        dispatch_baro_gps(eskf, sample);

        // IVP-44: mag heading update (matches replay_harness.cpp)
        if (!std::isnan(sample.mx) && !std::isnan(sample.my) &&
            !std::isnan(sample.mz)) {
            rc::Vec3 mag_body(sample.mx, sample.my, sample.mz);
            eskf.update_mag_heading(mag_body, {.enabled = false, .value = 0.0f}, 0.0f);
        }

        // Bierman leaves dense P lazy; P diagonals only valid after sync.
        eskf.sync_dense_covariance();
        result.push_back(make_row(sample.timestamp_us, eskf));
    }

    return result;
}

// Load reference CSV, return RefRow vector.
std::vector<RefRow> load_reference(const std::string& ref_path) {
    std::vector<RefRow> result;

    std::ifstream file(ref_path);
    if (!file.is_open()) return result;

    std::string line;
    // Skip header
    if (!std::getline(file, line)) return result;

    while (std::getline(file, line)) {
        if (line.empty()) continue;
        RefRow row{};
        if (parse_ref_row(line, row)) {
            result.push_back(row);
        }
    }

    return result;
}

const char* kColNames[] = {
    "qw", "qx", "qy", "qz",
    "pn", "pe", "pd",
    "vn", "ve", "vd",
    "ab_x", "ab_y", "ab_z",
    "gb_x", "gb_y", "gb_z",
    "P00", "P01", "P02", "P03", "P04",
    "P05", "P06", "P07", "P08", "P09",
    "P10", "P11", "P12", "P13", "P14",
    "P15", "P16", "P17", "P18", "P19",
    "P20", "P21", "P22", "P23"
};

// banked_turn_10s reference key.
// update_mag_heading rebuilds roll and pitch with atan2f and asinf,
// then rotates the body magnetometer with sinf and cosf. Those calls
// are not bit-identical across libm. A 30 degree bank carries that
// difference past the CR-2 tolerance. The other four trajectories
// stay inside CR-2, so they keep one reference file.
//
// The key is the libm name and version. On glibc 2.39 the replay CSV
// was byte-identical for GCC 13.3 Debug, GCC 13.3 Release, and
// Clang 18.1.3 Release. glibc and musl are separate keys. MinGW and
// the UCRT are separate keys. A missing file means this libm has no
// capture yet. Leave approx_eq at the CR-2 tolerance.
std::string banked_turn_libm_key() {
#if defined(__GLIBC__)
    return std::string("glibc-") + gnu_get_libc_version();
#elif defined(__MINGW64_VERSION_MAJOR)
    return std::string("mingw-w64-")
        + std::to_string(__MINGW64_VERSION_MAJOR) + "."
        + std::to_string(__MINGW64_VERSION_MINOR);
#elif defined(__MINGW32__)
    return "mingw32";
#elif defined(_MSC_VER)
    return std::string("msvc-") + std::to_string(_MSC_VER);
#elif defined(__APPLE__)
    return "apple-libm";
#else
    return "libm-unknown";
#endif
}

std::string reference_path_for(const std::string& name) {
    if (name == "banked_turn_10s") {
        return "test/data/reference/banked_turn_10s_ref."
            + banked_turn_libm_key() + ".csv";
    }
    return "test/data/reference/" + name + "_ref.csv";
}

class ReplayRegressionTest : public ::testing::TestWithParam<std::string> {
protected:
    void SetUp() override {
        // Council CR-3: locale-independent decimal parsing
        setlocale(LC_NUMERIC, "C");
    }
};

TEST_P(ReplayRegressionTest, MatchesReference) {
    const std::string& name = GetParam();
    const std::string input_path = "test/data/" + name + ".csv";
    const std::string ref_path = reference_path_for(name);

    // Run replay
    auto replay = run_replay(input_path);
    ASSERT_GT(replay.size(), 0u)
        << "Replay produced no output for " << input_path;

    // Load reference
    auto reference = load_reference(ref_path);
    if (name == "banked_turn_10s" && reference.empty()) {
        const std::string key = banked_turn_libm_key();
        std::string capture = " Run replay_harness on this host and commit that CSV."
                              " Keep the CR-2 tolerance.";
        if (key.rfind("mingw", 0) == 0 || key.rfind("msvc-", 0) == 0) {
            capture += " Buzz captures that file on Nathan's PC.";
        }
        FAIL() << "No banked_turn_10s reference for libm key '"
               << key << "'. Expected file: " << ref_path << "." << capture;
    }
    ASSERT_GT(reference.size(), 0u)
        << "Could not load reference file: " << ref_path;

    // Compare row counts
    ASSERT_EQ(replay.size(), reference.size())
        << "Row count mismatch: replay=" << replay.size()
        << " reference=" << reference.size();

    // Compare row-by-row, column-by-column
    for (size_t row = 0; row < replay.size(); ++row) {
        ASSERT_EQ(replay[row].timestamp_us, reference[row].timestamp_us)
            << "Timestamp mismatch at row " << row;

        ASSERT_EQ(reference[row].ncols, 40)
            << "Expected 40 state+covariance columns at row " << row;
        const int32_t ncols = std::min(replay[row].ncols, reference[row].ncols);
        for (int32_t col = 0; col < ncols; ++col) {
            float actual = replay[row].cols[col];
            float expected = reference[row].cols[col];

            EXPECT_TRUE(approx_eq(actual, expected))
                << "Mismatch at row " << row
                << " col " << col << " (" << kColNames[col] << ")"
                << ": expected=" << expected
                << " actual=" << actual
                << " delta=" << std::fabs(actual - expected);
        }
    }
}

INSTANTIATE_TEST_SUITE_P(
    Trajectories,
    ReplayRegressionTest,
    ::testing::Values(
        "static_1min",
        "const_velocity_30s",
        "const_accel_30s",
        "const_turn_10s",
        "banked_turn_10s"
    ),
    [](const ::testing::TestParamInfo<std::string>& info) {
        return info.param;
    }
);

TEST(ReplayAidedRegression, VerticalFlightMultiSensorLazyUD) {
    rc::test::SensorLog log("test/data/vertical_flight_aided_15s.csv");
    ASSERT_TRUE(log.is_open());

    rc::test::SensorSample sample{};
    ASSERT_TRUE(log.read_next(sample));

    rc::ESKF eskf;
    ASSERT_TRUE(eskf.init(rc::Vec3(0.0f, 0.0f, -rc::ESKF::kGravity),
                          rc::Vec3(0.0f, 0.0f, 0.0f)));
    eskf.set_phase_qr(&rc::kDefaultPhaseQR);

    uint64_t prev_ts = sample.timestamp_us;
    const uint64_t t0 = sample.timestamp_us;
    uint32_t step = 0;
    float max_alt_m = 0.0f;
    float truth_max_alt_m = 0.0f;
    rc::test::SensorSample last_sample = sample;

    while (log.read_next(sample)) {
        const float dt = static_cast<float>(sample.timestamp_us - prev_ts) * 1e-6f;
        prev_ts = sample.timestamp_us;
        const uint64_t elapsed_us = sample.timestamp_us - t0;
        ++step;

        if (elapsed_us == 2000000ULL) {
            eskf.notify_phase_change(2);  // BOOST
        } else if (elapsed_us == 4000000ULL) {
            eskf.notify_phase_change(3);  // COAST
        } else if (elapsed_us == 10000000ULL) {
            eskf.notify_phase_change(4);  // DROGUE_DESCENT
        }

        const rc::Vec3 accel(sample.ax, sample.ay, sample.az);
        const rc::Vec3 gyro(sample.gx, sample.gy, sample.gz);
        eskf.predict(accel, gyro, dt);

        if (elapsed_us < 2000000ULL && (step % 10 == 0)) {
            eskf.update_zupt(accel, gyro, true);
        }
        dispatch_baro_gps(eskf, sample);
        if (!std::isnan(sample.mx) && !std::isnan(sample.my) &&
            !std::isnan(sample.mz)) {
            eskf.update_mag_heading(
                rc::Vec3(sample.mx, sample.my, sample.mz),
                {.enabled = false, .value = 0.0f}, 0.0f);
        }

        ASSERT_TRUE(eskf.healthy()) << "Unhealthy at step " << step;
        ASSERT_NEAR(eskf.q.norm(), 1.0f, 1e-3f) << "Quat drift at step " << step;

        if (-eskf.p.z > max_alt_m) max_alt_m = -eskf.p.z;
        if (-sample.truth_pd > truth_max_alt_m) truth_max_alt_m = -sample.truth_pd;
        last_sample = sample;
    }

    EXPECT_GT(eskf.baro_total_accepts_, 200u);
    EXPECT_GT(eskf.gps_pos_total_accepts_, 50u);
    EXPECT_GT(eskf.gps_vel_total_accepts_, 50u);
    EXPECT_GT(eskf.zupt_total_accepts_, 30u);
    EXPECT_GT(eskf.mag_total_accepts_, 100u);

    EXPECT_NEAR(max_alt_m, truth_max_alt_m, 2.0f);
    EXPECT_NEAR(-eskf.p.z, -last_sample.truth_pd, 1.0f);
    EXPECT_NEAR(eskf.v.z, last_sample.truth_vd, 0.5f);
    const float horiz_err = std::hypot(eskf.p.x, eskf.p.y);
    EXPECT_LT(horiz_err, 1.0f);

    eskf.sync_dense_covariance();
    for (int32_t i = 0; i < rc::eskf::kIdxEarthMag; ++i) {
        EXPECT_GT(eskf.P(i, i), 0.0f) << "Core diag " << i;
    }
    for (int32_t i = rc::eskf::kIdxEarthMag; i < rc::eskf::kStateSize; ++i) {
        EXPECT_FLOAT_EQ(eskf.P(i, i), 0.0f) << "Inhibited diag " << i;
    }
}

TEST(ReplayAidedRegression, ExtendedStates24AidedLazyUD) {
    rc::test::SensorLog log("test/data/vertical_flight_aided_15s.csv");
    ASSERT_TRUE(log.is_open());

    rc::test::SensorSample sample{};
    ASSERT_TRUE(log.read_next(sample));

    rc::ESKF eskf;
    ASSERT_TRUE(eskf.init(rc::Vec3(0.0f, 0.0f, -rc::ESKF::kGravity),
                          rc::Vec3(0.0f, 0.0f, 0.0f)));
    const rc::Vec3 earth_ned(20.0f, 0.0f, 45.0f);
    eskf.set_inhibit_mag(false);
    eskf.set_inhibit_wind(false);
    eskf.set_inhibit_baro_bias(false);
    eskf.earth_mag = earth_ned;

    uint64_t prev_ts = sample.timestamp_us;
    const uint64_t t0 = sample.timestamp_us;
    uint32_t step = 0;
    rc::test::SensorSample last_sample = sample;

    while (log.read_next(sample)) {
        const float dt = static_cast<float>(sample.timestamp_us - prev_ts) * 1e-6f;
        prev_ts = sample.timestamp_us;
        const uint64_t elapsed_us = sample.timestamp_us - t0;
        ++step;

        const rc::Vec3 accel(sample.ax, sample.ay, sample.az);
        const rc::Vec3 gyro(sample.gx, sample.gy, sample.gz);
        eskf.predict(accel, gyro, dt);

        if (elapsed_us < 2000000ULL && (step % 10 == 0)) {
            eskf.update_zupt(accel, gyro, true);
        }
        dispatch_baro_gps(eskf, sample);
        if (!std::isnan(sample.mx) && !std::isnan(sample.my) &&
            !std::isnan(sample.mz)) {
            eskf.update_mag_3axis(
                rc::Vec3(sample.mx, sample.my, sample.mz), earth_ned);
        }

        ASSERT_TRUE(eskf.healthy()) << "Unhealthy at step " << step;
        last_sample = sample;
    }

    EXPECT_GT(eskf.mag_total_accepts_, 100u);
    EXPECT_TRUE(std::isfinite(eskf.earth_mag.x));
    EXPECT_TRUE(std::isfinite(eskf.body_mag_bias.x));
    EXPECT_TRUE(std::isfinite(eskf.baro_bias_));
    EXPECT_NEAR(-eskf.p.z, -last_sample.truth_pd, 2.0f);

    eskf.sync_dense_covariance();
    for (int32_t i = 0; i < rc::eskf::kStateSize; ++i) {
        EXPECT_TRUE(std::isfinite(eskf.P(i, i))) << "Non-finite P diag " << i;
        EXPECT_GT(eskf.P(i, i), 0.0f) << "Non-positive P diag " << i;
    }
}

TEST(ReplayAidedRegression, ConstTurnTruthSeededWithMag) {
    rc::test::SensorLog log("test/data/const_turn_10s.csv");
    ASSERT_TRUE(log.is_open());

    rc::test::SensorSample sample{};
    ASSERT_TRUE(log.read_next(sample));

    rc::ESKF eskf;
    ASSERT_TRUE(eskf.init(rc::Vec3(0.0f, 0.0f, -rc::ESKF::kGravity),
                          rc::Vec3(0.0f, 0.0f, 0.0f)));
    eskf.q = rc::Quat(sample.truth_qw, sample.truth_qx,
                      sample.truth_qy, sample.truth_qz).normalized();
    eskf.v = rc::Vec3(sample.truth_vn, sample.truth_ve, sample.truth_vd);

    uint64_t prev_ts = sample.timestamp_us;
    uint32_t step = 0;
    rc::test::SensorSample last_sample = sample;

    while (log.read_next(sample)) {
        const float dt = static_cast<float>(sample.timestamp_us - prev_ts) * 1e-6f;
        prev_ts = sample.timestamp_us;
        ++step;

        eskf.predict(rc::Vec3(sample.ax, sample.ay, sample.az),
                     rc::Vec3(sample.gx, sample.gy, sample.gz), dt);
        if ((step % 20 == 0) &&
            !std::isnan(sample.mx) && !std::isnan(sample.my) &&
            !std::isnan(sample.mz)) {
            eskf.update_mag_heading(
                rc::Vec3(sample.mx, sample.my, sample.mz),
                {.enabled = false, .value = 0.0f}, 0.0f);
        }

        ASSERT_TRUE(eskf.healthy()) << "Unhealthy at step " << step;
        ASSERT_NEAR(eskf.q.norm(), 1.0f, 1e-3f) << "Quat norm at step " << step;
        last_sample = sample;
    }

    EXPECT_GE(eskf.mag_total_accepts_, 90u);

    const rc::Vec3 euler = eskf.q.to_euler();
    const rc::Quat truth_q(last_sample.truth_qw, last_sample.truth_qx,
                           last_sample.truth_qy, last_sample.truth_qz);
    const rc::Vec3 truth_euler = truth_q.normalized().to_euler();

    EXPECT_NEAR(euler.x * kRadToDeg, 0.0f, 2.0f);
    EXPECT_NEAR(euler.y * kRadToDeg, 0.0f, 2.0f);
    float yaw_diff = (euler.z - truth_euler.z) * kRadToDeg;
    while (yaw_diff > 180.0f) yaw_diff -= 360.0f;
    while (yaw_diff < -180.0f) yaw_diff += 360.0f;
    EXPECT_NEAR(yaw_diff, 0.0f, 5.0f);

    const float horiz_err = std::hypot(
        eskf.p.x - last_sample.truth_pn,
        eskf.p.y - last_sample.truth_pe);
    EXPECT_LT(horiz_err, 2.0f);
}

} // namespace
