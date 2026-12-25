// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// CLI sensor and ESKF status displays — reads state from sensor seqlock,
// calibration manager, and ESKF runner; owns no state.

#include "cli/cli_sensor_eskf.h"

#include "active_objects/ao_logger.h"
#include "calibration/calibration_manager.h"
#include "calibration/calibration_storage.h"
#include "core1/sensor_core1.h"
#include "drivers/baro_dps310.h"
#include "drivers/gps_uart.h"
#include "drivers/icm20948.h"
#include "fusion/confidence_gate.h"
#include "fusion/eskf.h"
#include "fusion/eskf_runner.h"
#include "fusion/mahony_ahrs.h"
#include "fusion/wmm_tables.h"
#include "logging/logger_hsm/logger_hsm_run.h"
#include "math/quat.h"
#include "rocketchip/rc_log.h"
#include "rocketchip/sensor_seqlock.h"
#include "rocketchip/shared_state.h"

#include <math.h>

// ============================================================================
// Constants
// ============================================================================

static constexpr float kRadToDeg = 180.0F / 3.14159265F;
static constexpr float kFullCircleDeg = 360.0F;
static constexpr double kGpsCoordScale = 1e7;

// ============================================================================
// Display Helpers
// ============================================================================

static void print_imu_status(const shared_sensor_data_t& snap) {
    if (snap.accel_valid) {
        float a_mag = sqrtf(snap.accel_x*snap.accel_x + snap.accel_y*snap.accel_y
                           + snap.accel_z*snap.accel_z);
        rc::rc_log("Accel (m/s^2): X=%7.3f Y=%7.3f Z=%7.3f |A|=%.3f\n",
               (double)snap.accel_x, (double)snap.accel_y, (double)snap.accel_z,
               (double)a_mag);
    } else {
        rc::rc_log("Accel: invalid\n");
    }
    if (snap.gyro_valid) {
        rc::rc_log("Gyro  (rad/s): X=%7.4f Y=%7.4f Z=%7.4f\n",
               (double)snap.gyro_x, (double)snap.gyro_y, (double)snap.gyro_z);
    } else {
        rc::rc_log("Gyro: invalid\n");
    }
    if (snap.mag_valid) {
        float mag_mag = sqrtf(snap.mag_x*snap.mag_x + snap.mag_y*snap.mag_y + snap.mag_z*snap.mag_z);
        rc::rc_log("Mag     (uT):  X=%6.1f  Y=%6.1f  Z=%6.1f  |M|=%.1f\n",
               (double)snap.mag_x, (double)snap.mag_y, (double)snap.mag_z, (double)mag_mag);
        float heading = atan2f(-snap.mag_y, snap.mag_x) * kRadToDeg;
        if (heading < 0.0F) { heading += kFullCircleDeg; }
        rc::rc_log("Heading: %.1f deg (level only)\n", (double)heading);
    } else {
        rc::rc_log("Mag: not ready\n");
    }
    if (snap.baro_valid) {
        float alt = calibration_get_altitude_agl(snap.pressure_pa);
        rc::rc_log("Baro: %.1f Pa, %.2f C, AGL=%.2f m\n",
               (double)snap.pressure_pa, (double)snap.baro_temperature_c,
               (double)alt);
    } else {
        rc::rc_log("Baro: no data yet\n");
    }
}

static void print_eskf_gates_and_diags() {
    rc::rc_log("      gate: bA=%lu/%lu mA=%lu/%lu mR=%lu gA=%lu/%lu zA=%lu/%lu\n",
           (unsigned long)g_eskf.baro_total_accepts_,
           (unsigned long)(g_eskf.baro_total_accepts_ + g_eskf.baro_total_rejects_),
           (unsigned long)g_eskf.mag_total_accepts_,
           (unsigned long)(g_eskf.mag_total_accepts_ + g_eskf.mag_total_rejects_),
           (unsigned long)g_eskf.mag_resets_,
           (unsigned long)g_eskf.gps_pos_total_accepts_,
           (unsigned long)(g_eskf.gps_pos_total_accepts_ + g_eskf.gps_pos_total_rejects_),
           (unsigned long)g_eskf.zupt_total_accepts_,
           (unsigned long)(g_eskf.zupt_total_accepts_ + g_eskf.zupt_total_rejects_));
    rc::rc_log("      Pvel=%.4f,%.4f,%.4f  Pab=%.6f  Pgb=%.6f\n",
           (double)g_eskf.P(rc::eskf::kIdxVelN, rc::eskf::kIdxVelN),
           (double)g_eskf.P(rc::eskf::kIdxVelE, rc::eskf::kIdxVelE),
           (double)g_eskf.P(rc::eskf::kIdxVelD, rc::eskf::kIdxVelD),
           (double)g_eskf.P(rc::eskf::kIdxAccelBias, rc::eskf::kIdxAccelBias),
           (double)g_eskf.P(rc::eskf::kIdxGyroBias, rc::eskf::kIdxGyroBias));
    // 24-state inhibit flags + conditional extended state display
    rc::rc_log("      inhib: mag=%c wind=%c bbias=%c\n",
           g_eskf.inhibit_mag_states_ ? 'Y' : 'N',
           g_eskf.inhibit_wind_states_ ? 'Y' : 'N',
           g_eskf.inhibit_baro_bias_ ? 'Y' : 'N');
    if (!g_eskf.inhibit_mag_states_) {
        rc::rc_log("      eMag=%.1f,%.1f,%.1f bMag=%.1f,%.1f,%.1f\n",
               (double)g_eskf.earth_mag.x, (double)g_eskf.earth_mag.y,
               (double)g_eskf.earth_mag.z,
               (double)g_eskf.body_mag_bias.x, (double)g_eskf.body_mag_bias.y,
               (double)g_eskf.body_mag_bias.z);
    }
    if (!g_eskf.inhibit_wind_states_) {
        rc::rc_log("      wind=%.2f,%.2f m/s\n",
               (double)g_eskf.wind_n_, (double)g_eskf.wind_e_);
    }
    if (!g_eskf.inhibit_baro_bias_) {
        rc::rc_log("      bBias=%.3f m\n", (double)g_eskf.baro_bias_);
    }
    // Phase Q/R + confidence gate status
    if (g_eskf.phase_qr_) {
        rc::rc_log("      phQ: att=%.1f vel=%.1f  innov: b=%.2f m=%.2f gp=%.2f gv=%.2f\n",
               (double)g_eskf.q_active_.attitude,
               (double)g_eskf.q_active_.velocity,
               (double)g_eskf.innov_baro_.alpha,
               (double)g_eskf.innov_mag_.alpha,
               (double)g_eskf.innov_gps_pos_.alpha,
               (double)g_eskf.innov_gps_vel_.alpha);
    }
    const rc::ConfidenceState* conf = eskf_runner_get_confidence();
    rc::rc_log("      conf=%c div=%.1f%c unc=%lums\n",
           conf->confident ? 'Y' : 'N',
           (double)conf->ahrs_divergence_deg,
           '\xb0',  // degree symbol — avoid raw char in printf format
           (unsigned long)conf->time_since_confident_ms);
}

static void print_eskf_status() {
    if (g_eskfInitialized && g_eskf.healthy()) {
        rc::Vec3 euler = g_eskf.q.to_euler();
        float roll_deg  = euler.x * kRadToDeg;
        float pitch_deg = euler.y * kRadToDeg;
        float yaw_deg   = euler.z * kRadToDeg;
        float patt = g_eskf.P(0, 0);
        if (g_eskf.P(1, 1) > patt) { patt = g_eskf.P(1, 1); }
        if (g_eskf.P(2, 2) > patt) { patt = g_eskf.P(2, 2); }
        rc::rc_log("ESKF: R=%6.2f P=%6.2f Y=%6.2f deg  Patt=%.4f  qnorm=%.6f\n",
               (double)roll_deg, (double)pitch_deg, (double)yaw_deg,
               (double)patt, (double)g_eskf.q.norm());
        rc::rc_log("      vel=%.3f,%.3f,%.3f m/s  bNIS=%.2f mNIS=%.2f\n",
               (double)g_eskf.v.x, (double)g_eskf.v.y, (double)g_eskf.v.z,
               (double)g_eskf.last_baro_nis_,
               (double)g_eskf.last_mag_nis_);
        print_eskf_gates_and_diags();
        const rc::MahonyAHRS* mahony = eskf_runner_get_mahony();
        if (eskf_runner_is_mahony_initialized() && mahony->healthy()) {
            rc::Vec3 meuler = mahony->q.to_euler();
            float mdiv_deg = rc::MahonyAHRS::divergence_rad(g_eskf.q, mahony->q) * kRadToDeg;
            rc::rc_log("Mahony: R=%6.2f P=%6.2f Y=%6.2f deg  Mdiv=%.1f deg\n",
                   (double)(meuler.x * kRadToDeg),
                   (double)(meuler.y * kRadToDeg),
                   (double)(meuler.z * kRadToDeg),
                   (double)mdiv_deg);
        }
        // ESKF profiling counters always run; print if any samples.
        {
            uint32_t bench_avg = 0, bench_min = 0, bench_max = 0, bench_count = 0;
            eskf_runner_get_bench(&bench_avg, &bench_min, &bench_max, &bench_count);
            if (bench_count > 0) {
                rc::rc_log("      predict: %luus avg, %luus min, %luus max (%lu calls)\n",
                       (unsigned long)bench_avg, (unsigned long)bench_min,
                       (unsigned long)bench_max, (unsigned long)bench_count);
            }
            uint32_t f_avg = 0, f_min = 0, f_max = 0, f_count = 0;
            eskf_runner_get_bench_full_tick(&f_avg, &f_min, &f_max, &f_count);
            if (f_count > 0) {
                rc::rc_log("      full-tick: %luus avg, %luus min, %luus max (%lu calls)\n",
                       (unsigned long)f_avg, (unsigned long)f_min,
                       (unsigned long)f_max, (unsigned long)f_count);
            }
        }
        rc::rc_log("      buf: %lu/%lu samples\n",
               (unsigned long)eskf_runner_get_buffer_count(), (unsigned long)kEskfBufferSamples);
    } else if (g_eskfInitialized) {
        rc::rc_log("ESKF: UNHEALTHY (stopped, awaiting re-init)\n");
    } else {
        rc::rc_log("ESKF: waiting for stationary init...\n");
    }
}

static void print_gps_status(const shared_sensor_data_t& snap) {
    // GPS — show transport label
    const char* gps_label = "???";
    if (g_gpsTransport == GPS_TRANSPORT_UART) {
        gps_label = "UART";
    } else if (g_gpsTransport == GPS_TRANSPORT_I2C) {
        gps_label = "I2C";
    }
    if (snap.gps_read_count > 0) {
        if (snap.gps_valid) {
            rc::rc_log("GPS (%s): %.7f, %.7f, %.1f m MSL\n",
                   gps_label,
                   snap.gps_lat_1e7 / kGpsCoordScale,
                   snap.gps_lon_1e7 / kGpsCoordScale,
                   (double)snap.gps_alt_msl_m);
            rc::rc_log("     Fix=%u Sats=%u Speed=%.1f m/s HDOP=%.2f VDOP=%.2f\n",
                   snap.gps_fix_type, snap.gps_satellites,
                   (double)snap.gps_ground_speed_mps,
                   (double)snap.gps_hdop, (double)snap.gps_vdop);
        } else {
            rc::rc_log("GPS (%s): no fix (%u sats)\n",
                   gps_label, snap.gps_satellites);
            rc::rc_log("     RMC=%c GGA=%u GSA=%u",
                   snap.gps_rmc_valid ? 'A' : 'V',
                   snap.gps_gga_fix,
                   snap.gps_gsa_fix_mode);
            if (g_gpsTransport == GPS_TRANSPORT_UART) {
                rc::rc_log("  rxOvf=%lu",
                       (unsigned long)gps_uart_get_overflow_count());
            }
            rc::rc_log("\n");
            if (g_bestGpsValid.load(std::memory_order_relaxed)) {
                rc::rc_log("     Best: %.7f, %.7f  Sats=%u HDOP=%.2f\n",
                       g_bestGpsFix.lat_1e7 / kGpsCoordScale,
                       g_bestGpsFix.lon_1e7 / kGpsCoordScale,
                       g_bestGpsFix.satellites,
                       (double)g_bestGpsFix.hdop);
            } else if (snap.gps_lat_1e7 != 0 || snap.gps_lon_1e7 != 0) {
                rc::rc_log("     Last fix: %.7f, %.7f\n",
                       snap.gps_lat_1e7 / kGpsCoordScale,
                       snap.gps_lon_1e7 / kGpsCoordScale);
            }
        }
    } else if (g_gpsInitialized.load(std::memory_order_acquire)) {
        rc::rc_log("GPS (%s): initialized, no reads yet\n", gps_label);
    } else {
        rc::rc_log("GPS: not detected\n");
    }
    if (g_i2cGpsSidecar.read_count > 0) {
        if (g_i2cGpsSidecar.valid) {
            rc::rc_log("GPS (I2C sidecar): %.7f, %.7f, %.1f m MSL\n",
                       g_i2cGpsSidecar.lat_1e7 / kGpsCoordScale,
                       g_i2cGpsSidecar.lon_1e7 / kGpsCoordScale,
                       (double)g_i2cGpsSidecar.alt_msl_m);
            rc::rc_log("     Fix=%u Sats=%u HDOP=%.2f  reads=%lu errs=%lu\n",
                       g_i2cGpsSidecar.fix_type, g_i2cGpsSidecar.satellites,
                       (double)g_i2cGpsSidecar.hdop,
                       (unsigned long)g_i2cGpsSidecar.read_count,
                       (unsigned long)g_i2cGpsSidecar.error_count);
        } else {
            rc::rc_log("GPS (I2C sidecar): no fix  reads=%lu errs=%lu\n",
                       (unsigned long)g_i2cGpsSidecar.read_count,
                       (unsigned long)g_i2cGpsSidecar.error_count);
        }
    }
}

static void print_sensor_counts(const shared_sensor_data_t& snap) {
    rc::rc_log("Reads: I=%lu M=%lu B=%lu G=%lu  "
           "Errors: I=%lu Z=%lu R=%lu B=%lu G=%lu\n",
           (unsigned long)snap.imu_read_count,
           (unsigned long)snap.mag_read_count,
           (unsigned long)snap.baro_read_count,
           (unsigned long)snap.gps_read_count,
           (unsigned long)snap.imu_error_count,
           (unsigned long)core1_imu_zero_reject_count(),
           (unsigned long)core1_imu_reinit_count(),
           (unsigned long)snap.baro_error_count,
           (unsigned long)snap.gps_error_count);
    if (AO_Logger_is_initialized()) {
        const rc::logging::FlightLoggerTelemetry lt = AO_Logger_get_telemetry();
        const rc::log_store::LogStoreStats st = AO_Logger_get_store_stats();
        const float pct = (st.total_pages > 0U)
            ? (100.0F * static_cast<float>(st.used_pages) / static_cast<float>(st.total_pages))
            : 0.0F;
        rc::rc_log("  Log: %s sid=%u written=%lu pending=%lu drops=%lu\n",
                   logger_hsm_state_name(lt.state),
                   static_cast<unsigned>(lt.active_session_id),
                   static_cast<unsigned long>(lt.pages_written),
                   static_cast<unsigned long>(lt.pending_pages),
                   static_cast<unsigned long>(lt.dropped_packets + lt.dropped_pages));
        rc::rc_log("  Flash: %u flights, %.1f%% used (%lu pages free)\n",
                   static_cast<unsigned>(st.session_count),
                   static_cast<double>(pct),
                   static_cast<unsigned long>(st.free_pages));
    }
}

static void print_seqlock_sensors(const shared_sensor_data_t& snap) {
    print_imu_status(snap);
    print_eskf_status();
    print_gps_status(snap);
    print_sensor_counts(snap);
}

static void print_direct_sensors() {
    if (g_imuInitialized) {
        icm20948_data_t data;
        if (icm20948_read(&g_imu, &data)) {
            float gx = 0.0F;
            float gy = 0.0F;
            float gz = 0.0F;
            float ax = 0.0F;
            float ay = 0.0F;
            float az = 0.0F;
            calibration_apply_gyro(data.gyro.x, data.gyro.y, data.gyro.z,
                                   &gx, &gy, &gz);
            calibration_apply_accel(data.accel.x, data.accel.y, data.accel.z,
                                    &ax, &ay, &az);
            rc::rc_log("Accel (m/s^2): X=%7.3f Y=%7.3f Z=%7.3f\n",
                   (double)ax, (double)ay, (double)az);
            rc::rc_log("Gyro  (rad/s): X=%7.4f Y=%7.4f Z=%7.4f\n",
                   (double)gx, (double)gy, (double)gz);
            if (data.mag_valid) {
                float mx_cal = 0.0F;
                float my_cal = 0.0F;
                float mz_cal = 0.0F;
                calibration_apply_mag(data.mag.x, data.mag.y, data.mag.z,
                                      &mx_cal, &my_cal, &mz_cal);
                float mag_mag = sqrtf(mx_cal*mx_cal + my_cal*my_cal + mz_cal*mz_cal);
                rc::rc_log("Mag     (uT):  X=%6.1f  Y=%6.1f  Z=%6.1f  |M|=%.1f\n",
                       (double)mx_cal, (double)my_cal, (double)mz_cal, (double)mag_mag);
                float heading = atan2f(-my_cal, mx_cal) * kRadToDeg;
                if (heading < 0.0F) { heading += kFullCircleDeg; }
                rc::rc_log("Heading: %.1f deg (level only)\n", (double)heading);
            } else {
                rc::rc_log("Mag: not ready\n");
            }
            rc::rc_log("Temp: %.1f C\n", (double)data.temperature_c);
        } else {
            rc::rc_log("IMU: read failed\n");
        }
    } else {
        rc::rc_log("IMU: not initialized\n");
    }

    if (g_baroContinuous) {
        baro_dps310_data_t bdata;
        if (baro_dps310_read(&bdata) && bdata.valid) {
            float alt = calibration_get_altitude_agl(bdata.pressure_pa);
            rc::rc_log("Baro: %.1f Pa, %.2f C, AGL=%.2f m\n",
                   (double)bdata.pressure_pa, (double)bdata.temperature_c,
                   (double)alt);
        } else {
            rc::rc_log("Baro: read failed\n");
        }
    } else {
        rc::rc_log("Baro: not initialized\n");
    }
}

static void print_cal_params() {
    const calibration_store_t* cal = calibration_manager_get();
    uint16_t flags = cal->cal_flags;
    rc::rc_log("  Cal Flags: 0x%04X [%s%s%s%s%s]\n", flags,
           ((flags & CAL_STATUS_LEVEL) != 0) ? "Lv " : "",
           ((flags & CAL_STATUS_ACCEL_6POS) != 0) ? "6P " : "",
           ((flags & CAL_STATUS_GYRO) != 0) ? "Gy " : "",
           ((flags & CAL_STATUS_MAG) != 0) ? "Mg " : "",
           ((flags & CAL_STATUS_BARO) != 0) ? "Ba " : "");
    rc::rc_log("  Accel: off=[%.4f, %.4f, %.4f]\n",
           (double)cal->accel.offset.x, (double)cal->accel.offset.y,
           (double)cal->accel.offset.z);
    rc::rc_log("         scl=[%.4f, %.4f, %.4f]\n",
           (double)cal->accel.scale.x, (double)cal->accel.scale.y,
           (double)cal->accel.scale.z);
    rc::rc_log("         odg=[%.4f, %.4f, %.4f]\n",
           (double)cal->accel.offdiag.x, (double)cal->accel.offdiag.y,
           (double)cal->accel.offdiag.z);
    rc::rc_log("  Gyro:  bias=[%.6f, %.6f, %.6f]\n",
           (double)cal->gyro.bias.x, (double)cal->gyro.bias.y,
           (double)cal->gyro.bias.z);
    if ((flags & CAL_STATUS_MAG) != 0) {
        rc::rc_log("  Mag:   off=[%.1f, %.1f, %.1f]\n",
               (double)cal->mag.offset.x, (double)cal->mag.offset.y,
               (double)cal->mag.offset.z);
        rc::rc_log("         scl=[%.4f, %.4f, %.4f]\n",
               (double)cal->mag.scale.x, (double)cal->mag.scale.y,
               (double)cal->mag.scale.z);
    }
    const float* rot_mat = cal->board_rotation.m;
    rc::rc_log("  Rot:   [%.3f %.3f %.3f; %.3f %.3f %.3f; %.3f %.3f %.3f]\n",
           (double)rot_mat[0 * rc::kDcmRows + 0], (double)rot_mat[0 * rc::kDcmRows + 1],
           (double)rot_mat[0 * rc::kDcmRows + 2],
           (double)rot_mat[1 * rc::kDcmRows + 0], (double)rot_mat[1 * rc::kDcmRows + 1],
           (double)rot_mat[1 * rc::kDcmRows + 2],
           (double)rot_mat[2 * rc::kDcmRows + 0], (double)rot_mat[2 * rc::kDcmRows + 1],
           (double)rot_mat[2 * rc::kDcmRows + 2]);
}

// ============================================================================
// Sensor Status (vehicle mode 's' callback)
// ============================================================================

void cli_print_sensor_status() {
    rc::rc_log("\n========================================\n");
    rc::rc_log("  Sensor Readings (calibrated)\n");
    rc::rc_log("========================================\n");

    if (g_sensorPhaseActive) {
        shared_sensor_data_t snap = {};
        if (seqlock_read(&g_sensorSeqlock, &snap)) {
            print_seqlock_sensors(snap);
        } else {
            rc::rc_log("Seqlock read failed (retries exhausted)\n");
        }
    } else {
        print_direct_sensors();
    }

    print_cal_params();

    // WMM geomagnetic field info
    float wmm_lat = 0.0F;
    float wmm_lon = 0.0F;
    bool wmm_valid = eskf_runner_get_wmm_position(&wmm_lat, &wmm_lon);
    if (wmm_valid) {
        static constexpr const char* kWmmSrc[] = {"?", "default", "stored", "GPS"};
        uint8_t src = eskf_runner_get_wmm_source();
        rc::WmmField field = rc::wmm_get_field(wmm_lat, wmm_lon);
        rc::rc_log("WMM(%s): %.1f%c %.1f%c  D=%.1f%c I=%.1f%c F=%.1fuT\n",
               kWmmSrc[src < 4 ? src : 0],
               fabsf(wmm_lat), wmm_lat >= 0 ? 'N' : 'S',
               fabsf(wmm_lon), wmm_lon >= 0 ? 'E' : 'W',
               fabsf(field.declination_rad * 180.0F / 3.14159265F),
               field.declination_rad >= 0 ? 'E' : 'W',
               fabsf(field.inclination_rad * 180.0F / 3.14159265F),
               field.inclination_rad >= 0 ? 'D' : 'U',
               field.intensity_ut);
        rc::rc_log("Mag3D: %s", eskf_runner_mag_3d_active() ? "ON" : "OFF");
        if (eskf_runner_mag_3d_active()) {
            const rc::ESKF* eskf = eskf_runner_get_eskf();
            rc::rc_log("  eM=[%.1f %.1f %.1f] bB=[%.1f %.1f %.1f]",
                   static_cast<double>(eskf->earth_mag.x),
                   static_cast<double>(eskf->earth_mag.y),
                   static_cast<double>(eskf->earth_mag.z),
                   static_cast<double>(eskf->body_mag_bias.x),
                   static_cast<double>(eskf->body_mag_bias.y),
                   static_cast<double>(eskf->body_mag_bias.z));
        }
        rc::rc_log("\n");
    } else {
        rc::rc_log("WMM: no position (waiting for GPS or default)\n");
    }

    rc::rc_log("========================================\n\n");
}

// ============================================================================
// ESKF Live Output (1Hz, 'e' key)
// ============================================================================

void cli_print_eskf_live() {
    if (!g_eskfInitialized) {
        rc::rc_log("ESKF: waiting for init...\n");
        return;
    }
    if (!g_eskf.healthy()) {
        rc::rc_log("ESKF: UNHEALTHY\n");
        return;
    }
    shared_sensor_data_t snap = {};
    seqlock_read(&g_sensorSeqlock, &snap);

    float alt = -g_eskf.p.z;
    float vz = g_eskf.v.z;
    float vh = sqrtf(g_eskf.v.x * g_eskf.v.x + g_eskf.v.y * g_eskf.v.y);
    float patt = g_eskf.P(0, 0);
    if (g_eskf.P(1, 1) > patt) { patt = g_eskf.P(1, 1); }
    if (g_eskf.P(2, 2) > patt) { patt = g_eskf.P(2, 2); }
    float ppos = g_eskf.P(rc::eskf::kIdxPosD, rc::eskf::kIdxPosD);

    rc::Vec3 euler = g_eskf.q.to_euler();
    float yaw_deg = euler.z * kRadToDeg;

    const rc::MahonyAHRS* mahony_live = eskf_runner_get_mahony();
    float mdiv_deg = (eskf_runner_is_mahony_initialized() && mahony_live->healthy())
                    ? rc::MahonyAHRS::divergence_rad(g_eskf.q, mahony_live->q) * kRadToDeg
                    : -1.0F;
    rc::rc_log("alt=%.2f vz=%.2f vh=%.2f Y=%.1f Patt=%.4f Pp=%.4f bNIS=%.2f mNIS=%.2f mA=%lu/%lu Z=%c zNIS=%.2f G=%c gNIS=%.2f Mdiv=%.1f B=%lu\n",
           (double)alt, (double)vz, (double)vh, (double)yaw_deg,
           (double)patt, (double)ppos,
           (double)g_eskf.last_baro_nis_,
           (double)g_eskf.last_mag_nis_,
           (unsigned long)g_eskf.mag_total_accepts_,
           (unsigned long)(g_eskf.mag_total_accepts_ + g_eskf.mag_total_rejects_),
           g_eskf.last_zupt_active_ ? 'Y' : 'N',
           (double)g_eskf.last_zupt_nis_,
           g_eskf.has_origin_ ? 'Y' : 'N',
           (double)g_eskf.last_gps_pos_nis_,
           (double)mdiv_deg,
           (unsigned long)snap.baro_read_count);
}
