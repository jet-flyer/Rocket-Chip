// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//============================================================================
// Core 1 Sensor Loop — Public Interface
//
// Entry point for Core 1: high-rate sensor sampling (~1kHz IMU, ~31Hz baro,
// GPS poll; each GPS backend owns its cadence). Publishes via seqlock.
//============================================================================
#ifndef ROCKETCHIP_SENSOR_CORE1_H
#define ROCKETCHIP_SENSOR_CORE1_H

#include <stdint.h>
#include <atomic>

#include "core1/raw_sample_ring.h"
#include "rocketchip/shared_state.h"  // cross-core init flags, GPS, seqlock (OPT-IVP-02)

// ============================================================================
// Core 1 Entry Point
// ============================================================================

// Launch target for multicore_launch_core1(). Installs SRAM vector table,
// locks ACCESSCTRL.xip_main/xip_qmi against Core 1 XIP fetches, sets up MPU
// stack guard, signals g_core1LockoutReady, waits for sensor phase signal,
// then enters the sensor loop (never returns).
void core1_entry();

// Best-GPS diagnostic snapshot. Single writer: core1_update_best_gps_fix().
// Readers must use core1_read_best_gps_fix() (seqlock-protected snapshot).
// g_bestGpsValid may also be cleared by station_fault_inject.cpp (DEV_MODE).
struct best_gps_fix_t {
    int32_t lat_1e7;
    int32_t lon_1e7;
    float alt_msl_m;
    float hdop;
    uint8_t satellites;
    uint8_t fix_type;
};

extern std::atomic<bool> g_bestGpsValid;

// Copy a tear-free snapshot of the best GPS fix into *out.
// Returns true iff a valid, consistent snapshot was read.
bool core1_read_best_gps_fix(best_gps_fix_t* out);

// I2C PA1010D snapshot when UART is the flight GPS. Not fused.
struct i2c_gps_sidecar_t {
    int32_t lat_1e7;
    int32_t lon_1e7;
    float alt_msl_m;
    float hdop;
    uint32_t read_count;
    uint32_t error_count;
    uint8_t fix_type;
    uint8_t satellites;
    bool valid;
};
extern i2c_gps_sidecar_t g_i2cGpsSidecar;

// Gravity-floor rejects (all-zero IMU data), not I2C NACKs. Seqlock
// imu_error_count is bus failures only.
uint32_t core1_imu_zero_reject_count();

// IMU re-init attempts by the Core 1 recover policy
// (core1/imu_recover_policy.h): stuck lines or many failed reads in a row.
uint32_t core1_imu_reinit_count();

// Hardware-agnostic Core 1 -> Core 0 raw sensor SPSC rings (~4 KiB SRAM).
extern rc::core1::RawImuRing  g_rawImuRing;
extern rc::core1::RawBaroRing g_rawBaroRing;
extern rc::core1::RawMagRing  g_rawMagRing;

// Hardware IMU FIFO & clip diagnostics (for APID 0x014 LogStatusTm).
bool core1_imu_fifo_active();
uint32_t core1_fifo_overflow_count();
void core1_imu_overrange_counts(uint32_t* accel_out, uint32_t* gyro_out);

// Update best-fix diagnostic when satellite count or HDOP improves.
// Shared by vehicle Core 1 sensor loop and station idle-bridge tick
// (Stage 16C IVP-141) so both roles maintain one authoritative
// implementation. Safe to call with invalid fix — no-op in that case.
void core1_update_best_gps_fix(const shared_sensor_data_t* localData);

// Poll the bound GPS transport into seqlock-shaped fields in localData.
// Rate-limited by *lastGpsReadUs (caller debounce). Vehicle Core 1 and
// station idle-bridge share this body. I2C settle/cadence live in the
// GPS backend, not here. May increment gps_error_count and request a
// Core-0 UART reinit after 10 s of UART staleness. Caller seqlock_writes
// localData after return.
void core1_read_gps(shared_sensor_data_t* localData,
                    uint32_t* lastGpsReadUs);

// Station I2C GPS. Copies the latest PA1010D sample. Does not touch
// the bus — gps_pa1010d_service() owns the transfer.
// count_read true: same counters as core1_read_gps (10 Hz tick).
// count_read false: refresh position only (read just finished).
void core1_accept_i2c_gps(shared_sensor_data_t* localData, bool countRead);

#endif // ROCKETCHIP_SENSOR_CORE1_H
