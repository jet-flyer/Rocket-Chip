// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// ICM-20948 + AK09916 (bypass on the external bus).
// Prior Art: DS-000189; AKD09916; ArduPilot Invensensev2 bypass.

#ifndef ROCKETCHIP_ICM20948_H
#define ROCKETCHIP_ICM20948_H

#include <stdint.h>
#include <stdbool.h>
#include "rocketchip/i2c_strap.h"

constexpr uint8_t kIcm20948AddrDefault = kI2cAddrIcm20948;
constexpr uint8_t kIcm20948AddrAlt     = kI2cAddrIcm20948Alt;
constexpr uint8_t kIcm20948WhoAmI      = 0xEA;
constexpr uint8_t kAk09916WhoAmI       = 0x09;
// ACCEL_XOUT_H..TEMP_OUT_L burst (accel, gyro, temp).
constexpr uint8_t kIcm20948ImuBurstBytes = 14;
// Longest transfer the driver makes: address + register, repeated-start
// address, then the burst. Sizes board::kImuI2cTimeoutUs.
constexpr uint8_t kIcm20948LongestXferBytes =
    static_cast<uint8_t>(3U + kIcm20948ImuBurstBytes);

typedef enum {
    ICM20948_ACCEL_FS_2G  = 0,
    ICM20948_ACCEL_FS_4G  = 1,
    ICM20948_ACCEL_FS_8G  = 2,
    ICM20948_ACCEL_FS_16G = 3,
} icm20948_accel_fs_t;

typedef enum {
    ICM20948_GYRO_FS_250DPS  = 0,
    ICM20948_GYRO_FS_500DPS  = 1,
    ICM20948_GYRO_FS_1000DPS = 2,
    ICM20948_GYRO_FS_2000DPS = 3,
} icm20948_gyro_fs_t;

typedef struct {
    float x;
    float y;
    float z;
} icm20948_vec3_t;

typedef struct {
    icm20948_vec3_t accel;
    icm20948_vec3_t gyro;
    icm20948_vec3_t mag;
    float temperature_c;
    bool accel_valid;
    bool gyro_valid;
    bool mag_valid;
} icm20948_data_t;

typedef struct {
    uint8_t addr;
    bool initialized;
    bool mag_initialized;
    icm20948_accel_fs_t accel_fs;
    icm20948_gyro_fs_t gyro_fs;
    float accel_scale;
    float gyro_scale;
    float mag_scale;
    uint8_t current_bank;
} icm20948_t;

bool icm20948_init(icm20948_t* dev, uint8_t addr);
bool icm20948_ready(icm20948_t* dev);
// CLKSEL + sensors on + bypass. No DEVICE_RESET (STEMMA has no nRESET).
bool icm20948_ensure_awake(icm20948_t* dev);
// Core 1 re-init after a bus fault (plan section 4 gap 1): WHO_AM_I, wake,
// the pack's full scale (scale loaded from the chip), bypass and mag mode.
// Keeps addr and the init flags. No DEVICE_RESET, no AK09916 soft reset.
// A chip that does not ACK fails on the first transfers, with no sleeps.
bool icm20948_reinit(icm20948_t* dev);
bool icm20948_read(icm20948_t* dev, icm20948_data_t* data);
bool icm20948_read_config_registers(icm20948_t* dev, uint8_t* accel_config,
                                    uint8_t* gyro_config1, uint8_t* gyro_smplrt);

// Optional rate/filter/range config, selected by the app. The flight path
// never calls it: icm20948_init keeps ±4 g / 500 dps and the POR rate and
// DLPF (GYRO_CONFIG_1 / ACCEL_CONFIG reset 0x01: DLPF on, cfg 0, 1125 Hz).
// icm20948_ensure_awake restores the flight FS; config apps re-apply.
typedef struct {
    icm20948_accel_fs_t accel_fs;
    icm20948_gyro_fs_t gyro_fs;
    bool gyro_dlpf_enable;
    uint8_t gyro_dlpfcfg;       // 0-7, DS-000189 Table 16
    bool accel_dlpf_enable;
    uint8_t accel_dlpfcfg;      // 0-7, DS-000189 Table 18
    uint8_t gyro_smplrt_div;    // ODR = 1125 / (1 + div) Hz
    uint16_t accel_smplrt_div;  // 12-bit, ODR = 1125 / (1 + div) Hz
} icm20948_config_t;

typedef struct {
    uint8_t gyro_smplrt_div;
    uint8_t gyro_config1;
    uint8_t accel_smplrt_div1;
    uint8_t accel_smplrt_div2;
    uint8_t accel_config;
} icm20948_config_regs_t;

typedef struct {
    int16_t accel[3];
    int16_t gyro[3];
    int16_t temp;
} icm20948_raw_t;

// Writes and reads back every field (and RAW_DATA_0_RDY_EN); scales follow
// the chip. False if any field is out of range or does not read back.
bool icm20948_apply_config(icm20948_t* dev, const icm20948_config_t* cfg);
bool icm20948_read_config(icm20948_t* dev, icm20948_config_regs_t* regs);
// INT_STATUS_1 RAW_DATA_0_RDY (read clears): 1 new sample, 0 none, -1 bus error.
int icm20948_data_ready(icm20948_t* dev);
// WHO_AM_I (bank 0, 0x00; expect kIcm20948WhoAmI) without init, for bring-up.
bool icm20948_read_who_am_i(uint8_t addr, uint8_t* who);
// Raw accel/gyro/temp counts in one burst; no mag, no scaling.
bool icm20948_read_raw(icm20948_t* dev, icm20948_raw_t* raw);

#endif
