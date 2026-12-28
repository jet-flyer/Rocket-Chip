// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Hardware-agnostic Core 1 -> Core 0 lock-free SPSC raw sensor sample rings.
//
// Zero IMU/baro/mag driver dependencies: any IMU (ICM-20948, ICM-42688,
// BMI088, etc.) produces RawImuSample; AO_Logger consumes from this ring
// without ever knowing which sensor chip is fitted.
//
// Zero heap, zero locks, power-of-2 capacity, C++20 acquire/release atomics.

#ifndef ROCKETCHIP_CORE1_RAW_SAMPLE_RING_H
#define ROCKETCHIP_CORE1_RAW_SAMPLE_RING_H

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace rc::core1 {

// Quality bitmask matching SEDS APID 0x011 LogImuBatchTm::imu_quality.
inline constexpr uint8_t kRawQualityFifoOverflow = 0x01U;
inline constexpr uint8_t kRawQualityI2cGap       = 0x02U;
inline constexpr uint8_t kRawQualityAccelClip    = 0x04U;
inline constexpr uint8_t kRawQualityGyroClip     = 0x08U;

inline constexpr int16_t kInt16ClipMax = 32767;
inline constexpr int16_t kInt16ClipMin = -32768;

// Generic hardware-agnostic raw IMU sample (32 B, 8-byte aligned).
struct RawImuSample {
    uint64_t timestamp_us = 0U;
    uint16_t sample_seq = 0U;
    uint8_t  delta_ticks = 1U;
    uint8_t  quality = 0U;
    int16_t  accel[3] = {0, 0, 0};
    int16_t  gyro[3] = {0, 0, 0};
    int16_t  temp_raw = 0;
};

// Generic hardware-agnostic compensated barometer sample (16 B).
struct RawBaroSample {
    uint64_t timestamp_us = 0U;
    float    pressure_pa = 0.0F;
    float    temp_c = 0.0F;
};

// Generic hardware-agnostic raw magnetometer sample (16 B).
struct RawMagSample {
    uint64_t timestamp_us = 0U;
    int16_t  mag[3] = {0, 0, 0};
    uint16_t reserved = 0U;
};

inline constexpr uint8_t raw_imu_clip_flags(const int16_t accel[3],
                                            const int16_t gyro[3]) noexcept {
    uint8_t flags = 0U;
    for (size_t i = 0U; i < 3U; ++i) {
        if ((accel[i] == kInt16ClipMax) || (accel[i] == kInt16ClipMin)) {
            flags = static_cast<uint8_t>(flags | kRawQualityAccelClip);
        }
        if ((gyro[i] == kInt16ClipMax) || (gyro[i] == kInt16ClipMin)) {
            flags = static_cast<uint8_t>(flags | kRawQualityGyroClip);
        }
    }
    return flags;
}

// Lock-free Single-Producer Single-Consumer ring (Core 1 pushes, Core 0 pops).
// Capacity must be a power of 2; holds Capacity - 1 items cleanly without
// distinguishing full/empty via a separate count atomic.
template <typename T, size_t Capacity>
class RawSampleRing {
public:
    static_assert(Capacity >= 2U, "Capacity must be >= 2");
    static_assert((Capacity & (Capacity - 1U)) == 0U,
                  "Capacity must be a power of two");

    static constexpr size_t kMask = Capacity - 1U;
    static constexpr size_t kUsableCapacity = Capacity - 1U;

    void reset() noexcept {
        head_.store(0U, std::memory_order_relaxed);
        tail_.store(0U, std::memory_order_relaxed);
        drops_.store(0U, std::memory_order_relaxed);
    }

    // Producer (Core 1): non-blocking push. Returns false and increments drops on full.
    // Stage 2B: pinned to SRAM (.time_critical.core1) so COMDAT deduplication
    // with Core 0 TUs never leaves Core 1's push() in XIP flash.
#ifndef ROCKETCHIP_HOST_TEST
    __attribute__((section(".time_critical.core1")))
#endif
    bool push(const T& item) noexcept {
        const uint32_t h = head_.load(std::memory_order_relaxed);
        const uint32_t next_h = (h + 1U) & static_cast<uint32_t>(kMask);
        const uint32_t t = tail_.load(std::memory_order_acquire);
        if (next_h == t) {
            drops_.fetch_add(1U, std::memory_order_relaxed);
            return false;
        }
        buf_[h] = item;
        head_.store(next_h, std::memory_order_release);
        return true;
    }

    // Consumer (Core 0): non-blocking pop. Returns false when empty.
    bool pop(T* out) noexcept {
        if (out == nullptr) {
            return false;
        }
        const uint32_t t = tail_.load(std::memory_order_relaxed);
        const uint32_t h = head_.load(std::memory_order_acquire);
        if (t == h) {
            return false;
        }
        *out = buf_[t];
        tail_.store((t + 1U) & static_cast<uint32_t>(kMask),
                    std::memory_order_release);
        return true;
    }

    uint32_t size() const noexcept {
        const uint32_t h = head_.load(std::memory_order_acquire);
        const uint32_t t = tail_.load(std::memory_order_acquire);
        return (h - t) & static_cast<uint32_t>(kMask);
    }

    bool empty() const noexcept { return size() == 0U; }
    uint32_t drops() const noexcept { return drops_.load(std::memory_order_relaxed); }

private:
    std::array<T, Capacity> buf_{};
    std::atomic<uint32_t> head_{0U};
    std::atomic<uint32_t> tail_{0U};
    std::atomic<uint32_t> drops_{0U};
};

// Sized for ~4.6 KiB total SRAM:
//   128 x 32 B = 4,096 B (~560 ms at 225 Hz IMU)
//    16 x 16 B =   256 B (~500 ms at 32 Hz Baro)
//    16 x 16 B =   256 B (~160 ms at 100 Hz Mag)
inline constexpr size_t kRawImuRingCap  = 128U;
inline constexpr size_t kRawBaroRingCap = 16U;
inline constexpr size_t kRawMagRingCap  = 16U;

using RawImuRing  = RawSampleRing<RawImuSample, kRawImuRingCap>;
using RawBaroRing = RawSampleRing<RawBaroSample, kRawBaroRingCap>;
using RawMagRing  = RawSampleRing<RawMagSample, kRawMagRingCap>;

}  // namespace rc::core1

#endif  // ROCKETCHIP_CORE1_RAW_SAMPLE_RING_H
