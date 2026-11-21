// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
// Sustained-acceleration trigger on raw accel counts: |a| above a threshold
// for at least hold_us of continuous samples. Board-independent; no SDK.
// Thresholds are set by the caller (one config place).

#ifndef ROCKETCHIP_LAUNCH_TRIGGER_H
#define ROCKETCHIP_LAUNCH_TRIGGER_H

#include <stdint.h>

namespace rc::spl {

struct AccelTriggerConfig {
    uint32_t threshold_counts;  // |a| threshold in raw accel counts
    uint32_t hold_us;           // continuous time above threshold
    uint32_t max_gap_us;        // a longer sample gap restarts the hold
};

class AccelTrigger {
public:
    explicit AccelTrigger(const AccelTriggerConfig& cfg)
        : thresholdSq_(static_cast<uint64_t>(cfg.threshold_counts) * cfg.threshold_counts),
          holdUs_(cfg.hold_us),
          maxGapUs_(cfg.max_gap_us) {}

    void reset() {
        above_ = false;
        haveLast_ = false;
    }

    // Feeds one sample; true once above for longer than hold_us (stays true while above).
    bool update(int16_t ax, int16_t ay, int16_t az, uint32_t t_us) {
        if (haveLast_ && (t_us - lastUs_) > maxGapUs_) {
            above_ = false;
        }
        haveLast_ = true;
        lastUs_ = t_us;
        const int64_t x = ax;
        const int64_t y = ay;
        const int64_t z = az;
        const uint64_t magSq = static_cast<uint64_t>(x * x + y * y + z * z);
        if (magSq <= thresholdSq_) {
            above_ = false;
            return false;
        }
        if (!above_) {
            above_ = true;
            sinceUs_ = t_us;
        }
        return (t_us - sinceUs_) > holdUs_;
    }

    uint32_t above_since_us() const { return sinceUs_; }

private:
    uint64_t thresholdSq_;
    uint32_t holdUs_;
    uint32_t maxGapUs_;
    bool     above_ = false;
    bool     haveLast_ = false;
    uint32_t sinceUs_ = 0;
    uint32_t lastUs_ = 0;
};

} // namespace rc::spl

#endif // ROCKETCHIP_LAUNCH_TRIGGER_H
