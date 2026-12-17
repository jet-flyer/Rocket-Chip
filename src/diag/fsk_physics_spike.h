// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Temporary Stage 0.5C DEV_MODE Continuous FSK Physics Spike.
// Non-blocking DMA-backed PIO1 TX/RX polled at 100 Hz from AO_Radio so QV AOs
// never starve. Removed in Stage 2c.

#ifndef ROCKETCHIP_DIAG_FSK_PHYSICS_SPIKE_H
#define ROCKETCHIP_DIAG_FSK_PHYSICS_SPIKE_H

#include <cstdint>

namespace rc {

#if defined(ROCKETCHIP_DEV_MODE)

// Configure SX1276 + PIO1 + DMA and start continuous FSK TX or RX asynchronously.
// Returns true while running asynchronously; false if refused/invalid.
bool fsk_spike_start(uint8_t cs_pin, const char* cmd_line);

// True while async TX, RX, or hex dump is still in progress.
bool fsk_spike_active();

// 100 Hz poll called by dio_bench_pending_tick(). Returns true on the tick
// when the operation completes (caller should then restore LoRa RX).
bool fsk_spike_tick();

#endif  // ROCKETCHIP_DEV_MODE

}  // namespace rc

#endif  // ROCKETCHIP_DIAG_FSK_PHYSICS_SPIKE_H
