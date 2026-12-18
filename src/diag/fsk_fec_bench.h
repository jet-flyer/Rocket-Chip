// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Stage 4b (S6 Book FEC Bench): DEV_MODE-only non-blocking two-board RF
// burst bench comparing Uncoded (32k), 211.2-B-3 §3.4.3 K=7 r=1/2 (64k),
// and §3.4.4-3.4.5 LDPC(2048,1024) + CSM + PN (64k) over real SX1276 FSK RF
// at <= 2 dBm with manual RegLna attenuation steps on Station.
// Never compiled into field builds (ROCKETCHIP_DEV_MODE=OFF -> 0 bytes).

#ifndef ROCKETCHIP_DIAG_FSK_FEC_BENCH_H
#define ROCKETCHIP_DIAG_FSK_FEC_BENCH_H

#include <cstdint>

struct Sx1276Fsk;

#if defined(ROCKETCHIP_DEV_MODE)

// Modes: 0=uncoded 32k, 1=K=7 r=1/2 64k, 2=LDPC(2048,1024) 64k.
// LNA steps (Station RX only): 0=AutoAGC, 1=G4, 2=G5+boost, 3=G5, 4=G6+boost, 5=G6.
bool fsk_fec_bench_start(uint8_t mode, uint8_t lna_step);
bool fsk_fec_bench_active();
void fsk_fec_bench_tick(Sx1276Fsk* fsk);

#endif  // ROCKETCHIP_DEV_MODE

#endif  // ROCKETCHIP_DIAG_FSK_FEC_BENCH_H
