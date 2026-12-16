// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Baseline link counters. The bearer calls these. LoRa does that today.
// A later FSK bearer calls the same functions.
// CLI `t` prints one line. scripts/baseline_lora.py parses that line.
//
// 133.0-B-2 §4.1.3.4.3.4: Packet Sequence Count is continuous modulo 16384.
#ifndef ROCKETCHIP_DIAG_LINK_BASELINE_H
#define ROCKETCHIP_DIAG_LINK_BASELINE_H

#include <stddef.h>
#include <stdint.h>

namespace rc::starcom_adapt {
struct ProxLinkSession;
}

// 14-bit mask. Same modulus as prox_link_session.h kSpaceSeqMask.
constexpr uint16_t kLinkSeqMask = 0x3FFFu;

// Directional air APIDs: nav 0x001, diag 0x002, cmd 0x003, ack 0x006 (prox_link_session.h).
constexpr uint8_t kLinkSeqLanes = 4;

// Missed counts strictly between two accepted sequence counts.
// A repeat misses 0. A step of 1 misses 0.
// 16383 then 0 misses 0. 16383 then 1 misses 1.
uint16_t link_seq_missing(uint16_t prev, uint16_t cur);

struct LinkBaselineCounters {
    uint32_t delivered;
    uint32_t missing;
    uint32_t crc_fail;
    uint32_t air_ms;
    uint32_t air_bytes;
    uint32_t asm_miss;
    uint32_t rx_win_miss;
    uint32_t turn_count;
    uint32_t turn_last_us;
    uint32_t turn_max_us;
    uint64_t turn_sum_us;
};

extern LinkBaselineCounters g_linkBaseline;

void link_baseline_reset(void);
void link_baseline_note_delivered(void);
void link_baseline_note_crc_fail(void);
// Per APID. The first count on a lane opens it and adds no gap.
void link_baseline_note_seq(uint16_t apid, uint16_t seq);
// add_us is on-air time of one finished transmission. 1000 us = 1 ms.
// bytes is the modem payload length of that transmission.
void link_baseline_note_air(uint32_t add_us, uint32_t bytes);
void link_baseline_note_asm_miss(void);
void link_baseline_rx_window_begin(uint64_t now_us);
void link_baseline_rx_window_frame(uint64_t now_us);
void link_baseline_rx_window_end(void);

// One line, no newline.
// copp_rtx is the COP-P resend count.
// copp_sync_loss is Annex D item 8 (SE4). It is not a resend.
// plcw_tx is the PLCW count since process start (R-63 bench log). It is last, so the
// older keys keep their positions.
size_t link_baseline_format(char* buf, size_t n, uint32_t copp_rtx,
                            uint32_t copp_sync_loss, uint32_t plcw_tx);
size_t link_baseline_ext_format(char* buf, size_t n);
// Counts are p.copp. The no-arg form is this board's pump.
void link_baseline_dump(rc::starcom_adapt::ProxLinkSession const& p);
void link_baseline_dump(void);

#endif  // ROCKETCHIP_DIAG_LINK_BASELINE_H
