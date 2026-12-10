// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Hand-written. The one door to the generated Prox machine. Plain C, no QP types, so C++ callers do not include the
// generated headers. One call runs one event: it builds the machine on the stack, seeds it to the leaf the caller
// names (entry actions of that leaf do not run), dispatches, and reports where it ended. No state is kept between
// calls (MacSession is the single source of truth). No heap, no recursion.
#ifndef PROX_RUN_H_
#define PROX_RUN_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PROX_EFFECT_CAP 12U

// The 18 leaf states of the chart (211.0-B-6 Tables 6-2 and 6-4). The order is the generated enum order.
typedef enum ProxLeaf {
  PROX_LEAF_S1,
  PROX_LEAF_S2,
  PROX_LEAF_S11,
  PROX_LEAF_S12,
  PROX_LEAF_S13,
  PROX_LEAF_S14,
  PROX_LEAF_S36,
  PROX_LEAF_S50,
  PROX_LEAF_S51,
  PROX_LEAF_S52,
  PROX_LEAF_S54,
  PROX_LEAF_S55,
  PROX_LEAF_S56,
  PROX_LEAF_S58,
  PROX_LEAF_S60,
  PROX_LEAF_S61,
  PROX_LEAF_S62,
  PROX_LEAF_S80,
  PROX_LEAF_COUNT
} ProxLeaf;

// The events the adapter may dispatch. Each maps to one generated signal.
typedef enum ProxEvent {
  PROX_EV_LOCAL_COMM_CHANGE,          // E62, E63, PA2
  PROX_EV_RECEIVE_COMM_CHANGE,        // E69
  PROX_EV_NO_FRAMES_PENDING,          // E39, E42, E53, E55, E56, E65, E66
  PROX_EV_WT_TIMEOUT_TAIL_IDLE,       // E43, E67
  PROX_EV_VALID_FRAME,                // E37, E46, E68
  PROX_EV_COMM_CHANGE_LIFETIME_EXPIRES,  // PA1_S80
  PROX_EV_WT_TIMEOUT_ACQUISITION_IDLE,   // E41: S52 to S50, where the E64 entry action runs
  PROX_EV_CARRIER_LOCK_TRUE,             // E47: S62 to S61
  PROX_EV_TOKEN_PASS_ATTEMPTS_EXCEEDED,  // E83, PA4
  PROX_EV_CARRIER_LOSS_TIMER_EXPIRES,    // E85
  PROX_EV_WT_TIMEOUT_RECONNECT_WAIT,     // E84
  PROX_EV_COUNT
} ProxEvent;

typedef struct ProxRunResult {
  ProxLeaf leaf_after;
  bool refused;  // PA2 reply was given
  uint8_t effect_n;
  uint8_t effects_lost;
  const char *effects[PROX_EFFECT_CAP];  // mechanical effects the hooks asked for, in order
  uint8_t hook_n;
  const char *hooks[PROX_EFFECT_CAP];  // hook names, in call order
} ProxRunResult;

// mac: starcom::ccsds::MacSession * (read and written by the hooks). request: starcom::ccsds::MacCommValue const *
// carried by the event, or NULL. Returns leaf_after (also in out).
ProxLeaf prox_run(ProxLeaf from, ProxEvent ev, void *mac, void const *request, ProxRunResult *out);

#ifdef __cplusplus
}
#endif

#endif  // PROX_RUN_H_
