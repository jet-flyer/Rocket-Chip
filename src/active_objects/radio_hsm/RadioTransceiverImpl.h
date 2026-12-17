// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// STARS-expected RadioTransceiverImpl header (private to rc_radio_hsm).

#ifndef ROCKETCHIP_AO_RADIO_TRANSCEIVER_IMPL_H
#define ROCKETCHIP_AO_RADIO_TRANSCEIVER_IMPL_H

#include <stdbool.h>
#include <stddef.h>

#include "qp_port.h"
#include "radio_hsm_run.h"

typedef struct RadioTransceiverImpl {
    const RadioHsmHooks* hooks;
    void* ctx;
    QActive* active;
} RadioTransceiverImpl;

static inline void RadioTransceiverImpl_set_qactive(RadioTransceiverImpl* self, QActive* active) {
    if (self != NULL) {
        self->active = active;
    }
}

#define RC_RADIO_CALL_VOID(name) \
    do { \
        if ((self != NULL) && (self->hooks != NULL) && (self->hooks->name != NULL)) { \
            self->hooks->name(self->ctx); \
        } \
    } while (0)

#define RC_RADIO_CALL_BOOL(name) \
    (((self != NULL) && (self->hooks != NULL) && (self->hooks->name != NULL)) \
         ? self->hooks->name(self->ctx) : false)

static inline void RadioTransceiverImpl_on_enter_off(RadioTransceiverImpl* self) { RC_RADIO_CALL_VOID(on_enter_off); }
static inline void RadioTransceiverImpl_on_enter_rx(RadioTransceiverImpl* self) { RC_RADIO_CALL_VOID(on_enter_rx); }
static inline void RadioTransceiverImpl_on_exit_rx(RadioTransceiverImpl* self) { RC_RADIO_CALL_VOID(on_exit_rx); }
static inline void RadioTransceiverImpl_on_enter_tx_carrier(RadioTransceiverImpl* self) { RC_RADIO_CALL_VOID(on_enter_tx_carrier); }
static inline void RadioTransceiverImpl_on_exit_tx_carrier(RadioTransceiverImpl* self) { RC_RADIO_CALL_VOID(on_exit_tx_carrier); }
static inline void RadioTransceiverImpl_on_enter_tx_mod(RadioTransceiverImpl* self) { RC_RADIO_CALL_VOID(on_enter_tx_mod); }
static inline void RadioTransceiverImpl_on_exit_tx_mod(RadioTransceiverImpl* self) { RC_RADIO_CALL_VOID(on_exit_tx_mod); }
static inline void RadioTransceiverImpl_on_enter_retune(RadioTransceiverImpl* self) { RC_RADIO_CALL_VOID(on_enter_retune); }

static inline bool RadioTransceiverImpl_guard_initialized(RadioTransceiverImpl* self) { return RC_RADIO_CALL_BOOL(guard_initialized); }
static inline bool RadioTransceiverImpl_guard_can_start_tx(RadioTransceiverImpl* self) { return RC_RADIO_CALL_BOOL(guard_can_start_tx); }
static inline bool RadioTransceiverImpl_guard_want_retune(RadioTransceiverImpl* self) { return RC_RADIO_CALL_BOOL(guard_want_retune); }
static inline bool RadioTransceiverImpl_guard_want_tx_carrier(RadioTransceiverImpl* self) { return RC_RADIO_CALL_BOOL(guard_want_tx_carrier); }
static inline bool RadioTransceiverImpl_guard_want_rx(RadioTransceiverImpl* self) { return RC_RADIO_CALL_BOOL(guard_want_rx); }
static inline bool RadioTransceiverImpl_guard_want_off(RadioTransceiverImpl* self) { return RC_RADIO_CALL_BOOL(guard_want_off); }
static inline bool RadioTransceiverImpl_guard_has_held_tx_ready(RadioTransceiverImpl* self) { return RC_RADIO_CALL_BOOL(guard_has_held_tx_ready); }
static inline bool RadioTransceiverImpl_guard_rx_tick_started_tx(RadioTransceiverImpl* self) { return RC_RADIO_CALL_BOOL(guard_rx_tick_started_tx); }
static inline bool RadioTransceiverImpl_guard_want_tx_mod_start(RadioTransceiverImpl* self) { return RC_RADIO_CALL_BOOL(guard_want_tx_mod_start); }
static inline bool RadioTransceiverImpl_guard_tx_hard_fault(RadioTransceiverImpl* self) { return RC_RADIO_CALL_BOOL(guard_tx_hard_fault); }
static inline bool RadioTransceiverImpl_guard_tx_done_need_retune(RadioTransceiverImpl* self) { return RC_RADIO_CALL_BOOL(guard_tx_done_need_retune); }
static inline bool RadioTransceiverImpl_guard_tx_done_want_carrier(RadioTransceiverImpl* self) { return RC_RADIO_CALL_BOOL(guard_tx_done_want_carrier); }
static inline bool RadioTransceiverImpl_guard_tx_done_want_rx(RadioTransceiverImpl* self) { return RC_RADIO_CALL_BOOL(guard_tx_done_want_rx); }
static inline bool RadioTransceiverImpl_guard_tx_done_want_off(RadioTransceiverImpl* self) { return RC_RADIO_CALL_BOOL(guard_tx_done_want_off); }

static inline void RadioTransceiverImpl_act_hold_tx(RadioTransceiverImpl* self) { RC_RADIO_CALL_VOID(act_hold_tx); }
static inline void RadioTransceiverImpl_act_start_tx(RadioTransceiverImpl* self) { RC_RADIO_CALL_VOID(act_start_tx); }
static inline void RadioTransceiverImpl_act_start_held_tx(RadioTransceiverImpl* self) { RC_RADIO_CALL_VOID(act_start_held_tx); }
static inline void RadioTransceiverImpl_act_start_tx_from_carrier(RadioTransceiverImpl* self) { RC_RADIO_CALL_VOID(act_start_tx_from_carrier); }
static inline void RadioTransceiverImpl_act_handle_tx_fault(RadioTransceiverImpl* self) { RC_RADIO_CALL_VOID(act_handle_tx_fault); }

#undef RC_RADIO_CALL_VOID
#undef RC_RADIO_CALL_BOOL

#endif  // ROCKETCHIP_AO_RADIO_TRANSCEIVER_IMPL_H
