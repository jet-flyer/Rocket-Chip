// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
//
// STARS-expected FlightLoggerImpl header (private to rc_logger_hsm).

#ifndef ROCKETCHIP_LOGGING_FLIGHT_LOGGER_IMPL_H
#define ROCKETCHIP_LOGGING_FLIGHT_LOGGER_IMPL_H

#include <stdbool.h>
#include <stddef.h>

#include "logger_hsm_run.h"
#include "qp_port.h"

typedef struct FlightLoggerImpl {
    const LoggerHsmHooks* hooks;
    void* ctx;
    QActive* active;
} FlightLoggerImpl;

static inline void FlightLoggerImpl_set_qactive(FlightLoggerImpl* self, QActive* active) {
    if (self != NULL) {
        self->active = active;
    }
}

#define RC_LOG_CALL_VOID(name) \
    do { \
        if ((self != NULL) && (self->hooks != NULL) && (self->hooks->name != NULL)) { \
            self->hooks->name(self->ctx); \
        } \
    } while (0)

#define RC_LOG_CALL_BOOL(name) \
    (((self != NULL) && (self->hooks != NULL) && (self->hooks->name != NULL)) \
         ? self->hooks->name(self->ctx) : false)

static inline void FlightLoggerImpl_on_enter_idle(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(on_enter_idle); }
static inline void FlightLoggerImpl_on_enter_armed(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(on_enter_armed); }
static inline void FlightLoggerImpl_on_exit_armed(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(on_exit_armed); }
static inline void FlightLoggerImpl_on_enter_logging(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(on_enter_logging); }
static inline void FlightLoggerImpl_on_exit_logging(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(on_exit_logging); }
static inline void FlightLoggerImpl_on_enter_stopped(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(on_enter_stopped); }
static inline void FlightLoggerImpl_on_enter_full(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(on_enter_full); }

static inline bool FlightLoggerImpl_guard_has_space(FlightLoggerImpl* self) { return RC_LOG_CALL_BOOL(guard_has_space); }
static inline bool FlightLoggerImpl_guard_storage_full(FlightLoggerImpl* self) { return RC_LOG_CALL_BOOL(guard_storage_full); }
static inline bool FlightLoggerImpl_guard_can_erase(FlightLoggerImpl* self) { return RC_LOG_CALL_BOOL(guard_can_erase); }
static inline bool FlightLoggerImpl_guard_post_landing_elapsed(FlightLoggerImpl* self) { return RC_LOG_CALL_BOOL(guard_post_landing_elapsed); }

static inline void FlightLoggerImpl_act_prepare_armed(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(act_prepare_armed); }
static inline void FlightLoggerImpl_act_mark_full(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(act_mark_full); }
static inline void FlightLoggerImpl_act_open_manual_session(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(act_open_manual_session); }
static inline void FlightLoggerImpl_act_open_recovery_session(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(act_open_recovery_session); }
static inline void FlightLoggerImpl_act_begin_erase(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(act_begin_erase); }
static inline void FlightLoggerImpl_act_open_triggered_session(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(act_open_triggered_session); }
static inline void FlightLoggerImpl_act_discard_pretrigger(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(act_discard_pretrigger); }
static inline void FlightLoggerImpl_act_start_post_landing(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(act_start_post_landing); }
static inline void FlightLoggerImpl_act_close_stopped(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(act_close_stopped); }
static inline void FlightLoggerImpl_act_close_full(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(act_close_full); }
static inline void FlightLoggerImpl_act_reset_idle(FlightLoggerImpl* self) { RC_LOG_CALL_VOID(act_reset_idle); }

#undef RC_LOG_CALL_VOID
#undef RC_LOG_CALL_BOOL

#endif  // ROCKETCHIP_LOGGING_FLIGHT_LOGGER_IMPL_H
