// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Rocket Chip Project
//
// Opaque C facade over STARS-generated FlightLogger HSM
// (tools/stars_logger/FlightLogger.plantuml). Keeps FlightLogger.h and
// StatechartSignals.h private to rc_logger_hsm so signal enums never collide
// with prox_gen/ or radio_gen/.

#ifndef ROCKETCHIP_LOGGING_LOGGER_HSM_RUN_H
#define ROCKETCHIP_LOGGING_LOGGER_HSM_RUN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum LoggerHsmState {
    LOGGER_HSM_IDLE = 0,
    LOGGER_HSM_ARMED,
    LOGGER_HSM_LOGGING,
    LOGGER_HSM_STOPPED,
    LOGGER_HSM_FULL,
    LOGGER_HSM_STATE_COUNT
} LoggerHsmState;

typedef enum LoggerHsmEvent {
    LOGGER_HSM_EV_ARM = 0,
    LOGGER_HSM_EV_DISARM,
    LOGGER_HSM_EV_ERASE_REQ,
    LOGGER_HSM_EV_LANDED,
    LOGGER_HSM_EV_MANUAL_START,
    LOGGER_HSM_EV_MEDIA_FULL,
    LOGGER_HSM_EV_RECOVERY_START,
    LOGGER_HSM_EV_RESET_IDLE,
    LOGGER_HSM_EV_STOP_REQ,
    LOGGER_HSM_EV_TICK,
    LOGGER_HSM_EV_TRIGGER,
    LOGGER_HSM_EV_COUNT
} LoggerHsmEvent;

typedef struct LoggerHsmHooks {
    void (*on_enter_idle)(void* ctx);
    void (*on_enter_armed)(void* ctx);
    void (*on_exit_armed)(void* ctx);
    void (*on_enter_logging)(void* ctx);
    void (*on_exit_logging)(void* ctx);
    void (*on_enter_stopped)(void* ctx);
    void (*on_enter_full)(void* ctx);

    bool (*guard_has_space)(void* ctx);
    bool (*guard_storage_full)(void* ctx);
    bool (*guard_can_erase)(void* ctx);
    bool (*guard_post_landing_elapsed)(void* ctx);

    void (*act_prepare_armed)(void* ctx);
    void (*act_mark_full)(void* ctx);
    void (*act_open_manual_session)(void* ctx);
    void (*act_open_recovery_session)(void* ctx);
    void (*act_begin_erase)(void* ctx);
    void (*act_open_triggered_session)(void* ctx);
    void (*act_discard_pretrigger)(void* ctx);
    void (*act_start_post_landing)(void* ctx);
    void (*act_close_stopped)(void* ctx);
    void (*act_close_full)(void* ctx);
    void (*act_reset_idle)(void* ctx);
} LoggerHsmHooks;

typedef struct LoggerHsmHandle {
    uint64_t opaque[24];
} LoggerHsmHandle;

void logger_hsm_init(LoggerHsmHandle* h, const LoggerHsmHooks* hooks, void* ctx);
void logger_hsm_seed_state(LoggerHsmHandle* h, LoggerHsmState leaf);
LoggerHsmState logger_hsm_dispatch(LoggerHsmHandle* h, LoggerHsmEvent ev);
LoggerHsmState logger_hsm_state(const LoggerHsmHandle* h);

static inline const char* logger_hsm_state_name(LoggerHsmState s) {
    switch (s) {
    case LOGGER_HSM_IDLE:    return "IDLE";
    case LOGGER_HSM_ARMED:   return "ARMED";
    case LOGGER_HSM_LOGGING: return "LOGGING";
    case LOGGER_HSM_STOPPED: return "STOPPED";
    case LOGGER_HSM_FULL:    return "FULL";
    default:                 return "?";
    }
}

#ifdef __cplusplus
}
#endif

#endif  // ROCKETCHIP_LOGGING_LOGGER_HSM_RUN_H
