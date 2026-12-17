// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Facade over STARS-generated RadioTransceiver (CCSDS 211.1-B-4 Tables 3-2 & 3-3).
// Keeps RadioTransceiver.h and StatechartSignals.h private to rc_radio_hsm.

#ifndef ROCKETCHIP_AO_RADIO_HSM_RUN_H
#define ROCKETCHIP_AO_RADIO_HSM_RUN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum RadioHsmState {
    RADIO_HSM_OFF = 0,
    RADIO_HSM_RX_LISTENING,
    RADIO_HSM_TX_CARRIER_ONLY,
    RADIO_HSM_TX_MODULATED,
    RADIO_HSM_RETUNE,
    RADIO_HSM_STATE_COUNT
} RadioHsmState;

typedef enum RadioHsmEvent {
    RADIO_HSM_EV_CONTROLS = 0,
    RADIO_HSM_EV_TX_REQ,
    RADIO_HSM_EV_CONFIG_REQ,
    RADIO_HSM_EV_RETUNE_DONE,
    RADIO_HSM_EV_TICK,
    RADIO_HSM_EV_COUNT
} RadioHsmEvent;

typedef struct RadioHsmHooks {
    void (*on_enter_off)(void* ctx);
    void (*on_enter_rx)(void* ctx);
    void (*on_exit_rx)(void* ctx);
    void (*on_enter_tx_carrier)(void* ctx);
    void (*on_exit_tx_carrier)(void* ctx);
    void (*on_enter_tx_mod)(void* ctx);
    void (*on_exit_tx_mod)(void* ctx);
    void (*on_enter_retune)(void* ctx);

    bool (*guard_initialized)(void* ctx);
    bool (*guard_can_start_tx)(void* ctx);
    bool (*guard_want_retune)(void* ctx);
    bool (*guard_want_tx_carrier)(void* ctx);
    bool (*guard_want_rx)(void* ctx);
    bool (*guard_want_off)(void* ctx);
    bool (*guard_has_held_tx_ready)(void* ctx);
    bool (*guard_rx_tick_started_tx)(void* ctx);
    bool (*guard_want_tx_mod_start)(void* ctx);
    bool (*guard_tx_hard_fault)(void* ctx);
    bool (*guard_tx_done_need_retune)(void* ctx);
    bool (*guard_tx_done_want_carrier)(void* ctx);
    bool (*guard_tx_done_want_rx)(void* ctx);
    bool (*guard_tx_done_want_off)(void* ctx);

    void (*act_hold_tx)(void* ctx);
    void (*act_start_tx)(void* ctx);
    void (*act_start_held_tx)(void* ctx);
    void (*act_start_tx_from_carrier)(void* ctx);
    void (*act_handle_tx_fault)(void* ctx);
} RadioHsmHooks;

typedef struct RadioHsmHandle {
    uint64_t opaque[24];
} RadioHsmHandle;

void radio_hsm_init(RadioHsmHandle* h, const RadioHsmHooks* hooks, void* ctx);
void radio_hsm_seed_state(RadioHsmHandle* h, RadioHsmState leaf);
RadioHsmState radio_hsm_dispatch(RadioHsmHandle* h, RadioHsmEvent ev);
RadioHsmState radio_hsm_state(const RadioHsmHandle* h);

#ifdef __cplusplus
}
#endif

#endif  // ROCKETCHIP_AO_RADIO_HSM_RUN_H
