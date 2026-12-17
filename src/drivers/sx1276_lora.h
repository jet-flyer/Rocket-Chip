// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Clean-Slate SX1276 LoRa Packet Modem Driver.
// Built on Sx1276Core with unconditional OEM TX ceiling, +20 dBm 99x cooldown,
// PIO2 SM3 hardware kill integration, R-35 Standby-before-write, and Errata 2.1/2.3.

#ifndef ROCKETCHIP_DRIVERS_SX1276_LORA_H
#define ROCKETCHIP_DRIVERS_SX1276_LORA_H

#include <stdbool.h>
#include <stdint.h>

#include "drivers/sx1276_core.h"
#include "rocketchip/radio_top_edge.h"

struct Sx1276Audit {
    uint8_t invert_iq;
    uint8_t modem_config2;
    uint8_t lna;
    uint8_t modem_config3;
};

struct Sx1276LoRaModemSet {
    uint8_t bw;
    uint8_t sf;
    uint8_t cr;
    int8_t power_dbm;
    bool held;
    uint8_t errata_0x36;
    uint8_t errata_0x3A;
};

struct Sx1276LoRa {
    Sx1276Core core;
    int16_t last_rssi;
    int8_t last_snr;
    bool last_crc_err;
    int16_t crc_err_rssi;
    int8_t crc_err_snr;
    uint32_t tx_timeout_us;
#if defined(ROCKETCHIP_DEV_MODE)
    bool force_tx_timeout;
#endif
    rc::radio_top::Controls top;
    uint16_t rx_hdr_base;
    uint16_t rx_pkt_base;
    uint32_t rx_hdr_pending;
    uint32_t rx_pkt_pending;
    Sx1276LoRaModemSet rx_set;
    Sx1276LoRaModemSet tx_set;
    Sx1276LoRaModemSet chip_set;
    Sx1276LoRaModemSet pending_rx_set;
    bool pending_rx_valid;
    int32_t last_fei_raw;
    bool last_fei_valid;
};

bool sx1276_lora_init(Sx1276LoRa* dev, uint8_t cs, uint8_t rst, uint8_t irq);
void sx1276_lora_read_audit(Sx1276LoRa* dev, Sx1276Audit* audit);

Sx1276Status sx1276_lora_send_start_status(Sx1276LoRa* dev, const uint8_t* data, uint8_t len);
bool sx1276_lora_send_start(Sx1276LoRa* dev, const uint8_t* data, uint8_t len);
Sx1276TxPollResult sx1276_lora_send_poll(Sx1276LoRa* dev);

uint8_t sx1276_lora_recv(Sx1276LoRa* dev, uint8_t* buf, uint8_t max_len);
bool sx1276_lora_available(Sx1276LoRa* dev);
bool sx1276_lora_poll_irq(Sx1276LoRa* dev);

bool sx1276_lora_set_frequency(Sx1276LoRa* dev, uint32_t freq_hz);
int8_t sx1276_lora_set_tx_power(Sx1276LoRa* dev, int8_t dbm);
void sx1276_lora_set_tx_high_power(Sx1276LoRa* dev, bool enable);
bool sx1276_lora_set_bandwidth(Sx1276LoRa* dev, uint8_t bw);
bool sx1276_lora_set_spreading_factor(Sx1276LoRa* dev, uint8_t sf);
bool sx1276_lora_set_coding_rate(Sx1276LoRa* dev, uint8_t cr);

void sx1276_lora_hold_rx_settings(Sx1276LoRa* dev, uint8_t bw, uint8_t sf,
                                  uint8_t cr, int8_t power_dbm);
void sx1276_lora_hold_tx_settings(Sx1276LoRa* dev, uint8_t bw, uint8_t sf,
                                  uint8_t cr, int8_t power_dbm);
void sx1276_lora_stage_pending_rx_settings(Sx1276LoRa* dev, uint8_t bw, uint8_t sf,
                                           uint8_t cr, int8_t power_dbm);
const Sx1276LoRaModemSet* sx1276_lora_rx_settings(const Sx1276LoRa* dev);
const Sx1276LoRaModemSet* sx1276_lora_tx_settings(const Sx1276LoRa* dev);
const Sx1276LoRaModemSet* sx1276_lora_chip_settings(const Sx1276LoRa* dev);
const Sx1276LoRaModemSet* sx1276_lora_pending_rx_settings(const Sx1276LoRa* dev);
bool sx1276_lora_pending_rx_valid(const Sx1276LoRa* dev);
bool sx1276_lora_rx_write_pending(const Sx1276LoRa* dev);
bool sx1276_lora_tx_write_pending(const Sx1276LoRa* dev);

int8_t sx1276_lora_apply_modem_config(Sx1276LoRa* dev, uint8_t bw, uint8_t sf,
                                      uint8_t cr, int8_t power_dbm);
void sx1276_lora_set_tx_timeout_us(Sx1276LoRa* dev, uint32_t timeout_us);
bool sx1276_lora_start_rx(Sx1276LoRa* dev);

// Top edge, 211.1-B-4 §3.2
bool sx1276_lora_set_mode(Sx1276LoRa* dev, rc::radio_top::Mode mode);
bool sx1276_lora_set_duplex(Sx1276LoRa* dev, rc::radio_top::Duplex duplex);
bool sx1276_lora_set_transmit(Sx1276LoRa* dev, bool transmit);
bool sx1276_lora_set_modulation(Sx1276LoRa* dev, bool modulation);
bool sx1276_lora_receiver_on(const Sx1276LoRa* dev);
bool sx1276_lora_receiver_off(Sx1276LoRa* dev);
bool sx1276_lora_transmitter_on(const Sx1276LoRa* dev);
rc::radio_top::ModemSample sx1276_lora_read_modem_sample(Sx1276LoRa* dev);

#endif  // ROCKETCHIP_DRIVERS_SX1276_LORA_H
