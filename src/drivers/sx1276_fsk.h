// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Clean-Slate SX1276 Continuous-Mode (DataMode = 0) FSK/GFSK & OOK Driver.
// Drives DIO1/DIO2 via PIO1+DMA (sx1276_pio_dma), enforces DS Table 7 bounds,
// runs 915 MHz RegImageCal, enforces §3.6(1) Part 15 TX power guard (<= 2 dBm),
// and arms PIO2 SM3 via Sx1276Core on every continuous TX.

#ifndef ROCKETCHIP_DRIVERS_SX1276_FSK_H
#define ROCKETCHIP_DRIVERS_SX1276_FSK_H

#include <stdbool.h>
#include <stdint.h>

#include "drivers/sx1276_core.h"
#include "drivers/sx1276_pio_dma.h"
#include "rocketchip/radio_top_edge.h"

struct Sx1276FskConfig {
    uint32_t freq_hz;             // 0 uses build default (915 MHz)
    uint32_t bitrate_bps;         // Channel symbol rate R_cs (2000..256000)
    uint32_t fdev_hz;             // Frequency deviation F_dev (Hz)
    uint8_t rxbw_reg;             // SX1276 RegRxBw (0x12)
    uint8_t afcbw_reg;            // SX1276 RegAfcBw (0x13)
    uint8_t bt_shaping;           // 0=off, 1=BT1.0, 2=BT0.5 (default), 3=BT0.3
    int8_t power_dbm;             // Must be <= kPart15FskMaxPowerDbm (2 dBm)
    bool preamble_detect_afc;     // Gate AFC+AGC on PreambleDetect (0x1E/0xC4/0x01)
};

struct Sx1276Fsk {
    Sx1276Core core;
    Sx1276FskConfig cfg;
    bool carrier_only_active;
    bool tx_streaming;
    bool rx_streaming;
    bool rx_carrier_active;
    int16_t last_rssi_dbm;
    int16_t last_fei_raw;
    int32_t last_fei_hz;
    rc::radio_top::Controls top;
};

// Enforce DS Table 7 (fdev + bitrate/2 <= 250 kHz) and §3.6(1) Part 15 guard.
Sx1276Status sx1276_fsk_validate_config(const Sx1276FskConfig& cfg);

// Detect chip, switch through Sleep to FSK, run 915 MHz ImageCal, configure
// Continuous Mode (DataMode=0), and initialize PIO1+DMA + PIO2 SM3.
Sx1276Status sx1276_fsk_init(Sx1276Fsk* dev, uint8_t cs, uint8_t rst, uint8_t irq,
                             const Sx1276FskConfig& cfg);

// Re-configure FSK parameters safely via FSK Standby (R-35).
Sx1276Status sx1276_fsk_apply_config(Sx1276Fsk* dev, const Sx1276FskConfig& cfg);

// S51: Unmodulated carrier-only via OOK continuous TX (DATA=1, RegOpMode=0x23).
Sx1276Status sx1276_fsk_start_carrier_only(Sx1276Fsk* dev, uint64_t planned_turn_us);

// S50/S58: Continuous modulated FSK stream via PIO1 SM0 + DMA (transitions cleanly
// from OOK carrier-only or Standby).
Sx1276Status sx1276_fsk_start_tx_stream(Sx1276Fsk* dev, const uint32_t* words,
                                        uint32_t word_count, uint64_t planned_turn_us);
Sx1276Status sx1276_fsk_feed_tx_words(Sx1276Fsk* dev, const uint32_t* words,
                                      uint32_t word_count);
Sx1276Status sx1276_fsk_stop_tx(Sx1276Fsk* dev, bool disarm_kill = true);

// Continuous RX via PIO1 SM1 + 2 KiB circular DMA ring.
Sx1276Status sx1276_fsk_start_rx(Sx1276Fsk* dev);
Sx1276Status sx1276_fsk_stop_rx(Sx1276Fsk* dev);
rc::Sx1276RxDrainResult sx1276_fsk_drain_rx(Sx1276Fsk* dev, uint8_t* bytes_out,
                                            uint32_t max_bytes);

// Map FSK RegIrqFlags1 / RegRssiValue / RegFei + stream lock onto ModemSample.
rc::radio_top::ModemSample sx1276_fsk_read_modem_sample(Sx1276Fsk* dev,
                                                        bool stream_locked);

#endif  // ROCKETCHIP_DRIVERS_SX1276_FSK_H
