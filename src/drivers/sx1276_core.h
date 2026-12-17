// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
//
// Shared SX1276 Hardware Core (SPI checked writes, 915 MHz ImageCal, PA/OCP,
// Sleep-only LongRangeMode switching, and unconditional OEM TX safety bounds).

#ifndef ROCKETCHIP_DRIVERS_SX1276_CORE_H
#define ROCKETCHIP_DRIVERS_SX1276_CORE_H

#include <stdbool.h>
#include <stdint.h>

#include "drivers/sx1276_regs.h"

struct Sx1276Core {
    uint8_t cs_pin;
    uint8_t rst_pin;
    uint8_t irq_pin;
    bool initialized;
    bool chip_present;
    bool reg_write_ok;
    Sx1276Modem active_modem;
    uint8_t op_mode;           // Cached SX1276 RegOpMode[2:0]
    uint32_t freq_hz;          // Last programmed RF frequency (0 = build default)
    bool tx_power_allow_20;    // +20 dBm PA_DAC opt-in
    int8_t active_tx_power_dbm;
    bool tx_in_flight;
    uint64_t tx_start_us;
    uint64_t tx_hard_deadline_us;
    uint64_t next_tx_allowed_us;      // Unconditional +20 dBm 99x (1%) cooldown
    uint32_t tx_hard_timeout_faults;  // Count of PIO2 SM3 kills / hard ceiling trips
    uint32_t duty_cycle_rejects;      // Count of +20 dBm cooldown rejections
    bool image_cal_done;
};

// Raw SPI read of RegVersion (0x42). GDB-callable T=0 precondition helper.
uint8_t sx1276_read_version(uint8_t cs);

// Build-configured carrier frequency (915 MHz default, static_asserted in ISM).
uint32_t sx1276_default_carrier_hz();

// Configure CS (out high), RST (out), IRQ (in, pulls off) and pulse NRESET.
void sx1276_core_init_gpio_and_reset(uint8_t cs, uint8_t rst, uint8_t irq);

// Reset SX1276 and verify RegVersion == 0x12. Preserves cooldown & fault stats.
Sx1276Status sx1276_core_detect(Sx1276Core* core, uint8_t cs, uint8_t rst, uint8_t irq);

// Begin a checked register write sequence.
void sx1276_core_begin_writes(Sx1276Core* core);

// Polled RegOpMode write comparing LongRangeMode | Mode[2:0] (mask 0x87).
bool sx1276_core_write_opmode(Sx1276Core* core, uint8_t val);

// Enter FSK continuous RX (0x05), allowing post-settle FsRx (0x04) pre-carrier.
bool sx1276_core_enter_fsk_rx(Sx1276Core* core);

// Checked register write with per-register read-back mask (RegLna 0x1F).
bool sx1276_core_write_reg(Sx1276Core* core, uint8_t reg, uint8_t val);

// Enter Sleep on active modem, flip LongRangeMode (DS p.93/p.108), enter Standby.
Sx1276Status sx1276_core_switch_modem(Sx1276Core* core, Sx1276Modem target);

// Program FrMsb/Mid/Lsb with 64-bit math and checked read-back.
Sx1276Status sx1276_core_set_frequency(Sx1276Core* core, uint32_t freq_hz);

// Program RegOcp=0x31 (140 mA), RegPaDac, RegPaConfig (returns applied dBm or -1).
int8_t sx1276_core_program_tx_power(Sx1276Core* core, int8_t dbm);

// Read RegPaConfig + RegPaDac from chip and decode dBm (-1 unread, -2 unverified).
int8_t sx1276_core_read_tx_power_dbm(const Sx1276Core* core);

// Read RegOcp (0x0B).
uint8_t sx1276_core_read_ocp_reg(const Sx1276Core* core);

// Run 915 MHz RegImageCal in FSK Standby (TempMonitorOff=1, AutoImageCalOn=0).
Sx1276Status sx1276_core_run_image_cal(Sx1276Core* core);

// Unconditional OEM TX safety gate: checks +20 dBm cooldown, clamps duration to
// kHardCeilingUs (10.0 s <= 17 dBm, 100 ms at +20 dBm), and arms PIO2 SM3.
Sx1276Status sx1276_core_tx_begin(Sx1276Core* core, uint64_t planned_turn_us,
                                  int8_t power_dbm, uint64_t* clamped_turn_us_out);

// Disarm kill (unless omitted for fault injection) and record +20 dBm cooldown.
void sx1276_core_tx_end(Sx1276Core* core, bool disarm_kill = true);

// Abort a pre-TX tx_begin() cleanly on setup failure (disarms kill, no cooldown).
void sx1276_core_tx_abort(Sx1276Core* core);

// True if PIO2 SM3 fired or monotonic clock passed tx_hard_deadline_us.
bool sx1276_core_tx_hard_expired(const Sx1276Core* core);

#endif  // ROCKETCHIP_DRIVERS_SX1276_CORE_H
