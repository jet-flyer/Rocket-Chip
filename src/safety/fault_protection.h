// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Shared MPU stack guard and no-stack fault handler (both cores).

#ifndef ROCKETCHIP_FAULT_PROTECTION_H
#define ROCKETCHIP_FAULT_PROTECTION_H

#include <stdint.h>

// ============================================================================
// Constants (moved from main.cpp)
// ============================================================================

static constexpr uint32_t kMpuGuardSizeBytes = 64;              // Guard region at bottom of stack

// PMSAv8-M RBAR/RLAR encodings (ARMv8-M ARM; RP2350 datasheet §3.7.4.7).
struct MpuRegionRegs {
    uint32_t rbar;
    uint32_t rlar;
    bool valid;
};

// Computes a 32-byte-aligned Execute-Never (XN) PMSAv8 MPU region that fits
// strictly inside [start_addr, end_inclusive] (start rounded UP, end rounded
// DOWN so adjacent code or scratch sections are never covered).
inline constexpr MpuRegionRegs mpu_compute_xn_region(uintptr_t start_addr,
                                                     uintptr_t end_inclusive,
                                                     bool read_only,
                                                     uint32_t attr_idx) {
    constexpr uintptr_t kAlign = 32U;
    constexpr uintptr_t kAlignMask = ~static_cast<uintptr_t>(kAlign - 1U);
    if (start_addr > end_inclusive) {
        return MpuRegionRegs{0U, 0U, false};
    }
    const uintptr_t base = (start_addr + (kAlign - 1U)) & kAlignMask;
    const uintptr_t limit = end_inclusive & kAlignMask;
    if (base < start_addr || base > limit) {
        return MpuRegionRegs{0U, 0U, false};
    }
    const uint32_t ap = read_only ? 2U : 0U;  // 0b10 = RO-Priv, 0b00 = RW-Priv
    const uint32_t rbar = static_cast<uint32_t>(base) | (ap << 1U) | 1U;  // XN=1
    const uint32_t rlar =
        static_cast<uint32_t>(limit) | ((attr_idx & 7U) << 1U) | 1U;      // EN=1
    return MpuRegionRegs{rbar, rlar, true};
}

#ifndef ROCKETCHIP_HOST_TEST
#include "pico.h"
#include "hardware/exception.h"
extern "C" {
#include "qp_port.h"
#include "qsafe.h"     // for Q_NORETURN
}
#include "rocketchip/board.h"

#include "rocketchip/linker_symbols.h"  // __StackBottom / __StackOneBottom (linker-defined)

// kIdle: capture then AIRCR reset. In flight: kFault, PIO timers keep running.

// ============================================================================
// Public API
// ============================================================================

// MemManage / HardFault handler — phase-aware capture-then-dispatch.
// Must not use stack for the capture portion. Registered for both cores via
// exception_set_exclusive_handler().
// In kIdle: captures crash record, 50 ms wait (CDC may not drain; IRQs off), AIRCR reset
// (operator sees the post-reset prior-hardfault latch and clears via CLI).
// Any flight phase (or corrupted phase byte): transitions observable phase
// to kFault and busy-loops. PIO backup timers continue autonomously.
// Reentrance guard prevents recursive faults from looping the handler.
void memmanage_fault_handler(void);

// QP/C assertion handler — same phase-aware dispatch as memmanage_fault_handler.
// Declaration is plain to avoid macro expansion issues with Q_NORETURN.
// The noreturn attribute is on the definition in fault_protection.cpp.
// Pre-2026-05-14 this halted forever expecting an SDK hardware watchdog
// reset that does not exist in tree. Now routes through phase-aware
// dispatch so the chip never gets stuck waiting for a watchdog that
// will never fire.
extern "C" void Q_onError(
    char const * const module,
    int_t const id);

// Configures PMSAv8 MPU regions (per-core):
//   Region 0: stack guard (RO-Privileged, XN) at bottom of stack.
//   Region 1: data-only flash (RO-Privileged, XN) above firmware reserve.
//   Region 2: unused/heap SRAM (RW-Privileged, XN) covering __bss_end__..__StackLimit
//             (starts above .bss because Pico SDK executes boot2_copyout from .bss).
// Call from each core with its own __Stack*Bottom symbol.
// stackBottom: a linker-symbol address passed as uintptr_t (CAST-1, JSF AV-182 —
// hardware-interface conversion for the numeric MPU RBAR; provably lossless on the
// 32-bit target). See standards/ACCEPTED_STANDARDS_DEVIATIONS.md (CAST-1).
void mpu_setup_stack_guard(uintptr_t stackBottom);

// Stage 2B (Core 1 SRAM isolation, all roles):
// Relocates Core 1's VTOR to a dedicated 512-byte-aligned SRAM vector table
// whose exception and IRQ slots all route to SRAM core1_fault_handler().
// Returns the installed VTOR address (0x2000xxxx).
uint32_t core1_install_sram_vector_table();

// Stage 2B (Core 1 hardware XIP lockout, all roles):
// Clears ACCESSCTRL.{xip_main,xip_ctrl,xip_qmi,xip_aux}.CORE1 = 0 and sets
// ACCESSCTRL.lock.CORE1 = 1 using the RP2350 0xacce0000 write password
// (RP2350 datasheet §10.6 p. 824), then verifies readback.
void core1_lock_xip_accessctrl();

// Core 1 SRAM fault handler (HardFault, MemManage, BusFault, UsageFault, NMI,
// unexpected IRQ). Installed into g_core1VectorTable.
void core1_fault_handler(void);
#endif  // ROCKETCHIP_HOST_TEST

#endif  // ROCKETCHIP_FAULT_PROTECTION_H
