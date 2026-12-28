// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2025-2026 Rocket Chip Project
// Shared fault protection: no-stack handler and MPU stack guard.
// Registered early in init_early_hw(). Core 1 calls only the MPU setup.

#include "safety/fault_protection.h"
#include "safety/crash_record.h"
#include "flight_director/flight_state.h"  // FlightPhase + flight_phase_observable_get

#include "hardware/regs/addressmap.h"
#include "hardware/regs/accessctrl.h"
#include "hardware/regs/psm.h"
#include "hardware/regs/watchdog.h"
#include "hardware/structs/accessctrl.h"
#include "hardware/structs/mpu.h"
#include "hardware/structs/psm.h"
#include "hardware/structs/scb.h"  // for SHCSR.MEMFAULTENA + VTOR
#include "hardware/structs/watchdog.h"
#include "hardware/platform_defs.h"  // NUM_IRQS
#include "pico/time.h"   // for busy_wait_us in fault handler delay
#include "rocketchip/flash_layout.h"
#include "rocketchip/linker_symbols.h"
#include "rocketchip/rc_log.h"  // Q_onError — no printf
#include "safety/qp_module_id.h"  // Q_onError module index (no pointer cast)

// ============================================================================
// Fault-handler dispatch internals
// ============================================================================

// Reentrance guard: if a second fault fires from inside the handler
// (busy-loop / LED-flash / status-print), the second entry observes this
// flag and routes directly to __WFE() halt. Prevents handler recursion.
//
// One-shot. BSS, so AIRCR wipes it. crash_record is .uninitialized_data
// and survives. kFault busy-loop ends only on the next chip reset.
static volatile bool g_inFaultHandler = false;

// Helper: distinct LED pattern emitted from the fault handler via direct
// GPIO writes. The full LED system depends on AO_LedEngine + PIO which
// may not be in a healthy state after the fault. The fault handler emits
// a minimal "I am in fault" pattern via the on-board status LED only, if
// one is available. For now, this is a placeholder — the visible signal
// from the fault handler is the serial banner. Future commit can wire a
// raw-GPIO LED toggle here once the safe-to-touch-from-fault GPIO list
// is verified.
static inline void fault_emit_visible_signal() {
    // No-op for now. Serial banner via printf below is the visible signal.
    // TODO: wire raw GPIO toggle for status LED once safe-from-fault-context
    //       pin write sequence is verified.
}

// Helper: trigger AIRCR.SYSRESETREQ. Used by the pad-reset branch of the
// fault handler only — in-flight branch never calls this.
[[noreturn]] static inline void fault_trigger_reset() {
    __asm volatile (
        "ldr r0, =0xE000ED0C\n"
        "ldr r1, =0x05FA0004\n"
        "str r1, [r0]\n"
        "dsb\n"
        ::: "r0", "r1", "memory"
    );
    while (true) {
        __asm volatile ("wfe");  // unreachable in practice; AIRCR resets first
    }
}

// Helper: in-flight degrade path. Set the fault-observable phase to kFault
// so any AOs that still get scheduled see the new phase, then busy-loop
// forever. PIO backup timers continue autonomously (they're independent of
// ARM execution); the rest of the firmware effectively stops. Beacon
// coverage during this state is a known gap. The ARM-dead beacon is HELD;
// see `PIO_BUDGET.md`.
[[noreturn]] static inline void fault_degrade_in_place() {
    rc::flight_phase_observable_set(rc::FlightPhase::kFault);
    __asm volatile ("dsb" ::: "memory");
    while (true) {
        __asm volatile ("wfe");
    }
}

// Pad reset: LED helper is a no-op. 50 ms wait with IRQs off does not drain CDC.
[[noreturn]] static inline void fault_reset_with_visible_signal() {
    fault_emit_visible_signal();
    busy_wait_us(50000U);
    fault_trigger_reset();
}

__attribute__((always_inline)) static inline void fault_begin() {
    __asm volatile ("cpsid i" ::: "memory");
    if (g_inFaultHandler) {
        while (true) {
            __asm volatile ("wfe");
        }
    }
    g_inFaultHandler = true;
}

__attribute__((always_inline)) static inline void fault_store_regs(
    uint32_t cfsr, uint32_t hfsr, uint32_t stacked_pc, uint32_t stacked_lr) {
    volatile rc::CrashRecord* const rec = &rc::g_crash_record;
    rec->cfsr       = cfsr;
    rec->hfsr       = hfsr;
    rec->stacked_pc = stacked_pc;
    rec->stacked_lr = stacked_lr;
}

__attribute__((always_inline)) static inline void fault_commit_record(
    uint32_t reason, uint32_t aux0 = 0U, uint32_t aux1 = 0U) {
    volatile rc::CrashRecord* const rec = &rc::g_crash_record;
    rec->reason      = reason;
    rec->reserved[0] = aux0;
    rec->reserved[1] = aux1;
    __asm volatile ("dsb" ::: "memory");
    rec->magic = rc::kCrashRecordMagic;
    __asm volatile ("dsb" ::: "memory");
}

[[noreturn]] __attribute__((always_inline)) static inline void fault_dispatch_by_phase() {
    const rc::FlightPhase phase = rc::flight_phase_observable_get();
    if (phase == rc::FlightPhase::kIdle) {
        fault_reset_with_visible_signal();
    }
    fault_degrade_in_place();
}

// MemManage / HardFault handler — phase-aware capture-then-dispatch.
// always_inline helpers keep this path call-free (no-stack-push).
// Design: docs/decisions/FAULT_HANDLER_DESIGN.md.

__attribute__((used))
void memmanage_fault_handler(void) {
    fault_begin();

    uint32_t cfsr;
    uint32_t hfsr;
    __asm volatile (
        "ldr %0, =0xE000ED28\n"
        "ldr %0, [%0]\n"
        "ldr %1, =0xE000ED2C\n"
        "ldr %1, [%1]\n"
        : "=&r"(cfsr), "=&r"(hfsr)
    );
    uint32_t msp;
    __asm volatile ("mrs %0, msp" : "=r"(msp));
    uint32_t stacked_pc = 0;
    uint32_t stacked_lr = 0;
    if (msp != 0U) {
        stacked_lr = *reinterpret_cast<volatile uint32_t*>(msp + 20U);
        stacked_pc = *reinterpret_cast<volatile uint32_t*>(msp + 24U);
    }
    fault_store_regs(cfsr, hfsr, stacked_pc, stacked_lr);
    fault_commit_record(static_cast<uint32_t>(rc::kCrashReasonMemManage));
    fault_dispatch_by_phase();
}

// QP registry of started AOs (qp_pkg.h). Read-only here, IRQs are off.
extern "C" QActive* QActive_registry_[QF_MAX_ACTIVE + 1U];

// Mask of AO priorities whose event queue is full (nFree == 0). A queue
// overflow assert (qf_actq id 130) then shows which AO was starved.
static uint32_t qp_full_queue_mask() {
    uint32_t mask = 0U;
    for (uint32_t p = 1U; p <= QF_MAX_ACTIVE; ++p) {
        const QActive* const a = QActive_registry_[p];
        if ((a != nullptr) && (a->eQueue.nFree == 0U)) {
            mask |= (1UL << p);
        }
    }
    return mask;
}

extern "C" Q_NORETURN Q_onError(
    char const * const module,
    int_t const id)
{
    fault_begin();
    // The rc_log line below does not drain before the reset (drain runs in
    // QV idle), so keep the assert identity in the crash record.
    const uint32_t aux0 = (static_cast<uint32_t>(id) & rc::kCrashQpIdMask) |
                          (qp_full_queue_mask() << rc::kCrashQpFullShift);
    fault_store_regs(0U, 0U, 0U, 0U);
    fault_commit_record(static_cast<uint32_t>(rc::kCrashReasonQpAssert),
                        aux0, rc::qp_module_index(module));
    rc::rc_log("[QP ASSERT] module=%s, id=%d\n", module, id);
    fault_dispatch_by_phase();
}

// ============================================================================
// MPU Stack Guard Setup (per-core, PMSAv8)
// ============================================================================
// Configures MPU region 0 as a read-only-privileged guard at the bottom of
// the stack. A stack overflow (PUSH/STR past __StackBottom) writes into the
// region and triggers a MemManage fault, captured by memmanage_fault_handler.
//
// Each core has its own MPU — call from the core being protected.
//
// **R-3 (audit 2026-05-07) — corrected AP encoding.** Pre-R-3 this code set
// AP=0b00 with comment "Privileged no-access," but per the RP2350 datasheet
// §3.7.4.7 + the ARMv8-M PMSAv8 / CMSIS armv8 header, AP[2:1] in PMSAv8
// encodes the **privilege model**, not a "no-access-for-anyone" mode:
//
//   AP[2:1] = 00 (RO=0, NP=0): RW, Privileged-Only  (← was set here; allowed
//                                                     all privileged writes,
//                                                     so the guard did NOT
//                                                     fault on stack overflow
//                                                     from Thread-privileged
//                                                     code — pre-existing bug
//                                                     surfaced by R-3 verify)
//   AP[2:1] = 01 (RO=0, NP=1): RW, Any-privilege
//   AP[2:1] = 10 (RO=1, NP=0): RO, Privileged-Only  ← CORRECT for guard
//   AP[2:1] = 11 (RO=1, NP=1): RO, Any-privilege
//
// PMSAv8 has no "no-access-for-anyone" encoding; that would prevent the
// kernel from accessing its own memory. The closest semantics for a stack
// guard is RO — a write fault on STR/PUSH past the boundary.
//
// **MEMFAULTENA enabled** so MPU permission violations invoke the dedicated
// MemManage handler instead of escalating to HardFault (per §3.7.4.7 "MPU
// mismatches and permission violations invoke the MemManage handler").

// PMSAv8-M RBAR/RLAR/CTRL/SHCSR field encodings (ARMv8-M ARM; RP2350 §3.7.4.7).
constexpr uint32_t kMpuAddrAlignMask     = ~0x1FU;  // BASE/LIMIT [4:0] = 0 (32-byte)
constexpr uint32_t kMpuRbarShShift       = 3U;
constexpr uint32_t kMpuRbarApShift       = 1U;
constexpr uint32_t kMpuRbarXnBit         = 1U << 0;
constexpr uint32_t kMpuShareNonShareable = 0U;
constexpr uint32_t kMpuApRoPrivileged    = 2U;      // AP[2:1] = 0b10
constexpr uint32_t kMpuRlarAttrIdxShift  = 1U;
constexpr uint32_t kMpuRlarEnBit         = 1U << 0;
constexpr uint32_t kMpuCtrlPrivdefenaBit = 1U << 2;
constexpr uint32_t kMpuCtrlEnableBit     = 1U << 0;
constexpr uint32_t kScbShcsrMemFaultEna  = 1U << 16;
constexpr uint32_t kMpuMairNormalWbRwa   = 0xFFU;
constexpr uint32_t kMpuAttrDevice        = 0U;
constexpr uint32_t kMpuAttrNormal        = 1U;

static inline void mpu_program_region(uint32_t idx, uint32_t rbar, uint32_t rlar) {
    mpu_hw->rnr = idx;
    mpu_hw->rbar = rbar;
    mpu_hw->rlar = rlar;
}

#ifndef ROCKETCHIP_HOST_TEST
static inline bool mpu_verify_region(uint32_t idx, uint32_t rbar, uint32_t rlar) {
    mpu_hw->rnr = idx;
    return (mpu_hw->rbar == rbar) && (mpu_hw->rlar == rlar);
}
#endif

void mpu_setup_stack_guard(uintptr_t stack_bottom) {
    // Disable MPU during configuration
    mpu_hw->ctrl = 0;
    __dsb();
    __isb();

    // Region 0: Stack guard. RO-Privileged, Execute-Never. Stack-overflow
    // writes trip a MemManage fault.
    const uint32_t rbar0 = (stack_bottom & kMpuAddrAlignMask)
                  | (kMpuShareNonShareable << kMpuRbarShShift)
                  | (kMpuApRoPrivileged << kMpuRbarApShift)
                  | kMpuRbarXnBit;
    const uint32_t rlar0 = ((stack_bottom + kMpuGuardSizeBytes - 1) & kMpuAddrAlignMask)
                  | (kMpuAttrDevice << kMpuRlarAttrIdxShift)
                  | kMpuRlarEnBit;
    mpu_program_region(0U, rbar0, rlar0);

    // Region 1: Data-only Flash (log/radio/table/cal above firmware reserve).
    // RO-Privileged, Execute-Never, Normal WB-RWA (keeps XIP reads cached).
    const MpuRegionRegs flash_xn = mpu_compute_xn_region(
        static_cast<uintptr_t>(XIP_BASE) + rc::kFlashFirmwareReserve,
        static_cast<uintptr_t>(XIP_BASE) + static_cast<uint32_t>(PICO_FLASH_SIZE_BYTES) - 1U,
        true, kMpuAttrNormal);
    if (flash_xn.valid) {
        mpu_program_region(1U, flash_xn.rbar, flash_xn.rlar);
    }

    // Region 2: Heap/unused SRAM (__bss_end__..__StackLimit). RW-Privileged, XN.
    // Must start above .bss because Pico SDK hardware_flash/flash.c copies and
    // executes boot2_copyout[64] from .bss during flash_range_erase/program.
    const MpuRegionRegs sram_xn = mpu_compute_xn_region(
        reinterpret_cast<uintptr_t>(&__bss_end__),
        reinterpret_cast<uintptr_t>(&__StackLimit) - 1U,
        false, kMpuAttrNormal);
    if (sram_xn.valid) {
        mpu_program_region(2U, sram_xn.rbar, sram_xn.rlar);
    }

    // MAIR0: attr 0 = Device-nGnRnE (stack guard), attr 1 = Normal WB-RWA.
    mpu_hw->mair[0] = (kMpuMairNormalWbRwa << 8U);

    mpu_hw->ctrl = kMpuCtrlPrivdefenaBit | kMpuCtrlEnableBit;
    __dsb();
    __isb();

#ifndef ROCKETCHIP_HOST_TEST
    const bool r0_ok = mpu_verify_region(0U, rbar0, rlar0);
    const bool r1_ok = !flash_xn.valid || mpu_verify_region(1U, flash_xn.rbar, flash_xn.rlar);
    const bool r2_ok = !sram_xn.valid || mpu_verify_region(2U, sram_xn.rbar, sram_xn.rlar);
    const bool ctrl_ok = (mpu_hw->ctrl & (kMpuCtrlPrivdefenaBit | kMpuCtrlEnableBit)) ==
                         (kMpuCtrlPrivdefenaBit | kMpuCtrlEnableBit);
    if (!r0_ok || !r1_ok || !r2_ok || !ctrl_ok) {
        rc::crash_record_capture(rc::kCrashReasonMpuConfigFail, 0, 0);
    }
#endif

    scb_hw->shcsr |= kScbShcsrMemFaultEna;
    __dsb();
    __isb();
}

// ============================================================================
// Core 1 Stage 2B: Dedicated SRAM Vector Table & ACCESSCTRL XIP Lockout
// ============================================================================

#ifndef ROCKETCHIP_HOST_TEST
static constexpr uint32_t kCore1VecCount = 16U + NUM_IRQS;
// ARMv8-M VTOR requires power-of-2 alignment >= 4 * kCore1VecCount (272 -> 512).
alignas(512) static uint32_t g_core1VectorTable[kCore1VecCount];

// RP2350 datasheet §10.6 (p. 824): all ACCESSCTRL writes (except GPIO_NSMASK)
// must carry 0xacce in bits [31:16] (including atomic SET/CLR aliases).
static constexpr uint32_t kAccessctrlPassword = 0xACCE0000U;
static constexpr uint32_t kCfsrMemManageMask  = 0x000000FFU;

// Helper: chip-wide watchdog trigger from SRAM (RP2350: AIRCR.SYSRESETREQ on
// Core 1 only resets Core 1, leaving Core 0 running; PSM_WDSEL + WATCHDOG
// TRIGGER resets both cores cleanly per OEM Pico SDK watchdog.c:53-70).
[[noreturn]] static inline void fault_trigger_chip_reset() {
    hw_clear_bits(&watchdog_hw->ctrl, WATCHDOG_CTRL_ENABLE_BITS);
    watchdog_hw->scratch[4] = 0U;
    hw_set_bits(&psm_hw->wdsel,
                PSM_WDSEL_BITS & ~(PSM_WDSEL_ROSC_BITS | PSM_WDSEL_XOSC_BITS));
    __dsb();
    hw_set_bits(&watchdog_hw->ctrl, WATCHDOG_CTRL_TRIGGER_BITS);
    __dsb();
    while (true) {
        __asm volatile ("wfe");
    }
}

__attribute__((used))
void core1_fault_handler(void) {
    fault_begin();

    uint32_t cfsr = 0U;
    uint32_t hfsr = 0U;
    __asm volatile (
        "ldr %0, =0xE000ED28\n"
        "ldr %0, [%0]\n"
        "ldr %1, =0xE000ED2C\n"
        "ldr %1, [%1]\n"
        : "=&r"(cfsr), "=&r"(hfsr)
    );
    uint32_t msp = 0U;
    __asm volatile ("mrs %0, msp" : "=r"(msp));
    uint32_t stacked_pc = 0U;
    uint32_t stacked_lr = 0U;
    if (msp != 0U) {
        stacked_lr = *reinterpret_cast<volatile uint32_t*>(msp + 20U);
        stacked_pc = *reinterpret_cast<volatile uint32_t*>(msp + 24U);
    }
    fault_store_regs(cfsr, hfsr, stacked_pc, stacked_lr);
    const uint32_t reason =
        ((cfsr & ~kCfsrMemManageMask) != 0U || hfsr != 0U)
            ? static_cast<uint32_t>(rc::kCrashReasonHardFault)
            : static_cast<uint32_t>(rc::kCrashReasonMemManage);
    fault_commit_record(reason, scb_hw->bfar, scb_hw->mmfar);
    const rc::FlightPhase phase = rc::flight_phase_observable_get();
    if (phase == rc::FlightPhase::kIdle) {
        busy_wait_us(50000U);
        fault_trigger_chip_reset();
    }
    fault_degrade_in_place();
}

uint32_t core1_install_sram_vector_table() {
    const uint32_t handler_addr =
        reinterpret_cast<uintptr_t>(&core1_fault_handler) | 1U;
    // Slot 0 (initial MSP on reset) is unused after boot; keep aligned Core 1 top.
    g_core1VectorTable[0] =
        static_cast<uint32_t>(reinterpret_cast<uintptr_t>(&__StackOneBottom)) +
        4096U;
    for (uint32_t i = 1U; i < kCore1VecCount; ++i) {
        g_core1VectorTable[i] = handler_addr;
    }
    const uint32_t vtor_addr =
        static_cast<uint32_t>(reinterpret_cast<uintptr_t>(g_core1VectorTable));
    __dsb();
    scb_hw->vtor = vtor_addr;
    __dsb();
    __isb();
    return vtor_addr;
}

void core1_lock_xip_accessctrl() {
    hw_clear_bits(&accessctrl_hw->xip_main,
                  kAccessctrlPassword | ACCESSCTRL_XIP_MAIN_CORE1_BITS);
    hw_clear_bits(&accessctrl_hw->xip_ctrl,
                  kAccessctrlPassword | ACCESSCTRL_XIP_CTRL_CORE1_BITS);
    hw_clear_bits(&accessctrl_hw->xip_qmi,
                  kAccessctrlPassword | ACCESSCTRL_XIP_QMI_CORE1_BITS);
    hw_clear_bits(&accessctrl_hw->xip_aux,
                  kAccessctrlPassword | ACCESSCTRL_XIP_AUX_CORE1_BITS);
    __dsb();
    __isb();

    hw_set_bits(&accessctrl_hw->lock,
                kAccessctrlPassword | ACCESSCTRL_LOCK_CORE1_BITS);
    __dsb();
    __isb();

    const bool xip_cleared =
        (accessctrl_hw->xip_main & ACCESSCTRL_XIP_MAIN_CORE1_BITS) == 0U &&
        (accessctrl_hw->xip_ctrl & ACCESSCTRL_XIP_CTRL_CORE1_BITS) == 0U &&
        (accessctrl_hw->xip_qmi  & ACCESSCTRL_XIP_QMI_CORE1_BITS)  == 0U &&
        (accessctrl_hw->xip_aux  & ACCESSCTRL_XIP_AUX_CORE1_BITS)  == 0U;
    const bool locked =
        (accessctrl_hw->lock & ACCESSCTRL_LOCK_CORE1_BITS) != 0U;
    if (!xip_cleared || !locked) {
        rc::crash_record_capture(rc::kCrashReasonAccessCtrlFail,
                                 accessctrl_hw->xip_main,
                                 accessctrl_hw->lock);
    }
}

// Strong SRAM override of OEM Pico SDK __weak __assert_func (newlib_interface.c).
// Avoids pulling flash stdio/printf into Core 1 (e.g., SDK mutex.c Debug asserts)
// and routes any C assert() through the phase-aware SRAM crash handler.
extern "C" [[noreturn]] void __assert_func(  // NOLINT(bugprone-reserved-identifier)
    const char* /*file*/, int line, const char* /*func*/, const char* /*expr*/) {
    fault_begin();
    fault_store_regs(0U, 0U, 0U, 0U);
    fault_commit_record(static_cast<uint32_t>(rc::kCrashReasonHardFault),
                        static_cast<uint32_t>(line), 0U);
    fault_dispatch_by_phase();
}
#endif  // ROCKETCHIP_HOST_TEST
