# Council Review: FreeRTOS → Pico SDK Multicore Architecture

**Date:** 2026-02-03
**Requested by:** Nathan (project lead)
**Status:** PENDING APPROVAL

*Provenance (2026-12-11): this council review existed only as a loose file, `Downloads\PICO_SDK_MULTICORE_DECISION.md` (2026-02-03), and was never committed. The 2026-12-11 workspace cleanup found it and copied it here unchanged, apart from this note, so the record is tracked. It is filed as a report, not in `docs/decisions/`, because its status says it was still pending approval when written. Author: the project's council review process (no single author is named). Scope: whether to leave FreeRTOS SMP for a Pico SDK multicore design. Current architecture docs take precedence where they differ.*

---

## Question

Should RocketChip abandon FreeRTOS SMP in favor of a Pico SDK multicore architecture (dedicated-core model with SDK primitives for timing, synchronization, and safety)?

### Constraints

- Must retain the ability to implement ESKF/MMAE sensor fusion
- Must retain safety features (watchdog, stack overflow detection, fault handling)
- Must use Pico SDK (not absolute bare-metal) to leverage PIO, DMA, hardware timers, etc.
- Must support the full task set: sensor sampling, fusion, mission engine, logging, telemetry, CLI, UI
- Architecture must scale from Core tier through Titan (TVC)

### Context

RocketChip is currently in "Reboot: Validate & Rebuild" phase. FreeRTOS SMP is integrated but the validation checklist is incomplete. No code beyond sensor sampling, calibration, and CLI depends on FreeRTOS yet. The ESKF/MMAE fusion, mission engine, logger, and telemetry are all unbuilt.

The project's LESSONS_LEARNED.md documents 19 debugging entries. At least 10 of these (entries 3, 8, 9, 10, 12, 14, 17, 18, 19, and aspects of 1) are directly caused by or significantly complicated by FreeRTOS SMP on the RP2350.

---

## Council Discussion

---

### Embedded Systems Professor

I want to start here because this is fundamentally an architecture theory question, and the answer should flow from first principles about what the system actually needs.

An RTOS provides three things: deterministic scheduling with priority preemption, resource management across competing tasks, and temporal isolation between subsystems. The question is whether RocketChip's workload profile actually requires any of these.

Let's look at the task set from TASK_PRIORITIES.md:

| Task | Rate | Nature |
|------|------|--------|
| SensorTask | 1kHz | Periodic, hard-deadline |
| ControlTask (Titan) | 500Hz | Periodic, hard-deadline |
| FusionTask | 200Hz | Periodic, triggered by sensor data |
| MissionTask | 100Hz | Event-driven, soft-deadline |
| LoggerTask | 50Hz | Buffered, tolerant |
| TelemetryTask | 10Hz | Rate-limited by radio |
| UITask | 30Hz | Best-effort |
| CLITask | N/A | Human-interactive |

The hard-deadline tasks (sensor, control) are all on a single processing pipeline: read sensor → fuse → control actuator. This is a **pipeline**, not a set of competing concurrent activities. Pipelines don't need preemptive scheduling — they need deterministic loop timing.

The remaining tasks (mission, logger, telemetry, UI, CLI) are all soft-deadline or best-effort, with rates well under 100Hz and timing tolerance measured in tens of milliseconds. A cooperative super-loop running at 1kHz (1ms per iteration) provides sub-millisecond scheduling jitter, which is an order of magnitude better than any of these tasks require.

**The theoretical justification for an RTOS on this system is weak.** The RP2350's dual-core architecture actually provides a cleaner solution: dedicate one core to the deterministic pipeline (sensor → fusion → control), and run everything else cooperatively on the other core. This is the Asymmetric Multiprocessing (AMP) pattern, and it's widely used in motor control, industrial automation, and flight controllers at this scale.

The key theoretical advantage: **on the sensor core, there is zero scheduling overhead, zero context switch latency, zero priority inversion risk, and zero stack sizing uncertainty.** The entire core runs a single execution context with a single stack — the full default stack provided by the linker script. Every microsecond of compute budget goes to the actual work.

---

### ArduPilot Core Contributor

Let me be direct: I've spent the last decade working around RTOS issues on flight controllers, and this project's LESSONS_LEARNED reads like a compressed version of what we've dealt with on far more mature codebases.

The RP2350 isn't an STM32H7 with 480MHz and DMA engines everywhere. It's a 150MHz dual Cortex-M33 with 520KB SRAM. FreeRTOS SMP on this chip has been a debugging tar pit, and the evidence is right there in the journal. Entry 18 alone — wrong FreeRTOS fork, wrong FreeRTOSConfig.h, broken USB enumeration — cost 4 hours and is the kind of thing that will bite every new contributor who tries to build the project.

Here's what I care about: **can I get 1kHz IMU sampling with consistent timing, can I run ESKF at 200-400Hz, and can I fire pyro channels at the right millisecond?**

With the dedicated-core model:

**Sensor timing.** A `repeating_timer` callback on Core 1 gives you hardware-interrupt-driven 1kHz sampling. The Pico SDK timer subsystem uses the RP2350's hardware alarm peripheral with 1µs resolution. If you use negative delay (`add_repeating_timer_us(-1000, callback, ...)`) the SDK measures from the *start* of the previous callback, not the end, giving you consistent period regardless of callback execution time. That's better than `vTaskDelayUntil`, which has tick quantization (1ms at 1000Hz tick rate) and context switch overhead.

Alternatively, and this is what I'd actually recommend for the sensor core: a **tight polling loop** with `time_us_64()`. No interrupts, no preemption, completely deterministic. At 150MHz you burn ~150,000 cycles between 1kHz samples. ESKF prediction costs 60-100µs (~9,000-15,000 cycles). You have massive headroom.

**ESKF/MMAE.** This runs beautifully in the dedicated-core model. The sensor loop becomes:

```
read IMU → ESKF predict → (every 2nd loop) read baro → ESKF baro update → publish state
```

For Titan tier MMAE with 4 parallel ESKFs at ~100µs each = 400µs total, plus sensor read at ~100µs (I2C at 400kHz), you're at 500µs per iteration. That's 50% utilization at 1kHz. Plenty of margin.

**Pyro timing.** For TVC, the control law runs right after the ESKF update on the same core. Sensor-to-actuator latency is literally one loop iteration: 1ms at 1kHz. With FreeRTOS, you're looking at context switch to FusionTask, context switch to ControlTask, plus potential priority inversion — easily 3-5ms. The dedicated-core model is *strictly better* for this use case.

**The ArduPilot pattern itself.** ArduPilot runs a priority-scheduled main loop — but it's not truly preemptive for the flight-critical path. The fast loop (gyro → EKF → attitude controller → motor output) runs as a single unbroken execution, and everything else is scheduled around it. What we're proposing here is essentially the same pattern, just without the RTOS overhead that ArduPilot needs for its much more complex peripheral ecosystem. For RocketChip's scope, the dedicated core *is* the fast loop.

I'm strongly in favor.

---

### Retired NASA/JPL Avionics Lead

I want to address the safety concern head-on, because "we need an RTOS for safety" is a claim I've heard many times, and it's usually backwards.

**FreeRTOS does not make your system safer.** It provides mechanisms (priority scheduling, stack overflow hooks, mutexes) that *can* be used to build safe systems, but it also introduces failure modes that don't exist without it. Let's audit what RocketChip currently gets from FreeRTOS for safety, and what the Pico SDK provides natively:

#### Stack Overflow Detection

**FreeRTOS:** `configCHECK_FOR_STACK_OVERFLOW=2` checks for stack canary corruption at context switch time. Detection is *after the fact* — the overflow has already corrupted memory. The hook function fires, but by then the system state may be unrecoverable. Furthermore, it only triggers at task switch, so an overflow that occurs and is "cleaned up" within a single time slice may go undetected.

**Pico SDK + MPU:** The RP2350's Cortex-M33 has a PMSAv8 MPU with up to 8 configurable regions per security state. You can configure an MPU region at the bottom of each stack as a no-access guard page. An access to this region triggers an immediate `MemManage` fault — **synchronous, at the exact instruction that overflows**, not deferred to next context switch. This is strictly superior for safety.

Implementation cost: ~20 lines of MPU configuration code at startup. One MPU region per core (we only have two execution contexts).

```c
// Configure MPU stack guard (Cortex-M33 PMSAv8)
// Region 0: Stack guard at bottom of Core 1 stack, 256 bytes, no-access
ARM_MPU_SetRegion(0,
    ARM_MPU_RBAR(CORE1_STACK_BOTTOM, ARM_MPU_SH_NON, 0, 0, 0),  // No access
    ARM_MPU_RLAR(CORE1_STACK_BOTTOM + 255, 0)
);
MPU->CTRL = MPU_CTRL_ENABLE_Msk | MPU_CTRL_PRIVDEFENA_Msk;
__DSB();
__ISB();
```

This gives us *better* stack overflow detection than FreeRTOS provides, with zero runtime overhead — the MPU check happens in hardware on every memory access.

#### Watchdog

**FreeRTOS:** No built-in watchdog. The current SAD.md mentions `watchdog_enable(5000, 1)` as future work — this is a *Pico SDK call*, not a FreeRTOS feature. FreeRTOS adds no value here.

**Pico SDK:** `hardware_watchdog` provides the RP2350's hardware watchdog directly. `watchdog_enable()`, `watchdog_update()`, `watchdog_caused_reboot()` — all native SDK functions. In the dedicated-core model, the watchdog pattern is simpler and more robust:

- Core 1 sensor loop kicks the watchdog directly (guaranteed to run every 1ms)
- Core 0 super-loop also kicks periodically
- If either core hangs, watchdog fires

With FreeRTOS, the idle task or a dedicated watchdog task kicks the WDT, but a starved low-priority task won't be detected unless you implement per-task watchdog flags — which is custom code on top of FreeRTOS, not provided by it.

#### Fault Handling

**FreeRTOS:** `vApplicationStackOverflowHook` and `vApplicationMallocFailedHook` — both are post-mortem. The system is already in an undefined state.

**Pico SDK:** The Cortex-M33 fault handlers (`HardFault_Handler`, `MemManage_Handler`, `BusFault_Handler`, `UsageFault_Handler`) are available regardless of RTOS presence. You write the same fault handler code either way. The SDK's `exception_set_exclusive_handler()` or direct vector table manipulation works identically.

Additionally, the RP2350 has the Redundancy Coprocessor (RCP) — a hardware feature for instruction-level fault detection that's completely orthogonal to RTOS choice.

#### Flash Safety

**FreeRTOS:** Flash access during `flash_range_erase()` / `flash_range_program()` is dangerous because both cores must be quiesced. FreeRTOS SMP makes this *harder* because you can't predict which core is running which task at any moment.

**Pico SDK:** `flash_safe_execute()` handles this natively. With the dedicated-core model and `multicore_lockout` API, flash operations are cleaner: Core 0 calls `multicore_lockout_start_blocking()`, Core 1 enters a known-safe spin state, flash operation completes, `multicore_lockout_end_blocking()` releases Core 1. No RTOS task state to worry about.

**My assessment: the Pico SDK provides equivalent or superior safety primitives to FreeRTOS for this application.** The RTOS adds complexity that creates failure modes (entries 3, 8, 9, 10, 12, 18) without providing safety features that the hardware and SDK don't already offer.

I recommend the transition, with the requirement that the following safety features be explicitly implemented:

1. MPU stack guard regions on both cores
2. Hardware watchdog with dual-core kick pattern
3. Cortex-M33 fault handlers with pre-reset flash logging
4. `flash_safe_execute()` for all flash operations

---

### Senior Aerospace Student

I've been tracking the LESSONS_LEARNED entries, and the pattern is clear: FreeRTOS has been the dominant source of debugging time. Let me quantify this from the journal:

| Entry | Issue | Hours | FreeRTOS-Caused? |
|-------|-------|-------|-----------------|
| 1 | Stack overflow (large locals) | 2h | Partially — FreeRTOS task stacks made it worse |
| 3 | BASEPRI blocking USB | 0.5h | Yes — FreeRTOS elevates BASEPRI |
| 7 | ArduPilot expects zeroed memory | 2h | Partially — `operator new` interaction |
| 8 | Cross-core memory visibility | 3h | Yes — FreeRTOS SMP cross-core semantics |
| 9 | Priority inversion / busy-wait | 1h | Yes — FreeRTOS priority model |
| 10 | USB requires scheduler running | 1h | Yes — FreeRTOS + TinyUSB interaction |
| 12 | USB CDC init ordering | 1h | Yes — FreeRTOS + flash + USB interaction |
| 14 | Deleted platform-fix files | 2h | Yes — needed because of FreeRTOS SMP |
| 17 | ODR from macro contradictions | 2h | Partially — ArduPilot + FreeRTOS complexity |
| 18 | Wrong FreeRTOS fork + config | 4h | Yes — entirely FreeRTOS |
| 19 | Task stack overflow during cal | 1h | Yes — FreeRTOS task stack sizing |

That's roughly **15-17 hours of debugging** directly attributable to FreeRTOS, out of maybe 25-30 total documented hours. And that's just what made it into LESSONS_LEARNED — undocumented minor FreeRTOS friction is surely higher.

Now, what does the migration actually cost? Looking at the current codebase:

**Files that need rewriting:**
- `src/main.cpp` — Replace FreeRTOS task creation with `multicore_launch_core1()` + super-loop. The UITask logic stays almost identical, just without `vTaskDelay`.
- `src/tasks/sensor_task.c` — Replace FreeRTOS task entry with a bare function for Core 1. The `process_imu()` and `process_baro()` functions are unchanged.
- `FreeRTOSConfig.h` — Deleted.
- `FreeRTOS-Kernel/` submodule — Removed.
- `FreeRTOS_Kernel_import.cmake` — Removed.

**Files that stay almost identical:**
- All sensor drivers (`icm20948.c`, `baro_dps310.c`, `gps_pa1010d.c`) — Pure I2C, no RTOS dependency
- All calibration code (`calibration_manager.c`, `accel_calibrator.c`, etc.) — Pure math + state machines
- `ws2812_status.c` — PIO-based, no RTOS dependency
- `debug_stream.c` — Currently uses FreeRTOS stream buffer, needs a simple ring buffer replacement

**Files that need minor edits:**
- `CMakeLists.txt` — Remove FreeRTOS references, remove 128KB heap allocation
- `include/rocketchip/config.h` — Remove task priority/stack constants, add core assignment constants
- `docs/` — Update architectural documentation

**Estimated migration effort:** 1-2 focused sessions. The sensor and calibration code — which represents the majority of the working codebase — is RTOS-agnostic.

**Build system simplification:** Removing FreeRTOS eliminates the submodule, the config header, the import cmake file, and the SMP-specific compile definitions. That's less for contributors to get wrong, and the project's `GETTING_STARTED.md` becomes significantly simpler.

For demos and crowdfunding, the dedicated-core model is also easier to explain: "Core 1 reads sensors, Core 0 handles everything else" is a one-sentence architecture. "FreeRTOS SMP with priority-based preemptive scheduling across dual cores with core affinity pinning" requires a paragraph.

I'm in favor. The effort is low, the risk is low (most code is RTOS-agnostic already), and the debugging time savings compound going forward.

---

### ArduPilot Core Contributor (follow-up)

I want to address one thing the Professor mentioned that I want to reinforce with a concrete design. The sensor-core loop for the full Titan tier with MMAE looks like this:

```
Core 1 main loop (1kHz):
┌─────────────────────────────────────────────────────────┐
│ 1. Read IMU via I2C/SPI                     (~100µs)    │
│ 2. Apply calibration                         (~5µs)     │
│ 3. ESKF predict (all bank filters)          (~100-400µs) │
│ 4. If baro ready: ESKF baro update          (~50-200µs)  │
│ 5. If GPS ready: ESKF GPS update            (~50-200µs)  │
│ 6. MMAE weight update + confidence gate     (~20µs)      │
│ 7. If Titan: PID control → servo command    (~10µs)      │
│ 8. Publish fused state to shared buffer     (~1µs)       │
│ 9. Kick watchdog                            (~1µs)       │
│ 10. Wait for next 1ms boundary              (remainder)  │
└─────────────────────────────────────────────────────────┘
Worst case total: ~700µs → 30% headroom at 1kHz
Typical (Core tier, single ESKF, no TVC): ~250µs → 75% headroom
```

Step 10 can be `busy_wait_until(next_deadline)` for tightest timing, or `__wfe()` (wait-for-event) if you want to save power — the next timer alarm wakes the core. Either way, there's no scheduler, no context switch, no priority to get wrong.

The shared buffer (step 8) uses a **sequence-locked double buffer** — the same pattern used in the Linux kernel's `seqlock`:

```c
typedef struct {
    _Atomic uint32_t sequence;    // Odd = write in progress, even = valid
    fused_state_t buffers[2];
} shared_state_t;

// Core 1 writes (only writer, no contention)
void publish_state(shared_state_t* shared, const fused_state_t* state) {
    uint32_t seq = atomic_load_explicit(&shared->sequence, memory_order_relaxed);
    atomic_store_explicit(&shared->sequence, seq + 1, memory_order_release); // Mark odd (writing)
    shared->buffers[((seq + 1) >> 1) & 1] = *state;  // Write to inactive buffer
    atomic_store_explicit(&shared->sequence, seq + 2, memory_order_release); // Mark even (valid)
}

// Core 0 reads (may retry if caught mid-write)
bool read_state(const shared_state_t* shared, fused_state_t* out) {
    uint32_t seq1, seq2;
    do {
        seq1 = atomic_load_explicit(&shared->sequence, memory_order_acquire);
        if (seq1 & 1) continue;  // Write in progress, retry
        *out = shared->buffers[(seq1 >> 1) & 1];
        seq2 = atomic_load_explicit(&shared->sequence, memory_order_acquire);
    } while (seq1 != seq2);  // Retry if sequence changed during read
    return true;
}
```

This is **lock-free, wait-free for the writer, and bounded-wait for the reader.** No mutex, no priority inheritance needed, no risk of the sensor core blocking on a lock held by a lower-priority task. The `memory_order_acquire/release` semantics handle the ARM memory barrier correctly — this is exactly what `std::atomic` was designed for, and it works perfectly on dual Cortex-M33 without any RTOS involvement.

---

### Retired NASA/JPL Avionics Lead (follow-up)

One more thing I want to document explicitly: the **FMEA comparison** between the two architectures for the failure modes we've already encountered.

| Failure Mode | FreeRTOS SMP | Pico SDK Multicore |
|---|---|---|
| Stack overflow | Detected at next context switch (delayed). May corrupt other task's memory first. | MPU fault at exact instruction (immediate). Only one execution context per core, no cross-contamination. |
| Cross-core data visibility | Must use `std::atomic` or memory barriers manually. FreeRTOS primitives add implicit barriers but only at API boundaries (Entry 8). | Same requirement, but simpler: only one shared buffer between cores. The seqlock pattern confines all cross-core communication to one well-audited structure. |
| Priority inversion | Classic RTOS failure mode (Entry 9). Requires mutex with priority inheritance configured correctly. | Does not exist. No priority scheduler, no preemption on either core. |
| USB + flash interaction | Complex init ordering required. Flash ops on any core can break USB IRQ handlers. FreeRTOS SMP makes core prediction harder (Entries 10, 12). | Core 0 owns USB exclusively. Flash ops use `multicore_lockout`. No ambiguity about which core runs what. |
| Wrong RTOS configuration | Entire Entry 18 — wrong fork, wrong config, broken USB. Any new contributor can hit this. | N/A — no RTOS to misconfigure. |
| Task stack sizing | Must estimate per-task. Too small → overflow, too large → waste limited FreeRTOS heap (128KB configured). Discovered only at runtime (Entry 19). | Core 0 gets default linker stack (~2KB+, configurable). Core 1 gets `PICO_CORE1_STACK_SIZE` (default 2KB, configurable). Both are generous and predictable. Large allocations use static or heap. |
| Deadlock | Possible with mutexes. Risk increases as task count grows. | No mutexes in the design. Lock-free data sharing. |
| BASEPRI elevation | FreeRTOS sets BASEPRI to mask interrupts during critical sections. Can block USB if not cleared (Entry 3). | No BASEPRI manipulation. Interrupts remain at natural priorities. |

The dedicated-core model has a **smaller failure mode surface.** Every failure mode that FreeRTOS introduces either doesn't exist in the Pico SDK model or has a simpler mitigation.

---

### Embedded Systems Professor (follow-up)

I want to address the one legitimate concern: **what happens when Core 0's super-loop gets complex?**

Today, Core 0 runs UITask. In the full system, it runs: mission engine, logger, telemetry, CLI, and UI — all cooperatively. If any of these blocks unexpectedly (say, a flash write takes longer than expected, or the radio driver spins), the other tasks starve.

This is a real concern, but FreeRTOS doesn't actually solve it well either. With preemptive scheduling, a blocked high-priority task still starves lower-priority tasks. And cooperative sections within FreeRTOS tasks (which are common — you often can't preempt mid-I2C-transaction or mid-flash-write) have the same problem.

The mitigation is the same in both models: **design each subsystem to be non-blocking.** Specifically:

1. **Logger:** Use double-buffered flash writes with `flash_safe_execute()`. Core 1 fills buffer A while Core 0 writes buffer B. The write is a burst operation that takes ~1-3ms for a 4KB sector erase+program. This is a brief, bounded stall, and it happens at most once per second at typical logging rates.

2. **Telemetry:** LoRa SPI transactions are short (~100µs per packet). The radio handles modulation in hardware. Non-blocking by nature.

3. **Mission Engine:** Pure state machine, sub-microsecond evaluation. No I/O.

4. **CLI/UI:** Already non-blocking (`getchar_timeout_us(0)` polling).

If complexity truly grows to the point where cooperative scheduling is insufficient, the Pico SDK's `async_context` framework provides structured callback-based scheduling without a full RTOS. But for RocketChip's current and planned task set, this is unlikely to be needed.

One structural recommendation: use a **time-sliced super-loop** pattern rather than a naive `while(true)`:

```c
// Core 0 super-loop with time awareness
void core0_main_loop(void) {
    while (true) {
        uint64_t loop_start = time_us_64();

        // Always run (every iteration, ~1ms)
        mission_update();       // State machine eval
        cli_poll();             // Check for input

        // Run at 10Hz (every ~100ms)
        if (time_us_64() - last_telemetry >= 100000) {
            telemetry_update();
            last_telemetry = time_us_64();
        }

        // Run at 50Hz (every ~20ms)
        if (time_us_64() - last_logger >= 20000) {
            logger_update();
            last_logger = time_us_64();
        }

        // Run at 30Hz (every ~33ms)
        if (time_us_64() - last_ui >= 33333) {
            led_update();
            last_ui = time_us_64();
        }

        // Watchdog kick
        watchdog_update();

        // Optional: sleep until next work
        uint64_t elapsed = time_us_64() - loop_start;
        if (elapsed < 1000) {
            sleep_us(1000 - elapsed);
        }
    }
}
```

This is simple, predictable, debuggable, and gives every subsystem guaranteed access at its required rate. If any subsystem overruns, the worst case is that lower-rate tasks slip by one iteration — which is acceptable for all the soft-deadline tasks on Core 0.

---

## Consensus

**Unanimous recommendation: transition from FreeRTOS SMP to Pico SDK multicore (dedicated-core AMP model).**

### Architecture Summary

```
┌─────────────────────────────────────────────────────────┐
│                      CORE 1                              │
│              Deterministic Sensor Core                    │
│                                                          │
│  Tight polling loop @ 1kHz (or hardware timer ISR):      │
│  ┌────────────────────────────────────────────────────┐  │
│  │ Read IMU → Apply Cal → ESKF Predict               │  │
│  │ Read Baro (at divider) → ESKF Baro Update         │  │
│  │ Read GPS (when available) → ESKF GPS Update       │  │
│  │ MMAE Weight Update (Titan)                        │  │
│  │ PID → Servo Command (Titan TVC)                   │  │
│  │ Publish fused state via seqlock double-buffer     │  │
│  │ Kick watchdog                                     │  │
│  └────────────────────────────────────────────────────┘  │
│                                                          │
│  Safety: MPU stack guard, HardFault handler              │
│  Timing: time_us_64() polling or repeating_timer         │
│  I/O: I2C1 (sensors), SPI (future high-rate sensors)    │
│  No printf, no USB, no flash access                     │
└───────────────────────┬─────────────────────────────────┘
                        │ Seqlock double-buffer
                        │ (lock-free, ~100 bytes)
┌───────────────────────┴─────────────────────────────────┐
│                      CORE 0                              │
│              Application + I/O Core                      │
│                                                          │
│  Time-sliced cooperative super-loop:                     │
│  ┌────────────────────────────────────────────────────┐  │
│  │ mission_update()     @ every iteration (~1kHz)    │  │
│  │ cli_poll()           @ every iteration            │  │
│  │ telemetry_update()   @ 10Hz                       │  │
│  │ logger_update()      @ 50Hz                       │  │
│  │ led_update()         @ 30Hz                       │  │
│  │ watchdog_update()    @ every iteration            │  │
│  └────────────────────────────────────────────────────┘  │
│                                                          │
│  Safety: MPU stack guard, HardFault handler              │
│  I/O: USB CDC (CLI), SPI (LoRa radio), QSPI (flash)    │
│  Owns: stdio_init_all(), USB IRQ handlers               │
└─────────────────────────────────────────────────────────┘
```

### Key Decisions

| Aspect | Decision | Rationale |
|--------|----------|-----------|
| Core 1 timing | Polling loop with `time_us_64()` | Zero overhead, sub-µs precision, simplest model |
| Cross-core data | Seqlock double-buffer with `_Atomic` | Lock-free, wait-free for writer, no mutex needed |
| Stack protection | MPU guard regions on both cores | Immediate synchronous fault, superior to FreeRTOS hook |
| Watchdog | SDK `hardware_watchdog`, both cores kick | Same API as planned, no RTOS dependency |
| Flash safety | `flash_safe_execute()` + `multicore_lockout` | SDK-native, deterministic core coordination |
| Core 0 scheduling | Time-sliced cooperative super-loop | Simple, predictable, sufficient for all soft-deadline tasks |
| Inter-core signaling | SDK `multicore_fifo` (freed from FreeRTOS) + doorbells | Available now that FreeRTOS isn't claiming the FIFOs |
| Debug output | Ring buffer + Core 0 flush (replaces FreeRTOS stream buffer) | Same pattern, simpler implementation |

### What Doesn't Change

- All sensor drivers (ICM-20948, DPS310, PA1010D, RFM95W)
- All calibration algorithms and storage
- ESKF/MMAE fusion architecture (FUSION_ARCHITECTURE_DECISION.md still applies)
- Mission Engine design (state machines, event engine, condition evaluator)
- WS2812 NeoPixel driver (PIO-based)
- Coding standards (JSF AV C++ guidelines)
- Build toolchain (CMake + Pico SDK)
- Hardware platform (Adafruit RP2350 HSTX Feather)

### Migration Checklist

- [ ] Remove FreeRTOS-Kernel submodule
- [ ] Remove FreeRTOSConfig.h and FreeRTOS_Kernel_import.cmake
- [ ] Rewrite `src/main.cpp`: `multicore_launch_core1()` + cooperative super-loop
- [ ] Rewrite `src/tasks/sensor_task.c`: bare function for Core 1 polling loop
- [ ] Replace `debug_stream.c` FreeRTOS stream buffer with simple ring buffer
- [ ] Replace `g_dataMutex` (FreeRTOS semaphore) with seqlock or spinlock
- [ ] Update CMakeLists.txt: remove FreeRTOS, remove 128KB heap config
- [ ] Implement MPU stack guard regions on both cores
- [ ] Implement hardware watchdog with dual-core kick
- [ ] Update config.h: remove task priorities/stacks, add core assignment constants
- [ ] Update docs: SAD.md, MULTICORE_RULES.md, TASK_PRIORITIES.md (retire or rewrite)
- [ ] Update PROJECT_STATUS.md
- [ ] Validate: USB CDC, sensor reads, calibration, flash persistence
- [ ] Validate: printf from Core 0 while Core 1 runs sensors (no contention)

### Risk Assessment

| Risk | Likelihood | Impact | Mitigation |
|------|-----------|--------|------------|
| Core 0 super-loop task overrun | Low | Medium — other tasks delayed one iteration | Time budget monitoring, `async_context` as fallback |
| Cross-core data corruption | Low | High — bad fusion state | Seqlock is a proven pattern; single shared structure is auditable |
| Migration introduces regressions | Medium | Low — existing code is mostly RTOS-agnostic | Run same validation checklist as current reboot phase |
| Future need for true preemption | Very Low | Medium — would require adding lightweight scheduler | `async_context` or protothreads available; full task set analysis shows no need |

---

*This document is a council review output. Architectural decision pending project lead approval.*