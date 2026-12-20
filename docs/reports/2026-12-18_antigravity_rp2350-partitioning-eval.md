# RP2350 Spatial and Temporal Partitioning Evaluation

- **Date:** 2026-12-18
- **Author:** Antigravity
- **Scope:** Evaluate spatial (memory) and temporal (timing/CPU/bus) partitioning options on the RP2350 for RocketChip, and define constraints for the Phase 2 internal logging rework.
- **Origin:** `AGENT_WHITEBOARD.md` HIGH PRIORITY row (`2026-12-02`), originating from [`standards/SAFETY_CRITICAL_FILES_EVAL.md`](../../standards/SAFETY_CRITICAL_FILES_EVAL.md) (2026-12-02 entry: finding `G2`, decision `A14`).
- **Tree evaluated:** `7466af0f` (`main`)
- **Status:** Research note (updated 2026-12-19) — kept active on `AGENT_WHITEBOARD.md` for a dedicated partitioning session later. No firmware or Hard-Protected standards files were changed.

> **Claim labels:** Each claim is marked **Fact** (read from code, SDK headers, ELF measurements, or cited standards) or **Inference** (analysis, recommendation, or unmeasured projection).

---

## 1. Origin and Background (What This Evaluation Is About)

This row started on **2026-12-01/02** during the review of [`standards/SAFETY_CRITICAL_FILES.md`](../../standards/SAFETY_CRITICAL_FILES.md) (the list that splits firmware files into `[isolate:safety-critical]` and `[not-safety-critical]`). The review surfaced a structural gap, recorded as finding `G2` and owner decision `A14` in [`standards/SAFETY_CRITICAL_FILES_EVAL.md`](../../standards/SAFETY_CRITICAL_FILES_EVAL.md) and summarized under *"Known limit: one memory domain"* in [`standards/SAFETY_CRITICAL_FILES.md`](../../standards/SAFETY_CRITICAL_FILES.md).

In plain terms, the problem has three parts:

1. **Spatial (memory) problem:** Today every compiled file shares one flat RAM address space on the RP2350. Labeling a file `[not-safety-critical]` (CLI, diagnostics, telemetry display, log formatting) is a paperwork classification only. It does **not** stop a stray pointer or buffer overrun in that file from corrupting Flight Director or ESKF RAM.
2. **Temporal (timing, CPU, and bus) problem:** Core 0 runs a cooperative (non-preemptive) scheduler, and both cores share external Flash and PSRAM through the QMI controller. A slow handler, log drain, or flash write can delay the flight loop or pause Core 1 sensor reads.
3. **Standards rule:** Under `NASA-GB-8719.13 §2.1.6` and `FAA AC 450.141-1A §6.1.1`, if software on one processor is **not** proven to be spatially and temporally isolated, **all** software on that processor inherits the highest safety criticality.

**Why this matters now:** The next major milestone is the **Phase 2 internal logging rework** ([`docs/plans/deferred/TINY2350_AND_LOGGING_PLAN_2026-11-21.md`](../plans/deferred/TINY2350_AND_LOGGING_PLAN_2026-11-21.md), §§18 and 19.1). Phase 2 adds in-flight flash page writes, which create a deliberate temporal stall channel (up to 3 ms per 256-byte page program on W25Q32JV). Those stalls interact directly with Core 1's 1 kHz sensor loop and Core 0's `R-33` ESKF tick timing ([`docs/PROBLEM_REPORTS.md`](../PROBLEM_REPORTS.md)). This evaluation answers what partitioning model RocketChip should use on single-RP2350 boards before Phase 2 logging is built.

### Related Documents
- [`standards/SAFETY_CRITICAL_FILES_EVAL.md`](../../standards/SAFETY_CRITICAL_FILES_EVAL.md) — 2026-12-02 entry (`G2` finding and `A14` owner decision that created this evaluation).
- [`standards/SAFETY_CRITICAL_FILES.md`](../../standards/SAFETY_CRITICAL_FILES.md) — *"Known limit: one memory domain"* and proposed hazard severities (`H1`–`H7`).
- [`docs/plans/deferred/TINY2350_AND_LOGGING_PLAN_2026-11-21.md`](../plans/deferred/TINY2350_AND_LOGGING_PLAN_2026-11-21.md) — Phase 2 internal logging plan (§18 Risks, §19.1 adopted in-flight flash write rule).
- [`docs/PROBLEM_REPORTS.md`](../PROBLEM_REPORTS.md) — `R-33` (ESKF idle-wake timing, `4.685 ms` avg / `74.947 ms` max).
- [`docs/AO_ARCHITECTURE.md`](../AO_ARCHITECTURE.md) — Active Object priorities, tick rates, and `qv_idle_bridge` layout.
- [`docs/MULTICORE_RULES.md`](../MULTICORE_RULES.md) — Current RP2350 dual-core rules, `flash_safe_execute()`, and MPU stack guard setup.
- [`standards/RP2350_ERRATA.md`](../../standards/RP2350_ERRATA.md) — Silicon errata `E3`, `E5`, `E8`, `E11`, and `E27`.

---

## 2. Executive Summary and Recommendation

- **Inference (Recommendation):**
  1. **Baseline architecture — One shared flight-critical domain + low-cost hardware guardrails** *(called "Option B" in Section 6)*: Explicitly treat every compiled file on the RP2350 as part of one unpartitioned flight-critical domain under uniform standards, `-Werror`, and static analysis. Keep the current QP/C QV scheduler (no RTOS rewrite). Add three small hardware/measurement guardrails:
     - Configure unused MPU regions as Execute-Never (`XN`) over data SRAM and the flash log partition.
     - Configure `DMA_MPU` to confine FSK DMA transfers to `g_rxRing`, the TX buffer, and `PIO1` FIFOs.
     - Record Core 0 per-AO and `qv_idle_bridge` worst-case execution time (WCET) high-water marks.
  2. **Phase 2 logging path — Staged Core 0 / Core 1 isolation** *(called "Option C" in Section 6)*:
     - **Stage 2A (build first):** Keep `flash_safe_execute()` 256-byte page programs on Core 0 (<= 3 ms max stall), enable the ICM-20948 hardware FIFO so brief Core 1 pauses lose zero IMU samples, and enforce a measured Core 0 WCET budget (`sum(AO WCETs) + 3 ms <= 9 ms` on the 10 ms QF tick, addressing `R-33`).
     - **Stage 2B (opt-in upgrade after A2 bench shakedown):** Move Core 1's sensor loop, I2C/IMU/baro/GPS drivers, and vector table into SRAM, verify zero flash references at link time, clear `ACCESSCTRL.xip_main.CORE1 = 0` with `ACCESSCTRL.lock.CORE1 = 1`, and enable `PICO_FLASH_ASSUME_CORE1_SAFE=1`.
- **Inference (What to reject):** Reject a **full software isolation rewrite on Core 0** *(RTOS / unprivileged MPU tasks / TrustZone split — "Option A" in Section 6)*. It adds large kernel and IPC complexity while running straight into RP2350 errata (`E3`, `E27`) and single-chip fault modes.
- **Fact (Stale errata doc found):** [`standards/RP2350_ERRATA.md`](../../standards/RP2350_ERRATA.md) lines 361 and 364 still state "We don't use DMA". That is stale because [`src/drivers/sx1276_pio_dma.cpp`](../../src/drivers/sx1276_pio_dma.cpp) claims two DMA channels for FSK bitstream TX/RX. Current usage does **not** trigger `E5` or `E8` (no `CHAIN_TO`, no zero-length transfer), but those rows need an owner-approved update.

---

## 3. Standards Requirements Baseline

- **Fact (`NASA-GB-8719.13 §2.1.6` & `NASA-STD-8739.8B Table 1`, SWE-134 task 4):** Without verified partitioning, all software running on the same processor inherits the highest safety criticality because non-critical code can corrupt critical state.
- **Fact (`FAA AC 450.141-1A §6.1.1` & footnote 2):** Software partitioning on one processor is permitted only if the partitioning mechanism itself is treated as a safety requirement and verified at the highest criticality level on that hardware.
- **Fact (`DO-178C §2.4`):** Partitioning must enforce both **spatial** independence (preventing unauthorized memory or I/O modification) and **temporal** independence (bounding CPU, interrupt, and shared bus/flash stalls).
- **Fact (`MIL-STD-882E w/Change 1`, Task 208.1 & Appendix B.2.2.5a):** Supports functional and physical partitioning of safety-critical functions (SCFs) and safety-related functions (SRFs). Under proposed Catastrophic severities for H1, H2, and H3 ([`standards/SAFETY_CRITICAL_FILES.md`](../../standards/SAFETY_CRITICAL_FILES.md) lines 68–70), autonomous control software maps to SwCI 1.

---

## 4. Current RocketChip Architecture and Measured RP2350 Baseline (`7466af0f`)

### 4.1 Spatial state
- **Fact:** Firmware builds as a single flat Secure Privileged ARMv8-M image (`rp2350-arm-s`). Every compiled translation unit shares one address space ([`standards/SAFETY_CRITICAL_FILES.md`](../../standards/SAFETY_CRITICAL_FILES.md) lines 101–103).
- **Fact ([`src/safety/fault_protection.cpp`](../../src/safety/fault_protection.cpp) lines 224–261):** `mpu_setup_stack_guard()` runs on Core 0 and Core 1 and configures **1 of 8** PMSAv8 MPU regions (Region 0: 32-byte `RO-Priv, XN` guard at `__StackBottom` / `__StackOneBottom`, `PRIVDEFENA = 1`). **7 MPU regions per core remain unused.**
- **Fact ([`CMakeLists.txt`](../../CMakeLists.txt) line 344):** `PICO_USE_STACK_GUARDS=1` enables Cortex-M33 stack-limit registers (`MSPLIM`) alongside the MPU guard.
- **Fact (`memmap_default.ld`, Pico SDK 2.2.0; `hardware/regs/addressmap.h:24-42`):** RP2350 provides 520 KiB SRAM:
  - `SRAM0..3`: 256 KiB striped at `0x20000000`
  - `SRAM4..7`: 256 KiB striped at `0x20040000` (`SRAM_STRIPED_END = 0x20080000`)
  - `SRAM8` (`SCRATCH_X`): 4 KiB at `0x20080000`
  - `SRAM9` (`SCRATCH_Y`): 4 KiB at `0x20081000` (`PICO_STACK_SIZE = 0x1000` places the Core 0 stack here, [`CMakeLists.txt`](../../CMakeLists.txt) line 358)
- **Fact (`check_elf_budget.py` & `arm-none-eabi-nm` on `7466af0f`):**
  - `build_flight`: Flash `361.9 KiB` (`8.8%` of 4 MiB), SRAM `328.6 KiB` (`63.2%` of 520 KiB; `data=0 bss=336456`).
  - `build_flight_field`: Flash `334.5 KiB` (`8.2%`), SRAM `323.1 KiB` (`62.1%`; `data=0 bss=330860`).
  - `build_station_flight`: Flash `375.8 KiB` (`9.2%`), SRAM `120.5 KiB` (`23.2%`).
  - `build_station_flight_field`: Flash `337.7 KiB` (`8.2%`), SRAM `119.4 KiB` (`23.0%`).
  - Largest vehicle `build_flight` BSS allocations: `g_sramRingBuf` (`204,800 B`), `g_eskfBuffer` (`68,000 B`), `rc_log` `g_ringE` (`8,192 B`), `core1_stack` (`4,096 B`), `g_sectorBuf` (`4,096 B`).
- **Fact ([`src/drivers/sx1276_pio_dma.cpp`](../../src/drivers/sx1276_pio_dma.cpp) lines 259–260, 399–415):** FSK bitstream mode claims 2 DMA channels (`tx_dma`, `rx_dma`). `rx_dma` writes into the aligned 2,048-byte `g_rxRing` ring buffer from `PIO1` RX FIFO. `tx_dma` reads linearly from TX words into `PIO1` TX FIFO. `dma_hw->mpu_region[0..7]` is not configured today.

### 4.2 Temporal state
- **Fact ([`docs/AO_ARCHITECTURE.md`](../AO_ARCHITECTURE.md) lines 22–32, [`src/main.cpp`](../../src/main.cpp) lines 481–591):** Core 0 runs the cooperative QP/C **QV** scheduler with 9 vehicle Active Objects (100 Hz / 10 ms QF base tick) plus `qv_idle_bridge`.
- **Fact ([`docs/PROBLEM_REPORTS.md`](../PROBLEM_REPORTS.md) `R-33`):** On vehicle hardware, `eskf_runner_tick()` in `qv_idle_bridge` measured `4.685 ms` avg (`246 us` predict + `4.439 ms` remainder) and `74.947 ms` max, pacing fusion at ~116 Hz instead of 200 Hz.
- **Fact ([`src/core1/sensor_core1.cpp`](../../src/core1/sensor_core1.cpp) lines 604–636):** Core 1 runs a 1 kHz sensor loop (`I2C0` IMU/baro/GPS), publishes snapshots via `sensor_seqlock.h`, and registers `multicore_lockout_victim_init()`.
- **Fact ([`src/logging/flash_flush.cpp`](../../src/logging/flash_flush.cpp) lines 51–85; Pico SDK `pico_flash/flash.c:109-191`):** `PICO_FLASH_ASSUME_CORE1_SAFE` is not set. Every `flash_safe_execute()` call pauses Core 1 and masks Core 0 interrupts for each 256-byte page program (~0.4 ms typ / 3 ms max on W25Q32JV) or 4 KB sector erase (30–400 ms). Both QMI CS0 (Flash) and CS1 (PSRAM) stall during flash operations.
- **Fact ([`src/main.cpp`](../../src/main.cpp) lines 346–368, [`src/drivers/sx1276_pio_dma.cpp`](../../src/drivers/sx1276_pio_dma.cpp) lines 253–267):** **PIO2** operates independently of both ARM cores (heartbeat watchdog, RF TX kill SM3, and optional WIP backup deploy timers).

---

## 5. RP2350 Hardware Partitioning Mechanisms and Errata

### 5.1 Available hardware blocks (Pico SDK 2.2.0 headers)

| Mechanism | SDK Header | Capability | Key Limit |
|---|---|---|---|
| Per-core PMSAv8 MPU | `hardware/structs/mpu.h` | `DREGION = 8` regions per core, 32 B granularity, `XN` bit enforced in Privileged mode | **No Privileged no-access AP encoding** (`R-3`, [`src/safety/fault_protection.cpp`](../../src/safety/fault_protection.cpp) lines 192–205): Privileged code can always read `RO-Priv` regions and still has full access via `PRIVDEFENA = 1`. |
| TrustZone `SAU` + `ACCESSCTRL` | `hardware/regs/m33.h`, `hardware/structs/accessctrl.h` | `SREGION = 8` SAU regions; `ACCESSCTRL` gates `CORE0`, `CORE1`, `DMA`, `DBG`, `SP/SU/NSP/NSU` for `sram[10]`, `xip_main`, `pio[3]`, `dma`, `i2c[2]`, `spi[2]`, `uart[2]`, `usbctrl`, `gpio_nsmask[2]`, plus `force_core_ns` and one-way `lock` | TrustZone split requires a Secure/Non-Secure firmware ABI, separate vector tables, and separate SDK runtime support. `E3` affects A2 QFN-60 Non-Secure `PADS`. |
| `DMA_MPU` | `hardware/structs/dma.h` | `mpu_region[8]`, `mpu_ctrl`, `seccfg_ch[16]` | Protects only against DMA master mis-addressing; does not isolate CPU pointers. |
| `BUSCTRL` | `hardware/structs/busctrl.h` | `priority` register + 4 saturating contention counters (`counter[0..3]`) | `E27` invalidates `BUS_PRIORITY` arbitration across A2/A3/A4. Performance counters remain usable for measurement. |

### 5.2 Silicon errata constraints ([`standards/RP2350_ERRATA.md`](../../standards/RP2350_ERRATA.md))

- **Fact (`E3`, A2 QFN-60 only):** Affects **Feather (vehicle)** and **Tiny 2350** (both RP2350A stepping A2). Does not affect Fruit Jam (station, A4 QFN-80) or Forgix (A4). Rules out TrustZone Non-Secure `PADS` register partitioning on current A2 flight hardware. Secure-mode master bits (`ACCESSCTRL.xip_main.CORE1`, `ACCESSCTRL.pio[2]`) do not rely on Non-Secure `PADS`. **Inference:** verify those specific bits directly on A2 silicon before relying on them in Stage 2B.
- **Fact (`E27`, A2/A3/A4):** `BUS_PRIORITY` wrong-wire affects all boards in our stock. Do not rely on `BUSCTRL_BUS_PRIORITY` for temporal bus isolation. Use `BUSCTRL_PERFCTR0..3` only to measure bus contention.
- **Fact (`E11`, XIP cache clean by set/way):** Handled by SDK `xip_cache_clean_all()` ([`src/logging/flash_flush.cpp`](../../src/logging/flash_flush.cpp) line 341). Do not introduce raw per-line cache clean operations.
- **Fact (`E5` and `E8`, DMA `CHAIN_TO` + `ABORT` / zero-length `CHAIN_TO`, A2/A3/A4):** Verified in [`src/drivers/sx1276_pio_dma.cpp`](../../src/drivers/sx1276_pio_dma.cpp) that neither channel sets `CHAIN_TO` and `sx1276_pio_tx_start()` / `sx1276_pio_tx_feed_slice()` reject `word_count == 0U` (lines 296, 331). **Fact:** [`standards/RP2350_ERRATA.md`](../../standards/RP2350_ERRATA.md) lines 361 and 364 still say "We don't use DMA" and are stale (not modified here because `RP2350_ERRATA.md` is Hard-Protected).

---

## 6. Trade Study of Partitioning Options

> **Note:** Options A–D below are the four candidate RP2350 architectural paths **defined in this report** to answer `A14` / `G2`. They do not refer to lettered options in another document.

### 6.1 Plain-English Description of Each Candidate Path

- **Option A — Full software isolation on Core 0 (RTOS / unprivileged MPU / TrustZone rewrite):** Replace the cooperative QP/C QV scheduler with a preemptive RTOS or Secure/Non-Secure TrustZone split so "non-critical" tasks run unprivileged behind MPU/SAU walls. **Why rejected:** Huge rewrite of QP/C, Pico SDK drivers, TinyUSB, and IPC. Still hits RP2350 silicon limits (`E3` blocks Non-Secure `PADS` on A2 Feather/Tiny; `E27` blocks bus priority), and under `FAA AC 450.141-1A §6.1.1` the isolation kernel itself must be verified to the highest criticality level. Delays Phase 2 logging by months.
- **Option B — One shared flight-critical domain + low-cost hardware guardrails *(Recommended baseline)*:** Keep the current QP/C QV architecture and honestly state that all compiled files share one flight-critical domain (keeping uniform coding standards, `-Werror`, static analysis, and reviews across every file, per `NASA-GB-8719.13 §2.1.6`). Add three low-cost, zero-RTOS hardware/measurement guardrails:
  1. Unused PMSAv8 MPU regions set to Execute-Never (`XN`) on data SRAM and the flash log region.
  2. `DMA_MPU` rules confining FSK DMA channels to `g_rxRing`, the TX buffer, and `PIO1` FIFOs.
  3. Per-AO and `qv_idle_bridge` WCET high-water marks to enforce temporal budgets.
- **Option C — Split Core 0 vs. Core 1 for in-flight flash writes *(Staged into Phase 2 logging)*:** Isolate Core 1's 1 kHz sensor acquisition from Core 0's flash page programs in two stages:
  - **Stage 2A (build first):** Use normal `flash_safe_execute()` 256-byte page programs on Core 0 (<= 3 ms max stall), enable the ICM-20948 hardware FIFO so brief Core 1 pauses lose zero IMU samples, and bound Core 0's tick budget (`R-33`).
  - **Stage 2B (opt-in upgrade after A2 bench shakedown):** Place Core 1's code, drivers, and vector table in SRAM, prove zero flash references at link time, lock `ACCESSCTRL.xip_main.CORE1 = 0`, and enable `PICO_FLASH_ASSUME_CORE1_SAFE=1` so flash writes never pause Core 1.
- **Option D — Two separate microcontrollers *(Future dual-board / Gemini tier)*:** Put flight-critical control on one MCU and logging/radio/CLI on a second MCU. Strongest physical isolation, but out of scope for current single-RP2350 hardware (Feather, Tiny 2350, Fruit Jam).

### 6.2 Side-by-Side Comparison

| Option | Spatial Isolation | Temporal Isolation | Errata Exposure | Cost & Verification Burden | Certification Credit | Fit for Phase 2 Logging |
|---|---|---|---|---|---|---|
| **A. Full software isolation on Core 0** (RTOS / unprivileged MPU / TrustZone) | Moderate (unprivileged tasks blocked; still one chip) | Moderate (preemptive scheduling; still shares QMI Flash/PSRAM) | High (`E3` blocks NS `PADS` on A2; `E27` blocks bus priority) | Very high: rewrites QP/C QV, drivers, IPC, and TinyUSB | Partial; must verify the RTOS/TrustZone kernel at SwCI 1 | Poor: delays Phase 2 logging by months |
| **B. One shared domain + hardware guardrails** *(Recommended base)* | Explicit single memory domain; `XN` MPU + `DMA_MPU` catch jumps/DMA bugs | Measured Core 0 AO WCET budgets + 256 B flash page cap | Low (avoids NS `PADS`, `BUS_PRIORITY`, and `E5`/`E8`) | Low: keeps QP/C QV; small MPU/DMA config + WCET counters | Honest compliance: uniform rigor across all TUs (`NASA-GB-8719.13 §2.1.6`) | Good: immediately unblocks Stage 2A |
| **C. Split Core 0 vs. Core 1 for flash writes** *(Staged: 2A then 2B)* | Core 1 physically blocked from XIP flash (in 2B); SRAM still shared unless split | Strong for Core 1: zero flash-write stalls on sensor loop (in 2B) | Medium: must verify Secure `ACCESSCTRL` bits on A2 silicon | Medium: SRAM placement, vector copy, dedicated bench shakedown | Strong temporal argument for sensor acquisition during logging | Best long-term target (Stage 2B) |
| **D. Two separate MCUs** (future dual-board / Gemini tier) | Full physical isolation | Full physical isolation | None cross-domain | High hardware/board change | Strongest (`MIL-STD-882E` App. B.2.2.5a) | Out of scope for single-RP2350 Phase 2 |

### 6.3 Recommended Architecture: Shared-Domain Guardrails + Staged Core 0 / Core 1 Split

```mermaid
flowchart TD
    subgraph Core0["Core 0 — Cooperative QP/C QV (Single Flight-Critical Domain)"]
        QV["9 Active Objects + qv_idle_bridge"]
        WCET["WCET High-Water Marks (sum + 3 ms <= 9 ms)"]
        MPU0["MPU: Stack Guard + Data/Log-Flash XN"]
        FLASH["Single Flash Writer (256 B page program)"]
    end

    subgraph Core1["Core 1 — 1 kHz Sensor Loop"]
        SENS["I2C0: ICM-20948 (FIFO in 2A) + DPS310 + PA1010D"]
        MPU1["MPU: Stack Guard + XN"]
        S2B["Stage 2B: SRAM Code/Vec + ACCESSCTRL.xip_main.CORE1=0"]
    end

    subgraph DMA_BLK["RP2350 DMA"]
        FSKDMA["tx_dma / rx_dma (FSK PIO1)"]
        DMAMPU["DMA_MPU: Confine to g_rxRing / TX buf + PIO1 FIFOs"]
    end

    subgraph PIO2_BLK["PIO2 — Autonomous Safety Domain"]
        WD["Heartbeat Watchdog + RF TX Kill SM3 + WIP Backup Timers"]
    end

    SENS -->|"seqlock (no heap)"| QV
    FLASH -->|"2A: lockout <= 3 ms / 2B: no lockout"| Core1
    FSKDMA --- DMAMPU
    QV -->|"heartbeat feed"| WD
```

---

## 7. Implications for Phase 2 Internal Logging Rework

These constraints match [`docs/plans/deferred/TINY2350_AND_LOGGING_PLAN_2026-11-21.md`](../plans/deferred/TINY2350_AND_LOGGING_PLAN_2026-11-21.md) §19.1 (owner decision 2026-11-22: measured-stall-budget is the working path until Core 1 SRAM execution completes a bench shakedown):

1. **Stage 2A (build first):**
   - Keep `flash_safe_execute()` limited to 256-byte pre-erased page programs while `ARMED` (<= 3 ms max on W25Q32JV; zero erases while `ARMED`).
   - Enable the **ICM-20948 hardware FIFO** so a 3 ms Core 1 pause loses zero 1 kHz IMU samples.
   - Profile and bound `eskf_runner_tick()` (`R-33`: currently `4.685 ms` avg / `74.947 ms` max) and enforce a measured Core 0 budget (`sum(AO WCETs) + 3 ms <= 9 ms` on the 10 ms QF tick).
2. **Stage 2B (after Stage 2A is verified):**
   - Place Core 1's sensor loop, `i2c_master`, IMU/baro/GPS drivers, and Core 1 vector table in SRAM.
   - Verify zero XIP/flash symbols in Core 1's call graph at link time.
   - Clear `ACCESSCTRL.xip_main.CORE1 = 0` and set `ACCESSCTRL.lock.CORE1 = 1` (bench-verified on A2 silicon first).
   - Enable `PICO_FLASH_ASSUME_CORE1_SAFE=1` only after the link check and hardware lock pass.
3. **Low-cost spatial/temporal guardrails (recommended small PR before or alongside Phase 2):**
   - Configure unused PMSAv8 MPU regions on both cores as `XN` over data SRAM (`0x20000000..0x20081FFF`, except any intentional SRAM code region in Stage 2B) and over the flash log partition (`0x10080000..end`).
   - Configure `dma_hw->mpu_region[]` to confine `sx1276_pio_dma` channels to `g_rxRing`, the TX word buffer, and `PIO1` FIFOs.
   - Add per-AO and `qv_idle_bridge` WCET high-water marks to `diag_stats` / `flash_gate` (and optionally read `BUSCTRL_PERFCTR0..3` during Stage 2B bring-up).

---

## 8. Follow-Up Research Notes (2026-12-19)

### 8.1 Standards Proportionality and Formal NASA / Aerospace MCU Mission Comparison

- **Fact (Regulatory scope):**
  - `FAA AC 450.141-1A` applies to **commercial** launch and reentry licenses under `14 CFR Part 450`, not amateur rockets under `14 CFR Part 101`.
  - `DO-178C` governs certified commercial aviation software.
  - Under `NASA NPR 7150.2D`, CubeSats and SmallSats are normally **Class D**, except software routines that directly control hazards (pyro, propulsion, inhibits), which become **Class D Safety-Critical (`SWE-134`)**.
  - RocketChip cites `NASA-GB-8719.13 §2.1.6` and `FAA AC 450.141-1A §6.1.1` because the physical shared-RAM failure mode holds on any MCU, regardless of legal applicability.

- **Fact (Formal aerospace MCU missions):**

| Formal Mission / Platform | Hardware | How Separation Is Done |
|---|---|---|
| **NASA Ingenuity** (Mars Helicopter) | Qualcomm Snapdragon (Linux) + **2× TI TMS570** (Cortex-R lockstep, ECC, MPU) + **Microsemi ProASIC3L FPGA** | **Physical three-domain split:** Linux runs vision nav and telemetry; the lockstep TMS570 MCUs run deterministic 500 Hz IMU and rotor control; the FPGA acts as an independent hardware watchdog, arbiter, and actuator bridge. |
| **NASA Hybrid SmallSats** (Vorago **VA41630 / VA10820** + SoC/FPGA) | Rad-hard Cortex-M4/M0 supervisor (EDAC SRAM) + COTS SoC/FPGA | **Physical two-chip split:** The rad-hard MCU sits directly on power, safe-mode, and inhibit lines and can power-cycle the main SoC. |
| **JPL Lunar Flashlight / NEA Scout / BioSentinel** (deep-space 6U CubeSats) | Rad-hard C&DH (**GR712RC** dual-core LEON3FT running **F´**, or **UT699**) + **subsystem MCUs** | **Physical subsystem split:** Propulsion, EPS, and ADCS run on separate localized MCUs over CAN/SPI/I2C instead of sharing one MCU's RAM with payload or mission software. |
| **Single-MCU CubeSat / subsystem nodes** (Vorago VA41630 OBC, NASA JSC R5 STM32 nodes) | Single Cortex-M0/M4/M7 (FreeRTOS or bare executive) | **Uniform single domain:** No TrustZone or ARINC-653 hypervisor inside the Cortex-M. Keeps the MCU codebase small and uniform under Class D / Class D-SC (`SWE-134`) rigor, backed by hardware watchdogs and hardware inhibits. |

- **Fact (Non-NASA MCU flight controllers for comparison):**

| Project / Platform | MCU / Architecture | How Partitioning Is Handled |
|---|---|---|
| **Altus Metrum TeleMega** (HPR flight computer) | STM32L151, AltOS (**cooperative non-preemptive**, like QV) | Single flat memory space. No MPU task isolation. Relies on small clean code, `Idle` vs. `Flight` mode gating, and hardware pyro isolation (separate pyro rail, FETs, tilt lockout). |
| **ArduPilot** (UAV autopilot) | STM32F4/F7/H7, ChibiOS | Single flat memory space. Uses the STM32 MPU for stack guards, cache rules, and illegal-write traps rather than unprivileged task partitioning. |
| **PX4** (UAV autopilot) | STM32, NuttX (`CONFIG_BUILD_FLAT`) | Standard Pixhawk builds run flat for performance, using the MPU mainly for stack guards and memory attributes. |
| **OreSat** (CubeSat) | STM32F0/F4 (ChibiOS) + separate Linux SoC | Uses physical separation across MCUs over CANopen rather than heavy MPU walls inside one STM32. |

- **Inference (Gemini conclusion):** Formal missions almost never build heavy intra-core hypervisors or TrustZone inside one Cortex-M microcontroller. On single-RP2350 boards (Feather, Tiny 2350), treating all compiled code as one flight-critical domain with uniform rigor plus lightweight on-chip guardrails matches real single-MCU aerospace practice. When true fault-containment separation is desired, physical multi-chip separation (**Gemini dual-MCU tier**) is the proven formal aerospace solution.

### 8.2 RP2350 Design Intent: SRAM Banks, `ACCESSCTRL`, `FORCE_CORE_NS`, and ARM TrustZone-M ("Trust Mode")

- **Fact (10 SRAM banks):** RP2350 divides SRAM into `SRAM0..3` (256 KiB 4-way striped at `0x20000000`), `SRAM4..7` (256 KiB 4-way striped at `0x20040000`), `SRAM8` (`SCRATCH_X`, 4 KiB), and `SRAM9` (`SCRATCH_Y`, 4 KiB). These banks were built primarily for parallel multi-master bus bandwidth and dedicated per-core scratch/stack banks. Having an independent `ACCESSCTRL_SRAM0..9` register on every bank also enables per-bank security or master isolation.
- **Fact (ARM TrustZone-M):** Both Cortex-M33 cores implement ARM TrustZone for ARMv8-M (`rp2350-arm-s` Secure vs. `rp2350-arm-ns` Non-Secure). It splits execution into two hardware worlds (**Secure** and **Non-Secure**), each with its own stack pointer, vector table, and 8-region MPU:
  - Inside each core, the 8-region **SAU** (Security Attribution Unit) defines Secure vs. Non-Secure address ranges.
  - On the chip bus, **`ACCESSCTRL`** controls which SRAM banks, GPIO pins (`GPIO_NSMASK`), PIO blocks, DMA channels, and peripherals Non-Secure code can touch, with one-way `LOCK` bits until chip reset.
  - Non-Secure code can enter Secure code only through explicit hardware gateway instructions (`SG`); illegal accesses trigger a hardware fault.
  - TrustZone-M was designed mainly for cybersecurity (protecting OTP keys, secure boot, and crypto from untrusted code).
- **Fact (`ACCESSCTRL.FORCE_CORE_NS`):** Contains a bit for **`CORE1`** only (`hardware/structs/accessctrl.h:38`). Raspberry Pi explicitly added it for asymmetric dual-core TrustZone isolation: Core 0 runs as the trusted Secure core, and Core 1 is permanently forced Non-Secure on the bus.
- **Fact (Practical TrustZone limits on current boards):**
  - Erratum `E3` ([`standards/RP2350_ERRATA.md`](../../standards/RP2350_ERRATA.md) line 359) affects stepping **A2 QFN-60** (both Feather and Tiny 2350) for Non-Secure `PADS` register protection. Fixed on A4 (Fruit Jam, Forgix).
  - Pico SDK defaults to single-image Secure mode (`rp2350-arm-s`). TrustZone requires a two-image build and an explicit Non-Secure Callable (`NSC`) gateway ABI.
  - Because `FORCE_CORE_NS` applies only to **Core 1**, placing USB/CLI/comms in Non-Secure mode would require initializing USB (`stdio_usb_init()`) on Core 1.
- **Fact (Secure-mode master bits):** Even without TrustZone Non-Secure mode, every `ACCESSCTRL` register provides separate `CORE0`, `CORE1`, `DMA`, and `DBG` enable bits plus one-way `LOCK` bits until chip reset. Any reliance on these bits on A2 Feather/Tiny boards must be bench-verified against `E3`.

### 8.3 Asymmetric Core 0 vs. Core 1 Option: Safety Core vs. I/O Core (For Dedicated Future Session)

- **Fact (Current legacy split):** Today's core split grew out of load balancing: **Core 0** runs Flight Director, ESKF, pyro decisions, USB TinyUSB, CLI menus, ANSI dashboard, Starcom/radio, and flash writes, while **Core 1** only polls `I2C0` sensors (and sits idle on Station).
- **Inference (Safety-first asymmetric split):**
  - **Core 1 = Flight Safety Core:** Owns `I2C0` sensors + ESKF/Mahony + Flight Director + `PIO2` safety triggers + watchdog feed. Lives in `SRAM4..7` (`0x20040000`, 256 KiB; ~90 KiB used today). Runs zero USB, CLI, radio stack, or flash writes.
  - **Core 0 = Comms / Logging / I/O Core:** Owns USB TinyUSB (SDK pins USB IRQs to Core 0), CLI/RC_OS, Starcom/FSK radio + DMA, Telemetry, LEDs, and Flight Logging + flash writes. Lives in `SRAM0..3` (`0x20000000`, 256 KiB; ~230 KiB used today).
  - **Shared interface:** Narrow mailbox/seqlock in `SCRATCH_X` (`SRAM8`, 4 KiB) plus the hardware multicore FIFO.
  - **Hardware walls via `ACCESSCTRL`:** Block Core 0 writes to `SRAM4..7`, restrict `PIO2` writes to Core 1 only, and clear/lock `xip_main.CORE1 = 0` (when Core 1 runs from SRAM) so Core 0 flash writes never pause Core 1.
- **Prerequisites before adopting:** Custom linker script (`RAM_IO` vs. `RAM_SAFETY`), A2 silicon verification of Secure `ACCESSCTRL` master bits, and `R-33` ESKF tick profiling/optimization so Core 1 has CPU headroom for both sensors and ESKF/FD.

### 8.4 Clarification of "Hardware Guardrails" (Zero New External Hardware)

- **Fact:** None of the baseline or Phase 2 guardrails require new external hardware or PCB changes. All four use blocks already built into the on-board RP2350 and ICM-20948 silicon:
  1. **RP2350 PMSAv8 MPU** (7 of 8 regions per core currently unused): Execute-Never (`XN`) on data SRAM and log flash.
  2. **RP2350 `DMA_MPU`** (8 regions, currently off): Confine FSK DMA channels to `g_rxRing`, the TX buffer, and `PIO1` FIFOs.
  3. **RP2350 `ACCESSCTRL`** (Stage 2B or future Safety-Core split): Hardware bus-master firewall with one-way `LOCK` bits.
  4. **ICM-20948 built-in FIFO:** Buffers 1 kHz IMU samples inside the sensor during `<= 3 ms` flash writes so zero samples are lost.
- Only Option D (**Gemini dual-MCU**) introduces external hardware.

---

## 9. Open Decisions for Dedicated Session / Owner Sign-Off

1. **Accept one shared flight-critical domain + low-cost hardware guardrails (and reject a Core 0 RTOS/TrustZone rewrite):** Confirm keeping QP/C QV with uniform standards/static analysis across all compiled files, plus the small MPU `XN`, `DMA_MPU`, and Core 0 WCET guardrails.
2. **Approve the two-stage Core 0 / Core 1 approach for Phase 2 logging:** Stage 2A first (measured stall budget + ICM-20948 FIFO + `R-33` WCET bounding); Stage 2B later (Core 1 SRAM + `ACCESSCTRL.xip_main.CORE1 = 0` + `PICO_FLASH_ASSUME_CORE1_SAFE=1` after A2 bench verification).
3. **Approve updating Hard-Protected [`standards/RP2350_ERRATA.md`](../../standards/RP2350_ERRATA.md):** Update rows `E5` and `E8` from "We don't use DMA" to note [`src/drivers/sx1276_pio_dma.cpp`](../../src/drivers/sx1276_pio_dma.cpp) (two DMA channels; no `CHAIN_TO`, zero-length transfers rejected; not triggered).
