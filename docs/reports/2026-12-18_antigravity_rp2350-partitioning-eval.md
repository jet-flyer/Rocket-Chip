# RP2350 Spatial and Temporal Partitioning Evaluation

- **Date:** 2026-12-18
- **Author:** Antigravity
- **Scope:** Evaluate spatial and temporal partitioning options on the RP2350 for RocketChip (`AGENT_WHITEBOARD.md` HIGH PRIORITY row; `standards/SAFETY_CRITICAL_FILES_EVAL.md` G2 / A14), and define constraints for the Phase 2 internal logging rework (`docs/plans/deferred/TINY2350_AND_LOGGING_PLAN_2026-11-21.md`).
- **Tree evaluated:** `7466af0f` (`main`)
- **Status:** Evaluation report — pending owner sign-off. No firmware or Hard-Protected standards files were changed.

> **Claim labels:** Each claim is marked **Fact** (read from code, SDK headers, ELF measurements, or cited standards) or **Inference** (analysis, recommendation, or unmeasured projection).

---

## 1. Executive Summary and Recommendation

- **Inference (Recommendation):** Adopt **Option B** (explicitly accept one unpartitioned flight-critical software domain with uniform standards and static analysis across all compiled translation units, plus low-cost RP2350 hardware guardrails) paired with **staged Option C** for Phase 2 internal logging:
  1. **Stage 2A (immediate Phase 2 path):** Keep `flash_safe_execute()` 256-byte page programs on Core 0 (<= 3 ms max stall), enable the ICM-20948 hardware FIFO so brief Core 1 pauses lose zero IMU samples, and enforce a measured Core 0 worst-case execution time (WCET) budget (`sum(AO WCETs) + 3 ms <= 9 ms` on the 10 ms QF tick, addressing `R-33`).
  2. **Stage 2B (opt-in upgrade after bench shakedown):** Move Core 1's sensor loop, I2C/IMU/baro/GPS drivers, and vector table into SRAM, verify zero flash references at link time, clear `ACCESSCTRL.xip_main.CORE1 = 0` with `ACCESSCTRL.lock.CORE1 = 1` (verified on A2 hardware), and enable `PICO_FLASH_ASSUME_CORE1_SAFE=1`.
- **Inference:** Reject **Option A** (intra-core unprivileged MPU or TrustZone RTOS rewrite) for single-RP2350 hardware. It introduces large scheduler and IPC complexity while failing to provide true memory isolation under RP2350 silicon constraints (`E3`, `E27`) and single-chip fault modes.
- **Fact (Stale errata doc found):** `standards/RP2350_ERRATA.md:361,364` states "We don't use DMA", which is stale because `src/drivers/sx1276_pio_dma.cpp` claims two DMA channels for FSK bitstream TX/RX. Current usage does **not** trigger `E5` or `E8` (no `CHAIN_TO`, no zero-length transfer), but those rows require an owner-approved update.

---

## 2. Standards Requirements Baseline

- **Fact (`NASA-GB-8719.13 §2.1.6` & `NASA-STD-8739.8B Table 1`, SWE-134 task 4):** Without verified partitioning, all software running on the same processor inherits the highest safety criticality because non-critical code can corrupt critical state.
- **Fact (`FAA AC 450.141-1A §6.1.1` & footnote 2):** Software partitioning on one processor is permitted only if the partitioning mechanism itself is treated as a safety requirement and verified at the highest criticality level on that hardware.
- **Fact (`DO-178C §2.4`):** Partitioning must enforce both **spatial** independence (preventing unauthorized memory or I/O modification) and **temporal** independence (bounding CPU, interrupt, and shared bus/flash stalls).
- **Fact (`MIL-STD-882E w/Change 1`, Task 208.1 & Appendix B.2.2.5a):** Supports functional and physical partitioning of safety-critical functions (SCFs) and safety-related functions (SRFs). Under proposed Catastrophic severities for H1, H2, and H3 (`standards/SAFETY_CRITICAL_FILES.md:68-70`), autonomous control software maps to SwCI 1.

---

## 3. Current RocketChip Architecture and Measured RP2350 Baseline (`7466af0f`)

### 3.1 Spatial state
- **Fact:** Firmware builds as a single flat Secure Privileged ARMv8-M image (`rp2350-arm-s`). Every compiled translation unit shares one address space (`standards/SAFETY_CRITICAL_FILES.md:101-103`).
- **Fact (`src/safety/fault_protection.cpp:224-261`):** `mpu_setup_stack_guard()` runs on Core 0 and Core 1 and configures **1 of 8** PMSAv8 MPU regions (Region 0: 32-byte `RO-Priv, XN` guard at `__StackBottom` / `__StackOneBottom`, `PRIVDEFENA = 1`). **7 MPU regions per core remain unused.**
- **Fact (`CMakeLists.txt:344`):** `PICO_USE_STACK_GUARDS=1` enables Cortex-M33 stack-limit registers (`MSPLIM`) alongside the MPU guard.
- **Fact (`memmap_default.ld`, Pico SDK 2.2.0; `hardware/regs/addressmap.h:24-42`):** RP2350 provides 520 KiB SRAM:
  - `SRAM0..3`: 256 KiB striped at `0x20000000`
  - `SRAM4..7`: 256 KiB striped at `0x20040000` (`SRAM_STRIPED_END = 0x20080000`)
  - `SRAM8` (`SCRATCH_X`): 4 KiB at `0x20080000`
  - `SRAM9` (`SCRATCH_Y`): 4 KiB at `0x20081000` (`PICO_STACK_SIZE = 0x1000` places the Core 0 stack here, `CMakeLists.txt:358`)
- **Fact (`check_elf_budget.py` & `arm-none-eabi-nm` on `7466af0f`):**
  - `build_flight`: Flash `361.9 KiB` (`8.8%` of 4 MiB), SRAM `328.6 KiB` (`63.2%` of 520 KiB; `data=0 bss=336456`).
  - `build_flight_field`: Flash `334.5 KiB` (`8.2%`), SRAM `323.1 KiB` (`62.1%`; `data=0 bss=330860`).
  - `build_station_flight`: Flash `375.8 KiB` (`9.2%`), SRAM `120.5 KiB` (`23.2%`).
  - `build_station_flight_field`: Flash `337.7 KiB` (`8.2%`), SRAM `119.4 KiB` (`23.0%`).
  - Largest vehicle `build_flight` BSS allocations: `g_sramRingBuf` (`204,800 B`), `g_eskfBuffer` (`68,000 B`), `rc_log` `g_ringE` (`8,192 B`), `core1_stack` (`4,096 B`), `g_sectorBuf` (`4,096 B`).
- **Fact (`src/drivers/sx1276_pio_dma.cpp:259-260, 399-415`):** FSK bitstream mode claims 2 DMA channels (`tx_dma`, `rx_dma`). `rx_dma` writes into the aligned 2,048-byte `g_rxRing` ring buffer from `PIO1` RX FIFO. `tx_dma` reads linearly from TX words into `PIO1` TX FIFO. `dma_hw->mpu_region[0..7]` is not configured today.

### 3.2 Temporal state
- **Fact (`docs/AO_ARCHITECTURE.md:22-32`, `src/main.cpp:481-591`):** Core 0 runs the cooperative QP/C **QV** scheduler with 9 vehicle Active Objects (100 Hz / 10 ms QF base tick) plus `qv_idle_bridge`.
- **Fact (`docs/PROBLEM_REPORTS.md` `R-33`):** On vehicle hardware, `eskf_runner_tick()` in `qv_idle_bridge` measured `4.685 ms` avg (`246 us` predict + `4.439 ms` remainder) and `74.947 ms` max, pacing fusion at ~116 Hz instead of 200 Hz.
- **Fact (`src/core1/sensor_core1.cpp:604-636`):** Core 1 runs a 1 kHz sensor loop (`I2C0` IMU/baro/GPS), publishes snapshots via `sensor_seqlock.h`, and registers `multicore_lockout_victim_init()`.
- **Fact (`src/logging/flash_flush.cpp:51-85`, Pico SDK `pico_flash/flash.c:109-191`):** `PICO_FLASH_ASSUME_CORE1_SAFE` is not set. Every `flash_safe_execute()` call pauses Core 1 and masks Core 0 interrupts for each 256-byte page program (~0.4 ms typ / 3 ms max on W25Q32JV) or 4 KB sector erase (30–400 ms). Both QMI CS0 (Flash) and CS1 (PSRAM) stall during flash operations.
- **Fact (`src/main.cpp:346-368`, `src/drivers/sx1276_pio_dma.cpp:253-267`):** **PIO2** operates independently of both ARM cores (heartbeat watchdog, RF TX kill SM3, and optional WIP backup deploy timers).

---

## 4. RP2350 Hardware Partitioning Mechanisms and Errata

### 4.1 Available hardware blocks (Pico SDK 2.2.0 headers)

| Mechanism | SDK Header | Capability | Key Limit |
|---|---|---|---|
| Per-core PMSAv8 MPU | `hardware/structs/mpu.h` | `DREGION = 8` regions per core, 32 B granularity, `XN` bit enforced in Privileged mode | **No Privileged no-access AP encoding** (`R-3`, `src/safety/fault_protection.cpp:192-205`): Privileged code can always read `RO-Priv` regions and still has full access via `PRIVDEFENA = 1`. |
| TrustZone `SAU` + `ACCESSCTRL` | `hardware/regs/m33.h`, `hardware/structs/accessctrl.h` | `SREGION = 8` SAU regions; `ACCESSCTRL` gates `CORE0`, `CORE1`, `DMA`, `DBG`, `SP/SU/NSP/NSU` for `sram[10]`, `xip_main`, `pio[3]`, `dma`, `i2c[2]`, `spi[2]`, `uart[2]`, `usbctrl`, `gpio_nsmask[2]`, plus `force_core_ns` and one-way `lock` | TrustZone split requires a Secure/Non-Secure firmware ABI, separate vector tables, and separate SDK runtime support. `E3` affects A2 QFN-60 Non-Secure `PADS`. |
| `DMA_MPU` | `hardware/structs/dma.h` | `mpu_region[8]`, `mpu_ctrl`, `seccfg_ch[16]` | Protects only against DMA master mis-addressing; does not isolate CPU pointers. |
| `BUSCTRL` | `hardware/structs/busctrl.h` | `priority` register + 4 saturating contention counters (`counter[0..3]`) | `E27` invalidates `BUS_PRIORITY` arbitration across A2/A3/A4. Performance counters remain usable for measurement. |

### 4.2 Silicon errata constraints (`standards/RP2350_ERRATA.md`)

- **Fact (`E3`, A2 QFN-60 only):** Affects **Feather (vehicle)** and **Tiny 2350** (both RP2350A stepping A2). Does not affect Fruit Jam (station, A4 QFN-80) or Forgix (A4). Rules out TrustZone Non-Secure `PADS` register partitioning on current A2 flight hardware. Secure-mode master bits (`ACCESSCTRL.xip_main.CORE1`, `ACCESSCTRL.pio[2]`) do not rely on Non-Secure `PADS`, **Inference:** verify those specific bits directly on A2 silicon before relying on them in Stage 2B.
- **Fact (`E27`, A2/A3/A4):** `BUS_PRIORITY` wrong-wire affects all boards in our stock. Do not rely on `BUSCTRL_BUS_PRIORITY` for temporal bus isolation. Use `BUSCTRL_PERFCTR0..3` only to measure bus contention.
- **Fact (`E11`, XIP cache clean by set/way):** Handled by SDK `xip_cache_clean_all()` (`src/logging/flash_flush.cpp:341`). Do not introduce raw per-line cache clean operations.
- **Fact (`E5` and `E8`, DMA `CHAIN_TO` + `ABORT` / zero-length `CHAIN_TO`, A2/A3/A4):** Verified in `src/drivers/sx1276_pio_dma.cpp` that neither channel sets `CHAIN_TO` and `sx1276_pio_tx_start()` / `sx1276_pio_tx_feed_slice()` reject `word_count == 0U` (`lines 296, 331`). **Fact:** `standards/RP2350_ERRATA.md:361,364` still says "We don't use DMA" and is stale. (Not modified here; `RP2350_ERRATA.md` is Hard-Protected.)

---

## 5. Trade Study of Partitioning Options

| Option | Spatial Isolation | Temporal Isolation | Errata Exposure | Cost & Verification Burden | Certification Credit | Fit for Phase 2 Logging |
|---|---|---|---|---|---|---|
| **A. Intra-core MPU / TrustZone RTOS rewrite** (FreeRTOS/Zephyr or Secure/NS split on Core 0) | Moderate (Unprivileged tasks blocked by MPU/SAU; still single chip) | Moderate (preemptive priority scheduling; still shares QMI Flash/PSRAM) | High (`E3` blocks NS `PADS` on A2; `E27` blocks bus priority) | Very high: rewrites QP/C QV model, drivers, IPC, and TinyUSB/SDK boundaries | Partial; requires verifying the RTOS/TrustZone kernel at SwCI 1 | Poor: delays Phase 2 logging by months |
| **B. Single flight-critical domain + low-cost hardware guardrails** *(Recommended base)* | Explicit single memory domain; `XN` MPU regions + `DMA_MPU` catch jumps/DMA bugs | Measured Core 0 AO WCET budgets + `flash_safe_execute()` 256 B page cap | Low (avoids NS `PADS` and `BUS_PRIORITY`; avoids `E5`/`E8`) | Low: keeps QP/C QV; adds small MPU/DMA config and WCET counters | Honest compliance: uniform rigor across all compiled TUs (`NASA-GB-8719.13 §2.1.6`) | Good: immediately unblocks Stage 2A |
| **C. Inter-core Core 0 / Core 1 partitioning** (Core 1 in SRAM, `ACCESSCTRL.xip_main.CORE1=0`, `PICO_FLASH_ASSUME_CORE1_SAFE=1`) | Core 1 physically blocked from XIP flash; still shares SRAM unless `ACCESSCTRL.sram[]` split | Strong for Core 1 sensor loop: zero flash-write stalls on Core 1 | Medium: requires A2 verification of Secure `ACCESSCTRL` master bits | Medium: link-time SRAM placement, vector table copy, dedicated bench shakedown | Strong temporal argument for sensor acquisition during logging | Best long-term target (Stage 2B) |
| **D. Physical multi-MCU partitioning** (separate safety/flight MCU and logging/radio MCU) | Full physical isolation | Full physical isolation | None cross-domain | High hardware/board change (future Gemini dual-board tier) | Strongest (`MIL-STD-882E` App. B.2.2.5a) | Out of scope for single-RP2350 Phase 2 |

### Recommended Architecture: Option B + Staged Option C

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

## 6. Implications for Phase 2 Internal Logging Rework

These findings align directly with `docs/plans/deferred/TINY2350_AND_LOGGING_PLAN_2026-11-21.md` §19.1 (owner decision 2026-11-22: measured-stall-budget is the working path until Core 1 SRAM execution completes a bench shakedown):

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

## 7. Open Decisions for Owner Sign-Off

1. **Approve Option B and reject Option A:** Confirm keeping one explicitly declared unpartitioned flight-critical software domain on Core 0 with uniform standards/static analysis across all compiled TUs, plus the low-cost MPU `XN`, `DMA_MPU`, and Core 0 WCET guardrails.
2. **Approve staged Option C for Phase 2 logging:** Stage 2A (measured stall budget + ICM-20948 FIFO + `R-33` WCET bounding) first; Stage 2B (Core 1 SRAM + `ACCESSCTRL.xip_main.CORE1 = 0` + `PICO_FLASH_ASSUME_CORE1_SAFE=1`) as an opt-in milestone after A2 bench verification.
3. **Approve Hard-Protected doc update (`standards/RP2350_ERRATA.md`):** Update rows `E5` and `E8` from "We don't use DMA" to note `src/drivers/sx1276_pio_dma.cpp` (two DMA channels; no `CHAIN_TO`, zero-length transfers rejected; not triggered).
