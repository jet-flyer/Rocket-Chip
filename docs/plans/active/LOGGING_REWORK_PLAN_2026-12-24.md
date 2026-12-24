# Flight Logging Rework — Unified Implementation Plan

**Date:** 2026-12-24  
**Status:** Active (owner-approved 2026-12-24)  
**Baseline Commit:** `d3901a72` (`0.20.0-dev` / `Starcom 0.3.0`)  
**Supersedes:** `docs/plans/historical/TINY2350_AND_LOGGING_PLAN_2026-11-21.md` (Phase 2, §§10–21)  
**Rework Posture:** **Clean-slate rewrite** of the legacy Stage 6 logging pipeline (`ao_logger`, `pcm_frame`, `ring_buffer`, `flight_table`, `flash_flush`, `flight_download`, `cli_flight_log`, `decode_flight_log.py`) and fresh `starcom::cfdp` implementation — no backward-compatibility shims over the old 61-byte RAM-only PCM design. Only the minimal, already-vetted low-level primitives (`crc32.h`, `log_region.h`, `record_ring.h`, `launch_trigger.h`, `flash_gate`, and `sensor_page_store.h`'s single write gate) are retained as building blocks.

---

## Goal Description

RocketChip's existing Stage 6 flight logger (`src/active_objects/ao_logger.cpp`) is an early placeholder with three structural limitations:
1. **Volatile & RAM-only:** Frames sit in an 8 MB PSRAM ring or a static **200 KiB** `.bss` SRAM ring (`g_sramRingBuf`, consuming ~38% of total RP2350 SRAM even on PSRAM boards). Nothing writes to flash until an operator types the CLI `l` flush command—any power loss before plugging in loses the flight, and the SRAM ring silently overwrites after ~9 minutes.
2. **Fused-only & low-rate:** Logs only 61-byte little-endian `PCM` frames (`TelemetryState` at <= 12.5 Hz PSRAM / <= 6.25 Hz SRAM, despite CLI/headers falsely stamping 50/25 Hz) with **no raw IMU/baro/mag samples** and none of the Stage 17 IVP-135a diagnostic fields (Mahony quaternion, gyro bias, ZUPT/still state, confidence gate, raw vs. calibrated accel, per-frame RSSI/SNR).
3. **Disconnected from CCSDS & future file transfer:** Uses a bespoke `0xEB90` little-endian PCM + CRC-16 format incompatible with our big-endian `starcom::ccsds` Space Packets (`133.0-B-2`), `standards/TIME_STANDARD.md` (`301.0-B-4` CUC), Yamcs XTCE (`660.0-B-2`), and CFDP (`727.0-B-5`) file transfer.

This rework replaces the entire legacy logging subsystem with **one unified, hardware-agnostic, flight-safe logger** across every RocketChip board (4 MB no-PSRAM Tiny 2350, 8 MB Feather RP2350 HSTX, Pico 2, etc.):
- **Automatic in-flight persistence:** Single-writer 256-byte CRC-32 flash page programs into pre-erased NOR flash (`[kFlashLogStart, kFlashLogEnd)`), **`Full = Stop` by default** (no silent wrap in flight; with an explicit `LogFullPolicy` seam so future rolling-ring / trigger-based ring capture can be enabled for ultra-high data rates on PSRAM or rotating SD files), **Idle-only erase**, and a mission-profile post-landing stop window (default 2 minutes).
- **Native CCSDS `133.0-B-2` Space Packets + `301.0-B-4` CUC timestamps + `876.0-B-1` SEDS XML:** Packed inside torn-page-safe 256-byte flash pages, sharing exact wire bytes and XTCE definitions (`rocketchip.xml`) with RF telemetry (`0x001 NavTm`, `0x002 DiagTm`), plus efficient batched raw IMU (`0x011`) and Stage 17 IVP-135a Tier 2 diagnostics (`0x016`).
- **PSRAM strictly optional (non-core):** All core flight logging runs identically on SRAM + internal NOR Flash. Deleting `g_sramRingBuf` (200 KiB) cuts vehicle SRAM from **~63% down to ~33%**. PSRAM stays initialized (`psram_init`) for future opt-in advanced features (long pre-trigger history, 400+ Hz research burst staging, replay cache) without ever diverging core format or persistence rules.
- **RP2350 temporal safety (Partitioning Stage 2A):** ICM-20948 hardware FIFO buffering + measured Core 0 WCET budget (`sum(AO WCETs) + 3 ms <= 9 ms`), building on the already-landed MPU `XN` + `DMA_MPU` + WCET guardrails (`54214706`). Stage 2B (Core 1 SRAM + `ACCESSCTRL`) folds cleanly into the deferred post-logging **Asymmetric Safety-Core vs. I/O-Core** session so linker/SRAM isolation is engineered once.
- **CFDP (`727.0-B-5`) Class 1 + Transaction Closure over USB** (with raw CRC-32 dump fallback), backed by a linear `O(1)` virtual-file `read_session(id, offset, span)` interface over flash/SD sessions so **future CFDP Class 2 (acknowledged/NAK) over RF** drops straight onto the exact same format and module.

---

## Locked-In Design Decisions (Owner Approved 2026-12-24)

| # | Decision | Resolution |
|---|---|---|
| 1 | **Clean-slate rewrite** | Fresh rewrite of the logging engine, `AO_Logger`, `cli_flight_log`, host decoder, and `starcom::cfdp`. Full deletion of legacy Stage 6 `pcm_frame`, `ring_buffer`, `g_sramRingBuf`, `flight_table`, `flash_flush`, and `RCBIN` download. |
| 2 | **Batched `LogImuBatchTm` (`0x011`)** | Pack up to 14 raw `int16` IMU samples per `133.0-B-2` Space Packet inside 256-byte CRC-32 pages (~14.4 B/sample amortized). 100% standard CCSDS/XTCE practice and nearly doubles 4 MB flight duration vs. single-sample headers. |
| 3 | **PSRAM optional (Option A)** | Zero PSRAM dependency in core Phases 1–7; `psram_init` remains intact for future opt-in advanced features (extended pre-trigger history, high-rate research burst staging) without changing core flash format or persistence rules. |
| 4 | **Fresh `starcom::cfdp` (Class 1 + Closure)** | Write a clean, zero-heap, sans-I/O `starcom::cfdp` module (spec-correct `0x40` closure bit, mandatory PDU CRC-16 + modular/null checksums, Annex A PICS verified, `cfdp-py` interop tested) with an `O(1)` virtual-file `read_session(id, offset, span)` seam ready for future Class 2 RF offload. |
| 5 | **RP2350 Partitioning boundary** | **Stage 2A** (`flash_safe_execute` 256 B page program + ICM-20948 FIFO + measured WCET budget) ships in this logging rework (zero throwaway work—every Stage 2A component stays permanent). **Stage 2B** (Core 1 SRAM + `ACCESSCTRL` + `PICO_FLASH_ASSUME_CORE1_SAFE=1`) folds into the deferred **Asymmetric Safety-Core vs. I/O-Core** session right after this rework, avoiding duplicate linker-script churn. |
| 6 | **SD-ready storage backend seam** | `FlightLogger` and `starcom::cfdp` talk only to a narrow, vtable-free (P10 Rule 9) `LogStore` / `LogSessionStore` boundary (`board::kSdCardAvailable` dispatch), not directly to `hardware/flash.h` or `XIP_BASE`. Internal NOR Flash (`NorFlashLogStore`) is implemented now; a future SD card backend (`SdFatLogStore`, writing the exact same 256 B `SPG1` v3 pages—2 pages per 512 B SD sector—into `FLT_NNNN.RCLOG` files) drops in with zero changes to `FlightLogger`, Format 3 codecs, CFDP, or host decoders. |
| 7 | **EDS (`876.0-B-1`) + STARS (`SWE-146`) codegen & PICS/multi-standard checks** | Zero invented schema formats: author packet definitions in official, XSD-validated **`CCSDS 876.0-B-1` SEDS XML** (DataTypeSet + ContainerDataType subset per `870.0-G-1 §3.2.3`) processed by a lean offline host Python generator (`tools/eds_codegen/`, obeying all 4 MCU filter gates of `EXTERNAL_TOOL_AND_FRAMEWORK_POLICY_2026-12-10.md` with zero `EdsLib` runtime) emitting flat big-endian C++20 codecs, standard `660.0-B-2` XTCE (`rocketchip.xml`), and Python decoder specs. Use pinned **STARS** (`tools/stars_logger/`) for the `FlightLogger` HSM (Council item 4). Check every phase across **Blue, Green, Magenta, and Pink CCSDS books** + **non-CCSDS aerospace/safety standards**, and explicitly update **`PICS.md` / `CONFORMANCE.md` / Navigator `SHALL_MATRIX.md`** wherever PICS tables change (`133.0-B-2`, `301.0-B-4`, `660.0-B-2`, `727.0-B-5`, `876.0-B-1`). |
| 8 | **Policy addendum** | Record the `876.0-B-1` sizing addendum in `docs/decisions/EDS_CODEGEN_ADDENDUM_2026-12-24.md` (keeping the frozen `docs/decisions/EXTERNAL_TOOL_AND_FRAMEWORK_POLICY_2026-12-10.md` snapshot intact per `PROTECTED_FILES.md` along with all 4 MCU filter gates and `cFS`/`EdsLib`/`CCDD` reference-only rules). |

---

## Code Generation (`SWE-146`) & Multi-Standard Verification Matrix

### 1. Code Generation Pipelines (`standards/AUTO_GENERATED_SOURCE.md` / `NPR 7150.2D §3.8.1`)
Every generated artifact carries input SHA-256 provenance, `GENERATION_RECORD.json` / `--check` drift tests in `ctest`, and never requires hand edits:

| Generator | Input Spec | Generated Output | Verification Gate |
|---|---|---|---|
| **STARS (`tools/stars_logger/`)** *(new, mirrors `tools/stars_radio/`)* | `tools/stars_logger/FlightLogger.plantuml` (Council item 4 single state table: `Idle -> Armed -> Logging -> Stopped / Full`) | `src/logging/logger_gen/` (`FlightLoggerHsm.{c,h}`, `StatechartSignals.h`) behind an opaque C facade | `regenerate.py --check`, `check_committed.py` in `ctest`, exhaustive state x event oracle table test, and mutation test (`WILL_FAIL`) |
| **EDS (`876.0-B-1`) Packet Codegen (`tools/eds_codegen/`)** *(new, follows `870.0-G-1 §3.2.3`)* | Official XSD-validated `CCSDS 876.0-B-1` SEDS XML (`DataTypeSet` + `ContainerDataType` + `ConstraintSet` + `ArrayDataType`/`EnumeratedDataType` for all 11 APIDs `0x001`–`0x016`) | Flat, zero-heap, non-virtual big-endian C++20 codecs (zero `EdsLib` runtime), `docs/gcs/yamcs/mdb/rocketchip.xml` (`660.0-B-2` XTCE via `yamcs-pymdb`), and Python decoder field tables | Official `876.0-B-1` XSD validation, `--check` in `ctest`, Day-1 regression parity against existing `0x001`–`0x006` Yamcs golden vectors, and C++<->Python<->Yamcs XTCE byte-parity (`emit_sdu_vectors.cpp`) |
| **Mission Profile Codegen (`scripts/generate_profile.py`)** *(existing)* | `profiles/*.cfg` (including new `profiles/validation.cfg` & `LOG_*` `OptionalParam` keys) | `src/flight_director/mission_profile_data.h` + `static_assert` invariants | `scripts_generate_profile` + `test_taxonomy.py` in `ctest` |
| **SPIN Formal Verification (`tools/spin/`)** *(existing)* | `rocketchip_flash_protocol.pml` (updated for in-flight single-page writer + `Idle`-only erase + `core1_i2c_pause`) | Promela LTL model check | `SPIN_OK_31` (extended LTL properties: no erase while `ARMED`/`LOGGING`, no unpaused I2C flash race) |

*(Note: `starcom::cfdp` core stays hand-written portable C++20 with zero QP/C dependency per `starcom/DESIGN.md`, verified against a table-driven state/event oracle and `727.0-B-5` Annex A PICS + `cfdp-py` interop.)*

### 2. Multi-Color CCSDS & Non-CCSDS Standards Checked (Beyond Blue Books)
All design clauses are queried via `python starcom/standards/ccsds/navigator/query_ccsds.py` and checked across **four layers** (matching the 3-tier `standards/` structure in Plan §19.6):

| Category | Books / Standards Checked | What They Govern in This Rework |
|---|---|---|
| **CCSDS Blue Books (Normative)** | `133.0-B-2` (Space Packet), `301.0-B-4` (CUC Time), `660.0-B-2` (XTCE 1.2), `727.0-B-5` (CFDP Class 1 + Closure + Annex A PICS), `876.0-B-1` (SEDS XML), `121.0-B-3` (Lossless Compression, Phase 8A) | Wire formats, APID/seq-count rules (no `0x7FF`), CUC L2/L1 timestamps, single-source `876.0-B-1` SEDS XML -> `660.0-B-2` XTCE parity, spec-correct `0x40` closure bit, mandatory PDU CRC-16 (`CFDP-1S-06`), null checksum (`CFDP-1S-25`), Table 5-7 `Finished` auto-erase rule, and PICS / `CONFORMANCE.md` / `SHALL_MATRIX.md` sync |
| **CCSDS Green Books (`[informative]`)** | `870.0-G-1` (EDS/XTCE concepts), `720.1-G-4` (CFDP Overview & Operational Flows), `130.0-G-4` / `210.0-G-2` | Operational rationale, CFDP transaction-closure flows, EDS-to-XTCE mapping conventions |
| **CCSDS Magenta & Pink/Red Books** | `873.0-M-1` (SOIS Packet Store, Historical guidance), `722.1-M-2` (CFDP UT Layers, draft guidance), `301.0-B-4` Issue 4.1 Pink Sheet, `211.x-P-*` Pink Books (on shelf) | Single-owner bounded packet store (explicit free, never silent discard), Space Packet UT mapping for `APID 0x01F`, forward compatibility with draft time/Prox-1 revisions |
| **Non-CCSDS Aerospace & Regulatory Guidance** | `NPR 7150.2D §3.8.1 [SWE-146]`, `NASA-STD-8739.8B` / `NASA-GB-8719.13 §2.1.6`, `GSFC-STD-1000 Rev H` (Rule 3.07), `GSFC 500-PG-8700.2.7B §8.1/8.2`, `JPL 4.11.4.3` / `SWEHB 9.08`, `ECSS-E-ST-70-41C` (PUS ST[06]), `ECSS-E-ST-40C Rev.1` (§5.8.3.11), `EASA AMC 20-193`, `14 CFR 25.1459(a)(5)`, `IRIG 106-23 Ch10` (Table 10-6 Shutdown flag), `NASA-STD-8729.1` / `IEC 61123` (Rule-of-Three probation) | Codegen V&V, single-domain uniform rigor, >= 10% measured Core 0 deadline margin, declared flash interference channel, code/boot write protection, automatic post-landing stop & no erase after landing, unclean-shutdown recovery flag |
| **Coding, Architecture & Silicon Guardrails** | `standards/CODING_STANDARDS.md` (JSF AV C++, Power of 10 incl. Rule 9 no-vtable, JPL C, `OptionalParam` no-zero-sentinel rule), `standards/AO_COMMANDMENTS.md` (Commandment IV), `standards/TIME_STANDARD.md`, `standards/RP2350_ERRATA.md` (`E2`, `E3`, `E5/E8`, `E11`, `E27`), `pico/flash.h` vendor guidance, `standards/HW_GATE_DISCIPLINE.md` | Static allocation / zero heap, zero vtables on `LogStore`, zero `flash_safe_execute` inside AOs, `clang-tidy` + `lizard` clean, silicon-errata compliance, ELF/SRAM budgets |

---

## Baseline Delta: What Already Landed Since `2026-11-21`

| Item from `2026-11-21` Plan / Reports | Status on `main` (`d3901a72`) | How This Plan Uses It |
|---|---|---|
| Phase 1 Tiny 2350 bring-up (`board_tiny_2350.h`, +/-16 g/+/-2000 dps, 2 ms IMU I2C budget, IMU re-init, PSRAM banner honesty, DPS310 ready gate) | **DONE** (`b4b3b40c`) | Ready for Tiny 2350 verification |
| Event-frame 15 B -> 61 B over-read fix & WMM in-flight save deferral (`service_wmm_persist`) | **DONE** (`bc164c40`, `eskf_runner.cpp:281-294`) | No interim hotfix needed; old PCM deleted in Phase 5 |
| Flash stall measurement (`flash_gate.{h,cpp}`, JEDEC boot read, `flash_stall_stats`), QF tick skip | **DONE** (`6d457625`) | Reused directly for Stage 2A page-program stall instrumentation |
| Low-level page/region primitives (`log_region.h`, `record_ring.h`, `launch_trigger.h`, `sensor_page_store.h`) & `icm20948_apply_config`/`read_raw` | **DONE** (`d796ee42`, unwired) | Retained as low-level building blocks; upgraded cleanly to Format 3 |
| CCSDS `133.0-B-2` Space Packets, big-endian `rc_sdu_codecs.{h,cpp}`, `301.0-B-4 §3.2` CUC L2 `(4,2)` + L1 TAI (`standards/TIME_STANDARD.md`), XTCE `660.0-B-2` (`generate_mdb.py` -> `rocketchip.xml`) | **DONE** (`72ee022e`, `bde78698`, `da86975a`) | Reused verbatim (`0x001 NavTm`, `0x002 DiagTm`, CUC helpers, XTCE pipeline) |
| RP2350 baseline partitioning guardrails (PMSAv8 MPU `XN` on log Flash & SRAM, FSK `DMA_MPU`, Core 0 per-AO & `qv_idle_bridge` WCET counters) | **DONE** (`54214706`) | Log Flash is already MPU Region 1 `XN`; live WCET counters feed Stage 2A verification |
| `scripts/audit/check_elf_budget.py` & `check_field_elf_symbols.py` | **DONE** (`8cdb852f`) | Extended in Phase 0 with `__flash_binary_end < kFlashLogStart` check |

---

## System Architecture & CFDP File-Transfer Seam

### End-to-End Pipeline

```mermaid
flowchart LR
    subgraph Core1["Core 1 — 1 kHz Sensor Loop"]
        IMU["ICM-20948 + HW FIFO (2 ms I2C budget)"]
        BARO["DPS310 (dps310_poll ready gate)"]
        MAG["AK09916 Bypass"]
        SPSC["Lock-free SPSC Raw Sample Ring (SRAM ~4 KB)"]
        SEQ["sensor_seqlock_t (Calibrated SI -> ESKF)"]
    end

    subgraph Core0["Core 0 — Cooperative QP/C QV"]
        FD["AO_FlightDirector (IDLE/ARMED/BOOST/LANDED)"]
        LOG["AO_Logger (Fresh FlightLogger Core)"]
        RING["RecordRing (SRAM ~40 KB; Pre-trigger & Write Backlog)"]
        TEL["AO_Telemetry (Independent Radio Rate -> 0x001/0x002)"]
        IDLE["qv_idle_bridge: Single Non-AO Writer Step"]
        STORE["LogStore Boundary (Compile-Time Dispatch, No Vtables)"]
        OFF["USB Offload: starcom::cfdp Class 1 + Raw Fallback"]
    end

    subgraph Media["Pluggable Storage Media (Same 256 B SPG1 v3 Pages)"]
        PAGES["Now: NorFlashLogStore [kFlashLogStart, kFlashLogEnd) (MPU XN)"]
        SD["Future: SdFatLogStore (FLT_NNNN.RCLOG, 2 pages = 512 B block)"]
    end

    subgraph Ground["Host / Ground"]
        CLI["scripts/cfdp_offload.py (CFDP-first -> Raw CRC-32 fallback)"]
        DEC["scripts/decode_flight_log.py (Formats 1-3 -> CSV + .ccsds)"]
        YAMCS["Yamcs / OpenMCT (rocketchip.xml XTCE 660.0-B-2)"]
    end

    IMU --> SPSC
    BARO --> SPSC
    MAG --> SPSC
    IMU --> SEQ
    BARO --> SEQ
    MAG --> SEQ
    SPSC --> LOG
    SEQ --> LOG
    SEQ --> TEL
    FD -->|"ARM / BOOST / LANDED / Events"| LOG
    LOG --> RING
    RING --> IDLE
    IDLE --> STORE
    STORE -->|"flash_gate + core1_i2c_pause (Stage 2A)"| PAGES
    STORE -.->|"Future: SPI/SDIO + FatFs (no XIP stall)"| SD
    STORE -->|"read_session(id, off, span) -> USB Class 1 / RF Class 2"| OFF
    OFF --> CLI
    CLI --> DEC
    DEC --> YAMCS
```

### Multi-Backend Storage & SD Card Readiness (`LogStore` Boundary)
`FlightLogger` and `starcom::cfdp` never depend on `hardware/flash.h`, `XIP_BASE`, or NOR sector geometry directly. Instead, they use a clean compile-time backend contract (template/policy or `if constexpr (board::kSdCardAvailable)` direct calls—zero vtables per P10 Rule 9) that accommodates both raw NOR Flash today and FAT/LittleFS SD cards in the near future:

| Store Operation | `NorFlashLogStore` (Implemented Now) | Future `SdFatLogStore` (Drop-In Add-On) |
|---|---|---|
| **On-media format** | Raw sequential 256 B `SPG1` v3 CRC-32 pages in `[kFlashLogStart, kFlashLogEnd)` | `.rclog` files (`FLT_0001.RCLOG`) holding the **exact same 256 B `SPG1` v3 pages** (2 pages = 1 exact 512 B SD block; torn-write safe even on mid-flight power loss before `f_close`) |
| **`pre_arm_check()`** | JEDEC ID valid + `[cursor, kStorePages)` reads blank `0xFF` | Card mounted + free bytes >= minimum threshold + writable (no pre-erase wait) |
| **`begin_session(id)` / `write_page(p[256])` / `end_session()`** | Single-page `flash_safe_execute` (`<= 3 ms`, Stage 2A `core1_i2c_pause`) | Buffer 2 pages -> 512 B block append + bounded `f_sync` on SPI/SDIO (zero Core 1 XIP lockout; `RecordRing` absorbs 50–250 ms SD GC spikes; dedicated SPI/SDIO bus or CS arbitration if shared) |
| **`list_sessions()` / `read_session(id, off, span)`** | Boot page-header scan + `O(1)` XIP `memcpy` | Directory scan of `FLT_*.RCLOG` + `f_lseek`/`f_read` (`O(1)` random-access byte slices for CFDP Class 1 USB and Class 2 RF NAKs) |
| **`delete_session(id)` / `erase_all()`** | `Idle`-only top-down sector erase + blank verify (region clear) | `Idle`-only per-file `f_unlink` on CFDP Filestore `DeleteFile` (§3.2.15) or full clear |
| **PC/Host decoding** | CFDP USB offload or raw dump -> `scripts/decode_flight_log.py` | Either CFDP USB/RF offload **or** pop SD card into a PC reader -> exact same `scripts/decode_flight_log.py` & Yamcs `.ccsds` replay |

*(No FatFs/LittleFS library or SD driver is pulled into firmware during Phases 0–7; only this clean interface boundary is established in Phase 2 so SD arrives later with zero logger/CFDP/decoder rewrite.)*

### How Internal Logging Interacts With Future File Transfer (CFDP Class 1 Now -> Class 2 RF Later)
1. **Virtual-File Session Interface (`LogSessionStore`):** Every storage backend presents each recorded session as an immutable byte-addressed file (`session_0001.rclog`, etc.) with `O(1)` random-access `read_session(id, byte_offset, span)`:
   - **Class 1 (Phase 6, USB):** Reads sequentially from `offset = 0` to `file_len` to emit CFDP File Data PDUs, computes the 32-bit file checksum, sends EOF, and waits for a Table 5-7 `Finished` PDU.
   - **Class 2 (Immediate post-logging follow-up, RF over Proximity-1):** Reuses the **exact same `read_session(id, offset, span)`** and **exact same `starcom::cfdp` PDU/checksum/filestore layer** to serve arbitrary `(start_offset, end_offset)` NAK segment retransmissions over radio with zero changes to the flash/SD format or logger!
2. **Verified-Dump-Before-Erase Coupling (`727.0-B-5 §3.2.15` & Table 5-7):** The logger's `Idle`-only erase gate accepts an automatic delete-file trigger **only** when CFDP receives `Finished (complete)` with `Condition = No error`, `Delivery = Data Complete`, and `File Status = Delivered file retained in filestore successfully`. Any checksum failure, cancel, or raw-dump fallback leaves the flash log intact until explicit manual clear.
3. **Dual Integrity Layers:** CFDP's end-to-end 32-bit file checksum verifies complete transfer across the wire; each 256-byte page inside the file retains its own CRC-32 so an in-flight power-cut torn page is cleanly skipped by the decoder without invalidating the flight.

### Logger State Machine & Safety Invariants

```mermaid
stateDiagram-v2
    [*] --> Idle : Boot (scan cursor + check watchdog scratch)
    Idle --> Idle : Pad Erase (explicit confirm, top-down, blank-verify)
    Idle --> Idle : Offload (CFDP Class 1 + Closure -> auto-erase on Finished OK; or Raw Dump)
    Idle --> Armed : ARM (JEDEC OK, IMU OK, cursor..end blank)
    Armed --> Idle : DISARM (clear pre-trigger ring, zero flash written)
    Armed --> Logging : Trigger (AccelTrigger OR FD kBoost OR Manual)
    Idle --> Logging : Reboot Recovery (watchdog scratch in-flight flag -> append after torn page + ResetReason event)
    Logging --> Logging : Program 256 B pre-erased pages (never erase)
    Logging --> Stopped : LANDED + post_land_window_s (default 120 s) elapsed
    Logging --> Stopped : Manual Stop (DEV_MODE / pad test)
    Logging --> Full : Flash cursor == kStorePages (Full = Stop, no wrap)
    Stopped --> Idle : Verified Dump / Reset to Pad
    Full --> Idle : Verified Dump / Reset to Pad
```

**Binding Invariants (Adopted 2026-11-22, §19.1):**
- **Single write gate (`sensor_page_store.h`):** All flash ops checked against `[kFlashLogStart, kFlashLogEnd)` and page/sector alignment; firmware (`< 512 KiB`) and cal/radio sectors (`>= kFlashSafeTestOffset`) are untouchable.
- **Never erase while `ARMED`, `LOGGING`, or un-offloaded; never reprogram a non-blank page.**
- **Brownout write inhibit:** Refuse new page programs when brownout/low-voltage is detected; torn last page is the only allowed power-loss damage.
- **AO Commandment IV:** Zero `flash_safe_execute()` calls inside AO handlers; all in-flight page programs run from `qv_idle_bridge` (<= 1 page per pass, metered by `flash_gate` and Core 0 WCET high-water marks).

---

## Format 3 Specification: CCSDS Space Packets in 256-Byte CRC-32 Pages

### Page Container (`SPG1` Version 3)
- **Header (12 B):** `magic` (`"SPG1"`), `version = 3`, `flags` (bit 0 `unclean_recovery`, bit 1 `ring_overflow_seen`), `session_id` (`u16`), `page_seq` (`u32`).
- **Payload (236 B):** Concatenated **CCSDS `133.0-B-2` Space Packets** (big-endian 6 B primary header + data field). **No Space Packet crosses a page boundary.** Unused tail stays `0xFF`.
- **Trailer (8 B):** `payload_len` (`u16`), `packet_count` (`u16`), `crc32` (`u32`, IEEE 802.3 over bytes `0..251`).

### Unified APID Allocation (Radio + Flight Log + XTCE `rocketchip.xml`)
All APIDs avoid reserved Idle `0x7FF`, use big-endian encoding, and follow `standards/TIME_STANDARD.md` (`301.0-B-4 §3.2` CUC L2 `(4,2)` implicit `P=0x2E` monotonic/MET secondary header + CUC L1 `(4,0)` TAI epoch anchor):

| APID | Name | Sec Hdr | Size (w/ 6 B Pri Hdr) | Rate / Trigger | Contents & Role |
|---|---|---|---|---|---|
| `0x001` | `NavTm` | CUC L2 (6 B) | **57 B** | Fused rate (current default; `LOG_RATE_HZ` opt-in) | **Identical wire bytes to RF downlink** (`pack_nav_sdu_user`). Zero-transcode replay to Yamcs/OpenMCT. |
| `0x002` | `DiagTm` | CUC L2 (6 B) | **43 B** | Optional 1 Hz (when radio fitted) | Existing RF link/time-correlation packet (`pack_diag_sdu_user`). |
| `0x010` | `LogSessionTm` | CUC L2 (6 B) | **46 B** | Session start + recovery | Board ID, FW version/git hash, profile ID, reset reason, boot flags, sensor mask, ICM-20948 reg readback (`accel_fs`, `gyro_fs`, ODR/DLPF regs), `baro_hz`, `fused_hz`, CUC L1 TAI epoch anchor (`u32` + `correlated` bit). |
| `0x011` | `LogImuBatchTm` | CUC L2 (6 B) | **18 + 13xN B** (<= 200 B for N=14) | Batched (up to 14 samples/pkt, flushed before page full) | `first_sample_seq` (`u16`), `period_us` (`u16`), `count` (`u8`), `quality` (`u8`: `fifo_overflow`, `i2c_gap`, `accel_clip`, `gyro_clip`), followed by `N x { delta_ticks u8, ax/ay/az i16, gx/gy/gz i16 }` (**~14.4 B/sample amortized**). |
| `0x012` | `LogBaroTm` | CUC L2 (6 B) | **20 B** (or small batch) | New DPS310 conversion (~32 Hz) | `pressure_pa` (`f32` BE), `temp_c` (`f32` BE). |
| `0x013` | `LogMagTm` | CUC L2 (6 B) | **18 B** | New AK09916 sample | Raw `mx/my/mz` (`i16` BE). |
| `0x014` | `LogStatusTm` | CUC L2 (6 B) | **48 B** | 1 Hz | `i2c_errors`, `dropped_records`, `imu_gaps`, `accel_overrange`, `gyro_overrange`, `i2c_recoveries`, `imu_reinits`, `baro_rejects`, `fault_mask`, `imu_temp_raw` (`i16`), `mcu_temp_c10` (`i16`), `flash_prog_max_us` (`u16`), `core0_wcet_max_us` (`u16`). |
| `0x015` | `LogEventTm` | CUC L2 (6 B) | **17 B** | Discrete events | `event_id` (`LogEventId` `u8`) + `data[4]`. Includes existing IDs (`1..8`) + new IDs: `kTriggerFired` (source + pre-trigger count), `kI2cBusError`, `kImuReinit`, `kOpeningShock` (drogue/main response ms), `kResetRecovered`, `kLogFull`, `kLogStopped`. |
| `0x016` | `LogDiagTier2Tm` | CUC L2 (6 B) | **68 B** | Opt-in (`LOG_DIAGNOSTICS=1`) at fused rate | **Stage 17 IVP-135a Tier 2:** Mahony `q_w/x/y/z` (`4xi16`), `gyro_bias[3]` (`3xf32`), `zupt_still_flags` (`u16`), `conf_state` (`u8`), `eskf_mahony_div_cdeg` (`u16`), `raw_accel[3]` (`3xf32`), `cal_accel[3]` (`3xf32`), `last_rssi_dbm` (`i16`), `last_snr_c4` (`i8`), `pad` (`u8`). Zero impact on `0x001 NavTm`. |
| `0x01F` | `CfdpPdu` | None (`0`) | Variable | USB offload (Phase 6) / RF Class 2 later | CCSDS `727.0-B-5` CFDP PDUs in Space Packet user data. |

**Storage Coverage Estimate (Arithmetic):**
- 225 Hz batched IMU (~3,240 B/s) + 32 Hz Baro (640 B/s) + 10 Hz Mag (180 B/s) + 12.5 Hz `NavTm` (712 B/s) + 1 Hz Status (48 B/s) ~ **4,820 B/s** payload -> **~20.4 pages/s** (5,222 B/s):
  - **4 MB Tiny 2350** (`3,641,344 B` log region): **~11.6 min** continuous raw + fused flight data.
  - **8 MB Feather RP2350** (`7,864,320 B` log region): **~25.1 min** continuous raw + fused flight data.

---

## Phased Execution Roadmap & Checkpoints

### Phase 0 — Plan Promotion, Policy Sync, Stale-Text Cleanup & ELF Log-Boundary Gate
- **[NEW]** `docs/plans/active/LOGGING_REWORK_PLAN_2026-12-24.md` (and archive `docs/plans/deferred/TINY2350_AND_LOGGING_PLAN_2026-11-21.md` -> `docs/plans/historical/`).
- **[NEW]** `docs/decisions/EDS_CODEGEN_ADDENDUM_2026-12-24.md`: record the §2.1 sizing update (3 -> 11 APIDs justifying lean offline XSD-validated `876.0-B-1` SEDS XML -> C++20 + `660.0-B-2` XTCE codegen while keeping all 4 MCU filter gates and `cFS`/`EdsLib`/`CCDD` reference-only rules intact).
- **[MODIFY]** `AGENT_WHITEBOARD.md` & `starcom/AGENT_WHITEBOARD.md`: queue **CFDP Class 2 (`727.0-B-5 §4.6.4` NAK/ACK) over RF** explicitly as an immediate post-logging follow-up.
- **[MODIFY]** `src/cli/cli_flight_log.cpp` & `src/cli/cli_hw_status.cpp`: fix stale `50/25 Hz` rate text to match actual decimator output (`12.5/6.25 Hz`).
- **[MODIFY]** `scripts/audit/check_elf_budget.py` & `scripts/audit/test_check_elf_budget.py`: add fail-closed `__flash_binary_end < kFlashLogStart` (`0x10080000`, 512 KiB) check across all ELFs (`vehicle`, `station`, `tiny`).
- **Checkpoint 0:** Host `ctest` + `test_check_elf_budget.py` + 4 RP2350 builds + `check_elf_budget.py` pass; report & pause before Phase 1.

---

### Phase 1 — `CCSDS 876.0-B-1` SEDS XML Codegen, Format 3 Codecs, XTCE & PICS Sync
- **[NEW]** `tools/eds_codegen/` (`rocketchip_packets.eds.xml`, official `876.0-B-1` XSD validation, `gen_eds.py`, `GENERATION_RECORD.json`):
  Author all 11 Space Packet definitions (`0x001`–`0x006` + `0x010`–`0x016` + `LogEventId`) in official, XSD-validated **`CCSDS 876.0-B-1` SEDS XML** (DataTypeSet + ContainerDataType + ConstraintSet + ArrayDataType subset, omitting behavior per `870.0-G-1 §3.2.3`; `nasa/EdsLib` and ESA `SpaceCreator` used as design references only). Offline Python generator (obeying `SWE-146` and all 4 MCU filter gates, zero third-party flight runtime) emits:
  1. Flat, zero-heap, non-virtual big-endian C++20 codecs (`src/logging/log_ccsds_codecs_gen.{h,cpp}`, verified Day 1 against existing `0x001`–`0x006` Yamcs golden vectors before adding `0x010`–`0x016`).
  2. Standard `660.0-B-2` XTCE 1.2 (`docs/gcs/yamcs/mdb/rocketchip.xml` via `yamcs-pymdb`).
  3. Host decoder field definitions for `scripts/decode_flight_log.py`.
- **[MODIFY]** `src/logging/sensor_page_log.h`: bump `kFormatVersion = 3U` (`kFormatVersionMin = 1U`); add page header flags (`kPageFlagRecovery`, `kPageFlagOverflow`); keep `PageBuilder` and `page_check()` v1–v3 compatible.
- **[NEW]** `src/logging/log_ccsds_codecs.{h,cpp}`: thin wrapper over EDS-generated pack/unpack functions integrating `starcom::ccsds::encodeSpacePacket`/`decodeSpacePacket`, `rc::cuc_l2_from_ms`/`cuc42_from_tai_us`, IMU batch packing (`0x011`), and reusing `0x001 NavTm` / `0x002 DiagTm`.
- **[MODIFY]** `scripts/decode_flight_log.py` *(clean rewrite)*: fresh decoder supporting legacy v1/v2 pages and Format 3 CCSDS Space Packet pages: torn-page isolation, per-session summary (samples, counter/FIFO gaps, trigger, config readback, faults), SI-unit CSV export per record type, and raw `.ccsds` Space Packet stream export for Yamcs/OpenMCT replay.
- **[MODIFY]** `starcom/docs/PICS.md`, `starcom/docs/CONFORMANCE.md`, `starcom/standards/ccsds/navigator/data/evidence.json` -> `starcom/docs/SHALL_MATRIX.md`:
  **Explicit PICS Gate:** Update `133.0-B-2` Table 5-1 managed parameters (APIDs `0x010`–`0x016`, `0x01F`, max packet lengths), `301.0-B-4` Format 3 CUC L2/L1 entries, `660.0-B-2` XTCE MDB coverage, and `876.0-B-1` SEDS XML conformance notes; rebuild Navigator (`build_navigator.py` + `test_navigator.py`).
- **[NEW]** `test/test_log_ccsds_codecs.cpp` & **[MODIFY]** `test/test_sensor_page_log.cpp`: EDS XSD + `--check` drift tests, `SWE-146` negative/mutant checks, per-APID round-trip tests, IMU batch packing boundary tests, torn-page/full-stop tests, and C++-generated golden Format 3 page image verified by `scripts/decode_flight_log.py` + Yamcs XTCE parity inside host `ctest`.
- **Checkpoint 1:** Host `ctest`, `gen_eds.py --check`, `generate_mdb.py --check`, `test_navigator.py`, `clang-tidy`, `lizard` pass; report & pause before Phase 2.

---

### Phase 2 — STARS-Generated `FlightLogger` HSM, `LogStore` Backend Seam & Mission Profile Keys
- **[NEW]** `tools/stars_logger/` (`FlightLogger.plantuml`, `regenerate.py`, `check_committed.py`, `GENERATION_RECORD.json`) & `src/logging/logger_gen/`:
  Council item 4 single-source state table generated via RocketChip's pinned **STARS** toolchain (`standards/AUTO_GENERATED_SOURCE.md` / `NPR 7150.2D SWE-146`, mirroring `tools/stars_radio/`): generates `Idle -> Armed -> Logging -> Stopped | Full` QEP state handlers behind an opaque C facade, verified by `check_committed.py`, exhaustive state x event oracle table tests, and mutation testing (`WILL_FAIL`) in `ctest`.
- **[NEW]** `src/logging/log_store.h`: compile-time, vtable-free (P10 Rule 9) storage backend contract (`pre_arm_check`, `begin_session`, `write_page`, `end_session`, `capacity_pages`, `used_pages`, `list_sessions`, `read_session`, `delete_session`, `erase_all`) implemented by `NorFlashLogStore` (wrapping `sensor_page_store.h`) today and ready for a drop-in `SdFatLogStore` when SD card hardware/drivers arrive.
- **[NEW]** `src/logging/flight_logger.{h,cpp}`: pure C++20 board- and media-independent engine (no Pico SDK, no `hardware/flash.h`) wrapping the STARS-generated HSM, pre-arm checks, dual triggers (`AccelTrigger` / FD `kBoost` / manual), pre-trigger SRAM `RecordRing` -> write backlog, explicit `LogFullPolicy` (`kStop` default; extensible to `kTriggerRing` / `kMovingRing`), 120 s default post-landing stop timer, `LogScratchState` watchdog scratch recovery, brownout write-inhibit hook, and `O(1)` random-access `read_session(id, byte_offset, span)`.
- **[MODIFY]** `tools/spin/rocketchip_flash_protocol.pml`: extend Promela LTL model with the single-writer in-flight 256 B page program + `Idle`-only erase invariant (`SPIN_OK_31`+).
- **[MODIFY]** `src/flight_director/mission_profile.h`, `scripts/generate_profile.py`, `profiles/*.cfg` + **[NEW]** `profiles/validation.cfg`: add `OptionalParam<T>` logging keys (`LOG_PRETRIGGER_S`, `LOG_POST_LAND_S` default `120`, `LOG_ACCEL_TRIGGER_G`/`MS`, `LOG_DIAGNOSTICS`, `LOG_RATE_HZ`).
- **[NEW]** `test/test_flight_logger.cpp`: host fake-flash & mock-file-store tests covering every transition, torn page/erase, full-stop, arm refusals, pre-trigger flush, 2-min post-landing auto-stop, reboot-append recovery, brownout inhibit, `delete_session` vs. `erase_all`, and `read_session()` random-access slices.
- **Checkpoint 2:** Host `ctest`, `stars_logger/regenerate.py --check`, `SPIN_OK_31`+, `clang-tidy`, `lizard` pass; report & pause before Phase 3.

---

### Phase 3 — Stage 2A Temporal Proof: ICM-20948 Hardware FIFO & Stall/WCET Bench
- **[MODIFY]** `src/drivers/icm20948.{h,cpp}`: enable ICM-20948 hardware FIFO with explicit ODR (`GYRO_SMPLRT_DIV` / `ACCEL_SMPLRT_DIV`), bounded I2C chunk drain fitting within `board::kImuI2cTimeoutUs` (`2 ms`), overflow detection (`kImuQualityFifoOverflow`), and clean FIFO reset without `DEVICE_RESET`.
- **[NEW]** `src/core1/raw_sample_ring.h`: lock-free SPSC ring (~4 KiB SRAM) transferring raw `int16` IMU samples, new DPS310 baro conversions, and AK09916 mag reads from Core 1 to Core 0 without inflating `sensor_seqlock_t`.
- **Hardware Bench Measurement Gate (Tiny 2350 & Feather):**
  - Measure real on-chip `FIFO_COUNT` capacity (settling DS rev 1.3 `512 B` vs. rev 1.5 `4 KB`).
  - Measure 256-byte pre-erased page-program stalls at ~20 pages/s under speaker shake via `flash_gate`: record min/avg/max us, I2C reattach errors, IMU sample gaps, radio poll gaps (Feather), and Core 0 WCET high-water marks.
  - Profile `R-33` (`eskf_runner_tick()` 4.4 ms remainder) and prove `sum(AO WCETs) + max_page_prog_ms <= 9 ms` on the 10 ms QF tick before proceeding to Phase 4.
- **Checkpoint 3:** Measured FIFO/stall/WCET numbers recorded; report & pause before Phase 4.

---

### Phase 4 — Fresh `AO_Logger`, `qv_idle_bridge` Writer & Rewritten CLI
- **[MODIFY]** `src/active_objects/ao_logger.{h,cpp}` *(clean rewrite)*: own `rc::FlightLogger` + ~40 KiB SRAM `RecordRing` (zero PSRAM dependency); drain `RawSampleRing` into `0x011`/`0x012`/`0x013`; emit `0x001`, opt-in `0x016`, 1 Hz `0x014`, and `0x015`; decouple `AO_Telemetry_set_telem_snapshot()` from log decimation.
- **[MODIFY]** `src/main.cpp` & `src/logging/sensor_page_store.h`: service `AO_Logger_service_flash_step()` from `qv_idle_bridge()` (AO Commandment IV compliant: <= 1 pre-erased 256 B page per pass wrapped with `flash_gate` + `core1_i2c_pause` / `i2c_master_reset` / `core1_i2c_resume`), wire `watchdog_hw->scratch[0..1]` recovery and boot `store_scan()`.
- **[MODIFY]** `src/cli/cli_flight_log.cpp`, `src/logging/flash_job_plan.h`, `src/cli/cli_actions.cpp`, `src/active_objects/ao_rcos.cpp` *(clean rewrite)*: session-scan `list`, non-blocking raw page-stream `dump` (`LOGDUMP BEGIN/END` + stream CRC-32), `Idle`-only top-down sector `erase` with confirmation and blank-verify, `DEV_MODE` manual trigger/stop, and `Idle`-only guards on CLI erase and cal-save.
- **Checkpoint 4:** Host `ctest`, 5 RP2350 builds, ELF audits, and 2-board push-gate bench pass; report & pause before Phase 5.

---

### Phase 5 — Full Deletion of Legacy Stage 6 Logger & Budget Sync
- **[DELETE]** `include/rocketchip/pcm_frame.h`, `src/logging/pcm_frame.cpp`, `src/logging/ring_buffer.{h,cpp}`, `src/logging/flight_table.{h,cpp}`, `src/logging/flash_flush.{h,cpp}`, `src/logging/flight_log_layout.h`, `src/logging/flight_download.{h,cpp}` and their superseded tests (`test_pcm_frame`, `test_ring_buffer`, `test_flight_table`). Keep `crc16_ccitt.h` only if still referenced outside logging; keep `kFlashTableSectorA`/`B` reserved in `flash_layout.h` so cal/radio offsets never shift.
- **[MODIFY]** `docs/HARDWARE_BUDGETS.md` (and Hard-Protected `docs/AO_ARCHITECTURE.md` / `docs/SAD.md` only with explicit owner approval): record post-rework Flash/SRAM budgets (~156 KiB SRAM reclaimed!).
- **Checkpoint 5:** `find_dead_code.py` zero findings, 5 RP2350 builds + `check_elf_budget.py` confirm ~156 KiB SRAM reclaim, 2-board bench pass.

---

### Phase 6 — Fresh `starcom::cfdp` (`727.0-B-5`) Class 1 + Transaction Closure USB Offload
- **[NEW]** `starcom/include/starcom/cfdp/` & `starcom/src/cfdp/` (`pdu.{h,cpp}`, `checksum.{h,cpp}`, `entity.{h,cpp}`):
  Clean-slate, zero-heap (`STARCOM_HEAP_WRAP` gated), sans-I/O `starcom::cfdp` module above `starcom::ccsds`. Fixed/Variable PDU header, Metadata PDU (spec-correct **`0x40`** closure-requested bit, Table 5-9), File Data PDU, EOF PDU, Finished PDU (Table 5-7), Modular + Null Checksum (`CFDP-1S-25`), mandatory PDU CRC-16 (`CFDP-1S-06`), Class 1 Source/Destination with Check timer (§4.6.3), and Filestore Delete request (§3.2.15). Designed cleanly for future **Class 2 (NAK/ACK, §4.6.4)** RF offload over the same PDU, checksum, filestore, and `LogStore::read_session(id, offset, span)` interfaces.
- **[NEW]** `starcom/tests/unit/test_cfdp.cpp` & `starcom/docs/CFDP_PICS.md` (full `727.0-B-5` Annex A proforma + host interop harness against `cfdp-py`).
- **[MODIFY]** `starcom/docs/PICS.md`, `starcom/docs/CONFORMANCE.md`, `starcom/standards/ccsds/navigator/data/evidence.json` -> `starcom/docs/SHALL_MATRIX.md`:
  **Explicit PICS Gate:** Add the `CCSDS 727.0-B-5` CFDP Class 1 + Closure row to Master `PICS.md`, record row-by-row Annex A ICS evidence in `CONFORMANCE.md`, and rebuild CCSDS Navigator (`build_navigator.py` + `test_navigator.py`).
- **[NEW]** `src/logging/cfdp_usb_offload.{h,cpp}` & `scripts/cfdp_offload.py`:
  USB UT adapter framing CFDP PDUs in `APID 0x01F` Space Packets over USB CDC + `LogStore` session binding (`delete_session` / `erase_all` only on Table 5-7 `Finished OK` in `Idle`). Host offload tries CFDP Class 1 + closure first and falls back automatically to raw CRC-32 page dump (manual erase only).
- **Checkpoint 6:** Starcom `3/3 PASS` (`--wrap=malloc`), `cfdp-py` round-trip interop PASS, `test_navigator.py` PASS, host `ctest` + 5 RP2350 builds PASS.

---

### Phase 7 — Hardware Re-Verification (Tiny 2350 + Feather) & Stage 17 IVP-135b
- **Tiny 2350 normal flight image (`vehicle-tiny`, zero special harness builds):**
  - Still & speaker-shake dump/decode (zero corrupt pages, zero IMU gaps, exact SI readback, `.ccsds` Yamcs ingest).
  - Power-cut mid-flight & mid-post-landing -> torn last page cleanly skipped, prior pages CRC-32 PASS, reboot appends cleanly with `kResetRecovered` event.
  - Full-stop at `kFlashLogEnd` with `kLogFull` event and zero wrap.
  - CFDP Class 1 + closure USB offload -> Table 5-7 `Finished OK` auto-erase; checksum-failure preserves log; raw-dump fallback keeps erase manual.
  - Section 3.3 parity on **both Tiny 2350 and Feather**: battery USB pull mid-log, I2C bump recovery (`kI2cBusError`/`kImuReinit` logged), vacuum baro check, brownout/power-cut during pad erase, and 1-hour armed quiet-pad soak (zero false DISARM).
- **Stage 17 IVP-135b Self-Test (`profiles/validation.cfg`):**
  - Verify all 5 controlled stimuli (45 deg roll dwell, 60 s level ZUPT, magnet confidence-gate trip, raw vs. calibrated accel static check, Feather RF burst RSSI/SNR +/-3 dB) in decoded `0x016 LogDiagTier2Tm` CSV & XTCE output.
- **Scratch Logger Retirement (`§7`):** Once Tiny 2350 passes full parity on the normal flight image, retire `tools/scratch/tiny2350_bringup/`.

---

### Phase 8 — Immediate Post-Logging Queue & Gated Upgrades (Tracked, Outside Core Closure)
1. **CFDP Class 2 (`727.0-B-5 §4.6.4` NAK/ACK) over RF (Immediate Post-Logging Follow-Up):** Layer acknowledged-mode NAK segment retransmissions, EOF/Finished ACKs, and inactivity timers onto `starcom::cfdp` + `LogStore::read_session(id, offset, span)` for wireless flight-log offload over Proximity-1 FSK/LoRa.
2. **RP2350 Partitioning Stage 2B + Asymmetric Safety-Core Split (Immediate Post-Logging Follow-Up):** Core 1 SRAM placement (`SRAM4..7`), link-time zero-flash proof, A2 silicon `ACCESSCTRL` verification (`xip_main.CORE1 = 0`), `PICO_FLASH_ASSUME_CORE1_SAFE=1` (retiring LL-31 I2C reset), and Core 1 Safety vs. Core 0 I/O separation.
3. **Optional PSRAM Advanced Features & Ultra-High-Rate Rolling/Trigger Ring (`docs/ADVANCED_SETTINGS.md`):** Opt-in moving-ring / trigger-based ring capture (`LogFullPolicy::kTriggerRing` / `kMovingRing`) and extended pre-trigger / 400–1000+ Hz burst staging backed by `psram_base_ptr()` (when `board::kPsramAvailable && psram_ok`) or rotating SD ring files—keeping `Full = Stop` as the safe NOR flash default.
4. **SD Card Backend (`SdFatLogStore`, Near-Term Hardware Add-On):** Implement `LogStore` over SPI/SDIO + FatFs/LittleFS gated by `board::kSdCardAvailable` (2 x 256 B `SPG1` v3 pages per 512 B SD sector in `FLT_NNNN.RCLOG`, per-file `f_unlink` on CFDP `DeleteFile`, optional rotating ring files, SPI bus/CS arbitration if shared) with zero changes to `FlightLogger`, Format 3 codecs, `starcom::cfdp`, or `decode_flight_log.py`.
5. **Compression Gate (CCSDS `121.0-B-3` Adaptive Rice vs. Blackbox Fixed-Tag):** Offline host benchmark on real Phase 7 speaker-shake logs; Format 4 enters firmware only for long missions if it beats packed Format 3 `int16` by a measured shake-log margin.

---

## MCU Resource Budget Impact (`docs/HARDWARE_BUDGETS.md` Checklist)

| Resource | Current Baseline (`d3901a72`) | Projected Post-Phase 5 | Budget Limit |
|---|---|---|---|
| **Vehicle SRAM (`.data` + `.bss`)** | ~`328 KiB` (`63.1%` of 520 KiB; dominated by 200 KiB `g_sramRingBuf`) | **~`172 KiB` (`33.1%` of 520 KiB)** — **~156 KiB freed!** (`~40 KiB` `RecordRing` + `~4 KiB` Core 1 SPSC) | Warn `75%`, fail `85%` |
| **Vehicle Flash (`.text` + `.data`)** | ~`340–362 KiB` (`< 512 KiB` `kFlashFirmwareReserve`) | **~`365–390 KiB`** (+~25–30 KiB new logger/CCSDS/FIFO/CFDP; minus deleted Stage 6 PCM/ring/table code) | Fail `>= 512 KiB` (`__flash_binary_end < kFlashLogStart`) |
| **Core 0 / Core 1 Stacks** | `4 KiB` each (MPU Region 0 + `MSPLIM`) | Unchanged (static `PageBuilder`/`RecordRing`, no frames `> 1024 B`) | Warn `> 1024 B` frame |
| **PIO State Machines** | `PIO0` WS2812, `PIO1` FSK, `PIO2` WDT/TX-Kill | Unchanged (`0` new PIO SMs) | `12` total |
| **Bus / Flash Timing** | Flash writes CLI-only | Stage 2A: `<= 3 ms` max per 256 B page program (~20 pages/s = `<= 6%` max / `0.8%` typ), buffered by ICM-20948 FIFO; `sum(AO WCET) + 3 ms <= 9 ms` on 10 ms tick | `>= 10%` deadline margin (`GSFC-STD-1000`) |

---

## Verification Plan

### Automated Host & Build Tests
1. **Starcom standalone tests (with heap trampoline):**
   ```powershell
   cmake --build starcom/build-ninja-mingw-windows
   ctest --test-dir starcom/build-ninja-mingw-windows --output-on-failure
   ```
2. **RocketChip host unit & script tests:**
   ```powershell
   cmake --build build_host
   ctest --test-dir build_host --output-on-failure
   ```
3. **Codegen, EDS XSD, Yamcs XTCE & CCSDS Navigator/PICS checks:**
   ```powershell
   python tools/eds_codegen/gen_eds.py --check
   python tools/stars_logger/regenerate.py --check
   python docs/gcs/yamcs/mdb/generate_mdb.py --check
   python starcom/standards/ccsds/verify_shelf.py
   python starcom/standards/ccsds/navigator/test_navigator.py
   ```
4. **Pre-commit static & cross-compile gates (all 5 targets including `vehicle-tiny`):**
   - `scripts/audit/full_tree_clang_tidy.sh` clean
   - `python scripts/audit/check_function_size_lizard.py` (`fail=0 review=0`)
   - Cross-compile `build_flight`, `build_flight_field`, `build_station_flight`, `build_station_flight_field`, `build_tiny`
   - `check_elf_paths.py`, `check_field_elf_symbols.py`, `check_elf_budget.py` (including `__flash_binary_end < kFlashLogStart`)
   - `SPIN_OK_31` (including `rocketchip_flash_protocol.pml`)

### Hardware Bench Verification
1. **Phase 3 (Stage 2A Gate):** ICM-20948 FIFO capacity readback, 256 B page-program stall (`flash_gate` `w`), Core 0 WCET high-water marks, and zero IMU sample gaps under speaker shake on Tiny 2350 + Feather.
2. **Push-Gate 2-Board Bench (`scripts/ci/pre_push_gate.py --bench`):** Vehicle `4/4 PASS`, Station `4/4 PASS`, Radio-Link `14/14 PASS` on Feather (`COM5`) + Fruit Jam (`COM7`) per firmware push.
3. **Phase 7 Closure (Tiny 2350 + Feather):** Still/shake decode, power-cut torn-page survival, full-stop at `kFlashLogEnd`, CFDP Class 1 + closure USB offload & auto-erase gate, raw-dump fallback, 1-hour armed soak, I2C bump event logging, and Stage 17 IVP-135b 5-stimulus Tier 2 verification.
