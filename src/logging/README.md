# RocketChip Flight Logging Subsystem (`src/logging/`)

> **Note (Stand-In Guide):** This document is a stand-in deep-dive for the Format 3 flight logging subsystem until RocketChip has a broader "Under the Hood" architecture & CCSDS-to-code guide (tracked on `AGENT_WHITEBOARD.md`).

---

## 1. End-to-End Pipeline ("Under the Hood")

```mermaid
flowchart TD
    subgraph C1["Core 1 — Sensor Loop (Deterministic I2C/SPI)"]
        IMU["ICM-20948 225 Hz HW FIFO"]
        BARO["DPS310 Baro (~32 Hz)"]
        MAG["AK09916 Mag (~100 Hz)"]
        RINGS["Hardware-Agnostic Lock-Free SPSC Rings\nsrc/core1/raw_sample_ring.h (~4.6 KiB SRAM)"]
        IMU --> RINGS
        BARO --> RINGS
        MAG --> RINGS
    end

    subgraph C0["Core 0 — AO_Logger (50 Hz QP/C Active Object, ZERO Flash Calls)"]
        DRAIN["Drain RawSampleRings\nAPID 0x011 (1..14 IMU batch), 0x012 (Baro), 0x013 (Mag)"]
        TELEM["Publish TelemetryState -> AO_Telemetry\n(unconditional, decoupled from logging)"]
        DERIVED["Emit APID 0x001 (Nav 12.5 Hz), 0x014 (Status 1 Hz),\n0x015 (Events), opt-in 0x016 (Tier 2)"]
        HSM["STARS FlightLogger HSM\nsrc/logging/logger_gen/FlightLogger.c"]
        PACK["Pack Whole CCSDS Space Packets into 256 B CRC-32 SPG1 v3 Pages\n-> PendingPageQueue (8 x 256 B)"]
        DRAIN --> HSM
        DERIVED --> HSM
        HSM --> PACK
    end

    subgraph IDLE["Core 0 — qv_idle_bridge() (AO Commandment IV)"]
        STEP["AO_Logger_service_flash_step()"]
        BACKEND["TargetNorFlashBackend -> store_flash_write() Gate\ncore1_i2c_pause -> flash_gate -> NOR op -> i2c_master_reset -> resume"]
        SCRATCH["RP2350 watchdog_hw->scratch[0..1]\nMid-Flight Reset Recovery Token"]
        NOR[("QSPI NOR Flash Log Region\nkFlashLogStart .. kFlashLogEnd (0x10080000+)")]
        STEP -->|"<= 1 page prog (~0.6-3 ms) OR <= 1 sector erase (IDLE only)"| BACKEND
        BACKEND --> NOR
        STEP -.-> SCRATCH
    end

    subgraph GND["Offload & Ground Decoding"]
        CFDP["Primary: starcom::cfdp (CCSDS 727.0-B-5 Class 1 + Closure, APID 0x01F)\nAuto-erase ONLY on CRC-valid Finished OK + IDLE + ground"]
        DUMP["Fallback: Non-Blocking CLI 'd' Binary LOGDUMP + CRC-32\n(Manual erase only)"]
        DEC["scripts/decode_flight_log.py\n-> SI CSV + Raw .ccsds Stream (Yamcs XTCE 1.2)"]
        CFDP --> DEC
        DUMP --> DEC
    end

    RINGS --> DRAIN
    RINGS --> TELEM
    PACK --> STEP
    NOR -->|"O(1) read_session(id, offset, span)"| CFDP
    NOR -->|"O(1) read_session(id, offset, span)"| DUMP
```

### FlightLogger HSM Lifecycle (STARS-Generated, SPIN LTL Verified)

```mermaid
stateDiagram-v2
    [*] --> Idle : Boot (clean)
    [*] --> Logging : Watchdog reset with active session token\n(kPageFlagRecovery + kResetRecovered)

    Idle --> Armed : Flight Director ARM\n(pre-trigger SRAM ring active, 0 flash writes)
    Idle --> Logging : Manual start (DEV_MODE q->l)
    Idle --> Idle : Erase request (x -> YES)\n[ONLY state allowed to erase]

    Armed --> Idle : DISARM / ABORT
    Armed --> Logging : Launch / Trigger\n(flushes ~3.4 s pre-trigger ring)

    Logging --> PostLanding : LANDED\n(continues for profile stop window, default 120 s)
    Logging --> Stopped : Manual stop
    Logging --> Full : Flash region exhausted (LogFullPolicy::kStop)

    PostLanding --> Stopped : Stop window elapsed
    PostLanding --> Full : Flash region exhausted

    Stopped --> Idle : Reset / Disarm ready
    Full --> Idle : Operator erase in ground IDLE
```

---

## 2. CCSDS Standards-to-Code Trace

| CCSDS Book | Role in Logging | Source of Truth / Spec | Generated / Authored Code | Verification & PICS |
|---|---|---|---|---|
| **CCSDS 876.0-B-1** (SEDS) | Single-source packet schema (`DataTypeSet` / `ContainerDataType`) | [`tools/eds_codegen/rocketchip_packets.eds.xml`](../../tools/eds_codegen/rocketchip_packets.eds.xml), [`seds_subset.xsd`](../../tools/eds_codegen/seds_subset.xsd) | [`tools/eds_codegen/gen_eds.py`](../../tools/eds_codegen/gen_eds.py) → [`log_ccsds_codecs_gen.h`](log_ccsds_codecs_gen.h), [`log_ccsds_codecs_gen.cpp`](log_ccsds_codecs_gen.cpp), [`scripts/log_format3_spec_gen.py`](../../scripts/log_format3_spec_gen.py) | `eds_codegen_check`, `eds_codegen_tests`, [`starcom/docs/PICS.md`](../../starcom/docs/PICS.md) |
| **CCSDS 660.0-B-2** (XTCE 1.2) | Ground telemetry database (Yamcs MDB) | Generated from SEDS XML via `gen_eds.py` (`generate_mdb.py` delegates) | [`docs/gcs/yamcs/mdb/rocketchip.xml`](../../docs/gcs/yamcs/mdb/rocketchip.xml) | `yamcs_mdb_parity`, `yamcs_live_xtce_oracle`, `scripts_decode_flight_log_v3` |
| **CCSDS 133.0-B-2** (Space Packet) | Self-delimited packets inside `SPG1` v3 pages + CFDP offload | APIDs `0x001`–`0x002`, `0x010`–`0x016`, `0x01F` (idle `0x7FF` excluded) | [`starcom/src/ccsds/space_packet.cpp`](../../starcom/src/ccsds/space_packet.cpp), [`log_ccsds_codecs.h`](log_ccsds_codecs.h), [`log_ccsds_codecs.cpp`](log_ccsds_codecs.cpp) | `test_log_ccsds_codecs`, `starcom.unit`, [`starcom/docs/PICS.md`](../../starcom/docs/PICS.md) |
| **CCSDS 301.0-B-4** (Time Code) | CUC Level 2 `(4,2)` monotonic & Level 1 `(4,0)` TAI epoch | 6-byte `(coarse_s, fine_16)` secondary header on `0x010`–`0x016` | `stamp_cuc_l2_us()` in [`log_ccsds_codecs.cpp`](log_ccsds_codecs.cpp), [`standards/TIME_STANDARD.md`](../../standards/TIME_STANDARD.md) | `test_log_ccsds_codecs`, `test_decode_flight_log_v3.py` |
| **CCSDS 727.0-B-5** (CFDP Issue 5) | Class 1 + Transaction Closure (`§4.6.3`) offload & Filestore Delete | Version `001`, `Table 5-9` `0x40` closure bit, mandatory PDU CRC-16, Modular + Null checksum, `Table 5-7` Finished | [`starcom/include/starcom/cfdp/`](../../starcom/include/starcom/cfdp/), [`starcom/src/cfdp/`](../../starcom/src/cfdp/), [`cfdp_usb_offload.h`](cfdp_usb_offload.h), [`cfdp_usb_offload.cpp`](cfdp_usb_offload.cpp), [`scripts/cfdp_offload.py`](../../scripts/cfdp_offload.py) | `starcom/tests/unit/test_cfdp.cpp` (`--wrap=malloc`), `test_cfdp_usb_offload`, `scripts_cfdp_offload`, [`starcom/docs/CFDP_PICS.md`](../../starcom/docs/CFDP_PICS.md) |

---

## 3. Packet Catalog (Format 3 `SPG1` Pages)

Every 256-byte flash page ([`sensor_page_log.h`](sensor_page_log.h)) has a 12-byte header (`"SPG1"`, `format = 3`, `flags` (`kPageFlagRecovery` / `kPageFlagOverflow`), `session_id`, `page_seq`), a **236-byte payload** holding whole concatenated CCSDS Space Packets (no cross-page packets), and an 8-byte trailer (`used_bytes`, `packet_count`, IEEE 802.3 `CRC-32`).

| APID | SEDS Container | Wire Size | Rate / Trigger | Purpose |
|---|---|---|---|---|
| `0x001` | `NavTm` | `57 B` | 12.5 Hz (shared with RF) | Fused ESKF attitude, velocity, baro/GPS altitude, MET/UTC |
| `0x002` | `DiagTm` | `43 B` | Optional (shared with RF) | Link & timing diagnostics |
| `0x010` | `LogSessionTm` | `44 B` | Session start (1st packet) | Git hash, reset reason, board/profile ID, IMU FS/DLPF/ODR regs, TAI epoch |
| `0x011` | `LogImuBatchTm` | `31..200 B` | 1..14 raw `int16` samples @ 225 Hz | Bit-exact raw accel/gyro counts + per-sample `delta_ticks` & clip/overflow quality |
| `0x012` | `LogBaroTm` | `20 B` | On new DPS310 sample (~32 Hz) | Pressure (Pa) and baro temperature (°C) |
| `0x013` | `LogMagTm` | `18 B` | On new AK09916 sample (~100 Hz) | Raw magnetometer XYZ counts |
| `0x014` | `LogStatusTm` | `50 B` | 1 Hz | I2C errors, drops, FIFO overflows, overrange counts, MCU/IMU temp, flash/Core 0 WCET max µs |
| `0x015` | `LogEventTm` | `17 B` | Urgent / immediate flush | Phase changes, pyro fire, abort, trigger, confidence, I2C/IMU reinit, reset recovery, log full/stop |
| `0x016` | `LogDiagTier2Tm` | `64 B` | 10 Hz (opt-in `LOG_DIAG_EN 1`) | Mahony quat, gyro bias, ZUPT, confidence, ESKF-Mahony div, RF RSSI/SNR, raw vs. cal accel (`profiles/validation.cfg`) |
| `0x01F` | `CfdpPdu` | Variable | USB offload only | CCSDS `727.0-B-5` CFDP PDUs (`Metadata`, `FileData`, `EOF`, `Finished`) |

---

## 4. Safety Invariants & Verification Proofs

1. **Zero `flash_safe_execute()` inside AO handlers (AO Commandment IV):** `AO_Logger` and `FlightLogger` never touch QSPI flash. `qv_idle_bridge()` calls `AO_Logger_service_flash_step()` to program at most **one** 256 B page or erase **one** 4 KB sector per idle turn.
2. **Erase strictly `Idle`-only:** Enforced structurally by the STARS-generated HSM ([`tools/stars_logger/FlightLogger.plantuml`](../../tools/stars_logger/FlightLogger.plantuml)), double-checked against `AO_FlightDirector_is_ground_state()`, and formally model-checked in SPIN (`tools/spin/rocketchip_flash_protocol.pml`: 5/5 LTL properties `errors: 0`).
3. **RP2350 multicore & I2C safety (R-17 / LL-31 / Stage 2A):** [`target_nor_backend.h`](target_nor_backend.h) wraps every flash op in `core1_i2c_pause()` → `flash_gate_begin()/end()` → `store_flash_write()` → `i2c_master_reset()` → `core1_i2c_resume()`. The ICM-20948 225 Hz hardware FIFO ([`src/drivers/icm20948.cpp`](../drivers/icm20948.cpp)) buffers samples across `~1–3 ms` page programs while respecting the `17 B` single-transfer I2C budget. [`src/diag/core0_wcet.h`](../diag/core0_wcet.h) tracks `sum(AO WCETs) + max(flash_prog_max_us, 3000 us) <= 9000 us`.
4. **Power-cut & mid-flight reset survivability:** Append-only 256 B pages with per-page CRC-32 mean power loss at most tears the last page (detected & skipped by `NorFlashLogStore::scan()` and `decode_flight_log.py`). Watchdog scratch registers ([`log_recovery_scratch.h`](log_recovery_scratch.h)) carry the active session across non-POR resets so `AO_Logger_start()` resumes appending with `kPageFlagRecovery` and `kResetRecovered`.
5. **Default `Full = Stop` (no wrap in flight):** `LogFullPolicy::kStop` freezes storage at `kFlashLogEnd` and enters sticky `FULL`. Future rolling/trigger ring modes (`kTriggerRing` / `kMovingRing`) are modeled in [`include/rocketchip/log_policy.h`](../../include/rocketchip/log_policy.h) for optional PSRAM / SD card deployments.
6. **Hardware-agnostic storage & sensors:** `FlightLogger` knows nothing about ICM-20948 or QSPI NOR. [`log_store.h`](log_store.h) provides a compile-time, vtable-free (P10 Rule 9) seam (`NorFlashLogStore<Backend>`) with `O(1)` random-access `read_session(id, offset, span)` so both **CFDP Class 2 NAK retransmission over RF** and a future **SD card `SdFatLogStore`** (2 × 256 B `SPG1` pages per 512 B SD sector in `FLT_NNNN.RCLOG`) drop in without touching `FlightLogger`, codecs, or `decode_flight_log.py`.

---

## 5. Operator CLI & Host Tools

- **Vehicle CLI (`src/cli/cli_flight_log.cpp`):**
  - `g` — List stored Format 3 sessions (session ID, format version, pages, KB, recovery flag, flash % used)
  - `l` — Print Format 3 logger HSM state, storage, FIFO overflows, drops, and Core 0 WCET budget
  - `d` — Non-blocking binary `LOGDUMP` download (`LOGDUMP BEGIN ... / <raw SPG1> / LOGDUMP END <crc32>`)
  - `x` — Strictly `Idle`-only top-down sector erase (`YES` + ENTER confirmation)
  - `q` → `l` (`DEV_MODE` + `v` only) — Manual log start/stop for desk/shake captures
- **Host scripts:**
  - `python scripts/decode_flight_log.py --port COM5 --list`
  - `python scripts/decode_flight_log.py --port COM5 --flight 1 --output flight1.csv --ccsds-out flight1.ccsds`
  - `python scripts/cfdp_offload.py --port COM5 --flight 1 --output flight1.csv --ccsds-out flight1.ccsds`
