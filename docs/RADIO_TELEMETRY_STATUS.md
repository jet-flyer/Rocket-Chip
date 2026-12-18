# Radio & Telemetry Status

**Purpose:** Single tracking document for all radio, telemetry, and ground station work — done, planned, and deferred. Prevents decisions from being buried in council minutes.

**Last Updated:** 2026-12-17 (FSK Stages 1A–4b complete; `sx1276_*` driver stack & `APID 0x002 DiagTm` live)

---

## Architecture Overview

### Three-Layer Telemetry Model (Council-approved 2026-02-27)

1. **Onboard Log:** PCM fixed frames → PSRAM ring buffer → flash post-landing (200Hz, full ESKF state + raw sensors)
2. **Live Telemetry:** CCSDS Space Packets → LoRa (5-10Hz, attitude + position + health)
3. **Post-Flight:** Decommutate PCM log → repackage as CCSDS → replay to OpenMCT at full rate

### AO Stack (3 council reviews, 2026-03-30)

```
Application (FD, Logger) → submit_packet(apid, pri, data, len)
         ↓ SIG_TELEM_FRAME
AO_Telemetry (protocol) → CCSDS/MAVLink encoding, APID mux, rate dividers
         ↓ SIG_RADIO_TX / ↑ SIG_RADIO_RX    ↓ SIG_GCS_CMD (uplink)
AO_Radio (hardware)     → STARS radio_gen HSM + ao_radio_fsk   AO_FlightDirector
         ↓ SPI + PIO1/PIO2                      (live flight/station dispatch)
Radio Driver (sx1276_core / sx1276_fsk / sx1276_lora / sx1276_pio_dma)
```

- AO_Telemetry is radio-agnostic. AO_Radio is protocol-agnostic.
- Swapping radio hardware (RFM69, SX1280, WiFi) only changes AO_Radio.
- AO_Radio ticks at 100Hz (fixed). AO_Telemetry ticks at encode rate (2-10Hz).
- RadioTxEvt/RadioRxEvt use QP/C dynamic event pools (depth 3 each).
- TX-busy policy: drop and log. TX timeout → kRxWindow (prioritize RX).
- Relay: link-layer only in AO_Radio (CRC check, no payload decode).
- Radio init failure: probe-first, "no hardware" flag, Telem still encodes for USB MAVLink.

### TX power (`sx1276_core.cpp`, 2026-12-17)

The clean-slate driver writes PA & OCP settings in `sx1276_set_tx_power()` (`rfm95w` retired in Stage 2b `99438dab`):

- **FSK Continuous Mode (`sx1276_fsk`):** Hard Part 15 guard locks FSK TX power to **`<= +2 dBm`** (`kErrRegulatoryLocked` rejects higher requests via profile, CLI, or OTA) until post-FSK Part 97 unlock (`OD-2`).
- **LoRa Fallback (`sx1276_lora`):** Continuous cap is `+17 dBm` (`RegPaDac = 0x84`); `+20 dBm` (`RegPaDac = 0x87`, `OutputPower = 15`) requires `sx1276_set_tx_high_power(dev, true)` or `RC_RFM95_ALLOW_20DBM`, and `18`/`19 dBm` are rejected (`CmdAckResult::kDenied`, reason `1/2/3`).
- **`RegOcp = 0x31` (`140 mA`)** is actively configured on power changes (overriding `0x2B` `100 mA` reset default; Rev. 4 §5.4.2 p.83, p.109).
- **`+20 dBm` Safety Enforcement:** `sx1276_core.cpp` limits `+20 dBm` bursts to `100 ms` with a `99x` cooldown (`<= 1%` duty, `kErrDutyCycleLimit`) and `PIO2 SM3` (`pio/rf_tx_kill.pio`) enforces CPU-independent `NRESET` kill (`10.0 s` `<= +17 dBm` / `100 ms` `+20 dBm`; Rev. 4 §5.4.3 p.84 Table 35). Conducted power, board current draw, and antenna VSWR (`<= 3:1`) remain unmeasured on RF test equipment.

The PDF in this repo is SX1276 DS Rev. 4, March 2015 (`docs/hardware/datasheets/SX1276-datasheet.pdf`). Older comments named Rev. 6 and Rev. 7. Those names do not match the PDF.

### Device Roles (Three Jobs)

| Role | Radio | Sensors | ESKF | Flight Director |
|------|-------|---------|------|-----------------|
| Vehicle | TX (+ optional RX windows) | Active | Active | Active |
| Station | RX continuous | Optional | Inactive | Inactive |
| Relay | RX → re-TX | None | Inactive | Inactive |

---

## Completed Work

### Stage 7: Radio & Telemetry (2026-02-25 to 2026-03-08)

| IVP | Title | Date | Notes |
|-----|-------|------|-------|
| IVP-57 | RFM95W Radio Driver | 2026-02-25 | 100% loopback, through-wall, 8 gates. RSSI/SNR verified. |
| IVP-58 | Telemetry Encoder | 2026-03-03 | CCSDS 54B + MAVLink 4-msg set. Strategy pattern. CRC-16-CCITT. |
| IVP-59 | Telemetry Service (TX) | 2026-03-05 | 2/5/10Hz configurable. Duty cycle tracking. APID prioritization stub. |
| IVP-60 | RX Mode + CCSDS Decode | 2026-03-07 | CSV output, NeoPixel RX status, 5-min soak. |
| IVP-61 | MAVLink Re-encode + QGC | 2026-03-08 | QGC High Latency mode. Heartbeat + SYS_STATUS + ATTITUDE + GLOBAL_POS. |

**Stage 7 Soak Results:** 607 packets, 0 CRC errors, 98.7% delivery rate.

### Data Structures (IVP-49, Stage 6)

- **Space Packet structures (`133.0-B-2` / `301.0-B-4`, `rc_sdu_codecs.{h,cpp}`):**
  - `0x001` (`kNavApid` / `NavTm`, `57 B`): `6 B` primary + `12 B` CUC L2 `(4,2)` & L1 `(4,0)` TAI secondary header + `39 B` big-endian nav body (Expedited QoS).
  - `0x002` (`kApidDiag` / `DiagTm`, `43 B`, **LIVE in Stage 4a `da86975a`**): `6 B` primary + `6 B` CUC L2 + `31 B` link/time correlation diagnostics (`kDiagSduUserBytes = 37`, Expedited QoS).
  - `0x003` (`kCmdApid` / `CmdTc`, `30 B`): telecommands, station -> vehicle (`Sequence Controlled`).
  - `0x006` (`kCmdAckApid` / `CmdAck`, `12/18/20 B`): command ACKs, vehicle -> station (`Sequence Controlled`).
  - `0x004` (`kApidNavWithConfig`): retired pre-Starcom nav format (removed in Step 4.3 `326b6d39`).
  - Legacy `rfm95w_send()` notes below remain historical record of Stage 12A architecture evolution.

### Radio Hardware Verified

- RFM95W (SX1276) on SPI, GPIO-controlled CS
- 915MHz ISM band, 20dBm TX power
- LoRa SF7/BW250 primary mode
- Fruit Jam: SPI1 (GPIO 28/30/31), CS=10, RST=6, IRQ=5

---

## Planned (Stage 12A — Fruit Jam GCS)

### Non-Blocking TX Split (Critical Path)

Split `rfm95w_send()` into `send_start()` (write FIFO + set TX mode, ~200µs) and `send_poll()` (check RegIrqFlags, ~2µs). Eliminates the 50-150ms blocking call inside AO handler that caused queue overflow crash (LL Entry 32).

TX failure escalation: 1 consecutive timeout → log, 3 → chip reinit, 5 → error flag to health system.

### AO_Radio / AO_Telemetry Split

Extract radio hardware concerns from AO_Telemetry into new AO_Radio. AO_Telemetry becomes protocol-only (encoding, APID mux, rates). AO_Radio owns RadioScheduler + driver. Communication via SIG_RADIO_TX / SIG_RADIO_RX events.

### RadioScheduler (~100 lines)

Half-duplex state machine. TX-priority with RX windows between slots. States: kIdle, kTxActive (polling send_poll), kRxWindow, kRxContinuous. Never inspects packet contents.

### Three-Job System

DeviceRole enum: kVehicle, kStation, kRelay. Compile-time default with flash-stored CLI override (override deferred to later step). Radio capability universal — job determines how the radio is used.

### RadioConfig in `.cfg`

User-facing: protocol (ccsds/mavlink), nav_rate_hz (2/5/10), power_dbm (2-17, or 20 with the opt-in). 18 and 19 are rejected. Generator derives SF/BW/CR. Advanced overrides deferred to V2.

### Station Enhancements

- 5x NeoPixel RSSI bar (Fruit Jam has 5 NeoPixels)
- Station CLI: RX stats, output toggle, GPS status, distance-to-rocket
- Relay Job: RX → validate CCSDS → re-TX, seq dedup, blue LED

---

## Deferred Work (Tracked)

### Stage 13/14: Multi-APID Telemetry

| Item | Source | Notes |
|------|--------|-------|
| APID 0x002 diagnostics packet | Council 2026-02-27 | Nav at 5-10Hz, Diag at 0.5-1Hz. APID field already in header. |
| Diagnostics packet definition | Council 2026-02-27 | Candidate fields: ESKF P-diagonals (24 floats), baro/GPS innovation NIS, confidence gate state, health_primary/secondary bytes, Core1 loop count, ESKF reset count. Exact packing deferred to implementation. |
| TX packet queue (rate dividers) | Council 2026-03-30 | Nav-priority tiebreak, depth 2+1. Not a priority queue DS. |
| RX APID routing dispatch | Council 2026-03-30 | Switch on APID in telemetry service. Trivial when second APID exists. |
| `submit_packet(apid, priority)` API | Council 2026-03-30 | Design now (Stage 12A), implement trivially. Full queue in 13/14. |

### IVP-62: Bidirectional MAVLink Commands — COMPLETE (2026-04-08)

IVP-62a–d all complete on main. `ivp62-wip` branch deleted (content ported).

- IVP-62a: GCS connection state machine + USB CDC output gating
- IVP-62b: MAVLink RX parser (14 host tests, param/command/mission dispatch)
- IVP-62c: Station→vehicle ARM command over LoRa (HW verified)
- IVP-62d: QGC direct USB working (0xFD CLI lockout, CDC TX buffer 1024B, CRLF disable, 10ms stdout timeout)

Remaining: QGC USB jitter polish (Stage 14A).

### FSK Continuous Bitstream — **LIVE (Stages 1A–4b, `774666ad..0a729a26`)**

**Replaced historical LoRa-only baseline as primary bearer:** Uses the `sx1276_fsk` + `PIO1` DMA (`DIO1 DCLK` / `DIO2 DATA`) + `PIO2 SM3` RF kill stack alongside `sx1276_lora` runtime fallback (`OD-3` 1-bit `SET PL EXTENSIONS` switch, `44f5b80f`):

- `8` CCSDS discrete coded symbol rates `2..256 ksym/s` (`2048 B` V-3 / `2055 B` PLTU max, `tools/fsk_catalog/fsk_catalog.json`) verified live (`scripts/stage3_fsk_bench.py`: `36/36`, `300 s` soak at `514.7 us/B` vs LoRa `1257.4 us/B`).
- `211.2-B-3` continuous stream (`CsTxStream` `0x352EF853` Idle / `CsRxSync`), `K=7` Conv default FEC + `LDPC(2048,1024)` + 64-bit CSM verified live down to `G6 -48 dB` LNA attenuation (`scripts/stage4b_fec_bench.py` `18/18`).
- `211.0-B-6 §5` CUC time correlation verified `< 1 ms` across `2..256 ksym/s` (`scripts/stage4a_time_bench.py` `11/11`, `-154..+163 us`, `APID 0x002 DiagTm`).
- Historical Stage 12A/14 council bullets below are superseded by `starcom::ccsds` COP-P/MAC + `docs/plans/historical/FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md`.

### IVP-64: Radio Mode Profiles (Stage 13/14)

Mission Profile-driven radio register config:
- SF7/BW125: default (5-15km range)
- SF9-12/BW125: HAB (15-50+km, low data rate)
- SF6/BW500: short-range/drone (1-5km, high rate)
- FSK packet: 50-100 kbps high-rate

### IVP-65: Native MAVLink TX

Transmit MAVLink natively over LoRa (not CCSDS + re-encode) for drone profiles or direct QGC without ground-side translation.

### Transfer Frames

- Skip over LoRa (duplicates LoRa packet features: sync, framing, CRC, FEC)
- Use over serial/UART for wired GCS (Stage 12B Yamcs ingestion)
- Use over Gemini inter-board bus (future)
- Use over FSK continuous bitstream (Titan tier)

### Ground Station (Stage 12B — Linux)

| IVP | Title | Status |
|-----|-------|--------|
| IVP-92 | Yamcs Instance + XTCE | Placeholder |
| IVP-93 | OpenMCT Integration | Placeholder |
| IVP-94 | Ground Station Pi Image | Placeholder |
| IVP-95 | Post-Flight Analysis Tools | Placeholder |
| IVP-96 | Web Dashboard | Placeholder |
| IVP-97 | Mobile / Remote Access | Placeholder |

### Command Authority (Safety — Council Review Required)

When bidirectional comms are wired up:
- Received commands validated against flight phase
- BOOST/COAST/DESCENT: reject all state-changing commands, log only
- IDLE/ARMED: allow arm/disarm with confirmation sequence
- **Pyro commands via radio: NEVER.** Pyro is autonomous or manual arm switch.
- Council review required before any vehicle accepts radio commands in flight.

### Other Deferred Items

| Item | Source | Notes |
|------|--------|-------|
| 5-NeoPixel RSSI bar | Whiteboard | Old code in `ground_station/radio_rx.cpp`, needs port to new arch |
| Range test results | IVP-61 gate | `docs/benchmarks/RANGE_TEST_RESULTS.md` not yet created |
| XTCE dictionary template | Council 2026-02-27 | For Yamcs (Stage 12B) |
| PCM frame expansion | Whiteboard | Current 55B full. Extended frame for Stage 12 GCS decode. |
| Mission Profile OTA boot-load | PROJECT_STATUS | `.cfg` → binary blob → flash. Future — compile-time is intentional safety path. |
| Flash-stored DeviceRole | Council 2026-03-30 | CLI `role` command, persists across reboots |

---

## Link Budget Reference (Calculated Estimates; Field Range Walk Pending)

| Metric | Value | Source / Qualification |
|--------|-------|--------|
| Max LoRa payload | 255 bytes (PLTU) / 248 B V-3 | SX1276 FIFO cap (`kV3DataMax=243` LoRa fallback; `2048 B` V-3 / `2055 B` PLTU on FSK) |
| FSK vs LoRa throughput (`64k/32k` soak) | `514.7 us/B` (`25.1%` duty) vs `1257.4 us/B` (`59.1%` duty) | Measured on bench (`2026-12-17_fsk-stage3-acceptance.md`) |
| CCSDS packet (57B NavTm) airtime @ SF7/BW250 | ~25 ms | Calculated |
| TX power (LoRa field opt-in / FSK current guard) | `+17..+20 dBm` LoRa / `<= +2 dBm` FSK | `sx1276_core` (conducted RF power & VSWR unmeasured; `+17 dBm` FSK awaits Part 97) |
| SX1276 sensitivity @ SF7/BW250 | -120 dBm | Datasheet (unmeasured on `#3231`/`#3072`) |
| Link margin @ 10 km (LoRa) | +29.3 dB | Calculated link budget (no field measurement yet) |
| Practical range (omni-omni, ground) | ~2 km LOS | Estimated (`B-U11`; outdoor `T1`/`T9` RHCP walk pending) |
| Practical range (to apogee) | ~5-8 km | Estimated (better Fresnel zone; unmeasured) |

---

## Decision Documents (Reference)

| Document | Date | Content |
|----------|------|---------|
| `docs/decisions/Telem+logging/council_telemetry_protocol.md` | 2026-02-27 | Protocol selection, APID strategy, FSK, config |
| `docs/decisions/Telem+logging/council_data_logging.md` | 2026-03-03 | Logging tiers, struct model, stage resequencing |
| `docs/decisions/Telem+logging/telemetry_comparison.md` | 2026-02-27 | Protocol × radio comparison, link budgets, airtime matrix |
| `docs/decisions/Telem+logging/revised_ivp_stages.md` | 2026-03-03 | Stage numbering after logging pull-forward |
| `docs/plans/STAGE7_RADIO_TELEMETRY.md` | 2026-03-07 | Stage 7 implementation plan (complete) |
| `docs/plans/STAGE12A_RADIO_MODULE.md` | 2026-03-30 | Stage 12A plan: AO split, RadioScheduler, 3 council reviews |

---

*Update this document when radio/telemetry work is completed, new decisions are made, or deferred items are promoted to active development.*
