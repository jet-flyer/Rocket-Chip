# Plan: CCSDS-Driven LED & Notification Bridge

**Date:** 2026-12-21 (Revised 2026-12-22 after Claude Review 1)
**Status:** Completed (`2026-12-22`; verified on hardware bench: `vehicle 4/4 PASS`, `station 4/4 PASS`, `radio-link 14/14 PASS`, `fwtree bc87a6a1b421`, bench key `66e590d29ba5`)
**Scope:** `AGENT_WHITEBOARD.md` `Next Up` Item 1 (`starcom/AGENT_WHITEBOARD.md` `CCSDS-driven LED and notification bridge`) only. Unrelated whiteboard items stay out of this commit/push (`C-m6`).
**Council Reviewed:** Retired NASA/JPL Avionics Lead, Advanced Hobbyist Rocketeer, CubeSat Startup Engineer, ArduPilot Core Contributor (`2026-12-21`).
**Primary Sources Verified:**
- CCSDS `211.0-B-6` (Proximity-1 Data Link Layer — MAC & COP-P, Annex D loss notices `E83`/`PA4`/`E85`/`DLL-194`/`DLL-195`), `211.1-B-4 §3.2.3.3–3.2.3.4` (`CARRIER_ACQUIRED` / `SYMBOL_INLOCK_STATUS`), `211.2-B-3` (C&S Sublayer); plus informative/draft context from `210.0-G-2` (`§3.2.2.3` automatic event reports, `§4.1.5` return-channel SNR + Proximity-1 metrics, `§C7` low-RF-level lock lesson) and `235.1-R-1` (`§5.2.3.9`/`§5.2.3.13`/`§6.2.3.2`, Annex G #11 `CARRIER ONLY RECEIVED`).
- `docs/hardware/datasheets/SX1276-datasheet.pdf` (Semtech Rev. 4, March 2015) Table 8 (`RFS_F_HF` split-path, p. 16), Table 10 (`RFS_L*_HF` split-path, p. 20), and §5.5.5 (p. 87) negative-SNR LoRa packet strength formula and RSSI calibration note.
- ArduPilot `AP_RSSI` (`read_receiver_rssi()` vs. `read_receiver_link_quality()`), ExpressLRS/CRSF dual-threshold `LQ` + `RSSI` practice, SiK/RFD900 LED conventions.
- MIL-STD-1472 (Human Engineering Design Criteria Standard — indicator color meanings and redundant coding; informative reference only, not a binding conformance claim).

---

## 1. Problem Statement

Today, Station link LED indication is driven by LoRa-era logic scattered across four files:
1. `src/active_objects/ao_radio.cpp` (`handle_rssi_bar()`, lines 924–948) inspects `StarcomLinkStatus` (`sc.peer_plcw && sc.mac_mode == 3U`), calls `station_bar_mode()` (`src/active_objects/station_bar_mode.h`), and posts `AO_Notify_post_station_link(mode, rssi, /*apply=*/false)`.
2. `station_bar_mode.h` uses an invented `2 s` RX-age dwell (`kStationBarHoldMs`) rather than Prox-1 MAC session/Annex D loss events (`rf_link_health.h`), and exposes only 4 coarse states (`NoSignal`, `Waiting`, `RfHeard`, `Locked`):
   - `MacMode::connecting_t`/`connecting_l` (hailing), `FopPState::s2_resync` (COP-P sync loss), and active `COMM_CHANGE` (`apply` is hardcoded `false`) are not represented.
   - `NoSignal` lights pixel 0 dim red on normal boot before the vehicle powers on (overloading red for benign standby).
3. Hardcoded LoRa dBm tables exist in **three** places and disagree with each other (`C-D7`):
   - `src/drivers/ws2812_status.cpp` (`ws2812_set_rssi_bar()`, lines 153–196): `-60 / -70 / -80 / -95 dBm`, yellow below `-70 dBm`.
   - `src/active_objects/ao_notify.cpp` (`station_rssi_step()`, lines 398–404): `-60 / -70 / -80 / -95 dBm` used for dedup.
   - `src/cli/rc_os_dashboard.cpp` (`rssi_color()`, lines 83–87; `rssi_pct`, line 221): yellow below `-80 dBm`, percentage hardcoded `((rssi + 120) * 100) / 80`.
   - Across the 8 FSK rates (`2..256 ksym/s`), SX1276 Table 8 split-path HF sensitivity spans `23 dB` (`-119 dBm` to `-96 dBm`), and LoRa decodes below the thermal noise floor where raw `RegPktRssiValue` saturates without §5.5.5 negative-SNR correction (`C-M2`).
4. `AO_Radio` is doing CCSDS link-state interpretation even though `AO_Telemetry` owns `ProxLinkSession` (`g_pump`) and `AO_RfManager` already owns 10 Hz Prox-1 MAC link health (`LinkState` + rolling `lq_pct` -> `AO_Notify`).

---

## 2. Council Decisions Summary (`C-m5`)

A 4-persona council (**JPL**, **Rocketeer**, **CubeSat**, **ArduPilot**, `2026-12-21`) reached consensus on five points:
1. **Hardware-decoupled `%` at the Starcom boundary:** `starcom::adapters::link_notify.h` accepts normalized `signal_pct` (`0..100`) and a debounced `link_degraded` flag — zero dBm, zero SX1276, zero LED count (matching ArduPilot `AP_RSSI` normalization).
2. **Margin above sensitivity (not flat dBm offsets):** Rocket-Chip computes `signal_pct` from `margin_db = effective_rssi_dbm - rx_sensitivity_dbm` per active LoRa/FSK mode, applying SX1276 §5.5.5 negative-SNR correction on LoRa (`C-M2`). Raw `rssi_dbm`, `snr_db`, and `LQ %` remain visible on the dashboard and logs.
3. **No opaque fusion:** Bar height shows signal margin (`signal_pct`, answering "how strong is the signal?"); color (`SignalGrade`) warns Yellow if **either** margin drops low **or** `LinkState::kTrackDegraded` fires (logical OR of two independent guards, matching ExpressLRS/ArduPilot practice).
4. **MIL-STD-1472 informative reference (`standards/HUMAN_FACTORS_REFERENCE.md`):** Blue = advisory standby, Green = nominal/ready, Yellow = caution/transition/degraded, Red = loss/failure only (`C-D3`). No yellow vs. orange split on WS2812B LEDs. Pair color with motion/cadence.
5. **1-LED canonical core vs. >1-LED auxiliary rendering; no new AO:** Single-LED status patterns are the essential core (status first, no bar height on 1 LED); multi-LED bar/sweep patterns are optional auxiliary renderings in `AO_LedEngine`. Reuse existing `AO_RfManager` -> `AO_Notify` -> `AO_LedEngine` without adding a 10th AO.

---

## 3. Informative Reference Doc (`standards/HUMAN_FACTORS_REFERENCE.md`)

Add `standards/HUMAN_FACTORS_REFERENCE.md` as an **informative reference** (non-binding guidance, analogous to CCSDS Green Books — consulted when no stricter domain rule applies):
- **MIL-STD-1472** indicator color meanings (Red = emergency `3–5 Hz` or failure/loss, Yellow = caution/marginal/transition, Green = nominal/Go, White = neutral/auxiliary, Blue = advisory standby) and redundant-coding rules: pair color with cadence/motion, avoid confusable WS2812B hues (yellow vs. orange), avoid flat dimness as a state cue (poor outdoor/sunlight readability), and use discrete Green/Yellow transitions rather than continuous hue blending.
- **1-LED canonical core vs. >1-LED auxiliary rule:** Single-LED status patterns (solid, low-duty standby blink, breathe/pulse, 2 Hz flash) are the essential core vocabulary (with binary-GPIO fallback `kBreathe -> kBlink` for non-PWM hardware). Multi-LED (>1 pixel) effects (signal-strength bar, 1-pixel Cylon sweep) are optional auxiliary renderings in `AO_LedEngine`, never part of the Starcom adapter or essential notification contract. *(Context: a Rocket-Chip product-specific pattern layer is planned later above this core.)*

---

## 4. Architecture, Active Object Boundaries, and Protocol Mapping

### 4.1 Active Object Ownership (No New AO)

Reuse existing Active Objects (`docs/AO_ARCHITECTURE.md`):
- **Non-core Starcom adapter (pure library, non-AO):** `starcom/include/starcom/adapters/link_notify.h` — portable C++20 in `starcom::adapters`. Zero Pico SDK, zero QP/C, zero Rocket-Chip headers (`starcom/CONTRIBUTING.md` one-way rule), zero dBm, zero SX1276, zero LED count, zero heap.
- **`AO_Radio` (P8, 100 Hz):** Computes per-packet `rx_sens_dbm` from the exact active modem/rate (`rf_signal_scale.h`) inside `deliver_valid_rx_pltu()` and stamps it onto `rc::RadioRxEvt` alongside `rssi` and `snr` so all three come from the **same packet** (`C-D6`). Removes Station CCSDS `handle_rssi_bar()` logic. Keeps only a minimal Relay-role fallback calling pure `evaluateRelayLinkNotify()` (Relay does not start `AO_Telemetry` or `AO_RfManager`, `src/main.cpp:554-570`).
- **`AO_Telemetry` (P3, 100 Hz MAC poll):** Stores `last_rx_sens_dbm` alongside `last_rx_rssi`/`last_rx_snr` on valid Starcom PLTU RX, and exposes `fop_resync` (`FopPState::s2_resync`), `comm_change_active` (`local_comm_change || g_commChangeArmed || remote_apply_now`), and `last_rx_sens_dbm` in `StarcomLinkStatus`.
- **`AO_RfManager` (P7, 10 Hz):** Already owns `LinkState` (`rf_link_health.h`: `kAcq`/`kTentative`/`kTrack`/`kTrackDegraded`, `55/65` Schmitt trigger, Annex D loss events) and posts `vehicle_lost`/`vehicle_found` to `AO_Notify`. On Station role, `AO_RfManager` evaluates `starcom::adapters::evaluateLinkNotify(...)` using `StarcomLinkStatus` + `LinkState::kTrackDegraded` + per-packet `signal_pct`, caches the latest `LinkNotifyState` (with `prev_signal_grade` / `prev_level` hysteresis state), logs `[NOTIFY] link <old>-><new> grade=<g> pct=<p>` on kind transitions (`C-m1`), posts to `AO_Notify`, and exposes read-only `AO_RfManager_get_link_notify()` for `AO_RCOS` (`C-m3`).
- **`AO_Notify` (P5, 33 Hz):** Remains the single system-wide notification decision-engine AO (Fault > Station Link > Cal > Flight > Radio > Sensor). Deletes `station_rssi_step()` (`C-D7`) and dedups `AO_Notify_post_station_link(kind, grade, level)` directly on `(kind, grade, level)`.
- **`AO_LedEngine` (P2, 33 Hz):** Pure hardware display driver AO; renders canonical 1-LED status patterns and optional >1-LED auxiliary bar/sweep patterns from pre-computed `kind`, `grade`, and `level` (`1..N`).

### 4.2 Protocol Link States (`starcom::adapters::LinkNotifyKind` — Explicit Priority Order, `C-M1`/`C-D4`)

No invented `rx_age_ms >= hold_ms` dwell timer (`C-M1`). `evaluateLinkNotify()` derives all 7 states strictly from `211.0-B-6` MAC/COP-P state + caller's `had_active_session` latch (set when `mac_data_active` is entered; stays true across loss until a new session enters `mac_data_active` or caller resets — matching `rf_mac_link_step()` and `station_bar_mode.h:6-7`, because Station cannot distinguish vehicle power-off from in-flight battery loss, `C-D3`).

Define `mac_data_active = (mac_mode == MacMode::active) && (mac_state != MacState::s80) && !loss_active`.

**Strict top-to-bottom evaluation order (`C-D4`, `211.0-B-6 §6.2.2`, `§7.2.3.3`, Annex D item 8):**
1. **`comm_change_active && mac_data_active`** -> **`kCommChange`** *(wins over `kCoppResync` / `kActiveSynced` during a live PHY hop, while still yielding to `kLinkLost` if MAC drops to `S80` or an Annex D loss event fires)*.
2. **`!mac_data_active`** (MAC not in active data transfer, or `S80` reconnect, or Annex D / fault-inject loss):
   - If `had_active_session` -> **`kLinkLost`** *(wins over `kHailing` while MAC re-enters `S80` -> `connecting_t` after a drop, so operator sees loss until link actually re-establishes)*.
   - Else if `mac_mode == MacMode::connecting_t || mac_mode == MacMode::connecting_l || mac_state == MacState::s80` -> **`kHailing`**.
   - Else (`MacMode::inactive`, e.g. `S1`/`S2`) -> **`kInactive`**.
3. **`mac_data_active`** (`MacMode::active && MacState != s80`):
   - If `fop_state == FopPState::s2_resync` -> **`kCoppResync`** *(per `211.0-B-6 §7.2.3.3 SE2` in S2 and `copp.cpp:256-267`, checked before `plcw_heard` so resync stays visible until a valid `Resync_Response` returns FOP-P to `s1_active`; when `resync_local == false`, `SE4` clears `plcw_heard` in `s1_active` -> `kActiveUnsynced`)*.
   - Else if `!plcw_heard` -> **`kActiveUnsynced`**.
   - Else -> **`kActiveSynced`**.

*(Relay-only fallback in `src/starcom_adapt/rf_signal_scale.h`, `C-m2`: `evaluateRelayLinkNotify(rx_count, rx_age_ms, hold_ms)` maps `rx_count == 0 -> kInactive`, `rx_age_ms < hold_ms -> kActiveUnsynced` (Relay runs `repeatPltu` without COP-P), `rx_age_ms >= hold_ms -> kLinkLost`. Host-tested directly in `test_link_notify_bridge.cpp`.)*

### 4.3 Rocket-Chip RF Margin-to-`%` Scale (`src/starcom_adapt/rf_signal_scale.h`, `C-M2`/`C-D5`/`C-D6`)

Starcom never sees dBm or radio silicon. Rocket-Chip computes per-packet `rx_sens_dbm` when `deliver_valid_rx_pltu()` captures `(rssi, snr)` on that exact packet (`C-D6`):

- **LoRa negative-SNR packet strength (`SX1276` Rev. 4 §5.5.5, p. 87; `C-M2`):**
  `sx1276_lora.cpp:389` already divides `RegPktSnrValue` by `4` (`kSnrDivisor = 4`), so `snr_db` is already `PacketSnr * 0.25`. When `snr_db < 0`:
  ```
  effective_rssi_dbm = rssi_dbm + snr_db   // -157 + RegPktRssiValue + PacketSnr * 0.25
  ```
  When `snr_db >= 0`, `effective_rssi_dbm = rssi_dbm`. (FSK uses `effective_rssi_dbm = rssi_dbm`.)
- **Margin-to-`%` formula (`40 dB` full-scale margin span; `10%` = `4 dB`):**
  ```
  signal_pct = clamp(((effective_rssi_dbm - rx_sens_dbm) * 100) / 40, 0, 100)
  ```
- **Unified datasheet sensitivity basis (`C-D5`):** Both modems use the **same split-path `LnaBoost`-on Band 1 HF basis** (`SX1276-datasheet.pdf` Rev. 4; switch loss excluded equally on both; covered uniformly by the `+14 dB` Yellow margin floor):
  - **LoRa (`Table 10`, p. 20 `RFS_L*_HF`):**
    - `BW125`: `SF7 = -123`, `SF8 = -126`, `SF9 = -129`, `SF10 = -132`, `SF11 = -133`, `SF12 = -136` dBm.
    - `BW250`: `SF7 = -120`, `SF8 = -123`, `SF9 = -125`, `SF10 = -128`, `SF11 = -130`, `SF12 = -133` dBm.
    - `BW500`: `SF7 = -116`, `SF8 = -119`, `SF9 = -122`, `SF10 = -125`, `SF11 = -128`, `SF12 = -130` dBm.
  - **FSK (`Table 8`, p. 16 `RFS_F_HF` split-path `LnaBoost`-on rows matching `kFskCatalogTable[0..7]`):**
    - `2k / 4k` (`idx 0, 1`, near `4.8 kb/s` row): `-119 dBm`
    - `8k / 16k` (`idx 2, 3`, interpolated between `4.8k = -119` and `38.4k = -109`): `-114 dBm`
    - `32k hail` (`idx 4`, near `38.4 kb/s` row): `-109 dBm`
    - `64k` (`idx 5`, interpolated between `38.4k = -109` and `250k = -96`): `-105 dBm`
    - `128k` (`idx 6`, interpolated between `38.4k = -109` and `250k = -96`): `-100 dBm`
    - `256k` (`idx 7`, near `250 kb/s` row): `-96 dBm`
  - *(Note: Table 8 values are uncoded `0.1% BER` at datasheet FDA; Rocket-Chip's `K=7` / `LDPC` FEC provides additional real coding gain, making Table 8 safely conservative.)*

### 4.4 `SignalGrade` & Single-Metric Hysteresis (`C-D1`/`C-D2`/`C-D3`)

Remove unreachable `kStrong` (`C-D1`) and remove solid-red-on-working-link (`C-D3`). `SignalGrade` has **3 values**:
- `kNone = 0` (when `kind != kActiveSynced`)
- `kNominal = 1` (**Green**): `signal_pct` above margin floor **AND** `!link_degraded`
- `kMarginal = 2` (**Yellow**): `signal_pct` below margin floor **OR** `link_degraded`

**Clean non-overlapping hysteresis (`C-D2`):**
- **LQ degradation (`link_degraded`):** Owned solely by `rf_link_health.h` (`LinkState::kTrackDegraded`, `55%` enter / `65%` exit Schmitt trigger on `kRfLqWindowSize = 10`). Zero duplicate LQ thresholds in Starcom.
- **RF margin (`signal_pct`):** Single-metric Schmitt trigger inside `starcom::adapters::evaluateSignalMarginGrade(signal_pct, prev_margin_grade, thresholds)` (accepts optional `LinkNotifyThresholds` so mission profiles or flight phases — e.g. stricter pad vs. relaxed in-flight limits — can override the defaults later without changing Starcom):
  - Enter `kMarginal` (Yellow): `signal_pct < 35%` (`< +14 dB` margin above split-path sensitivity — covers ~3 dB RF switch loss + ~5 dB uncalibrated SX1276 RSSI + `6 dB` NASA clear-sky margin).
  - Exit back to `kNominal` (Green): `signal_pct >= 45%` (`>= +18 dB` margin, `10%` / `4 dB` deadband).
- **Bar level (`quantizeSignalLevel(signal_pct, num_steps, prev_level)`):** Quantizes `signal_pct` (`0..100`) to `1..num_steps` with `±5%` (`±2 dB`) boundary hysteresis on `prev_level`.
- **Combined output:** `grade = (margin_grade == kMarginal || link_degraded) ? kMarginal : kNominal`. Non-RF bearers pass `signal_pct = 100` and their own `link_degraded` bit.

---

## 5. LED Mapping: 1-LED Status-First Core vs. >1-LED Auxiliary Rendering (`C-D3`/`C-m4`)

- **Zero Red on working links:** Red means **only** `kLinkLost` or hardware faults.
- **1-LED collision check against `include/rocketchip/led_patterns.h` (`C-D3`):**
  - Station role runs `FaultIntent` > `StationLink` > `Cal` > `Phase` > `Radio` > `Sensor`. On Station, `AO_FlightDirector` and `cal_ui_wizard` do not run, so `kFd*` and `kCal*` never fire; `StationLink` sits strictly above `RadioIntent` (`kRxLost`) and `SensorIntent` (`kSensorNoGps`), so Station link patterns never collide with idle blue blink.
  - `kLinkLost` on 1-LED uses **`2 Hz` red flash** (250 ms on / 250 ms off), leaving `5 Hz` red fast-blink strictly reserved for hardware faults (`kFaultImuFail`) and MIL-STD-1472 emergencies.
  - `kInactive` avoids flat dimness (unreadable in sunlight); both 1-LED and >1-LED pixel 0 use a **1 Hz low-duty blue blink** (`250 ms` on / `750 ms` off, 25% duty) for outdoor visibility and low standby battery draw.
  - `kHailing` and `kCommChange` on 1-LED use **smooth pulsing (`WS2812_MODE_BREATHE`, `1 Hz` / `1000 ms` cycle)** as the "working / searching" stand-in for the >1-LED Cylon sweep (`WS2812_MODE_BREATHE` is already implemented for both WS2812 and discrete RGB PWM; any future non-PWM binary GPIO backend falls back to `1 Hz` blink).

| `LinkNotifyKind` | Canonical 1-LED Core (Status-First) | Auxiliary >1-LED Rendering (Fruit Jam 5-LED) | Operator Meaning |
|---|---|---|---|
| `kInactive` | **Blue** 1 Hz low-duty blink (`250 ms` on / `750 ms` off) | Pixel 0 **blue** 1 Hz low-duty blink (`250 ms` on / `750 ms` off) | Advisory: session idle / standby (sunlight-readable, low power) |
| `kHailing` | **Blue** pulse/breathe (`1 Hz`) | **Blue** smooth sweep (`0.5 Hz`, `2000 ms` cycle; `kitt_tail` option in driver) | Advisory: working / hailing (never heard) |
| `kCommChange` | **Aviation Amber** (`{0x40, 0x18, 0x00}`) pulse/breathe (`1 Hz`) | **Aviation Amber** smooth sweep (`0.5 Hz`) | Transition: working / `COMM_CHANGE` hop in progress |
| `kActiveUnsynced` | **Green** flash (`2 Hz`) | **Green** all-5 flash (`2 Hz`) | RF active; COP-P command sync pending |
| `kCoppResync` | **Aviation Amber** flash (`2 Hz`) | **Aviation Amber** all-5 flash (`2 Hz`) | Caution: COP-P sync lost (`s2_resync`) |
| `kActiveSynced` | **Solid** discrete `SignalGrade` (**Green** nominal, **Aviation Amber** marginal) | **Solid 1–N bar** (height = `signal_pct`, uniform **Green** / **Aviation Amber**) | COP-P synced; bar shows signal margin, amber warns on low margin or `LQ` drop |
| `kLinkLost` | **Red** flash (`2 Hz`) | **Red** smooth sweep (`2.0 Hz`, `500 ms` cycle) | Warning: had live session, now lost and actively re-hailing |

---

## 6. File Footprint & Safety Classification (`C-M3`/`C-D7`)

**Added files:**
- `standards/HUMAN_FACTORS_REFERENCE.md` (docs only; not in `[elf]`)
- `starcom/include/starcom/adapters/link_notify.h` — **`[not-safety-critical]`** in `scripts/ci/firmware_paths.txt` (already under `[elf]` & `[radio]` via `starcom/include/`). Rationale per `standards/SAFETY_CRITICAL_FILES.md:82` ("Hail, PLCW, link quality and telemetry framing stay out") and retired `station_bar_mode.h` (`firmware_paths.txt:661`): maps RF link state/margin for display only; does not compute, command, or display vehicle ARM state (`H3`) or gate pyros (`H1`/`H2`). Add matching row to `standards/SAFETY_CRITICAL_FILES.md` `[not-safety-critical]` table (requires owner OK if `SAFETY_CRITICAL_FILES.md` is edited, or check protected status — note `SAFETY_CRITICAL_FILES.md` is not in `PROTECTED_FILES.md`).
- `src/starcom_adapt/rf_signal_scale.h` — **`[not-safety-critical]`** in `scripts/ci/firmware_paths.txt` (already under `[elf]`, `[radio]`, `[isolate:radio-adapter]` via `src/starcom_adapt/`). Same rationale as `link_notify.h` (pure display scaling + Relay display helper).
- `starcom/tests/unit/test_link_notify.cpp` (host test only)
- `test/test_link_notify_bridge.cpp` (host test only; replaces `test/test_station_bar_mode.cpp`)

**Modified files (and their existing `scripts/ci/firmware_paths.txt` classes):**
- `starcom/tests/CMakeLists.txt` (host test only)
- `include/rocketchip/ao_signals.h` (`[isolate:safety-critical]` Tier 2 — adds `int16_t rx_sens_dbm` to `RadioRxEvt`)
- `src/active_objects/ao_telemetry.{h,cpp}` (`[isolate:safety-critical]` Tier 2 + `[radio]`)
- `src/active_objects/ao_radio.{h,cpp}` (`[isolate:safety-critical]` Tier 6 + `[radio]` + `[isolate:radio-adapter]`)
- `src/active_objects/ao_rf_manager.{h,cpp}` (`[isolate:safety-critical]` Tier 6 + `[radio]`)
- `src/active_objects/ao_notify.{h,cpp}` (`[isolate:safety-critical]` Tier 2 — removes `station_rssi_step()` `C-D7`)
- `include/rocketchip/notify_intents.h`, `include/rocketchip/led_patterns.h`, `src/notify/notify_resolver.h`, `src/notify/notify_backend_led.cpp` (`[isolate:safety-critical]` Tier 2)
- `src/active_objects/ao_led_engine.{h,cpp}` (`[isolate:safety-critical]` Tier 3)
- `src/drivers/status_led.{h,cpp}`, `src/drivers/ws2812_status.{h,cpp}` (`[isolate:safety-critical]` Tier 2)
- `src/cli/rc_os_dashboard.cpp` (`[isolate:safety-critical]` Tier 2 + `[station-only]`)
- `test/test_notify.cpp`, `test/CMakeLists.txt`, `scripts/ci/firmware_paths.txt`, `standards/SAFETY_CRITICAL_FILES.md`
- `docs/USER_GUIDE.md` (Station LED table, updated after bench proof per `SESSION_CHECKLIST.md` item 5)
- `docs/AO_ARCHITECTURE.md` (line 26: `AO_RfManager` Notify post list; `docs/SAD.md` and `docs/SCAFFOLDING.md` verified zero affected symbols; updated after bench proof per `SESSION_CHECKLIST.md` item 5)
- `AGENT_WHITEBOARD.md`, `starcom/AGENT_WHITEBOARD.md` (erase resolved rows after proof)

**Coding & CCSDS Standards Pre-Check (`standards/CODING_STANDARDS.md`, `starcom/CONTRIBUTING.md`):**
- Pass inputs via `struct LinkNotifyInput` (`<= 4` params, JPL-25) and keep every function `<= 60` NLOC (`lizard`).
- No in-band `0 = disabled` sentinels on config/physical APIs (House Rule 2026-12-08): `SignalGrade::kNone` is an explicit enum; `0..N` bar count is a valid display state; Relay `hold_ms` rejects/clamps `0`.
- Enforce JSF-27/35 (`#ifndef` guards), JSF-151 (named `constexpr` constants), JSF-190 (no `continue`), JSF-209 (fixed-width `<cstdint>`), zero heap (`--wrap=malloc`), `camelBack` + 1-line CCSDS citations in `starcom/`.
- Zero PICS claim changes (`starcom/docs/CONFORMANCE.md` stays `PhyTier::best_effort` on SX1276; `link_notify.h` is a non-core adapter, not a new Blue Book codec).

**Retired files:**
- `src/active_objects/station_bar_mode.h` (symbol-removal walk across `ao_radio.cpp`, `notify_backend_led.cpp`, `rc_os_dashboard.cpp`, `test_notify.cpp`, `test_station_bar_mode.cpp`, `firmware_paths.txt`, `SAFETY_CRITICAL_FILES.md`).
- `test/test_station_bar_mode.cpp`.

**Push isolation (`SESSION_CHECKLIST.md` 6b):** Touches `[isolate:safety-critical]`, `[radio]`, and `[isolate:radio-adapter]`. Ships as one self-contained firmware commit and push (benches both boards + `radio-link 14/14`).

---

## 7. Verification Plan (`C-m1`/`C-m2`/`C-m7`; `HW_GATE_DISCIPLINE.md` Rules 1, 2, 4)

1. **`[HARD]` Starcom standalone build + tests (no Pico SDK):**
   - Build in `starcom/build-ninja-mingw-windows` (`cmake -S starcom -B starcom/build-ninja-mingw-windows -G Ninja -DCMAKE_CXX_COMPILER=g++` -> `cmake --build` -> `ctest --output-on-failure`, `C-m7`).
   - New `test_link_notify` under `--wrap=malloc`: all 7 `LinkNotifyKind` states, overlap precedence tests (`kLinkLost` over `kHailing` after drop; `kLinkLost` over `kCommChange` on `S80`/loss; `kCommChange` over `kCoppResync`/`kActiveSynced`, `C-D4`), `s2_resync` with `plcw_heard == true` (`211.0-B-6 §7.2.3.3 SE2`), `SignalGrade` (`kNone`/`kNominal`/`kMarginal`), `35%/45%` margin Schmitt hysteresis, `link_degraded` OR-guard, `quantizeSignalLevel` `±5%` hysteresis, and non-RF defaults.
   - `python starcom/tests/check_core_includes.py` (zero Pico/hardware includes in `starcom/include/` and `starcom/src/`).
2. **`[HARD]` Rocket-Chip host tests:**
   - Full `ctest --test-dir build_host --output-on-failure`.
   - New `test_link_notify_bridge`: SX1276 Rev. 4 split-path LoRa Table 10 + FSK Table 8 sensitivity tables, §5.5.5 negative-SNR LoRa packet strength (`SF7` and `SF12` below noise floor -> `0%` at sensitivity cliff, `C-M2`), `signal_pct` clamping, and pure `evaluateRelayLinkNotify()` (`C-m2`).
   - Updated `test_notify`: all 7 station patterns, 1-LED vs >1-LED mapping, Fault > Station Link precedence.
3. **`[HARD]` Pre-commit gates (no `--no-verify`):**
   - `clang-tidy`, `lizard` (`fail=0 review=0`), all 4 RP2350 cross-compiles (`vehicle-flight`, `station-flight`, `vehicle-flight-field`, `station-flight-field`), `check_elf_paths.py`, `check_field_elf_symbols.py`, `check_elf_budget.py`.
4. **`[HARD]` Two-board hardware bench (`pre_push_gate.py --bench` + `HW_GATE_DISCIPLINE.md` Rules 1–2, `C-m1`):**
   - Vehicle `4/4 PASS`, Station `4/4 PASS`, Radio-Link `14/14 PASS` across LoRa and FSK.
   - **Positive-control signal (Rule 1):** Observe `[NOTIFY] link` transition log lines on Station CDC across boot (`hailing -> active_unsynced -> active_synced`), `COMM_CHANGE` hop (`-> comm_change -> active_synced`), and `fault_force_radio_dropout()` (`-> link_lost -> active_synced`).
   - *(Note: `kInactive` and `kCoppResync` are deterministically verified in `test_link_notify` and `test_notify`; they are not injected on the bench.)*
5. **`[SOFT]` Live LED visual inspection (human-observed, no automated sensor):**
   - Confirm Fruit Jam 5-LED bar colors and motions match the `[NOTIFY] link` transitions above.
