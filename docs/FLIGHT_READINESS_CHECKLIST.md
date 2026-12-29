# RocketChip Flight Readiness Checklist ("Before First Flight")

**Purpose:** Single living tracker for every one-time engineering gate required before the first low-power passive motor flight.

**Companion document:** Use [`docs/PRE_FLIGHT_CHECKLIST.md`](PRE_FLIGHT_CHECKLIST.md) for the repeatable launch-day pad and Go/No-Go walkthrough.

**Scope:** Low-power passive-recovery flights (`profiles/passive.cfg`, F/G motor, stock parachute, no live pyro). High-power live pyro, dual-deploy, and Part 97 amateur fast FSK sit in Section 5 (out of scope for first flight).

---

## 1. Firmware, Safety, and Problem-Report Gates

- [x] **`R-39` PIO backup timer source defects (`3a`–`3c`) ([`docs/PROBLEM_REPORTS.md`](PROBLEM_REPORTS.md)):** Fixed in `pio/backup_timer.pio` (`10` insns, `200 ms` pulse, per-SM RX FIFO latch), `src/safety/pio_backup_timer.{h,cpp}`, and `src/active_objects/ao_flight_director.cpp` (arm on `kBoost` launch only; disarm on `kIdle`/`kLanded`), verified by `test/test_pio_backup_timer.cpp` (`4/4`) and opt-in RP2350 build (`3d` real HPR hardware pins remain out of scope for passive first flight).
- [ ] **First-flight production strip (`AGENT_WHITEBOARD.md`):** Build a dedicated production ELF that omits test and inject TUs (`fault_force_*`, debug mutators, station inject, arm gate). Verify zero forbidden symbols with `python scripts/audit/check_field_elf_symbols.py --strict-prod`.
- [ ] **Field-image hardware bench (`-DROCKETCHIP_DEV_MODE=OFF`):** Flash `build_flight_field/` and `build_station_flight_field/` to the boards. Confirm clean boot, `USB_ARM_INH ON (USB ARM refused)`, live radio link, and compiled-out dev paths (`v`, cal `r`, `[debug]` `q`).
- [ ] **Field-ELF soak script update (`standards/HW_GATE_DISCIPLINE.md` Rule 8):** Update `scripts/soak_test.py` so it reads field-available health and telemetry counters instead of `[debug] q -> d`. Run a qualifying soak (`>= 1 h` or `>= 3 * T_pad_hold`) on the exact field ELF that will fly and log its `sha256`.
- [ ] **ESKF and IMU modernization (`R-33`, `R-59`):** Add multi-column vector-`H` Bierman support and full `3×3` attitude Jacobian `H_att` in `src/fusion/eskf_meas.cpp` (`R-59`). Complete `R-33` Phase B (confirm ESKF rate target against `225 Hz` IMU FIFO and remove the `72 ms` `service_wmm_persist()` NOR-erase stall in `qv_idle_bridge`).
- [ ] **I2C warm-reset and station GPS stability (`R-64`, `R-75`):** Clear `R-64`'s `30`-boot zero-failure probation bar on vehicle. Root-cause `R-75` station PA1010D GPS `[N/A]` drops and remove all `R-75 TEMP` exception code.
- [ ] **DPS310 temperature-bias errata ([`docs/hardware/PERIPHERAL_ERRATA.md`](hardware/PERIPHERAL_ERRATA.md) §3):** Confirm accurate ambient temperature readings on the flight barometer or add Infineon's `0x0E`/`0x0F`/`0x62` unlock/fix sequence in `src/drivers/baro_dps310.cpp`.

---

## 2. Controlled Bench, Calibration, and Release Gates

- [ ] **Golden known-good image pair (`AGENT_WHITEBOARD.md`):** Save one verified vehicle and station ELF/UF2 pair on the bench PC as the recovery baseline (`standards/HW_GATE_DISCIPLINE.md`).
- [ ] **Static accuracy fixtures (`IVP-136`, `IVP-137`, `AGENT_WHITEBOARD.md` Real-World Accuracy Tests):**
  - [ ] `IVP-136` Static gravity-vector tilt test (`0, ±30°, ±45°, ±60°`, cold + warm): `|error| < 1.5°`, return-to-level `< 1°`, ESKF↔Mahony `< 3°`.
  - [ ] `IVP-137` Static heading accuracy (`0°, 90°, 180°, 270°` after fresh local mag cal + WMM2025): `|error| < 5°`.
  - [ ] Speaker shake sweep (`AGENT_WHITEBOARD.md`): IMU frequency/response check.
- [ ] **Controlled RF bench checks ([`docs/hardware/BENCH_SETUP.md`](hardware/BENCH_SETUP.md)):** Run calibrated weak-link checks (`link_notify.h` `35%`/`45%` thresholds, FEC gain, `CARRIER_LOSS_TIMER` / COP-P `SE4` drop and recovery, SX1276 `§2.3` LoRa check) once `50 Ω` in-line SMA attenuators are on hand.
- [ ] **Tagged flight release gate (`flight-YYYY-MM-DD`):** Freeze a reproducible `DEV_MODE=OFF` / `usb_arm_inhibit=ON` tag. Complete a cold-boot bench (LiPo off), 1-hour soak, brownout ramp, dress rehearsal, and printed flight card.

---

## 3. Stage 17 Tapered Field Buildup ([`docs/IVP.md`](IVP.md) `IVP-135b`–`IVP-147`)

Evaluate every step from Format 3 flash logs (`scripts/cfdp_offload.py`), not live telemetry alone.

- [ ] **`IVP-135b` Format 3 Tier 2 log self-test:** Run 5 controlled bench stimuli with `profiles/validation.cfg` (`APID 0x016`) and verify decoded fields match expectations.
- [ ] **`IVP-138` Parking-lot static + walk:** Outdoor GPS lock `< 60 s`, 100 m rectangle closure `< 2 m`, heading reversal within `5°` of `180°`.
- [ ] **`IVP-139` Car-top ESKF shakedown:** Highway (~15 min) + rough road (~15 min) + hard turns (~5 min); verify position, velocity, bias drift, and ESKF↔Mahony recovery.
- [ ] **`IVP-140` Drop / pendulum / arm-swing:** High-g and free-fall check; ESKF stays healthy and recovers `< 2°` within `5 s`.
- [ ] **`IVP-141` Thermal + vibration soak:** 15 min baseline + 60 min hot (`45–60 °C`) + 15 min cool with vibration motor; zero health-latch trips or silent zero-output.
- [ ] **`IVP-142` RF pattern + outdoor `T1`/`T9` RHCP walk (`211.1-B-4 4` / `X78`):** Fit `915 MHz` RHCP antennas; measure 100–500 m pattern and unlicensed range/roll margin (`§15.249` `2–4 ksym/s` FSK + `§15.247(a)(2)` LoRa BW500 `+17 dBm`) against `standards/RF_COMPLIANCE.md`.
- [ ] **`H6` airframe RF check (`AGENT_WHITEBOARD.md`):** Measure fixed-distance desk RSSI (`+2 dBm`) with the antenna outside vs inside the airframe (add NanoVNA VSWR sweep when a VNA is on hand).
- [ ] **`IVP-144` Airframe integration:** Weigh complete avionics, update OpenRocket CG/mass, confirm stability `>= 1.0` caliber, print mounting bracket, dry-fit, select motor and 1010 rail.
- [ ] **`IVP-145` Launch-site static ground test:** Full `p` Go/No-Go at pad, terrain link check (10–500 m), static ARM/DISARM, `30 min` pad-hold battery check, and post-test CFDP log offload.
- [ ] **`IVP-146` Low-altitude first motor flight:** Passive Estes / F-G motor flight with stock chute; full phase sequence logged, telemetry loss `< 2–5%`, clean CFDP offload + replay ingest.
- [ ] **`IVP-147` Stage 17 exit gate ("Flight Test Ready"):** Publish combined pass/marginal/fail report and update `CHANGELOG.md`, `docs/PROJECT_STATUS.md`, and `AGENT_WHITEBOARD.md`.

---

## 4. Post-First-Flight Tuning (Stage 18, [`docs/IVP.md`](IVP.md))

- [ ] Tune all `VALIDATE`-marked constants from Stage 17 flight logs:
  - `src/fusion/confidence_gate.h` (`kAhrsDivMaxDeg`, `kInnovRatioMax`, `kPAttMaxRad2`, `kPVelMaxM2s2`, debounce times)
  - `src/fusion/innovation_monitor.h` (`kWindowSize`, `kMaxQInflation`)
  - `src/fusion/phase_qr.h` (phase-scheduled `q_scale`, `r`, `ramp_steps`)
  - Guard sustain and phase-detection thresholds

---

## 5. Out of Scope for First Flight (Future HPR / Amateur RF)

- Real HPR pyro hardware + `R-39` `(3d)` hardware pin bring-up and live-charge bench tests.
- Six launch-procedure safety items (`AGENT_WHITEBOARD.md`: angle-rate abort, no-pyro-after-impact, hung-fire timeout, igniter continuity, air-drop profile, multi-stage).
- Part 97 amateur license + `+17 dBm` fast FSK (`16..256 ksym/s`) + 10-minute / session-end callsign ID + `660 s` soak (`K4`).
- Optional Teensy 4 wire `DCLK` capture (`211.1-B-4 6.3–6.4` / `X82–X83`, PICS paperwork only).
