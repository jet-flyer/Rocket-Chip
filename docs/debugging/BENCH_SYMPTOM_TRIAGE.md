# Bench Symptom Triage Guide

**Purpose:** Distinguish similar hardware, I2C, USB CDC, and RTOS hang symptoms on the bench before unplugging cables or logging findings under the wrong Problem Report (`docs/PROBLEM_REPORTS.md`).

---

## 1. Quick Triage Decision Table

Run the discriminating check **before** unplugging USB or power-cycling the board (`docs/FLASHING.md` Hard Rule 3: USB unplug is recovery, never a diagnostic step or counted boot).

| Observed Symptom | Discriminating Check (Before Unplugging) | Likely Cause & History | Where to Log |
|---|---|---|---|
| **Station COM port hangs on open and TX stops after ~10 min live run** (board booted green earlier) | Attach SWD to Station Fruit Jam and halt Core 0 (do **not** run OpenOCD `reset halt`); read Core 0 `PC`, `IPSR`, and crash record | **`R-34`:** Fruit Jam ~10 min live freeze (seen twice; cause unknown; no HW watchdog enabled in `src/`) | `docs/PROBLEM_REPORTS.md` `R-34` |
| **COM port hangs on open or CDC never enumerates immediately after flash / probe action** | Halt Core 0 via SWD to check `PC` (`0xeffffffe` / HardFault?); confirm whether board `VBUS` (not only probe USB) dropped | **USB CDC / flash-path wedge** (`docs/FLASHING.md` Hard Rules 1–2: mid-byte `reset init` / `reset halt`, wrong flash path, or probe kept `3V3` up) | `docs/REPLUG_LOG.md` |
| **Vehicle Feather CDC is live, banner prints `Hardware: 11/11 OK` (expected `13/13`), IMU `0x69` + baro `0x77` show `[N/A]`, `primary=0xc0`, `nav_submit=0`** | Check if it followed a warm `picotool` flash/reboot with STEMMA `3V3` powered; check `d` (`primary=0xc0`), `s` (`I=0 B=0`), and `[I2C] POR=1 nonPOR=0` | **`R-36` / `R-64`:** Vehicle I2C slave latch keeps `0x69`/`0x77` NACKing on boot (`ADDR_NACK` clears `*_InitAttempted`), and banner omits unexpected `[N/A]` sensors. Caught at push since `R-65` (`fcf9cf88`) | `docs/PROBLEM_REPORTS.md` `R-36` / `R-64` (plus `docs/REPLUG_LOG.md` if USB-replugged) |
| **Station Fruit Jam CDC is live, banner prints `Hardware: 10/10 OK` (expected `11/11`), `Stn GPS: no I2C` (`[N/A]`) — OR mid-session GPS dropout (`E` climbing, `$PMTK011`/`$PMTK010` reboot banner, frozen `UTC` / Pad `Stn GPS`)** | Open `g -> s` and `q -> b` on Station CLI (`G`, `E`, `rst:N`, `i2c_abrt=0x<src>@0x<addr>`). Since `e393be2f`, probe `ADDR_NOACK`s are filtered out (`0x00000000@0x00` baseline): `i2c_abrt != 0` on `@0x10` indicates a real GPS bus abort, while `rst:N > 0` indicates a PA1010D `$PMTK010` `3.3 V` LDO brownout self-reset | **`R-75`:** Station PA1010D (`0x10` on `I2C0`) in `probation` (`e393be2f` DW_apb_i2c ISR async + PA1010D state-machine rewrite; caught at push by `board_profiles.json` `gps=expected`) | `docs/PROBLEM_REPORTS.md` `R-75` (revert `probation` -> `open` on any recurrence; plus `docs/REPLUG_LOG.md` if USB-replugged) |
| **Vehicle Feather detects IMU/baro (`Hardware: 13/13 OK`), but sensors/ESKF stay `NO-GO` for minutes after a `picotool` warm reset and clear on a 2nd warm reset** | Check `s` counters and `d` health bytes (`Fault`/`Degraded` vs `Absent`) | **Vehicle warm-reset NO-GO** (`AGENT_WHITEBOARD.md`, 2026-12-05; distinct from `R-36`/`R-64` `Absent`) | `AGENT_WHITEBOARD.md` ("Bench issues") or a new PR if persistent |
| **Station hangs in `fault_degrade_in_place()` with `kCrashReasonQpAssert=4`, `qf_actq` id `130`, AO prio `3` (`AO_Telemetry`)** | Read crash record and `reserved[0]` over SWD (`0x80082` = `qf_actq` post-no-margin on prio `3`) | **Closed hang (`9d2da5c9`):** idle GPS retry blocked 100 Hz `AO_Telemetry` queue (`docs/debugging/2026-12-04/HANDOFF.md`) | File a **new** regression PR if ever seen again — do not log under `R-34` or `R-75` |

---

## 2. Pre-Unplug Evidence Checklist

Before unplugging any board that looks wedged or short on sensors:

1. **Check whether USB CDC responds.** If CDC answers, capture the boot banner (`Hardware: X/Y OK`), `d` (health bytes), `[I2C] POR/nonPOR` line, and `g -> s` (on Station) before resetting.
2. **Check the flash/reset history.** Distinguish a warm reset (`picotool reboot -f` or `picotool load -f` with STEMMA `3V3` staying up) from a real `VBUS` cold plug/unplug.
3. **If CDC hangs on open (`R-34` candidate):** Use SWD halt on Core 0 (never `reset halt`) to capture `PC`, `IPSR`, and the crash record before cycling `VBUS`.
4. **Verify both `VBUS` and probe cables when recovering.** On boards with a CMSIS-DAP probe wired, unplugging only `VBUS` while probe power or shared ground/3V3 holds rails up does not guarantee a slave POR (`docs/REPLUG_LOG.md`, 2026-09-10).
5. **Log under the matching record.** Update `docs/REPLUG_LOG.md` when a USB replug was required, and append new evidence only to the PR row whose discriminating signature matches.

---

## 3. Verifying Intermittent Bench Fixes (A/B Check & Probation)

When remediating an intermittent hardware or timing defect on the bench:

1. **Test reproducibility on the pre-fix image first (A/B baseline).** Prefer deterministic register-level host unit tests plus short active contention/warm-reset stress over long passive bench soaks. Run the active trigger check against the pre-fix build before claiming the post-fix bench run proved the fix.
2. **If the pre-fix run fails on command and the post-fix run passes:** Local hardware reproduction succeeded; advance the PR to `verified` (`standards/HW_GATE_DISCIPLINE.md` Rule 6 Level 1).
3. **If the pre-fix run does NOT fail on command:** A green post-fix bench run is negative evidence, not hardware proof. Place the PR in **`probation`** in `docs/PROBLEM_REPORTS.md` with armed gate/diagnostic tripwires and a zero-failure Rule-of-Three operational exposure bar (`30` relevant cycles floor or `3 * T_0` / `90 min` cumulative normal-dev runtime — never a calendar date). Full formulas and standards references (`NASA-STD-8729.1`, `IEC 61123`, `MIL-HDBK-781A`, `NIST/SEMATECH §8.2.1.5`, Hanley & Lippman-Hand 1983) live in [PROBLEM_REPORTS.md](../PROBLEM_REPORTS.md) (`## Intermittent-fault probation`).

---

## 4. Related Records

- [Problem Reports](../PROBLEM_REPORTS.md) (`R-34`, `R-36`, `R-64`, `R-75`)
- [Replug Log](../REPLUG_LOG.md)
- [Flashing Procedures](../FLASHING.md)
- [2026-12-04 Station Telemetry Overflow Debug Record](2026-12-04/HANDOFF.md)
