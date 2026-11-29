# Debugging record: station AO_Telemetry queue overflow hang, 2026-12-04

Status: OPEN, set aside. The root cause is not confirmed. No fix has started. Nathan (2026-12-04, about 9:05 PM): treat it as an intermittent issue, possibly related to warm reboots on the I2C bus, and continue with the push list.

This folder is a record. The files in `bench-runs/` and `push7-gate/` are copied unchanged from the run folders on Nathan's PC (`%TEMP%\rc-v7` and `%TEMP%\rc-v7-gate`). Agent names stay in them (Nathan, 2026-12-04 7:26 PM). Build logs, host-test logs, picotool load output and push-procedure logs for pushes 4 to 7 are not included.

## Files

- `HANDOFF.md`: Hamilton's working problem report (draft, last updated during the afternoon runs). It has the symptom, the crash record decode, the cycle 7 decode and the GPS idle-retry hypothesis.
- `bench-runs/`: per-cycle run logs, probe reads (`*_peek_*`, `*_hang.txt`, `*_postreset*`), cycle scripts (`*_cycle.ps1`), OpenOCD configs and the summary logs listed below.
- `push9-gate/`: the push 9 gate log (`gate_run.log`), the 9.3 station peek, the 9.4 probe reads of the hang (`94_sta_ocd_read*.txt.err`), the probe reset output and the station peek after the reset, copied unchanged from `%TEMP%\rc-p9-gate`.
- `push7-gate/`: the push 7 gate runs (`push1.log` to `push4.log`, `gate2_run.log`, flash and record output, station peek).

## Run order (times CST)

| Time | Run | Image | Result | Summary log |
|---|---|---|---|---|
| 11:46-12:06 | pre3 A and B cycles | `9de6ddb0` (main at that time) | A1, B1, B2, B3 fail | `pre3_AB_summary.log` |
| 12:22-12:39 | rb0b4 C1-C5 | `0b4fcfc0` (Nov 25) | C4 hang, crash record all zeros | `rb0b4_summary.log` |
| 14:13-14:38 | diagq C1-C7 | diag build, `9de6ddb0` plus queue snapshot | C7 hang: QP/C `qf_actq` assert 130 at 2.857 s, no dispatch since boot, queue held 8 `SIG_TELEM_TICK` | `diagq_summary.log`, `diagq_summary2.log` |
| 15:03-15:56 | gpsoff G1-G15 | same diag build, GPS unplugged | 15 clean (G1 needed one load retry) | `gpsoff_summary.log` |
| 16:02-17:26 | gpson G1-G25 | diag build plus GPS markers (uf2 sha256 `565CEF51...F802F1`), GPS fitted | 25 clean, 0 GPS init retries | `gpson_summary.log` |
| 19:27 | push 7 gate, first try | `c6525f8a` | vehicle bench FAIL: banner `flight-9de6ddb0` did not match ELF `flight-c6525f8a` (board not yet flashed); nothing pushed | `push7-gate/push1.log` |
| 19:30 | flash and record both boards | `c6525f8a` | station booted `stn gps: no i2c 0 sat` with the GPS fitted; no hang, still streaming at 53 s | `push7-gate/flash_*.out`, `rec_*.out` |
| 20:03 | station dropped off USB | | Nathan unplugged it to charge his phone; not a fault. He saw nothing wrong before the unplug | |
| 20:51 | Fruit Jam fully unplugged and replugged by Nathan | | full power cycle of the station and its GPS, not an MCU-only reset | |
| 20:55 | push 7 gate, second try | c6525f8a | stopped by Buzz's own tooling before the bench; nothing benched or pushed | push7-gate/push2.log |
| 20:57 | push 7 gate | `c6525f8a` | PASS first run: vehicle 2/2, station 4/4, no asserts, no retries. Pushed as a new branch `grok/item3-restack-v7` | `push7-gate/push3.log`, `gate2_run.log` |
| 21:00 | push 7 to main | `c6525f8a` | fast-forward `436634e8..c6525f8a` | `push7-gate/push4.log` |

The station GPS showed `3D 4 sat` at 209 s after the 20:51 replug. That reading does not show whether the GPS was found at boot, because the idle retry can clear a boot miss.

## What the runs show

- The hang and the boot GPS miss are intermittent. Both occur on `9de6ddb0`-based firmware.
- The 40 clean boots (gpsoff and gpson) ran the diag build, not the pushed image. The GPS marker code is only inside `try_gps_init()` and did not run on any gpson boot, so it did not change boot timing (Goddard, 2026-12-04). These boots show the faults are intermittent. They do not show how `c6525f8a` behaves.
- Push 7 adds no firmware: `git diff 436634e8 c6525f8a -- src include lib CMakeLists.txt` is empty.
- Warm reboots (Buzz, 2026-12-04): every boot that missed the GPS or hung today came right after a `picotool load -f` flash. That resets the RP2350 while the GPS stays powered, so each was a warm reboot on the I2C bus the GPS is on. This covers the morning `9de6ddb0` failures, the rb0b4 C4 hang, the diagq C7 hang and the 19:30 `no i2c` on `c6525f8a`. The only full power cycle of the station and GPS today (the 20:51 replug) came up with the GPS found and passed the gate. One cold boot is not proof; the 40 clean diag boots were also warm reboots.
- Every boot today was flashed with `picotool load -f` over USB from BOOTSEL. The probe only read memory. The flash path is not a suspect.

## Repeat during the push 9 gate (about 23:28)

- Image: `flight-ce8cb179` (push 9.3, item 3 PA5) on the station. The 9.3 bench passed on this image at about 23:24 (station 4/4, radio 12/12, no retries).
- GPS state: the station was flashed warm (`picotool load -f`, GPS stays powered) at about 23:21. It showed `no I2C` at 27 s and 37 s up (`push9-gate/93_sta_peek_c.txt`). This is the first hang seen with the GPS known to be in the `no I2C` state. Only in that state does `try_gps_init()` retry every 2 s from the idle loop (`station_idle_tick.cpp`, Goddard). This agrees with the GPS idle-retry hypothesis in `HANDOFF.md` but does not prove it.
- Symptom: at about 23:28, after about 3 minutes idle, the station did not answer on COM7 and picotool did not see it.
- Probe read before any reset (non-halting OpenOCD read, `push9-gate/94_sta_ocd_read.txt.err` and `94_sta_ocd_read2.txt.err`): `g_inFaultHandler` = 1 and both cores asleep in the fault handler. Crash record `0xc0defa02 0x4 0 0 0 0 0x80082 0x2`: reason 4 (QP assert), module 2 (`qf_actq`), assert id 130 (post to a full queue with no margin), full-queue priority 3 (AO_Telemetry). The record is the same word for word as the diagq C7 hang on the `9de6ddb0`-based diag build. The AO_Telemetry queue ring held 8 entries, all the same event pointer `0x20020500`.
- Recovery: one probe MCU reset (warm) at about 23:31. The station came back talking at 11 s up, GPS `no I2C`. It was then flashed warm with `flight-86ab084c` for push 9.4, which passed.
- Result: a repeat of this open fault, not a new fault from item 3. No fix work started.
## Open questions

1. Root cause of the queue overflow. The GPS idle-retry hypothesis in `HANDOFF.md` is not proven.
2. Image difference: whether the pushed image (`c6525f8a`) shows the GPS miss or the hang at the same rate as the `9de6ddb0` diag build. The planned 25-boot run on `c6525f8a` did not run. Nathan chose to re-run the gate instead.
3. Warm reboot link: whether a reset with the GPS still powered leaves the I2C bus or the GPS in a state that causes the boot miss (for example a held SDA line). Not tested.
4. If the fault comes back, take a probe read before any reset.

## Push gate gaps found today

1. After the banner mismatch at 19:27, the gate retry stopped with "no USB serial known for the vehicle board", although the same run had found COM5 by the serial in `boards.local.json`.
2. At 21:00 the gate counted 0 commits and 0 firmware for the push to main, because the commits were already on a remote branch. It skipped the bench and did not cite the 20:57 PASS note. Main is covered because the 20:57 pass was on the same tip, but a branch-first push could put unbenched commits on main.
3. The gate does not check that fitted parts are detected (for example a fitted GPS that reports `no i2c`). This is on the gate redesign list with the fitted-parts inventory checklist.

## Follow-ups set aside with this issue

Nathan queued these to follow the telemetry fix. With no fix now, they stay open here so they are not lost.

1. Remove the role-to-board defaults in `CMakeLists.txt` (Nathan, about 2:50 PM). The board must be chosen explicitly.
2. Add an early hardware swap step to the bench troubleshooting process (about 2:50 PM).
3. Gate checks fitted parts on every boot, with a GPS presence signal separate from GPS lock (about 3:08 PM).
4. Show Nathan a fitted-parts inventory checklist before the bench config is built (about 3:15 PM).
5. Log a full power cycle separately from an MCU-only reset for each run.
6. GPS driver rework.
7. Gate gap 2 above: a push to main skips the bench when its commits are already on another remote branch.
