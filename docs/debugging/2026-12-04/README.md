# Debugging record: station AO_Telemetry queue overflow hang, 2026-12-04

Status: OPEN. The root cause is not confirmed. No fix has started.

This folder is a record. The files in `bench-runs/` and `push7-gate/` are copied unchanged from the run folders on Nathan's PC (`%TEMP%\rc-v7` and `%TEMP%\rc-v7-gate`). Agent names stay in them (Nathan, 2026-12-04 7:26 PM). Build logs, host-test logs, picotool load output and push-procedure logs for pushes 4 to 7 are not included.

## Files

- `HANDOFF.md`: Hamilton's working problem report (draft, last updated during the afternoon runs). It has the symptom, the crash record decode, the cycle 7 decode and the GPS idle-retry hypothesis.
- `bench-runs/`: per-cycle run logs, probe reads (`*_peek_*`, `*_hang.txt`, `*_postreset*`), cycle scripts (`*_cycle.ps1`), OpenOCD configs and the summary logs listed below.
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
| 20:51 | Fruit Jam fully unplugged and replugged by Nathan | | full power cycle of the station and its GPS, not an MCU-only reset | |
| 20:57 | push 7 gate | `c6525f8a` | PASS first run: vehicle 2/2, station 4/4, no asserts, no retries. Pushed as a new branch `grok/item3-restack-v7` | `push7-gate/push3.log`, `gate2_run.log` |
| 21:00 | push 7 to main | `c6525f8a` | fast-forward `436634e8..c6525f8a` | `push7-gate/push4.log` |

The station GPS showed `3D 4 sat` at 209 s after the 20:51 replug. That reading does not show whether the GPS was found at boot, because the idle retry can clear a boot miss.

## What the runs show

- The hang and the boot GPS miss are intermittent. Both occur on `9de6ddb0`-based firmware.
- The 40 clean boots (gpsoff and gpson) ran the diag build, not the pushed image. The GPS marker code is only inside `try_gps_init()` and did not run on any gpson boot, so it did not change boot timing (Goddard, 2026-12-04). These boots show the faults are intermittent. They do not show how `c6525f8a` behaves.
- Push 7 adds no firmware: `git diff 436634e8 c6525f8a -- src include lib CMakeLists.txt` is empty.
- Every boot today was flashed with `picotool load -f` over USB from BOOTSEL. The probe only read memory. The flash path is not a suspect.

## Open questions

1. Root cause of the queue overflow. The GPS idle-retry hypothesis in `HANDOFF.md` is not proven.
2. Image difference: whether the pushed image (`c6525f8a`) shows the GPS miss or the hang at the same rate as the `9de6ddb0` diag build. The planned 25-boot run on `c6525f8a` did not run. Nathan chose to re-run the gate instead.
3. If the fault comes back, take a probe read before any reset.

## Push gate gaps found today

1. After the banner mismatch at 19:27, the gate retry stopped with "no USB serial known for the vehicle board", although the same run had found COM5 by the serial in `boards.local.json`.
2. At 21:00 the gate counted 0 commits and 0 firmware for the push to main, because the commits were already on a remote branch. It skipped the bench and did not cite the 20:57 PASS note. Main is covered because the 20:57 pass was on the same tip, but a branch-first push could put unbenched commits on main.
3. The gate does not check that fitted parts are detected (for example a fitted GPS that reports `no i2c`). This is on the gate redesign list with the fitted-parts inventory checklist.