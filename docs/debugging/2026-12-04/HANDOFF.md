# Problem report (working draft, not in repo): station AO_Telemetry queue overflow hang

Status: OPEN. Root cause not yet found. Draft 2026-12-04 2:40 PM CST.

## Symptom
- The ground station (Adafruit Fruit Jam, RP2350, station build `ROCKETCHIP_JOB_STATION=1`) hangs in `fault_degrade_in_place()` about 1 time in 5 three-minute cycles after a fresh reflash. The vehicle (Feather RP2350) has not shown it.
- The crash record on `9de6ddb0` (main): reason QP assert (`kCrashReasonQpAssert=4`), `reserved[0]=0x80082`, which is QP/C 8.1.3 `qf_actq` id 130 (post with no margin to a full queue) and full-queue mask bit 3 (AO_Telemetry, priority 3).

## Known facts
- AO_Telemetry queue: `g_telemAoQueue[8]`. It was sized at 8 on Mar 31 (`71e48167`) for a 10 Hz tick. On Sep 10 (`b9fd73b0`, "211.0 half-duplex MAC drain") its tick went to 100 Hz (the MAC runs on that tick) and the queue stayed at 8. Commit message gives no reason for 100 Hz.
- Not slow buildup: a `w` stats dump on `9de6ddb0` at ~113 s with no hang showed Telemetry min free 6 of 8 (max 2 used), tick skipped=0, max flash erase 53 ms, max RX poll gap 40.5 ms, max MAC poll gap 20.1 ms. The queue fills suddenly: either a burst of posts or Telemetry is held off (another AO, or Telemetry's own handler, runs long).
- Probably predates item 1 (the radio driver rewrite): one hang in 5 cycles on `0b4fcfc0` (Nov 25) ended in the same fault spin (PC `0x10010dcc`), but its crash record was all zeros with no assert id. Not settled.
- Item 3's rewrite (driver, ao_radio, byte_pump, Starcom MAC) did not touch the Telemetry queue sizing; the crash point survives it.
- Related, separate finding: about ten static events are mutated while still queued (for example `g_rxEvt` in `ao_radio.cpp:606`, `g_txEvtSc` in `ao_telemetry.cpp:266`). That breaks QP's event-ownership rule (SRS_QP_REQ_381). Fix route is `Q_NEW` pools. Not proven to cause this hang.

## Station-only code paths (why station only is a key question)
The radio-RX event is published on both station and vehicle and Telemetry subscribes on every build (`ao_radio.cpp:600-607`, `ao_telemetry.cpp:1296`), so the RX path is not station-only; only the traffic volume differs (station receives every downlink frame). Station-only `#ifdef ROCKETCHIP_JOB_STATION` blocks in `ao_telemetry.cpp` cover RX handling detail (`handle_rx_packet`, `starcom_handle_rx`, FARM drain, `station_arm_sparse_plcw`), command-ACK handling and the ANSI dashboard. Leading hypothesis (cycle 7 hang, 2026-12-04): no AO dispatched since boot and the queue held 8 `SIG_TELEM_TICK`, so the QV loop was held in the first idle pass. The station-only idle hook `rc::station_idle_tick()` retries GPS init on that pass (`kGpsRetryUs`, first retry time 0); if the PA1010D answers the probe, `gps_pa1010d_init()` blocks for at least 170 ms (`sleep_ms` 20 + 3x50), which is 17 ticks against an 8-slot queue. If the probe fails, the cost is the 50 ms probe timeout plus bus recovery. Not yet proven: a marker recording path and elapsed time in the reset-surviving snapshot would confirm it.
Board swap: images are built per board, but board (`PICO_BOARD`) and role (`ROCKETCHIP_JOB_STATION`) are separate CMake settings (`CMakeLists.txt:239-251`), so a station-role build for the Feather is a rebuild, and the radio DIO pins come from the board header (`board_feather_rp2350.h` GPIO26/27, `board_fruit_jam.h` GPIO41/42), not the role (Buzz, 2026-12-04); station-only code that assumes Fruit Jam hardware is not yet checked. A board swap has not been run yet and should be an early step.

## Current diagnostic run
- Image: `C:\Users\pow-w\Documents\Rocket-Chip-diag-q\build_station_flight\rocketchip.uf2` (+ `.elf`), worktree detached at `9de6ddb0`, never pushed. Adds a dispatch ring in `lib/qep/qv.c` and a snapshot in `Q_onError`.
- Snapshot `g_qdiag_snap` @ `0x2000011c` (40 words, survives reset): [0] magic `0x0D1A6130`, [1] now us, [2] running prio, [3] its sig, [4] its run time so far us, [5] full-queue prio, [6] head|tail<<8|end<<16, [7] front event sig, [8..39] queued event sigs.
- `.bss`, only valid in the fault spin or live: `g_qdiag_ring` @ `0x20026484` (32x3 words: prio|sig<<16, t0 us, dt us), `g_qdiag_idx` @ `0x20026430`, `g_qdiag_max_dt` @ `0x20026434` and `g_qdiag_max_sig` @ `0x2002645c` (per prio, longest handler).
- Bench: vehicle on `9de6ddb0`, station reflashed each cycle, 3 minutes watching COM7, up to 8 cycles or first hang. From cycle 5 a live max_dt/max_sig read at each clean cycle end. Cycles 1-4 clean.

## Rules for anyone working this
- Find and report the cause; do not start a fix (Nathan, 2026-12-04).
- Read the probe before any power-cycle on a hang. Do not keep OpenOCD open.
- Fix goes as a new commit on main, then push 7, push 8 and Starcom are restacked and re-benched. No force-push.

## Related: station GPS detection and gate coverage (2026-12-04)
- GPS module is plugged in (Nathan confirmed). Boot screens today showed both `none` (reads arriving, no fix: init worked) and `no I2C` (no reads), so boot detection is flaky; this is the split the GPS-retry hypothesis needs.
- The push gate cannot catch a missing station GPS: both gate profiles mark GPS optional (`scripts/test_pre_push_gate.py:966-971`), and the only GPS line judged is preflight lock, not presence (`scripts/bench_sim.py:455-465`).
- Test running 2026-12-04 3:02 PM: GPS unplugged, same diagnostic image, 15 boot cycles (Buzz).
- Result (3:56 PM CST, Buzz): 15 of 15 boot cycles clean with the GPS unplugged, same diag-q image that hung earlier. GPS line read `no I2C` every cycle; queue-assert snapshot empty. At the earlier rate of about 1 in 7 boots, 15 clean in a row has about a 10% chance, so this strongly supports the GPS-retry hypothesis but does not prove it. One unrelated hiccup before G1: a failed reflash left the station off USB (crash record empty), cleared by one probe reset. Logs: `%TEMP%\rc-v7\gpsoff_*`.
- Next proof (not run, needs Nathan's go): marker build that records which `try_gps_init()` path ran and how long it took, with the GPS plugged back in. No fix work until Nathan has seen the confirmed cause.
- Marker run (4:02-5:26 PM CST, Buzz): 25 of 25 boots clean with the GPS plugged in, but the boot GPS init worked every time (3D fix, 7-12 sats), so `g_gpsdiag` showed 0 idle retries. Hypothesis not tested by this run. Logs: `%TEMP%\rc-v7\gpson_*`.
- Forced-path image built (not yet run, needs Nathan's go): `Rocket-Chip-diag-q\build_station_forced\rocketchip.uf2`, built with `-DRC_GPSDIAG_FORCE_IDLE_RETRY=1`, skips the boot GPS init in `init_gps()` so the first idle pass runs `try_gps_init()` with the GPS answering. Same marker addresses. Prediction: queue assert 130 within about 3 s, `g_gpsdiag` path 2 or 3 with duration of about 80 ms or more.
- GPS status meaning: `none` = boot init worked, reads arriving, no fix; `no I2C` = no reads (boot init failed or no device). Only `no I2C` boots run the idle retry.
- Power-state confound (Nathan, 6:36 PM CST): reflash and probe resets restart only the RP2350; the PA1010D on STEMMA stays powered and keeps its I2C state (see comment `station_idle_tick.cpp:62-63`). Boot does one 50 ms probe with no second try (`main.cpp:128-130`), so a GPS left mid-transfer by a warm reset gives a `no I2C` boot and runs the idle retry. All fails today came before the 3:59 PM GPS repower, after hours of warm resets; all 40 boots since a fresh GPS power-up are clean. Run order (P/F, from `%TEMP%\rc-v7\*summary*.log`): pre3 A1 F, A2 P, A3 P, B1-B3 F; rb0b4 C1-C3 P, C4 F, C5 P; diagq C1-C2 P, C3 load fail (redone), C3-C6 P, C7 hang (decoded); gpsoff 15 P; gpson 25 P. Only C7 has diagnostic data.
- Two open tests: (1) mechanism, forced image `build_station_forced`; (2) trigger, warm reset of the station while the GPS is mid-read, no power cycle. Bench logs should record whether the GPS was power-cycled or only the MCU reset.
