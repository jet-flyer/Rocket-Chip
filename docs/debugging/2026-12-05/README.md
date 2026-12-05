# Debugging record: item 3 hop fault (lost RxDone), 2026-12-05

Status: FIXED, benched and pushed. Fix commit `96ea9a1e` (Option A) is on `origin/main` (tip `c5ea84e6` when this record was pushed). Problem report: R-44 in `docs/PROBLEM_REPORTS.md`.

This is a record. It was written from the Rocket Chip room transcript (Dec 4 to Dec 5), the repo, and Buzz's bench logs as copied to the box (`/workspace/rc-diag/diag4` to `diag11`) and as quoted in the room. The log folders are not copied into this folder. Agent names stay in this file (Nathan, 2026-12-04 7:26 PM). Times are CST. Anything not confirmed from a log or a message is marked UNCONFIRMED.

## Summary

- Symptom: on the radio link bench, a hop to 500 kHz (and the next hop to 125 kHz) failed on some runs. After the 500 kHz retune, neither node heard the other's short control frames (the token pass). The station then sent only on its E48 timer and the vehicle heard almost nothing.
- Root cause: phase 3.1 (`57ad1e18`) added a per-tick write of ValidHeader to `RegIrqFlags` in `rfm95w_read_modem_sample`. All four boards run with DIO0 not trusted, so `rfm95w_available` sees a packet only through the RxDone bit. When one tick found RxDone and ValidHeader both set, the write cleared RxDone. The packet was never read.
- Why only short frames at 500 kHz: a 14 to 15 byte frame at SF7 and 500 kHz has about 6.4 ms between header and RxDone (cloud agent figure; an earlier room estimate was about 8.5 ms). That is less than the 10 ms radio tick, so a tick can see both flags at once. Longer frames and slower rates leave a tick between the two events.
- Why it came and went: the cloud agent estimated that about 36% of boot phases are bad, and a session stays bad or clean (UNCONFIRMED estimate). The chip-side mechanism (a write of 1 to ValidHeader also dropping RxDone) is not in the datasheet text that the room found. The bench shows the effect. It does not show the mechanism.
- Fix: Option A, commit `96ea9a1e`. The ValidHeader write is skipped when RxDone is set in the same read. `rfm95w_recv` then clears all flags, as before 3.1. Files: `src/drivers/rfm95w.cpp`, `src/drivers/rfm95w.h` (comment), `test/test_rfm95w_top_edge.cpp` (new test `ValidHeaderWithRxDoneNotCleared`). No MAC state, timer or wait time changed. No book basis is needed (register handling).
- Verification: host tests 1394 at the fix and 1418 at the tip (`23756ad0`). Gate bench per push, all PASS: vehicle bench_sim 2/2, station 4/4, radio link 12/12. The three commits (fix `96ea9a1e`, 3.2 `d6baf8a0`, 3.3 step 1 `23756ad0`) went as three pushes, because the gate requires safety-critical commits to go alone. Both boards were left on `flight-23756ad0`.

## Run order (diag4 to diag11, all times CST, Dec 5)

All flashes were warm (`picotool load -f`). Fitted: vehicle Feather RP2350A (COM5, USB only, no LiPo, probe E663AC91D3487137 from about 1:17 AM), station Fruit Jam RP2350B (COM7, PA1010D GPS, no probe).

| Time | Run | Image | Result |
|---|---|---|---|
| 12:42 to 12:46 AM | gate runs of 3.2 | `0c1a31d4` on base `57ad1e18` | Run 1 8/9 failed at `transit-125/5`; run 2 6/7 failed at `transit-125/2` |
| 12:54 AM | 3.2 run 3 | `0c1a31d4` | Failed at forced-tx-timeout (vehicle stuck at `MAC A/s56`) |
| 1:20 to 1:35 AM | diag4, 12 benches | `57ad1e18` | See bisect table |
| 2:09 to 2:17 AM | diag5, 6 benches | `86ab084c` | 6/6 PASS, no hop failure |
| 9:59 to 10:12 AM | diag7 | `57ad1e18` plus token counters (v1) | See below |
| 10:19 to 10:30 AM | diag8 | v2 | See below |
| 10:36 to 10:50 AM | diag9 | v2 plus Stage T | See below |
| about 11:00 to 11:18 AM | diag10 | v3 | 10/10 PASS |
| about 11:20 to 11:28 AM | diag11 | v4 | 3/3 race benches PASS |
| 11:39 to 11:46 AM | gate, three pushes | `96ea9a1e`, `d6baf8a0`, `23756ad0` | All PASS |

## Bisect data

The gate's own bench of 3.2 failed twice at hops. On 3.1 (`57ad1e18`) the gate had run once, at 12:37 AM, and passed. Under the roll-back rule, `57ad1e18` was benched next (diag4), then the image before it (diag5).

diag4, `57ad1e18` (checked against `bench*.log` and `diag4.log`):

| Bench | Result |
|---|---|
| 1, 2, 10, 12 | 12/12 PASS |
| 3 | FAIL at `hop-500/10` (station: no echo, no revert hail; accept (500,10,3)) |
| 4 | FAIL at `transit-125/2` (apply=True ok=False); left the boards desynced (vehicle 125/2, station 250/10) |
| 5 to 8 | link-up FAIL on the desynced pair. Not counted. |
| 9, 11 | FAIL at `transit-125/2` |

Counted result: 4 failures in 8 valid benches (`transit-125/2` 3 of 8, `hop-500/10` 1 of 8). One room message said "4 of 7". That was a miscount.

diag5, `86ab084c` (last firmware commit on main before 3.1; the three commits after it are docs and CHANGELOG only): 6/6 PASS at 12/12, 0 hop failures, forced TX timeout passed 6/6 (fired after 0.10 to 0.25 s), no QP crash, no read-back mismatch in 36 raw logs. One run cut off at 2:11 AM was set aside and not counted.

Reading: the fault came in with 3.1 and is not pre-existing. The sample is small (0 of 6 against 4 of 8). Because each gate run only passes the hop sequence once, a fault that hits about half the time can pass a single gate run.

Pre-3.1 image check: `2fe28a1a` is not on main (only on `grok/item3-restack-v8-presquash`). The nearest main commit is `a17f61de`. Buzz used `86ab084c`, not `2fe28a1a`.

State counts from the serial logs (room analysis, 2:28 AM): on `86ab084c` neither board entered S61 (vehicle 222 S62 entries, station 188). On `57ad1e18` the vehicle entered S61 307 times against 350 S62 entries, and the station 323 against 329. E50 count rose from 4 to 28 on the vehicle and from 0 to 20 on the station. This showed that 3.1's modem-status polling turned on a MAC path that did not run before. It did not by itself name the cause. See the E50 note below for what E50 means.

## Diagnostic builds

All diagnostic builds were never committed. The patches are saved on the box in `/workspace/rc-diag/` (`hopfix31_diag_token*.patch`) and on Nathan's PC in `Documents`. SHA-256 values are in each run's `SUMMARY.txt` or log. Stage T needs three CMake flags (see the Stage T note).

- diag7 (v1, token counters; Buzz, 9:59 to 10:12 AM): baseline bench on `57ad1e18` failed 4/5 at forced-tx-timeout (vehicle stuck at `MAC A/s56`, `nav_submit` flat at 5508, `tx_start` 6197 against `tx_done` 6196; both cores running, no crash record, radio AO in `radio_ao_running`, all 32 queue slots holding one pointer). The diag build then ran 5 attempts: attempt 1 hop-500/10 failed before any retune (no DIAG lines); attempt 2 failed 6/7 at `transit-125/2` after a retune; attempts 3 and 4 passed; attempt 5 hit the forced-tx stall again. In attempt 2 the vehicle sent 4 token frames and the station decoded 0 (`pass_rx=0 ignored=0`), while it decoded 96 other frames in the session. Result: the token is lost before the station's MAC sees it. The MAC did not reject it.
- diag8 (v2, short-frame TX and tx-off snapshot; 10:19 to 10:30 AM): benches 1 to 8 passed. Bench 9 failed 6/7 at `transit-125/2`. At 500 kHz the vehicle sent its short frame cleanly every cycle (start, done, no held TX, no TX timeout, `tx_active=0 onair=0 held=0`). The station never took the token. This ruled out a queued or held TX on the vehicle.
- diag9 (v2 plus Stage T; 10:36 to 10:50 AM): bench 1 failed 6/7 at `transit-125/2` after a real 500 kHz retune. Benches 2 to 6 passed. Bench 7 failed 8/9 at `transit-125/5`, and that was not a 500 kHz loss (its tail session decoded all frames). In the bench 1 failing 500 kHz session the vehicle sent 9 short and 89 long frames, and the station logged 1 short and 85 long. The station chip counted `hdr=95 pkt=94`. Token gaps (previous frame done to token start) did not predict the loss: tokens 1 to 4 had gaps of 21.1, 0.9, 20.7 and 0.9 ms, and only token 2 was decoded. The software switch from TX to RX took 0.26 to 0.36 ms. The room read this as "the chip counted frames that software never read".
- diag10 (v3 = v2 plus the fix; about 11:00 to 11:18 AM): 10 of 10 paired benches PASS at 12/12. In the first 500 kHz session of every bench the station received every short frame the vehicle sent, and chip `pkt` matched the software count. Over sessions 1 to 4: station short 272 of 273, station long 1005 of 1014, vehicle short received 201 of 203. Chip `pkt` equalled software in 79 of 80 board-sessions (bench 7, session 1, station: 60 against 59). The missing long frames fit the separate polling gap (see follow-ups). v3 cannot tell a real fix from a good-phase boot, so v4 was made.
- diag11 (v4 = v3 plus an `[IRQ_VH_SKIP] flags=0x..` line; 11:20 to 11:28 AM): stopped at 3 race benches (need = 3). All 3 passed 12/12. Skips per bench: bench 1 station 15 and vehicle 12; bench 2 station 12 and vehicle 11; bench 3 station 8 and vehicle 13. Flags were `0x50` (RxDone 0x40 plus ValidHeader 0x10) except one `0x70` on bench 3 (PayloadCrcError 0x20 also set), which was followed at once by a `[CRCERR]` line. That frame was bad on air, not a good frame the software missed. Every other skip was followed by a `[STAGE_T] rx` of the same frame with crc=ok. Short frames received equalled short frames sent at 500 kHz, and chip `pkt` equalled the software count (station 60 and 60, vehicle 6 and 6). Same-tick S62 to S61 happened once per board per bench (diag10) against 2 of 4 TX ends in the failing diag9 session.

A read-only cloud agent and Goddard reached the same cause from the code, independently of the bench. Goddard's proposed one-bench check became diag10.

## Corrections made during the hunt

- Counter claims (diag8, diag9):
  - At 10:52 the room corrected the claim that most tokens left no header at the station. A token with a good CRC adds 1 to both `hdr` and `pkt`, so it is one of the counted packets. A header-to-packet gap of 0 or 1 only shows that no frame died partway. What was known: `pass_rx=0` shows the token never reached the MAC, and bench 9 had no `[CRCERR]` after the hop.
  - At 10:59 the room corrected the reading of `pkt=94`. The vehicle sent 98 frames (89 long, 9 short). The station logged 86 and the chip counted 94. That fits 85 long plus 9 short, but it fits 89 long plus 5 short as well. The counters show only that the chip decoded about 8 frames the software never read.
  - Buzz also corrected a claim at 10:55 that the vehicle-side short-RX list was in the diag9 run. It was not. The vehicle chip counter for that session read `hdr=3 pkt=3`.
  - A `tx_start` count 2 ahead of `tx_done` is not a freeze sign by itself. On a healthy vehicle it runs a few ahead (3934 against 3929 at 8.8 Hz).
- LiPo: an early report said the vehicle ran on LiPo plus USB, and that the LiPo kept it running through a repower. Nathan said at 2:08 AM that no LiPo is connected. The vehicle is USB only. Corrected boot record: 12:51 AM only the station was repowered; about 12:59 AM the vehicle had a full power cycle (checked from uptime at about 1:01 AM, 85 s window); about 1:17 AM another vehicle cold boot, when Nathan replugged USB to move the probe. `SETUP_CORRECTION.txt` is in the diag3, diag4 and diag5 folders. Do not use a LiPo stay-up explanation for missed reboots.
- Pre-existing label: the first read at 1:36 AM called the hop fault pre-existing because it also failed on `57ad1e18`. Nathan asked how that can be when it had not shown before. `57ad1e18` was only pushed that night. The label was withdrawn until the `86ab084c` bench was done. The bench then showed that the fault came in with 3.1.
- E50 (Duke; use the 10:58 AM wording, not the 2:28 AM wording): at 2:28 AM the note said E50 is not carrier loss. That was wrong. In 211.0-B-6 Table 6-10, E50 is "WT = 1 Receive_Duration Timeout .AND. Carrier Lock = false" in S62 or S61, going to S51. E48 is the same test in S60. With Carrier Lock = true the same timeout is E44 (S60) or E45 (S61), and the node keeps receiving. Checked against the book text. The count of E50 and E48 events therefore depends on the carrier signal, so it is not a count of missed frames alone.
- Earlier suspect, withdrawn: the "3.1 re-read after a rate change" and the "receiver not re-entering RX" ideas did not fit the code. `AO_Radio_apply_config_now` (`ao_radio.cpp:982`) calls `rfm95w_start_rx` right after the apply. The 3.1 receive and transmit gates are equivalent to the old flags in every MAC state.

## Other faults seen on the same days

- Station idle crash on `86ab084c`: the station stopped answering after about 50 minutes idle. A probe read gave crash record `0xc0defa02 0x4 0 0 0 0 0x80082 0x2`, word for word the known AO_Telemetry queue overflow (QP assert, `qf_actq` id 130, queue priority 3). One probe MCU reset recovered it. Reported in the room at 12:48 AM. Probe dumps: `121_sta_ocd_*.txt` in `%TEMP%\rc-p9-gate` on Nathan's PC. UNCONFIRMED: the exact crash time and the dump contents, because the dumps are not on the box. This is the open hang in `docs/debugging/2026-12-04/README.md` (an earlier occurrence on image `ce8cb179` at about 11:28 PM on Dec 4 is recorded there). It is not related to the hop fault. Buzz's statement that the station did not crash on `86ab084c` covers only the six step-back benches. It does not cover this earlier idle crash.
- Park-flash failure (2:17 AM): the park flash of the station to `57ad1e18` failed (`rc=-9`, "Communication with RP2350 device failed after BOOTSEL reboot", retry `rc=-7`). The station stayed in BOOTSEL, powered, until Nathan replugged it. Its flash still held `86ab084c`. Buzz treated this as a flash-tool failure, not a firmware crash. UNCONFIRMED: the cause of the tool failure. It was not chased.
- Forced-TX-timeout stall (3.2 run 3, then diag7 baseline and attempt 5 on `57ad1e18`): see follow-ups. The diag4 benches on `57ad1e18` passed the step 8 of 8, so the stall is intermittent.

## Book notes (Duke)

- Receiver on (211.1-B-4 Table 3-3 and Table 3-2): Hamilton and Duke walked the code against both tables on 2026-12-05. `rc::radio_top::transmitter_state` and `rc::radio_top::receiver_on` (`include/rocketchip/radio_top_edge.h`) match every row of Table 3-2 and Table 3-3. `test/test_radio_top_edge.cpp` (`Table33Rows` and the Table 3-2 test) checks every row. The radio AO applies these functions only when MODE is active (`ao_radio_rx_allowed` and `ao_radio_tx_allowed` in `src/active_objects/ao_radio.cpp`). When MODE is inactive, connecting_l or connecting_t, the receiver and the transmitter both stay available, as before Phase 3.1. The tables say: MODE inactive means receiver off and transmitter off; in connecting_l and connecting_t, half duplex with TRANSMIT on means receiver off. Phase 3.1 does this on purpose (hailing, relay role, bench tools). It is a deviation from both tables, not only from the MODE-inactive row of Table 3-3. This deviation is R-45 in `docs/PROBLEM_REPORTS.md`. It does not cause this fault.
- Carrier signals: 211.1-B-4 §3.2.3.3.2 says CARRIER_ACQUIRED is true when the receiver is locked to the received RF signal and false when it is not. 3.1 also sets it from the per-tick `RegModemStat` bits. These two points differ from the book:
  - The 10 ms carrier hold (`tail_idle_duration`, `kMacIdleTickMs`, in `tracker_tick`) is not from the book. 211.0-B-6 §6.2.4.5 defines Tail_Idle_Duration as the time the sender radiates idle at the end of a transmission. Reusing it as a receiver hold is a project choice. A hold that is too short drops carrier between frames and turns E44 or E45 into E48 or E50.
  - A same-tick S62 to S61 right after our own TX cannot be a real carrier lock. The receiver was off during TX (Table 3-3), so a flag already set at the first poll is left over from before or during TX.
- Duke cleared Option A from the book side. It changes no MAC state, timer, or carrier report. These two book gaps are separate from the fix. Check them before any CONFORMANCE wording changes.

## Stage T flags note

`-DROCKETCHIP_STAGE_T_LOGGING=ON` alone is ignored. CMake warns "not used". The option is nested under `ROCKETCHIP_BUILD_DEV_TOOLS` and `ROCKETCHIP_STAGE_ARCHIVE` (`CMakeLists.txt` lines 921 to 945). Use `cmake -DROCKETCHIP_BUILD_DEV_TOOLS=ON -DROCKETCHIP_STAGE_ARCHIVE=ON -DROCKETCHIP_STAGE_T_LOGGING=ON`. The diag9, diag10 and diag11 builds used all three flags. Stage T has no line for the chip re-entering RX.

## Open follow-ups (each is a separate item, not part of this fix)

1. Polling gap after E48 (before 3.1, also in `86ab084c`): after E48 the chip stays in RX through S51, S52 and S50, but software does not poll it. A frame that arrives then is counted by the chip and never read or logged. This fits the few missing long frames (diag10: 1005 of 1014 long frames). It is not the token loss.
2. Duke's 10 ms carrier hold: not from the book (§6.2.4.5). Design and bench work are needed before any change.
3. Stale flag from our own transmit: chip evidence latched across the TX-to-RX switch should be discarded (Table 3-3, §3.2.3.3.2).
4. Forced-TX-timeout stall: after `RADIO: TX timeout fired`, the vehicle stays at `MAC A/s56` with `tx=idle` and a flat `nav_submit`, while the CLI still answers. Hamilton's theory (UNCONFIRMED, not tested): the dev-mode forced-timeout branch in `handle_tx_timeout` (about `ao_radio.cpp:311`) returns after `s.tx_active = false` without calling `AO_Telemetry_drain_after_tx()`, so no frame is queued to close the send contact. This path is bench-only dev-mode code. The flight build does not have it. It was seen on 3.2 run 3 and on `57ad1e18` (diag7). Not seen in the diag4 benches or on `86ab084c`.
5. Option B, kept as a later design: drop the ValidHeader write from the sampler entirely. It closes the small gap left by Option A (RxDone setting between the read and the write), but it can leave `header_seen` latched. That feeds lock evidence, so it needs Duke's review against §3.2.3.3.2. The 10 diag10 benches did not hit the gap.
6. Gate shape: the first gate run on the three-commit stack warned that safety-critical commits must go alone. The handoff now includes the planned push split (`pre_push_gate.py --plan`).

## Unconfirmed items

- The cause is confirmed by bench and code reading. The chip-level mechanism is not confirmed. A `RegIrqFlags` read-back after the write (look for `pre=0x50 post=0x00`) was held and not run.
- The 36% bad-phase figure and the 6.4 ms header-to-RxDone figure are cloud agent estimates.
- `refs/notes/rc-bench` notes (the gate's PASS notes) are local only. They are not on the remote.
- The exact time and dumps of the idle crash on `86ab084c` (see above).
