# Item 3 push series record, 2026-12-03 to 2026-12-05

**Work dates:** 2026-11-28 through 2026-12-05 (America/Chicago).
**Landing on main:** 2026-12-03 19:56 through 2026-12-05 14:11 (America/Chicago).
**Tip when this record was written:** `origin/main` = `c5ea84e6`.

This is the push and verification log for the pre-FSK plan item 3 series after CHANGELOG `2026-12-03-001` (`9de6ddb0`). The CHANGELOG entry `2026-12-05-001` is a short index and points here. Do not restate the design in this file; point to the plan and record files listed below.

## Already logged elsewhere

- CHANGELOG `2026-11-27-010`: STARS-generated Prox half-duplex machine, local COMM_CHANGE (E62, E63, PA2), hail default (HC1), token-pass limit (E83, PA4). Final main commits in this series include `53e6d00b`, `3000544a`, `19d16f31`, `3dec9336`, `2e606fae`, `5e5d3d10`, `436634e8`, `a17f61de` and `a1f64cfc`.
- CHANGELOG `2026-11-28-001` to `-004`, with the 2026-12-04 addendum in `592daaf7`: PA5 (`ce8cb179`); R-38 Type 1 SPDU header, PA6, PA7 and 211.0-B-6 section 1.5.3 bit order (`86ab084c`). The addendum notes that the bench results in those entries are for restack-branch tree `a2f9a39c`, not for main at the time the entries first reached the log.
- CHANGELOG `2026-12-01-001` through `2026-12-03-001`: preliminary push-gate workflow rev 3, the safety-critical list, `scf_graph.py`, the `stars_prox` UTF-8 print fix, and `pre_push_gate.py --bench`. Those entries were written before the work was on main. The main commits are `2c0873c7`..`c6525f8a` and `c17cd146`.
- `docs/plans/ITEM3_STARS_CODEGEN_ROUTE_PLAN_2026-11-28.md` and `docs/plans/ITEM3_STARS_CODEGEN_DECISION_B_2026-11-28.md`: route and Council B.
- `docs/plans/ITEM3_DEVIATION_SWEEP_2026-11-29.md` and `docs/plans/ITEM3_P33_SCOPE_2026-11-29.md`: deviation sweep and phase 3.3 scope (`0acbe7bb`, `012387e8`).
- `docs/debugging/2026-12-04/README.md`: station AO_Telemetry queue overflow hang (open, set aside). Commits `99b5d592` and `30135f4b`.
- `docs/debugging/2026-12-05/README.md` and problem report R-44: hop fault (lost RxDone) found after 3.1, fixed in `96ea9a1e`, recorded in `c5ea84e6`. That record named tip `23756ad0` because it was written before 3.3 step 2 and its own commit landed. The commit that adds this file corrects it to `c5ea84e6`.
- Problem report R-45: radio AO gates outside MODE active. Deferred; not part of the R-44 fix.

## How this table was built

- Push times and tips come from `git reflog show origin/main` on the `C:/Users/pow-w/Documents/Rocket-Chip` checkout. Each "update by push" line is the new tip of `origin/main`. Times are America/Chicago (UTC-6).
- Commits in a push are `git log --first-parent <previous-tip>..<tip>`.
- Gate results come from `refs/notes/rc-bench` on that checkout. The note is keyed by the bench key (not the commit SHA). A missing note is stated as such. These notes are local; they are not on the remote (`docs/debugging/2026-12-05/README.md`, unconfirmed item).
- Author dates are when the patch was first written. Committer dates are the restack or re-pick time, when they differ.
- Firmware-unchanged is from `git diff --stat <from> <to> -- src include lib CMakeLists.txt` being empty.

The commit that adds this file and the CHANGELOG commit for entry `2026-12-05-001` come after `c5ea84e6`. They are not in this table.

## Pushes

Room names "push 7" and "push 9" appear in `docs/debugging/2026-12-04/README.md`. This table does not invent a new number series. It lists each update of `origin/main` in time order.

| Push time (America/Chicago) | Tip | Commits in the push | What landed | Gate note (local `refs/notes/rc-bench`) |
|---|---|---|---|---|
| 2026-12-03 19:56 | `3000544a` | `53e6d00b`, `3000544a` | Route plan (STARS generates the Prox handlers; supersedes rule 3.B). STARS tool chain, generated half-duplex machine, hook bodies, table tests and approach doc. | PASS 2026-12-03 19:56. Range 2 commits. Vehicle 2/2, station 4/4, radio link 12/12. Images `flight-3000544a`. Bench key `d527d183d2bb`, firmware tree `140c485a1a06`. |
| 2026-12-03 21:37 | `a27273fd` | `a27273fd` | Size MAC lead-in for the peer TX-to-RX turnaround (commit subject labels this R-40). Acquisition_Idle 10 ms to 40 ms; Carrier_Only stays 10 ms; Hail_Wait set to 918 ms. | PASS 2026-12-03 21:37. Vehicle 2/2, station 4/4, radio link 12/12. Images `flight-a27273fd`. Bench key `5dedf61d7a8a`, firmware tree `0441cc23f288`. Host ctest 1333/1333 is in the commit message. No R-40 row is in `docs/PROBLEM_REPORTS.md` on `origin/main`. |
| 2026-12-03 22:53 | `19d16f31` | `19d16f31` | Wire local COMM_CHANGE through the generated Prox machine (E62, E63, PA2); hold a press made in S56. | PASS 2026-12-03 22:53. Vehicle 2/2, station 4/4, radio link 12/12. Images `flight-19d16f31`. Bench key `b5f454f09d78`, firmware tree `f09ea16f977d`. |
| 2026-12-03 23:38 | `3dec9336` | `3dec9336` | Council B: hand-written STARS chart, book words beside the hook code, independent oracle (`convert.py` retired). | PASS 2026-12-03 23:38. Vehicle 2/2, station 4/4, radio link 12/12. Images `flight-3dec9336`. Bench key `d2f98067a50d`, firmware tree `4addddd80509`. |
| 2026-12-04 00:17 | `2e606fae` | `2e606fae` | Duke's 2026-11-28 rulings as a dated addendum; choice-point experiment; upstream finding 4. | PASS 2026-12-04 00:17. Vehicle 2/2, station 4/4, radio link 12/12. Images `flight-2e606fae`. Bench key `d2bce8123033`, firmware tree `b0f4b571279d`. |
| 2026-12-04 00:21 | `5e5d3d10` | `5e5d3d10` | Choice-point experiment reports generated function lengths (no template change). Commit message: generated files unchanged. `git diff` vs `2e606fae` is empty under `src`, `include`, `lib` and `CMakeLists.txt`. | No `rc-bench` note for this tip. |
| 2026-12-04 10:12 | `436634e8` | `436634e8` | Hailing channel and rate are the boot default (ruling HC1); one value, no fallback index. | PASS 2026-12-04 10:12. Vehicle 2/2, station 4/4, radio link 12/12. Images `flight-436634e8`. Bench key `bb5635f6b4b0`, firmware tree `d4617afba3e9`. |
| 2026-12-04 21:00 | `c6525f8a` | `2c0873c7`, `abb6b9e9`, `784c4a33`, `3816987c`, `097bfcdc`, `9c977102`, `c6525f8a` | Preliminary push workflow rev 3 and safety-critical list; Claude and Gemini evaluation logs; `stars_prox` UTF-8 print fix; `scf_graph.py`. Called "push 7" in `docs/debugging/2026-12-04/README.md`. That record: no firmware change vs `436634e8`; benched at 20:57 on branch `grok/item3-restack-v7`, then fast-forwarded to main. | PASS 2026-12-04 20:57. Roles: vehicle and station only (no radio-link line). Vehicle 2/2, station 4/4. Images `flight-c6525f8a`. Range 7 commits. Bench key `997e4a52dae5`, firmware tree `8301e834ba90`. |
| 2026-12-04 21:05 | `99b5d592` | `99b5d592` | Debugging record 2026-12-04, station AO_Telemetry queue overflow hang. | No `rc-bench` note. Docs only. |
| 2026-12-04 21:07 | `30135f4b` | `30135f4b` | Debugging record 2026-12-04, warm reboot note and set-aside follow-ups. | No `rc-bench` note. Docs only. |
| 2026-12-04 21:25 | `c17cd146` | `c17cd146` | q-menu I2C quiesce/park (`k`/`u`) compiled only under `ROCKETCHIP_DEV_MODE`; list notes for unused entries. | PASS 2026-12-04 21:25. Roles: vehicle and station only (no radio-link line). Vehicle 2/2, station 4/4. Images `flight-c17cd146`. Bench key `a72bc9f777cc`, firmware tree `04454398190b`. |
| 2026-12-04 23:08 | `a17f61de` | `a17f61de` | Hail value is always the boot default; tell hail from COMM_CHANGE by state (hop back to the default completes). | PASS 2026-12-04 23:07. Vehicle 2/2, station 4/4, radio link 12/12. Images `flight-a17f61de`. Bench key `60e88699f0bb`, firmware tree `cfa714cbc426`. |
| 2026-12-04 23:20 | `a1f64cfc` | `a1f64cfc` | Token-pass limit handling: caller E83 retunes to hail and re-hails; responder PA4. | PASS 2026-12-04 23:19. Vehicle 2/2, station 4/4, radio link 12/12. Images `flight-a1f64cfc`. Bench key `716b0a9194cf`, firmware tree `9ecbd8848437`. |
| 2026-12-04 23:25 | `ce8cb179` | `ce8cb179` | PA5: invalid N(R) too small starts a new session. Called "push 9.3" in `docs/debugging/2026-12-04/README.md`. That record also notes a repeat of the open station hang on `flight-ce8cb179` after this bench, recovered by a probe reset; not treated as a new item 3 fault. | PASS 2026-12-04 23:24. Vehicle 2/2, station 4/4, radio link 12/12. Images `flight-ce8cb179`. Bench key `95c270c4da03`, firmware tree `32183e51d7b1`. |
| 2026-12-04 23:34 | `86ab084c` | `86ab084c` | R-38 Type 1 SPDU header and Format ID parse; PA6 post-boot wait; PA7 hail-in-S2 session start; book bit order. Called "push 9.4" in `docs/debugging/2026-12-04/README.md`. | PASS 2026-12-04 23:33. Vehicle 2/2, station 4/4, radio link 12/12. Images `flight-86ab084c`. Bench key `4ccd573ea65f`, firmware tree `4b5a61c7b77d`. Later step-back benches (diag5): 6/6 PASS at 12/12 (`docs/debugging/2026-12-05/README.md`). |
| 2026-12-05 00:24 | `592daaf7` | `012387e8`, `0acbe7bb`, `592daaf7` | Docs close-out (bench citations, R-38 dated status note, CG-2 function-length exception); deviation sweep vs `f1efc1b3`; CHANGELOG 2026-11-28-004 addendum and Starcom entries 2026-11-28-001 to -004. | No `rc-bench` note. `git diff` vs `86ab084c` is empty under `src`, `include`, `lib` and `CMakeLists.txt`. |
| 2026-12-05 00:38 | `57ad1e18` | `57ad1e18` | Phase 3.1 radio top edge (ModemSample seam, per-contact RX counters, phy_now, re-read after apply) and side-topic docs. | PASS 2026-12-05 00:37. Vehicle 2/2, station 4/4, radio link 12/12. Images `flight-57ad1e18`. Bench key `0dcc4b1f7067`, firmware tree `e37cdff06cc2`. This single gate run passed. Later benches found the hop fault (R-44): diag4 failed 4 of 8 valid benches; see `docs/debugging/2026-12-05/README.md`. |
| 2026-12-05 11:39 | `96ea9a1e` | `96ea9a1e` | Fix 3.1 lost RxDone: do not clear ValidHeader when RxDone is set (R-44, Option A). | PASS 2026-12-05 11:38. Vehicle 2/2, station 4/4, radio link 12/12. Images `flight-96ea9a1e`. Bench key `5f01d57901ae`, firmware tree `0eee1e5ea8bb`. Host tests 1394 at this fix, per the 2026-12-05 debugging record. Diagnostic benches diag10 (10/10) and diag11 (3/3 race benches) are in that record, not in this note. |
| 2026-12-05 11:43 | `d6baf8a0` | `d6baf8a0` | Phase 3.2 RFM95 register layer (read-back masks, LDRO, airtime, RegOcp, finish_tx). | PASS 2026-12-05 11:42. Vehicle 2/2, station 4/4, radio link 12/12. Images `flight-d6baf8a0`. Bench key `3c0893b531d4`, firmware tree `2039561ba639`. |
| 2026-12-05 11:46 | `23756ad0` | `23756ad0` | Phase 3.3 step 1: core seam and settings layer; chart decline falls back to core E47/E68; approved plan edits. | PASS 2026-12-05 11:45. Vehicle 2/2, station 4/4, radio link 12/12. Images `flight-23756ad0`. Bench key `cc5c892b0f05`, firmware tree `b9780bf84968`. Host tests 1418 at this tip, per the 2026-12-05 debugging record. |
| 2026-12-05 14:11 | `dfc6b995` | `dfc6b995` | Phase 3.3 step 2: remove the dead `ROCKETCHIP_RADIO_PERSIST` revert/persist block from AO_Radio; boot stays on the HC1 default until G6; plan and chart rows updated. Commit message: host ctest and flight cross-compile of both roles at the commit; no host-test count is in the message. | PASS 2026-12-05 12:32. Vehicle 2/2, station 4/4, radio link 12/12. Images `flight-dfc6b995`. Bench key `a3fb4bcd674d`, firmware tree `d959cac5b6d7`. The later push reused this note. |
| 2026-12-05 14:11 | `c5ea84e6` | `c5ea84e6` | Record of 2026-12-05 hop-fault debugging (R-44) and the clean-as-you-go whiteboard note. | No `rc-bench` note. `git diff` vs `dfc6b995` is empty under `src`, `include`, `lib` and `CMakeLists.txt`. Docs only. |

## First-parent commits after `9de6ddb0`

31 commits. Author date and committer date are America/Chicago.

| SHA | Author date | Committer date | Subject |
|---|---|---|---|
| `c5ea84e6` | 2026-12-05 13:30 | 2026-12-05 13:44 | docs: record 2026-12-05 hop fault debugging (R-44) and clean-as-you-go whiteboard note |
| `dfc6b995` | 2026-12-05 12:27 | 2026-12-05 12:27 | item 3: 3.3 step 2 |
| `23756ad0` | 2026-11-30 00:24 | 2026-12-05 11:29 | item 3: 3.3 step 1 |
| `d6baf8a0` | 2026-11-29 21:45 | 2026-12-05 11:29 | item 3: phase 3.2 RFM95 register layer |
| `96ea9a1e` | 2026-12-05 11:28 | 2026-12-05 11:28 | item 3: fix 3.1 lost RxDone |
| `57ad1e18` | 2026-11-29 19:54 | 2026-12-05 00:21 | item 3: phase 3.1 radio top edge |
| `592daaf7` | 2026-12-05 00:20 | 2026-12-05 00:20 | CHANGELOG: 2026-11-28-004 addendum and Starcom entries 2026-11-28-001 to -004 |
| `0acbe7bb` | 2026-11-29 02:01 | 2026-12-05 00:09 | docs: item 3 deviation sweep vs f1efc1b3 (2026-11-29) |
| `012387e8` | 2026-11-29 00:54 | 2026-12-04 22:59 | item 3: docs close-out |
| `86ab084c` | 2026-11-29 00:39 | 2026-12-04 22:59 | item 3: SPDU Type 1 header and Format ID parse (R-38), PA6, PA7, book bit order |
| `ce8cb179` | 2026-11-29 00:07 | 2026-12-04 22:59 | item 3: PA5 |
| `a1f64cfc` | 2026-11-29 00:04 | 2026-12-04 22:59 | item 3: token-pass limit handling |
| `a17f61de` | 2026-11-28 20:38 | 2026-12-04 22:59 | item 3: hail value is always the boot default |
| `c17cd146` | 2026-12-02 17:54 | 2026-12-04 21:17 | cli: q-menu I2C quiesce/park (k/u) DEV_MODE only |
| `30135f4b` | 2026-12-04 21:06 | 2026-12-04 21:06 | docs: debugging record 2026-12-04, warm reboot note |
| `99b5d592` | 2026-12-04 21:04 | 2026-12-04 21:04 | docs: debugging record 2026-12-04, station hang |
| `c6525f8a` | 2026-12-02 17:49 | 2026-12-04 10:25 | audit: scf_graph.py |
| `9c977102` | 2026-12-02 17:39 | 2026-12-04 10:20 | docs: scf_graph script evaluation entry (Gemini) |
| `097bfcdc` | 2026-12-02 17:33 | 2026-12-04 10:18 | tools/stars_prox: print UTF-8 |
| `3816987c` | 2026-12-02 17:26 | 2026-12-04 10:18 | docs: scf_graph script evaluation log (Claude) |
| `784c4a33` | 2026-12-02 02:10 | 2026-12-04 10:17 | docs: safety-critical list and push gate evaluation entry (Gemini) |
| `abb6b9e9` | 2026-12-01 23:49 | 2026-12-04 10:16 | docs: safety-critical list and push gate evaluation log (Claude) |
| `2c0873c7` | 2026-12-01 09:41 | 2026-12-04 10:16 | gate: preliminary push workflow rev 3 and safety-critical list |
| `436634e8` | 2026-11-28 20:25 | 2026-12-04 00:27 | item 3: the hailing channel and rate are the boot default (ruling HC1) |
| `5e5d3d10` | 2026-11-28 19:35 | 2026-12-04 00:21 | item 3: choice-point experiment reports generated function lengths |
| `2e606fae` | 2026-11-28 19:25 | 2026-12-03 23:57 | item 3: Duke's rulings 2026-11-28 as a dated addendum; choice-point experiment |
| `3dec9336` | 2026-11-28 16:27 | 2026-12-03 23:34 | item 3: Council B |
| `19d16f31` | 2026-11-28 16:04 | 2026-12-03 22:00 | item 3: wire local COMM_CHANGE through the generated Prox machine |
| `a27273fd` | 2026-12-03 20:44 | 2026-12-03 20:44 | starcom_adapt: size MAC lead-in for the peer TX-to-RX turnaround (R-40) |
| `3000544a` | 2026-11-28 16:03 | 2026-12-03 18:42 | item 3: STARS tool chain, generated Prox half-duplex machine |
| `53e6d00b` | 2026-11-28 15:56 | 2026-12-03 18:42 | docs: item 3 route plan 2026-11-28 |

## Unconfirmed or incomplete in the sources

- The `origin/main` reflog used here is from one checkout on Nathan's PC. There is no fetch entry in this range, only "update by push". A push made from another computer would not appear as a separate tip if this checkout never fetched that intermediate tip.
- `refs/notes/rc-bench` is local. The 2026-12-05 debugging record already marks that as unconfirmed against the remote.
- No host-test count is recorded for `dfc6b995` (3.3 step 2).
- `docs/PROBLEM_REPORTS.md` showed R-38 as open and "DEFER to FSK planning" at `c5ea84e6`, although `012387e8` adds a dated status note and CHANGELOG `2026-11-28-002` describes the fix. The commit that adds this file sets the row to `verified` and `REMEDIATE`. `012387e8` and `starcom/docs/PRIOR_ART.md` say "closed"; the row stays `verified` until the audit-suite regression runs.
- No R-40 row is present in `docs/PROBLEM_REPORTS.md` on `origin/main`.
- The chip-level reason that a ValidHeader write drops RxDone remains unconfirmed (`docs/debugging/2026-12-05/README.md`).
