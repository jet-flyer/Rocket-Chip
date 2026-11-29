# Item 3 deviation sweep, 211.0-B-6 Tables 6-10 / 6-11 vs f1efc1b3 (2026-11-29)

- **Date:** 2026-11-29, America/Chicago.
- **Base:** branch `grok/item3-step34`, HEAD `f1efc1b3`, source unchanged. Only the host test file `test/test_starcom_comm_change.cpp` was extended, in a scratch worktree, to run the lost-frame cases. That harness and the unfinished fix patches are not in this commit.
- **Book rows:** cited from `docs/plans/prox_half_duplex/book_tables.md`. "Ours" means the behavior is not a book row.
- **Why:** Nathan's call was to sweep every deviation before any fix to the hop-10/11 bench stall. Duke marked the sweep against 211.0-B-6. This file records the sweep, Duke's marking, the lost-frame results, the fix order, and where each group goes in the item 3 plan (`ITEMS_3_4_RADIO_STATES_AND_BYTE_PUMP_PLAN_2026-11-28.md`, section 8). It changes no earlier plan file.
- **Names:** groups G1 to G7 below are the root causes in the sweep tables.

---

## Duke's marking (211.0-B-6), per group

| Group | What | Duke's mark | Plan phase |
|---|---|---|---|
| **G1** | The adapter restarts the session on every radio settings change | **Our addition. Remove it.** Table 6-11 keeps the session: E63/E64 set RX, E68 sets TX, E69 goes to S51. The counter resets go against E83/E85 "Utilize (do not reset) FARM-P/FOP-P". FOP-P and FARM-P reset only at session startup (7.2.3.3 note 1, 7.3.1). Deviation 2 covers a one-end reboot only. | **3.3** |
| **G2** | S2 reached off the hail settings, with no exit | **Book behavior.** E85 does not retune, and S2 leaves only on E30 or a local directive. Once G1 is fixed, only E85 can reach it, and E85 never fires in flight. A fix would be the project PA8 responder half. Do it last, and only if the reruns still show the stall. | Last, PA8 only if still stuck |
| **G3** | Hail_Lifetime is 0 | **Allowed** (DLL-157, 6.2.4.14, locally defined). The two expiry-path bugs (c9, c10) are defects against 4.2.2.5.3 and 4.2.2.5.5 / Annex D. Fix them before Hail_Lifetime is set nonzero. | Standalone bugs, scheduled with 3.3 unless they block 3.1/3.2 |
| **G4** | Synch_Timeout is 0 | **Allowed** (7.2.3.1.3). PA5 and PA7 stand in. Resync_Waiting_Period and Resync_Lifetime are Mandatory (DLL-179, DLL-176) and not wired: a PICS gap, noted, out of scope. Persistence_Wait_Time is Table 6-8, full duplex only, so N/A. | Out of scope (PICS gap noted) |
| **G5** | The COMM_CHANGE handshake shape | **Our addition.** The book's E69 does not touch Y and has no echo. The Comm_Change_Response is any valid frame received on the new RX settings (E68, 6.2.4.8). The split RX/TX retune is the book's mechanism. Comm_Change_Waiting_Period (6.2.4.7, DLL-156) is a known gap. If the echo is kept, PA1/PC1 must still cover a lost echo. | **3.3** (with G1) |
| **G6** | Radio retunes outside Prox-1 | **Our addition.** SET_RADIO_CONFIG should go through the local COMM_CHANGE directive (E62/E63). A persisted boot preset that differs from the hail default violates 6.2.4.15 and HC1. | **3.3** |
| **G7** | The first `macTick` after `macInit` takes the whole uptime as dt | **Implementation bug.** | Standalone bug, scheduled with 3.3 unless it blocks 3.1/3.2 |
| — | Reconnect_Wait_Duration | No Annex C entry. Skipping S80 is Deviation 1. | — |

### Fix order (Duke)

1. G1 + G5 together (phase 3.3).
2. The G3 expiry-path bugs (c9, c10), before any nonzero Hail_Lifetime.
3. G6 (phase 3.3).
4. G2 (PA8 responder half), only if the reruns are still stuck.

Phases run in order: 3.1, then 3.2, then 3.3 (Nathan). The fixes for G1, G5 and G6 are 3.3 work, so they wait. The G3 and G7 bugs do not block 3.1 or 3.2: neither phase loads a MAC timer before the first tick or sets Hail_Lifetime. So they go with 3.3.

### Are 3.1's four controls a prerequisite for G5?

**Partly. They are the hook, but not the split retune itself.**

- The four 211.1-B-4 §3.2 controls are MODE, DUPLEX, TRANSMIT and MODULATION. Tables 3-2 and 3-3 use them only to turn the transmitter and receiver on and off. They carry no frequency or rate.
- The settings come from the SET TRANSMITTER PARAMETERS and SET RECEIVER PARAMETERS directives (211.1-B-4 §3.2.1.2). Those directives are what E63/E64 (RX) and E68 (TX) apply. That is the split retune G5 needs.
- The SX1276 holds one modem setting for both directions. So separate RX and TX settings must be held above the chip and loaded at each half-duplex turnaround, when TRANSMIT goes on or off (Table 3-3: half duplex, TRANSMIT on means receiver off).
- So 3.1's TRANSMIT control is where a split setting would be loaded. 3.1 is needed first, but it is not enough on its own.
- **Open:** no phase in the plan names the separate RX and TX settings store. It fits 3.3 with G5, or 3.2 as a driver-layer item. Nathan and Duke should place it before 3.3 starts.

---

## Sweep tables

### Summary by shared root cause

| # | Root cause | Items | Stuck cases in (d) |
|---|---|---|---|
| **G1** | **The adapter restarts the whole session on every radio PHY change** (`AO_Telemetry_on_radio_phy_applied` → `boot_starcom_session`). No book row does this. It turns E69/E68, E83, PA1 and PA4 into "new session in S2 / S11 on whatever preset the radio is on now". | a1-a6, a8, c1, c2, c3, c7 | COMM_CHANGE 5/160; bench sequence; re-hail after a lost echo 48/80 (the same 3 split rows); post-hop hail 2/80 |
| **G2** | **S2 can be entered off the hail settings, and S2 has no exit** (the book has no S2 timer, per Duke, so this is a gap, not a disabled timer). Our code enters S2 off the hail settings via G1 (E29 after a restart); the book does it via E85 (no retune). | a3, a11, c4 | E85-on-500, 1/1 (forced short CARRIER_LOSS_TIMER) |
| **G3** | **The caller hails forever**: Hail_Lifetime = 0, and the expiry path is broken if it is ever set. | b1, c9, c10 | none on its own. It is the other half of every G1/G2 stuck case: the station hails on 250 forever. |
| **G4** | **COP-P recovery without Synch_Timeout**: the book's resync (SE4) is disabled, so new-session detection was added three ways (PA5, PA7, and the G1 restart). | b2, a9, a10, c11 | none |
| **G5** | **The COMM_CHANGE handshake has a project shape**: echo, echo gate, retune timing, PA1, PA2, PC1/PC2. | c5, c6, c7, c8, b3, b4 | contributes to class A (the echo is the frame whose loss splits the ends) |
| **G6** | **Radio retunes outside Prox / the MAC** (SET_RADIO_CONFIG, the symmetric revert watchdog, flash boot seed, TX-fail re-init). | a12-a16 | not exercised by the harness |
| **G7** | **A latent MAC timing bug**: the first `macTick` after `macInit` takes the whole uptime as dt. | c12 | none today (it only bites a timer loaded before the first tick, e.g. a nonzero Hail_Lifetime) |

Evidence that G1 is the main lever (from the unfinished layer, not a fix proposal): with only the restart removed, so the session is kept on a PHY apply and E83/PA4/PA1 take their own rows, the same harness gave COMM_CHANGE 0/160 stuck, re-hail 0/80, and the bench sequence recovering at hop 11. The E85-on-500 case was still stuck (G2).

---

### (a) Every session restart, radio retune, and MAC/COP-P re-init

| # | file:line (f1efc1b3) | Trigger | What it does | Book row or ours |
|---|---|---|---|---|
| a1 | `src/active_objects/ao_telemetry.cpp:1408-1415` `AO_Telemetry_on_radio_phy_applied` | any BW/SF/CR change from a2/a3 | clears hop flags, then `boot_starcom_session` (a4): **full MAC + COP-P re-init, new session** | **Ours.** Table 6-11 E69 (S60/S61→S51, load CVB, NEED_PLCW) and E68 (S61 Y=3→S60, set TX from CVB) keep the session. No row restarts on a PHY change. **G1** |
| a2 | `src/active_objects/ao_radio.cpp:954-976` `AO_Radio_apply_config_now` | adapter calls (a5-a8) | retunes now (or defers while TX); if `phy_changed` → a1 | retune = book action of E68/E69/E83 (and PA1/PA4); the a1 call is **ours** (comment 971-972: added so the peer's post-apply hail is not read as E69) |
| a3 | `src/active_objects/ao_radio.cpp:405-434` `ao_radio_commit_pending_config` | SET_RADIO_CONFIG pending apply (a12, a13) | retunes; if `phy_changed` → a1 | **Ours** (IVP SET_RADIO_CONFIG, not Prox-1) |
| a4 | `ao_telemetry.cpp:1391-1397` `boot_starcom_session` → `byte_pump.cpp:484-517` `pump_init` (`coppInit` 508, `macInit` 511, hail_cv := HC1) → `byte_pump.cpp:879-889` `pump_start_session` (`macSetMode inactive` = E28/E61 to S1, `coppReset`, `macSetMode connecting_l/t`) | a1 | caller: S1→S11 (E31, fresh hail); responder: S1→S2 (E29) | E28/E61 + E29/E31 are book rows, but only for a **local SET MODE directive**. Reaching them from a PHY change is **ours (G1)**. COP-P reset vs "Utilize (do not reset) FARM-P/FOP-P" in E83/E85 (CONFORMANCE "Token pass limit" deviations 1-2). |
| a5 | `ao_telemetry.cpp:462-475` `starcom_back_to_hail` on `token_pass_limit` | MAC E83 (caller) / PA4 (responder) | `pump_cancel_comm_change`, retune to HC1 (a2) → **restart if not already on 250 air** | retune = **E83** "reconfigure caller's transceiver back to initial Hail settings" (book_tables l.69) / PA4 (project, Duke 11-28). The restart skips S80 / Reconnect_Wait / **E84** (caller) and resets COP-P. **G1** |
| a6 | same, on `comm_change_revert` | MAC PA1 (no E68 inside Comm_Change_Lifetime) | retune to HC1 → restart | **PA1** project addition (book_tables l.138: book gives only abort + notify, 4.2.2.5.4-5). Restart **ours (G1)** |
| a7 | `ao_telemetry.cpp:494-498` on `hail_fail` | Hail_Lifetime expiry (never today, b1) | `pump_start_session` on the **current** preset, no retune | **Ours.** 4.2.2.5.4-5: abort + notify only. |
| a8 | `ao_telemetry.cpp:510-517` (station, E68 seen with matching echo) and `518-524` (vehicle, after E69, at the first receive-not-transmit) | COMM_CHANGE | `AO_Radio_apply_config_now(pending)` → a1 restart | retune: book E64 (RX from CVB at S50 entry) + **E68** (TX from CVB). Our timing differs (c7). Restart **ours (G1)** |
| a9 | `starcom/src/ccsds/mac.cpp:868-883` E30 | hail heard in S2 | `coppStartSession` (FARM-P RE0, FOP-P SE0) | E30 is a book row (l.48); the COP-P reset is **PA7** (project, Duke 11-28) |
| a10 | `starcom/src/ccsds/copp.cpp:240-255` | PLCW N(R) < NN(R) with Synch_Timeout 0 | `coppStartSession` | **PA5** (project). Book: SE4 resync (7.2.3), disabled by b2 |
| a11 | `mac.cpp:368-376` E85 | responder CARRIER_LOSS_TIMER in S60 | S60→S2, TRANSMIT off, **no retune** | **Book E85** (l.71). Leaves the responder in S2 on the current preset (G2) |
| a12 | `mac.cpp:541-561` `onTokenPassLimit` | Maximum_Failed_Token_Passes in S50 | caller: **E83** → S80 (WT=Reconnect_Wait, TX off, notify); responder: **PA4** → S2; both N9 (Y:=0, CVB clear) | E83 book (l.69); PA4/N9 project |
| a13 | `mac.cpp:443-457` E84 | WT expires in S80 | S80→S11, re-hail | **Book E84** (l.70). Bypassed by a5 whenever E83's retune is a PHY change |
| a14 | `mac.cpp:844-858` `macOnHailReceived` pre-step | hail heard by an active responder outside S2 | forces S2, then E30 | **Ours** ("Project step, not E85 or E82"). The adapter only calls it in S2 (`byte_pump.cpp:311-312`), so it is reachable only from other callers |
| a15 | `byte_pump.cpp:813-817` `pump_tick` | PA6 post-boot wait over | `pump_start_session` caller → E31 hail | E31 book; the wait is **PA6** (project) |
| a16 | `byte_pump.cpp:865-877` / `ao_telemetry.cpp:1401-1406` power-on | boot | MAC to S1, coppReset, post-boot wait (station); responder straight to S2 | E29/E31 book; wait PA6 |
| a17 | `byte_pump.cpp:766-776` `pump_cancel_comm_change` | `comm_change_failed`, E83/PA4 | clears hop flags, reloads hail_cv from `pump_hail_catalog_idx` | ours (R-37 hop bookkeeping) |
| a18 | `ao_telemetry.cpp:772` (vehicle) / `963` (station, on the SET ACK) | ground SET_RADIO_CONFIG command | `AO_Radio_set_pending_config` → a3 → restart | **Ours (G6)**: a two-ended PHY change outside COMM_CHANGE (the book's only way is Table 6-11) |
| a19 | `ao_radio.cpp:457-476`, `753-781` symmetric revert | `ROCKETCHIP_RADIO_PERSIST` builds only: no RX in N TXes after a SET | retunes to `prev_config` **without calling a1**: the MAC/pump are not told | **Ours (G6)**. Off unless PERSIST is defined (not set in CMake) |
| a20 | `ao_radio.cpp:626-640` boot seed | PERSIST builds: config from flash | the radio may boot **off HC1** | **Ours (G6)**; conflicts with HC1 (hail = boot default). Off by default |
| a21 | `ao_radio.cpp:298-307` | ≥ kTxFailReinitThresh TX failures | `rfm95w_init` + re-apply the same config | ours, hardware only: no PHY change, no MAC effect |
| a22 | `ao_radio.cpp:905-921` `AO_Radio_restore_lora_rx` | `ROCKETCHIP_DEV_MODE` only | chip re-init, same config | ours, dev only |
| a23 | `src/cli/cli_actions.cpp:139-170` `catalog_nav_next` (`n` key) | operator | `AO_Telemetry_request_comm_change(radio_config_next_fit(own preset))` | **Book E62/E63** (Local COMM_CHANGE Directive). The preset order is ours (a 5-row cycle). No other CLI key retunes the radio or restarts the session (checked: `src/cli/*`) |

### (b) Book timers/parameters set to 0, disabled, or never wired

Per Duke: Table 6-10 has **no timer in S2** (E30 is the only exit besides local MODE directives), so the missing S2 exit is **not** a disabled book timer. It is listed under G2/c4.

| # | Parameter (book) | Our value / where | What the book uses it for | Status |
|---|---|---|---|---|
| b1 | **Hail_Lifetime** (6.2.4.14, M, PICS DLL-157) | **0** = never, `byte_pump.cpp:124` | bounds the Hail activity (MODE connecting-T); on expiry abort + notify (4.2.2.5.4-5) | **disabled**. Expiry path untested and buggy (c9, c10). **G3** |
| b2 | **Synch_Timeout** (7.2.2, M, DLL-182) | **0** = SYNCH_TIMER never expires, `byte_pump.cpp:503` | FOP-P resync trigger (SE4) after lost sync | **disabled**; replaced by PA5/PA7/G1. **G4** |
| b3 | Comm_Change_Lifetime (6.2.4.10) | **2 repeats**, `prox_config.h:27` (OPEN Nathan value) | aborts a COMM_CHANGE with no E68 | wired (PA1 / comm_change_failed) |
| b4 | Comm_Change_Waiting_Period (6.2.4.7, M) | **not implemented** (CONFORMANCE gap list) | the wait before the new settings are used | never wired |
| b5 | Reconnect_Wait_Duration (E83/E84) | `drop_carrier_duration` = **20 ms**, `byte_pump.h:44`, `byte_pump.cpp:125` (mac.h:123: "tables also say Reconnect_Wait_Duration") | the S80 wait before E84 re-hails | wired, but **bypassed** whenever the E83 retune is a PHY change (a5) |
| b6 | CARRIER_LOSS_TIMER (E85) | responder `w.carrier_loss` = Send_Duration + contact tail, `byte_pump.cpp:97,128` | responder S60→S2 | wired; with these windows E48 (Receive_Duration) always comes first, so E85 does not happen in flight; the harness forces 100 ms to reach it |
| b7 | Maximum_Failed_Token_Passes (Annex C, Optional) | **4**, `byte_pump.h:50` | E83 trigger | wired (PA4 copies it for the responder) |
| b8 | Persistence_Wait_Time (6.4.2, Table 6-8 E18, M) | **0**, MacMib default (`mac.h:125`), not set | full-duplex/Table 6-8 wait | not wired (no half-duplex use) |
| b9 | Resync_Waiting_Period / Resync_Lifetime (7.2.3.2, M) | **0**, `mac.h:129-130`, not set | MAC resync repeat / abort | not wired (code present, no test) |
| b10 | Hail_Wait_Duration | nav period + 20 ms, `byte_pump.cpp:123` | S36→S11 re-hail (E36) | wired |
| b11 | Transmission_Window (7.2.3.3 note 4) | 4, `byte_pump.cpp:502` | FOP-P window | wired |
| b12 | Hailing_Channel / Hailing_Data_Rate (6.2.4.15-16) | HC1 = boot default row 2 (250/10), `prox_config.h` | the initial Hail settings E83 returns to | wired; but the adapter hails on **other** settings after every restart (G1) and the hail value still names 250/10 (c3) |

### (c) Other departures from a book row

| # | Where | Book | Ours | Root |
|---|---|---|---|---|
| c1 | a1/a4 after E69 at the responder | E69 → S51, the session continues | the responder applies the new PHY and **restarts into S2 (E29)** on the new preset | G1 |
| c2 | a1/a4 after E68 at the caller | E68 → S60 Y=0, the session continues | the caller **restarts and hails (E31)** on the new preset | G1 |
| c3 | after c2 the caller hails on the new preset with a hail value that names **250/10** (HC1); the responder, if its first reply is lost and it reaches S60/S61, reads the repeated hail as **E69** to 250/10 | the book's hail is on the hailing channel | class B stuck case | G1 (+ HC1 reading) |
| c4 | S2 off the hail settings: via c1 (ours) or E85 (book) | S2 waits for a hail on its current settings; no timer | nothing returns it to the hail settings | G2 |
| c5 | `mac.cpp:1177-1188` E69 sets **Y=2** + persistence | E69: load CVB, NEED_PLCW only | the responder **echoes** the COMM_CHANGE (CONFORMANCE "COMM_CHANGE echo") | G5 |
| c6 | `byte_pump.cpp:329-336` echo gate | any valid frame in S61 at Y=3 is **E68** | only an echo with the requested catalog confirms; other frames lead to `halfExpiredS52` Y=3 repeat (`mac.cpp:583-591`, "project case, not a table 6-11 row") | G5 |
| c7 | `ao_telemetry.cpp:481-524` retune timing | E63/E64: **RX** from CVB at S50 entry; E68: **TX** from CVB. Responder E69: CVB loaded, then E64/E68 on its side | the caller only arms on `comm_change_apply_rx` and retunes **TX+RX together** after the echo; the responder retunes both at its first receive after E69 | G5 |
| c8 | PA1 (`mac.cpp:506-514`), PA2, PC1, PC2 | see book_tables l.81-86, 138-141 | project rows/guards already ruled by Duke | G5 (ruled) |
| c9 | `mac.cpp:316-325` `macTickHail` | Hail_Lifetime runs only while the hail runs | (i) `hail_life_left` is never stopped when the hail succeeds (E9/E37), so a nonzero value would abort a live session; (ii) `enterS1(m, now, true)` raises `end_session` after `hail_fail`, overwriting it | G3 (latent) |
| c10 | a7 `hail_fail` handler | abort + notify | restarts on the current preset with no retune | G3 |
| c11 | COP-P on E83/E85 | "Utilize (do not reset) FARM-P/FOP-P" | reset by the G1 restart; PA7 resets at every E30 | G4/G1 |
| c12 | `mac.cpp` `macTick` (dt = now − last_now; `macInit` leaves last_now 0) | n/a | the first tick after a re-init sees dt = uptime; any timer loaded before it expires at once (found while testing a nonzero Hail_Lifetime) | G7 |
| c13 | `byte_pump.cpp:295-323` classify_directive | E69 only in S60/S61 | directives in S50-S52 are dropped and counted (consistent with the book); in S2 they are the hail (E30); a hail sender ignores them | book-consistent, listed for completeness |
| c14 | `mac.cpp:946-954` E34 | E34 | clears the MAC queue so the hail SPDUs are not re-sent in data services (else the peer reads E69) | ours, a guard against c3-style misreads |

### (d) Lost-frame host harness on UNCHANGED f1efc1b3

Harness: `test/test_starcom_comm_change.cpp` (harness patch kept outside the repo). It models the radio's PHY compare (BW/SF/CR; 250/5 = 250/10 on air) and loses the k-th frame of one end. A case is **stuck** if within 60 s both ends are not active on one air setting with one sequence-controlled command acknowledged. All 5 fitting rows (250/10, 500/10, 125/2, 250/5, 125/5) and both directions.

| Handshake | Test | Runs | Stuck | Traces to |
|---|---|---|---|---|
| First hail at power-on (250/10) | `SingleLossInFirstHailRecovers` | 24 | **0** | none |
| Token pass / data services, settled session, no hop | `SingleLossInSteadySessionRecovers` | 240 | **0** | none (E48/E50/PA4/E83 heal on the same preset) |
| COMM_CHANGE (press to +16 frames) | `SingleLossEveryHandshakeFrameRecovers` | 160 | **5** | see below |
| Post-hop hail (station hails on the new preset after the restart) | `SingleLossInPostHopHailRecovers` | 80 | **2** | class B |
| Re-hail after E83 (vehicle reboot, station E83 → re-hail) | `SingleLossInReHailAfterE83Recovers` | 80 | **0** | none |
| Re-hail after a lost echo | `SingleLossInReHailRecovers` | 80 | **48** | all 48 = the lost echo alone on 500/10, 125/2, 125/5 (class A); the re-hail loss is irrelevant. 32/32 on the 250 rows pass |
| Bench sequence (hops 10 and 11 echo lost) | `BenchSequenceRecovers` | 1 | **stuck** from hop 11 (vehicle 500 S2, station 250 S36), as on the bench | class A |
| Not a frame loss: E85 on 500/10, station dies and powers on | `StationDiesOn500WhileVehicleInS60E85Relocks` | 1 | **stuck** (vehicle 500 S2 after E85, station 250 hailing) | G2 via book E85 (a11, c4) + G3 |

Stuck COMM_CHANGE cases (lost frame = vehicle frame # after the press):

| From→to | Lost | End state | Class | Trace |
|---|---|---|---|---|
| 250/10→500/10 | veh #8 (echo) | stn 250 S13 hailing (PA1 revert, then E83); veh 500 **S2** | A | c1 (a1 restart into S2 on 500) + c4 + PA1/a6 station back to 250 + b1 (hails forever) |
| 500/10→125/2 | veh #8 (echo) | stn 250 S36; veh 125 **S2** | A | same |
| 500/10→125/2 | veh #9 (first reply to the post-hop hail) | stn 125 S36 hailing; veh **250** S2 | B | c2 + c3: the repeated hail (names 250/10) read as E69 by the vehicle, which hops itself to 250 → restart into S2 |
| 250/5→125/5 | veh #10 (echo) | stn 250 S14; veh 125 S2 | A | as the first row |
| 250/5→125/5 | veh #11 (first reply to the post-hop hail) | stn 125 S36; veh 250 S2 | B | as class B above |

Post-hop hail stuck (2/80): 500/10→125/2 and 250/5→125/5, vehicle frame #0 lost. Class B, the same trace.

No E85 or PA4 fired in any frame-loss stuck case. Lost **station** frames never stick: the station repeats inside Comm_Change_Lifetime or reverts with the vehicle still on the old preset.

Full host ctest on f1efc1b3 + this harness: 1350 tests, 1345 pass; the 5 failures are the stuck-case tests above, by design. The remaining tests, including `LostEchoSplitsPresets` (which pins the split), pass unchanged. `starcom.unit` was not re-run for the sweep: no starcom source changed.

---

### Unfinished fix work (kept outside the repo, not applied)

- `UNFINISHED_L1_no_restart.patch`: drops the restart in a1 and models it in the harness (on top of the harness at `L0_harness_vs_f1efc1b3.patch`). Gave 0/160, 0/80, and bench recovery. It changes three existing tests: SendIsRecorded (timing), StationRebootOn250AfterHopBackMatchesCounters (replaced by a power-on variant, since it pinned the restart's COP-P reset), and BenchSequence expectations.
- `UNFINISHED_L1b_lostecho_test_PENDING_NATHAN.patch`: LostEchoSplitsPresets → LostEchoRecovers.
- `UNFINISHED_L2_pa8_on_top_of_L1b.patch`: PA8 responder Hail_Wait_Limit (2 post-boot waits = 17.71 s), the E85-on-500 test, a PA8 timing test, and starcom.unit tests (starcom.unit not yet run).
- `UNFINISHED_all_layers_vs_f1efc1b3.patch`: L0+L1+L1b+L2 combined.
- `UNFINISHED_first_pa8_hc2_attempt_vs_f1efc1b3.patch`: the first attempt with the restart kept (PA8 + Hail_Lifetime 8855 ms + HC2 + the c12 anchor).