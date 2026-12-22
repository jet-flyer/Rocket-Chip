# CCSDS LED and notification bridge plan review

- **Date:** 2026-12-21
- **Scope:** `docs/plans/active/CCSDS_LED_NOTIFY_BRIDGE_PLAN_2026-12-21.md` (uncommitted on disk, SHA-256 prefix `3e67110f6c8c`), checked against the code at `main` `f757501d`, `scripts/ci/firmware_paths.txt`, and `docs/hardware/datasheets/SX1276-datasheet.pdf` (Rev. 4, Table 8 p. 16, Table 10 p. 20).
- **File status:** open for more reviews. Nathan asked (2026-12-21) that this review use the same form as `docs/reports/2026-12-12_item4-plan-review.md`. Other reviewers add their reports to this file, so that the findings can be compared and the fixes applied in one place. This is an exception to the "frozen once written" rule in `docs/reports/README.md`. For the same reason the file name has no author (an exception to the `YYYY-MM-DD_<author>_<topic>.md` rule). Each reviewer adds a dated section with their name. Do not edit the section of another reviewer. Record decisions in the Disposition table at the end.

Labels: **[F]** fact (code, register, datasheet or book read). **[I]** inference (not measured or not verified).

---

## Review 1: Claude (Opus 5.5, Antigravity), 2026-12-21

### Major: decide before implementation

**C-M1. The plan does not use the link-health state machine that exists. It adds a second classifier.**
- [F] `src/safety/rf_link_health.h:26-31` has `LinkState` (`kAcq`, `kTentative`, `kTrack`, `kTrackDegraded`). `AO_RfManager` runs it from the MAC (`rf_mac_link_step`, lines 278-309). It posts `vehicle_lost` / `vehicle_found` to `AO_Notify`. The plan does not name this machine.
- [F] The `ao_rf_manager.cpp` tick comment says "link-loss owned by Prox-1 MAC". The loss reasons are Annex D events: `kTokenPassLimit` (E83/PA4), `kCarrierLossTimer` (E85, DLL-194), `kSessionLeft` (DLL-195) (`rf_link_health.h:244-250`).
- [F] Plan §4.1 `kLinkLost` uses its own timer: `rx_age_ms >= hold_ms`. This is a dwell that the book does not name. `AGENTS.md` (CCSDS Blue Books first) forbids this when the book names the event.
- [F] Plan §4.3 grades LQ at 80 / 50 with ±5 % hysteresis. `LinkState` uses a Schmitt pair at 55 / 65 (`kRfTrackToDegradedLqPct`, `kRfDegradedToTrackLqPct`, lines 39-40).
- [I] At LQ 60 % the LED shows yellow while `LinkState` is `kTrack`. After a loss, the red LED and `vehicle_lost` can disagree.
- [I] The plan states map onto the states that exist: `kActiveUnsynced` ≈ `kTentative`, `kActiveSynced` ≈ `kTrack`, marginal ≈ `kTrackDegraded`, lost = `kAcq` after a track.
- **Fix:** derive `LinkNotifyKind` and the LQ part of `SignalGrade` from `LinkState` and the MAC loss reasons. Remove the RX-age dwell and the second LQ threshold set.

**C-M2. The RSSI margin scale does not work on LoRa below the noise floor.**
- [F] The LoRa driver stores `last_rssi = -157 + PktRssiValue` (`src/drivers/sx1276_lora.cpp:22`, `:386`). It applies no SNR correction when the packet SNR is negative.
- [I] LoRa packet RSSI stops at about the noise floor (about −117 dBm at BW125 with a 6 dB noise figure). LoRa decodes below that level.
- [I] Result with the plan's 40 dB scale: SF7/BW125 (−123 dBm) never reads below about +6 dB margin (15 %). SF12/BW125 (−136 dBm) never reads below about +19 dB (47 %). That is `kNominal` green until the link drops. The range-cliff warning in §4.3 then does not work on LoRa.
- [F] `StarcomLinkStatus` already carries `last_rx_snr` (`src/active_objects/ao_telemetry.h`).
- **Fix:** on LoRa, compute the margin from SNR against the SNR limit for each SF. Or apply the negative-SNR RSSI correction first. Keep the RSSI margin for FSK.

**C-M3. The safety classification in §6 is not complete.**
- [F] These files are in `[isolate:safety-critical]` in `scripts/ci/firmware_paths.txt`. The §6 push note does not list them: `ao_telemetry.{h,cpp}` (lines 249, 257), `ao_radio.{h,cpp}` (457, 465), `ao_rf_manager.{h,cpp}` (463-464), `rf_link_health.h` (462), `notify_resolver.h` (321), `notify_intents.h` (327).
- [F] `src/starcom_adapt/` and `src/active_objects/ao_radio*` are also in `[isolate:radio-adapter]` (lines 687-696). The plan does not say this.
- [F] The plan sets `link_notify.h` and `rf_signal_scale.h` to `[not-safety-critical]`. The `[not-safety-critical]` comment (line 657-659) admits only helpers that "only animate or name patterns". Files that "dispatch, decode or compute the ARM indication (cause c of H3)" are Tier 2.
- [F] Plan §5 says `kActiveUnsynced` means "do not ARM yet".
- [I] The new helper then computes part of an ARM-related indication.
- **Fix:** decide the tier of the two new files with `standards/SAFETY_CRITICAL_FILES.md`. Add hazard and tier rows. Correct the §6 file list.

### Medium

**C-D1. `kStrong` cannot occur. The grade count is wrong.**
- [F] §4.3: the LQ scale stops at `kNominal`. The result is the worse of the two grades. So the result is never `kStrong`.
- [F] §3.2 says "5 grades". §4.3 lists 4.
- [F] `kStrong` and `kNominal` are both green in §5. The split shows nothing to the operator.
- **Fix:** remove `kStrong`, or give it a meaning that the display shows.

**C-D2. The hysteresis does not work as written.**
- [F] `kRfLqWindowSize = 10` (`rf_link_health.h:75`). LQ moves in 10 % steps. ±5 % hysteresis on LQ does nothing.
- [I] One combined `prev_grade` does not record which metric set the grade. It cannot apply hysteresis to two metrics.
- **Fix:** keep one previous grade for each metric, or use the `LinkState` Schmitt pair for LQ (see C-M1).

**C-D3. Red gets more meanings, not fewer.**
- [F] §1 item 2 says that `NoSignal` "overloads red". The plan adds more red states.
- [F] §5: `kActiveSynced` + `kCritical` is solid red below +10 dB margin. The link still works in that state.
- [I] With the §4.3 thresholds, a normal flight at range shows solid red for much of the flight.
- [F] §2 says red 3-5 Hz flash means emergency. §5 gives `kLinkLost` a red 5 Hz flash.
- [F] `rx_ok_count` counts for the whole session (`StarcomLinkStatus`). After a normal landing or a vehicle power-off, `kLinkLost` stays on with no end.
- [F] On a 1-LED board, red fast blink is already `kCalFail`, `kRxLost`, `kFdAbort`, `kSensorEskfInit`, `kFaultImuFail` (`include/rocketchip/led_patterns.h:28, 35, 60, 72, 88`). Blue blink is `kSensorNoGps` (line 77). The plan does not check the new 1-LED patterns against these.
- **Fix:** keep red for loss and failure only. Show a low margin on a link that works as yellow. Do not use the emergency cadence for a link loss. Check the 1-LED patterns against `led_patterns.h`.

**C-D4. The §4.1 state table has no evaluation order.**
- [F] After a loss the MAC goes to S80 and then to `connecting_*` (`mac.h`, E83/E84). `rx_ok_count > 0` then. The `kHailing` row and the `kLinkLost` row both match.
- [I] `kCommChange` and `kCoppResync` can also be true at the same time.
- **Fix:** give an explicit order. Add a host test for each overlap.

**C-D5. LoRa and FSK use different sensitivity bases.**
- [F] The datasheet values in §4.2 are correct. LoRa uses the split-path rows (Table 10, LnaBoost on, RF switch loss not counted). FSK uses the direct-tie rows (Table 8). The direct-tie rows are 4 dB worse than the split-path rows (for example 4.8 kb/s: −115 vs −119 dBm).
- [I] LoRa `signal_pct` reads about 10 points higher than FSK at the same real margin. The §4.2 note covers switch loss on FSK only.
- [I] The Table 8 values are for the datasheet FDA and 0.1 % BER. The catalog deviations and any FEC can differ.
- **Fix:** use one basis for both modems. State the switch-loss allowance once.

**C-D6. The plan does not say where the bearer data comes from.**
- [F] `rf_signal_scale` needs the modem and the SF/BW or FSK catalog index (§3.2). `ao_rf_manager.cpp` has no modem, SF, BW or FSK index today.
- [I] During a `COMM_CHANGE` hop, the RSSI of the last packet can belong to the old bearer while the sensitivity is for the new one.
- **Fix:** name the source. Sample the RSSI and the bearer from the same packet.

**C-D7. A fourth hardcoded dBm table is not in the problem statement.**
- [F] `station_rssi_step()` in `src/active_objects/ao_notify.cpp:398-404` has −60 / −70 / −80 / −95 dBm.
- [F] `AO_Notify_post_station_link` uses that step as part of its dedup key (lines 406-420).
- [I] If the new dedup key does not include the grade and the bar level, updates are dropped.
- **Fix:** add `station_rssi_step()` to §1 and to the removal list. Put the grade and the level in the dedup key.

### Minor

- **C-m1. Hardware check is visual only.** `standards/HW_GATE_DISCIPLINE.md` needs a positive-control signal and a 3-boot reseat. Add a `LinkNotifyKind` transition log line. For the loss case, use the `kFaultInject` / `fault_force_radio_dropout()` path (`rf_link_health.h:249`), not an unplug. The §7 bench steps do not cause `kCoppResync` or `kInactive`.
- **C-m2. Relay fallback test.** §7 tests the Relay fallback in `test_link_notify_bridge`. The fallback stays in `ao_radio.cpp`, so a host test cannot reach it. The plan does not say which `LinkNotifyKind` the Relay shows.
- **C-m3. Dashboard access.** The plan does not say how `AO_RCOS` (P1) reads `LinkNotifyState`.
- **C-m4. Open choice.** 1-LED `kInactive` is "dim blue (or off)". Decide one.
- **C-m5. Council record.** The header says "Council Reviewed". The plan records no council findings.
- **C-m6. Scope.** §8 lists whiteboard items that are not related to this work. Keep them out of the Part 1 push.
- **C-m7. Build directory.** §7 uses `starcom/build_mingw`. The untracked directory on disk is `starcom/build-ninja-mingw-windows/`.

### Correct in the plan

[F] The line numbers for `handle_rssi_bar()` (`ao_radio.cpp:924-948`), `ws2812_set_rssi_bar()` (`ws2812_status.cpp:153-196`) and the dashboard `rssi_pct` formula. The `station_bar_mode.h` caller list. The AO priorities. The `MacMode` and `FopPState` enum names. The SX1276 Table 8 and Table 10 values. The Relay role exclusion (`src/main.cpp:550-569`).

---

## Disposition

One row per finding. Add the IDs from other reviews. Fill "Decision" and "Fixed in" as items close.

| ID | Raised by | Same as | Decision | Fixed in |
|---|---|---|---|---|
| C-M1 | Claude | | **Accepted with boundary pushback (Antigravity, 2026-12-22):** Removed the invented `rx_age_ms >= hold_ms` dwell timer and duplicate `80/50` LQ thresholds; `kLinkLost` now follows MAC session state (`!mac_data_active` after `had_active_session`) matching `rf_mac_link_step()` exactly, and `link_degraded` consumes `LinkState::kTrackDegraded` (`55/65` Schmitt). Pushback: `starcom/include/starcom/adapters/link_notify.h` must not depend on Rocket-Chip's `rc::LinkState` (`starcom/CONTRIBUTING.md` one-way rule), so `starcom::adapters` takes CCSDS `MacMode`/`MacState`/`FopPState`/`plcw_heard` + `had_active_session` + `bool link_degraded`. | `CCSDS_LED_NOTIFY_BRIDGE_PLAN_2026-12-21.md` §4.1, §4.2, §4.4 |
| C-M2 | Claude | | **Accepted:** Apply Semtech `SX1276` Rev. 4 §5.5.5 (p. 87) negative-SNR correction (`effective_rssi = rssi_dbm + snr_db` when `snr_db < 0`; `dev->last_snr` is already `PacketSnr * 0.25`) inside `rf_signal_scale.h` for LoRa before computing margin. | `CCSDS_LED_NOTIFY_BRIDGE_PLAN_2026-12-21.md` §4.3 |
| C-M3 | Claude | | **Partial accept + pushback:** Listed every touched `[isolate:safety-critical]` and `[isolate:radio-adapter]` file in §6 and fixed §5 wording ("COP-P command sync pending", not an ARM-state display claim). Pushback: `link_notify.h` and `rf_signal_scale.h` stay `[not-safety-critical]` per `standards/SAFETY_CRITICAL_FILES.md:82` ("Hail, PLCW, link quality and telemetry framing stay out") and `station_bar_mode.h` (`firmware_paths.txt:661`) precedent — they do not compute or display vehicle ARM state (`H3`). | `CCSDS_LED_NOTIFY_BRIDGE_PLAN_2026-12-21.md` §5, §6 |
| C-D1 | Claude | | **Accepted:** Removed unreachable `kStrong`. `SignalGrade` now has 3 values (`kNone`, `kNominal` green, `kMarginal` yellow; see C-D3). | `CCSDS_LED_NOTIFY_BRIDGE_PLAN_2026-12-21.md` §4.4 |
| C-D2 | Claude | | **Accepted:** Removed broken `±5%` LQ hysteresis and combined-metric `prev_grade`. LQ uses the existing `55/65` Schmitt trigger (`LinkState::kTrackDegraded`); `±5%` hysteresis applies only to `signal_pct` (`prev_signal_grade` / `prev_level`). | `CCSDS_LED_NOTIFY_BRIDGE_PLAN_2026-12-21.md` §4.4 |
| C-D3 | Claude | | **Partial accept + pushback:** Removed solid red from `kActiveSynced` (a working synced link shows green or yellow only; red is strictly for `kLinkLost` and faults). Changed 1-LED `kLinkLost` from `5 Hz` emergency flash to `2 Hz` red flash (clear of `5 Hz` fault fast-blink) and added explicit 1-LED collision check against `led_patterns.h`. Pushback: post-session `kLinkLost` remains latched after link drop because Station cannot distinguish intentional vehicle power-off from in-flight power loss (same fail-safe invariant as `station_bar_mode.h:6-7`). | `CCSDS_LED_NOTIFY_BRIDGE_PLAN_2026-12-21.md` §4.2, §4.4, §5 |
| C-D4 | Claude | | **Accepted:** Added explicit top-to-bottom priority order for all 7 `LinkNotifyKind` states and required overlap unit tests (`kLinkLost` vs `kHailing`, `kCommChange` vs `kCoppResync`). | `CCSDS_LED_NOTIFY_BRIDGE_PLAN_2026-12-21.md` §4.2, §7 |
| C-D5 | Claude | | **Accepted:** Unified both LoRa (Table 10) and FSK (Table 8) on the same split-path `LnaBoost`-on datasheet basis (`FSK 4.8k = -119`, `38.4k = -109`, `250k = -96` dBm), with one documented margin floor covering front-end loss and uncalibrated RSSI equally on both modems. | `CCSDS_LED_NOTIFY_BRIDGE_PLAN_2026-12-21.md` §4.3 |
| C-D6 | Claude | | **Accepted:** Stamp per-packet `rx_sens_dbm` (computed from active modem + LoRa SF/BW or FSK `rx_idx`) onto `rc::RadioRxEvt` in `AO_Radio::deliver_valid_rx_pltu()` and carry `last_rx_sens_dbm` alongside `last_rx_rssi`/`last_rx_snr` in `StarcomLinkStatus` so RSSI, SNR, and sensitivity always come from the same packet. | `CCSDS_LED_NOTIFY_BRIDGE_PLAN_2026-12-21.md` §4.1, §4.3 |
| C-D7 | Claude | | **Accepted:** Added `station_rssi_step()` (`ao_notify.cpp:398-404`) to §1 and §6 removal list; `AO_Notify_post_station_link()` now dedups on `(kind, grade, level)`. | `CCSDS_LED_NOTIFY_BRIDGE_PLAN_2026-12-21.md` §1, §4.1, §6 |
| C-m1 to C-m7 | Claude | | **Accepted all 7:** (m1) Added `[NOTIFY] link` transition log positive-control + `fault_force_radio_dropout()` bench check and noted host-only coverage for `kInactive`/`kCoppResync`; (m2) extracted pure `evaluateRelayLinkNotify()` into `rf_signal_scale.h` for host tests and specified Relay states; (m3) added `AO_RfManager_get_link_notify()` accessor for `AO_RCOS` dashboard; (m4) locked 1-LED `kInactive` to dim blue; (m5) added Council Summary section; (m6) removed unrelated §8 whiteboard items from plan scope; (m7) updated Starcom build dir to `starcom/build-ninja-mingw-windows`. | `CCSDS_LED_NOTIFY_BRIDGE_PLAN_2026-12-21.md` §2, §4.1–§4.2, §5–§7 |
