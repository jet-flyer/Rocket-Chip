# FSK Stage 0A — Bench Tooling Cross-Agent Audit & Defect Remediation

- **Date:** 2026-12-16
- **Plan Reference:** `docs/plans/active/FSK_BITSTREAM_PICS_OVERHAUL_PLAN_2026-12-16.md` (Stage 0) and `AGENT_WHITEBOARD.md` ("Deep-dive review of `scripts/`, `scripts/ci`, and `tools/`")
- **Baseline Audited:** `main` at `e87cbddc`
- **Scope:** Read-only cross-agent review of `scripts/radio_link_bench.py`, `scripts/radio_link_bench/*`, `scripts/warm_reboot_audit.py`, `scripts/ci/bench_record.py`, and `scripts/ci/pre_push_gate.py` integration, followed by pure-software remediation of defects `D1`–`D7` and negative unit tests. No hardware boards were touched (`Stage 0B` covers known-bad board runs).

Labels: **[F]** fact verified directly from repository source or command output. **[I]** inference / fault-mode reasoning.

---

## 1. Scope & Baseline Verification

- **[F]** Baseline checks executed on `main` (`e87cbddc`) prior to any edits:
  - `python scripts/radio_link_bench.py --self-check`: `231/231 PASS` (exit `0`).
  - `python scripts/test_warm_reboot_audit.py`: `PASS: 0 failure(s)` (exit `0`).
  - `python scripts/test_pre_push_gate.py`: `ALL CHECKS PASS` (exit `0`).
  - `python scripts/test_firmware_tree.py`: `ALL CHECKS PASS` (exit `0`).
- **[F]** Files audited:
  - `scripts/radio_link_bench.py` (`20` lines)
  - `scripts/radio_link_bench/constants.py` (`337` lines)
  - `scripts/radio_link_bench/cli.py` (`328` lines)
  - `scripts/radio_link_bench/transport.py` (`474` lines)
  - `scripts/radio_link_bench/parsers.py` (`814` lines)
  - `scripts/radio_link_bench/log_audit.py` (`441` lines)
  - `scripts/radio_link_bench/steps.py` (`1,176` lines)
  - `scripts/radio_link_bench/self_check.py` (`1,394` lines)
  - `scripts/warm_reboot_audit.py` (`787` lines)
  - `scripts/ci/bench_record.py` (`120` lines)
  - `scripts/ci/pre_push_gate.py` (`1,846` lines; radio bench, `reboot_board`, `radio_bench_blob`, `bench_one`, `record_lines`)
  - `scripts/_rc_test_common.py` (`open_cdc_hold_dtr`, `peek_banner`, `banner_uptime`)

---

## 2. Per-Step Audit Table (`scripts/radio_link_bench/`)

### 2.1 Default 12-Step Gate Run (`run_bench` in `steps.py`)

| Step | Keys Sent (Veh / Stn) | Text Parsed | Pass Condition (Pre-Fix) | False-Pass Vectors (`file:line`) | Known-Bad Firmware Fault Class |
|---|---|---|---|---|---|
| `1. open-ports` | None (`picotool reboot -f --ser` if `--mcu-reset`) | USB VID:PID (`2E8A:0009`), `boards.local.json`, connect banner (`RocketChip ...`, `Hardware: P/T OK`, `ID: flight-...`) | Both CDC ports open at `115200` DTR-low; image hash matches `HEAD` (unless `--image-verified-by-flash`); `Hardware: 13/13` (veh), `11/11` (stn) | **[F]** `EXPECTED_HW_TOTAL` hardcoded (`constants.py:231`) rather than from `board_profiles.json` (`D8`); banner check falls back to `"RocketChip" in v` (`steps.py:240-245`), caught later by `hw_count_problem` | Wrong board image flashed, I2C sensor ACK missing at boot, or board hung before banner |
| `2. power-2dBm` | Veh: `z` (if needed), `t`; Stn: `x`/`z`, `t` | `PA: N dBm (reg)` / `PA: unread|unverified`; `CFG: ... pwr=NdBm` | `PA == 2` and `CFG pwr == 2` on both boards (`parsers.py:628-645`) | **[F]** Solid; rejects `unread`, `unverified`, missing line, or mismatch | Boot config > `2 dBm` or SX1276 `RegPaConfig` readback mismatch |
| `3. link-up` | Stn: `z` (to pad); Veh: `t` x2 (`2.0 s` apart) | Stn pad `Pkts: N` or `COP-P lock`; Veh `TX: N sent` or `COP-P: lock` | `has_copp_lock(s)` OR `pkts > pkts0`; AND `v_lock` OR `tx1 > tx0` OR `tx1 > 0` (`steps.py:357-397`) | **[F]** **D1:** `has_copp_lock(s)` reads cumulative `stn.snapshot_text()` and sticky `fop.plcw_heard` (`ao_telemetry.cpp:544` / `cli_radio_gps.cpp:195`); `tx1 > 0` passes even when `tx1 == tx0` (frozen TX after 1 packet) | Firmware stops TX/RX after boot or never updates `Pkts` / `TX` counters while `fop.plcw_heard` latched |
| `4. round-trip` | Stn: `D` (pad DISARM) | Stn pad `Pkts: N` (`OBSERVE_S=4.0 s`), `[CMD] ACK'd|DENIED (seq=N)` | `(pkts_b > pkts_a OR has_copp_lock(s_telem))` AND `ACK_CMD_RE` in `tail` (`steps.py:421-460`) | **[F]** **D1:** `or has_copp_lock(s_telem)` bypasses `Pkts` advance check (`steps.py:427`) | Telemetry stream stalled while `COP-P` sticky lock remained printed in earlier log |
| `5. forced-tx-timeout` | Veh: `v`, `q`, `o`, `z`, `v`, `t` | `DEV_MODE on`, `[debug]`, `RADIO: TX timeout armed`, `RADIO: TX timeout fired`, post-timeout `TX`/`fail`/`Pkts`/`COP-P` | Armed + fired within `forced_tx_window_s(cfg[1])`; `tx1 > tx0`, `fail1 <= fail0`, `pk_b > pk_a`, lock held (`steps.py:110-193`) | **[F]** **D7:** `steps.py:152-154` skips `_set_vehicle_dev_mode(bench, False)` if `vehicle_to_main()` fails. **[F] Gap:** DEV_MODE early-return (`ao_radio.cpp:323-330`) skips real `handle_tx_timeout` hardware recovery | `AO_Radio_force_next_tx_timeout()` missing/broken or link wedges after timeout |
| `6. hop-500/10` | Stn: `x`, `s`, `n`, `z`, `t`; Veh: `t` | `NAV_PRESET COMM_CHANGE BW500 10Hz SF7 (idx 3)`, `[SC] COMM_CHANGE remote armed/apply/ok`, `CFG:`, `TX: N sent`, `RX: N pkts` | All 4 `COMM_CHANGE` lines + `v_match` + `s_match` + `v_live` + `s_live` (`steps.py:544-648`) | **[F]** **D1:** `v_tx_before`/`s_rx_before` (`553-554`) taken *before* `enter_station_settings()` / `n`, and `s_rx_before` reads pad `Pkts:` (`rx_crc_ok_n`) while `s_rx` prefers `RX: N pkts` (`rs->rx_count`)! Plus `has_copp_lock` OR-bypass on `v_live`/`s_live` (`619-624`) | Vehicle switches `CFG` locally but drops TX/RX on new preset while old `TX > v_tx_before` or `COP-P: lock` holds |
| `7–10. transit-125/2, 250/5, 125/5, 250/10` | Same as `_one_hop` | Same as `_one_hop` | Same as `_one_hop` (4 transit hops on `hop_path((500,10), (250,10))`) | **[F]** Same `D1` vectors as step 6 | One catalog entry broken on TX/RX or wrong `hop_path` order |
| `11. hop-back-250/10` | Summary step of `back_path` | Path `500/10 -> 125/2 -> 250/5 -> 125/5 -> 250/10` | All transits ok and `cur == (250, 10)` (`steps.py:680-689`) | **[F]** Only records if not using `--include-125` (`11` steps if `--include-125`? Note `--include-125` actually adds `transit` names as `hop-125/*` AND still records `hop-back-250/10`, making 14 steps; `bench_record.radio_full_pass` rejects `--include-125`) | Incomplete wrap back to `250/10` |
| `12. power-2dBm-after-hop` | Veh & Stn: `t` | `PA: 2 dBm (reg)`, `CFG: ... pwr=2dBm` | Same as `power-2dBm` (`steps.py:501`) | **[F]** Solid | Hop mutates `RegPaConfig` or runtime `power_dbm` away from `2 dBm` |

### 2.2 Uncounted Post-Run R-63 Checks (`log_audit.py`)

| Check | Input Read | Pass Condition (Pre-Fix) | False-Pass Vectors (`file:line`) | Known-Bad Firmware Fault Class |
|---|---|---|---|---|
| `plcw floor` | Raw log files (`veh.txt`, `stn.txt`, `.rebootN.txt`) | `events_lost == 0`, if `s50_enters > 0` then `plcw_lines > 0`, and every `plcw tx` deadline met (`log_audit.py:126-197`) | **[F]** **D2:** `steps.py:332` ignores return of `_set_sc_trace_both(bench, True)`. If SC trace failed to enable, `s50_enters == 0` -> `floor_check_board` returns `[]` (`[0, 0]` deadlines judged = PASS)! **[F] D4:** `PortLogger._run` (`transport.py:147`) injects `[ts] ` mid-line on split reads, breaking `[SC] plcw tx` / `[SC] MAC enter S50` regexes; `parse_board_log` (`log_audit.py:80-106`) overwrites `ev` if two events share a line | `PLCW_Repeat_Interval` drift/starvation, or SC trace accidentally disabled |
| `s50 dwell` | Raw log files | If `s50_enters > 0` then `dwell_lines > 0`, all lines carry `sd=`, `dwell <= sd + slack + 10 ms` (`log_audit.py:200-228`) | **[F]** **D2 & D4:** Same silent pass when `s50_enters == 0`, and same split-chunk timestamp corruption on `[SC] s50 dwell=...` | S50 send window overrun (`Send_Duration` exceeded) |
| `pad rate` | Station log files | Pre-hop active (`MAC A/` or all if no MAC lines) `Pkts:` span `>= 10.0 s`, `0.80 * nav_hz <= rate <= 1.05 * nav_hz` (`log_audit.py:257-340`) | **[F]** **D4:** Mid-line `[ts] ` can break `Pkts:` vs `_STAMP_RE` association if a chunk splits inside `Pkts: N` | Uplink/downlink rate collapse or dropped packets on boot preset `250/10` |
| `reboot` | Raw log files | Monotonic firmware `[SC] ... t=<ms>` within each log file (`log_audit.py:70-77, 231-233`) | **[F]** Dependent on `[SC]` lines (`t=`) being present (addressed by `D2`) and uncorrupted (`D4`) | Unplanned MCU brownout/reboot mid-bench |

### 2.3 Opt-In W2b Checks (`--checks`) and `--relay-bench` (`steps.py`)

| Check | Keys Sent | Pass Condition | Audit Notes (`file:line`) |
|---|---|---|---|
| `station-tx-timeout` | Stn: `x/z`, `q`, `o`, `z`, `D`, `D` | `armed` + `fired` + 2nd DISARM ACK + `tx1 > tx0` + `pk_b > pk_a` + lock (`steps.py:1067-1137`) | **[F] D7:** First `send_disarm(bench)` (`1099`) waits up to `10 s` for an ACK on a TX that is forced to time out; also `cli_menus.h:157` gates Station `debug o` with `Gate::kDevRuntime` while Station `[main]` has no `'v'` key (`cli_actions.cpp:437` bypasses `inject_allowed()` only if `kRadioModeRx` is true, whereas `cli_engine.cpp` menu dispatch checks `Gate::kDevRuntime` before action dispatch). |
| `false-lock` | Veh `t`, Stn `q->s` | Both ends up at start & end, `post-TX lock` polls `> 0`, optional `--max-false-locks` (`steps.py:1023-1064`) | **[F]** Sound measurement harness; requires `ROCKETCHIP_DEV_MODE`. |
| `sweep` | Stn `x`, `s`, `n`...; `D` x3 before + `D` after | Every hop passes `_one_hop`, `contact` counts `>= presses`, final `CFG`, `V(S)==V(R)` carry-over (`steps.py:893-968`) | **[F]** Solid (`seq_carried` + `counters_agree_problems`); benefits from `D1` fix in `_one_hop`. |
| `carrier-drop` | `picotool reboot -f` (Stn), Veh `t` polls | Link up before, responder S2 seen (`samples` or `s2_in_stream`), relinked, DISARM ACK (`steps.py:971-1020`) | **[F]** Sound; tests `PA4` (`token_pass_limit`) hail revert on station absence. |
| `reboot-one-end` | `D` x3, `picotool reboot -f`, `D` after | Rebooted end `heard` again, MAC `A`, fresh RX, `V(S)==V(R)` carry-over or station `SET V(R)` resync (`steps.py:848-890`) | **[F]** Solid (`reboot_verdict` refuses survivor-only `heard`). |
| `--relay-bench` | Veh (relay): `x`, `t` | `relayed >= 1`, `rx >= 1`, `tx >= 1`, `tx_fail == 0`, no `Q_ASSERT`/`HardFault` (`steps.py:195-230`) | **[F]** Sound; never writes `rc-bench` note (`cli.py:287-288`). |

---

## 3. Helper & Gate Integration Review

1. **`scripts/warm_reboot_audit.py` (`reboot_step`, `watch_reset`, `classify_reset`):**
   - **[F]** `watch_reset` (`290-368`) locates the board by `ROCKETCHIP_USB_VID:PID` (`2E8A:0009`) + USB serial, requires exit code `0`, CDC port vanish within `5.0 s`, and return within `15.0 s`. `classify_reset` (`371-391`) compares connect-banner `"Uptime: Ns"` before and after, rejecting unchanged uptime or boots predating `t_cmd`. This directly defeats `picotool reboot -f` returning `0` without resetting.
   - **[F] D5:** `_read_sensor_counts` (`475-483`) and `_read_hw_status_ok` (`507-514`) send `b'q'` and blindly follow with `b's'` or `b'b'` after `0.2 s` without checking for `[debug]` in the output. On a field build (`ROCKETCHIP_DEV_MODE=OFF`, where `[main] -> q` does not exist) or if `q` is dropped, `b'b'` would hit `[main]` `"beacon"` (`cli_menus.h:28, 118`).
   - **[F] D6:** `scripts/warm_reboot_audit.py` is imported by `pre_push_gate.py:1519` and `radio_link_bench/cli.py:147`, yet is missing from `[gate]` in `scripts/ci/firmware_paths.txt:75-88`. Lines `104, 106` also hardcode `C:\Users\pow-w\.pico-sdk\...` tool paths when run standalone.
2. **`scripts/ci/bench_record.py`:**
   - **[F]** Fail-closed design: `radio_full_pass()` (`86-89`) requires `not include_125`, `total == 12`, and `passed == 12`. `radio_line_ok()` (`92-95`) requires `^radio-link: 12/12 PASS\b` anchored by line. `same_image()` (`77-83`) requires `>= 7` hex digits prefix match.
3. **`scripts/ci/pre_push_gate.py`:**
   - **[F] D3:** `RADIO_LINK_BENCH = 'scripts/radio_link_bench.py'` (`265`) and `radio_bench_blob()` (`939-953`) only hash and check dirty status on the 20-line wrapper `scripts/radio_link_bench.py` after Step 4.8b split the implementation into `scripts/radio_link_bench/*.py`. Edits inside `scripts/radio_link_bench/*.py` go undetected by `radio_bench_blob()` and `note_covers()`.
   - **[F] D9:** In `bench_one()` (`1439-1461`), `verified = [r for r in built if r not in need]` passes `--image-verified-by-flash vehicle,station` to `radio_link_bench.py`, which skips its own post-reset image read (`cli.py:295-301`); meanwhile `pre_push_gate.py:1458-1461` error text still says `flight-<hash> of BOTH boards was read`.

---

## 4. Bench-Safety Rules Check

| Rule | Status | Evidence (`file:line`) |
|---|---|---|
| No `1200`-baud touch | **PASS** | `open_cdc` (`transport.py:15-35`), `open_cdc_hold_dtr` (`_rc_test_common.py:417-450`), `peek_banner`, and `banner_uptime` all open at `115200` with `dsrdtr=False`, `dtr=False` before setting `dtr=True`. |
| Timeout on every serial open/read/write | **PASS** | `open_cdc` sets `timeout=0.2`, `write_timeout=1.0`; `banner_uptime` uses `_open_with_timeout` thread guard (`_rc_test_common.py:1603-1625`); `PortLogger._thr.join(timeout=2.0)` (`transport.py:185`). |
| Never send `b`/`B`/`k`/`K` to vehicle or `X` to station | **DEFECT -> FIXED (D5)** | `FORBIDDEN_KEYS` (`constants.py:23`) blocked `bBkK` on both ports, **missing `X` (station menu DISARM) on station**. `warm_reboot_audit.py` blind `q -> b` risked `[main] b` on field builds or dropped `q`. Both remediated in `D5`. |
| Flash only with `picotool` | **PASS** | `pre_push_gate.py` checks sidecar + banner and prints `picotool load` instructions (`1376-1384`); no `1200`-baud or `reset halt` flash path in `radio_link_bench`. |

---

## 5. Verified Defects (`D1`–`D9`) & Remediation Status

| ID | Severity | Location (`file:line`) | Defect Summary | Status |
|---|---|---|---|---|
| `D1` | **High** | `steps.py:357-364, 383-389, 421-428, 553-554, 617-624` | `link-up`, `round-trip`, and `_one_hop` allow sticky `has_copp_lock` or `tx1 > 0` to bypass live counter progression; `_one_hop` compares stale pre-settings `Pkts:` against `RX: N pkts`. | **Fixed in Stage 0A** (`parsers.py`, `steps.py`, `self_check.py`) |
| `D2` | **High** | `steps.py:332`; `log_audit.py:192, 219` | Return of `_set_sc_trace_both(bench, True)` is ignored; if `[SC]` trace never turns on, `s50_enters == 0` causes `plcw floor` and `s50 dwell` to pass silently with `[0, 0]`. | **Fixed in Stage 0A** (`steps.py`, `log_audit.py`, `self_check.py`) |
| `D3` | **High** | `pre_push_gate.py:265, 939-953` | `radio_bench_blob()` only checks 20-line shim `scripts/radio_link_bench.py` and ignores dirty or updated files under `scripts/radio_link_bench/`. | **Fixed in Stage 0A** (`pre_push_gate.py`, `test_pre_push_gate.py`) |
| `D4` | **High** | `transport.py:147-151, 175-180`; `log_audit.py:80-106` | `PortLogger._run` injects `[HH:MM:SS.mmm] ` mid-line on arbitrary `ser.read(4096)` boundaries; `mark()` uses post-ANSI-strip length; `parse_board_log` overwrites `ev` if two events share a line. | **Fixed in Stage 0A** (`transport.py`, `log_audit.py`, `self_check.py`) |
| `D5` | **Medium** | `constants.py:23`, `transport.py:153-160`; `warm_reboot_audit.py:475-483, 507-514` | Station `X` (menu DISARM) not blocked in `PortLogger.send`; `warm_reboot_audit.py` sends `s`/`b` after `q` without confirming `[debug]` prompt. | **Fixed in Stage 0A** (`constants.py`, `transport.py`, `warm_reboot_audit.py`, `self_check.py`, `test_warm_reboot_audit.py`) |
| `D6` | **Medium** | `scripts/ci/firmware_paths.txt:75-88`; `warm_reboot_audit.py:104, 106` | `scripts/warm_reboot_audit.py` missing from `[gate]` in `firmware_paths.txt`; standalone mode hardcodes developer-specific `.pico-sdk` paths. | **Fixed `[gate]` in Stage 0A** (`firmware_paths.txt`); standalone path fallback deferred |
| `D7` | **Medium** | `steps.py:152-154, 1098-1102` | `step_forced_tx_timeout` skips `_set_vehicle_dev_mode(False)` if `vehicle_to_main()` fails; `step_station_tx_timeout` waits up to `10 s` in `send_disarm` on an intentionally timed-out TX. | **Fixed `try/finally` dev-mode cleanup in Stage 0A** (`steps.py`); `step_station_tx_timeout` wait & `cli_menus.h:157` note kept open for Stage 0B |
| `D8` | **Medium** | `constants.py:231` | `EXPECTED_HW_TOTAL` hardcodes `{"vehicle": 13, "station": 11}` instead of reading `board_profiles.json` / `--expect`. | **Open follow-up** |
| `D9` | **Low** | `pre_push_gate.py:1439-1461` | Passes `--image-verified-by-flash vehicle,station` after role bench so `radio_link_bench` skips post-reset image check, while error message claims both boards were read. | **Open follow-up** |

---

## 6. Coverage Gaps (For Stage 0B / Subsequent Stages)

1. **`LINK` quality counters logged only (`parsers.py:621-625`):** `missing`, `crc_fail`, `copp_rtx`, and `copp_sync_loss` are printed for inspection, with no pass/fail threshold yet (Stage 0B/3 baseline soak establishes thresholds).
2. **`forced-tx-timeout` DEV_MODE bypass (`ao_radio.cpp:323-330`):** Proves the timer hook fires and the link resumes, not hardware radio recovery after a real stuck TX (covered by Stage 0.5/2 `PIO2 SM3` `6a.3` gate).
3. **`pad_rate_verdict` pre-hop only (`log_audit.py:257-340`):** Checks steady-state delivery rate only before the first `COMM_CHANGE` hop, not across hops or FSK rates.
4. **Known-bad hardware proof (`Stage 0B`):** Requires attached Feather RP2350 + Fruit Jam boards with user go to confirm each gate fails on planted broken firmware images.
5. **Station `debug o` `Gate::kDevRuntime` (`src/cli/cli_menus.h:157`):** Station `[main]` has no `'v'` key to toggle `rc_os_dev_mode_runtime()`, so `--checks station-tx-timeout` warrants a dedicated hardware check in Stage 0B.

---

## 7. Verification Summary (Post-Remediation)

All host checks ran after the final remediation edits (`D1`–`D7` fixes + negative unit tests; no hardware boards touched):

- **[F]** `python scripts/radio_link_bench.py --self-check`: `RESULT: 245/245 PASS` (exit `0`; up from `231/231` with `14` new Stage 0A negative/positive checks covering `D1`, `D2`, `D4`, and `D5`).
- **[F]** `python scripts/test_warm_reboot_audit.py`: `PASS: 0 failure(s)` (exit `0`; includes `4` new `_enter_debug_menu` `D5` prompt-verification tests).
- **[F]** `python scripts/test_pre_push_gate.py`: `ALL CHECKS PASS` (exit `0`; includes `3` new `radio_bench_blob` package-directory tests for `D3`).
- **[F]** `python scripts/test_firmware_tree.py`: `ALL CHECKS PASS` (exit `0`; covers `[gate]` addition of `scripts/warm_reboot_audit.py` for `D6`).
- **[F]** `ctest --test-dir build_host --output-on-failure -R "scripts_"`: `17/17` passed (`100% tests passed, 0 tests failed out of 17`).
- **[F]** Stage 0B subsequently extended `python scripts/radio_link_bench.py --self-check` to `251/251 PASS` (`BW500 SF8/SF9` catalog + `FEI`/`LINK_EXT` parsers).
- **[I]** Known-bad two-board hardware fault proof (`Stage 0B`) and `RegFei` / `LoRa BW500` firmware instrumentation remain next before the `300 s` Stage 0 LoRa baseline runs.
