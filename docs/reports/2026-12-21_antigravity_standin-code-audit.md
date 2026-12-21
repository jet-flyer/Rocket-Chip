# Stand-In Code Audit (`F5`) and `ROCKETCHIP_DEV_MODE` WIP Rule Draft

**Date:** 2026-12-21
**Author:** Antigravity
**Status:** Audit complete; owner approval pending for dispositions and rule finalization
**Sources:** `standards/SAFETY_CRITICAL_FILES_EVAL.md` (2026-12-01 entry, `F5`), `AGENT_WHITEBOARD.md` (`Audit stand-in code that became live code`, `Note to finalize: lock unvetted / WIP features behind ROCKETCHIP_DEV_MODE`), `CMakeLists.txt`, `scripts/audit/check_field_elf_symbols.py`

---

## 1. Scope and method

This audit scans `src/`, `include/`, and `profiles/` at `dcd7f2b4` (after `54214706` RP2350 guardrails) for:

1. All `F5` seed items (`kPyroAvailable`, `HAS_PYRO`, `mavlink_rx.cpp` parameter table, `AUTOPILOT_VERSION`, `200 Hz` ESKF labels, PIO backup deploy timer).
2. All exact `VALIDATE` tags across `src/`, `include/`, and `profiles/` (**33** occurrences).
3. All `TODO`, `FIXME`, `PLACEHOLDER`, `stand-in`, `stub`, and `synthetic` markers in `src/` and `include/` (**13** occurrences).
4. Cross-check of each item against `ROCKETCHIP_DEV_MODE=OFF` (field image) and `scripts/audit/check_field_elf_symbols.py`.

---

## 2. Inventory table

| File:Line | Item / symbol | Live in `DEV_MODE=OFF`? | Tag status | Design intent vs current behavior | Recommended disposition |
|---|---|---|---|---|---|
| `include/rocketchip/board_feather_rp2350.h:50-53,87` | `kPyroAvailable = true`, `kPyroDroguePin = 12`, `kPyroMainPin = 13` | **Yes** (vehicle) | Untagged (reads as fitted hardware) | GPIO 12/13 are HSTX pads D2P/D2N on the back connector, not header D12/D13. Comment says "bench channels". | Owner decision: gate behind explicit pyro-fitted hardware variant/build flag, or tag clearly as stand-in until pyro hardware exists. |
| `profiles/rocket.cfg:143` | `HAS_PYRO 1` | **Yes** (rocket profile) | Untagged | Default rocket profile enables pyro logic even on bare bench Feather. `hab.cfg` and `passive.cfg` set `HAS_PYRO 0`. | Owner decision: keep `1` only for a pyro-fitted profile, or add explicit stand-in comment until flight pyro hardware is fitted. |
| `src/telemetry/mavlink_rx.cpp:37-53` | `g_paramTable[]` (`RC_FW_VER=0.2F`, `RC_ESKF_RATE=200.0F`, `RC_RADIO_PWR=20.0F`, etc.) | **Yes** (station USB GCS bridge) | Untagged | `mavlink_rx_feed_byte()` has no live caller, **but `src/station/gcs_mavlink.cpp:108,113,258,261` actively serves `mavlink_rx_param_table()` over USB to GCS**. Values contradict live board state (fw `0.16.3-dev`, ESKF ~116 Hz per `R-33`, TX boot power `2 dBm`). | **Fix:** source `RC_FW_VER`, `RC_ESKF_RATE`, `RC_RADIO_PWR` from live firmware/config getters, or remove stale entries until wired. |
| `src/station/gcs_mavlink.cpp:189` | `emit_autopilot_version()` hardcoded `(0U<<24)\|(16U<<16)\|(3U<<8)` | **Yes** (station) | Untagged | Hardcoded version tuple can drift silently from `CMakeLists.txt` / `rc_version.h`. | **Fix:** derive major/minor/patch from `rc::kFwVersion*` constants. |
| `src/fusion/eskf_runner.cpp:44,46,72,112,464,624` and `src/fusion/eskf_core.cpp:152` | `kEskfRateHzLocal = 200`, `200Hz` comments | **Yes** | Untagged | Derived from `1000 Hz / 5` divider, not a measured requirement or guaranteed rate (measured ~116 Hz, `R-33`). | **Fix:** update comments/constants to distinguish nominal divider target from measured rate (tie to `R-33`). |
| `src/safety/pio_backup_timer.{h,cpp}`, `CMakeLists.txt:31-32,785-791,1023-1027`, `profiles/rocket.cfg:212` | `ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER` (`R-39`) | **No** (omitted when `DEV_MODE=OFF` or flag `OFF`) | Tagged `WIP (R-39)` + `OptionalParam` disabled | Reference WIP-gating implementation. Verified absent from field ELFs by `check_field_elf_symbols.py` (`pio_backup_timer_`). | Keep as reference pattern until `F1` timer re-evaluation decides keep/redesign/delete. |
| `src/fusion/confidence_gate.h:41,43-48` | 6 constants (`kAhrsDivMaxDeg`, `kInnovRatioMax`, `kPAttMaxRad2`, `kPVelMaxM2s2`, `kLossDebounceMs`, `kRecoveryDebounceMs`) | **Yes** | Tagged `VALIDATE` | Initial tuning estimates pending flight data. | Keep tagged; close during flight-test tuning. |
| `src/fusion/innovation_monitor.h:19-20` | 2 constants (`kWindowSize`, `kMaxQInflation`) | **Yes** | Tagged `VALIDATE` | Initial tuning estimates pending flight data. | Keep tagged; close during flight-test tuning. |
| `src/fusion/phase_qr.h:60,73-74,76,79,82,88,90` | Phase Q/R scales and `ramp_steps = 20` | **Yes** | Tagged `VALIDATE` | Initial tuning estimates pending flight data (`ramp_steps` comment also mentions `200Hz`). | Keep tagged; tune during flight testing. |
| `profiles/hab.cfg:45,56,65,75,83,133` | 5 thresholds + table header | **Yes** (HAB profile) | Tagged `VALIDATE` | Engineering estimates pending flight data. | Keep tagged. |
| `profiles/rocket.cfg:19,50,61,73,90,102,133,185,214,216` | 6 thresholds, header, table note, 2 backup timer values | **Yes** (rocket profile) | Tagged `VALIDATE` | Engineering estimates pending flight data; `DROGUE_TIMER_EN`/`MAIN_TIMER_EN` are `DISABLED`. | Keep tagged. |
| `src/safety/fault_protection.cpp:35,41` | `fault_emit_visible_signal()` no-op placeholder | **Yes** | Tagged `placeholder`/`TODO` | Emits no LED signal on fault; silent `wfe` in-place degrade makes early-boot/in-flight faults invisible without SWD. | Owner decision: wire verified raw-GPIO LED blink from fault context. |
| `src/safety/anomalous_boot.cpp:48-51` | `read_prior_uptime_ms()` returns `0U` | **Yes** | Tagged `stub` | POWMAN AON prior-uptime corroborator is not wired, so signal #3 is always absent. | Keep documented or wire AON timer during power/boot hardening. |
| `src/notify/notify_backend_audio.cpp:6,9,31-35` | `notify_backend_audio_update()` no-op + static tone strings | **Yes** (called from `ao_notify.cpp:237`) | Tagged `stub`/`placeholder` | Discards state until TLV320DAC3100 audio stage is implemented. Harmless no-op. | Keep or gate behind audio-enabled build flag when audio work starts. |
| `src/starcom_adapt/bearer_timing.h:221-241` | `fsk_stub_bearer_timing()` | **No** (no callers in `src/` or `include/`) | Tagged `stub`/`placeholder` | T1-A bearer-independence proof helper. Unused by firmware runtime. | Move to `test/` or confirm test-only header status. |
| `src/flight_director/go_nogo_checks.h:9` | Comment `"battery stub"` | Comment only | Comment | Pre-arm battery check placeholder note. | Review when battery ADC monitor is scheduled. |
| `include/rocketchip/board_pico2.h:35`, `include/rocketchip/board_tiny_2350.h:27,35` | `TODO` pin-verification comments | Inactive boards | Tagged `TODO` | Unverified expansion pin mappings on bring-up boards. | Leave until Pico2 / Tiny 2350 bring-up. |
| `src/log/rc_log.cpp:429`, `src/safety/crash_record.cpp:6`, `include/rocketchip/sensor_seqlock.h:18` | Host-test stubs | **No** (`ROCKETCHIP_HOST_TEST` only) | Host-only | Expected test doubles. | No action needed. |

Note on `VALIDATE` count: **33** exact uppercase `VALIDATE` tags across 5 files (`confidence_gate.h`, `innovation_monitor.h`, `phase_qr.h`, `hab.cfg`, `rocket.cfg`). Case-insensitive substring search matches 92 lines because of identifiers like `validate_crc` and `command_handler_validate`.

Note on Approach A (`fault_force_*`, `inject_arm_gate`): tracked separately in `AGENT_WHITEBOARD.md` (`First-flight prod strip of test/inject`) and reported by `scripts/audit/check_field_elf_symbols.py --strict-prod`.

---

## 3. Draft rule: `ROCKETCHIP_DEV_MODE` WIP gating (House Rule)

Proposed for owner approval into `standards/CODING_STANDARDS.md` under `### House Rules`:

> **House Rule (draft, 2026-12-21): Unvetted or WIP features do not link into field images.**
>
> - **Origin:** Nathan (`2026-12-05`, `R-39` PIO backup timer lesson).
> - **Rule:** Any unfinished, unbench-verified, or experimental flight feature must be:
>   1. Default **OFF** in `CMakeLists.txt` and in `profiles/*.cfg` (using `OptionalParam<T>` for optional numeric thresholds; no `0 = disabled` sentinels).
>   2. Guarded behind an opt-in CMake flag that fails configure if enabled with `ROCKETCHIP_DEV_MODE=OFF` (reference pattern: `ROCKETCHIP_ENABLE_PIO_BACKUP_TIMER` in `CMakeLists.txt:31-32,785-791,1023-1027`).
>   3. Excluded from compilation (`target_sources`) or runtime initialization when `ROCKETCHIP_DEV_MODE=OFF`.
>   4. Listed in `FORBIDDEN_FIELD_PATTERNS` inside `scripts/audit/check_field_elf_symbols.py` so Gate 4 fails closed if a WIP symbol leaks into either field ELF.
>   5. Tagged in source with `WIP` or `VALIDATE` and linked to its active `AGENT_WHITEBOARD.md` or `docs/PROBLEM_REPORTS.md` entry.
> - **Exceptions:** Stand-in values needed for host unit tests must stay inside `#ifdef ROCKETCHIP_HOST_TEST` or `test/`. Any live stand-in constant in a flight build requires explicit owner approval and a tracked removal condition.

---

## 4. Owner-decision checklist (for Nathan)

1. **`mavlink_rx.cpp` live GCS parameter table:** Fix `RC_FW_VER`, `RC_ESKF_RATE`, `RC_RADIO_PWR` (and `gcs_mavlink.cpp:189` `emit_autopilot_version()`) to read live values, or drop unbacked params?
2. **`kPyroAvailable = true` / `HAS_PYRO 1`:** Keep on `board_feather_rp2350.h` / `rocket.cfg`, or split into explicit pyro-fitted config/flag?
3. **`fault_emit_visible_signal()` (`fault_protection.cpp:39-43`):** Schedule a raw-GPIO fault LED blink task (and review early-boot/station fault dispatch)?
4. **`fsk_stub_bearer_timing()` (`bearer_timing.h:221-241`):** Move to `test/` or keep in `src/starcom_adapt/`?
5. **WIP gating House Rule (§3 above):** Approve wording as-is (or amend) for `standards/CODING_STANDARDS.md` (requires explicit permission naming that file)?
