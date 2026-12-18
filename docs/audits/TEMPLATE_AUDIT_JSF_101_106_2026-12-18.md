# JSF AV Rules 101–106 Template Audit (RocketChip `src/` & `include/rocketchip/`)

**Checklist used:** `standards/JSF_101_106_TEMPLATE_REVIEW_CHECKLIST.md` (`PASS` / `PARTIAL` / `FAIL`; `PASS WITH EXCEPTIONS` label retired `2026-12-18`)

**External basis (non-circular authority):**
- **JSF AV C++ Coding Standards** (Lockheed Martin 2RDU00001 Rev C, December 2005), **AV Rules 101–106 (Templates)**
- **IEEE Std 1028-2008**, Section 6 (*Software Inspection*)
- **RTCA DO-178C**, Section 6.3.4 (*Source Code Reviews and Analyses*)

---

## 1. Artifact Metadata

- **Review date / author / reviewer:** `2026-12-18` / Antigravity / Nathan sign-off pending
- **Base commit inspected:** `main @ 3331c11a` (remediations `T-1`..`T-7` applied in working tree on `2026-12-18`)
- **Verification after remediation:**
  - Host offline tests: `ctest --test-dir build_host -LE audit-cycle --output-on-failure` -> **`1,589/1,589 PASS`** (`+8` new tests vs `1,581` baseline)
  - RP2350 builds: `build_flight`, `build_station_flight`, `build_flight_field`, `build_station_flight_field` -> **4/4 PASS**
  - `scripts/ci/check_elf_paths.py build_flight build_station_flight build_flight_field build_station_flight_field` -> **OK**
  - `scripts/audit/check_field_elf_symbols.py` (both vehicle & station field ELFs vs desk positive control) -> **PASS**
  - `scripts/audit/full_tree_clang_tidy.sh src/log/rc_log.cpp src/fusion/eskf_core.cpp src/calibration/cal_solver_mag.cpp src/active_objects/ao_telemetry.cpp src/active_objects/ao_notify.cpp` -> **clean (`115/115` warning-gated)**
  - `scripts/audit/check_function_size_lizard.py` -> **`130` files, `fail=0 review=0 exempt=2`**
  - *Push-gate note:* `[elf]` firmware files were modified, so pushing requires a 2-board `pre_push_gate.py --bench` run.
- **Scope:**
  - All 6 targets named in the `2026-12-08` whiteboard row (`src/math/mat.h`, `src/logging/record_ring.h`, `src/flight_director/flight_actions.h`, `src/calibration/lm_solver.h`, `src/logging/crc32.h`, `src/log/rc_log.cpp`).
  - All 3 additional templates found in a full grep of `src/` and `include/rocketchip/` (`src/active_objects/ao_telemetry_tx.h`, `include/rocketchip/ao_signals.h`, `include/rocketchip/rc_debug.h`).
- **Already reviewed (not repeated):** `rc::OptionalParam<T>` in `src/flight_director/mission_profile.h#L43-L49` -> `PASS` (`docs/audits/TEMPLATE_REVIEW_OptionalParam_2026-12-08.md`).
- **Out of scope:** `starcom/` templates (for example `SpacePacketEndpoint<MaxPaths>`). Those are deferred to the post-FSK full standards audit tracked on `AGENT_WHITEBOARD.md`.

---

## 2. Executive Summary

| File | Template(s) | Initial Verdict | Post-Fix Verdict | Remediation Summary |
|---|---|---|---|---|
| `src/math/mat.h` | `Mat<Rows, Cols>`, `Mat::operator*<P>`, `fpft_dense<N>`, `ScalarUpdateResult<N>`, `scalar_update<N>`, `cholesky<N>` | `PARTIAL` | **`PASS`** | `T-5`: added `Rows > 0 && Cols > 0`, `P > 0`, `N > 0` `static_assert`s; default-initialized `ScalarUpdateResult<N>` scalars; replaced `sqrtf` with `std::sqrt`; added `MatTest.Mat24AndVec24DirectOperations`. |
| `src/logging/record_ring.h` | `rc::spl::RecordRing<Slots, SlotBytes>` | `PARTIAL` | **`PASS`** | `T-2`: switched to `<cstdint>`/`<cstring>` and `std::memcpy`; added `static_assert(SlotBytes > 0U)`; added `nullptr` checks in `push()`, `push_keep_newest()`, and `front()`; removed `limit == 0U` sentinel and validated before popping; added `RecordRing.RejectsNullAndZeroLimitPreservingState`. |
| `src/flight_director/flight_actions.h` | `rc::action_count<T, N>` | `PASS` | **`PASS`** | No changes needed. |
| `src/calibration/lm_solver.h` | `lm_mean_sq_residuals<ResFn>`, `lm_accumulate_jtj<ResFn, JacFn>`, `lm_solve<ResFn, JacFn>` | `PARTIAL` | **`PASS`** | `T-3`: switched to `<cstdint>`/`<cstring>`/`<type_traits>` (kept `<math.h>` for `lm_solver.cpp` compatibility); added `std::is_invocable_r_v` / `std::is_invocable_v` `static_assert`s; added `lm_fn_valid()` + null/zero-sample guards; zero-initialized local arrays; qualified `std::memset`/`std::memcpy`; added `LmSolver.GuardsZeroSamplesAndNullInputs`. |
| `src/logging/crc32.h` | *(none)* | `N/A` | **`N/A`** | No templates (`constexpr` table and helper functions only). |
| `src/log/rc_log.cpp` | `format_signed_int<T>` | `FAIL (AV 102)` | **`PASS`** | `T-1`: added `static_assert(std::is_signed_v<T> && std::is_integral_v<T>)`; added `RcLog.SignedLong`, `RcLog.SignedLongLong`, and `RcLog.SignedForceAndSpaceFlags`. The new test caught a real right-alignment bug (`rc_log("%+6d", 5)` emitted `"+    5"` instead of `"    +5"`), now fixed. |
| `src/active_objects/ao_telemetry_tx.h` | `rc::drain_frames<Post, Sel>` | `PARTIAL` | **`PASS`** | `T-6`: added `std::is_invocable_v<Post, RadioTxEvt*>` and `std::is_invocable_v<Sel>` `static_assert`s. |
| `include/rocketchip/ao_signals.h` | `rc::evt_cast<E>` | `PARTIAL` | **`PASS`** | `T-4` *(approved `CAST-2` site)*: added `std::is_same_v<decltype(E::super), QEvt>` `static_assert` and `TemplateSafety.EvtCastAllPublicEventStructs`. |
| `include/rocketchip/rc_debug.h` | `rc::dbg_impl::print<Args...>`, `rc::dbg_impl::error<Args...>` | `PARTIAL` | **`PASS`** | `T-7`: added `(std::is_trivial_v<Args> && ...)` `static_assert`s; handled 0-arg `rc::rc_log("%s", fmt)` to clear `-Wformat-security`; added `TemplateSafety.DebugMacrosEmitWithDebugEnabled` compiled with `-DDEBUG`. |

---

## 3. Per-File Audits (Book Order: `101 -> 102 -> 103 -> 104 -> 105 -> 106`)

### 3.1 `src/math/mat.h` — `Mat<Rows, Cols>`, `Mat::operator*<P>`, `fpft_dense<N>`, `ScalarUpdateResult<N>`, `scalar_update<N>`, `cholesky<N>`

**Source location:** `src/math/mat.h#L18-L288`

#### Concrete Instantiation Manifest

| Instantiation | Build Targets | Purpose / Call Sites | Static & ABI Properties Checked |
|---|---|---|---|
| `Mat<3, 3>` (`Mat3`) | Firmware + Host | `src/fusion/eskf_core.cpp`, `test/test_mat.cpp` | `sizeof == 36`, zero-initialized `data[3][3]{}`, no heap |
| `Mat<24, 24>` (`Mat24`), `Mat<24, 1>` (`Vec24`) | Firmware + Host | `src/fusion/eskf.h#L57,#L492,#L497,#L521`, `eskf_core.cpp`, `eskf_meas.cpp`, `test/test_mat.cpp`, `test/test_eskf_bierman.cpp` | `static_assert` `sizeof(Mat24) == 2304`, `sizeof(Vec24) == 96`; `eskf_core.cpp` uses `static Mat24` scratch (LL Entry 1) |
| `Mat<1, 1>`, `Mat<1, 2>`, `Mat<2, 1>`, `Mat<2, 2>`, `Mat<2, 3>`, `Mat<3, 2>`, `Mat<3, 1>`, `Mat<15, 15>` | Host only | `test/test_mat.cpp` | Host matrix math verification |
| `fpft_dense<3>`, `fpft_dense<15>` | Host only | `test/test_mat.cpp` | Host dense reference check |
| `scalar_update<2>` (`ScalarUpdateResult<2>`) | Host only | `test/test_mat.cpp` | Scalar fields default-initialized to `0.0F` |
| `cholesky<2>`, `cholesky<3>` | Host only | `test/test_mat.cpp` | Host Cholesky check |

#### Book-Order Rule Walkthrough

- **AV Rule 101 (*Shall*):** `PASS`. Zero-initialized `data[Rows][Cols]{}`, default-initialized `ScalarUpdateResult<N>` scalars (`0.0F`), no heap, no exceptions. Note: `operator()` bounds-checks under `#ifndef NDEBUG` (`std::abort()`); `eskf_core.cpp` uses `static Mat24` scratch to avoid `2,304 B` stack copies (LL Entry 1).
- **AV Rule 102 (*Shall*):** `PASS`. `test/test_mat.cpp` now directly covers `Mat24` and `Vec24` (`MatTest.Mat24AndVec24DirectOperations`) in addition to `Mat3`, `Mat15`, rectangular multiplies, `fpft_dense`, `scalar_update`, and `cholesky`.
- **AV Rule 103 (*Should*):** `PASS`. Primary templates enforce `Rows > 0 && Cols > 0`, `P > 0`, and `N > 0` via `static_assert`.
- **AV Rule 104 (*Shall*):** `PASS`. Zero explicit or partial specializations.
- **AV Rule 105 (*Should*):** `PASS`. `std::isfinite`, `std::abort`, and `std::sqrt` are qualified.
- **AV Rule 106 (*Should*):** `N/A`. Non-type `int32_t` parameters only.

**Verdict:** `PASS`

---

### 3.2 `src/logging/record_ring.h` — `rc::spl::RecordRing<Slots, SlotBytes>`

**Source location:** `src/logging/record_ring.h#L15-L82`

#### Concrete Instantiation Manifest

| Instantiation | Build Targets | Purpose / Call Sites | Static & ABI Properties Checked |
|---|---|---|---|
| `RecordRing<8, 4>`, `RecordRing<3, 4>`, `RecordRing<2, 4>` | Host only | `test/test_sensor_logger.cpp` | `Slots > 0U`, `SlotBytes > 0U && SlotBytes <= 0xFFU`, no heap, no SDK |

Not yet linked in flight firmware; Phase 2 logging refactor must add tests for the flight instantiation sizes when wired in.

#### Book-Order Rule Walkthrough

- **AV Rule 101 (*Shall*):** `PASS`. Rejects `SlotBytes == 0U` at compile time, rejects `rec == nullptr` in `push()`/`push_keep_newest()`, handles `len == nullptr` safely in `front()`, validates inputs before popping in `push_keep_newest()`, and removes the `limit == 0U` sentinel.
- **AV Rule 102 (*Shall*):** `PASS`. Covered by `RecordRing.KeepNewestHonoursLimit`, `PushRefusesWhenFullAndKeepsOrder`, `RejectsOversizedAndEmpty`, and `RejectsNullAndZeroLimitPreservingState`.
- **AV Rule 103 (*Should*):** `PASS`. `static_assert` enforces `Slots > 0U`, `SlotBytes > 0U`, and `SlotBytes <= 0xFFU`.
- **AV Rule 104 (*Shall*):** `PASS`. Zero specializations.
- **AV Rule 105 (*Should*):** `PASS`. Uses `<cstdint>`, `<cstring>`, and qualified `std::memcpy`.
- **AV Rule 106 (*Should*):** `N/A`. Non-type `uint32_t` parameters only.

**Verdict:** `PASS`

---

### 3.3 `src/flight_director/flight_actions.h` — `rc::action_count<T, N>`

**Source location:** `src/flight_director/flight_actions.h#L17-L18`

- **AV Rules 101–106:** `PASS` (unchanged; `constexpr` array-reference deduction, all lengths 1/2/3 tested in `test/test_action_executor.cpp` and `static_assert`s at lines 158–163, zero specializations, zero external calls).

**Verdict:** `PASS`

---

### 3.4 `src/calibration/lm_solver.h` — `lm_fn_valid<Fn>`, `lm_mean_sq_residuals<ResFn>`, `lm_accumulate_jtj<ResFn, JacFn>`, `lm_solve<ResFn, JacFn>`

**Source location:** `src/calibration/lm_solver.h#L33-L137`

#### Concrete Instantiation Manifest

| Instantiation | Build Targets | Purpose / Call Sites | Static & ABI Properties Checked |
|---|---|---|---|
| Sphere fit (`numParams=4`) | Firmware + Host | `src/calibration/cal_solver_mag.cpp`, `test/test_calibration_lm.cpp` | Callable signatures enforced by `static_assert` |
| Ellipsoid fit (`numParams=9`) | Firmware + Host | `src/calibration/cal_solver_mag.cpp`, `test/test_calibration_lm.cpp` | `numParams <= kLmMaxParams (9)` |

#### Book-Order Rule Walkthrough

- **AV Rule 101 (*Shall*):** `PASS`. Guards `numSamples == 0U`, all pointer arguments (`samples`, `params`, `jtj`, `jtfi`, `bestParams`, `bestFitness`), and function-pointer callbacks via `lm_fn_valid()`; zero-initializes local stack arrays `jacob`, `jtfi`, and `newParams`.
- **AV Rule 102 (*Shall*):** `PASS`. Covered by existing sphere/ellipsoid/degenerate tests plus `LmSolver.GuardsZeroSamplesAndNullInputs`.
- **AV Rule 103 (*Should*):** `PASS`. Enforces `std::is_invocable_r_v<float, ResFn, const float[3], const float*>` and `std::is_invocable_v<JacFn, const float[3], const float*, float*>`.
- **AV Rule 104 (*Shall*):** `PASS`. Zero specializations.
- **AV Rule 105 (*Should*):** `PASS`. Uses `<cstdint>`, `<cstring>`, `<type_traits>`, and qualified `std::memset`/`std::memcpy`. (`<math.h>` retained intentionally for `src/calibration/lm_solver.cpp` compatibility.)
- **AV Rule 106 (*Should*):** `PASS`. Pointer callables validated via `if constexpr (std::is_pointer_v<Fn>)` inside `lm_fn_valid()`; bounded to 2 instantiations.

**Verdict:** `PASS`

---

### 3.5 `src/logging/crc32.h`

Verified: zero `template` declarations. Uses `constexpr` table/helpers only.

**Verdict:** `N/A`

---

### 3.6 `src/log/rc_log.cpp` — `format_signed_int<T>`

**Source location:** `src/log/rc_log.cpp#L143-L173` (file-local anonymous namespace)

#### Concrete Instantiation Manifest

| Instantiation | Build Targets | Purpose / Call Sites | Static & ABI Properties Checked |
|---|---|---|---|
| `format_signed_int<long long>` | Firmware + Host | `%lld` (`src/log/rc_log.cpp`) | Signed integral `static_assert` |
| `format_signed_int<long>` | Firmware + Host | `%ld` (`src/log/rc_log.cpp`) | Signed integral `static_assert` |
| `format_signed_int<int>` | Firmware + Host | `%d` (`src/log/rc_log.cpp`) | Signed integral `static_assert` |

#### Book-Order Rule Walkthrough

- **AV Rule 101 (*Shall*):** `PASS`. Writing the AV 102 test surfaced a real formatting bug: `rc_log("%+6d", 5)` emitted `"+    5"` instead of libc's `"    +5"`. Fixed by formatting the signed digits into `etl::string<32>` with width `0U` when a `+` or `' '` sign prefix applies, then emitting padding for left-align, zero-pad, or right-align.
- **AV Rule 102 (*Shall*):** `PASS`. Covered by `RcLog.IntSigned`, `RcLog.IntNegative`, `RcLog.SignedLong`, `RcLog.SignedLongLong`, and `RcLog.SignedForceAndSpaceFlags` (including `%+d`, `% d`, `%+ld`, `% lld`, `%+6d`, `%+06d`, and `%-+6d`).
- **AV Rule 103 (*Should*):** `PASS`. `static_assert(std::is_signed_v<T> && std::is_integral_v<T>)`.
- **AV Rule 104 (*Shall*):** `PASS`. Zero specializations.
- **AV Rule 105 (*Should*):** `PASS`. Uses qualified `etl::` calls.
- **AV Rule 106 (*Should*):** `N/A`. Pointers rejected by AV 103 `static_assert`.

**Verdict:** `PASS`

---

### 3.7 `src/active_objects/ao_telemetry_tx.h` — `rc::drain_frames<Post, Sel>` *(beyond original WB list)*

**Source location:** `src/active_objects/ao_telemetry_tx.h#L64-L97`

- **AV Rule 101 (*Shall*):** `PASS`. Checks `ring.room()` before `pump_air_to_send`, bounds by `cap`, fixed stack buffer.
- **AV Rule 102 (*Shall*):** `PASS`. 9 unit tests in `test/test_ao_telemetry_tx.cpp`.
- **AV Rule 103 (*Should*):** `PASS`. Enforces `std::is_invocable_v<Post, RadioTxEvt*>` and `std::is_invocable_v<Sel>`.
- **AV Rules 104–106:** `PASS` (zero specializations, qualified `starcom_adapt::` and `std::`).

**Verdict:** `PASS`

---

### 3.8 `include/rocketchip/ao_signals.h` — `rc::evt_cast<E>` *(beyond original WB list; approved `CAST-2` site)*

**Source location:** `include/rocketchip/ao_signals.h#L41-L50`

- **AV Rule 101 (*Shall*):** `PASS`. Single audited site for approved deviation `CAST-2` (`standards/ACCEPTED_STANDARDS_DEVIATIONS.md`). Enforces `std::is_standard_layout<E>::value`, `std::is_same_v<decltype(E::super), QEvt>`, and `offsetof(E, super) == 0`.
- **AV Rule 102 (*Shall*):** `PASS`. Directly exercised across all 9 public event structs (plus mirror structs for `ao_notify.cpp`'s internal `StationLinkEvt` and `CalIntentEvt`) by `TemplateSafety.EvtCastAllPublicEventStructs`.
- **AV Rules 103–106:** `PASS` (pointer types rejected by `offsetof`, zero specializations, qualified `std::`).

**Verdict:** `PASS`

---

### 3.9 `include/rocketchip/rc_debug.h` — `rc::dbg_impl::print<Args...>`, `rc::dbg_impl::error<Args...>` *(beyond original WB list)*

**Source location:** `include/rocketchip/rc_debug.h#L24-L53`

- **AV Rule 101 (*Shall*):** `PASS`. Enforces trivial varargs arguments and uses `if constexpr (sizeof...(Args) == 0U)` to emit `rc::rc_log("%s", fmt)` (zero `-Wformat-security` warnings).
- **AV Rule 102 (*Shall*):** `PASS`. Covered by `TemplateSafety.DebugMacrosEmitWithDebugEnabled` compiled with `-DDEBUG` (`DBG_PRINT` with and without args, `DBG_ERROR`, `DBG_STATE`).
- **AV Rule 103 (*Should*):** `PASS`. Enforces `static_assert((std::is_trivial_v<Args> && ...))`.
- **AV Rules 104–106:** `PASS` (zero specializations, qualified `rc::rc_log`, pointers valid for format strings).

**Verdict:** `PASS`

---

## 4. Remediation Summary

| Action ID | File | Rule & Severity | Fix Applied | Status |
|---|---|---|---|---|
| `T-1` | `src/log/rc_log.cpp` + `test/test_rc_log.cpp` | AV 102 (`Shall`) + AV 103 | Added `static_assert`, added `%ld`/`%lld`/`+`/`' '` tests, and fixed right-aligned `%+6d` padding bug (`"+    5"` -> `"    +5"`). | **REMEDIATED** |
| `T-2` | `src/logging/record_ring.h` + `test/test_sensor_logger.cpp` | AV 101 + AV 103 + House Rule | Added `SlotBytes > 0U`, `nullptr` guards, removed `limit == 0U` sentinel, qualified `std::memcpy`, added test. | **REMEDIATED** |
| `T-3` | `src/calibration/lm_solver.h` + `test/test_calibration_lm.cpp` | AV 101 + AV 103 | Added `lm_fn_valid()`, zero-sample & null guards, zero-init locals, `std::is_invocable*` `static_assert`s, `std::memset`/`std::memcpy`, added test. | **REMEDIATED** |
| `T-4` | `include/rocketchip/ao_signals.h` + `test/test_template_safety.cpp` | AV 102 (`Shall`) + AV 101 | Added `std::is_same_v<decltype(E::super), QEvt>` and direct test across all 9 public event structs + 2 `ao_notify` mirrors. | **REMEDIATED** |
| `T-5` | `src/math/mat.h` + `test/test_mat.cpp` | AV 102 + AV 103 + AV 105 | Added positive-dimension `static_assert`s, default-init `ScalarUpdateResult<N>` scalars, `std::sqrt`, direct `Mat24`/`Vec24` test. | **REMEDIATED** |
| `T-6` | `src/active_objects/ao_telemetry_tx.h` | AV 103 (`Should`) | Added `std::is_invocable_v` `static_assert`s for `Post` and `Sel`. | **REMEDIATED** |
| `T-7` | `include/rocketchip/rc_debug.h` + `test/test_template_safety.cpp` | AV 101 + AV 102 + AV 103 | Added `(std::is_trivial_v<Args> && ...)`, 0-arg `%s` branch clearing `-Wformat-security`, and `-DDEBUG` test. | **REMEDIATED** |

---

## 5. Inspection Verdict & Sign-Off

- **Overall inspection result:** **`PASS`** (8/8 templated files `PASS`, 1 `N/A` (`crc32.h`), 0 unapproved deviations; `CAST-2` remains the sole pre-approved deviation on `evt_cast<E>`)
- **Human sign-off (Nathan):** `Pending`
