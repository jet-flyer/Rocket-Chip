# STARS and EdsLib pack/unpack standards audit

- **Date:** 2026-11-28
- **Author:** Hamilton
- **Scope:** Record the STARS and EdsLib clang-tidy / lizard results from the 2026-11-28 audit corpus. The audit looks at generated STARS RadioAo C and at the EdsLib flight pack/unpack and related datatype units. This report does not change firmware or vendor code.
- **Source on the audit host:** `/workspace/stars-trial/trial/standards-audit/`
- **Source on the PC:** `C:\Users\pow-w\Documents\rc-stash-archive\standards-audit-2026-11-28.zip` (lizard reports, corpus zip, tidy-out and tidy-out2 zips, `.clang-tidy`, `run_tidy.ps1`). Raw tool output stays out of `docs/reports/` (see `docs/reports/README.md`).
- **Status:** First cut. To be updated when firmer facts arrive. This is a stated exception to the usual “frozen once written” rule for this folder.

Every finding is labelled. **[Fact]** means it was read from the audit output or from the corpus or EdsLib source. **[Inference]** means it is a judgment and has not been verified.

## Method

- **[Fact]** `corpus/run_tidy.ps1` ran clang-tidy on `stars/RadioAo.c` and on each EdsLib unit listed in `corpus/edslib/FILES.txt`. A “gatefilter” pass used `-header-filter=.*(src/.+\.(h|hpp)|include/rocketchip/.*)`. An “allheaders” pass used `-header-filter=.*`.
- **[Fact]** Two EdsLib tidy trees exist. `tidy-out` is the first gatefilter/allheaders run. `tidy-out2` is a later gatefilter run that includes clang-analyzer checks.
- **[Fact]** Lizard reports are `lizard-stars.txt`, `lizard-edslib.txt`, and `lizard-warnings.txt`. The STARS lizard input was `/workspace/stars-trial/trial/gen/RadioAo.c`. The EdsLib lizard warnings were taken from `/workspace/stars-trial/edslib-src/`.
- **[Fact]** Diagnostic counts below are unique `file:line:col: warning|error: … [check]` lines. Notes and fix-it lines are not counted again.

## STARS (RadioAo C)

- **[Fact]** The gatefilter C pass (`out/stars-c-gatefilter.txt`) has **18** warnings and 0 errors.
  - 8 × `bugprone-switch-missing-default-case` and 8 × `hicpp-multiway-paths-covered`, both on `switch (e->sig)` in the eight state handlers (`RadioAo_Standby`, `RadioAo_Active`, `RadioAo_Active_Rx`, `RadioAo_Active_Tx`, `RadioAo_Applying`, `RadioAo_Applying_Writing`, `RadioAo_Applying_Watching`, `RadioAo_LinkSafe`).
  - 1 × `readability-identifier-naming` for parameter `implObj` in `RadioAo_Constructor` (suggested `impl_obj`).
  - 1 × `misc-unused-parameters` for `e` in `RadioAo_initial`.
- **[Fact]** That same gatefilter pass has no heap, `goto`, recursion, `while (true)`, or clang-analyzer null / uninitialized diagnostics.
- **[Fact]** Lizard on generated `RadioAo.c`: 12 functions, 193 NLOC, average CCN 4.8. “No thresholds exceeded (cyclomatic_complexity > 20 or length > 60 or nloc > 1000000 or parameter_count > 5)”. Warning count is 0.
- **[Fact]** A wider allheaders pass on the same file reports 135 warnings (62 in C, 73 in a C++20 parse). 90 of those are `readability-identifier-naming`. This report treats the 18 gatefilter nits as the STARS tidy result.

## EdsLib pack/unpack and related units

The phrase “about 1365 findings” matches the all-units gatefilter totals, not the pack/unpack file alone. Exact counts:

- **[Fact]** `tidy-out` gatefilter, 11 units: **1382** diagnostics (1374 warnings and 8 errors). The 8 errors are all `clang-diagnostic-error`: `'strings.h' file not found` on Windows. That is a host include-path problem, not an EdsLib rule breach.
- **[Fact]** `tidy-out2` gatefilter, 11 units (analyzer enabled; the `strings.h` errors are gone): **1393** warnings, 0 errors. Top checks: `readability-identifier-naming` 803, `cppcoreguidelines-init-variables` 259, `hicpp-signed-bitwise` 156, `readability-magic-numbers` 51, narrowing conversions 36, `readability-function-size` 28, `readability-function-cognitive-complexity` 13.
- **[Fact]** Of those 1393, `edslib_datatypedb_pack_unpack.c` accounts for **424**. The other units make up the rest (`edslib_datatypedb_api.c` 256, `edslib_datatypedb_errorcontrol.c` 157, `edslib_intfdb_api.c` 151, `edslib_intfdb_lookup.c` 130, `edslib_datatypedb_constraints.c` 106, plus smaller counts).
- **[Fact]** Recursive constraint iterator: `misc-no-recursion` on `EdsLib_DataTypeDB_ConstraintIterator_Impl` in `edslib_datatypedb_constraints.c:50` (“function is within a recursive call chain”). Lizard on the edslib-src copy of that function: 113 NLOC, CCN 22, length 126, which is over the lizard thresholds used for STARS.
- **[Fact]** `while (true)` / `while (1)` in the audited corpus (4 sites): `edslib_datatypedb_constraints.c:556` (`} while (true);`), `edslib_datatypedb_pack_unpack.c:2132` (`} while (true);`) and `:2196` (`while (1)`), `edslib_datatypedb_lookup.c:82` (`while (true)`). The full edslib-src fsw tree has three more, in units that were not in this corpus (`edslib_displaydb_api.c`, `edslib_displaydb_stringconv.c`).
- **[Fact]** Function pointers in the corpus (Power of Ten rule 9: restrict the use of function pointers). 13 typedefs. In pack/unpack: `EdsLib_Internal_PackFunc_t` and `EdsLib_Internal_UnpackFunc_t` (`edslib_datatypedb_pack_unpack.c:137` and `:142`). Also calibrators, constraint/display/datatype iterator callbacks, error-control impl, compare, and array-index callbacks in the headers.
- **[Fact]** Analyzer hits in `tidy-out2` on pack/unpack: 2 × `clang-analyzer-core.NullDereference` (`LoadPtr` at `:1005` and `:1018`), 2 × `clang-analyzer-core.uninitialized.Assign` (`:1115`, `:1133`), 3 × `clang-analyzer-core.UndefinedBinaryOperatorResult`, 1 × `clang-analyzer-core.BitwiseShift`, 6 × `clang-analyzer-deadcode.DeadStores`. One further uninitialized-value call is in `edslib_datatypedb_constraints.c:266` (`clang-analyzer-core.CallAndMessage`).
- **[Fact]** Heap: the audited corpus has no `malloc` / `calloc` / `realloc`. The Lua binding `edslib/lua/src/edslib_lua_objects.c:774` calls `malloc` and was not in the corpus. The fsw file `edslib_binding_objects.c:134` also calls `malloc` and was not in the corpus. The tool `cfecfs/eds2cfetbl/eds2cfetbl.c` also calls `malloc`.
- **[Fact]** No `goto` in the corpus or in edslib-src fsw `.c`/`.h`.
- **[Fact]** Lizard is not clean on EdsLib. `lizard-warnings.txt` has 38 warning lines on edslib-src (NLOC, CCN, length, or parameter count over the same thresholds).

## Open questions

The next step is to find out why EdsLib takes these forms, and whether that is accepted.

1. Why does EdsLib use a recursive constraint iterator, `while (true)` / `while (1)` loops, and function-pointer tables in pack/unpack and related units? Is this a required design, a leftover, or an accepted deviation?
2. Do F´ and cFS accept this EdsLib (or this subset) as-is in flight builds? If they do, which findings do they treat as accepted deviations, and in which branch or release?
3. Under which standard is EdsLib itself claimed to comply (Power of Ten, JPL-C, JSF AV C++, a NASA in-house rule, or none)? Which of the counts above would those programs reject, and which would they permit?

This report does not answer those questions. It only records the audit output. It is to be updated when firmer facts arrive.
