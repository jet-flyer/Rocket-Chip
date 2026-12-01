# Tracked Git hooks (RocketChip)

## One-time setup (per clone)

Run the tracked installer from Git Bash:

```bash
bash scripts/hooks/install.sh
```

It sets `core.hooksPath = scripts/hooks` (Git then ignores `.git/hooks/`), checks Git 2.36+ and `python`, and runs a matrix self-check. Hooks are versioned here; no copy step. Worktrees share the clone's config.

## Contents

| File | Purpose |
|------|---------|
| `pre-commit` | Fast gates only: `<stdio.h>` ban, clang-tidy size/CC on staged `src/**/*.cpp` (excludes CLI/dev per policy), **`ctest`** (blocks when `build_host/` is not configured), and the **flight target cross-compile** for both roles (`build_flight`, `build_station_flight`) and for both field images (`build_flight_field`, `build_station_flight_field`, `ROCKETCHIP_DEV_MODE=OFF`) when a firmware path is staged (`TRIGGER_TARGET_BUILD` from **`scripts/ci/pre_commit_matrix.py`**) or the list or its checker is staged, then the **list-completeness check** (`scripts/ci/check_elf_paths.py`: every repo file the builds used must be in `[elf]` and in exactly one of `[isolate:safety-critical]` and `[not-safety-critical]`). A failed host-test build blocks the commit. No bench. |
| `pre-push` | **Hardware gate, once per push** (`scripts/ci/pre_push_gate.py`): refuses a push that holds a `fixup!`/`squash!`/`amend!` commit, benches the tip of the push in the clean bench worktree (one automatic re-run on a FAIL, after a verified MCU reset; a NO-GO right after that reset is reported as a setup fault that blocks the push and says to USB power-cycle the board, and that if NO-GO repeats after a power-cycle the cause may be code (stop and report; the gate cannot tell the two apart); FAIL then PASS is FLAKY: logged with the date, commit and check name (no cause is looked for), blocks; a repeat flake of the same check prints "this check also flaked on <dates>", a notice only with no extra block, and, once the check has flaked on at least two different calendar days, a ready-to-file GitHub issue text (`flaky-test: <check>`, label `flaky-test`; the gate posts nothing). A first flake, and same-day repeats, stay a local log line only; push again to re-bench; a confirmed FAIL is bisected over the firmware commits of the push (a lone FAIL names no commit, and the push base is benched, not assumed good); a flaky bisect step stops the bisect as INCONCLUSIVE and names no commit) (a firmware or gate change benches BOTH roles; a change where every firmware path is in `[station-only]` benches the station only), checks the build ID (firmware-tree hash), records each tip PASS as a git note (for a radio push the radio bench writes it, only after a full 12/12 run) (`refs/notes/rc-bench`, local only: do not push notes) on the bench key (firmware tree, gate files, compiler, picotool and pioasm versions, Pico SDK, CMake presets) with the USB serial of each benched board, reuses a note only when those boards are attached, warns on push shape (a safety-critical commit alone; at most 5 firmware commits, a bench budget of floor(log2 N)+3 extra bench runs for N firmware commits, 5 for 5), and enforces the radio-push rule (the two-board radio check, `scripts/radio_link_bench.py`) when the checkout that runs the gate has that script committed and unchanged at HEAD. Does not flash: it prints the flash steps (Path 1, `picotool load -f` over USB, for both setups; then `--record-only`; then wait for LED + CDC) and the OpenOCD step with the main checkout folder (first line of `git worktree list`). Start OpenOCD from that folder, never from the bench worktree. Plan only: `python scripts/ci/pre_push_gate.py --plan`. Fresh mode (ignore all notes, after a hardware change on the bench): `RC_BENCH_FRESH=1 git push`, or `--plan --fresh`. Debug readouts: `RC_GATE_DEV=1 git push` prints extra `pre-push: [dev]` lines (reset and bench details); it changes no decision. UNTESTED ON HARDWARE (draft 2026-10-08). **PRELIMINARY (Nathan, 2026-12-01):** this push procedure (the 2026-11-30 workflow and the rev 3 changes: flaky check name and repeat notice, INCONCLUSIVE bisect, new note lines, bench budget wording) is under testing. It becomes active only after the pre-FSK plan item 3 pushes are done and Nathan says it has been tested enough. |
| `install.sh` | Tracked installer (above). |
| `post-commit` | Graphify AST rebuild (background) + project **curate** (semantic-cache re-align). Snapshot **verify is not automatic** — run `python scripts/graphify_verify.py` at milestones. |
| `graphify_pretool_bash.py` / `graphify_pretool_read.py` | Project PreToolUse (`.claude/settings.json`). **Two real bugs on Grok:** (1) Claude `hookSpecificOutput` is not Grok’s `{"decision":"allow"}` — malformed → UI fail-open exit 1; (2) `${CLAUDE_PROJECT_DIR}/...` often does not expand on Windows → Python “can’t open file” → exit 1/2. Command is workspace-relative `python scripts/hooks/...`. Grok → decision allow; Claude → optional additionalContext. Mandate also in `.grok/rules/graphify.md`. |

Clang-tidy and toolchain paths assume the Windows CMake default layout from `README`/Pico VS Code extension; edit the hook if your toolchain lives elsewhere.

**No bypass:** never use `--no-verify` (commit or push). If a hook fails, Git makes no commit or push. Fix the cause and run the same commit or push again. Fix an unpushed commit with `git commit --fixup=<sha>` + `git rebase -i --autosquash`.

**Paths:** the firmware path list is ONE tracked file, `scripts/ci/firmware_paths.txt`. The matrix, the identity gate and `cmake/rc_version.cmake` (`kFirmwareTreeId`) all read it.

## Legacy

Older clones may still have `.git/hooks/pre-commit`; remove or symlink after adopting `core.hooksPath` to avoid duplicate runs.
