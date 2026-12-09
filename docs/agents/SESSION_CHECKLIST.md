# Session Checklist

**Purpose:** Prevent incomplete handoffs, lost work, and undocumented changes between agent sessions.

**How to use this checklist:** This is a single linear document. Always begin at the top and work your way downward. When working in a later or outer scope (such as a session end), this means addressing the rules of the current scope together with its inherited inner scopes as part of the same checklist instance. Re-verify each relevant step in the current run, even if similar actions were performed earlier in the session — do not skip based on prior confirmations from outside this immediate checklist run. As each item is checked during this run, explicitly state that the item is being verified and report the outcome before moving to the next.

This is an aviation-style checklist, not one isolated “module.” If you step away, start again at the **top of the section** you are in. An outer scope **re-verifies** its inner scopes: a push re-checks Commit; a Session End / wrap will typically include a push (and therefore Commit). Scopes do not auto-chain the other way — not every commit is a push.

**This list is a check, not a license to edit.** You may read it and verify whether you have done the items. Completing a sub-task, saying “continue,” or walking this list by yourself does **not** authorize file edits.

If the user **starts a scope**, the writes that belong to that scope are allowed, with the bars in items 7–8 and Session End: commit / push / wrap (“wrap this session up,” “session end,” “I think we’re done here,” and similar) / milestone. Hard-Protected files still need the file named. Whiteboard **adds** are ok without a prompt. `PROJECT_STATUS.md` only on milestone item 13. See `PROTECTED_FILES.md` Checklist-cadence.

Initiation is by intent, not one magic phrase. Naming a protected file counts for that file. Wrap / end-session language counts for Session End **procedure** (items 9–12). It does **not** by itself mint a CHANGELOG entry — that is item 8 (opt-in, or the user named the **full wrap-up checklist**). “Session handoff” / “continue tomorrow” is Handoff (item 11), not Wrap. “Continue,” “that sub-task is done,” “clear up,” or “get back to other work” is not a wrap and does **not** mint a CHANGELOG entry.

**Detecting strong stopping points / session conclusion:** When the user indicates a strong stopping point or conclusion for the current session (examples: language like "let's wrap this session up", "wrap things up", "wrap up the session", "anything else this session?", "I think we're done here", "session end", or other clear signals that active work is wrapping up), treat this as activation of the Session End scope.

- Immediately re-read this full document.
- Execute a complete checklist instance starting from the top (re-verifying applicable Session Start items in context, then inherited Per-Commit/Per-Push rules, then the Session End items).
- Use explicit per-item verification language ("Verifying item X: ... Outcome: ...") in your reasoning and response.
- **Default behavior:** Automatically perform the full Session End procedure (including exact state note, no-broken-code check, etc.). Do not tunnel on ultra-specific wording.
- If the signal is ambiguous (e.g. the user is just finishing one narrow sub-task and has not indicated overall session end), ask clearly: "Should I run the full Session End checklist now?"

This approach focuses on user intent around a strong stopping point rather than an exhaustive list of magic phrases.

This checklist is structured as four nested scopes:

```
COMMIT  ⊂  PUSH  ⊂  SESSION_END  ⊂  MILESTONE
```

Each outer scope adds rules on top of the inner ones. Note that the scopes do not automatically chain: not every commit is followed by a push (a push always involves at least one commit, but commits can occur without an immediate push). Apply the rules only for the scopes corresponding to the actions being taken now.

A separate **Trigger-Driven Documentation Edits** section captures rules that don't follow the inheritance pattern — they fire when a session's content directly contradicts a doc, regardless of which scope-event is happening at the time.

---

## Session Start

1. Read all files referenced in `CLAUDE.md` (or equivalent agent instructions)
2. Check `PROJECT_STATUS.md` for current phase and blockers
3. Check `CHANGELOG.md` for recent changes
4. Check `AGENT_WHITEBOARD.md` for flags from previous sessions
5. If resuming interrupted work: read whiteboard notes and verify repo state matches expectations
6. Run `git fetch origin`, check `git worktree list`, and check `## Active Workstreams` in `AGENT_WHITEBOARD.md` before starting new branches or claiming open PRs (`standards/GIT_WORKFLOW.md`, `docs/agents/WORKTREE.md`).

---

## During Session

- **No arbitrary numbers.** Any numerical value (sample rates, buffer sizes, thresholds, timeouts) must be justified by a source (datasheet, SDK docs, reference implementation, forum post confirming it works). If no source exists, flag it and ask before proceeding.
- **No assumptions on unspecified decisions.** If a task or design choice isn't covered by existing docs and internet research doesn't definitively answer it, ask before implementing. "Definitively answered" means confirmed working in a credible source, not a speculative forum post.
- **Research before implementing.** Before writing code that touches hardware interfaces or sensor drivers, check relevant documentation, datasheets, and especially recent forum posts for guidelines and known issues.
- **Log as you go.** Don't batch all documentation to the end. If you discover something unexpected, note it immediately.

**Flight-path canary (only if this work is in play — not because you opened this file).** If the user has asked for, or you are about to edit, flight-critical paths (`src/flight_director/`, `src/active_objects/ao_flight_director.cpp`, `src/active_objects/ao_logger.cpp`, `src/cli/rc_os.cpp`, or firmware `[FD]` log messages), run `python scripts/bench_sim.py` **before** any of those edits. If it fails on unchanged main, the tool has rotted — fix the tool first (LL 36). How to run it (probe, OpenOCD, positive-control): `standards/HW_GATE_DISCIPLINE.md` and `docs/agents/DEBUG_PROBE_NOTES.md`. The pre-push gate runs the same script once per push for the commit being pushed; this canary is the *pre-edit* check for rot from a commit that no gate benched. Typical 2/2 run is seconds, not minutes — false positives (running once extra) are fine.

---

## Per Commit

These run on **every** `git commit`. Inherited by PUSH, SESSION_END, and MILESTONE.

1. **Verify build compiles clean.** The pre-commit hook runs host ctest. When a firmware path is staged (`scripts/ci/firmware_paths.txt` `[elf]`), it also runs the flight target cross-compile for both roles (`build_flight` = preset `vehicle-flight`, `build_station_flight` = preset `station-flight`), so every commit builds for `git bisect`. PRELIMINARY (Nathan, 2026-12-01): Each role also builds as the field image (`ROCKETCHIP_DEV_MODE=OFF`, in `build_flight_field` and `build_station_flight_field`; configure once with the command the hook prints). A staged change to `scripts/ci/firmware_paths.txt` or `scripts/ci/check_elf_paths.py` runs the same builds. After the cross-compile, the hook runs the list-completeness check (`scripts/ci/check_elf_paths.py`). The check reads the files that the builds used. If a repo file is not in `[elf]`, the commit stops: add that path to `[elf]`. If a file is in neither or both of `[isolate:safety-critical]` and `[not-safety-critical]`, the commit stops: decide with `standards/SAFETY_CRITICAL_FILES.md` and put the path in one section. This check is PRELIMINARY (Nathan, 2026-12-01). Then commit again. The hook does not run the bench; the push does (item 6). If this commit changes the pre-push gate or the pre-push hook (`scripts/ci/pre_push_gate.py`, `scripts/hooks/pre-push`), also run `python scripts/test_pre_push_gate.py`. Host ctest does not run that file. So every commit builds and passes the host tests. Item 6 says which commit the bench covers.
2. **No orphaned work.** Every file change being committed should be intentional. No half-finished edits left in the working tree from prior tool calls.
3. **No unintended deletions.** Run `git diff --stat` (or `git status --short`) and verify the diff matches what the commit is claiming to do. If files are being deleted, confirm that was intentional.
4. **Commit message.** Format: `[agent] brief description of what and why`. If a HW gate ran for this commit (bench_sim, ctest, soak, post-flash banner read), the message must cite the **observed positive-control signal**, not just the gate name. See `standards/HW_GATE_DISCIPLINE.md` Rule 3. Pure-software changes are exempt — say so explicitly in the commit message ("Verified: pure-software change, host ctest 788/788, no HW reseat required").

   A firmware commit does not cite a bench run. Cite what ran at commit time ("Verified: host ctest N/N, flight target cross-compile both roles; bench at push"). Only the bench scripts write a bench PASS record (item 6). Do not write a bench result into a commit message by hand. The gate prints the citation line for the tip of the push (item 6).

4a. **Run the hook first, and retry the same commit.** Stage the change. Dry-run the hook: `git hook run pre-commit` (or `"C:\Program Files\Git\bin\bash.exe" scripts/hooks/pre-commit`). If a gate fails, Git makes no commit. Fix the cause, stage again, and run the same commit again. Do not make a separate fix commit. Never use `--no-verify`.

4b. **Commit what you tested.** Host ctest and the cross-compile use the working tree, not the index. If the tree holds changes that this commit does not include (for example the repo owner's uncommitted work), commit from a clean worktree (`docs/agents/WORKTREE.md`). Never stash the owner's work. Do not test from a `git checkout-index` export: the submodules export as empty folders. Start OpenOCD from the **main checkout**, not from a worktree: OpenOCD started in a worktree locks that folder.
4c. **One commit = one working state.** **PRELIMINARY (Nathan, 2026-12-01).** Each commit builds, passes the host tests and holds one logical change. When you find a bug in an unpushed commit (by a hook, the gate, a bisect or a manual run), fold the fix into that commit: `git commit --fixup=<sha>`, then `GIT_SEQUENCE_EDITOR=: git rebase -i --autosquash <remote>/<branch>`. Do not stack a separate fix commit on top of it. The gate refuses a push that still holds a `fixup!`, `squash!` or `amend!` commit. Never rewrite a commit that is on the remote (`standards/GIT_WORKFLOW.md` "Local history").
5. **Doc edits wait for proof, then ride with the trigger** (see "Trigger-Driven Documentation Edits" section below). If this commit changes a fact that a state-of-system protected doc states, the doc edit goes in the same commit, not a separate one. Write the edit into the commit only after the change is proved. Do these steps in this order:
   1. Commit the code and the tests only. If a protected-doc change is necessary, write the wording as a draft. Do not commit the draft. Do not edit the doc yet. Do not commit `in-progress` edits to `docs/PROBLEM_REPORTS.md` unless work is paused or handed off before verification; allocate any new `R-NN` ID against `origin/main` right before merge.
   2. Bench the commit, with no push. Run `python scripts/ci/pre_push_gate.py --bench`. The first run builds and prints the flash steps. Flash each board as printed, then run `--bench` again. The second run benches and writes the PASS note (`refs/notes/rc-bench`). For a pure-software change, the gate says that no bench is necessary. Then host ctest is sufficient.
   3. If a doc draft exists, review it after the bench passes, and get approval where it is needed (`docs/agents/PROTECTED_FILES.md`). If there is no draft, skip this step.
   4. Put the approved edit into the trigger commit: `git commit --amend`, or `git commit --fixup=<sha>` and then `GIT_SEQUENCE_EDITOR=: git rebase -i --autosquash <remote>/<branch>`. Read the final SHAs for a CHANGELOG entry only after this step.
   5. Push with `git push origin <branch>`. Keep the benched boards attached. The push reuses the PASS note and does not bench again (item 6).

5a. **Change Impact Analysis for non-trivial changes.** Before staging a commit that touches a flight-critical path, a state-of-system protected doc, or any mechanism that other code depends on, name the dependency footprint:
   - What files or modules does the change touch?
   - What other code (or open Problem Reports in `docs/PROBLEM_REPORTS.md`) depends on what the change is modifying?
   - Which audit gates, pre-commit checks, or scripted tests does the change interact with?

   For trivial changes (typo fixes, comment-only edits, isolated single-file additions with no callers yet), this is implicit and doesn't need to be written down. For non-trivial changes, capture the answers in either (a) the commit message body, (b) a `docs/PROBLEM_REPORTS.md` row if the change closes a tracked PR, or (c) a scratch note in the dated audit report if the change is part of an audit-driven remediation cycle. Source: DO-178C change-impact-analysis principle. Catches the failure mode where a fix to one file silently invalidates an assumption another file relied on. Inserted as 5a (not 6) to preserve existing cross-references to items 6-17 in other docs.

   **Symbol-removal sub-rule.** When the commit removes a function, file, or symbol (not adds — adds are caught by callers compiling against the new symbol), the impact analysis MUST also include: (a) **callees** — grep for functions that were called only by the removed symbol and are now potentially dead (one-line grep per callee; if the callee is `static`, the compiler's `-Wunused-function` will catch it on next build); (b) **protected-doc references** — the existing trigger-driven edit rule already covers state-of-system docs that mention the removed symbol by name. The commit message body cites both walks. Per `standards/CODING_STANDARDS.md` "Scratch Tools and Dead-Code Discipline" (project policy 2026-05-22, four-persona council). Origin: R-5 Unit D's 2026-05-16 discovery of `src/telemetry/telemetry_service.cpp` orphaned for ~6 weeks because no prior commit walked for orphaned callees when its caller was migrated.

---

## Per Push

Inherits all Per Commit rules. Adds the rules below — these run **once** before `git push`, regardless of how many commits accumulated since the last push.

5b. **OpenOCD check (agent step).** Before `git push`, check whether OpenOCD is running on `127.0.0.1:3333`. It may already be running. If it is not running, start it from the main checkout (the first line of `git worktree list`) with `powershell -ExecutionPolicy Bypass -File scripts\start_openocd_pico_sdk.ps1` (`docs/agents/DEBUG_PROBE_NOTES.md`). Never start it from a worktree: the running process locks the folder it starts in. The gate prints that folder. The debug probe does not flash in this procedure; OpenOCD serves only the gate's OpenOCD check. The pre-push gate only checks for OpenOCD and fails closed. It never starts OpenOCD and never skips the bench.

6. **Bench the tip once per push.** **PRELIMINARY (Nathan, 2026-12-01):** the push procedure in items 6, 6b and 6c (the 2026-11-30 workflow and the rev 3 changes: the flaky check name and repeat notice, a flaky bisect step stops the bisect as INCONCLUSIVE, the new record lines and the bench budget wording) is under testing. It becomes active only after the pre-FSK plan item 3 pushes are done and Nathan says it has been tested enough. The pre-push hook (`scripts/hooks/pre-push`) benches the tip of the push (the commit being pushed, not HEAD). Plan first, with no build and no board: `python scripts/ci/pre_push_gate.py --plan`. Then bench without a push (item 5, step 2): `python scripts/ci/pre_push_gate.py --bench`. It does the same steps as the hook for HEAD and its upstream (`@{u}`). It does not push and does not read stdin. Then `git push`. The gate:
   - refuses the push while a `fixup!`, `squash!` or `amend!` commit is in it (item 4c);
   - warns when the push shape breaks item 6b (warning only);
   - skips the flash and the bench when a git note (`refs/notes/rc-bench`) records a PASS for the same bench key and the same boards. The bench key covers the firmware tree, the gate files, the compiler, picotool and pioasm versions, the Pico SDK (path, commit, dirty state and submodules) and the CMake presets. The note records the USB serial of each benched board. The gate reuses the note only when each of those boards is attached. A docs-only push matches. The notes stay local: push only from the bench PC (its worktrees share the notes), and do not push the notes;
   - otherwise builds the pushed commit in the clean bench worktree (`<main checkout>-bench`) and checks the build ID (firmware-tree hash, `kFirmwareTreeId`);
   - stops and names the ELF to flash when the board does not hold that build. Flash each board, then run the same command again (`--bench`, or `git push`):
     - **Path 1** (both setups; use this): `picotool load <uf2> -f --bus <bus> --address <addr>` over USB, then `python scripts/flash_elf_halt_write.py --elf <elf> --record-only` (`standards/HW_GATE_DISCIPLINE.md` Rule 5), then wait for LED and CDC. `picotool load -f` returns to the app by itself (`docs/FLASHING.md` "Picotool"). Do not send a CLI key (not `k`, not `b`): the radio bench resets the MCU of both boards itself (`--mcu-reset`: `picotool reboot -f --ser <serial>`) and checks each reset, so the link counters start at zero. This resets only the RP2350; the sensors and the radio stay powered. It is not an SWD probe reset and not a power cycle. Do not `reset halt` (`docs/FLASHING.md` rule 2).
     - **Path 2** (alternative, only the setup with the debug probe; `docs/FLASHING.md` "Iterative flash"): `python scripts/flash_elf_halt_write.py --elf <elf>`. It needs OpenOCD, started from the main checkout.
   - runs the bench for each role with `--commit <sha>`. On a tip PASS it writes the note and prints the citation line. The note also records (rev 3, preliminary): the image hash of each benched board checked against the gate build, the partner board, the reset method, a rig version string (`RC_RIG_VERSION` on the bench PC; the gate does not check it against the desk), station RSSI and SNR from the station serial log for each radio check, and "not measured" for vehicle RSSI and SNR and for the supply voltage. Put that line in the last commit or the CHANGELOG entry (Rule 3). For a radio push, `scripts/radio_link_bench.py` writes the note itself, and only after a full 12/12 run. A partial pass writes nothing. A firmware (`[elf]`) or `[gate]` change benches BOTH roles: `bench_sim.py` (vehicle) and `station_bench_sim.py` (station). Only when every firmware path is in `[station-only]` does the station bench run alone. Attach and flash both boards before a firmware push. After `--bench` passes, keep the same boards attached until `git push`. A `.md` edit put into the commit after the bench (item 5, step 4) does not change the bench key (`!**/*.md` in `scripts/ci/firmware_paths.txt`), so the push reuses the note.

   **Tip, re-run, bisect.** A tip PASS lets the push go. On a tip FAIL the gate first resets the MCU of each benched board (a verified reset: `warm_reboot_audit.py` `reboot_step`). Then it re-runs the same bench once, at once, on the same image. No approval is needed for a re-run. If the reset is not verified, or the re-run gives a NO-GO right after the reset, the push is blocked as a setup fault (like exit codes 2, 3 and 4). The gate tells you to USB power-cycle the board. **Limit:** the gate cannot tell a code-caused NO-GO from a setup fault, so a NO-GO right after a verified reset is always reported as a setup fault. If NO-GO repeats after a power-cycle, the cause may be code: stop, do not push again, and report it. That result is never a PASS, FLAKY or bisect result. FAIL then PASS is FLAKY (item 6c). The flaky log keeps the failed output. FAIL twice is a confirmed fail: the gate bisects over the firmware commits of the push (it benches the midpoint and goes into the failing half) and names the first failing commit. A bisect PASS directly next to a FAIL is benched once more before the gate trusts it. A bisect FAIL is also benched once more before the gate names its commit: one FAIL names no commit. Each re-bench resets the MCU first, as for the tip. Bisect benches write no note. The gate keeps their results for this tip, so each re-run (`--bench`, or `git push`) goes on from where the last one stopped. The base of the push (the parent of the first firmware commit) does not count as good. When the first firmware commit fails first, the gate benches the base too. If the base fails twice, the gate blocks and names no commit. **What the tip PASS does not show:** that each earlier commit works on hardware alone. Each earlier commit is covered only by the pre-commit build and host tests and by the fold rule (item 4c).

   **Fresh mode.** Use fresh mode after any hardware change on the bench: a radio board swap, or a jumper, solder or antenna change. Push with `RC_BENCH_FRESH=1 git push`. Plan with `python scripts/ci/pre_push_gate.py --plan --fresh`. Bench without a push with `python scripts/ci/pre_push_gate.py --bench --fresh`. Fresh mode ignores all bench notes. The bench key covers compiler, picotool, pioasm and Pico SDK updates, so they do not need fresh mode.

   Both roles build from one source list (`CMakeLists.txt`), so a change can build on one role and break the other. The pre-commit cross-compile covers both roles on every firmware commit. The pre-push bench tests both roles for the same reason.

6a. **Radio push.** A change to any `[radio]` path in `scripts/ci/firmware_paths.txt` is a radio push. The link has two ends: bench BOTH boards, even when only one image changed. The file list decides only which board needs a fresh flash. The other board must run a known-good image: a clean build whose firmware tree has a bench PASS note for that role, with the same air protocol (build ID check). Before a radio push:
   1. The station board is powered and runs a known-good image (clean build, bench PASS note for that role, same air protocol).
   2. Desk radio power stays at 2 dBm on both boards.
   3. The bench forces a radio HW TX timeout and sees it fire. A clean round trip alone does not prove the timeout works.
   Then the two-board round trip must pass: radio HW TX on one board, RX on the other, and back. **Under verification (PRELIMINARY, item 3 pushes):** `scripts/radio_link_bench.py` (two-board round trip, preset hops, forced TX timeout, and 2 dBm readback) is built and is being verified during the pre-FSK item 3 pushes (same preliminary status as item 6). If the gate prints `WARNING [radio-gap]` on an unverified path, treat it as an open gap and report it in the push report and bench citation. Never treat it as expected. Decided 2026-10-22: a push runs what the gate runs, and no 300 s soak is added to a push. The gate asks you to plug in and flash the boards it needs. Run the manual two-board soak (`scripts/soak_two_board.py`) only when a user asks.

6b. **Push shape (agent rule): one push = one logical chunk.** **PRELIMINARY (Nathan, 2026-12-01), same status as item 6.** A push carries one logical chunk of work. Squash the chunk to one or two logical firmware commits where you can. Every commit in the push builds and passes the host tests (item 1). The tip is a known working state on hardware:
   - Every fix that a commit depends on travels in the same push. Do not push a commit without the fix it needs.
   - At most 5 firmware commits per push. This is a bench budget: N firmware commits cost at most floor(log2 N) + 3 extra bench runs after the tip fails twice (N from 2: 4 for 2-3 commits, 5 for 4-7, 6 for 8-15, 7 for 16-31; `test_pre_push_gate.py` checks it by brute force). So 5 commits cost at most 5. A plain bisect needs fewer. Ours adds a re-bench of a PASS next to a FAIL, a re-bench of a lone FAIL, and the base bench when the first firmware commit fails first (all within the budget). A push over 5 commits gets the shape warning, which prints that push's own budget; it does not block.
   - The gate benches the tip (item 6). A tip PASS shows that the end state of the chunk works on hardware. It does not show that each earlier commit works on hardware alone (item 6, "What the tip PASS does not show").
   - Docs-only commits ride with the chunk they describe.
   - A safety-critical commit goes in a push of its own (`[isolate:safety-critical]` in `scripts/ci/firmware_paths.txt`; the path list and its reasons are in `standards/SAFETY_CRITICAL_FILES.md`; PRELIMINARY, to be approved by Nathan). Radio-adapter and turnaround commits may share a push.

   Split a push with `git push <remote> <sha>:<branch>`; `scripts/ci/split_push.py` (evaluation only, not yet permanent) prints that sequence and pushes nothing. The gate prints `WARNING [shape-max-firmware]` (more than 5 firmware commits) or `WARNING [shape-isolate]` (a safety-critical commit with other firmware commits); it does not block. A shape warning changes the push: split it. The gate does not check that the chunk carries every fix its commits depend on. You own that part of the rule: name the dependency in the commit body. **Gate wording (rule):** every hook and gate message states plainly what is not checked. A message must never say that a gap is acceptable.

6c. **Bench failure.** **PRELIMINARY (Nathan, 2026-12-01), same status as item 6.** Nothing was pushed. The gate already re-ran the failed bench once (item 6).
   - **FLAKY** (FAIL then PASS): the gate prints `WARNING [bench-flaky]`, logs it in `<git dir>/rc-bench-flaky.log`, writes no PASS note and blocks the push. Each log line has the date, the commit and the check that flaked. The gate does not look for a cause, and no root cause is asked for. When the log already has a flaky line for the same check, the gate also prints "this check also flaked on <dates>". This is a notice only: the push is blocked once, as for any flaky result, with no extra block. **Where a flake goes (preliminary, Nathan 2026-12-01).** A first flake is a local `rc-bench-flaky.log` line only, and so are repeats on the same calendar day. When the same check has flaked on at least two different calendar days, the gate prints a ready-to-file GitHub issue text (title `flaky-test: <check>`, label `flaky-test`, every logged date and commit, the bench log path). The gate does not run `gh` and posts nothing. A flaky result is never a clean pass. Push again to re-bench: the next push benches the tip again from the start. Do not start a test campaign on a flaky result unless the owner asks for one.
   - **Confirmed fail** (FAIL twice): the gate bisects and names the first failing commit. Each bisect step needs a build and a flash: the gate prints the flash steps and stops. Flash, then run the same command again (`--bench`, or `git push`); the gate goes on from where it stopped.
   - **Flaky bisect step** (one commit gives PASS and FAIL during the bisect): the bisect stops as INCONCLUSIVE. It names no commit, so the first failing commit is not known. The gate logs the flaky step and deletes the bisect state. Push again: the next push benches the tip again from the start.
   - Fix the bad commit in place (item 4c): `git commit --fixup=<sha>`, then `GIT_SEQUENCE_EDITOR=: git rebase -i --autosquash <remote>/<branch>`. Push again. The gate benches the new tip once. Never `--no-verify`.

6d. **Flight release is its own gate.** Only a tagged, bench-passed commit flies, and only after the soak test and the flight checklist run on that exact binary. A bench pass is not flight qualification (`standards/HW_GATE_DISCIPLINE.md` Rule 8).

7. **Triggered-doc edits are committed, not WIP.** If this push window produced a CHANGELOG entry, `PROJECT_STATUS.md` add, whiteboard change, or other user-allowed cadence/protected edit, those edits must be committed — not left unstaged. Do **not** invent extra protected-doc edits just to have something for this item. (The principle is "the diff and the doc are atomically consistent in git history.")

    **If this sitting is not on `main`:** `CHANGELOG.md` and `docs/agents/LESSONS_LEARNED.md` are committed on `main` in the primary tree, not in the same commit as the feature. "With the work" does not mean those two paths share the feature SHA. Detail: `docs/agents/WORKTREE.md`. Other cadence/protected edits still ride with the feature commit, in the order of item 5.

8. **CHANGELOG — opt-in.** Do **not** write an entry because you committed, pushed, merged, finished a sub-task, or judged the work significant. Write one **only** if (a) the user **asked for a CHANGELOG entry** (named `CHANGELOG.md` or said to write one), or (b) the user **explicitly asked to run the full wrap-up / Session End checklist**. Casual wrap / “merge to main” / “I think we’re done” is **not** (b). **Handoff** is not a wrap — no entry unless the user asks.

    **When:** write the entry once, as the last commit before the push. Until the push, change it with `git commit --amend`; do not add a follow-up CHANGELOG commit. Cite only commit SHAs that will not change before the push.

    **Where (sitting not on `main`):** if item 8’s when-clause is met, write that entry on `main` in the primary tree, never on the worktree/feature branch. Pushing the feature branch is not "the log is on main." `docs/agents/WORKTREE.md`.

---

## Session End (Wrap)

**Activation:** User started Wrap (see How to use). These rules run **once** for that close, plus inherited Commit / Push items. A **clean Wrap** (work for this sitting is done, no phase change) does **not** update `docs/PROJECT_STATUS.md` — that is milestone item 13 only. Whiteboard is for side / still-active rows, not a status rewrite.

**Project-log sync (sitting not on `main`):** Before wrap is done, run the log-sync check in `docs/agents/WORKTREE.md` (`git log origin/main..HEAD -- CHANGELOG.md docs/agents/LESSONS_LEARNED.md` must be empty). A wrap CHANGELOG on `main` only if item 8’s when-clause is met. Do **not** merge the feature as part of wrap. Keep-worktree is allowed.

9. **No broken code on main.** If any work in this session is incomplete, either stash it, abandon it, or commit it to a feature branch — never leave broken code on main.

**Session cleanup note:** At the end of sessions with heavy WSL or debug probe use, terminate lingering processes (e.g. `wsl --terminate Ubuntu-24.04` + kill OpenOCD). Not a formal gate.

10. **Note the exact state.** "Build compiles, sensor reads work, CLI untested" is better than "made progress" in any handoff note.

11. **Handoff notes (if applicable).** If the user has explicitly signaled that the session is being handed off (for example by saying “session handoff”, “continue tomorrow”, or similar), expand `AGENT_WHITEBOARD.md` with:
    - What was in progress
    - What's blocked and why
    - Any concerns or open questions
    - Specific files that were being worked on

    If this sitting is not on `main`, also run the WORKTREE.md log-sync check (same as wrap). No new CHANGELOG unless the user asked (item 8).

12. **Push to remote** — `git push` so work is not stranded locally. If this sitting is not on `main`: push the feature branch, **and** push `origin/main` if a hot log was written this sitting. Feature-branch push ≠ project log on `main` (`docs/agents/WORKTREE.md`).

---

## Session End: Milestone

Review from the top of this document before following the rules below. These rules run **only** when a stage closes (in addition to all earlier rules).

13. **Update `docs/PROJECT_STATUS.md`** — **this is the only checklist module that writes that file.** Milestone completion and next phase (trigger map: phase change, new/resolved blocker). Not Wrap, not Push, not Handoff, not a clean sitting close.

14. **Architecture-doc drift check against protected docs.** When a stage closes, grep the state-of-system protected architecture docs (`docs/SAD.md`, `docs/SCAFFOLDING.md`, `docs/AO_ARCHITECTURE.md`) for symbols and module paths that this stage deleted, renamed, or re-homed. The Per-Commit trigger-driven edit rule should have kept these current, but **rot detection** at milestone close is the safety net for cases where prior sessions didn't apply the principle. Pattern: `grep -n "<deleted-symbol>|<old-module-path>" docs/SAD.md docs/SCAFFOLDING.md docs/AO_ARCHITECTURE.md`. This is the legitimate retroactive-fix point — if drift is caught here, fixing it as part of stage close is in-scope. Added 2026-04-22 after the watchdog deprecation left `kWatchdogSentinel` + the `watchdog/` directory tree entry in both protected docs.

15. **Build-system audit.** Run the checks in `docs/BUILD_SYSTEM_AUDIT.md` (P1-A through P6 — dev-tool gating, self-flagged dead code, `ROCKETCHIP_SOURCES` coverage, host/target split, vendor SYSTEM classification, IVP-era scaffolding comments, toolchain versions). Added 2026-04-23 after `ud_benchmark` went undetectedly broken for 2+ weeks and 14 files drifted outside the pedantic-warning gate. Companion to item 14 — both are content-level drift checks on protected or audit-gated infrastructure.

16. **Consider `LESSONS_LEARNED.md`.** If significant debugging occurred during the stage, document it. This is trigger-driven (significant content) not cadence-driven, so most stage closes won't add an entry; some will.

17. **Full-tree clang-tidy sweep.** The pre-commit hook only gates staged files, so latent violations (oversized / over-complex functions, unchecked returns, reserved identifiers) can accumulate in files not touched stage-by-stage. At milestone/stage close, run the central gate script against the full tree:

        bash scripts/audit/full_tree_clang_tidy.sh   # no args = full tree

   This is the **same script** the pre-commit hook (Gate 2) runs per staged file, so the gated-check list (function size, cognitive complexity, unchecked return [`flash_safe_execute`], reserved-id) plus the compiler-flag-coverage check (`scripts/audit/check_warning_gate_coverage.py`, LL Entry 43) live in exactly ONE place — no longer hard-coded both here and in the hook (the dual-hardcode defect, fixed 2026-06-24; LL Entry 40). Exemptions (`src/cli/**`, `eskf_codegen.cpp`) live in the script. Needs `build/compile_commands.json` (`cmake -B build -G Ninja`). Zero warnings required for milestone closure — any new violation must be fixed/decomposed or logged as an accepted deviation in `standards/ACCEPTED_STANDARDS_DEVIATIONS.md` before the stage can close. Added 2026-04-18 after Stage L surfaced 5 latent violations (ao_logger, ao_telemetry, core1_sensor_loop, guard_evaluator_tick, flight_director_evaluate_guards) accumulated silently across earlier stages. See LL Entry 36 — "gates that only check incremental change cannot catch pre-existing rot."

17a. **Scratch-tool stale review.** Walk `tools/scratch/` for any directory whose most recent commit is older than 4 months. For each: confirm `_PURPOSE` file present and current, decide keep-or-delete in one line. The flag means "review," not "auto-delete" — a scratch tool that's still occasionally useful stays with a noted bump in date. Per `standards/CODING_STANDARDS.md` "Scratch Tools and Dead-Code Discipline" (project policy 2026-05-22, four-persona council). Pattern (Git Bash):

        for d in tools/scratch/*/; do
          last=$(git log -1 --format="%ai" -- "$d" 2>/dev/null | cut -d' ' -f1)
          [ -z "$last" ] && continue
          if [ "$(date -d "$last + 4 months" +%s)" -lt "$(date +%s)" ]; then
            echo "STALE: $d (last touched $last)"
            cat "$d/_PURPOSE" 2>/dev/null || echo "  (no _PURPOSE file)"
          fi
        done

   ArduPilot panelist's point — calendar items don't run, so this must be a checklist item that actively surfaces stale dirs each milestone close. Cheap (~30 sec to run); decisions are 1-line "keep" or "delete" per row.

17b. **Dead-code inventory.** Run `python scripts/audit/find_dead_code.py --output docs/audits/DEAD_CODE_INVENTORY_<date>.md` and walk the findings. Catches: unbuilt orphans, DCE candidates, stale build-cache .obj files, and source-list drift between `add_executable(rocketchip)` and `ROCKETCHIP_SOURCES`. Companion script: `python scripts/audit/survey_test_subjects.py` for host-test orphan-subjects (the bench-tier deletion class — tests for code that doesn't ship). High false-positive rate by design (per ArduPilot panelist's false-positive-asymmetry framing); hand-walk each finding. Added 2026-05-22 per the dead-code policy in `standards/CODING_STANDARDS.md`.

17c. **Dual-toolchain exercise (WSL pivot).** At milestone close, confirm that both the WSL Linux-FS path and the native Windows path have seen at least one full host ctest run + one hardware gate (`bench_sim.py` or `station_bench_sim.py`) since the previous milestone. If the Windows path has not been exercised, explicitly note it and decide whether to force a Windows-native run before closing the stage. This prevents silent rot of the fallback under the "try until it breaks" policy (see the WSL steady-state decision doc). Added 2026-05-28 per council review of Phase 6.

17d. **Graphify doc-graph: surface state, owner decides (prompt, never auto-run).** At milestone close, surface the graphify knowledge-graph status to the repo owner — specifically whether `graphify-out/.curate_flag.json` reports `stale_docs` (curated docs edited since their last semantic extraction) or `promote_sources` (new docs not yet curated). State the outcome explicitly per the per-item verification discipline ("Verifying 17d: .curate_flag reports ... Outcome: ..."). This is a **prompt, not a conditional action**: recommend the owner run `/graphify .` (the token-bearing LLM doc pass) only if this milestone actually changed docs that matter to the graph — a pure code-work milestone needs no semantic re-pass. The cheap path (`graphify update .` + `scripts/graphify_curate.py`, both no-LLM) already keeps code current and reconciles the curated shape on every rebuild; only the full re-extract is owner-gated. **Never auto-run `/graphify .`** — it is billed and owner-approval-gated. See `docs/tools/GRAPHIFY_USAGE.md` for the curate-filter / cache-staleness mechanism. Added 2026-06-28.

---

## Trigger-Driven Documentation Edits

**Principle:** A protected/architecture document is edited only when the session's work directly contradicts its current contents. Not on cadence. Not on stage transitions. Not "at session end" by default. Edit when — and only when — the diff has made the doc wrong.

This is the inverse of "remember to update SAD at the end" which is the pattern that produced the watchdog-deprecation drift incident (2026-04-22) and the `kWatchdogSentinel` staleness in two protected docs. "Remember at the end" relies on memory; "edit only when content-affected" relies on diff-checking, which is mechanical.

**The edit rides with the trigger.** When a code or content change makes a state-of-system doc wrong, the doc edit goes in the **same commit** as the change that triggered it. Write the edit after the change is proved (item 5 gives the order). That way `git log --follow` on the doc shows the same SHA as the code that changed it, and `git bisect` doesn't land on a "code drifted from doc" intermediate state.

### Two categories of protected docs

Protected docs come in two kinds with different edit rules.

**State-of-system docs** — content claims "this is how the system is currently structured." If code changes and the doc still says the old thing, the doc is now wrong. Update it in the trigger commit, after the proof in item 5.

**Historical-record docs** — content describes what was decided / planned / audited / completed at a moment in time. New code doesn't make historical statements wrong; it just makes them history. Do **not** update them in the trigger commit. Write a new entry / new decision doc / supersession note instead. Editing the historical content directly is a special case (typo, factual error, deliberate supersession header marking).

### Per-doc trigger map

#### State-of-system docs (update in the trigger commit)

| Doc | When the edit is forced |
|---|---|
| `docs/SAD.md` | Architecture-level facts change: AO added/removed/priorities, signal added/renamed/rerouted, queue depths, fault-handling chain, code classification, build-system identity. Implementation refactors that don't change the architecture statement don't count. |
| `docs/SCAFFOLDING.md` | Directory structure changes (file/folder added/deleted/renamed/moved). Pure file-content edits don't trigger an edit here. |
| `docs/AO_ARCHITECTURE.md` | The AO inventory or its facts (rate, priority, queue depth, sub/pub list) change. Internal AO logic refactors don't count. |
| `docs/MULTICORE_RULES.md` | A multi-core rule changes (new lesson learned, new SDK behavior, new fault pattern). Code that *applies* an existing rule doesn't trigger an update. |
| `standards/CODING_STANDARDS.md` | A standard or classification changes. New file added to the file-classification table. New deviation added/resolved (with back-reference to `ACCEPTED_STANDARDS_DEVIATIONS.md`). |
| `standards/ACCEPTED_STANDARDS_DEVIATIONS.md` (Active section only) | New active deviation added (post user-acceptance). Existing deviation's severity / scope / location changes. (Resolved section is historical-record — see below.) |
| `standards/RP2350_ERRATA.md` | New erratum encountered. Existing erratum's status (workaround applied / gap / verified) changes. |
| `standards/HW_GATE_DISCIPLINE.md` | A rule changes. New gate type covered. |
| `COUNCIL_PROCESS.md` | Council protocol changes (new persona, retired persona, process change). |
| `AGENTS.md` | Agent-instruction index changes (required-read list, key rules, includes). |
| `.claude/CLAUDE.md` | Auto-load index changes (doc added/removed from intake). |
| `standards/AK_GUIDELINES.md` | Behavioral guideline changes. |
| `docs/agents/PROTECTED_FILES.md` | Protection list changes (file added or removed from protection). |
| `docs/agents/SESSION_CHECKLIST.md` | A checklist item changes, the structure changes, or the trigger map gains/loses a doc. |
| `standards/AUDIT_GUIDANCE.md` | Master audit strategy, scope table, or file-location policy changes. |
| `README.md` | "Read First" / "Each Session" lists change. Key rules change. |
| `docs/PROJECT_STATUS.md` | Phase changes, new blocker discovered, blocker resolved, next-action changes. **Not** triggered by routine work commits within a stage. |
| `docs/PROBLEM_REPORTS.md` | New defect recorded, or a verified fix advances a PR state (after verification passes per item 5; `in-progress` only when work is paused or handed off before verification). |
| `AGENT_WHITEBOARD.md` | Active state changes — new flag/issue surfaced, row resolved (erase per the IRL-whiteboard rule), or row's status materially changes. **Not** triggered by routine work. |
| `tools/spin/*.pml` (existing models) | Firmware behavior matching a candidate SPIN extension lands — see `AGENT_WHITEBOARD.md` "Station SPIN model extensions" (multi-pending-in-flight, RadioScheduler TX-window arbitration, MAVLink parser state, `station_idle_tick` GPS poll interleave) for the in-flight list. When such firmware lands, the `.pml` edit rides in the same commit; the master gate (`run_stage_o_ao_spin.sh`) auto-discovers LTL properties so new claims pick up automatically. Codifies a discipline that would otherwise rely on memory. R-13 (2026-05-07 audit). |

#### Historical-record docs (not updated in the trigger commit)

| Doc | Edit rule |
|---|---|
| `docs/decisions/*.md` | Each decision doc is frozen on commit. If a decision is later superseded, write a **new decision doc** that supersedes the old one. Edits to existing decision docs are typo-correction or supersession-header-only. |
| `docs/audits/*.md` | Each audit is dated and frozen. New audits are new files. |
| `docs/baselines/*` | Each baseline is a frozen snapshot. New baselines are new directories/files. |
| `CHANGELOG.md` | Append-only historical event log. The current entry is state-of-system until it is pushed; after push, frozen. |
| `docs/agents/LESSONS_LEARNED.md` | Append-only. Each entry is historical. Existing entries get edits only for typo-correction or for explicit supersession headers (e.g., the LL Entry 25 "SUPERSEDED 2026-04-22" header is legitimate because it adds context to the historical record without rewriting it). |
| `standards/ACCEPTED_STANDARDS_DEVIATIONS.md` (Resolved section only) | Historical record once a deviation is marked Resolved. The Active section above is state-of-system. |

#### Mixed-mode docs

| Doc | Rule |
|---|---|
| `docs/IVP.md` | Two trigger modes: (a) **Planning entry** — when a stage is being planned, the first step of the planning session amends `IVP.md` with per-IVP entries in the project's IVP format. (b) **Closing entry** — if significant changes from the planned scope occurred during execution, amend after all the work has landed. The stage-list and "next stage" sections are state-of-system; the per-IVP entries are historical-record once the IVP ships. |
| `docs/plans/*.md` | Active plans may be edited in place (no addendum files). Completed plans are historical logs: typo fixes only. |

### How to apply

Before each commit, ask:
- Did the staged diff change any fact stated in a **state-of-system** protected doc?
  - If yes → write the wording as a draft and follow item 5. Do not edit the doc yet.
  - If no → leave it alone.
- Did the work create something new that warrants a **historical-record** entry (CHANGELOG entry, LESSONS_LEARNED entry, decision doc, audit doc)?
  - If yes, and it is **`CHANGELOG.md`** → follow item 8 (opt-in; not because you committed/pushed/merged; sitting not on `main` → write it on `main`, WORKTREE.md). Do not draft an entry just to close this question.
  - If yes, and it is another historical-record doc → write the new entry as part of THIS commit (or a focused documentation commit), still subject to the protected-file Rule (the user names the file).
  - If no → leave the historical record untouched.

### Retroactive amendment

If drift in a state-of-system protected doc is **caught later** — by a future agent, by a milestone audit, or by the user — a focused retroactive amendment is legitimate **with explicit user approval**. Without approval, the default is: flag the drift on `AGENT_WHITEBOARD.md` and continue. Don't silently fix protected-doc drift outside the trigger event.

The reason for the approval gate is that retroactive fixes look identical to "decided to start editing protected files because I felt like it" from a diff perspective. Requiring approval keeps the scope honest.

The Milestone-only Architecture-doc drift check (item 14) is a structurally-authorized retroactive-fix moment — drift caught during that check is in-scope to fix as part of the stage close, without per-edit approval, because the milestone authorization covers it.

---

## Red Flags (Stop and Ask)

- You're about to delete files you didn't create
- A build that was working now fails after your changes
- You're changing more files than the task requires
- You're picking numerical values without a source
- You're "fixing" something adjacent to the actual task
- You notice a conflict between documentation and code — flag it, don't silently resolve it
- The task would require changes to a protected file

---

*This checklist is the minimum standard. Doing less risks losing work or introducing silent regressions.*
