# Git Workflow Standards

## Three Rules Before You Code

1. Run `git fetch origin`, check `git worktree list`, and read `## Active Workstreams` in `AGENT_WHITEBOARD.md`.
2. Work on a feature branch (or linked worktree), never commit `CHANGELOG.md`, `starcom/CHANGELOG.md`, or `docs/agents/LESSONS_LEARNED.md` on a branch, and allocate `R-NN` IDs in `docs/PROBLEM_REPORTS.md` against `origin/main` right before merge.
3. Wait until verification passes before editing state-of-system docs or PR states, then remove the worktree and branch (`git branch -d`) right after push.

## Branch Management

### Branch Naming

- Feature / fix branches: `<agent>/<short-topic>` or `fix/<short-topic>` (for example `grok/r63-uslp-reset`, `fix/r39-pio-backup-timer-wip`).
- Main branch: `main` (stays checked out in the primary tree; see `docs/agents/WORKTREE.md`).

### Branch Lifecycle (Clean as You Go)

1. **Sync `main`** (`git fetch origin; git pull --ff-only origin main`) and check `git worktree list` plus `AGENT_WHITEBOARD.md` (`## Active Workstreams`).
2. **Create a branch / linked worktree** for one logical chunk (`docs/agents/WORKTREE.md`).
3. **Develop and commit** verified working states (`One commit = one working state`). Keep state-of-system doc and PR updates out of commits until verification passes (`docs/agents/SESSION_CHECKLIST.md` item 5).
4. **Verify and land on `main`**: rebase onto `origin/main` if needed, run `python scripts/ci/pre_push_gate.py --bench` for firmware or gate changes, fast-forward merge into `main` in the primary tree (`git merge --ff-only <branch>`), and `git push origin main`.
5. **Clean as you go**: remove a worktree, branch, diag patch, or temporary build as soon as it is no longer needed; save uncommitted work as a patch file first. Do not leave finished worktrees for a later wrap pass.

### Cleanup After Push

When a workstream lands on `origin/main`, remove its worktree and branch right away:

```powershell
# Verify no uncommitted work remains
git -C <worktree-path> status --short

# Remove linked worktree and safe-delete local branch (-d refuses unmerged commits)
git worktree remove <worktree-path>
git branch -d <branch-name>

# Delete remote branch if it was pushed
git push origin --delete <branch-name>
```

Never use `git branch -D` unless the user explicitly approves discarding unmerged commits (save a patch file first).

Delete-after-push applies when the **workstream** is done. A long-running worktree may stay across a wrap or handoff. Do not treat wrap as teardown (`docs/agents/WORKTREE.md`).

### Duplicate or Superseded Work

If `origin/main` already landed a similar or overlapping fix before your branch merges:

- Compare both diffs and keep the stronger fix (or combine the best parts of both).
- If your unpushed commit is dropped, note the dropped commit SHA and the `main` SHA in the next related commit message (no `CHANGELOG.md` entry is needed for an unpushed drop).
- If an already-pushed commit from another agent is replaced, record that change in `CHANGELOG.md` when authorized.

### Project Log and Governance Docs on `main`

Standing procedure: `docs/agents/WORKTREE.md` — **during the sitting**, not only at wrap.

- **Strictly `main`-only:** `CHANGELOG.md`, `starcom/CHANGELOG.md`, `docs/agents/LESSONS_LEARNED.md`, and `docs/PROJECT_STATUS.md` (milestone close only). Do not stage them on a feature branch.
- **Sequential PR IDs:** Allocate or re-check new `R-NN` IDs in `docs/PROBLEM_REPORTS.md` against `origin/main` right before merge so parallel branches do not collide.
- **Governance docs (`standards/`, `docs/agents/`, `AGENTS.md`, `COUNCIL_PROCESS.md`):** Land standalone policy or process changes directly on `main` (or a short docs-only branch merged immediately) so other agents see live rules. Code-triggered updates (such as `standards/SAFETY_CRITICAL_FILES.md` or a rule tied to verified code) still ride in their trigger commit per `docs/agents/SESSION_CHECKLIST.md` item 5.

### Checking for Stale Worktrees and Branches

```powershell
git worktree list
git branch -vv
git branch --merged origin/main
```

## Commit Messages

- Use clear, descriptive messages
- Focus on "why" rather than "what"
- Format: Present tense, imperative mood
- Multi-line format for complex changes:
  ```
  Brief summary line (50 chars or less)

  Detailed explanation of changes, motivation, and context.
  Can span multiple lines.
  ```

## Landing Changes

Standard integration is local fast-forward merge into `main` in the primary tree followed by `pre_push_gate.py --bench` and `git push origin main`. GitHub pull requests are optional for external collaboration (include a summary, test plan, and issue links if used).

## Local history

- Push one logical chunk at a time (`docs/agents/SESSION_CHECKLIST.md` item 6b). Isolate safety-critical commits in their own push.
- Before the push, fix unpushed commits in place:
  - the last commit: `git commit --amend`;
  - an older unpushed commit: `git commit --fixup=<sha>`, then
    `GIT_SEQUENCE_EDITOR=: git rebase -i --autosquash <remote>/<branch>`.
- One commit = one working state: it builds, passes the host tests and holds one logical change.
- You may amend, fix up or autosquash unpushed commits without asking the repo owner.
- Never amend, rebase or squash a commit that is on the remote. Never force-push.
- Never use `--no-verify`, on commit or on push. If a hook fails, fix the cause and run the same commit or push again.
- The bench runs once per push, on the tip of the push, in the pre-push hook (`standards/HW_GATE_DISCIPLINE.md` Rule 5). On a confirmed fail the gate bisects and names the first failing commit. A bug found in an unpushed commit (by a hook, the gate, a bisect or a manual run) is fixed in that commit with `--fixup` + `--autosquash`, not in a new fix commit (`docs/agents/SESSION_CHECKLIST.md` 4c). The gate refuses a push that still holds a `fixup!`, `squash!` or `amend!` commit.
- The bench PASS notes (`refs/notes/rc-bench`) stay local. Push only from the bench PC; its worktrees share the notes. Do not push `refs/notes/*`. Notes are keyed on the firmware tree, the gate files, the compiler, picotool and pioasm versions, the Pico SDK and the CMake presets. An amend or autosquash that keeps all of these the same keeps the PASS. The gate reuses a PASS only when the same boards (USB serial) are attached. After a hardware change on the bench, push with `RC_BENCH_FRESH=1 git push`.

## Pushing Changes

- Always use `git push -u origin <branch-name>` for first push of a remote branch
- Retry on network errors (up to 4 times with exponential backoff)
- Never force-push.
