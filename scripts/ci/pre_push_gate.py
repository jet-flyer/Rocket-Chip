#!/usr/bin/env python3
"""Pre-push hardware gate: bench the TIP of the push once; bisect on a fail.

PRELIMINARY (Nathan, 2026-12-01): the push procedure below (rev 2 workflow
of 2026-11-30 and the rev 3 changes: flaky check name and repeat notice, bisect stops
INCONCLUSIVE on a flaky step, new record lines, bench budget wording, and
the changes of 2026-12-02: a lone bisect FAIL names no commit (E1), the
base of the push is benched (E2), a flaky log keeps the failed output
(E4), an image DIFFERS blocks (E6), a re-run resets the MCU first and a
NO-GO after that reset is a setup fault) is under testing. It becomes active only after the pre-FSK plan item 3 pushes
are done and Nathan says it has been tested enough.

UNTESTED ON HARDWARE. Draft 2026-10-08 (council answer: bench once per
push; standards/HW_GATE_DISCIPLINE.md Rule 5). Called by
scripts/hooks/pre-push. Plan-only mode (no build, no board):

    python scripts/ci/pre_push_gate.py --plan [--fresh] [<remote>]

Bench mode (no push): the same push line as --plan (HEAD, and @{u} or
zeroes), then the real gate: build, flash record check, bench and note.
It does not read stdin and does not push. The first run prints the flash
steps; after the flash, run it again to bench and write the note.

    python scripts/ci/pre_push_gate.py --bench [--fresh] [<remote>]

Fresh mode ignores every bench note and benches the push (a push with no
firmware or gate path still needs no bench). Use it after a hardware
change on the bench: radio board swap, jumper, solder or antenna change.
Git passes no options to a hook, so a real push takes an env var:

    RC_BENCH_FRESH=1 git push

`--fresh` and RC_BENCH_FRESH=1 do the same thing (also for --plan and
--bench). The release-tag check is not a bench, so fresh mode does not
change it.

Per pushed ref (stdin: <local-ref> <local-sha> <remote-ref> <remote-sha>):

 1. Find the commits being pushed (not yet on the remote) and the paths
    they change. Classify with scripts/ci/firmware_paths.txt (the list as
    stored in the pushed commit).
 1a. Leftover fold commits BLOCK: a pushed commit whose subject starts
    with "fixup! ", "squash! " or "amend! " is refused. Fold it first:
    GIT_SEQUENCE_EDITOR=: git rebase -i --autosquash <remote>/<branch>.
 2. Shape rules (AGENT rules in SESSION_CHECKLIST 6b; the gate only WARNS):
    at most MAX_FIRMWARE_COMMITS firmware commits per push. Read it as a
    bench budget: N firmware commits cost at most extra_bench_budget(N) =
    floor(log2 N) + 3 extra bench runs after the tip fails twice (N >= 2;
    4 for 2-3 commits, 5 for 4-7, 6 for 8-15, 7 for 16-31;
    test_pre_push_gate.py brute-forces every first failing commit for N =
    1 to 40). MAX_FIRMWARE_COMMITS (5) commits cost at most
    MAX_EXTRA_BENCH_RUNS (5). A plain bisect needs fewer: ours adds one
    re-bench of a PASS next to the FAIL, one re-bench of the lone FAIL, and
    the base bench of rule 2a. A push with more firmware commits gets the
    warning, which prints the budget of that push (the gate still does not
    block); a commit in an
    ISOLATE_ALONE class ([isolate:safety-critical]) goes in a push with no
    other firmware commit. Commits in the other [isolate:*] classes
    (radio adapter, turnaround) may share a push; the gate prints them as
    an info line that says what the tip bench does not show.
 2a. Push bench policy (PUSH_BENCH, Nathan 2026-11-30): "tip-bisect".
    The gate benches the TIP of the push once. A PASS lets the push go,
    and only that tip PASS writes the rc-bench note. On a FAIL the gate
    re-runs the same bench once, at once (same flash, no approval). FAIL
    then PASS is FLAKY: it is printed and logged (<git dir>/
    rc-bench-flaky.log), no note is written, and the push is blocked. Push
    again to re-bench the tip; the gate gives no other instruction. Each
    log line has the date, the commit and the check that flaked (bench
    label and failed radio steps). The gate does not look for a cause, and
    no root cause is asked. When the log already has a flaky line for the
    same check, the gate prints "this check also flaked on
    <dates>". That is a notice only: no extra block. A first flake, and
    repeats on the same calendar day, stay a local log line only. When the
    check has flaked on at least two different calendar days, the gate
    also prints a ready-to-file GitHub issue text (title "flaky-test:
    <check>", label flaky-test, every logged date and commit of the check,
    the log path). The gate does not run gh and posts nothing. FAIL
    twice is a confirmed fail: the gate bisects over the firmware commits
    of the push (bench the midpoint, go into the failing half) until it
    names the first failing commit. A bisect PASS directly next to a FAIL
    is benched once more before the gate trusts it (E2). A bisect FAIL is
    benched once more before the gate names its commit: one FAIL result
    names no commit (E1). A commit that gives
    both PASS and FAIL during the bisect is a flaky step: the bisect stops
    as INCONCLUSIVE, names no commit, logs the flaky step and deletes its
    state, so the next push benches the tip again from the start. Bisect
    benches write no note; their results are kept in <git dir>/rc-bench-bisect.json for
    this tip, so each re-run of git push goes on where the last stopped
    (the gate does not flash: it prints the flash steps for the next
    commit and blocks). The base of the push is NOT taken as good (E2). The
    base is the parent of the first firmware commit (PushPlan.base). When
    the first firmware commit is the first failing one, the gate benches the
    base too, twice as for any PASS next to a FAIL. If the base itself
    FAILS twice, the gate blocks and names no commit: the fault was there
    before this push.
    Re-runs. Each bench of a commit that already has a result (the automatic
    re-run of a tip FAIL, and each re-bench in the bisect) first resets the
    MCU of every benched board with scripts/warm_reboot_audit.py reboot_step
    (verified: the port leaves the bus and returns, and the boot marker
    moves; reset_for_rerun). A reset that cannot be verified blocks the push.
    A FAIL line that names NO-GO right after that reset is a SETUP FAULT, not
    a code result. It blocks the push like exit codes 2, 3 and 4 and says:
    USB power-cycle the board, then run the same command again (--bench, or git push). It is never a PASS, a FLAKY
    result or a bisect result.
    LIMIT: the gate cannot tell a NO-GO that code causes from a setup fault.
    A NO-GO right after a verified reset is always reported as a setup
    fault, so a code bug that causes NO-GO looks like a setup fault on every
    push. The message therefore says: if NO-GO repeats after a power-cycle,
    the cause may be code; stop and report it, do not push again.
    Debug readouts: with RC_GATE_DEV=1 the gate prints extra "pre-push:
    [dev]" lines (the re-run reset: role, serial, port, verified result,
    and similar). Off by default; it changes no decision. Set it for one
    push: RC_GATE_DEV=1 git push.
    R-75 TEMP (known issue; remove when R-75 is verified fixed): a station
    bench FAIL that station_bench_sim marks "known_issue: R-75" (the only
    failed check is the GPS shown [N/A], the GPS NACKs at 0x10, the I2C bus
    is idle and other devices answer) does not go to the re-run, FLAKY or
    bisect path. The gate logs it in <git dir>/rc-bench-known-issue.log and
    blocks with: USB power-cycle the station, then run the same command
    again. No note is written. At most R75_MAX_STOPS such stops per commit;
    a further R-75 FAIL on the same commit takes the normal path. The gate
    does not check that a power cycle happened, or that the cause is R-75
    and not new code.
    A FLAKY result keeps the failed run's output in the flaky log, indented
    under its log line (E4). The gate never writes an image check line
    that says DIFFERS into a PASS record: it blocks (E6).
    What the tip PASS does NOT show: that each earlier commit works
    on hardware alone. Those commits are covered by the pre-commit hook
    (host ctest + both cross-compiles on every commit) and the fold-commit
    refusal (1a). The alternative policy "every" benches each firmware
    commit of the push and writes a note for each (SESSION_CHECKLIST 6b,
    alternative).
 3. Bench key (scripts/firmware_tree.py, format rc-bench-key v2) = blob
    id over the arm-none-eabi-gcc, picotool and pioasm version lines, the
    Pico SDK (path, describe --dirty, HEAD, submodule status), the role
    CMake presets, and [elf]+[gate] at the pushed sha. After each build
    the gate checks that the build used those same tools and that SDK. A git note
    on refs/notes/rc-bench is reused (skip build, flash and bench) only
    when ALL of these are true:
      - it says "result: PASS";
      - its roles: line covers the roles this push needs (+ radio-link);
      - for a radio push, its radio_bench: line names the same blob of
        RADIO_LINK_BENCH as the gate's own checkout;
      - its boards: line names a USB serial for each needed board, and
        each of those serials is attached now (USB enumeration only; no
        port is opened). A swapped MCU board gives no match;
      - fresh mode is off.
    The boards: line is a record. It is not a pre-flash board-ID check.
    The USB serial follows the MCU board, so it does NOT catch a radio
    board swap, a jumper, solder or antenna change: use fresh mode.
    Notes stay LOCAL: all pushes go from the bench PC, and its worktrees
    share refs/notes. The gate never pushes notes.
 4. Roles (scripts/ci/pre_commit_matrix.match): a firmware ([elf]) or
    [gate] change benches BOTH roles. When every firmware path is in
    [station-only], only the station bench runs. ROLES below is the one
    table that maps a role to its build dir, preset, bench script and
    flash path.
    Otherwise: check out the pushed sha in the bench worktree
    (<primary>-bench, detached, clean), build each needed role there
    unless its build already has the pushed firmware-tree hash, require a
    flash record for that exact ELF (the gate does NOT flash; it prints
    the flash steps for both setups: picotool load -f over USB. The gate
    never looks for the debug probe, which is a debug-only tool),
    then run bench_sim / station_bench_sim
    with --commit <sha>.
    The radio bench (step 5) resets the MCU of both boards itself first
    (--mcu-reset: picotool reboot -f, each reset verified; sensors and
    radio stay powered), so the operator sends no CLI key for it.
 5. Radio push ([radio] path changed). The radio rule is ACTIVE when the
    gate's own checkout has RADIO_LINK_BENCH committed at HEAD and
    unchanged (radio_bench_blob). It does not look at the pushed commit,
    so it covers every sha of a split push. The script is host tooling:
    the gate runs the checkout's copy (not the bench worktree's) with
    --vehicle-serial and --station-serial of the two boards the role
    benches used. BOTH boards are benched and the two-board radio check
    must pass: 2 dBm readback on both, a forced TX timeout on the vehicle,
    a round trip, and one preset hop and back. Without the script in the
    checkout, the gate only WARNS and benches the roles the matrix names
    (both roles, because a [radio] path is a firmware path).
 5b. Expected hardware (Nathan, 2026-11-23; docs/FLASHING.md, "Expected
    hardware"). A board in boards.local.json that names a "board" profile
    (board_profiles.json, read from the pushed commit) is benched against
    that profile with --expect; without one its bench keeps the legacy
    rules. gate_inhibits.json (pushed commit) entries for the pushed-to
    branch mark a part not fitted or show a warning id as INHIBITED. A
    not-fitted part is N/A by name only while it reads absent; a failure
    (wrong chip, [FAIL]) still fails, and a part that reads present and
    healthy warns. A [radio] change requires the radio fitted and passing
    on every benched board with a profile: an absent or not-fitted radio
    BLOCKS before the bench, and a missing radio fails the bench (station
    RegVersion=0x12; vehicle T2 Radio HW GO, since the preflight VERDICT
    is Tier 1 only). This is separate from rule 5, which stays a warning
    until RADIO_LINK_BENCH exists. Missing required or expected hardware
    fails in the bench; unexpected hardware only warns.
    Warnings never block, and each carries a fixed id: shape-max-firmware,
    shape-isolate, bench-flaky, radio-gap, unknown-serial,
    no-board-serial, inhibit-unused, hw-unexpected:<role>:<part>,
    r75-known-issue (R-75 TEMP).
 6. On a tip PASS: write the git note (with expect: and na: lines when
    profiles are in use; a note is reused only for the same expect: line).
    Rev 3 lines (PRELIMINARY): image_check: per benched role (the role
    bench's banner check against the gate build), partner:, rig:
    (RC_RIG_VERSION), reset:, supply_voltage: not measured, and the RSSI
    and SNR lines (radio push: station values from the radio bench, vehicle
    not measured)
    and print the Rule 3 citation line, naming any N/A checks. For a radio
    push the radio bench writes the note itself (scripts/ci/
    bench_record.py), and only after a full 12/12 run; the gate then reads
    it back. A radio note is reused only with that 12/12 line.
 7. Release tags (refs/tags/vX.Y.Z exactly, the standards/VERSIONING.md
    "How to cut a release" form; starcom-v*, pre-*, archive/* and other
    tags are not release tags): the tagged commit must have a bench PASS
    note. Flight qualification (soak + flight
    checklist on that exact binary) is a separate gate (Rule 8).

Stdin cases (githooks pre-push): new branch (remote sha all zeroes:
commits = rev-list <local> --not --remotes=<remote>); delete (local sha
all zeroes: skipped); tag (annotated tag sha is the tag object: peeled
with <sha>^{commit}). A non-zero exit aborts the WHOLE push, every ref.

On any failure nothing is pushed. Fix unpushed commits with
`git commit --fixup=<sha>` + `git rebase -i --autosquash`. Never
--no-verify.
"""
from __future__ import annotations

import datetime
import hashlib
import json
import os
import re
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Mapping, Optional, Set, Tuple

_SCRIPTS = Path(__file__).resolve().parents[1]
for _p in (_SCRIPTS, _SCRIPTS / 'ci'):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))
import check_elf_paths as cep  # noqa: E402
import firmware_tree as ft  # noqa: E402
import pre_commit_matrix as matrix  # noqa: E402
import board_config  # noqa: E402
import bench_record  # noqa: E402

ZERO = '0' * 40
NOTES_REF = bench_record.NOTES_REF
MAX_FIRMWARE_COMMITS = 5


def extra_bench_budget(n: int) -> int:
    """Most extra bench runs after a confirmed tip FAIL for ``n`` firmware
    commits (docstring 2): floor(log2 n) + 3. Exact for n >= 2 and one above
    the true worst case for n = 1. test_pre_push_gate.py checks it by brute
    force against the implemented bisect for n = 1 to 40."""
    return n.bit_length() + 2 if n >= 1 else 0


MAX_EXTRA_BENCH_RUNS = extra_bench_budget(MAX_FIRMWARE_COMMITS)
# [isolate:*] classes that still go in a push of their own (SESSION_CHECKLIST
# 6b, Option P). Option A (no isolate rule): make this ().
ISOLATE_ALONE: Tuple[str, ...] = ('safety-critical',)
# Push bench policy (module docstring 2a): 'tip-bisect' (default) or 'every'.
PUSH_BENCH = 'tip-bisect'
# A pushed commit with one of these subject prefixes blocks the push (1a).
FOLD_PREFIXES = ('fixup! ', 'squash! ', 'amend! ')
BISECT_FILE = 'rc-bench-bisect.json'
FLAKY_LOG = 'rc-bench-flaky.log'
# Debug readouts that a typical user does not need print only with this set.
DEV_ENV = 'RC_GATE_DEV'
# standards/VERSIONING.md: annotated vMAJOR.MINOR.PATCH on the release commit.
# Anchored and exact, so starcom-v0.2.25 and v1-scratch do not match.
RELEASE_TAG = re.compile(r'^refs/tags/v\d+\.\d+\.\d+$')
RADIO_LINK_BENCH = 'scripts/radio_link_bench.py'
RADIO_LINK_BENCH_DIR = 'scripts/radio_link_bench'

# The ONE role table: role -> (build dir, CMake preset, bench script).
# Roles are named by function. No other code maps a role to these. Every role
# flashes the same way: picotool over USB (docs/FLASHING.md "Picotool").
ROLES: Dict[str, Tuple[str, str, str]] = {
    'vehicle': ('build_flight', 'vehicle-flight', 'bench_sim.py'),
    'station': ('build_station_flight', 'station-flight', 'station_bench_sim.py'),
}
_RE_TREE = re.compile(r'constexpr const char\*\s+kFirmwareTreeId\s*=\s*"([^"]*)"')
_RE_HASH = re.compile(r'constexpr const char\*\s+kGitHash\s*=\s*"([^"]*)"')
_RE_RESULT = re.compile(r'RESULT:\s*(\d+)/(\d+)\s*PASS')
# bench_sim / station_bench_sim, after the banner check against the ELF.
_RE_IMAGE = re.compile(r'^\s*image: flight-([0-9a-fA-F]+) sha256=', re.MULTILINE)
# A bench FAIL line that names NO-GO (bench_sim.preflight_nogo_message).
_RE_NOGO_FAIL = re.compile(r'^[^\n]*\bFAIL\b[^\n]*\bNO-GO\b', re.MULTILINE)

# Printed by bench_sim.py / station_bench_sim.py (_rc_test_common.board_usb_serial).
_RE_BOARD = re.compile(r'^board_usb_serial:\s*(\S+)\s*$', re.MULTILINE)
NOTE_FORMAT = bench_record.NOTE_FORMAT
FRESH_ENV = 'RC_BENCH_FRESH'
# R-75 TEMP: remove with r75_known_issue() when R-75 is verified fixed.
R75_MARKER = 'known_issue: R-75'          # printed by station_bench_sim.py
KNOWN_ISSUE_LOG = 'rc-bench-known-issue.log'
R75_MAX_STOPS = 2  # R-75 can recur right after a replug (rare): allow 2
UNKNOWN_SERIAL = 'unknown'
PRESETS: Dict[str, str] = {r: v[1] for r, v in ROLES.items()}


class GateFail(Exception):
    """Block the push with this message."""


class BenchFail(GateFail):
    """A bench ran and FAILED (exit 1): a test result, not a setup fault.
    Only this kind of fail is re-run and bisected. ``output``: the bench
    text, for the check name of a flaky log line. ``serial``: the USB serial
    of the benched board (UNKNOWN_SERIAL when the bench printed none)."""

    def __init__(self, msg: str, output: str = '', serial: str = '') -> None:
        super().__init__(msg)
        self.output = output
        self.serial = serial


def say(msg: str) -> None:
    print(f'pre-push: {msg}', flush=True)


def dev_say(msg: str) -> None:
    """A debug readout: printed only with RC_GATE_DEV=1 (dev mode)."""
    if os.environ.get(DEV_ENV) == '1':
        say(f'[dev] {msg}')


def git(repo: Path, *args: str, check: bool = True) -> str:
    r = subprocess.run(['git', *args], cwd=str(repo), capture_output=True,
                       text=True, check=False)
    if check and r.returncode != 0:
        raise GateFail(f'git {" ".join(args)} failed:\n  {r.stderr.strip()}')
    return r.stdout.strip()


def run(cmd: List[str], cwd: Path) -> None:
    """Run with output on the console; block the push on failure."""
    say('$ ' + ' '.join(cmd))
    if subprocess.run(cmd, cwd=str(cwd), check=False).returncode != 0:
        raise GateFail(f'command failed: {" ".join(cmd)}')


# ---------------------------------------------------------------------------
# 1-2. What is being pushed
# ---------------------------------------------------------------------------

@dataclass
class PushPlan:
    local_ref: str
    local_sha: str
    commits: List[str] = field(default_factory=list)
    paths: Set[str] = field(default_factory=set)
    firmware_commits: List[str] = field(default_factory=list)
    isolate: Dict[str, List[str]] = field(default_factory=dict)
    fold: List[str] = field(default_factory=list)
    base: str = ''   # parent of the first firmware commit; '' = none (root)
    vehicle: bool = False
    station: bool = False
    radio: bool = False

    @property
    def roles(self) -> List[str]:
        need = {'vehicle': self.vehicle, 'station': self.station}
        return [r for r in ROLES if need[r]]


def commits_to_push(repo: Path, remote: str, local_sha: str,
                    remote_sha: str) -> List[str]:
    args = ['rev-list', '--reverse', local_sha]
    if remote_sha != ZERO:
        if subprocess.run(['git', 'cat-file', '-e', f'{remote_sha}^{{commit}}'],
                          cwd=str(repo), capture_output=True).returncode != 0:
            raise GateFail(f'remote tip {remote_sha[:12]} is not in this clone; '
                           f'run git fetch {remote} first')
        args.append(f'^{remote_sha}')
    known = git(repo, 'remote').split()
    args += ['--not', f'--remotes={remote}' if remote in known else '--remotes']
    out = git(repo, *args)
    return [c for c in out.splitlines() if c]


def changed_paths(repo: Path, commit: str) -> List[str]:
    out = git(repo, 'diff-tree', '-r', '--root', '--no-commit-id',
              '--name-only', '-m', '--first-parent', commit)
    return [p for p in out.splitlines() if p]


def make_plan(repo: Path, remote: str, local_ref: str, local_sha: str,
              remote_sha: str) -> PushPlan:
    sections = ft.load(repo, local_sha)
    plan = PushPlan(local_ref=local_ref, local_sha=local_sha)
    plan.commits = commits_to_push(repo, remote, local_sha, remote_sha)
    for c in plan.commits:
        if git(repo, 'log', '-1', '--format=%s', c).startswith(FOLD_PREFIXES):
            plan.fold.append(c)
        paths = changed_paths(repo, c)
        plan.paths.update(paths)
        fw = [p for p in paths if matrix.is_firmware(p, sections)]
        if not fw:
            continue
        plan.firmware_commits.append(c)
        cls = sorted({k for p in fw for k in ft.classes(p, sections)})
        if cls:
            plan.isolate[c] = cls
    if plan.firmware_commits:
        plan.base = git(repo, 'rev-parse', '--verify', '-q',
                        f'{plan.firmware_commits[0]}^', check=False)
    plan.vehicle, plan.station = matrix.match(sorted(plan.paths), sections)
    plan.radio = matrix.radio(sorted(plan.paths), sections)
    return plan


def subject(repo: Path, c: str) -> str:
    return git(repo, 'log', '-1', '--format=%h %s', c)


# Warning inhibits active for the branch being pushed (gate_inhibits.json in
# the pushed commit, kind "warning"): id -> reason. Set per pushed ref.
WARN_INHIBITS: Dict[str, str] = {}


def warn(msg: str, wid: Optional[str] = None) -> None:
    """Print a warning. Warnings never block (only GateFail does). A warning
    with an id named in an active inhibit prints as INHIBITED, still shown."""
    if wid and wid in WARN_INHIBITS:
        first = msg.splitlines()[0] if msg else ''
        print(f'pre-push: INHIBITED [{wid}] ({WARN_INHIBITS[wid]}): {first}',
              flush=True)
        return
    tag = f' [{wid}]' if wid else ''
    print(f'pre-push: WARNING{tag}: {msg}', flush=True)


def check_shape(repo: Path, plan: PushPlan) -> List[str]:
    """Push shape is an AGENT rule (SESSION_CHECKLIST 6b). Warn, never block."""
    out: List[str] = []
    fw = plan.firmware_commits
    if len(fw) > MAX_FIRMWARE_COMMITS:
        listing = '\n  '.join(subject(repo, c) for c in fw)
        out.append(
            f'{len(fw)} firmware commits in one push (agent rule: at most '
            f'{MAX_FIRMWARE_COMMITS}). Bench budget of this push: up to '
            f'{extra_bench_budget(len(fw))} extra bench runs after a '
            f'confirmed tip fail ({MAX_FIRMWARE_COMMITS} commits cost at most '
            f'{MAX_EXTRA_BENCH_RUNS}). The tip bench covers the end state '
            f'only. Split the push: git push <remote> <sha>:<branch>.'
            f'\n  {listing}')
    ids = ['shape-max-firmware'] if out else []
    alone = {c: [k for k in cls if k in ISOLATE_ALONE]
             for c, cls in plan.isolate.items()}
    alone = {c: k for c, k in alone.items() if k}
    if alone and len(fw) > 1:
        lines = [f'{subject(repo, c)}  [{", ".join(k)}]' for c, k in alone.items()]
        out.append(
            'agent rule: a safety-critical commit goes in a push with no other '
            'firmware commit.\n  ' + '\n  '.join(lines))
        ids.append('shape-isolate')
    for m, wid in zip(out, ids):
        warn(m, wid)
    chunk = [c for c in plan.isolate if c not in alone]
    if chunk and len(fw) > 1:
        say(f'push is one chunk of {len(fw)} firmware commits '
            f'({len(chunk)} in a shared isolate class: '
            f'{", ".join(sorted({k for c in chunk for k in plan.isolate[c]}))}). '
            f'The bench covers the tip only. Not checked on hardware: that each '
            f'earlier commit works alone (SESSION_CHECKLIST 6b).')
    return out


def check_fold(repo: Path, plan: PushPlan) -> None:
    """Block while a fixup!/squash!/amend! commit is in the push (1a)."""
    if plan.fold:
        raise GateFail(
            'this push has commits that must be folded first (fixup!, squash! '
            'or amend!):\n  ' + '\n  '.join(subject(repo, c) for c in plan.fold)
            + '\nFold them: GIT_SEQUENCE_EDITOR=: git rebase -i --autosquash '
              '<remote>/<branch>')


# ---------------------------------------------------------------------------
# 3. Bench notes
# ---------------------------------------------------------------------------

def find_note(repo: Path, key: str) -> Optional[str]:
    r = subprocess.run(['git', 'notes', '--ref', NOTES_REF, 'show', key],
                       cwd=str(repo), capture_output=True, text=True)
    return r.stdout if r.returncode == 0 else None


def fresh_mode(argv: List[str]) -> bool:
    """--fresh, or RC_BENCH_FRESH set to anything but '', 0, false, no, off."""
    val = os.environ.get(FRESH_ENV, '').strip().lower()
    return '--fresh' in argv or val not in ('', '0', 'false', 'no', 'off')


def bench_key(repo: Path, sha: str, write: bool) -> Tuple[str, Dict[str, str]]:
    """(bench key, tool version lines) for ``sha``. Fails closed (no tool)."""
    versions = ft.tool_versions(repo, sha)
    return ft.bench_key(repo, sha, PRESETS, write=write, versions=versions), versions


def attached_board_serials() -> Optional[Set[str]]:
    """USB serials of attached RocketChip CDC ports (VID:PID as in
    _rc_test_common). Enumeration only: no port is opened, nothing is sent.
    None when pyserial is missing (then no note is reused)."""
    try:
        import serial.tools.list_ports as lp  # type: ignore
        from _rc_test_common import ROCKETCHIP_USB_PID, ROCKETCHIP_USB_VID
    except Exception:  # noqa: BLE001 - any import failure = cannot read serials
        return None
    return {i.serial_number for i in lp.comports()
            if i.vid == ROCKETCHIP_USB_VID and i.pid == ROCKETCHIP_USB_PID
            and i.serial_number}


def note_boards(note: str) -> Dict[str, str]:
    m = re.search(r'^boards: (.*)$', note, re.MULTILINE)
    out: Dict[str, str] = {}
    for item in (m.group(1).split() if m else []):
        role, _, ser = item.partition('=')
        if role and ser:
            out[role] = ser
    return out


def note_expect_line(expects: Mapping[str, Optional[Dict[str, str]]]) -> str:
    """'expect: station=imu=absent,... vehicle=...'; roles without a board
    profile are left out. '' when no role has one (legacy note)."""
    items = [f'{r}={board_config.format_expect(e)}'
             for r, e in sorted(expects.items()) if e is not None]
    return ('expect: ' + ' '.join(items)) if items else ''


def note_covers(note: str, roles: List[str], radio: bool,
                attached: Optional[Set[str]],
                expect_line: str = '',
                radio_bench: str = '') -> Tuple[bool, str]:
    """(reuse?, reason). See the module docstring, step 3. A note is reused
    only for the same expected hardware (its expect: line) and, for a radio
    push, the same radio bench script (its radio_bench: line)."""
    if 'result: PASS' not in note:
        return False, 'note is not a PASS'
    m = re.search(r'^expect: .*$', note, re.MULTILINE)
    if (m.group(0) if m else '') != expect_line:
        return False, ('expected hardware differs from the note '
                       f'({m.group(0) if m else "no expect line"} vs '
                       f'{expect_line or "no expect line"})')
    m = re.search(r'^roles: (.*)$', note, re.MULTILINE)
    have = set(m.group(1).split()) if m else set()
    need = set(roles) | ({'radio-link'} if radio else set())
    if not need <= have:
        return False, f'note covers {sorted(have)}, push needs {sorted(need)}'
    if radio and not bench_record.radio_line_ok(note):
        return False, (f'note has no full radio pass line '
                       f'({bench_record.RADIO_ROLE}: {bench_record.RADIO_PASS})')
    if radio:
        m = re.search(r'^radio_bench: (\S+)$', note, re.MULTILINE)
        noted = m.group(1) if m else ''
        if not radio_bench or noted != radio_bench:
            return False, ('radio bench script differs from the note '
                           f'({noted or "no radio_bench line"} vs '
                           f'{radio_bench or "none"})')
    boards = set(roles) | (set(ROLES) if radio else set())
    recorded = note_boards(note)
    if attached is None:
        return False, 'cannot read USB serials (pyserial missing)'
    for b in sorted(boards):
        ser = recorded.get(b)
        if not ser or ser == UNKNOWN_SERIAL:
            return False, f'note has no USB serial for the {b} board'
        if ser not in attached:
            return False, (f'{b} board {ser} from the note is not attached '
                           f'(attached: {", ".join(sorted(attached)) or "none"})')
    return True, 'boards ' + ' '.join(f'{b}={recorded[b]}' for b in sorted(boards))


# ---------------------------------------------------------------------------
# 4. Bench worktree, build, flash record
# ---------------------------------------------------------------------------

def primary_tree(repo: Path) -> Path:
    common = git(repo, 'rev-parse', '--path-format=absolute', '--git-common-dir')
    return Path(common).parent


def bench_worktree(primary: Path) -> Path:
    return primary.parent / f'{primary.name}-bench'


def prepare_worktree(primary: Path, wt: Path, sha: str) -> None:
    if not (wt / '.git').exists():
        say(f'creating bench worktree {wt} (gate-owned; do not edit it)')
        git(primary, 'worktree', 'add', '--detach', str(wt), sha)
    else:
        dirty = git(wt, 'status', '--porcelain', '--untracked-files=no')
        if dirty:
            raise GateFail(f'bench worktree {wt} has edits. It is gate-owned. '
                           f'Inspect and clean it by hand, then run the same command again (--bench, or git push).\n{dirty}')
        if git(wt, 'rev-parse', 'HEAD') != sha:
            git(wt, 'checkout', '--detach', '--quiet', sha)
    # docs/agents/WORKTREE.md: submodules do not come along.
    run(['git', 'submodule', 'update', '--init', '--recursive'], wt)


def header_value(header: Path, rx: 're.Pattern[str]') -> Optional[str]:
    if not header.is_file():
        return None
    m = rx.search(header.read_text(encoding='utf-8'))
    return m.group(1) if m else None


def build_role(wt: Path, role: str, want: str,
               keyed: Dict[str, str]) -> Tuple[Path, str]:
    bdir_name, preset = ROLES[role][:2]
    bdir = wt / bdir_name
    elf = bdir / 'rocketchip.elf'
    header = bdir / 'generated' / 'rocketchip' / 'version.h'
    if elf.is_file() and header_value(header, _RE_TREE) == want:
        say(f'{role}: reuse {elf} (firmware tree {want[:12]} unchanged)')
    else:
        if not (bdir / 'CMakeCache.txt').is_file():
            run(['cmake', '--preset', preset, '-G', 'Ninja'], wt)
        run(['cmake', '--build', str(bdir)], wt)
    got = header_value(header, _RE_TREE)
    if got != want:
        raise GateFail(f'{role}: build ID {got} != firmware tree {want} of the '
                       f'pushed commit (bench worktree must be clean)')
    check_build_tools(bdir, role, keyed, wt)
    check_list_complete(wt, bdir, role)
    return elf, header_value(header, _RE_HASH) or '?'


def check_list_complete(wt: Path, bdir: Path, role: str) -> None:
    """Every repo file this build used is in [elf] (scripts/ci/check_elf_paths.py)."""
    try:
        res = cep.check(wt, [bdir])
    except (cep.CheckError, ft.FirmwareTreeError) as exc:
        raise GateFail(f'{role}: list-completeness check failed: {exc}')
    if not res.ok:
        parts: List[str] = []
        if res.uncovered:
            parts.append(f'the build used repo files that are not in [elf] of '
                         f'{ft.LIST_REL}, so the build ID and the bench key miss them')
        if res.unclassified or res.both:
            parts.append(f'CLASSIFICATION failure: a file the build used is in neither '
                         f'or in both of [isolate:safety-critical] and '
                         f'[not-safety-critical] of {ft.LIST_REL} (decide with '
                         f'standards/SAFETY_CRITICAL_FILES.md and put it in exactly '
                         f'one section; the bench key is not affected)')
        raise GateFail(f'{role}: ' + '; and '.join(parts) + f':\n{cep.report(res)}')


def check_build_tools(bdir: Path, role: str, keyed: Dict[str, str],
                      wt: Optional[Path] = None) -> None:
    """The build must have used the compiler, picotool, pioasm and Pico SDK
    that the bench key names. Else the key would not describe the image."""
    if not ft.cache_value(bdir, 'CMAKE_C_COMPILER'):
        raise GateFail(f'{role}: CMAKE_C_COMPILER not in {bdir / "CMakeCache.txt"}')
    for tool in ft.TOOLS:
        exe = ft.tool_from_cache(tool, bdir)
        if exe is None:
            if tool == 'arm-none-eabi-gcc':
                raise GateFail(f'{role}: the compiler in {bdir / "CMakeCache.txt"} '
                               f'is not a file')
            continue   # not built yet (the SDK builds it on first use)
        try:
            got = ft.tool_version(tool, exe)
        except ft.FirmwareTreeError as exc:
            raise GateFail(f'{role}: {exc}')
        if got != keyed[tool]:
            env = ft.TOOLS[tool][0]
            raise GateFail(
                f'{role}: the build used {tool} "{got}" ({exe}), but the bench '
                f'key has "{keyed[tool]}". Set {env}={exe} so the key names '
                f'the tool the build uses, then run the same command again (--bench, or git push).')
    sdk = ft.cache_value(bdir, 'PICO_SDK_PATH')
    if not sdk:
        raise GateFail(f'{role}: PICO_SDK_PATH not in {bdir / "CMakeCache.txt"}')
    try:
        used = ft.sdk_inputs(Path(sdk), wt or bdir.parent)
    except ft.FirmwareTreeError as exc:
        raise GateFail(f'{role}: {exc}')
    for k in ft.SDK_KEYS:
        if used[k] != keyed[k]:
            raise GateFail(
                f'{role}: the build used Pico SDK {k} "{used[k]}", but the bench '
                f'key has "{keyed[k]}". Set RC_PICO_SDK={sdk} (or reconfigure the '
                f'main checkout build), then run the same command again (--bench, or git push).')



def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def flash_recorded(elf: Path) -> bool:
    sidecar = elf.with_name(elf.name + '.flashed.json')
    try:
        return json.loads(sidecar.read_text(encoding='utf-8')).get('sha256') == sha256(elf)
    except (OSError, ValueError):
        return False


def flash_skip_ok(recorded: bool, want_hash: str,
                  banner_hash: Optional[str]) -> Tuple[bool, str]:
    """A sidecar flash record is not enough to skip the flash step: the
    board must also show the expected flight-<hash> on its banner. Returns
    (ok_to_skip_flash, reason)."""
    if not recorded:
        return False, 'no flash record'
    if not banner_hash:
        return False, 'flash recorded, but the banner has no flight-<hash>'
    if (banner_hash.lower() != want_hash.lower()
            and not bench_record.same_image(banner_hash, want_hash)):
        return False, (f'flash recorded, but the board runs flight-{banner_hash}, '
                       f'not flight-{want_hash}')
    return True, 'flash already recorded'


def role_banner(role: str, cfg, ports_fn=None, peek_fn=None):
    """(banner or None, source text) for the board of ``role``. Same lookup
    order as board_config: boards.local.json, RC_<ROLE>_USB_SERIAL, then the
    banner peek (the one attached board whose banner names the role). A
    boards.local.json that lists no board for the role is never guessed
    around. The source text says which of these found the board."""
    if ports_fn is None:
        ports_fn = board_ports
    if peek_fn is None:
        try:
            from _rc_test_common import peek_banner
            peek_fn = peek_banner
        except Exception:  # noqa: BLE001
            return None, 'banner reader not importable'

    def peek(port):
        try:
            return peek_fn(port)
        except Exception:  # noqa: BLE001
            return None

    ports = ports_fn()
    want, source, strict = board_config.role_serial(role, cfg)
    if source == board_config.SOURCE_FILE:
        source = f'{source} ({board_config.config_path()})'
    if want:
        port = ports.get(want)
        if not port:
            return None, f'{source}: USB serial {want} is not attached'
        return peek(port), f'{source}: USB serial {want} -> {port}'
    if strict:
        return None, f'{source} lists no {role} board (not guessed)'
    hits = []
    for port in dict.fromkeys(ports.values()):
        b = peek(port)
        if getattr(getattr(b, 'role', None), 'value', None) == role:
            hits.append((b, port))
    if len(hits) != 1:
        return None, f'banner peek: {len(hits)} attached boards name the {role} role'
    return hits[0][0], f'banner peek: {hits[0][1]}'


def read_board_flight_hash(role: str, ports_fn=None,
                           cfg_fn=None,
                           peek_fn=None) -> Optional[str]:
    """flight-<hash> from the connect banner of the attached board for
    ``role``, or None if it cannot be read. Says which source found the
    board. (This used to read only boards.local.json, so a checkout without
    that gitignored file reported "the banner has no flight-<hash>":
    2026-12-08, a60fa62b image pre-check.)"""
    if cfg_fn is None:
        cfg_fn = board_config.load
    try:
        cfg = cfg_fn()
    except board_config.BoardConfigError:
        return None
    banner, source = role_banner(role, cfg, ports_fn, peek_fn)
    say(f'image check: {role} board: {source}')
    return getattr(banner, 'git_hash', None)


def flash_instructions(wt: Path, role: str, elf: Path,
                       picotool: str = 'picotool') -> str:
    """Flash text for one role: picotool over USB, then record the flash.
    The gate always suggests this, for both setups. It never looks for the
    debug probe (a debug-only tool)."""
    uf2 = elf.with_suffix('.uf2')
    flash = wt / 'scripts' / 'flash_elf_halt_write.py'
    return (
        f'  {role} setup (USB):\n'
        '    Flash over USB with picotool:\n'
        f'      {picotool} load {uf2} -f --bus <bus> --address <addr>\n'
        '      (-f returns to the app by itself; docs/FLASHING.md "Picotool")\n'
        '    Then record the flash:\n'
        f'      python {flash} --elf {elf} --record-only\n'
        '    Then wait for LED + CDC. Send no CLI key (not k, not b): the\n'
        '    radio bench resets the MCU of both boards itself (--mcu-reset).\n'
        '    No reset halt (docs/FLASHING.md rule 2).')


def board_ports() -> Dict[str, str]:
    """USB serial -> COM port of attached RocketChip CDC ports.
    Enumeration only."""
    try:
        import serial.tools.list_ports as lp  # type: ignore
        from _rc_test_common import ROCKETCHIP_USB_PID, ROCKETCHIP_USB_VID
    except Exception:  # noqa: BLE001
        return {}
    return {i.serial_number: i.device for i in lp.comports()
            if i.vid == ROCKETCHIP_USB_VID and i.pid == ROCKETCHIP_USB_PID
            and i.serial_number}


def early_board_check(roles: List[str], serials: Optional[Set[str]],
                      cfg_fn=lambda: None) -> None:
    """Before the build: fewer attached RocketChip ports than roles is a
    hard fail now (the bench still checks each board by banner later).
    With boards.local.json: each role's listed serial must be attached, and
    attached serials the file does not list are reported (never used).
    None (no pyserial) -> no early check."""
    try:
        cfg = cfg_fn()
    except board_config.BoardConfigError as e:
        raise GateFail(str(e))
    if serials is not None and cfg is not None:
        for u in board_config.unknown_serials(serials, cfg):
            warn(board_config.unknown_message(u), 'unknown-serial')
        up = {s.upper() for s in serials}
        for r in roles:
            ser, _, _ = board_config.role_serial(r, cfg)
            if ser is None:
                raise GateFail(f'board missing: no {r} board listed in '
                               f'{board_config.config_path()}. Add it, then run the same command again (--bench, or git push). (A skip is a fail.)')
            if ser not in up:
                raise GateFail(f'board missing: {r} board {ser} '
                               '(boards.local.json) is not attached. Attach '
                               'it, then run the same command again (--bench, or git push). (A skip is a fail.)')
        return
    if serials is not None and len(serials) < len(roles):
        raise GateFail(f'board missing: this push benches {len(roles)} board(s) '
                       f'({", ".join(roles)}) but {len(serials)} RocketChip USB '
                       'port(s) are attached. Attach and flash every board, then run the same command again (--bench, or git push). (A skip is a fail.)')


# Marks that radio_link_bench.py prints after its 2nd warm MCU reset on a short
# banner hardware count (the user, 2026-12-08). Same text as there.
SECOND_RESET_RECOVERED = 'recovered after 2nd warm reset, not a clean run'
SECOND_RESET_STILL_SHORT = 'still short after 2nd warm reset'


def second_reset_note(out: str) -> str:
    """What the 2nd warm reset showed, for the GateFail text. '' when the
    bench printed no 2nd-reset line. A recovered board still blocks the push:
    a run that needed the extra reset is never a clean first run."""
    lines = [ln.strip() for ln in out.splitlines()
             if SECOND_RESET_RECOVERED in ln or SECOND_RESET_STILL_SHORT in ln]
    if not lines:
        return ''
    if any(SECOND_RESET_STILL_SHORT in ln for ln in lines):
        head = ('The sensors did not come back after the 2nd warm reset: warm '
                'resets are exhausted. USB power-cycle the board.')
    else:
        head = ('The sensors came back after the 2nd warm reset: '
                f'{SECOND_RESET_RECOVERED}. The push is blocked; run again.')
    return head + ' (' + ' | '.join(lines) + ')'


def run_bench(wt: Path, script: str, sha: str, label: str,
              expect: Optional[Dict[str, str]] = None,
              na_out: Optional[List[str]] = None,
              extra: Optional[List[str]] = None,
              image_out: Optional[Dict[str, str]] = None) -> Tuple[str, str]:
    """(result text, USB serial of the benched board or UNKNOWN_SERIAL).
    expect: the board's expected hardware (--expect); None = legacy rules.
    na_out: collects the bench's N/A checks by name (hw_na: lines).
    image_out: gets label -> flight hash when the bench printed its
    "image: flight-<hash> sha256=" line (printed after its banner check).
    extra: more arguments for the bench script. wt is the directory whose
    scripts/ folder holds the script and the working directory of the run."""
    cmd = [sys.executable, '-u', str(wt / 'scripts' / script), '--commit', sha]
    if expect is not None:
        cmd += ['--expect', board_config.format_expect(expect)]
    cmd += list(extra or [])
    say(f'{label}: $ ' + ' '.join(cmd))
    # Stream the child live (each line echoed and flushed as it arrives) so
    # long runs such as RC_UPTIME_HOLD_S show progress; the text is still
    # collected for the result / board-serial parse below.
    env = dict(os.environ, PYTHONUNBUFFERED='1')
    p = subprocess.Popen(cmd, cwd=str(wt), stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, text=True, bufsize=1,
                         errors='replace', env=env)
    lines: List[str] = []
    for line in p.stdout:
        print(line, end='', flush=True)
        lines.append(line)
    r = subprocess.CompletedProcess(cmd, p.wait())
    out = ''.join(lines)
    if r.returncode == 2:
        second = second_reset_note(out)
        if second:
            raise GateFail(f'{label}: exit 2, short hardware count. {second} '
                           f'The push needs a clean first run: a skip is a fail.')
        raise GateFail(f'{label}: exit 2 (board not found / tool self-check / '
                       f'watchdog). The push needs this bench: a skip is a fail.')
    if r.returncode == 3:
        raise GateFail(f'{label}: exit 3 (board uptime did not rise: frozen '
                       f'firmware; or no banner / uptime reading after retries; or '
                       f'port lost mid-check and not back within RC_PORT_WAIT_S). '
                       f'Hard fail; the USB fault block above names which.')
    if r.returncode == 4:
        raise GateFail(f'{label}: exit 4 (board uptime dropped during the uptime '
                       f'check: the board reset). Hard fail; '
                       f'see the USB fault block above.')
    if r.returncode == 1:
        failed_ser = _RE_BOARD.findall(out)
        raise BenchFail(f'{label}: FAIL (exit 1)', output=f'[{label}]\n{out}',
                        serial=failed_ser[-1] if failed_ser else UNKNOWN_SERIAL)
    if r.returncode != 0:
        raise GateFail(f'{label}: FAIL (exit {r.returncode})')
    m = _RE_RESULT.search(out)
    b = _RE_BOARD.findall(out)
    if not b:
        warn(f'{label}: no board_usb_serial line. The note records '
             f'"{UNKNOWN_SERIAL}", so it is never reused.', 'no-board-serial')
    img = _RE_IMAGE.findall(out)
    if img and image_out is not None:
        image_out[label] = img[-1]
    for line in out.splitlines():
        line = line.strip()
        if line.startswith(board_config.HW_NA_PREFIX) and na_out is not None:
            na_out.append(f'{label}: ' + line[len(board_config.HW_NA_PREFIX):].strip())
        elif line.startswith(board_config.HW_WARN_PREFIX):
            wid, _, what = line[len(board_config.HW_WARN_PREFIX):].strip().partition(' ')
            warn(f'{label}: {what} (a warning only; Nathan 2026-11-23)', wid)
    return (f'{m.group(1)}/{m.group(2)} PASS' if m else 'PASS'), (b[-1] if b else UNKNOWN_SERIAL)


RADIO_GAP = (
    'RADIO PUSH: this push changes radio/link code ([radio] in\n'
    'scripts/ci/firmware_paths.txt). The two-board radio check is NOT done:\n'
    f'{RADIO_LINK_BENCH} is not committed and unchanged at HEAD of the\n'
    'checkout that runs this gate.\n'
    'This push is NOT radio-benched. The radio change is NOT verified on\n'
    'air. This is an open gap. Report it in the push report and in the\n'
    'bench citation (SESSION_CHECKLIST 6a).')


def radio_bench_blob(repo: Path) -> Optional[str]:
    """Blob/tree id of RADIO_LINK_BENCH (and RADIO_LINK_BENCH_DIR if present)
    at HEAD of the gate's own checkout, or None when not committed there or
    the working copy differs from HEAD (changed, staged or untracked). The
    gate runs this copy, so the id says which script produced a bench PASS."""
    r = subprocess.run(['git', 'rev-parse', '--verify', '--quiet',
                        f'HEAD:{RADIO_LINK_BENCH}'], cwd=str(repo),
                       capture_output=True, text=True)
    if r.returncode != 0 or not r.stdout.strip():
        return None
    st = subprocess.run(['git', 'status', '--porcelain', '--',
                         RADIO_LINK_BENCH, RADIO_LINK_BENCH_DIR],
                        cwd=str(repo), capture_output=True, text=True)
    if st.returncode != 0 or st.stdout.strip():
        return None
    shim = r.stdout.strip()
    pkg = subprocess.run(['git', 'rev-parse', '--verify', '--quiet',
                          f'HEAD:{RADIO_LINK_BENCH_DIR}'], cwd=str(repo),
                         capture_output=True, text=True)
    if pkg.returncode == 0 and pkg.stdout.strip():
        return hashlib.sha256(f'{shim}\n{pkg.stdout.strip()}\n'.encode()).hexdigest()
    return shim


def radio_rule_active(repo: Path) -> bool:
    """The blocking radio rule is on when the gate's own checkout has the
    two-board radio bench (radio_bench_blob). It does not depend on the
    pushed sha: the script is host tooling, so a push of an older sha of a
    split push is checked too."""
    return radio_bench_blob(repo) is not None


# ---------------------------------------------------------------------------
# Expected hardware (board_profiles.json + gate_inhibits.json, Nathan 2026-11-23)
# ---------------------------------------------------------------------------

def committed_file(repo: Path, sha: str, name: str) -> Optional[str]:
    """scripts/ci/<name> as committed in sha (the pushed tree, not the
    working tree), or None when that commit has no such file."""
    r = subprocess.run(['git', 'show', f'{sha}:scripts/ci/{name}'], cwd=str(repo),
                       capture_output=True, text=True, encoding='utf-8')
    return r.stdout if r.returncode == 0 else None


def load_inhibits(repo: Path, sha: str, branch: str,
                  today: datetime.date) -> List['board_config.Inhibit']:
    """Active inhibits for a push to branch; sets WARN_INHIBITS and prints
    every active and date-expired entry, so nothing is silenced unseen."""
    WARN_INHIBITS.clear()
    text = committed_file(repo, sha, board_config.INHIBITS_FILE)
    if text is None:
        return []
    try:
        rows = board_config.parse_inhibits(text)
    except board_config.BoardConfigError as e:
        raise GateFail(str(e))
    active, expired = board_config.active_inhibits(rows, branch, today)
    for x in expired:
        say(f'inhibit expired {x.until}, not applied: {x.kind} {x.target} '
            f'({x.reason}). Remove it from {board_config.INHIBITS_FILE}.')
    for x in active:
        until = f', until {x.until}' if x.until else ', until the branch merges'
        say(f'inhibit active for {branch}: {x.kind} {x.target} ({x.reason}{until})')
        if x.kind == 'warning':
            WARN_INHIBITS[x.target] = x.reason
    return active


def banner_profile(board_text: Optional[str], role: str, profiles) -> Optional[str]:
    """Profile name for the "Board:" text of a banner, or None. A profile
    matches when its name with spaces for underscores (feather_rp2350 ->
    "feather rp2350") is in the banner text and the profile is for ``role``.
    Exactly one match counts; two is no answer."""
    t = (board_text or '').lower()
    hits = [n for n, p in profiles.items()
            if p.role == role and n.lower().replace('_', ' ') in t]
    return hits[0] if len(hits) == 1 else None


def role_expectations(repo: Path, sha: str, roles: List[str],
                      active: List['board_config.Inhibit'],
                      cfg_fn=board_config.load, ports_fn=None, peek_fn=None,
                      required: bool = False
                      ) -> Dict[str, Optional[Dict[str, str]]]:
    """role -> expected hardware for its bench. The board profile of each
    role comes from board_config's lookup order: the "board" key in
    boards.local.json; without that file, the "Board:" text of the banner
    of the board found by RC_<ROLE>_USB_SERIAL or by the banner peek. A
    config file with no entry for the role is not guessed around. Each
    answer says its source.
    required: the push needs hardware expectations (radio code, or a
    not-fitted inhibit). A role whose profile cannot be worked out is then
    a hard FAIL. Otherwise it is a WARNING and the bench keeps its legacy
    rules (no --expect). An entry in the file that names no "board" is an
    explicit choice of the legacy rules, and says so (required still fails)."""
    try:
        cfg = cfg_fn()
    except board_config.BoardConfigError as e:
        raise GateFail(str(e))
    out: Dict[str, Optional[Dict[str, str]]] = {r: None for r in roles}
    cfg_name = str(board_config.config_path())
    text = committed_file(repo, sha, board_config.PROFILES_FILE)
    try:
        profiles = board_config.parse_profiles(text) if text is not None else None
        for r in roles:
            entry = (next((b for b in cfg.values() if b.role == r), None)
                     if cfg is not None else None)
            name: Optional[str] = None
            src = ''
            why = ''
            explicit_legacy = False
            if cfg is not None:
                if entry is None:
                    why = f'{board_config.SOURCE_FILE} ({cfg_name}) lists no {r} board (not guessed)'
                elif entry.board:
                    name, src = entry.board, f'{board_config.SOURCE_FILE} ({cfg_name})'
                else:
                    why = f'the {r} entry in {cfg_name} names no board profile'
                    explicit_legacy = True
            else:
                banner, bsrc = role_banner(r, None, ports_fn, peek_fn)
                btext = getattr(banner, 'board', None)
                if profiles is not None and btext:
                    name = banner_profile(btext, r, profiles)
                if name is not None:
                    src = f'banner "Board: {btext}" ({bsrc})'
                else:
                    why = (f'no {board_config.SOURCE_FILE} and the banner ({bsrc}) '
                           f'names no known {r} board profile (Board: {btext!r})')
            if name is None:
                if required:
                    raise GateFail(
                        f'{r}: the expected hardware cannot be worked out: {why}. '
                        f'This push needs hardware expectations (radio code, or a '
                        f'not-fitted inhibit), and the gate does not skip them. '
                        f'Name the board in {board_config.SOURCE_FILE}, or attach '
                        f'the board so its banner names it, then run the same '
                        f'command again (--bench, or git push).')
                if explicit_legacy:
                    say(f'{r}: {why}: legacy bench rules (no --expect)')
                else:
                    warn(f'{r}: expected hardware unknown ({why}); its bench '
                         f'uses the legacy rules and gets no --expect',
                         f'hw-expect-unknown:{r}')
                continue
            if profiles is None:
                raise GateFail(f'{r}: board profile {name} needed, but {sha[:12]} '
                               f'has no scripts/ci/{board_config.PROFILES_FILE}')
            if name not in profiles:
                raise board_config.BoardConfigError(
                    f'{r} board profile {name!r} is not in '
                    f'{board_config.PROFILES_FILE} ({", ".join(sorted(profiles))})')
            out[r] = board_config.expectations(profiles[name], r, active)
            say(f'{r} expected hardware ({name}, from {src}): '
                f'{board_config.format_expect(out[r])}')
    except board_config.BoardConfigError as e:
        raise GateFail(str(e))
    return out


def radio_needs_radio(expects: Mapping[str, Optional[Dict[str, str]]]
                      ) -> Dict[str, Optional[Dict[str, str]]]:
    """A [radio] change requires a radio on every benched board that has a
    profile: an optional radio becomes fitted for this push (Nathan
    2026-11-23: a missing radio is not a fail, but radio code needs a radio).
    Returns the updated expectations; an absent or not-fitted radio blocks.
    Both benches then fail a missing radio: the station on RegVersion, the
    vehicle on its T2 Radio HW line (bench_sim.judge_preflight_radio)."""
    out: Dict[str, Optional[Dict[str, str]]] = {}
    off = []
    for r, e in sorted(expects.items()):
        if e is None:
            raise GateFail(f'this push changes radio/link code ([radio] in '
                           f'firmware_paths.txt), which needs a radio, but there '
                           f'is no expected hardware for the {r} board, so the '
                           f'radio cannot be required. The gate does not skip it.')
        if e['radio'] in (board_config.ABSENT, board_config.NOT_FITTED):
            off.append(f'{r} ({e["radio"]})')
        out[r] = dict(e, radio=board_config.FITTED)
    if off:
        raise GateFail(f'this push changes radio/link code ([radio] in '
                       f'firmware_paths.txt), which needs a radio, but the radio '
                       f'is {" and ".join(off)} on the benched board. Fit it (and '
                       f'drop any not-fitted inhibit), then run the same command again (--bench, or git push).')
    for r, e in out.items():
        if e is not None:
            say(f'{r}: radio code changed, so the radio is required for this push')
    return out


# ---------------------------------------------------------------------------
# Per-ref handling
# ---------------------------------------------------------------------------

def handle_tag(repo: Path, local_ref: str, local_sha: str) -> None:
    if not RELEASE_TAG.match(local_ref):
        return
    # Annotated tag: local_sha is the tag object. Peel to the commit before
    # the note lookup. A tag on a tree/blob has no commit: nothing to gate.
    commit = git(repo, 'rev-parse', '--verify', '--quiet',
                 f'{local_sha}^{{commit}}', check=False)
    if not commit:
        say(f'{local_ref}: tag does not point at a commit; no bench rule.')
        return
    note = find_note(repo, bench_key(repo, commit, write=True)[0])
    if not note or 'result: PASS' not in note:
        raise GateFail(f'{local_ref}: release tag on {commit[:12]}, which has no '
                       f'bench PASS note. Only a bench-passed commit is tagged.')
    say(f'{local_ref}: bench PASS note found for {commit[:12]}.')
    say('A bench pass is not flight qualification: run the soak test and the '
        'flight checklist on this exact binary (HW_GATE_DISCIPLINE Rule 8).')


# ---------------------------------------------------------------------------
# Push bench policy: tip, re-run, bisect (module docstring 2a)
# ---------------------------------------------------------------------------

def bisect_next(fw: List[str], results: Mapping[str, List[str]],
                base: Optional[str] = None) -> Tuple[str, Optional[str]]:
    """Next bisect move over the firmware commits ``fw`` (oldest first).
    ``results``: commit -> bench results in order ('PASS' / 'FAIL').
    ``base``: the commit before fw[0]; None when there is none (root commit).
    Returns ('none', None) with no known FAIL, ('bench', c) for the next
    midpoint (or for the base), ('rebench', c) for one more run of a lone
    result that the gate does not trust yet, ('base-bad', base) when the
    base FAILS twice, or ('found', c) for the first failing commit.
    Trust rules (PRELIMINARY, 2026-12-02): a FAIL names a commit only after
    two FAIL runs (E1); a PASS directly below the FAIL needs two PASS runs;
    the base is not assumed good (E2): when fw[0] is the first failing
    commit the base needs two PASS runs too. A commit with any FAIL counts
    as failing here; the gate itself stops INCONCLUSIVE before it asks for a
    move with a commit that has both PASS and FAIL (push_bench_tip_bisect)."""
    if base is not None:
        b = results.get(base, [])
        if 'FAIL' in b:
            return ('rebench', base) if b.count('FAIL') < 2 else ('base-bad', base)
    fails = [i for i, c in enumerate(fw) if 'FAIL' in results.get(c, [])]
    if not fails:
        return 'none', None
    hi = min(fails)
    lo = -1
    for i in range(hi - 1, -1, -1):
        if 'PASS' in results.get(fw[i], []):
            lo = i
            break
    if hi - lo > 1:
        return 'bench', fw[(lo + hi) // 2]
    if lo >= 0:
        if results[fw[lo]].count('PASS') < 2:
            return 'rebench', fw[lo]
    elif base is not None:
        b = results.get(base, [])
        if 'PASS' not in b:
            return 'bench', base
        if b.count('PASS') < 2:
            return 'rebench', base
    if results[fw[hi]].count('FAIL') < 2:
        return 'rebench', fw[hi]
    return 'found', fw[hi]


def _git_dir_file(repo: Path, name: str) -> Path:
    return Path(git(repo, 'rev-parse', '--path-format=absolute',
                    '--git-common-dir')) / name


def _read_bisect(repo: Path, tip: str) -> Dict[str, object]:
    try:
        data = json.loads(_git_dir_file(repo, BISECT_FILE).read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return {}
    return data if data.get('tip') == tip else {}


def load_bisect(repo: Path, tip: str) -> Dict[str, List[str]]:
    """Bench results kept for this tip (empty for any other tip)."""
    return {k: list(v) for k, v in _read_bisect(repo, tip).get('results', {}).items()}


def load_bisect_outputs(repo: Path, tip: str) -> Dict[str, str]:
    """The output of the first FAIL run of each commit, kept for this tip
    (E4: a flaky log line keeps the failed output)."""
    return {k: str(v) for k, v in _read_bisect(repo, tip).get('outputs', {}).items()}


def save_bisect(repo: Path, tip: str, results: Mapping[str, List[str]],
                outputs: Optional[Mapping[str, str]] = None) -> None:
    """``outputs`` None keeps the outputs already kept for this tip."""
    kept = dict(outputs) if outputs is not None else load_bisect_outputs(repo, tip)
    _git_dir_file(repo, BISECT_FILE).write_text(
        json.dumps({'tip': tip, 'results': dict(results), 'outputs': kept},
                   indent=1) + '\n', encoding='utf-8')


_RE_FAILED_STEP = re.compile(r'^\s*failed (\S+?):', re.MULTILINE)
_RE_FLAKY_LINE = re.compile(r'^(\d{4}-\d{2}-\d{2})\S* FLAKY \S+ runs=\S+ check=(\S+)',
                            re.MULTILINE)
_RE_FLAKY_FULL = re.compile(r'^(\S+) FLAKY (\S+) runs=\S+ check=(\S+)(.*)$',
                            re.MULTILINE)


def flaky_check_id(output: str) -> str:
    """Which check flaked: the bench label of the failed run ('[vehicle
    bench]' header -> 'vehicle-bench'), plus the failed radio steps
    ('radio-link:forced-tx-timeout'). 'unknown' without a label."""
    first = (output or '').splitlines()[:1]
    if not first or not (first[0].startswith('[') and first[0].endswith(']')):
        return 'unknown'
    cid = first[0][1:-1].strip().replace(' ', '-')
    steps = sorted(set(_RE_FAILED_STEP.findall(output)))
    return cid + (':' + ','.join(steps) if steps else '')


def earlier_flake_dates(log_text: str, check: str) -> List[str]:
    """Dates of earlier flaky log lines for the same check (oldest first,
    each date once). An 'unknown' check never matches."""
    if check == 'unknown':
        return []
    out: List[str] = []
    for m in _RE_FLAKY_LINE.finditer(log_text or ''):
        if m.group(2) == check and m.group(1) not in out:
            out.append(m.group(1))
    return out


def flake_entries(log_text: str, check: str) -> List[Tuple[str, str]]:
    """(date, commit) of every flaky log line for ``check``, oldest first.
    An 'unknown' check never matches."""
    if check == 'unknown':
        return []
    return [(m.group(1)[:10], m.group(2)) for m in _RE_FLAKY_FULL.finditer(log_text or '')
            if m.group(3) == check]


def flaky_issue_text(check: str, entries: List[Tuple[str, str]], log_path: Path) -> str:
    """Ready-to-file GitHub issue for a check that flaked on two or more different days. Printed
    only; the gate does not run gh and posts nothing (Nathan 2026-12-01)."""
    rows = '\n'.join(f'    - {d} commit {c}' for d, c in entries)
    return (f'Ready-to-file GitHub issue (the gate does not post it):\n'
            f'    title: flaky-test: {check}\n'
            f'    label: flaky-test\n'
            f'    body:\n'
            f'    The bench check {check} flaked (FAIL then PASS on the same image) '
            f'{len(entries)} times:\n{rows}\n'
            f'    Bench log: {log_path}\n'
            f'    Not known: why it failed. The gate looks for no cause.')


def log_flaky(repo: Path, sha: str, runs: List[str], detail: str,
              output: str = '') -> None:
    """FLAKY = FAIL then PASS on the same image. Printed, logged, never a
    clean pass. ``output``: the failed run's bench text, for the check name.
    A check that flaked before gets a notice with the earlier dates: a
    notice only, no extra block and no root cause asked (Nathan 2026-12-01).
    The failed run's output is kept in the log, indented under its line
    (E4); an indented line is never read as a log line."""
    check = flaky_check_id(output)
    log_file = _git_dir_file(repo, FLAKY_LOG)
    try:
        old_text = log_file.read_text(encoding='utf-8')
    except OSError:
        old_text = ''
    before = earlier_flake_dates(old_text, check)
    stamp = datetime.datetime.now().astimezone().isoformat(timespec='seconds')
    entries = flake_entries(old_text, check) + [(stamp[:10], sha)]
    # Issue text only once the check has flaked on two different days.
    issue = (flaky_issue_text(check, entries, log_file)
             if before and len({d for d, _ in entries}) >= 2 else '')
    warn(f'FLAKY bench on {subject(repo, sha)}: runs {" then ".join(runs)} on the '
         f'same image. A flaky result is not a clean pass: no bench note is '
         f'written. {detail}\n  Check: {check}.'
         + (f'\n  Notice: this check also flaked on {", ".join(before)} '
            f'(rc-bench-flaky.log). A notice only: the push is blocked once, '
            f'as for any flaky result.' + ('\n  ' + issue if issue else '')
            if before else '')
         + '\n  Not checked: why the run failed. The gate looks for no cause.'
         + (f'\n  The failed output is kept in {log_file}.' if output else ''),
         'bench-flaky')
    with log_file.open('a', encoding='utf-8') as f:
        f.write(f'{stamp} FLAKY {sha} runs={",".join(runs)} check={check} {detail}\n')
        for line in (output or '').splitlines():
            f.write(f'    {line}\n')


_RE_FAIL_LOG = re.compile(r'^bench_fail_log: (.+)$', re.M)


def r75_known_issue(repo: Path, sha: str, role: str, exc: BenchFail) -> None:
    """R-75 TEMP. A station bench FAIL that station_bench_sim marked as the
    known R-75 GPS latch: log it and block with a power-cycle instruction
    (GateFail), so it never reaches the re-run, FLAKY or bisect path. On the
    (R75_MAX_STOPS + 1)th match for the same commit, warn and return: the
    FAIL then takes the normal path. Any other FAIL returns at once."""
    if role != 'station' or R75_MARKER not in (exc.output or ''):
        return
    log = _git_dir_file(repo, KNOWN_ISSUE_LOG)
    text = log.read_text(encoding='utf-8') if log.is_file() else ''
    n = sum(1 for ln in text.splitlines() if f' R-75 {sha} ' in f'{ln} ') + 1
    m = _RE_FAIL_LOG.search(exc.output or '')
    fail_log = m.group(1).strip() if m else '-'
    stamp = datetime.datetime.now().astimezone().isoformat(timespec='seconds')
    with log.open('a', encoding='utf-8') as f:
        f.write(f'{stamp} R-75 {sha} stop={n} log={fail_log}\n')
    if n > R75_MAX_STOPS:
        warn(f'station bench FAIL on {sha[:12]} matches known issue R-75 for '
             f'the {n}th time, after {R75_MAX_STOPS} power-cycle stops. It '
             f'takes the normal path now (re-run, then bisect). Log: '
             f'{fail_log}.', 'r75-known-issue')
        return
    raise GateFail(
        f'station bench FAIL on {sha[:12]} matches known issue R-75 (station '
        f'PA1010D GPS at 0x10 does not answer; I2C bus idle; other devices '
        f'answer). No re-run, no FLAKY line, no bisect, no note. USB '
        f'power-cycle the station (unplug, plug in), then run the same command '
        f'again (--bench, or git push). Stop {n} of {R75_MAX_STOPS} for this '
        f'commit; a further R-75 FAIL on it takes the normal path. Not '
        f'checked: that the board was power-cycled, or that the cause is R-75 '
        f'and not new code. Log: {fail_log}; count: '
        f'{log}.')


@dataclass
class BenchCtx:
    """What every bench of one push shares (computed once from the tip)."""
    plan: PushPlan
    roles: List[str]
    expects: Dict[str, Optional[Dict[str, str]]]
    expect_line: str
    fresh: bool
    boards: Dict[str, str] = field(default_factory=dict)  # role -> USB serial seen


def tip_results_view(fw: List[str], tip: str,
                     results: Mapping[str, List[str]]) -> Dict[str, List[str]]:
    """A tip that is not a firmware commit has the bench key of the last
    firmware commit, so its results count for that commit."""
    view = {k: list(v) for k, v in results.items()}
    if fw and tip not in fw and tip in view:
        view[fw[-1]] = view.get(fw[-1], []) + view[tip]
    return view


def bench_one(repo: Path, ctx: BenchCtx, sha: str, record: bool) -> None:
    """Build ``sha`` in the bench worktree, require its flash record, run
    the role benches and (radio push) the radio bench. Raises BenchFail on
    a bench FAIL, GateFail on anything else that stops the bench. With
    ``record`` a PASS writes the rc-bench note (radio push: the radio bench
    writes it after 12/12 and the gate reads it back)."""
    plan = ctx.plan
    key, versions = bench_key(repo, sha, write=True)
    primary = primary_tree(repo)
    wt = bench_worktree(primary)
    early_board_check(ctx.roles, attached_board_serials(), cfg_fn=board_config.load)
    prepare_worktree(primary, wt, sha)
    want = ft.elf_tree_id(wt, sha)
    built: Dict[str, Tuple[Path, str]] = {r: build_role(wt, r, want, versions)
                                          for r in plan.roles}
    if plan.radio:
        # The link has two ends: both boards must run this firmware tree.
        for r in ROLES:
            if r not in built:
                built[r] = build_role(wt, r, want, versions)
    # Flash with the picotool whose version is in the bench key.
    picotool = str(ft.resolve_tool('picotool', repo, sha))
    # A sidecar flash record is not enough: also read the board banner.
    # The record can say the ELF was flashed while the board runs another
    # image (W2b bench, 2026-12-05).
    need = []
    skip_why: Dict[str, str] = {}
    for r, (elf, img) in built.items():
        ok, why = flash_skip_ok(flash_recorded(elf), img,
                                read_board_flight_hash(r))
        if not ok and why == 'no flash record':
            why = f'no flash record (expected {elf.name}.flashed.json in {elf.parent})'
        if ok:
            skip_why[r] = why
        else:
            need.append(r)
            skip_why[r] = why
    for r in built:
        if r in need:
            say(f'{r} flash transport: USB (picotool load -f, over USB) ({skip_why[r]})')
        else:
            say(f'{r} flash transport: {skip_why[r]}')
    missing = [flash_instructions(wt, r, built[r][0], picotool) for r in need]
    if missing:
        canary = ('\nIf flashing both boards, flash the easier-to-recover board '
                  'in your current desk setup first and confirm CDC + banner '
                  'before flashing the second.' if len(missing) > 1 else '')
        raise GateFail(f'flash the build of {sha[:12]} (picotool over USB, '
                       'for each setup), record it, wait LED+CDC (docs/FLASHING.md), '
                       'then run the same command again (--bench, or git push). '
                       f'The gate does not flash.{canary}\n'
                       + '\n'.join(missing))

    results: Dict[str, str] = {}
    boards: Dict[str, str] = {}
    na: List[str] = []
    images: Dict[str, str] = {}
    for r in built:
        try:
            results[r], boards[r] = run_bench(wt, ROLES[r][2], sha, f'{r} bench',
                                              expect=ctx.expects.get(r), na_out=na,
                                              image_out=images)
        except BenchFail as exc:
            if exc.serial and exc.serial != UNKNOWN_SERIAL:
                ctx.boards[r] = exc.serial
            r75_known_issue(repo, sha, r, exc)  # R-75 TEMP
            raise
        if boards[r] != UNKNOWN_SERIAL:
            ctx.boards[r] = boards[r]
    stamp = datetime.datetime.now().astimezone().isoformat(timespec='seconds')
    rng = f'{plan.commits[0][:12]}..{plan.commits[-1][:12]}' if plan.commits else '-'
    roles_line = list(results) + ([bench_record.RADIO_ROLE] if plan.radio else [])
    lines = [NOTE_FORMAT, 'result: PASS', f'date: {stamp}',
             f'commit: {sha}', f'firmware_tree: {want}',
             f'range: {rng} ({len(plan.commits)} commits)',
             f'roles: {" ".join(roles_line)}',
             'boards: ' + ' '.join(f'{r}={s}' for r, s in boards.items())]
    radio_blob = radio_bench_blob(repo) or '' if plan.radio else ''
    if plan.radio:
        lines.append(f'radio_bench: {radio_blob}')
    if ctx.expect_line:
        lines.append(ctx.expect_line)
    lines += [f'na: {x}' for x in na]
    lines += [f'{t}: {v}' for t, v in versions.items()]
    lines.append('preset: ' + ' '.join(f'{r}={p}' for r, p in sorted(PRESETS.items())))
    if ctx.fresh:
        lines.append('fresh: yes')
    lines += [f'{r}: {res} image flight-{built[r][1]}' for r, res in results.items()]
    lines += record_lines(built, images, plan.radio)
    if plan.radio:
        # The radio bench is host tooling: run the gate checkout's copy (the
        # bench worktree has the pushed sha, which may be older than the
        # script). Same boards as the role benches. It reboots both boards
        # itself and, for the tip, writes the note on a full 12/12.
        say(f'radio link bench: {RADIO_LINK_BENCH} blob {radio_blob[:12]} '
            f'from the gate checkout {repo}')
        same = [a for r, f in (('vehicle', '--vehicle-serial'),
                               ('station', '--station-serial'))
                for a in ((f, boards[r]) if boards.get(r, UNKNOWN_SERIAL)
                          != UNKNOWN_SERIAL else ())]
        extra = same + ['--mcu-reset', '--picotool', picotool,
                        '--vehicle-image', built['vehicle'][1],
                        '--station-image', built['station'][1]]
        # We only reach here when flash_skip_ok passed for every built
        # role: the sidecar matched and this run banner-verified the
        # boards (just flashed, or the record plus a matching banner).
        # The radio bench then skips its own image read for those boards.
        verified = [r for r in built if r not in need]
        if verified:
            extra += ['--image-verified-by-flash', ','.join(verified)]
        base_file = _git_dir_file(repo, 'rc-bench-record-base.txt')
        if record:
            base_file.write_text('\n'.join(lines) + '\n', encoding='utf-8')
            extra += ['--record-key', key, '--record-base', str(base_file)]
        try:
            results['radio-link'], _ = run_bench(repo, Path(RADIO_LINK_BENCH).name,
                                                 sha, 'radio link', extra=extra)
        finally:
            if record:
                base_file.unlink(missing_ok=True)
        if record:
            note = find_note(repo, key) or ''
            if not (bench_record.radio_line_ok(note) and f'commit: {sha}' in note):
                raise GateFail(f'radio link bench passed but wrote no 12/12 record on '
                               f'bench key {key[:12]}. Not a full run: no PASS. '
                               f'The radio bench writes the record only for a full '
                               f'12/12 run (no --include-125, no missing step) in '
                               f'which the flight-<hash> of BOTH boards was read and '
                               f'equals the gate build; an image hash that was not '
                               f'read also writes no record.')
    elif record:
        # One note writer: the same bench_record.write_note the radio bench
        # uses (same path for a push and for --bench).
        try:
            bench_record.write_note(repo, key, lines)
        except RuntimeError as exc:
            raise GateFail(f'could not write the bench note: {exc}')
    cite = ', '.join(f'{r} {res}' + (f' (flight-{built[r][1]})' if r in built else '')
                     for r, res in results.items())
    na_cite = f'; N/A (not fitted): {"; ".join(na)}' if na else ''
    if record:
        say(f'PASS {sha[:12]}. Rule 3 citation for the last commit or CHANGELOG entry:')
        print(f'  Verified at push: {cite}; firmware tree {want[:12]}; range {rng}'
              f'{na_cite}.', flush=True)
    else:
        say(f'PASS {sha[:12]} (bisect bench, no note): {cite}{na_cite}.')


def record_lines(built: Mapping[str, Tuple[Path, str]],
                 images: Mapping[str, str], radio: bool) -> List[str]:
    """Rev 3 note lines (PRELIMINARY): image check of each benched board
    against the gate build, the partner board, rig, reset method, and the
    values the bench does not measure. ``images``: '<role> bench' -> the
    flight hash the role bench printed after its banner check. A board that
    runs another image than the gate build is a setup fault: it raises
    GateFail, so no DIFFERS line can reach a PASS record (E6)."""
    out: List[str] = []
    for r, (_, want) in built.items():
        got = images.get(f'{r} bench')
        if got and bench_record.same_image(got, want):
            out.append(f'image_check: {r} flight-{got} = gate build flight-{want} '
                       f'(banner read by the {r} bench)')
        elif got:
            raise GateFail(
                f'image check: the {r} board runs flight-{got}, not the gate '
                f'build flight-{want} (image DIFFERS). A setup fault, not a code '
                f'result: no PASS record is written. Flash the gate build, '
                f'record the flash, then run the same command again (--bench, or git push).')
        else:
            out.append(f'image_check: {r}: NOT read from the board (no flight-'
                       f'<hash> in its banner); flash record of flight-{want} only')
    other = [r for r in ROLES if r not in built]
    out.append('partner: ' + (
        f'{", ".join(other)} not benched in this push; its image is not checked'
        if other else 'both boards benched; each is the partner of the other '
        '(image_check lines)'))
    out.append(bench_record.rig_line(os.environ))
    if not radio:
        out += [bench_record.NO_RESET_LINE, bench_record.STATION_RF_NO_RADIO_LINE,
                bench_record.VEHICLE_RF_LINE]
    out.append(bench_record.SUPPLY_LINE)
    return out


def reboot_board(role: str, serial: str, port: str, picotool: str) -> bool:
    """One verified MCU reset (picotool reboot -f --ser), the same step as
    radio_link_bench.mcu_reset: scripts/warm_reboot_audit.reboot_step."""
    import warm_reboot_audit as wra
    board = wra.Board(port=port, usb_serial=serial)
    return wra.reboot_step(
        'mcu-reset', f'{role} picotool reboot -f', board,
        lambda: wra._popen([picotool, 'reboot', '-f', '--ser', serial]),
        wra.PICOTOOL_TIMEOUT_S, wra.PICOTOOL_RESET_SETTLE_S)


def reset_for_rerun(repo: Path, ctx: BenchCtx, sha: str, reboot=None,
                    ports_fn=None, cfg_fn=None) -> None:
    """Reset the MCU of every benched board before a re-run, each a verified
    reset (reboot_step). Only the RP2350 resets; sensors and radio stay
    powered. Raises GateFail (a setup fault that blocks the push) when a
    board has no known USB serial, is not attached, or its reset is not
    verified. ``reboot(role, serial, port) -> bool``, ``ports_fn`` and
    ``cfg_fn`` are for host tests."""
    cfg_fn = cfg_fn or board_config.load
    ports_fn = ports_fn or board_ports
    try:
        cfg = cfg_fn()
    except board_config.BoardConfigError as e:
        raise GateFail(str(e))
    attached = {s.upper(): (s, p) for s, p in ports_fn().items()}
    picotool = ''
    for role in (r for r in ROLES if r in ctx.roles):
        ser = board_config.role_serial(role, cfg)[0] or ctx.boards.get(role)
        if not ser:
            raise GateFail(
                f're-run: no USB serial known for the {role} board, so its MCU '
                f'cannot be reset first (picotool needs --ser). Name the board '
                f'in boards.local.json, USB power-cycle it, then run the same command again (--bench, or git push).')
        if ser.upper() not in attached:
            raise GateFail(f're-run: the {role} board {ser} is not attached. '
                           f'Attach it, USB power-cycle it, then run the same command again (--bench, or git push).')
        real, port = attached[ser.upper()]
        if reboot is None:
            picotool = picotool or str(ft.resolve_tool('picotool', repo, sha))
            ok = reboot_board(role, real, port, picotool)
        else:
            ok = reboot(role, real, port)
        dev_say(f're-run reset: {role} serial {real} port {port} verified={ok}')
        if not ok:
            raise GateFail(
                f're-run: the MCU reset of the {role} board {real} was not '
                f'verified (see the lines above). A setup fault, not a code '
                f'result. USB power-cycle the board, then run the same command again (--bench, or git push).')


def bench_rerun(repo: Path, ctx: BenchCtx, sha: str) -> None:
    """Re-run the bench of ``sha`` on the same image after a verified MCU
    reset (``reset_for_rerun``). A bench FAIL that names NO-GO right after
    that reset is a SETUP FAULT: GateFail, like exit codes 2, 3 and 4. It is
    never a PASS, a FLAKY result or a bisect result. Any other BenchFail
    goes on as a normal FAIL. No note is written."""
    reset_for_rerun(repo, ctx, sha)
    try:
        bench_one(repo, ctx, sha, False)
    except BenchFail as exc:
        if _RE_NOGO_FAIL.search(exc.output or ''):
            raise GateFail(
                f'{sha[:12]}: NO-GO right after a verified MCU reset. A setup '
                f'fault (a warm reset can leave the sensors NO-GO), not a code '
                f'result: no PASS, no FLAKY, no bisect result. USB power-cycle '
                f'the board (unplug, plug in), then run the same command again (--bench, or git push). If NO-GO '
                f'repeats after a power-cycle, the cause may be code, not '
                f'setup: stop, do not push again, and report it.')
        raise


def bench_twice_on_fail(repo: Path, ctx: BenchCtx, sha: str, record: bool
                        ) -> Tuple[List[str], str]:
    """Bench ``sha``; on a FAIL re-run it once at once (same image, no
    approval, after a verified MCU reset: ``bench_rerun``). Returns (run
    results, output of the first failed run). The results are ['PASS'],
    ['FAIL', 'FAIL'] or ['FAIL', 'PASS'] (FLAKY). A FLAKY run writes no
    note: the re-run is benched with record=False."""
    try:
        bench_one(repo, ctx, sha, record)
        return ['PASS'], ''
    except BenchFail as exc:
        say(f'bench FAIL on {sha[:12]} ({exc}). Re-running once, same image, '
            f'after a verified MCU reset.')
        first = getattr(exc, 'output', '')
    try:
        bench_rerun(repo, ctx, sha)
        return ['FAIL', 'PASS'], first
    except BenchFail as exc:
        say(f'bench FAIL again on {sha[:12]} ({exc}): confirmed fail.')
        return ['FAIL', 'FAIL'], first


def push_bench_tip_bisect(repo: Path, ctx: BenchCtx) -> None:
    plan = ctx.plan
    tip, fw = plan.local_sha, plan.firmware_commits
    base = plan.base or None
    results = load_bisect(repo, tip)
    outputs = load_bisect_outputs(repo, tip)
    if not results:
        runs, fail_out = bench_twice_on_fail(repo, ctx, tip, record=True)
        if runs == ['PASS']:
            save_bisect(repo, tip, {}, {})
            # The tip has the bench key of the last firmware commit.
            n = max(len(fw) - 1, 0)
            say(f'tip PASS: the end state of this push works on the bench. Not '
                f'checked on hardware: the {n} earlier firmware commit(s) one by '
                f'one (the pre-commit hook built and host-tested each).')
            return
        if runs == ['FAIL', 'PASS']:
            log_flaky(repo, tip, runs, 'Tip of the push.', fail_out)
            raise GateFail(f'tip {tip[:12]} is FLAKY on the bench (FAIL then PASS). '
                           'It is logged; no note was written. Push again to re-bench: '
                           'the next push benches the tip again from the start.')
        results = {tip: runs}
        outputs = {tip: fail_out}
        save_bisect(repo, tip, results, outputs)
        if len(fw) <= 1 and base is None:
            raise GateFail(f'tip {tip[:12]} FAILED the bench twice. It is the only '
                           'commit of the push that changes firmware or gate '
                           'paths ([elf] or [gate] in firmware_paths.txt) and '
                           'there is no earlier commit to bisect to: fix it in '
                           'place (commit --amend, or --fixup + autosquash), '
                           'then run the same command again (--bench, or git push).')
        say(f'tip FAILED twice: bisecting over {len(fw)} firmware commits'
            f'{" and the base of the push" if base else ""}.')
    while True:
        mixed = [k for k, v in results.items() if 'PASS' in v and 'FAIL' in v]
        if mixed:
            _git_dir_file(repo, BISECT_FILE).unlink(missing_ok=True)
            raise GateFail(
                f'bisect INCONCLUSIVE: {subject(repo, mixed[0])} gave both PASS and '
                f'FAIL ({"/".join(results[mixed[0]])}) on the same image. The '
                f'bisect stopped and names no commit: which commit fails first is '
                f'not known. The flaky step is logged and the bisect state is '
                f'deleted. Push again: the next push benches the tip again from '
                f'the start.\nBisect results for tip {tip[:12]}: '
                + '; '.join(f'{k[:12]}={"/".join(v)}' for k, v in results.items()))
        view = tip_results_view(fw, tip, results)
        move, c = bisect_next(fw, view, base)
        if move == 'found':
            raise GateFail(
                f'bisect: first failing commit is {subject(repo, c)}.\n'
                f'Fold its fix into it: git commit --fixup={c[:12]}, then '
                f'GIT_SEQUENCE_EDITOR=: git rebase -i --autosquash <remote>/<branch>, '
                f'then run the same command again (--bench, or git push); the new tip is benched once.\n'
                f'Bisect results for tip {tip[:12]}: '
                + '; '.join(f'{k[:12]}={"/".join(v)}' for k, v in results.items()))
        if move == 'base-bad':
            raise GateFail(
                f'bisect: the base of the push, {subject(repo, c)}, FAILED the '
                f'bench twice. The gate names no commit of this push: the fault '
                f'was there before it, or the bench setup is bad. USB power-cycle '
                f'the boards and push again; if the base still fails, fix the '
                f'base first.\nBisect results for tip {tip[:12]}: '
                + '; '.join(f'{k[:12]}={"/".join(v)}' for k, v in results.items()))
        if move == 'none':
            raise GateFail('bisect state has no FAIL for this tip; delete '
                           f'{_git_dir_file(repo, BISECT_FILE)} and push again.')
        say(f'bisect: {"re-bench (a lone result is not trusted yet)" if move == "rebench" else "bench"} '
            f'{subject(repo, c)}'
            f'{" (the base of the push)" if c == base else ""}')
        fail_out = ''
        try:
            if view.get(c):
                bench_rerun(repo, ctx, c)
            else:
                bench_one(repo, ctx, c, record=False)
            got = 'PASS'
        except BenchFail as exc:
            say(f'bisect bench FAIL on {c[:12]} ({exc}).')
            got = 'FAIL'
            fail_out = getattr(exc, 'output', '')
        prev = results.setdefault(c, [])
        prev.append(got)
        if got == 'FAIL':
            outputs.setdefault(c, fail_out)
        save_bisect(repo, tip, results, outputs)
        if 'PASS' in prev and 'FAIL' in prev:
            log_flaky(repo, c, prev, f'Bisect of tip {tip[:12]}: bisect stopped, '
                      f'INCONCLUSIVE.', outputs.get(c, ''))


def push_bench_every(repo: Path, ctx: BenchCtx) -> None:
    """Alternative policy: each firmware commit needs its own PASS note."""
    attached = attached_board_serials()
    blob = radio_bench_blob(repo) or ''
    for c in ctx.plan.firmware_commits:
        key, _ = bench_key(repo, c, write=True)
        note = None if ctx.fresh else find_note(repo, key)
        if note and note_covers(note, ctx.plan.roles, ctx.plan.radio, attached,
                                ctx.expect_line, blob)[0]:
            say(f'{c[:12]}: bench note {key[:12]} covers it: skip.')
            continue
        runs, fail_out = bench_twice_on_fail(repo, ctx, c, record=True)
        if runs == ['FAIL', 'PASS']:
            log_flaky(repo, c, runs, 'Policy every.', fail_out)
            raise GateFail(f'{subject(repo, c)}: bench FLAKY (FAIL then PASS). '
                           'It is logged; no note was written. Push again to '
                           're-bench.')
        if runs != ['PASS']:
            raise GateFail(f'{subject(repo, c)}: bench {"/".join(runs)}. Fix it in '
                           'place (--fixup + autosquash), then run the same command again (--bench, or git push).')
    say(f'every firmware commit benched: {len(ctx.plan.firmware_commits)}/'
        f'{len(ctx.plan.firmware_commits)}')


def handle_branch(repo: Path, remote: str, local_ref: str, local_sha: str,
                  remote_sha: str, plan_only: bool, fresh: bool = False,
                  remote_ref: str = '') -> None:
    plan = make_plan(repo, remote, local_ref, local_sha, remote_sha)
    if not plan.commits and fresh and not plan_only:
        say(f'already on remote; --bench --fresh benching HEAD ({local_sha[:12]}) directly.')
        sections = ft.load(repo, local_sha)
        head_paths = changed_paths(repo, local_sha)
        plan.commits = [local_sha]
        plan.firmware_commits = [local_sha]
        plan.paths.update(head_paths)
        plan.vehicle = True
        plan.station = True
        plan.radio = bool(matrix.radio(head_paths, sections))
    branch = board_config.branch_of(remote_ref or local_ref)
    active = load_inhibits(repo, local_sha, branch, datetime.date.today())
    say(f'{local_ref} @ {local_sha[:12]}: {len(plan.commits)} commit(s), '
        f'{len(plan.firmware_commits)} firmware, roles={plan.roles or "none"}'
        f'{", RADIO PUSH" if plan.radio else ""}'
        f'{", isolate=" + str(plan.isolate) if plan.isolate else ""}')
    check_fold(repo, plan)
    check_shape(repo, plan)
    radio_paths = plan.radio
    if plan.radio and not radio_rule_active(repo):
        warn(RADIO_GAP, 'radio-gap')
        plan.radio = False
    if not plan.roles:
        say('no firmware or gate path changed: no bench needed.')
        return
    bench_roles = sorted(set(plan.roles) | (set(ROLES) if plan.radio else set()))
    expects = role_expectations(
        repo, local_sha, bench_roles, active,
        required=bool(radio_paths) or any(x.kind == 'not-fitted' for x in active))
    if radio_paths:
        expects = radio_needs_radio(expects)
    expect_line = note_expect_line(expects)
    key, versions = bench_key(repo, local_sha, write=not plan_only)
    say(f'bench key {key[:12]} ({ft.BENCH_KEY_FORMAT}): '
        + '; '.join(f'{t} "{v}"' for t, v in versions.items())
        + '; preset ' + ' '.join(f'{r}={p}' for r, p in sorted(PRESETS.items())))
    note = find_note(repo, key)
    if fresh:
        why = 'fresh mode: notes ignored'
    elif not note:
        why = f'no note for key {key[:12]}'
    else:
        ok, why = note_covers(note, plan.roles, plan.radio, attached_board_serials(),
                              expect_line, radio_bench_blob(repo) or '')
        if ok and PUSH_BENCH == 'tip-bisect':
            say(f'bench note {key[:12]} covers this firmware tree, tools and '
                f'{why}: skip flash and bench.')
            return
        why = (f'note {key[:12]} covers the tip' if ok
               else f'note {key[:12]} not reused: {why}')
    if plan_only:
        state = load_bisect(repo, local_sha) if PUSH_BENCH == 'tip-bisect' else {}
        what = (f'bisect step ({bisect_next(plan.firmware_commits, tip_results_view(plan.firmware_commits, local_sha, state), plan.base or None)[0]})'
                if state else ('the tip' if PUSH_BENCH == 'tip-bisect'
                               else 'each firmware commit without a note'))
        say(f'would bench {what} of {local_sha[:12]} ({", ".join(plan.roles)}'
            f'{" + radio link" if plan.radio else ""}); {why}.')
        return
    say(f'bench needed: {why}.')
    ctx = BenchCtx(plan=plan, roles=bench_roles, expects=expects,
                   expect_line=expect_line, fresh=fresh)
    if PUSH_BENCH == 'every':
        push_bench_every(repo, ctx)
    else:
        push_bench_tip_bisect(repo, ctx)


def main(argv: List[str]) -> int:
    if '-h' in argv[1:] or '--help' in argv[1:]:
        print(
            'Usage: pre_push_gate.py [--plan | --bench] [--fresh] [--target <branch>] [<remote>]\n'
            '  --plan    Show push plan from HEAD vs @{u} without flashing or running bench.\n'
            '  --bench   Run the push gate bench against HEAD without pushing.\n'
            '  --fresh   Ignore cached refs/notes/rc-bench notes.\n'
            '  --target  Compare HEAD against <remote>/<branch> (for --plan or --bench).\n'
            '  (default) Git pre-push hook mode: reads push ref lines from stdin.',
            flush=True,
        )
        return 0
    plan_only = '--plan' in argv
    # --bench: the push line --plan makes, then the real gate. No stdin, no push.
    from_head = plan_only or '--bench' in argv
    fresh = fresh_mode(argv)
    target_branch: Optional[str] = None
    args: List[str] = []
    i = 1
    while i < len(argv):
        tok = argv[i]
        if tok in ('--plan', '--bench', '--fresh'):
            i += 1
            continue
        if tok == '--target':
            if i + 1 >= len(argv) or not argv[i + 1].strip():
                print('pre-push: --target requires a branch name', flush=True)
                return 2
            target_branch = argv[i + 1].strip()
            i += 2
            continue
        if tok.startswith('--target='):
            val = tok.split('=', 1)[1].strip()
            if not val:
                print('pre-push: --target requires a branch name', flush=True)
                return 2
            target_branch = val
            i += 1
            continue
        args.append(tok)
        i += 1
    remote = args[0] if args else 'origin'
    # A hook gets GIT_DIR and others for this repo. Drop them so git calls
    # in the bench worktree and the Pico SDK see their own repo (cwd).
    keep = ft.clean_git_env()
    os.environ.clear()
    os.environ.update(keep)
    repo = Path(git(Path.cwd(), 'rev-parse', '--show-toplevel'))
    if from_head:
        if target_branch:
            upstream = f'refs/remotes/{remote}/{target_branch}'
            remote_sha = git(repo, 'rev-parse', '--verify', '-q', upstream, check=False) or ZERO
            head_ref = f'refs/heads/{target_branch}'
        else:
            upstream = git(repo, 'rev-parse', '--symbolic-full-name', '@{u}', check=False)
            remote_sha = git(repo, 'rev-parse', '@{u}', check=False) or ZERO
            head_ref = git(repo, 'symbolic-ref', 'HEAD', check=False) or 'HEAD'
        lines = [f'{head_ref} {git(repo, "rev-parse", "HEAD")} '
                 f'{upstream or "-"} {remote_sha}']
    else:
        lines = sys.stdin.read().splitlines()
    say('push procedure rev 3 is PRELIMINARY (under testing until the pre-FSK '
        'plan item 3 pushes are done and Nathan marks it active).')
    if fresh:
        say('FRESH MODE: every bench note is ignored; a push with a firmware '
            'or gate path benches.')
    try:
        for line in lines:
            parts = line.split()
            if len(parts) != 4:
                continue
            local_ref, local_sha, remote_ref, remote_sha = parts
            if local_sha == ZERO or local_ref.startswith('refs/notes/'):
                continue
            if local_ref.startswith('refs/tags/'):
                handle_tag(repo, local_ref, local_sha)
                continue
            handle_branch(repo, remote, local_ref, local_sha, remote_sha,
                          plan_only, fresh,
                          remote_ref if remote_ref != '-' else '')
    except (GateFail, ft.FirmwareTreeError) as exc:
        print(f'\nPRE-PUSH BLOCKED: {exc}\n', flush=True)
        print('Nothing was pushed. Fix an unpushed commit with\n'
              '  git commit --fixup=<sha>\n'
              '  GIT_SEQUENCE_EDITOR=: git rebase -i --autosquash <remote>/<branch>\n'
              'then run the same command again (--bench, or git push). Do not use --no-verify.', flush=True)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
