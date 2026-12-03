#!/usr/bin/env python3
"""Pre-push hardware gate: bench the commit being pushed, ONCE PER PUSH.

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
 2. Shape rules (AGENT rules in SESSION_CHECKLIST 6b; the gate only WARNS):
    at most MAX_FIRMWARE_COMMITS firmware commits per push; a commit in an
    [isolate:*] class (pyro/deploy, guard, radio adapter, turnaround) goes
    in a push with no other firmware commit.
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
    the flash steps: Path 1, picotool load -f over USB, for both setups;
    Path 2 (probe) only when OpenOCD is already on :3333; the probe is
    optional, so a board with no debug port benches the same way),
    then run bench_sim / station_bench_sim
    with --commit <sha>.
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
    shape-isolate, radio-gap, unknown-serial, probe-not-flagged,
    no-board-serial, inhibit-unused, hw-unexpected:<role>:<part>.
 6. On PASS: write the git note (with expect: and na: lines when profiles
    are in use; a note is reused only for the same expect: line) and print
    the Rule 3 citation line, naming any N/A checks.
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

ZERO = '0' * 40
NOTES_REF = 'refs/notes/rc-bench'
MAX_FIRMWARE_COMMITS = 5
# standards/VERSIONING.md: annotated vMAJOR.MINOR.PATCH on the release commit.
# Anchored and exact, so starcom-v0.2.25 and v1-scratch do not match.
RELEASE_TAG = re.compile(r'^refs/tags/v\d+\.\d+\.\d+$')
RADIO_LINK_BENCH = 'scripts/radio_link_bench.py'

# Flash paths (docs/FLASHING.md). FLASH_SWD: the debug probe is on this
# board, so the flash script (OpenOCD) is path 2 and picotool is path 1.
# FLASH_USB: no probe on this board; picotool over USB only.
# The probe is optional and is NOT assumed to be on a FLASH_SWD board: the
# gate offers Path 2 only for the role whose USB serial matches the probe
# target's chip ID (probe_target_ids). Unknown target -> USB only. Only the
# flash transport changes; the bench is the same.
FLASH_SWD = 'swd'
FLASH_USB = 'usb'
# The ONE role table: role -> (build dir, CMake preset, bench script, flash
# path). Roles are named by function. No other code maps a role to these.
ROLES: Dict[str, Tuple[str, str, str, str]] = {
    'vehicle': ('build_flight', 'vehicle-flight', 'bench_sim.py', FLASH_SWD),
    'station': ('build_station_flight', 'station-flight', 'station_bench_sim.py',
                FLASH_USB),
}
_RE_TREE = re.compile(r'constexpr const char\*\s+kFirmwareTreeId\s*=\s*"([^"]*)"')
_RE_HASH = re.compile(r'constexpr const char\*\s+kGitHash\s*=\s*"([^"]*)"')
_RE_RESULT = re.compile(r'RESULT:\s*(\d+)/(\d+)\s*PASS')
# Printed by bench_sim.py / station_bench_sim.py (_rc_test_common.board_usb_serial).
_RE_BOARD = re.compile(r'^board_usb_serial:\s*(\S+)\s*$', re.MULTILINE)
NOTE_FORMAT = 'rc-bench v2'
FRESH_ENV = 'RC_BENCH_FRESH'
UNKNOWN_SERIAL = 'unknown'
PRESETS: Dict[str, str] = {r: v[1] for r, v in ROLES.items()}


class GateFail(Exception):
    """Block the push with this message."""


def say(msg: str) -> None:
    print(f'pre-push: {msg}', flush=True)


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
        paths = changed_paths(repo, c)
        plan.paths.update(paths)
        fw = [p for p in paths if matrix.is_firmware(p, sections)]
        if not fw:
            continue
        plan.firmware_commits.append(c)
        cls = sorted({k for p in fw for k in ft.classes(p, sections)})
        if cls:
            plan.isolate[c] = cls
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
            f'{MAX_FIRMWARE_COMMITS}). One bench run covers them all, so a '
            f'failure is harder to trace. Next time split the push: '
            f'git push <remote> <sha>:<branch>.\n  {listing}')
    ids = ['shape-max-firmware'] if out else []
    if plan.isolate and len(fw) > 1:
        lines = [f'{subject(repo, c)}  [{", ".join(cls)}]'
                 for c, cls in plan.isolate.items()]
        out.append(
            'agent rule: a pyro/deploy, guard, radio-adapter or turnaround '
            'commit goes in a push with no other firmware commit.\n  '
            + '\n  '.join(lines))
        ids.append('shape-isolate')
    for m, wid in zip(out, ids):
        warn(m, wid)
    return out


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


MAIN_FALLBACK = 'the main checkout (first line of git worktree list)'
OPENOCD_SCRIPT = 'scripts\\start_openocd_pico_sdk.ps1'


def main_worktree(repo: Path) -> Optional[Path]:
    """The main worktree: the first line of `git worktree list --porcelain`
    is its `worktree <path>` entry. None when the lookup fails (the caller
    then prints MAIN_FALLBACK; a print path never blocks the push)."""
    try:
        r = subprocess.run(['git', 'worktree', 'list', '--porcelain'], cwd=str(repo),
                           capture_output=True, text=True)
    except OSError:
        return None
    first = r.stdout.splitlines()[0] if r.returncode == 0 and r.stdout else ''
    if not first.startswith('worktree ') or not first[len('worktree '):].strip():
        return None
    return Path(first[len('worktree '):].strip())


def openocd_step(main: Optional[Path]) -> str:
    """How to start OpenOCD. Only for the OpenOCD check and the Path 2
    alternative; the gate never starts OpenOCD."""
    where = str(main) if main else MAIN_FALLBACK
    return (f'Start OpenOCD from {where}:\n'
            f'  powershell -ExecutionPolicy Bypass -File {OPENOCD_SCRIPT}\n'
            'Start it from that folder. Never start it from the bench worktree:\n'
            'the running OpenOCD process locks the folder it starts in.')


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
        raise GateFail(f'{role}: the build used repo files that are not in [elf] of '
                       f'{ft.LIST_REL}, so the build ID and the bench key miss '
                       f'them:\n{cep.report(res)}')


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


def flash_instructions(main: Optional[Path], wt: Path, role: str, elf: Path,
                       picotool: str = 'picotool', probe: bool = True) -> str:
    """Flash text for one role. Both setups flash by Path 1 (picotool over
    USB). ``main`` is main_worktree() (None -> MAIN_FALLBACK). ``probe``:
    the probe is identified on THIS role's board, so Path 2 is offered."""
    uf2 = elf.with_suffix('.uf2')
    flash = wt / 'scripts' / 'flash_elf_halt_write.py'
    swd = ROLES[role][3] == FLASH_SWD
    swd = swd and probe
    setup = ('debug probe on this board' if swd else 'USB only, no debug probe')
    text = (
        f'  {role} setup ({setup}):\n'
        '    Path 1 (use this): flash over USB with picotool:\n'
        f'      {picotool} load {uf2} -f --bus <bus> --address <addr>\n'
        '      (-f returns to the app by itself; docs/FLASHING.md "Picotool")\n'
        '    Then record the flash:\n'
        f'      python {flash} --elf {elf} --record-only\n'
        '    Then wait for LED + CDC. If a fresh boot is needed: CLI k\n'
        '    (I2C-safe restart). No reset halt (docs/FLASHING.md rule 2).')
    if not swd:
        return text
    step = '\n'.join('      ' + ln for ln in openocd_step(main).splitlines())
    return text + (
        '\n    The probe is identified on this board (chip ID = USB serial).\n'
        '    Path 2 (alternative; docs/FLASHING.md\n'
        '    "Iterative flash"): probe halt-write, needs OpenOCD:\n'
        f'      python {flash} --elf {elf}\n'
        + step)


def needs_openocd(roles: List[str]) -> bool:
    """A role can use the debug probe (ROLES). The probe is optional."""
    return any(ROLES[r][3] == FLASH_SWD for r in roles)


def flash_transport(role: str, probe_role: Optional[str],
                    listening: bool = False) -> str:
    """Name of the flash transport for one role, printed by the gate."""
    if probe_role == role:
        return 'probe on this board (chip ID match): Path 1 USB or Path 2 SWD'
    if listening and probe_role is None:
        return 'USB (picotool load -f, Path 1); probe present, target unknown: USB only'
    return 'USB (picotool load -f, Path 1)'


OPENOCD_TCL = ('127.0.0.1', 6666)
# RP2350 OTP CHIPID0..3 (rows 0-3). pico_get_unique_board_id (pico-sdk
# unique_id.c, RP2350) = ROM get_sys_info CHIP_INFO DEVICE_ID/WAFER_ID, which
# the USB serial prints as WAFER_ID then DEVICE_ID in hex.
OTP_DATA_BASE = 0x40130000      # ECC reads, 2 rows per 32-bit word
OTP_DATA_RAW_BASE = 0x40134000  # raw reads, 1 row per 32-bit word


def openocd_tcl(cmd: str, timeout: float = 2.0) -> Optional[str]:
    """One command on the OpenOCD Tcl port (6666), never the GDB port 3333
    (a GDB connect halts the core). None on any socket error."""
    import socket
    try:
        with socket.create_connection(OPENOCD_TCL, timeout=timeout) as s:
            s.sendall(cmd.encode() + b'\x1a')
            buf = b''
            while not buf.endswith(b'\x1a'):
                chunk = s.recv(4096)
                if not chunk:
                    break
                buf += chunk
            return buf.rstrip(b'\x1a').decode('utf-8', errors='replace')
    except OSError:
        return None


def _hex_words(text: Optional[str], n: int) -> Optional[List[int]]:
    try:
        w = [int(t, 16) for t in (text or '').split()]
    except ValueError:
        return None
    return w if len(w) == n else None


def probe_target_ids(tcl=openocd_tcl) -> Set[str]:
    """Chip IDs of the probe target, formatted as the board USB serial.
    Read-only: read_memory of OTP over the debug AP. No halt, no reset.
    Empty set when OpenOCD cannot read them (then: USB only)."""
    ids: Set[str] = set()
    w = _hex_words(tcl(f'read_memory {OTP_DATA_BASE:#x} 32 2'), 2)
    if w:
        ids.add(f'{w[1]:08X}{w[0]:08X}')
    r = _hex_words(tcl(f'read_memory {OTP_DATA_RAW_BASE:#x} 32 4'), 4)
    if r:
        r = [x & 0xFFFF for x in r]
        ids.add(f'{r[3]:04X}{r[2]:04X}{r[1]:04X}{r[0]:04X}')
    ids.discard('0' * 16)
    ids.discard('F' * 16)
    return ids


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


def port_role(port: str) -> Optional[str]:
    """Role from the firmware banner of one port (one peek)."""
    try:
        from _rc_test_common import Role, peek_banner
        b = peek_banner(port)
    except Exception:  # noqa: BLE001
        return None
    return {Role.VEHICLE: 'vehicle', Role.STATION: 'station'}.get(
        getattr(b, 'role', None))


def identify_probe_role(ids_fn=probe_target_ids, ports_fn=board_ports,
                        role_fn=port_role,
                        cfg_fn=board_config.load) -> Optional[str]:
    """Role of the board the probe is on, or None (unknown: USB only).
    The probe target is always identified by chip ID = USB serial. With
    boards.local.json the role comes from the file and the board must be
    flagged "probe": true; an unlisted serial is reported, never guessed.
    Without the file: one banner peek (unchanged)."""
    ids = ids_fn()
    if not ids:
        return None
    hits = [(s, p) for s, p in ports_fn().items() if s.upper() in ids]
    if len(hits) != 1:
        return None
    ser, port = hits[0]
    try:
        cfg = cfg_fn()
    except board_config.BoardConfigError as e:
        raise GateFail(str(e))
    if cfg is None:
        role = role_fn(port)
        return role if role in ROLES else None
    role = board_config.role_of(ser, cfg)
    if role is None:
        warn(board_config.unknown_message(ser.upper()) + ' Probe: USB only.',
             'unknown-serial')
        return None
    if not board_config.probe_flagged(ser, cfg):
        warn(f'probe chip ID matches the {role} board ({ser.upper()}) but '
             'boards.local.json has "probe": false for it. USB only.',
             'probe-not-flagged')
        return None
    return role if role in ROLES else None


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


def openocd_listening() -> bool:
    # netstat only. Do NOT open a socket to :3333 - a GDB connect can halt
    # the core (openocd_cmsis_dap.cfg halt-only gdb-attach).
    try:
        r = subprocess.run(['netstat', '-an'], capture_output=True, text=True)
    except OSError:
        return False  # no netstat: treat as not listening (fail closed)
    return bool(re.search(r'127\.0\.0\.1:3333\s+\S+\s+LISTENING', r.stdout))


def run_bench(wt: Path, script: str, sha: str, label: str,
              expect: Optional[Dict[str, str]] = None,
              na_out: Optional[List[str]] = None,
              extra: Optional[List[str]] = None) -> Tuple[str, str]:
    """(result text, USB serial of the benched board or UNKNOWN_SERIAL).
    expect: the board's expected hardware (--expect); None = legacy rules.
    na_out: collects the bench's N/A checks by name (hw_na: lines).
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
    if r.returncode != 0:
        raise GateFail(f'{label}: FAIL (exit {r.returncode})')
    m = _RE_RESULT.search(out)
    b = _RE_BOARD.findall(out)
    if not b:
        warn(f'{label}: no board_usb_serial line. The note records '
             f'"{UNKNOWN_SERIAL}", so it is never reused.', 'no-board-serial')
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
    """Blob id of RADIO_LINK_BENCH at HEAD of the gate's own checkout, or
    None when it is not committed there or the working copy differs from
    HEAD (changed, staged or untracked). The gate runs this copy, so the
    blob id says which script produced a bench PASS."""
    r = subprocess.run(['git', 'rev-parse', '--verify', '--quiet',
                        f'HEAD:{RADIO_LINK_BENCH}'], cwd=str(repo),
                       capture_output=True, text=True)
    if r.returncode != 0 or not r.stdout.strip():
        return None
    st = subprocess.run(['git', 'status', '--porcelain', '--', RADIO_LINK_BENCH],
                        cwd=str(repo), capture_output=True, text=True)
    if st.returncode != 0 or st.stdout.strip():
        return None
    return r.stdout.strip()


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


def role_expectations(repo: Path, sha: str, roles: List[str],
                      active: List['board_config.Inhibit'],
                      cfg_fn=board_config.load) -> Dict[str, Optional[Dict[str, str]]]:
    """role -> expected hardware for its bench, or None (no board profile
    named in boards.local.json: the bench keeps its legacy rules)."""
    try:
        cfg = cfg_fn()
    except board_config.BoardConfigError as e:
        raise GateFail(str(e))
    out: Dict[str, Optional[Dict[str, str]]] = {r: None for r in roles}
    named = {b.role: b for b in (cfg or {}).values() if b.board}
    if not any(r in named for r in roles):
        if any(x.kind == 'not-fitted' for x in active):
            warn('not-fitted inhibits are set but no board in boards.local.json '
                 'names a board profile, so they change nothing', 'inhibit-unused')
        return out
    text = committed_file(repo, sha, board_config.PROFILES_FILE)
    if text is None:
        raise GateFail(f'boards.local.json names board profiles, but '
                       f'{sha[:12]} has no scripts/ci/{board_config.PROFILES_FILE}')
    try:
        profiles = board_config.parse_profiles(text)
        for r in roles:
            b = named.get(r)
            if b is None:
                say(f'{r}: no board profile in boards.local.json: legacy bench rules')
                continue
            if b.board not in profiles:
                raise board_config.BoardConfigError(
                    f'{r} board {b.serial} names profile {b.board!r}, which is not '
                    f'in {board_config.PROFILES_FILE} ({", ".join(sorted(profiles))})')
            out[r] = board_config.expectations(profiles[b.board], r, active)
            say(f'{r} expected hardware ({b.board}): '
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
            out[r] = None
            continue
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


def handle_branch(repo: Path, remote: str, local_ref: str, local_sha: str,
                  remote_sha: str, plan_only: bool, fresh: bool = False,
                  remote_ref: str = '') -> None:
    plan = make_plan(repo, remote, local_ref, local_sha, remote_sha)
    branch = board_config.branch_of(remote_ref or local_ref)
    active = load_inhibits(repo, local_sha, branch, datetime.date.today())
    say(f'{local_ref} @ {local_sha[:12]}: {len(plan.commits)} commit(s), '
        f'{len(plan.firmware_commits)} firmware, roles={plan.roles or "none"}'
        f'{", RADIO PUSH" if plan.radio else ""}'
        f'{", isolate=" + str(plan.isolate) if plan.isolate else ""}')
    check_shape(repo, plan)
    radio_paths = plan.radio
    if plan.radio and not radio_rule_active(repo):
        warn(RADIO_GAP, 'radio-gap')
        plan.radio = False
    if not plan.roles:
        say('no firmware or gate path changed: no bench needed.')
        return
    bench_roles = sorted(set(plan.roles) | (set(ROLES) if plan.radio else set()))
    expects = role_expectations(repo, local_sha, bench_roles, active)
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
        if ok:
            say(f'bench note {key[:12]} covers this firmware tree, tools and '
                f'{why}: skip flash and bench.')
            return
        why = f'note {key[:12]} not reused: {why}'
    if plan_only:
        say(f'would bench {local_sha[:12]} ({", ".join(plan.roles)}'
            f'{" + radio link" if plan.radio else ""}); {why}.')
        return
    say(f'bench needed: {why}.')

    primary = primary_tree(repo)
    wt = bench_worktree(primary)
    main_wt = main_worktree(repo)
    # The probe is optional. Only the flash transport changes; the build,
    # flash record, bench and radio checks below are the same either way.
    listening = openocd_listening()
    early_board_check(sorted(set(plan.roles) | (set(ROLES) if plan.radio else set())),
                      attached_board_serials(), cfg_fn=board_config.load)
    prepare_worktree(primary, wt, local_sha)
    want = ft.elf_tree_id(wt, local_sha)
    built: Dict[str, Tuple[Path, str]] = {r: build_role(wt, r, want, versions)
                                          for r in plan.roles}
    if plan.radio:
        # The link has two ends: both boards must run this firmware tree.
        for r in ROLES:
            if r not in built:
                built[r] = build_role(wt, r, want, versions)
    # Flash with the picotool whose version is in the bench key.
    picotool = str(ft.resolve_tool('picotool', repo, local_sha))
    need = [r for r, (elf, _) in built.items() if not flash_recorded(elf)]
    # Identify the probe board only when a flash step is printed (the gate
    # blocks then, so the one banner peek never runs before a bench).
    probe_role = identify_probe_role() if (need and listening) else None
    for r in built:
        say(f'{r} flash transport: ' + (flash_transport(r, probe_role, listening)
                                         if r in need else 'flash already recorded'))
    missing = [flash_instructions(main_wt, wt, r, built[r][0], picotool,
                                  probe_role == r) for r in need]
    if missing:
        raise GateFail('flash the pushed build (Path 1, picotool over USB, for '
                       'each setup), record it, wait LED+CDC (docs/FLASHING.md), '
                       'then run the same command again (--bench, or git push). The gate does not flash.\n'
                       + '\n'.join(missing))

    results: Dict[str, str] = {}
    boards: Dict[str, str] = {}
    na: List[str] = []
    for r in built:
        results[r], boards[r] = run_bench(wt, ROLES[r][2], local_sha, f'{r} bench',
                                          expect=expects.get(r), na_out=na)
    if plan.radio:
        # The radio bench is host tooling: run the gate checkout's copy (the
        # bench worktree has the pushed sha, which may be older than the
        # script). Same boards as the role benches.
        radio_blob = radio_bench_blob(repo) or ''
        say(f'radio link bench: {RADIO_LINK_BENCH} blob {radio_blob[:12]} '
            f'from the gate checkout {repo}')
        same = [a for r, f in (('vehicle', '--vehicle-serial'),
                               ('station', '--station-serial'))
                for a in ((f, boards[r]) if boards.get(r, UNKNOWN_SERIAL)
                          != UNKNOWN_SERIAL else ())]
        results['radio-link'], _ = run_bench(repo, Path(RADIO_LINK_BENCH).name,
                                             local_sha, 'radio link', extra=same)

    stamp = datetime.datetime.now().astimezone().isoformat(timespec='seconds')
    rng = f'{plan.commits[0][:12]}..{plan.commits[-1][:12]}' if plan.commits else '-'
    lines = [NOTE_FORMAT, 'result: PASS', f'date: {stamp}',
             f'commit: {local_sha}', f'firmware_tree: {want}',
             f'range: {rng} ({len(plan.commits)} commits)',
             f'roles: {" ".join(results)}',
             'boards: ' + ' '.join(f'{r}={s}' for r, s in boards.items())]
    if plan.radio:
        lines.append(f'radio_bench: {radio_blob}')
    if expect_line:
        lines.append(expect_line)
    lines += [f'na: {x}' for x in na]
    lines += [f'{t}: {v}' for t, v in versions.items()]
    lines.append('preset: ' + ' '.join(f'{r}={p}' for r, p in sorted(PRESETS.items())))
    if fresh:
        lines.append('fresh: yes')
    lines += [f'{r}: {res} image flight-{built[r][1]}' if r in built
              else f'{r}: {res}' for r, res in results.items()]
    git(repo, 'notes', '--ref', NOTES_REF, 'add', '-f', '-m', '\n'.join(lines), key)
    cite = ', '.join(f'{r} {res}' + (f' (flight-{built[r][1]})' if r in built else '')
                     for r, res in results.items())
    say('PASS. Rule 3 citation for the last commit or CHANGELOG entry:')
    na_cite = f'; N/A (not fitted): {"; ".join(na)}' if na else ''
    print(f'  Verified at push: {cite}; firmware tree {want[:12]}; range {rng}'
          f'{na_cite}.', flush=True)


def main(argv: List[str]) -> int:
    plan_only = '--plan' in argv
    # --bench: the push line --plan makes, then the real gate. No stdin, no push.
    from_head = plan_only or '--bench' in argv
    fresh = fresh_mode(argv)
    args = [a for a in argv[1:] if a not in ('--plan', '--bench', '--fresh')]
    remote = args[0] if args else 'origin'
    # A hook gets GIT_DIR and others for this repo. Drop them so git calls
    # in the bench worktree and the Pico SDK see their own repo (cwd).
    keep = ft.clean_git_env()
    os.environ.clear()
    os.environ.update(keep)
    repo = Path(git(Path.cwd(), 'rev-parse', '--show-toplevel'))
    if from_head:
        upstream = git(repo, 'rev-parse', '--symbolic-full-name', '@{u}', check=False)
        remote_sha = git(repo, 'rev-parse', '@{u}', check=False) or ZERO
        lines = [f'{git(repo, "symbolic-ref", "HEAD")} {git(repo, "rev-parse", "HEAD")} '
                 f'{upstream or "-"} {remote_sha}']
    else:
        lines = sys.stdin.read().splitlines()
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
