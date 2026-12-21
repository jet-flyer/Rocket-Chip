#!/usr/bin/env python3
"""Host test: pre-push gate stdin cases (githooks pre-push). No hardware.

Builds a throwaway git repo with scripts/ci/firmware_paths.txt, fakes the
remote state with refs/remotes/origin/*, and feeds git-style stdin lines
("<local-ref> <local-sha> <remote-ref> <remote-sha>") to
scripts/ci/pre_push_gate.py. Nothing is pushed anywhere.

Cases: new branch (remote sha zeroes), delete (local sha zeroes),
annotated tag (tag object peeled to its commit), lightweight tag,
non-release tag, tag on a tree, and a mixed push where one bad line
aborts the whole push.

--bench (manual run, no push): the push line comes from HEAD and @{u} (or
zeroes) like --plan, stdin is not read, the real gate runs to the bench
step, --bench --fresh works, and --plan stays plan only.

Bench key v2 and note reuse (in-process, fake tools and fake USB serials):
the key is deterministic; it changes with the compiler, picotool and
preset; a missing tool, a failed run or an empty version line fails closed;
a note is reused only with PASS + roles + the same board serials attached;
fresh mode (--fresh or RC_BENCH_FRESH=1) ignores notes; the bench output's
board_usb_serial line goes into the note; the build's compiler must match
the key.

Workflow 2026-11-30 (irl_workflow_tests): a fixup!/squash!/amend! commit
blocks the push; the push bench is tip-then-bisect (one automatic re-run on
a FAIL; FAIL then PASS is FLAKY, logged, never a clean pass; bisect re-benches
a PASS next to a FAIL; only the tip records); the 'every' alternative; Option
P shape rules ([isolate:safety-critical] alone, radio commits share a push);
the radio bench writes its record only on 12/12 and reboots both boards by
picotool, never by a CLI key.

Rev 3, 2026-12-01 (PRELIMINARY): each flaky log line names the check (no
cause field), and a repeat flake of a check prints a notice;
a flaky bisect step stops the bisect as INCONCLUSIVE; the bench budget (5
firmware commits, at most 5 extra bench runs) is checked by brute force;
the record has the image check of both boards, partner, rig, reset method,
station RSSI and SNR, and "not measured" lines.

Follow-up 2026-12-02 (PRELIMINARY): a bisect FAIL names a commit only after
two FAIL runs (E1); the push base is benched, not assumed good (E2); a flaky
log line keeps the failed output (E4); an image DIFFERS blocks and never
reaches a PASS record (E6); a re-run resets the MCU first (reset_for_rerun)
and a NO-GO right after that reset is a setup fault that blocks the push.
"""
from __future__ import annotations

import contextlib
import datetime
import inspect
import io
import os
import shutil
import subprocess
import sys
import tempfile
import types
# Hermetic: a real scripts/ci/boards.local.json on this PC must not
# change results. Tests that need a config pass one explicitly.
os.environ['RC_BOARDS_CONFIG'] = os.path.join(tempfile.gettempdir(), 'rc-no-boards-config.json')
from pathlib import Path

HERE = Path(__file__).resolve().parent
GATE = HERE / 'ci' / 'pre_push_gate.py'
GATE_NO_OPENOCD = (
    'import os, sys; sys.path.insert(0, os.path.dirname(sys.argv[1])); '
    'import pre_push_gate as pg; '
    'pg.prepare_worktree = lambda *a: (_ for _ in ()).throw('
    'pg.GateFail("STUB: bench worktree reached")); '
    'pg.early_board_check = lambda *a, **k: None; '
    'sys.exit(pg.main(sys.argv[1:]))')
LIST = HERE / 'ci' / 'firmware_paths.txt'
ZERO = '0' * 40
STUB = 'STUB: bench worktree reached'
FAILS = 0


def check(name: str, ok: bool, detail: str = '') -> None:
    global FAILS
    print(f'  [{"PASS" if ok else "FAIL"}] {name}')
    if not ok:
        FAILS += 1
        if detail:
            print('    ' + detail.replace('\n', '\n    '))


def git(repo: Path, *args: str) -> str:
    return subprocess.run(['git', *args], cwd=str(repo), check=True,
                          capture_output=True, text=True).stdout.strip()


def commit(repo: Path, path: str, text: str, msg: str) -> str:
    p = repo / path
    p.parent.mkdir(parents=True, exist_ok=True)
    with p.open('a', encoding='utf-8') as f:
        f.write(text + '\n')
    git(repo, 'add', path)
    git(repo, 'commit', '-q', '-m', msg)
    return git(repo, 'rev-parse', 'HEAD')


def gate(repo: Path, lines: list, **env_extra: str) -> tuple:
    env = dict(os.environ, PATH=os.environ.get('PATH', ''), **env_extra)
    # Run the real gate with the bench worktree step stubbed to block, so the
    # gate stops before the build and the flash step on any PC.
    r = subprocess.run([sys.executable, '-c', GATE_NO_OPENOCD, str(GATE), 'origin', 'file:///nowhere'],
                       cwd=str(repo), input='\n'.join(lines) + '\n',
                       capture_output=True, text=True, env=env)
    return r.returncode, r.stdout + r.stderr


def gate_argv(repo: Path, flags: list, stdin_text: str = '') -> tuple:
    """Run the gate with options, stubbed like gate(). Stdin is a pipe that
    stays open: a gate that reads it blocks and times out."""
    r_fd, w_fd = os.pipe()
    try:
        os.write(w_fd, stdin_text.encode('utf-8'))
        r = subprocess.run([sys.executable, '-c', GATE_NO_OPENOCD, str(GATE), *flags, 'origin'],
                           cwd=str(repo), stdin=r_fd, capture_output=True, text=True,
                           timeout=60)
        return r.returncode, r.stdout + r.stderr
    except subprocess.TimeoutExpired:
        return None, 'TIMEOUT: the gate waited on stdin'
    finally:
        os.close(r_fd)
        os.close(w_fd)


def fake_tool(d: Path, name: str, line: str, rc: int = 0) -> Path:
    """A program that prints ``line`` (nothing if empty) and exits ``rc``."""
    d.mkdir(parents=True, exist_ok=True)
    if os.name == 'nt':
        p = d / f'{name}.cmd'
        p.write_text('@echo off\n' + (f'echo {line}\n' if line else '')
                     + f'exit /b {rc}\n', encoding='utf-8')
    else:
        p = d / name
        p.write_text('#!/bin/sh\n' + (f"echo '{line}'\n" if line else '')
                     + f'exit {rc}\n', encoding='utf-8')
        p.chmod(0o755)
    return p


@contextlib.contextmanager
def env_set(**kv: str):
    old = {k: os.environ.get(k) for k in kv}
    os.environ.update(kv)
    try:
        yield
    finally:
        for k, v in old.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v


def captured(fn, *a, **kw) -> str:
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        fn(*a, **kw)
    return buf.getvalue()


GCC_A = 'arm-none-eabi-gcc (Arm GNU Toolchain 14.2.Rel1 (Build arm-14.52)) 14.2.1 20241119'
GCC_B = 'arm-none-eabi-gcc (Arm GNU Toolchain 15.1.Rel1 (Build arm-15.7)) 15.1.0 20250417'
PT_A = 'picotool v2.2.0-a4 (Linux, GNU-14.2.0, Release)'
PT_B = 'picotool v2.3.0 (Linux, GNU-14.2.0, Release)'
PA_A = 'pioasm version: 2.2.0'
PA_B = 'pioasm version: 2.3.0'


def fake_sdk(td: Path) -> Path:
    """A git checkout with tag 2.2.0 and one submodule (like the Pico SDK)."""
    sub = td / 'subsrc'
    sub.mkdir()
    git(sub, 'init', '-q', '-b', 'main')
    git(sub, 'config', 'user.name', 'test')
    git(sub, 'config', 'user.email', 'test@example.invalid')
    commit(sub, 'tusb.h', '// tusb', 'tusb')
    sdk = td / 'sdk'
    sdk.mkdir()
    git(sdk, 'init', '-q', '-b', 'master')
    git(sdk, 'config', 'user.name', 'test')
    git(sdk, 'config', 'user.email', 'test@example.invalid')
    commit(sdk, 'pico_sdk_version.cmake', 'set(PICO_SDK_VERSION 2.2.0)', 'sdk')
    git(sdk, '-c', 'protocol.file.allow=always', 'submodule', '-q', 'add',
        sub.as_uri(), 'lib/tinyusb')
    git(sdk, 'commit', '-q', '-m', 'add tinyusb')
    git(sdk / 'lib' / 'tinyusb', 'config', 'user.name', 'test')
    git(sdk / 'lib' / 'tinyusb', 'config', 'user.email', 'test@example.invalid')
    git(sdk, 'tag', '2.2.0')
    return sdk


def main() -> int:
    td = Path(tempfile.mkdtemp(prefix='rc_prepush_'))
    try:
        tools = td / 'tools'
        gcc_a = fake_tool(tools / 'a', 'arm-none-eabi-gcc', GCC_A)
        gcc_b = fake_tool(tools / 'b', 'arm-none-eabi-gcc', GCC_B)
        pt_a = fake_tool(tools / 'a', 'picotool', PT_A)
        pt_b = fake_tool(tools / 'b', 'picotool', PT_B)
        pa_a = fake_tool(tools / 'a', 'pioasm', PA_A)
        sdk = fake_sdk(td)
        # Every gate run below (subprocess and in-process) sees these tools.
        os.environ['RC_ARM_GCC'] = str(gcc_a)
        os.environ['RC_PICOTOOL'] = str(pt_a)
        os.environ['RC_PIOASM'] = str(pa_a)
        os.environ['RC_PICO_SDK'] = str(sdk)
        os.environ.pop('RC_BENCH_FRESH', None)
        repo = td / 'repo'
        repo.mkdir()
        git(repo, 'init', '-q', '-b', 'main')
        git(repo, 'config', 'user.name', 'test')
        git(repo, 'config', 'user.email', 'test@example.invalid')
        (repo / 'scripts' / 'ci').mkdir(parents=True)
        shutil.copy(LIST, repo / 'scripts' / 'ci' / 'firmware_paths.txt')
        commit(repo, 'scripts/ci/firmware_paths.txt', '', 'list file')
        base = commit(repo, 'src/main.cpp', '// base', 'base')
        git(repo, 'remote', 'add', 'origin', 'file:///nowhere')
        git(repo, 'update-ref', 'refs/remotes/origin/main', base)  # fake remote state

        print('test_new_branch_docs_only (remote sha zeroes)')
        git(repo, 'checkout', '-q', '-b', 'feat')
        d = commit(repo, 'docs/x.md', 'x', 'docs only')
        rc, out = gate(repo, [f'refs/heads/feat {d} refs/heads/feat {ZERO}'])
        check('rc 0', rc == 0, out)
        check('only the new commit counted (rev-list --not --remotes)',
              '1 commit(s), 0 firmware' in out, out)

        print('test_new_branch_firmware (remote sha zeroes)')
        f = commit(repo, 'src/main.cpp', '// change', 'fw change')
        rc, out = gate(repo, [f'refs/heads/feat {f} refs/heads/feat {ZERO}'])
        check('2 new commits, 1 firmware, not the whole history',
              '2 commit(s), 1 firmware' in out, out)
        check('bench needed -> blocks at the bench step (rc 1)',
              rc == 1 and 'bench needed' in out and STUB in out, out)

        print('test_shape_warns_but_does_not_block')
        # six firmware commits, one of them an isolate class: warning only.
        tip = f
        for n in range(5):
            tip = commit(repo, 'src/main.cpp', f'// {n}', f'fw {n}')
        tip = commit(repo, 'src/flight_director/guard_evaluator.cpp', '// g', 'guard change')
        rc, out = gate(repo, [f'refs/heads/feat {tip} refs/heads/feat {ZERO}'])
        check('shape warning printed', 'WARNING' in out, out)
        check('shape does not block (still the bench block)',
              rc == 1 and STUB in out and 'firmware commits in one push' in out, out)

        print('test_delete (local sha zeroes)')
        rc, out = gate(repo, [f'(delete) {ZERO} refs/heads/old {base}'])
        check('rc 0, no bench', rc == 0 and 'bench' not in out.lower(), out)

        print('test_annotated_release_tag (tag object peeled)')
        git(repo, 'tag', '-a', 'v1.0.0', '-m', 'rel', f)
        tag_obj = git(repo, 'rev-parse', 'v1.0.0')
        check('tag sha is the tag object, not the commit', tag_obj != f)
        rc, out = gate(repo, [f'refs/tags/v1.0.0 {tag_obj} refs/tags/v1.0.0 {ZERO}'])
        check('no PASS note -> rc 1', rc == 1 and 'no bench PASS note' in out, out)
        check('message names the peeled commit', f[:12] in out, out)
        sys.path.insert(0, str(HERE))
        sys.path.insert(0, str(HERE / 'ci'))
        import firmware_tree as ft
        import pre_push_gate as pg
        key = pg.bench_key(repo, f, write=True)[0]
        git(repo, 'notes', '--ref', 'refs/notes/rc-bench', 'add', '-f', '-m',
            'rc-bench v1\nresult: PASS\nroles: vehicle', key)
        rc, out = gate(repo, [f'refs/tags/v1.0.0 {tag_obj} refs/tags/v1.0.0 {ZERO}'])
        check('PASS note on peeled commit -> rc 0',
              rc == 0 and 'bench PASS note found' in out, out)

        print('test_lightweight_release_tag')
        git(repo, 'tag', 'v1.1.0', d)
        rc, out = gate(repo, [f'refs/tags/v1.1.0 {d} refs/tags/v1.1.0 {ZERO}'])
        check('lightweight tag on unbenched commit -> rc 1', rc == 1, out)

        print('test_non_release_tag')
        git(repo, 'tag', 'scratch', d)
        rc, out = gate(repo, [f'refs/tags/scratch {d} refs/tags/scratch {ZERO}'])
        check('non-release tag -> rc 0', rc == 0, out)

        print('test_tag_on_tree')
        tree = git(repo, 'rev-parse', f'{d}^{{tree}}')
        git(repo, 'tag', 'v9.0.0', tree)
        rc, out = gate(repo, [f'refs/tags/v9.0.0 {tree} refs/tags/v9.0.0 {ZERO}'])
        check('release-pattern tag on a tree -> rc 0 (nothing to gate)', rc == 0, out)

        print('test_starcom_tag_is_not_a_release_tag')
        git(repo, 'tag', '-a', 'starcom-v0.2.25', '-m', 'sc', d)
        sc = git(repo, 'rev-parse', 'starcom-v0.2.25')
        rc, out = gate(repo, [f'refs/tags/starcom-v0.2.25 {sc} refs/tags/starcom-v0.2.25 {ZERO}'])
        check('starcom-v* -> rc 0 (not a flight release)', rc == 0, out)

        print('test_mixed_push_one_bad_line_aborts_all')
        rc, out = gate(repo, [
            f'(delete) {ZERO} refs/heads/old {base}',
            f'refs/heads/feat {d} refs/heads/feat {ZERO}',
            f'refs/tags/v1.1.0 {d} refs/tags/v1.1.0 {ZERO}',
        ])
        check('rc 1 (Git aborts the whole push)', rc == 1, out)

        print('test_radio_push_warns_until_the_bench_script_exists')
        git(repo, 'checkout', '-q', '-b', 'radio', base)
        rsha = commit(repo, 'src/drivers/sx1276_core.cpp', '// radio', 'radio change')
        rc, out = gate(repo, [f'refs/heads/radio {rsha} refs/heads/radio {ZERO}'])
        check('warns that the radio rule is not active',
              'NOT radio-benched' in out, out)
        check('says plainly that the radio check is not done',
              'radio check is NOT done' in out
              and 'NOT verified on\nair' in out and 'open gap' in out, out)
        check('does not call the gap acceptable',
              'needs only what this' not in out
              and 'not a\npush requirement' not in out
              and 'soak by hand' not in out, out)
        # This scratch repo has no boards.local.json and no board on USB, so the
        # expected hardware of a radio push cannot be worked out: the gate FAILs
        # there (2026-12-08), before the bench, instead of skipping --expect.
        check('does not block on the missing script; fails closed (no expected hardware)',
              rc == 1 and 'cannot be worked out' in out, out)

        print('test_radio_rule_keyed_to_the_gate_checkout')
        # The pushed sha (rsha) has no script. The checkout that runs the
        # gate has it at HEAD. The rule is on for every sha of a split push.
        git(repo, 'checkout', '-q', '-b', 'radio-gate', rsha)
        commit(repo, 'scripts/radio_link_bench.py', '# bench', 'add radio bench')
        rc, out = gate(repo, [f'refs/heads/radio {rsha} refs/heads/radio {ZERO}'])
        check('older pushed sha, script at checkout HEAD -> no radio-gap warning',
              'NOT radio-benched' not in out, out)
        check('radio rule on: both roles planned, fails closed (no expected hardware)',
              rc == 1 and 'cannot be worked out' in out and 'RADIO PUSH' in out, out)
        script = repo / 'scripts' / 'radio_link_bench.py'
        script.write_text('# changed after commit\n', encoding='utf-8')
        rc, out = gate(repo, [f'refs/heads/radio {rsha} refs/heads/radio {ZERO}'])
        check('script changed in the checkout (not at HEAD) -> warning again',
              'NOT radio-benched' in out, out)
        git(repo, 'checkout', '-q', '--', 'scripts/radio_link_bench.py')
        git(repo, 'checkout', '-q', 'radio')
        git(repo, 'branch', '-q', '-D', 'radio-gate')

        print('test_existing_branch_update (remote..local)')
        git(repo, 'update-ref', 'refs/remotes/origin/feat', d)
        rc, out = gate(repo, [f'refs/heads/feat {f} refs/heads/feat {d}'])
        check('1 commit, 1 firmware', '1 commit(s), 1 firmware' in out, out)

        bench_mode_tests(repo, base)
        bench_key_v2_tests(repo, td, ft, pg, f, d, base,
                           gcc_a, gcc_b, pt_a, pt_b, tools, sdk)
        hw_expect_tests(pg)
        radio_bench_gate_tests(pg, td)
        irl_workflow_tests(repo, pg, td, base)
        worktree_and_target_tests(repo, pg, td)
    finally:
        shutil.rmtree(td, ignore_errors=True)
    print('ALL CHECKS PASS' if FAILS == 0 else f'{FAILS} CHECK(S) FAILED')
    return 0 if FAILS == 0 else 1


def bench_mode_tests(repo: Path, base: str) -> None:
    print('test_bench_mode (--bench: HEAD and @{u}, no stdin, no push)')
    git(repo, 'checkout', '-q', '-b', 'bench-mode', base)
    docs = commit(repo, 'docs/b.md', 'b', 'docs only')
    fw = commit(repo, 'src/main.cpp', '// bench mode', 'fw for --bench')
    git(repo, 'update-ref', 'refs/remotes/origin/bench-mode', docs)
    git(repo, 'branch', '-q', '--set-upstream-to=origin/bench-mode')
    # A hook line for the docs-only commit. --bench must not use it.
    hook_line = f'refs/heads/bench-mode {docs} refs/heads/bench-mode {base}\n'
    head_line = f'refs/heads/bench-mode @ {fw[:12]}: 1 commit(s), 1 firmware'
    rc, out = gate_argv(repo, ['--bench'], hook_line)
    check('--bench: push line is HEAD over @{u}; stdin not read', head_line in out, out)
    check('--bench: the real gate runs to the bench step (not the plan)',
          rc == 1 and 'bench needed' in out and STUB in out
          and 'would bench' not in out, out)
    check('retry message names --bench and git push',
          'then run the same command again (--bench, or git push)' in out
          and 'then run git push again' not in out, out)
    rc, out = gate_argv(repo, ['--bench', '--fresh'], hook_line)
    check('--bench --fresh: notes ignored, runs to the bench step',
          rc == 1 and 'FRESH MODE' in out and 'fresh mode: notes ignored' in out
          and STUB in out, out)
    rc, out = gate_argv(repo, ['--plan'], hook_line)
    check('--plan unchanged: same push line, plan only, rc 0',
          rc == 0 and head_line in out and 'would bench' in out
          and STUB not in out, out)
    git(repo, 'branch', '-q', '--unset-upstream')
    git(repo, 'update-ref', '-d', 'refs/remotes/origin/bench-mode')
    rc, out = gate_argv(repo, ['--bench'])
    check('--bench with no @{u}: remote sha zeroes (rev-list --not --remotes)',
          f'refs/heads/bench-mode @ {fw[:12]}: 2 commit(s), 1 firmware' in out, out)
    rc, out = gate_argv(repo, ['--help'])
    check('--help: exits 0 cleanly without reading stdin',
          rc == 0 and 'Usage: pre_push_gate.py' in out, out)
    rc, out = gate_argv(repo, ['-h'])
    check('-h: exits 0 cleanly without reading stdin',
          rc == 0 and 'Usage: pre_push_gate.py' in out, out)
    git(repo, 'checkout', '-q', '--detach', 'HEAD')
    rc, out = gate_argv(repo, ['--plan'])
    check('--plan on detached HEAD: exits 0 without symbolic-ref crash',
          rc == 0 and f'HEAD @ {fw[:12]}:' in out, out)
    git(repo, 'checkout', '-q', 'radio')

    text = GATE.read_text(encoding='utf-8')
    n = text.count('then run the same command again (--bench, or git push)')
    check('every gate retry names --bench (source)',
          n == 18 and 'then run git push again' not in text
          and 'then push again' not in text, f'count={n}')
    check('flash-record block names expected .flashed.json folder (source)',
          '.flashed.json in {elf.parent}' in text, '')


def bench_key_v2_tests(repo, td, ft, pg, f, d, base,
                       gcc_a, gcc_b, pt_a, pt_b, tools, sdk) -> None:
    presets = dict(pg.PRESETS)

    print('test_bench_key_v2_deterministic_and_tool_inputs')
    k1 = ft.bench_key(repo, f, presets)
    check('same inputs -> same key', k1 == ft.bench_key(repo, f, presets))
    check('gate key == firmware_tree key', k1 == pg.bench_key(repo, f, False)[0])
    with env_set(RC_ARM_GCC=str(gcc_b)):
        check('new compiler version -> new key', ft.bench_key(repo, f, presets) != k1)
    with env_set(RC_PICOTOOL=str(pt_b)):
        check('new picotool version -> new key', ft.bench_key(repo, f, presets) != k1)
    check('other preset name -> new key',
          ft.bench_key(repo, f, dict(presets, vehicle='vehicle-x')) != k1)
    pa_b = fake_tool(tools / 'b', 'pioasm', PA_B)
    with env_set(RC_PIOASM=str(pa_b)):
        check('new pioasm version -> new key', ft.bench_key(repo, f, presets) != k1)
    sdk_head = git(sdk, 'rev-parse', 'HEAD')
    sub_head = git(sdk / 'lib' / 'tinyusb', 'rev-parse', 'HEAD')
    hdr = ft.key_input_header(ft.tool_versions(repo, f), presets).decode()
    sdk_shown = os.path.normpath(str(sdk)).replace('\\', '/')
    sdk_shown = sdk_shown.lower() if os.name == 'nt' else sdk_shown
    want_hdr = ('rc-bench-key v2\n[tool]\n'
                f'arm-none-eabi-gcc: {GCC_A}\npicotool: {PT_A}\npioasm: {PA_A}\n'
                f'pico-sdk: {sdk_shown}\npico-sdk-describe: 2.2.0\n'
                f'pico-sdk-head: {sdk_head}\n'
                f'pico-sdk-submodules: lib/tinyusb=ok:{sub_head}\n'
                'preset: station=station-flight vehicle=vehicle-flight\n')
    check('key text: rc-bench-key v2 and every [tool] line', hdr == want_hdr,
          hdr + '\n--- want ---\n' + want_hdr)

    print('test_bench_key_pico_sdk')
    (sdk / 'local.c').write_text('// local edit\n')
    git(sdk, 'add', 'local.c')
    v = ft.tool_versions(repo, f)
    check('dirty SDK -> describe 2.2.0-dirty', v['pico-sdk-describe'] == '2.2.0-dirty', v)
    check('dirty SDK -> new key', ft.bench_key(repo, f, presets) != k1)
    git(sdk, 'commit', '-q', '-m', 'local')
    check('new SDK commit -> new key', ft.bench_key(repo, f, presets) != k1)
    git(sdk, 'reset', '-q', '--hard', 'HEAD~1')
    check('SDK back at 2.2.0 -> same key again', ft.bench_key(repo, f, presets) == k1)
    gdir = git(repo, 'rev-parse', '--absolute-git-dir')
    with env_set(GIT_DIR=gdir, GIT_INDEX_FILE=str(Path(gdir) / 'index')):
        # A hook exports GIT_DIR for this repo. The SDK read must ignore it.
        check('hook GIT_DIR set -> same key (SDK read uses its own repo)',
              ft.bench_key(repo, f, presets) == k1)
        check('clean_git_env drops GIT_DIR and GIT_INDEX_FILE',
              not {'GIT_DIR', 'GIT_INDEX_FILE'} & set(ft.clean_git_env()))
    commit(sdk / 'lib' / 'tinyusb', 'tusb.h', '// moved', 'move sub')
    v = ft.tool_versions(repo, f)
    check('submodule moved -> state "moved" and new key',
          'lib/tinyusb=moved:' in v['pico-sdk-submodules']
          and ft.bench_key(repo, f, presets) != k1, v['pico-sdk-submodules'])
    git(sdk / 'lib' / 'tinyusb', 'reset', '-q', '--hard', 'HEAD~1')
    check('normalize_submodules: states, sorted, describe dropped',
          ft.normalize_submodules(' aaa lib/z (v1)\n-bbb lib/a\n+ccc lib/m (x)\n')
          == 'lib/a=uninit:bbb; lib/m=moved:ccc; lib/z=ok:aaa')
    check('docs-only commit keeps the key (same tools)',
          ft.bench_key(repo, d, presets) == ft.bench_key(repo, base, presets))

    print('test_bench_key_fails_closed')

    def raises(fn, text: str) -> bool:
        try:
            fn()
        except ft.FirmwareTreeError as exc:
            return text in str(exc)
        return False
    empty = fake_tool(tools / 'e', 'arm-none-eabi-gcc', '')
    bad = fake_tool(tools / 'x', 'arm-none-eabi-gcc', 'oops', rc=3)
    with env_set(RC_ARM_GCC=str(empty)):
        check('empty version output -> error',
              raises(lambda: ft.bench_key(repo, f, presets), 'never hashes an empty'))
    with env_set(RC_ARM_GCC=str(bad)):
        check('tool exits non-zero -> error',
              raises(lambda: ft.bench_key(repo, f, presets), 'exit 3'))
    with env_set(RC_PICOTOOL=str(td / 'no-such-picotool')):
        check('override path missing -> error',
              raises(lambda: ft.bench_key(repo, f, presets), 'is not a file'))
    check('no preset -> error', raises(lambda: ft.bench_key(repo, f, {}), 'preset'))
    plain = td / 'plain-sdk'
    plain.mkdir()
    with env_set(RC_PICO_SDK=str(plain)):
        check('SDK that is not a git checkout -> error, no version-name fallback',
              raises(lambda: ft.bench_key(repo, f, presets), 'git'))
    with env_set(RC_PICO_SDK=str(td / 'no-such-sdk')):
        check('missing SDK dir -> error',
              raises(lambda: ft.bench_key(repo, f, presets), 'not a directory'))
    with env_set(RC_PICO_SDK=str(sdk / 'lib')):
        check('SDK subdir (not the checkout top) -> error',
              raises(lambda: ft.bench_key(repo, f, presets), 'not the top'))

    print('test_sdk_path_lookup')
    old_sdk = os.environ.pop('RC_PICO_SDK')
    old_env_sdk = os.environ.pop('PICO_SDK_PATH', None)
    try:
        with env_set(HOME=str(td / 'h'), USERPROFILE=str(td / 'h')):
            check('no cache, no pico-vscode -> in-repo submodule',
                  ft.sdk_path(repo, f) == repo / 'pico-sdk')
            bf = repo / 'build_flight'
            bf.mkdir()
            (bf / 'CMakeCache.txt').write_text(f'PICO_SDK_PATH:PATH={sdk.as_posix()}\n')
            check('flight build CMakeCache.txt PICO_SDK_PATH wins',
                  ft.sdk_path(repo, f) == Path(sdk.as_posix()))
            bs = repo / 'build_station_flight'
            bs.mkdir()
            (bs / 'CMakeCache.txt').write_text('PICO_SDK_PATH:PATH=/elsewhere/sdk\n')
            check('two flight builds on different SDKs -> error',
                  raises(lambda: ft.sdk_path(repo, f), 'different Pico SDKs'))
            shutil.rmtree(bf)
            shutil.rmtree(bs)
            (repo / 'CMakeLists.txt').write_text('set(sdkVersion 2.2.0)\n')
            git(repo, 'add', 'CMakeLists.txt')
            git(repo, 'commit', '-q', '-m', 'pin sdk')
            pin_c = git(repo, 'rev-parse', 'HEAD')
            write_vs = td / 'h' / '.pico-sdk' / 'cmake' / 'pico-vscode.cmake'
            write_vs.parent.mkdir(parents=True)
            write_vs.write_text('# vscode\n')
            check('pico-vscode.cmake present -> ~/.pico-sdk/sdk/<sdkVersion>',
                  ft.sdk_path(repo, pin_c) == td / 'h' / '.pico-sdk' / 'sdk' / '2.2.0',
                  str(ft.sdk_path(repo, pin_c)))
            git(repo, 'reset', '-q', '--hard', 'HEAD~1')
    finally:
        os.environ['RC_PICO_SDK'] = old_sdk
        if old_env_sdk is not None:
            os.environ['PICO_SDK_PATH'] = old_env_sdk
    old_which, old_env = ft.shutil.which, os.environ.pop('RC_ARM_GCC')
    try:
        ft.shutil.which = lambda _n: None
        with env_set(HOME=str(td), USERPROFILE=str(td)):
            check('tool not found anywhere -> error naming RC_ARM_GCC',
                  raises(lambda: ft.resolve_tool('arm-none-eabi-gcc', repo, f),
                         'set RC_ARM_GCC='))
            (repo / 'CMakeLists.txt').write_text('set(toolchainVersion 9_9_Rel9)\n')
            git(repo, 'add', 'CMakeLists.txt')
            git(repo, 'commit', '-q', '-m', 'pins')
            pin_commit = git(repo, 'rev-parse', 'HEAD')
            pinned = (td / '.pico-sdk' / 'toolchain' / '9_9_Rel9' / 'bin')
            pinned.mkdir(parents=True)
            # Lookup only (not run): the name the resolver expects on this OS.
            (pinned / ('arm-none-eabi-gcc.exe' if os.name == 'nt'
                       else 'arm-none-eabi-gcc')).write_text('')
            got = ft.resolve_tool('arm-none-eabi-gcc', repo, pin_commit)
            check('pinned Pico VS Code toolchain found from CMakeLists.txt',
                  got.parent == pinned and got.stem == 'arm-none-eabi-gcc', str(got))
            git(repo, 'reset', '-q', '--hard', 'HEAD~1')
    finally:
        ft.shutil.which = old_which
        os.environ['RC_ARM_GCC'] = old_env
    rc, out = gate(repo, [f'refs/heads/feat {f} refs/heads/feat {d}'],
                   RC_ARM_GCC=str(empty))
    check('gate blocks with the reason when the key cannot be made',
          rc == 1 and 'PRE-PUSH BLOCKED' in out and 'empty version' in out, out)

    print('test_note_reuse_needs_same_boards')
    key = pg.bench_key(repo, f, write=True)[0]

    def note(*extra: str) -> None:
        git(repo, 'notes', '--ref', pg.NOTES_REF, 'add', '-f', '-m',
            '\n'.join(['rc-bench v2', 'result: PASS', 'roles: vehicle station',
                       *extra]), key)

    def plan(attached, fresh=False) -> str:
        old = pg.attached_board_serials
        pg.attached_board_serials = lambda: attached
        try:
            return captured(pg.handle_branch, repo, 'origin', 'refs/heads/feat',
                            f, d, True, fresh)
        finally:
            pg.attached_board_serials = old
    # A firmware change benches BOTH roles (2026-10-08).
    out = plan({'SER1', 'SER2'})
    check('firmware change -> roles vehicle and station',
          "roles=['vehicle', 'station']" in out, out)
    note('boards: vehicle=SER1 station=SER2')
    out = plan({'SER1', 'SER2', 'SER9'})
    check('same boards attached -> skip', 'skip flash and bench' in out, out)
    out = plan({'SER1', 'SER3'})
    check('other station board attached -> bench, names the serial',
          'would bench' in out and 'SER2' in out and 'not attached' in out, out)
    out = plan(set())
    check('no board attached -> bench', 'would bench' in out, out)
    out = plan(None)
    check('serials unreadable -> bench', 'would bench' in out and 'pyserial' in out, out)
    out = plan({'SER1', 'SER2'}, fresh=True)
    check('fresh mode -> bench even with a matching note',
          'would bench' in out and 'fresh mode' in out, out)
    note()
    out = plan({'SER1', 'SER2'})
    check('note without boards: line -> bench', 'no USB serial' in out, out)
    note('boards: vehicle=unknown station=SER2')
    out = plan({'unknown', 'SER2'})
    check('boards: vehicle=unknown is never reused', 'would bench' in out, out)
    git(repo, 'notes', '--ref', pg.NOTES_REF, 'add', '-f', '-m',
        'rc-bench v2\nresult: PASS\nroles: vehicle\nboards: vehicle=SER1', key)
    out = plan({'SER1', 'SER2'})
    check('vehicle-only note does not cover a firmware push (station needed)',
          'would bench' in out and 'station' in out, out)
    note('boards: vehicle=SER1 station=SER2')
    with env_set(RC_ARM_GCC=str(gcc_b)):
        out = plan({'SER1', 'SER2'})
    check('compiler update -> new key, old note not found',
          'would bench' in out and 'no note for key' in out, out)
    ok, why = pg.note_covers('result: PASS\nroles: vehicle station radio-link\n'
                             f'radio-link: {pg.bench_record.RADIO_PASS}\n'
                             'boards: vehicle=SER1\nradio_bench: b1', ['vehicle'], True,
                             {'SER1'}, '', 'b1')
    check('radio push needs both board serials', not ok and 'station' in why, why)
    ok, _ = pg.note_covers('result: PASS\nroles: vehicle station radio-link\n'
                           f'radio-link: {pg.bench_record.RADIO_PASS}\n'
                           'boards: vehicle=SER1 station=SER2\nradio_bench: b1',
                           ['vehicle'], True, {'SER1', 'SER2'}, '', 'b1')
    check('radio push with both boards attached -> reuse', ok)
    for partial in ('radio-link: 8/12 FAIL', 'radio-link: 11/11 PASS', ''):
        ok, why = pg.note_covers('result: PASS\nroles: vehicle station radio-link\n'
                                 + partial + '\nboards: vehicle=SER1 station=SER2\n'
                                 'radio_bench: b1', ['vehicle'], True,
                                 {'SER1', 'SER2'}, '', 'b1')
        check(f'radio note without the full {pg.bench_record.RADIO_PASS} line ({partial or "none"}) '
              '-> not reused', not ok and pg.bench_record.RADIO_PASS in why, why)

    print('test_attached_serials_skip_the_debug_probe')
    try:
        import serial.tools.list_ports  # noqa: F401
        from types import SimpleNamespace
        from unittest.mock import patch
        ports = [SimpleNamespace(device='COM5', vid=0x2E8A, pid=0x0009,
                                 serial_number='02FBDDB8E1CA1281'),
                 SimpleNamespace(device='COM7', vid=0x2E8A, pid=0x0009,
                                 serial_number='BEC71B8EDC6AEBD1'),
                 SimpleNamespace(device='COM4', vid=0x2E8A, pid=0x000C,
                                 serial_number='E663AC91D3487137')]
        with patch('serial.tools.list_ports.comports', return_value=ports):
            got = pg.attached_board_serials()
        check('two boards, not the debug probe (PID 0x000C)',
              got == {'02FBDDB8E1CA1281', 'BEC71B8EDC6AEBD1'}, got)
    except ImportError:
        print('  [SKIP] pyserial not installed')

    print('test_fresh_mode_switches')
    with env_set(RC_BENCH_FRESH='1'):
        check('RC_BENCH_FRESH=1 -> fresh', pg.fresh_mode(['gate']))
    with env_set(RC_BENCH_FRESH='0'):
        check('RC_BENCH_FRESH=0 -> not fresh', not pg.fresh_mode(['gate']))
    check('--fresh -> fresh', pg.fresh_mode(['gate', '--plan', '--fresh']))
    check('nothing set -> not fresh', not pg.fresh_mode(['gate']))
    rc, out = gate(repo, [f'refs/heads/feat {f} refs/heads/feat {d}'],
                   RC_BENCH_FRESH='1')
    check('real push in fresh mode: says so, ignores the note, benches '
          '(fails closed at the bench step here)',
          rc == 1 and 'FRESH MODE' in out and 'fresh mode: notes ignored' in out
          and STUB in out, out)

    print('test_bench_output_board_serial_goes_to_note')
    wt = td / 'wt'
    fake = wt / 'scripts' / 'fake_bench.py'
    fake.parent.mkdir(parents=True)
    fake.write_text("print('board_usb_serial: E6614C311B4A2E2F')\n"
                    "print('RESULT: 2/2 PASS')\n")
    res, ser = pg.run_bench(wt, 'fake_bench.py', f, 'vehicle bench')
    check('result and serial parsed', (res, ser) == ('2/2 PASS', 'E6614C311B4A2E2F'),
          f'{res} {ser}')
    fake.write_text("print('RESULT: 2/2 PASS')\n")
    out = captured(lambda: print(pg.run_bench(wt, 'fake_bench.py', f, 'vehicle bench')))
    check('no serial line -> unknown + warning',
          "'unknown'" in out and 'WARNING' in out, out)
    fake.write_text("import sys; print('uptime not rising'); sys.exit(3)\n")
    try:
        captured(lambda: pg.run_bench(wt, 'fake_bench.py', f, 'station bench'))
        ok3 = False
    except pg.GateFail as e:
        ok3 = ('exit 3' in str(e) and 'did not rise' in str(e)
               and 'port lost mid-check' in str(e)
               and 'no banner' in str(e) and 'after retries' in str(e))
    check('bench exit 3 (uptime flat or port lost mid-check) -> own hard-fail message', ok3)
    fake.write_text("import sys; print('ERROR: vehicle USB fault: port lost mid-check'); sys.exit(3)\n")
    try:
        captured(lambda: pg.run_bench(wt, 'fake_bench.py', f, 'vehicle bench'))
        ok3b = False
    except pg.GateFail as e:
        ok3b = 'exit 3' in str(e) and 'not back' in str(e)
    check('bench: vanished and never back -> exit 3 hard fail (not exit 2)', ok3b)
    fake.write_text("import sys; sys.exit(2)\n")
    try:
        captured(lambda: pg.run_bench(wt, 'fake_bench.py', f, 'station bench'))
        ok2 = False
    except pg.GateFail as e:
        ok2 = 'exit 2' in str(e) and 'a skip is a fail' in str(e)
    check('bench exit 2 (board absent at start) still a hard fail (unchanged)', ok2)
    fake.write_text("import sys; print('hardware check: vehicle: sensors came back: "
                    "Hardware 13/13 after the 2nd warm reset; recovered after 2nd warm "
                    "reset, not a clean run'); print('RESULT: 1/1 FAIL'); sys.exit(2)\n")
    try:
        captured(lambda: pg.run_bench(wt, 'fake_bench.py', f, 'radio link'))
        ok2r = False
    except pg.GateFail as e:
        ok2r = ('recovered after 2nd warm reset, not a clean run' in str(e)
                and 'blocked' in str(e))
    check('radio exit 2 after a 2nd-reset recovery: blocks, says not a clean run', ok2r)
    fake.write_text("import sys; print('hardware check: vehicle: sensors did not come "
                    "back: Hardware 11/11 after the 2nd warm reset, expected 13/13; still "
                    "short after 2nd warm reset.'); sys.exit(2)\n")
    try:
        captured(lambda: pg.run_bench(wt, 'fake_bench.py', f, 'radio link'))
        ok2s = False
    except pg.GateFail as e:
        ok2s = 'exhausted' in str(e) and 'power-cycle' in str(e)
    check('radio exit 2 still short after the 2nd reset: warm resets exhausted', ok2s)
    check('no 2nd-reset line -> no 2nd-reset note',
          pg.second_reset_note('hardware check: FAIL. vehicle: 11/11') == '')
    fake.write_text("import sys; sys.exit(4)\n")
    try:
        captured(lambda: pg.run_bench(wt, 'fake_bench.py', f, 'vehicle bench'))
        ok4 = False
    except pg.GateFail as e:
        ok4 = 'exit 4' in str(e) and 'reset' in str(e)
    check('bench exit 4 (vanished, back with lower uptime: reset) -> own hard-fail message', ok4)
    fake.write_text("import sys; print('RESULT: PASS'); sys.exit(0)\n")
    try:
        captured(lambda: pg.run_bench(wt, 'fake_bench.py', f, 'vehicle bench'))
        ok0 = True
    except pg.GateFail as e:
        ok0 = 'exit' not in str(e)
    check('bench exit 0 (vanished, back with higher uptime) -> no exit-code hard fail', ok0)

    print('test_pass_note_format (bench steps faked, no board)')
    saved = {n: getattr(pg, n) for n in ('prepare_worktree',
                                          'build_role', 'flash_recorded', 'run_bench',
                                          'early_board_check', 'read_board_flight_hash')}
    saved_tree = ft.elf_tree_id
    try:
        pg.early_board_check = lambda *a, **k: None
        pg.prepare_worktree = lambda *a, **k: None
        ft.elf_tree_id = lambda *a, **k: 'feedface' * 5
        pg.build_role = lambda wt, r, want, keyed: (wt / 'rocketchip.elf', 'abc123')
        pg.flash_recorded = lambda elf: True
        pg.read_board_flight_hash = lambda role, **k: 'abc123'
        pg.run_bench = lambda wt, script, sha, label, **k: (
            '2/2 PASS', 'SER1' if label.startswith('vehicle') else 'SER2')
        with env_set(RC_BENCH_FRESH='1'):
            out = captured(pg.handle_branch, repo, 'origin', 'refs/heads/feat',
                           f, d, False, True)
    finally:
        for n, v in saved.items():
            setattr(pg, n, v)
        ft.elf_tree_id = saved_tree
    body = git(repo, 'notes', '--ref', pg.NOTES_REF, 'show', key)
    want_lines = ['rc-bench v2', 'result: PASS', f'commit: {f}',
                  'firmware_tree: ' + 'feedface' * 5, 'roles: vehicle station',
                  'boards: vehicle=SER1 station=SER2', f'arm-none-eabi-gcc: {GCC_A}',
                  f'picotool: {PT_A}', f'pioasm: {PA_A}', 'pico-sdk-describe: 2.2.0',
                  'preset: station=station-flight vehicle=vehicle-flight',
                  'fresh: yes', 'vehicle: 2/2 PASS image flight-abc123',
                  'station: 2/2 PASS image flight-abc123']
    check('note has the v2 lines', all(ln in body.splitlines() for ln in want_lines),
          body + '\n---\n' + out)
    check('citation line printed', 'Verified at push:' in out, out)
    check('flash transport printed for each role',
          'vehicle flash transport:' in out and 'station flash transport:' in out, out)
    out = plan({'SER1', 'SER2'})
    check('the new note is reused with the same boards', 'skip flash and bench' in out, out)

    print('test_role_table_and_usb_flash_instructions')
    check('every role: build dir, preset, bench script (no flash path per role)',
          all(len(v) == 3 for v in pg.ROLES.values()), str(pg.ROLES))
    for r in pg.ROLES:
        txt = pg.flash_instructions(td / 'wt', r, td / 'x.elf', 'PT')
        check(f'{r}: USB picotool load -f, then --record-only, LED + CDC, no reset halt',
              txt.index('picotool') < txt.index('PT load') < txt.index('--record-only')
              < txt.index('LED + CDC') and 'No reset halt' in txt, txt)
        check(f'{r}: no probe / SWD / OpenOCD path offered',
              'Path 2' not in txt and 'SWD' not in txt and 'OpenOCD' not in txt
              and 'probe' not in txt.lower(), txt)
        check(f'{r}: instructions name the role', txt.lstrip().startswith(r), txt)
    src = GATE.read_text(encoding='utf-8')
    check('the gate has no probe identification code',
          not any(n in src for n in ('identify_probe', 'probe_target', 'openocd',
                                     'OpenOCD', 'probe_flagged', 'probe-not-flagged',
                                     'probe_role')),
          [n for n in ('identify_probe', 'probe_target', 'openocd', 'OpenOCD',
                       'probe_flagged', 'probe-not-flagged', 'probe_role') if n in src])

    print('test_early_board_check (before the build)')
    try:
        pg.early_board_check(['station', 'vehicle'], {'S1'})
        ok = False
    except pg.GateFail as e:
        ok = 'board missing' in str(e)
    check('1 board for a 2-role push -> hard fail before build', ok)
    pg.early_board_check(['station', 'vehicle'], {'S1', 'S2'})
    pg.early_board_check(['station'], None)
    check('enough boards / no pyserial -> no early block', True)

    print('test_board_config (boards.local.json roles, leftover probe key ignored)')
    import board_config as bc
    cfgp = td / 'boards.local.json'
    cfgp.write_text('{"boards": ['
                    '{"serial": "aaaa000011112222", "role": "vehicle", "probe": false},'
                    '{"serial": "E6614C311B4A2E2F", "role": "station", "probe": true}]}')
    cfg = bc.load(cfgp)
    check('config maps roles (serial upper-cased)',
          bc.role_of('AAAA000011112222', cfg) == 'vehicle'
          and bc.role_serial('station', cfg, {})[:2] == ('E6614C311B4A2E2F', 'boards.local.json'))
    check('a leftover "probe" key loads and is ignored (no attribute, no error)',
          len(cfg) == 2 and not hasattr(cfg['E6614C311B4A2E2F'], 'probe')
          and not hasattr(bc, 'probe_flagged')
          and 'probe' not in {f.name for f in __import__('dataclasses').fields(bc.Board)},
          str(cfg))
    cfgp2 = td / 'odd.json'
    cfgp2.write_text('{"boards": [{"serial": "aaaa000011112222", "role": "vehicle",'
                     ' "probe": "yes", "colour": 3}]}')
    check('a leftover "probe" key of any type is ignored, not an error',
          bc.role_of('AAAA000011112222', bc.load(cfgp2)) == 'vehicle')
    check('missing file -> None, falls back to RC_*_USB_SERIAL then banner peek',
          bc.load(td / 'nope.json') is None
          and bc.role_serial('vehicle', None, {'RC_VEHICLE_USB_SERIAL': 'abc'}) == ('ABC', 'RC_VEHICLE_USB_SERIAL', False)
          and bc.role_serial('vehicle', None, {}) == (None, 'banner peek', False))
    check('unknown serial is reported, not given a role',
          bc.unknown_serials({'AAAA000011112222', 'beef0000beef0000'}, cfg) == ['BEEF0000BEEF0000']
          and bc.role_of('BEEF0000BEEF0000', cfg) is None
          and 'not used for any role' in bc.unknown_message('BEEF0000BEEF0000'))
    for bad, why in (('{"boards": [{"serial": "A", "role": "rover"}]}', 'role'),
                     ('{"boards": [{"serial": "A", "role": "vehicle"},'
                      '{"serial": "B", "role": "vehicle"}]}', 'one board per role'),
                     ('not json', 'JSON')):
        cfgb = td / 'bad.json'; cfgb.write_text(bad)
        try:
            bc.load(cfgb); okb = False
        except bc.BoardConfigError as e:
            okb = why in str(e)
        check(f'malformed config is an error, never ignored ({why})', okb)
    out = captured(lambda: pg.early_board_check(
        ['station', 'vehicle'], {'AAAA000011112222', 'E6614C311B4A2E2F', 'BEEF0000BEEF0000'},
        cfg_fn=lambda: cfg))
    check('early check with config: listed boards attached pass, extra serial reported',
          'BEEF0000BEEF0000' in out and 'not in boards.local.json' in out, out)
    try:
        captured(lambda: pg.early_board_check(['station', 'vehicle'],
                                              {'E6614C311B4A2E2F', 'BEEF0000BEEF0000'},
                                              cfg_fn=lambda: cfg))
        okm = False
    except pg.GateFail as e:
        okm = 'vehicle board AAAA000011112222' in str(e)
    check('early check with config: listed vehicle missing -> hard fail (unlisted board not used)', okm)
    import json as _json
    ex = _json.loads((Path(__file__).resolve().parent / 'ci' / 'boards.example.json').read_text())
    exf = td / 'ex.json'; exf.write_text(_json.dumps(ex))
    check('boards.example.json loads cleanly', len(bc.load(exf)) == 2)
    gi = (Path(__file__).resolve().parents[1] / '.gitignore').read_text()
    check('boards.local.json is gitignored', 'scripts/ci/boards.local.json' in gi)

    print('test_flash_instructions_text')
    elf = td / 'wt' / 'build' / 'rocketchip.elf'
    for r in pg.ROLES:
        txt = pg.flash_instructions(td / 'wt', r, elf, 'PT')
        check(f'{r}: flash is picotool load -f over USB, then --record-only, LED + CDC, '
              'no reset halt',
              txt.index('Flash over USB with picotool') < txt.index('PT load')
              < txt.index('--record-only') < txt.index('LED + CDC')
              and 'No reset halt' in txt, txt)

    print('test_build_list_completeness_blocks')
    import check_elf_paths as cep
    old = cep.check
    try:
        def fake_check(wt, bdirs):
            r = cep.Result()
            r.uncovered = {'tools/x.h': {'build_flight:deps'}}
            return r
        cep.check = fake_check
        try:
            pg.check_list_complete(td, td, 'vehicle')
            check('uncovered file -> block', False)
        except pg.GateFail as exc:
            check('uncovered file -> block, names it', 'tools/x.h' in str(exc), str(exc))
        def fake_unclassified(wt, bdirs):
            r = cep.Result()
            r.unclassified = {'src/new.cpp': {'build_flight:deps'}}
            return r
        cep.check = fake_unclassified
        try:
            pg.check_list_complete(td, td, 'vehicle')
            check('unclassified file -> block', False)
        except pg.GateFail as exc:
            m = str(exc)
            check('unclassified file -> block as a CLASSIFICATION failure, not as "not in [elf]"',
                  'CLASSIFICATION failure' in m and 'src/new.cpp' in m
                  and 'not in [elf]' not in m, m)
        cep.check = lambda wt, bdirs: cep.Result()
        try:
            pg.check_list_complete(td, td, 'vehicle')
            check('complete list -> ok', True)
        except pg.GateFail as exc:
            check('complete list -> ok', False, str(exc))
    finally:
        cep.check = old

    print('test_build_compiler_must_match_key')
    bdir = td / 'bdir'
    bdir.mkdir()
    keyed = ft.tool_versions(repo, f)

    def cache(gcc: Path, sdk_dir: Path, extra: str = '') -> None:
        (bdir / 'CMakeCache.txt').write_text(
            f'CMAKE_C_COMPILER:STRING={gcc}\nPICO_SDK_PATH:PATH={sdk_dir}\n'
            'picotool_DIR:PATH=picotool_DIR-NOTFOUND\n' + extra)

    def blocks(text: str) -> bool:
        try:
            pg.check_build_tools(bdir, 'vehicle', keyed, repo)
        except pg.GateFail as exc:
            return text in str(exc)
        return False
    cache(gcc_a, sdk)
    try:
        pg.check_build_tools(bdir, 'vehicle', keyed, repo)
        check('same compiler and SDK -> ok', True)
    except pg.GateFail as exc:
        check('same compiler and SDK -> ok', False, str(exc))
    cache(gcc_b, sdk)
    check('other compiler -> block, names RC_ARM_GCC', blocks('RC_ARM_GCC'))
    other_sdk = td / 'sdk2'
    shutil.copytree(sdk, other_sdk, symlinks=True)
    cache(gcc_a, other_sdk)
    check('build used another SDK path -> block, names RC_PICO_SDK', blocks('RC_PICO_SDK'))
    cache(gcc_a, td / 'plain-sdk')
    check('build SDK not a git checkout -> block', blocks('git'))
    if os.name != 'nt':
        pdir = tools / 'pio_dir'
        fake_tool(pdir, 'pioasm', PA_B)
        cache(gcc_a, sdk, f'pioasm_DIR:PATH={pdir}\n')
        check('build used another pioasm -> block, names RC_PIOASM', blocks('RC_PIOASM'))
        cache(gcc_a, sdk)
        (bdir / 'build.ninja').write_text(
            f'build x.pio.h: CUSTOM_COMMAND x.pio\n  COMMAND = cd /b && {pdir}/pioasm -o c-sdk x.pio x.pio.h\n')
        check('pioasm read from build.ninja (pico-vscode, no pioasm_DIR in cache)',
              ft.tool_from_cache('pioasm', bdir) == pdir / 'pioasm'
              and blocks('RC_PIOASM'), str(ft.tool_from_cache('pioasm', bdir)))
        (bdir / 'build.ninja').unlink()
    else:
        print('  [SKIP] pioasm_DIR check needs a real pioasm.exe on Windows')


def hw_expect_tests(pg) -> None:
    """Expected hardware: profiles, inhibits, bench judging, notes (Nathan
    2026-11-23). Pure functions, no board."""
    import datetime as _dt
    import json as _json
    import board_config as bc
    sys.path.insert(0, str(HERE / 'ci'))
    print('test_board_profiles (tracked board_profiles.json)')
    profiles = bc.parse_profiles((HERE / 'ci' / bc.PROFILES_FILE).read_text(encoding='utf-8'))
    fe = profiles['feather_rp2350']
    fj = profiles['fruit_jam']
    check('tracked profiles load', fe.role == 'vehicle' and fj.role == 'station')
    check('vehicle: IMU and baro required, radio and GPS expected',
          fe.parts == {'imu': 'required', 'baro': 'required',
                       'radio': 'expected', 'gps': 'expected'}, str(fe.parts))
    check('station: radio and GPS expected, no IMU or baro expected',
          fj.parts == {'imu': 'absent', 'baro': 'absent',
                       'radio': 'expected', 'gps': 'expected'}, str(fj.parts))

    def bad_profile(obj) -> bool:
        try:
            bc.parse_profiles(_json.dumps(obj))
        except bc.BoardConfigError:
            return True
        return False
    ok_parts = {'imu': 'required', 'baro': 'required', 'radio': 'optional', 'gps': 'optional'}
    check('profile missing a part -> error',
          bad_profile({'profiles': {'x': {'role': 'vehicle', 'parts': {'imu': 'required'}}}}))
    check('unknown level -> error', bad_profile({'profiles': {'x': {
        'role': 'vehicle', 'parts': dict(ok_parts, gps='maybe')}}}))
    check('unknown role -> error', bad_profile({'profiles': {'x': {
        'role': 'rover', 'parts': ok_parts}}}))

    print('test_gate_inhibits (per branch, expire on merge or date)')
    rows = bc.parse_inhibits((HERE / 'ci' / bc.INHIBITS_FILE).read_text(encoding='utf-8'))
    check('tracked inhibit list is empty on main', rows == [], str(rows))
    text = _json.dumps({'inhibits': [
        {'branch': 'grok/x', 'kind': 'warning', 'id': 'radio-gap', 'reason': 'known'},
        {'branch': 'grok/x', 'kind': 'not-fitted', 'role': 'station', 'part': 'gps',
         'reason': 'GPS on the vehicle this week', 'until': '2026-11-30'},
        {'branch': 'grok/x', 'kind': 'warning', 'id': 'shape-isolate', 'reason': 'old',
         'until': '2026-11-01'},
        {'branch': 'grok/other', 'kind': 'warning', 'id': 'unknown-serial', 'reason': 'n/a'},
    ]})
    rows = bc.parse_inhibits(text)
    act, exp = bc.active_inhibits(rows, 'grok/x', _dt.date(2026, 11, 23))
    check('entries for the pushed branch apply, others ignored',
          sorted(x.target for x in act) == ['radio-gap', 'station:gps'],
          str([x.target for x in act]))
    check('dated entry past its date -> expired, not applied',
          [x.target for x in exp] == ['shape-isolate'], str([x.target for x in exp]))
    act_main, _ = bc.active_inhibits(rows, 'main', _dt.date(2026, 11, 23))
    check('after merge (push to main) -> nothing applies', act_main == [])
    check('branch from hook ref and from --plan upstream',
          bc.branch_of('refs/heads/grok/x') == 'grok/x'
          and bc.branch_of('refs/remotes/origin/grok/x') == 'grok/x')

    def bad_inhibit(entry) -> bool:
        try:
            bc.parse_inhibits(_json.dumps({'inhibits': [entry]}))
        except bc.BoardConfigError:
            return True
        return False
    check('inhibit without a reason -> error',
          bad_inhibit({'branch': 'b', 'kind': 'warning', 'id': 'radio-gap'}))
    check('bad until date -> error', bad_inhibit(
        {'branch': 'b', 'kind': 'warning', 'id': 'radio-gap', 'reason': 'r', 'until': 'soon'}))
    check('unknown kind (no failure inhibits) -> error', bad_inhibit(
        {'branch': 'b', 'kind': 'fail', 'id': 'x', 'reason': 'r'}))

    print('test_expectations (profile + not-fitted entries)')
    e = bc.expectations(fj, 'station', act)
    check('station: GPS not fitted by entry, radio fitted, IMU absent',
          e == {'imu': 'absent', 'baro': 'absent', 'radio': 'fitted',
                'gps': 'not-fitted'}, str(e))
    opt_fj = bc.Profile('opt', 'station', {
        'imu': 'absent', 'baro': 'absent', 'radio': 'optional', 'gps': 'optional'})
    check('optional part maps to optional in expectations',
          bc.expectations(opt_fj, 'station', []) == {
              'imu': 'absent', 'baro': 'absent', 'radio': 'optional', 'gps': 'optional'})
    check('expect round-trips through --expect',
          bc.parse_expect(bc.format_expect(e)) == e)
    req = bc.parse_inhibits(_json.dumps({'inhibits': [
        {'branch': 'b', 'kind': 'not-fitted', 'role': 'vehicle', 'part': 'baro', 'reason': 'r'}]}))
    try:
        bc.expectations(fe, 'vehicle', req)
        blocked = False
    except bc.BoardConfigError:
        blocked = True
    check('required part (baro) cannot be marked not fitted', blocked)
    try:
        bc.expectations(fj, 'vehicle', [])
        blocked = False
    except bc.BoardConfigError:
        blocked = True
    check('profile role does not match the board role -> error', blocked)

    print('test_warn_inhibit (shown, never silent)')
    pg.WARN_INHIBITS.clear()
    pg.WARN_INHIBITS['radio-gap'] = 'known on this branch'
    out = captured(pg.warn, 'radio not benched', 'radio-gap')
    check('inhibited warning prints as INHIBITED with its reason',
          'INHIBITED [radio-gap] (known on this branch)' in out, out)
    out = captured(pg.warn, 'other', 'shape-isolate')
    check('other warning still prints as WARNING with its id',
          'WARNING [shape-isolate]' in out, out)
    pg.WARN_INHIBITS.clear()

    print('test_radio_code_needs_radio')
    opt = {'imu': 'absent', 'baro': 'absent', 'radio': 'optional', 'gps': 'optional'}
    vopt = {'imu': 'fitted', 'baro': 'fitted', 'radio': 'optional', 'gps': 'optional'}
    up = captured(lambda: print(pg.radio_needs_radio({'station': opt, 'vehicle': vopt})))
    check('optional radio -> required (fitted) for a radio-code push',
          "'radio': 'fitted'" in up, up)
    try:
        pg.radio_needs_radio({'station': dict(opt, radio='not-fitted')})
        blocked = False
    except pg.GateFail as exc:
        blocked = 'needs a radio' in str(exc)
    check('radio-code push with the radio not fitted -> blocked with the reason', blocked)

    print('test_note_expect_line (note reused only for the same hardware)')
    line = pg.note_expect_line({'station': opt, 'vehicle': None})
    check('expect line lists only roles with a profile',
          line == 'expect: station=' + bc.format_expect(opt), line)
    check('no profiles -> no expect line (legacy note)',
          pg.note_expect_line({'station': None}) == '')
    note = 'result: PASS\nroles: station\nboards: station=SER2\n' + line + '\n'
    ok, _ = pg.note_covers(note, ['station'], False, {'SER2'}, line)
    check('same expected hardware -> reused', ok)
    other = pg.note_expect_line({'station': dict(opt, gps='not-fitted')})
    ok, why = pg.note_covers(note, ['station'], False, {'SER2'}, other)
    check('different expected hardware -> not reused', not ok and 'differs' in why, why)
    ok, _ = pg.note_covers('result: PASS\nroles: station\nboards: station=SER2\n',
                           ['station'], False, {'SER2'}, '')
    check('legacy note, legacy push -> reused as before', ok)

    print('test_split_push (EVALUATION script, push-shape grouping)')
    import split_push as sp
    cs = ['a', 'b', 'c', 'd', 'e', 'f', 'g', 'h']
    fw = {c: True for c in cs}
    g = sp.split(cs, fw, {}, 5)
    check('8 firmware commits, max 5 -> 5 then 3', [len(x) for x in g] == [5, 3], str(g))
    g = sp.split(['d1', 'f1', 'iso', 'd2', 'f2'],
                 {'f1': True, 'iso': True, 'f2': True}, {'iso': True}, 5)
    check('isolate commit alone among firmware; docs ride along',
          g == [['d1', 'f1'], ['iso', 'd2'], ['f2']], str(g))
    g = sp.split(['d1', 'd2'], {}, {}, 5)
    check('docs only -> one push', g == [['d1', 'd2']], str(g))

    print('test_station_bench_judging (--expect)')
    try:
        import station_bench_sim as sb
    except ImportError as exc:
        print(f'  [SKIP] station_bench_sim needs pyserial ({exc})')
        return
    na = lambda n: f'[N/A ] {n} not installed\n'
    base_out = na('ICM-20948') + na('DPS310')
    ok, _, nas, warns = sb.judge_hw_status(base_out + na('GPS'), opt)
    check('optional GPS missing -> pass, N/A by name, no warning',
          ok and nas == ['gps'] and warns == [], f'{nas} {warns}')
    ok, _, nas, _ = sb.judge_hw_status(base_out + '[PASS] GPS init (I2C at 0x10)\n', opt)
    check('optional GPS present -> pass, not N/A', ok and nas == [])
    ok, detail, _, _ = sb.judge_hw_status(base_out + '[FAIL] GPS init failed\n', opt)
    check('optional GPS present but [FAIL] -> fail', not ok, detail)
    ok, _, _, warns = sb.judge_hw_status(
        '[PASS] ICM-20948 init (WHO_AM_I=0xEA)\n' + na('DPS310') + na('GPS'), opt)
    check('unexpected IMU on the station -> warning only',
          ok and [w[0] for w in warns] == ['imu'], str(warns))
    veh = {'imu': 'fitted', 'baro': 'fitted', 'radio': 'optional', 'gps': 'optional'}
    ok, detail, _, _ = sb.judge_hw_status(na('ICM-20948') + '[PASS] DPS310 init OK\n', veh)
    check('required IMU missing -> fail', not ok and 'ICM-20948' in detail, detail)
    ok, _, _, _ = sb.judge_hw_status(base_out, None)
    check('no --expect -> legacy rule unchanged (IMU and baro [N/A])', ok)
    rv, _, _ = sb.judge_radio_version('no radio line', 'optional')
    check('optional radio not detected -> N/A', rv is None)
    for nothing in ('00', 'ff', 'FF'):
        rv, _, _ = sb.judge_radio_version(f'  RegVersion=0x{nothing} (expect 0x12)', 'optional')
        check(f'optional radio reads 0x{nothing} (no chip) -> N/A', rv is None)
        rv, _, _ = sb.judge_radio_version(f'  RegVersion=0x{nothing} (expect 0x12)', 'fitted')
        check(f'required radio reads 0x{nothing} (no chip) -> fail', rv is False)
    rv, _, _ = sb.judge_radio_version('  RegVersion=0x22 (expect 0x12)', 'optional')
    check('optional radio, wrong chip 0x22 -> fail', rv is False)
    rv, _, _ = sb.judge_radio_version('  RegVersion=0x12 (expect 0x12)', 'optional')
    check('optional radio 0x12 -> pass', rv is True)
    # Every combination of expected state x RegVersion reading against the
    # rule (Nathan 2026-11-23): a wrong chip fails in every state (failures
    # are never inhibited); required -> only 0x12 passes; optional -> no chip
    # (missing/0x00/0xFF) is N/A; not-fitted -> no chip is N/A, 0x12 warns
    # and passes; absent -> no chip passes, 0x12 warns and passes.
    readings = {'missing': 'no radio line', '00': '  RegVersion=0x00', 'ff': '  RegVersion=0xff',
                '12': '  RegVersion=0x12', '22': '  RegVersion=0x22'}
    def intended(state, r):
        if r == '22': return False, False
        chip = r == '12'
        if state == 'fitted': return chip, False
        if state == 'optional': return (True if chip else None), False
        if state == 'not-fitted': return (True if chip else None), chip
        return True, chip  # absent
    for state in ('fitted', 'optional', 'absent', 'not-fitted', None):
        for r, text in readings.items():
            got, detail, warns = sb.judge_radio_version(text, state)
            want, warn_want = intended(state or 'fitted', r)
            check(f'radio table: {state} x {r} -> {want}'
                  + (' + warning' if warn_want else ''),
                  got is want and bool(warns) == warn_want, f'{got} {detail} {warns}')
    rv, _, _ = sb.judge_radio_version('no radio line', 'fitted')
    check('radio required (radio-code push) but no RegVersion -> fail', rv is False)
    rv, _, _ = sb.judge_radio_version('no radio line', None)
    check('no --expect -> radio still required (legacy)', rv is False)
    hw_status_table(sb)
    r75_station_tests(sb)
    try:
        import bench_sim as vb
    except ImportError as exc:
        print(f'  [SKIP] bench_sim needs pyserial ({exc})')
        return
    vehicle_radio_table(vb)
    statechart_replay(pg, bc, sb, vb)


def r75_station_tests(sb) -> None:
    """R-75 TEMP: judge_r75 matches only the known station GPS latch, and a
    FAIL log is written with every captured read. Firmware text from the
    2026-12-18 00:06 station capture (flight-a5cf8191)."""
    print('test_r75_station_judge (R-75 TEMP)')
    hw = [('Hardware Status', sb.R75_HW_DETAIL)]
    gps = ('[gps] Station GPS: not connected (attempted=0)\n'
           '  PMTK writes: [-999,-999,-999]  window_hit:0  init:0  rst:0  '
           'i2c_abrt=0x00000001@0x10\n  err0=none  010=none  o010=0\n')
    scan = ('I2C bus scan:\n  Instance: I2C0\n'
            '  SDA=GPIO20 (state=1), SCL=GPIO21 (state=1)\n'
            '  Configured freq: 400000 Hz\n  0x18 (Unknown)\n  1 device(s) found\n')
    ok, why = sb.judge_r75(hw, [], gps, scan)
    check('R-75: GPS-only [N/A], NACK at 0x10, idle bus, 0x18 answers -> match',
          ok and '0x10' in why and '1 other device' in why, why)
    cases = {
        'a second failed test': (hw + [('Health pipeline populated', 'x')], [], gps, scan),
        'GPS not shown (no [N/A] line)': ([('Hardware Status', 'GPS expected but not shown')],
                                          [], gps, scan),
        'another part failed too': ([('Hardware Status', 'DPS310 shown [FAIL] (baro absent); '
                                      + sb.R75_HW_DETAIL)], [], gps, scan),
        'fault markers': (hw, ['ASSERT'], gps, scan),
        'GPS initialized': (hw, [], gps.replace('not connected (attempted=0)',
                                                'initialized (attempted=1)'), scan),
        'abort at another address': (hw, [], gps.replace('@0x10', '@0x18'), scan),
        'abort without ADDR_NOACK': (hw, [], gps.replace('0x00000001@', '0x00000002@'), scan),
        'no abort line': (hw, [], '[gps] Station GPS: not connected (attempted=0)\n', scan),
        'SDA held low': (hw, [], gps, scan.replace('(state=1), SCL', '(state=0), SCL')),
        'SCL held low': (hw, [], gps, scan.replace('GPIO21 (state=1)', 'GPIO21 (state=0)')),
        'no other device': (hw, [], gps, scan.replace('  0x18 (Unknown)\n  1 device(s) found',
                                                      '  No devices found')),
        'no capture read': (hw, [], '', ''),
    }
    for name, args in cases.items():
        ok, why = sb.judge_r75(*args)
        check(f'R-75: {name} -> no match (normal FAIL)', not ok, why)

    print('test_bench_fail_log (R-75 TEMP)')
    d = Path(tempfile.mkdtemp(prefix='rc_failog_'))
    with env_set(**{sb.FAIL_LOG_ENV: str(d)}):
        p = sb.save_fail_log('a' * 40, 'COM7', '  [FAIL]  2. Hardware Status -- x',
                             {'hw': 'HWTEXT', 'diag': 'DIAGTEXT', 'boot': 'BOOTTEXT'},
                             gps, scan)
    text = p.read_text(encoding='utf-8') if p else ''
    check('fail log: in RC_BENCH_FAIL_DIR, named <stamp>_stn_<sha12>.txt',
          p is not None and p.parent == d and p.name.endswith('_stn_' + 'a' * 12 + '.txt'), str(p))
    check('fail log: report, GPS status, scan, Hardware Status, diag and boot text',
          all(s in text for s in ('[FAIL]  2. Hardware Status', 'not connected (attempted=0)',
                                  'SDA=GPIO20 (state=1)', 'HWTEXT', 'DIAGTEXT', 'BOOTTEXT',
                                  'commit: ' + 'a' * 40, 'port: COM7')), text)
    with env_set(**{sb.FAIL_LOG_ENV: ''}):
        default = sb.fail_log_dir()
    check('fail log default: logs/bench_fail of the main checkout (git common dir parent)',
          default.parts[-2:] == ('logs', 'bench_fail')
          and (default.parent.parent / '.git').exists(), str(default))


def hw_status_table(sb) -> None:
    """Every expected state x Hardware Status reading for each part."""
    print('test_hw_status_table (expect state x reading, every part)')
    reads = {
        'imu': {'fail': '[FAIL] ICM-20948 init failed', 'na': '[N/A ] ICM-20948 not installed',
                'pass': '[PASS] ICM-20948 init (WHO_AM_I=0xEA)'},
        'baro': {'fail': '[FAIL] DPS310 init failed', 'na': '[N/A ] DPS310 not installed',
                 'pass': '[PASS] DPS310 init OK, continuous mode active',
                 'warn': '[WARN] DPS310 init OK, continuous mode failed'},
        'gps': {'fail': '[FAIL] GPS init failed', 'na': '[N/A ] GPS not installed',
                'pass': '[PASS] GPS init (I2C at 0x10, 500us settling delay)'},
    }
    quiet = {'imu': 'absent', 'baro': 'absent', 'radio': 'optional', 'gps': 'absent'}
    for part, rs in reads.items():
        rs = dict(rs, missing='')
        others = ''.join(reads[o]['na'] + '\n' for o in reads if o != part)
        for state in ('fitted', 'optional', 'not-fitted', 'absent'):
            for r, line in rs.items():
                ok, detail, na, warns = sb.judge_hw_status(
                    others + line + '\n', dict(quiet, **{part: state}))
                present = r in ('pass', 'warn')
                if r == 'fail':
                    want = (False, False, False)
                elif state == 'fitted':
                    want = (present, False, False)
                elif state == 'optional':
                    want = (True, not present, False)
                elif state == 'not-fitted':
                    want = (True, not present, present)
                else:
                    want = (True, False, present)
                got = (ok, part in na, part in [w[0] for w in warns])
                check(f'hw table: {part} {state} x {r} -> ok={want[0]} '
                      f'na={want[1]} warn={want[2]}', got == want, f'{got} {detail}')


def preflight_text(radio: str, verdict: str = 'GO') -> str:
    """A vehicle preflight print (cli_print_preflight, "T%u %-10s %s")."""
    rows = [(1, 'IMU', 'GO'), (1, 'Baro', 'GO'), (1, 'ESKF', 'GO'),
            (2, 'GPS', 'NO-GO NO LOCK'), (2, 'Mag Cal', 'NO-GO NOT CALIBRATED')]
    if radio:
        rows.append((2, 'Radio HW', radio))
    rows += [(2, 'RF Link', 'NO-GO NO RX YET'), (2, 'Battery', 'GO (not monitored)')]
    body = ''.join(f'T{t} {n:<10} {r}\r\n' for t, n, r in rows)
    return (f'\r\n=== PREFLIGHT ===\r\n{body}MCU temp: GO  31.0C\r\n'
            f'----------------\r\nVERDICT:  {verdict}\r\n')


def vehicle_radio_table(vb) -> None:
    """Every expected radio state x T2 Radio HW reading (bug 1)."""
    print('test_vehicle_radio_table (expect state x T2 Radio HW reading)')
    check('preflight row format matches the firmware ("T%u %-10s %s")',
          'T2 Radio HW   NO-GO NOT INIT' in preflight_text('NO-GO NOT INIT'))
    reads = {'missing': preflight_text(''), 'go': preflight_text('GO'),
             'nogo': preflight_text('NO-GO NOT INIT'), 'no output': ''}
    def intended(state, r):
        go = r == 'go'
        if state is None: return True, False
        if state == 'fitted': return go, False
        if state == 'optional': return (True if go else None), False
        if state == 'not-fitted': return (True if go else None), go
        return True, go  # absent
    for state in ('fitted', 'optional', 'not-fitted', 'absent', None):
        for r, text in reads.items():
            got, detail, warns = vb.judge_preflight_radio(text, state)
            want, warn_want = intended(state, r)
            check(f'vehicle radio table: {state} x {r} -> {want}'
                  + (' + warning' if warn_want else ''),
                  got is want and bool(warns) == warn_want, f'{got} {detail} {warns}')
    veh = {'imu': 'fitted', 'baro': 'fitted', 'radio': 'optional', 'gps': 'optional'}
    res, na, _ = vb.judge_preflight_hw(preflight_text('NO-GO NOT INIT'), veh)
    check('optional radio NO-GO -> N/A by name, GPS optional not judged without hw_out',
          [(n, ok) for n, ok, _ in res] == [(vb.PREFLIGHT_RADIO_CHECK, None)]
          and na == [(vb.PREFLIGHT_RADIO_CHECK, 'radio')], f'{res} {na}')
    res, _, _ = vb.judge_preflight_hw(preflight_text('GO'), dict(veh, gps='fitted'))
    check('GPS expected fitted without Hardware Status output -> fail',
          (vb.HW_GPS_CHECK, False) in [(n, ok) for n, ok, _ in res], str(res))
    gps_pass = '[PASS] GPS init (I2C at 0x10, 500us settling delay)\n'
    gps_na = '[N/A ] GPS not installed\n'
    gps_fail = '[FAIL] GPS init failed\n'
    res, na, warns = vb.judge_preflight_hw(
        preflight_text('GO'), dict(veh, gps='fitted'), hw_out=gps_pass)
    check('GPS expected fitted + [PASS] GPS init -> pass',
          (vb.HW_GPS_CHECK, True) in [(n, ok) for n, ok, _ in res]
          and not na and not warns, f'{res} {na} {warns}')
    res, _, _ = vb.judge_preflight_hw(
        preflight_text('GO'), dict(veh, gps='fitted'), hw_out=gps_na)
    check('GPS expected fitted + [N/A ] GPS not installed -> fail',
          (vb.HW_GPS_CHECK, False) in [(n, ok) for n, ok, _ in res], str(res))
    res, _, _ = vb.judge_preflight_hw(
        preflight_text('GO'), dict(veh, gps='not-fitted'), hw_out=gps_fail)
    check('GPS [FAIL] under not-fitted inhibit -> still fail',
          (vb.HW_GPS_CHECK, False) in [(n, ok) for n, ok, _ in res], str(res))
    res, na, _ = vb.judge_preflight_hw(
        preflight_text('GO'), dict(veh, gps='optional'), hw_out=gps_na)
    check('GPS optional + [N/A ] -> N/A by name (hw_na)',
          (vb.HW_GPS_CHECK, None) in [(n, ok) for n, ok, _ in res]
          and (vb.HW_GPS_CHECK, 'gps') in na, f'{res} {na}')
    res, _, warns = vb.judge_preflight_hw(
        preflight_text('GO'), dict(veh, gps='not-fitted'), hw_out=gps_pass)
    check('GPS [PASS] under not-fitted inhibit -> pass with hw_warn',
          (vb.HW_GPS_CHECK, True) in [(n, ok) for n, ok, _ in res]
          and any(p == 'gps' for p, _ in warns), f'{res} {warns}')
    check('no --expect -> vehicle Tier 2 not judged (legacy)',
          vb.judge_preflight_hw(preflight_text('NO-GO NOT INIT'), None) == ([], [], []))


class FakeVehicle:
    """Serial stand-in for _bench_sim_run_inner: answers each key once."""
    def __init__(self, preflight: str,
                 hw_status: str = '[PASS] GPS init (I2C at 0x10, 500us settling delay)\r\n[debug] '):
        self.preflight, self.hw_status, self.pending = preflight, hw_status, ''
    def write(self, b: bytes) -> None:
        k = b.decode()
        self.pending = {'p': self.preflight, 'q': '[debug] ',
                        'b': self.hw_status, 'v': 'DEV_MODE on\r\n[main] ',
                        's': '  Phase:       IDLE\r\n[flight] '}.get(k, '[main] ')
    def read(self, n: int) -> bytes:
        out, self.pending = self.pending, ''
        return out.encode()


def run_vehicle_bench(vb, preflight: str, expect,
                      hw_status: str = '[PASS] GPS init (I2C at 0x10, 500us settling delay)\r\n[debug] ') -> tuple:
    from types import SimpleNamespace
    from unittest.mock import patch
    args = SimpleNamespace(_expect=expect, verbose=False, max_runtime=60.0)
    meta = SimpleNamespace(short_summary=lambda: 'fake vehicle')
    buf = io.StringIO()
    with patch.object(vb.time, 'sleep', lambda s: None), contextlib.redirect_stdout(buf):
        rc = vb._bench_sim_run_inner(FakeVehicle(preflight, hw_status), 'FAKE', meta, args)
    return rc, buf.getvalue()


def statechart_replay(pg, bc, sb, vb) -> None:
    """The statechart bug paths (GatePush.tla, 2026-11-23) replayed against
    the real gate and bench code. Bug paths: R2 (radio-code push, vehicle
    radio missing, preflight still GO) and R6 (a not-fitted inhibit turned a
    failed reading into N/A). The rest are the rules the model says hold."""
    import datetime as _dt
    import json as _json
    import hashlib as _hl
    print('test_statechart_replay (GatePush.tla paths on the real code)')
    prof = bc.parse_profiles((HERE / 'ci' / 'board_profiles.json').read_text(encoding='utf-8'))
    opt_prof = bc.parse_profiles(_json.dumps({'profiles': {
        'feather_rp2350': {'role': 'vehicle', 'parts': {
            'imu': 'required', 'baro': 'required', 'radio': 'optional', 'gps': 'optional'}},
        'fruit_jam': {'role': 'station', 'parts': {
            'imu': 'absent', 'baro': 'absent', 'radio': 'optional', 'gps': 'optional'}},
    }}))
    today = _dt.date(2026, 11, 23)
    exp = pg.radio_needs_radio({
        'vehicle': bc.expectations(prof['feather_rp2350'], 'vehicle', []),
        'station': bc.expectations(prof['fruit_jam'], 'station', [])})
    check('R2: radio-code push makes the vehicle radio fitted',
          exp['vehicle']['radio'] == bc.FITTED, str(exp['vehicle']))
    bare = preflight_text('NO-GO NOT INIT', verdict='GO')
    rc, out = run_vehicle_bench(vb, bare, exp['vehicle'])
    check('R2: vehicle with no radio, preflight VERDICT GO, radio required -> '
          'bench fails', rc == 1 and '[FAIL]  Radio HW (preflight)' in out, out[-600:])
    rc, out = run_vehicle_bench(vb, preflight_text('GO'), exp['vehicle'])
    check('R2: same push, radio fitted (T2 Radio HW GO) -> radio check passes',
          '[PASS]  Radio HW (preflight)' in out and '[PASS]  GPS (Hardware Status)' in out,
          out[-600:])
    rc, out = run_vehicle_bench(
        vb, preflight_text('GO'), exp['vehicle'],
        hw_status='[N/A ] GPS not installed\r\n[debug] ')
    check('expected vehicle GPS missing -> bench fails',
          rc == 1 and '[FAIL]  GPS (Hardware Status)' in out, out[-600:])
    vexp = bc.expectations(prof['feather_rp2350'], 'vehicle', [])
    rc, out = run_vehicle_bench(vb, bare, vexp)
    check('expected vehicle radio missing -> bench fails even on non-radio push',
          rc == 1 and '[FAIL]  Radio HW (preflight)' in out, out[-600:])
    vopt = bc.expectations(opt_prof['feather_rp2350'], 'vehicle', [])
    rc, out = run_vehicle_bench(vb, bare, vopt)
    check('R4: non-radio push, optional vehicle radio missing -> N/A by name '
          '(hw_na line for the gate)', '[N/A ]  Radio HW (preflight)' in out
          and bc.hw_na_line(vb.PREFLIGHT_RADIO_CHECK, 'radio') in out
          and ', 1 N/A' in out, out[-600:])

    inh = bc.parse_inhibits(_json.dumps({'inhibits': [{
        'branch': 'grok/x', 'kind': 'not-fitted', 'role': 'station',
        'part': 'radio', 'reason': 'replay'}]}))
    act, _ = bc.active_inhibits(inh, 'grok/x', today)
    sexp = bc.expectations(prof['fruit_jam'], 'station', act)
    check('R6: not-fitted inhibit accepted on expected station radio',
          sexp['radio'] == bc.NOT_FITTED, str(sexp))
    rv, d, _ = sb.judge_radio_version('  RegVersion=0x22 (expect 0x12)\n', sexp['radio'])
    check('R6: wrong chip 0x22 under a not-fitted inhibit still fails', rv is False, d)
    rv, d, _ = sb.judge_radio_version('  RegVersion=0xff (expect 0x12)\n', sexp['radio'])
    check('R6: no chip under a not-fitted inhibit -> N/A', rv is None, d)
    ok, d, na, _ = sb.judge_hw_status(
        '[N/A ] ICM-20948 not installed\n[N/A ] DPS310 not installed\n'
        '[FAIL] GPS init failed\n', dict(sexp, gps=bc.NOT_FITTED))
    check('R6: [FAIL] GPS under a not-fitted GPS inhibit still fails',
          ok is False and 'gps' not in na, f'{ok} {d} {na}')
    ok, _, _, _ = sb.judge_hw_status(
        '[N/A ] ICM-20948 not installed\n[N/A ] DPS310 not installed\n'
        '[FAIL] GPS init failed\n', dict(sexp, gps=bc.OPTIONAL))
    check('R6: the same reading fails without the inhibit', ok is False)
    vni = dict(vexp, radio=bc.NOT_FITTED)
    rv, d, w = vb.judge_preflight_radio(preflight_text('GO'), vni['radio'])
    check('R6 (vehicle): radio marked not fitted but GO -> pass with a warning',
          rv is True and w, f'{rv} {d} {w}')

    sopt = bc.expectations(opt_prof['fruit_jam'], 'station', [])
    rv, d, _ = sb.judge_radio_version('RegVersion=0xff\n', 'optional')
    check('R4: optional station radio reading 0xff -> N/A, not a fail', rv is None, d)
    rv, d, _ = sb.judge_radio_version('RegVersion=0xff\n', exp['station']['radio'])
    check('R2: radio push, station radio 0xff -> fail', rv is False, d)
    try:
        pg.radio_needs_radio({'station': dict(sopt, radio=bc.NOT_FITTED)})
        blk = False
    except pg.GateFail:
        blk = True
    check('R2: radio push + not-fitted inhibit -> blocked before the bench', blk)
    try:
        bc.expectations(prof['feather_rp2350'], 'vehicle', bc.active_inhibits(
            bc.parse_inhibits(_json.dumps({'inhibits': [{
                'branch': 'b', 'kind': 'not-fitted', 'role': 'vehicle',
                'part': 'imu', 'reason': 'r'}]})), 'b', today)[0])
        req = False
    except bc.BoardConfigError:
        req = True
    check('R3/R6: a required IMU cannot be marked not fitted', req)
    check('R3/R9: vehicle NO-GO with IMU and baro required -> FAIL',
          vb.preflight_nogo_message(vexp).startswith('FAIL'))
    lines = {'station': sopt, 'vehicle': vopt}
    na_note = ('result: PASS\nroles: vehicle station\nboards: station=S vehicle=V\n'
               + pg.note_expect_line(lines)
               + '\nna: station bench: Radio RegVersion (radio not fitted)\n')
    ok, why = pg.note_covers(na_note, ['vehicle', 'station'], False, {'S', 'V'},
                             pg.note_expect_line(pg.radio_needs_radio(lines)))
    check('R7: an N/A-radio note is not reused for a radio-code push', not ok, why)
    ok, why = pg.note_covers(na_note, ['vehicle', 'station'], False, {'S'},
                             pg.note_expect_line(lines))
    check('R1: a note is not reused when a noted board is not attached', not ok, why)
    ok, _ = pg.note_covers(na_note, ['vehicle', 'station'], False, None, '')
    check('R1: a note is not reused when serials cannot be read', not ok)
    with tempfile.TemporaryDirectory() as t:
        elf = Path(t) / 'rocketchip.elf'
        elf.write_bytes(b'new build')
        (Path(t) / 'rocketchip.elf.flashed.json').write_text(
            _json.dumps({'sha256': _hl.sha256(b'old build').hexdigest()}))
        check('R8: a flash record for an older ELF -> not recorded',
              pg.flash_recorded(elf) is False)
    ok, why = pg.flash_skip_ok(True, 'abc1234', 'abc1234')
    check('flash skip: sidecar plus matching banner -> skip flash',
          ok and why == 'flash already recorded')
    ok, why = pg.flash_skip_ok(True, 'abc1234', 'deadbeef')
    check('flash skip: sidecar present but banner is another image -> do not skip',
          (not ok) and 'deadbeef' in why and 'abc1234' in why)
    ok, why = pg.flash_skip_ok(True, 'abc1234', None)
    check('flash skip: sidecar present but banner unreadable -> do not skip',
          (not ok) and 'no flight-' in why)
    ok, why = pg.flash_skip_ok(False, 'abc1234', 'abc1234')
    check('flash skip: no sidecar -> do not skip, even if the banner matches',
          (not ok) and why == 'no flash record')

    # 2026-12-08 image pre-check: a checkout without boards.local.json (the
    # file is gitignored, so a new worktree has none) must still read the
    # banner through the banner-peek fallback.
    class _R:
        def __init__(self, value):
            self.value = value

    class _B:
        def __init__(self, role, git_hash, board=None):
            self.role = _R(role)
            self.git_hash = git_hash
            self.board = board
    ports = {'02FBDDB8E1CA1281': 'COM5', 'BEC71B8EDC6AEBD1': 'COM7'}
    banners = {'COM5': _B('vehicle', 'a60fa62b'), 'COM7': _B('station', 'a60fa62b')}
    peeked = []
    def peek(port):
        peeked.append(port)
        return banners[port]
    bc = pg.board_config
    got = {r: pg.read_board_flight_hash(r, ports_fn=lambda: ports, cfg_fn=lambda: None,
                                        peek_fn=peek)
           for r in ('vehicle', 'station')}
    check('image check: no boards.local.json -> banner peek finds each role',
          got == {'vehicle': 'a60fa62b', 'station': 'a60fa62b'}, repr(got))
    cfg = {'02FBDDB8E1CA1281': bc.Board('02FBDDB8E1CA1281', 'vehicle'),
           'BEC71B8EDC6AEBD1': bc.Board('BEC71B8EDC6AEBD1', 'station')}
    peeked.clear()
    got = pg.read_board_flight_hash('station', ports_fn=lambda: ports, cfg_fn=lambda: cfg,
                                    peek_fn=peek)
    check('image check: boards.local.json -> only the listed board is read',
          got == 'a60fa62b' and peeked == ['COM7'], repr((got, peeked)))
    only_veh = {'02FBDDB8E1CA1281': bc.Board('02FBDDB8E1CA1281', 'vehicle')}
    peeked.clear()
    got = pg.read_board_flight_hash('station', ports_fn=lambda: ports,
                                    cfg_fn=lambda: only_veh, peek_fn=peek)
    check('image check: config lists no station -> None, no banner peek (strict)',
          got is None and peeked == [], repr((got, peeked)))
    banners['COM7'] = _B('vehicle', 'a60fa62b')
    got = pg.read_board_flight_hash('vehicle', ports_fn=lambda: ports, cfg_fn=lambda: None,
                                    peek_fn=peek)
    check('image check: banner peek sees two vehicles -> None', got is None, repr(got))
    banners['COM7'] = _B('station', 'a60fa62b')

    # 2026-12-08, second gate bug: role_expectations read only boards.local.json,
    # so a checkout without it passed no --expect and the vehicle bench dropped
    # its Radio HW (preflight) check without a word.
    prof_text = (HERE / 'ci' / 'board_profiles.json').read_text(encoding='utf-8')
    prof = bc.parse_profiles(prof_text)
    saved_cf, saved_popen = pg.committed_file, pg.subprocess.Popen
    saved_env = {k: os.environ.pop(k, None)
                 for k in ('RC_VEHICLE_USB_SERIAL', 'RC_STATION_USB_SERIAL')}
    pg.committed_file = lambda repo, sha, name: prof_text if name == bc.PROFILES_FILE else None
    named = {'COM5': _B('vehicle', 'a60fa62b', 'adafruit feather rp2350 hstx'),
             'COM7': _B('station', 'a60fa62b', 'adafruit fruit jam')}
    try:
        res = {}
        text = captured(lambda: res.update(pg.role_expectations(
            Path('.'), 'x', ['vehicle', 'station'], [], cfg_fn=lambda: None,
            ports_fn=lambda: ports, peek_fn=lambda p: named[p], required=True)))
        check('no config file: the board profile comes from the banner',
              res.get('vehicle') == bc.expectations(prof['feather_rp2350'], 'vehicle', [])
              and res.get('station') == bc.expectations(prof['fruit_jam'], 'station', []),
              repr(res))
        check('no config file: the log says the profile came from the banner',
              'from banner "Board: adafruit feather rp2350 hstx"' in text
              and 'banner peek: COM5' in text, text)
        seen = []

        class _FakeP:
            def __init__(self, cmd, **kw):
                seen.append(cmd)
                self.stdout = iter([])

            def wait(self):
                return 1
        pg.subprocess.Popen = _FakeP
        exp_v = pg.radio_needs_radio(res)['vehicle']
        try:
            captured(lambda: pg.run_bench(Path('.'), 'bench_sim.py', 'x', 'vehicle bench',
                                          expect=exp_v))
        except Exception:  # noqa: BLE001
            pass
        pg.subprocess.Popen = saved_popen
        check('no config file: the vehicle bench is run with --expect (radio and GPS fitted)',
              seen and '--expect' in seen[0]
              and seen[0][seen[0].index('--expect') + 1]
              == 'imu=fitted,baro=fitted,radio=fitted,gps=fitted', repr(seen))

        # No way to find the profile: a radio push fails, never skips --expect.
        try:
            captured(lambda: pg.role_expectations(
                Path('.'), 'x', ['vehicle', 'station'], [], cfg_fn=lambda: None,
                ports_fn=lambda: {}, peek_fn=lambda p: None, required=True))
            failed = ''
        except pg.GateFail as exc:
            failed = str(exc)
        check('no config, no banner: a radio push FAILs (expected hardware unknown)',
              'cannot be worked out' in failed and 'does not skip' in failed, failed)
        other = {'COM5': _B('vehicle', 'a60fa62b', 'some other board'),
                 'COM7': _B('station', 'a60fa62b', 'adafruit fruit jam')}
        try:
            captured(lambda: pg.role_expectations(
                Path('.'), 'x', ['vehicle'], [], cfg_fn=lambda: None,
                ports_fn=lambda: ports, peek_fn=lambda p: other[p], required=True))
            failed = ''
        except pg.GateFail as exc:
            failed = str(exc)
        check('banner names no known profile: a radio push FAILs', 'cannot be worked out' in failed,
              failed)
        res = {}
        text = captured(lambda: res.update(pg.role_expectations(
            Path('.'), 'x', ['vehicle'], [], cfg_fn=lambda: None,
            ports_fn=lambda: {}, peek_fn=lambda p: None, required=False)))
        check('no push need, profile unknown: loud WARNING, legacy rules (never silent)',
              res == {'vehicle': None} and 'WARNING [hw-expect-unknown:vehicle]' in text, text)

        # A config file with no entry for a role is not guessed around.
        only_veh = {'02FBDDB8E1CA1281': bc.Board('02FBDDB8E1CA1281', 'vehicle',
                                                 'feather_rp2350')}
        peeked2 = []

        def peek2(p):
            peeked2.append(p)
            return named[p]
        try:
            captured(lambda: pg.role_expectations(
                Path('.'), 'x', ['vehicle', 'station'], [], cfg_fn=lambda: only_veh,
                ports_fn=lambda: ports, peek_fn=peek2, required=True))
            failed = ''
        except pg.GateFail as exc:
            failed = str(exc)
        check('config lists no station: a radio push FAILs, the banner is not used',
              'lists no station board (not guessed)' in failed and peeked2 == [], failed)
        res = {}
        text = captured(lambda: res.update(pg.role_expectations(
            Path('.'), 'x', ['vehicle', 'station'], [], cfg_fn=lambda: only_veh,
            ports_fn=lambda: ports, peek_fn=peek2, required=False)))
        check('config lists no station, no push need: station gets a WARNING, not a guess',
              res['station'] is None and res['vehicle'] is not None
              and 'WARNING [hw-expect-unknown:station]' in text and peeked2 == [], text)
        check('config with a board key: the log names the config file as the source',
              'from boards.local.json' in text, text)

        # RC_<ROLE>_USB_SERIAL is the second source, and the log names it.
        os.environ['RC_STATION_USB_SERIAL'] = 'BEC71B8EDC6AEBD1'
        b, src = pg.role_banner('station', None, lambda: ports, lambda p: named[p])
        check('serial variable finds the station board and says so',
              b is named['COM7'] and 'RC_STATION_USB_SERIAL' in src and 'COM7' in src, src)
        del os.environ['RC_STATION_USB_SERIAL']
        out = captured(lambda: pg.read_board_flight_hash(
            'vehicle', ports_fn=lambda: ports, cfg_fn=lambda: None,
            peek_fn=lambda p: named[p]))
        check('image check logs its source (banner peek)',
              'image check: vehicle board: banner peek: COM5' in out, out)

        # A radio-push expectation table with a missing role is a FAIL too.
        try:
            pg.radio_needs_radio({'station': dict(bc.expectations(prof['fruit_jam'],
                                                                  'station', [])),
                                  'vehicle': None})
            failed = ''
        except pg.GateFail as exc:
            failed = str(exc)
        check('radio_needs_radio: a role with no expected hardware FAILs',
              'no expected hardware for the vehicle' in failed, failed)
    finally:
        pg.committed_file, pg.subprocess.Popen = saved_cf, saved_popen
        for k, v in saved_env.items():
            if v is not None:
                os.environ[k] = v
    pg.WARN_INHIBITS.clear()
    pg.WARN_INHIBITS['unknown-serial'] = 'r'
    out = captured(lambda: (pg.warn('x', 'unknown-serial'),
                            pg.warn('y', 'hw-unexpected:station:radio')))
    check('R5: warnings (inhibited or not) print and never raise',
          'INHIBITED' in out and 'WARNING' in out, out)
    pg.WARN_INHIBITS.clear()


def radio_bench_gate_tests(pg, td: Path) -> None:
    """The radio bench is host tooling run from the gate's own checkout:
    its blob id keys note reuse, and the gate passes the role serials."""
    print('test_radio_bench_blob (gate checkout, HEAD, clean)')
    r = td / 'rbrepo'
    r.mkdir()
    git(r, 'init', '-q', '-b', 'main')
    git(r, 'config', 'user.name', 'test')
    git(r, 'config', 'user.email', 'test@example.invalid')
    commit(r, 'README', 'x', 'first')
    check('no script -> None, rule off', pg.radio_bench_blob(r) is None
          and not pg.radio_rule_active(r))
    (r / 'scripts').mkdir()
    (r / 'scripts' / 'radio_link_bench.py').write_text('# v1\n', encoding='utf-8')
    check('untracked script -> None', pg.radio_bench_blob(r) is None)
    git(r, 'add', 'scripts/radio_link_bench.py')
    check('staged, not committed -> None', pg.radio_bench_blob(r) is None)
    git(r, 'commit', '-q', '-m', 'script')
    blob = pg.radio_bench_blob(r)
    check('committed and clean -> blob id of HEAD:scripts/radio_link_bench.py',
          blob == git(r, 'rev-parse', 'HEAD:scripts/radio_link_bench.py')
          and pg.radio_rule_active(r), str(blob))
    (r / 'scripts' / 'radio_link_bench.py').write_text('# v2\n', encoding='utf-8')
    check('changed after commit -> None, rule off',
          pg.radio_bench_blob(r) is None and not pg.radio_rule_active(r))
    git(r, 'checkout', '-q', '--', 'scripts/radio_link_bench.py')
    check('restored -> blob again', pg.radio_bench_blob(r) == blob)
    pkg_dir = r / 'scripts' / 'radio_link_bench'
    pkg_dir.mkdir()
    (pkg_dir / 'steps.py').write_text('# step v1\n', encoding='utf-8')
    git(r, 'add', 'scripts/radio_link_bench/steps.py')
    git(r, 'commit', '-q', '-m', 'add radio package')
    pkg_blob = pg.radio_bench_blob(r)
    check('package committed -> combined hash differs from shim blob',
          pkg_blob is not None and pkg_blob != blob and pg.radio_rule_active(r), str(pkg_blob))
    (pkg_dir / 'steps.py').write_text('# step v2\n', encoding='utf-8')
    check('package file dirty -> None, rule off',
          pg.radio_bench_blob(r) is None and not pg.radio_rule_active(r))
    git(r, 'checkout', '-q', '--', 'scripts/radio_link_bench/steps.py')
    check('package file restored -> combined hash again',
          pg.radio_bench_blob(r) == pkg_blob)
    blob = pkg_blob

    print('test_note_reuse_needs_the_same_radio_bench')
    note = ('result: PASS\nroles: vehicle station radio-link\n'
            f'radio-link: {pg.bench_record.RADIO_PASS}\n'
            'boards: vehicle=SER1 station=SER2\nradio_bench: ' + blob + '\n')
    ser = {'SER1', 'SER2'}
    ok, _ = pg.note_covers(note, ['vehicle', 'station'], True, ser, '', blob)
    check('same script blob -> reuse', ok)
    ok, why = pg.note_covers(note, ['vehicle', 'station'], True, ser, '', 'f' * 40)
    check('other script blob -> not reused', not ok and 'radio bench script' in why, why)
    old = note.replace('radio_bench: ' + blob + '\n', '')
    ok, why = pg.note_covers(old, ['vehicle', 'station'], True, ser, '', blob)
    check('note with no radio_bench line -> not reused',
          not ok and 'no radio_bench line' in why, why)
    ok, why = pg.note_covers(note, ['vehicle', 'station'], True, ser, '', '')
    check('no script in the checkout -> not reused', not ok, why)
    plain = 'result: PASS\nroles: vehicle station\nboards: vehicle=SER1 station=SER2\n'
    ok, _ = pg.note_covers(plain, ['vehicle', 'station'], False, ser, '', '')
    check('a push with no radio path ignores radio_bench', ok)

    print('test_run_bench_runs_the_script_from_the_given_folder')
    seen: dict = {}

    class FakeProc:
        def __init__(self, cmd, **kw):
            seen['cmd'], seen['cwd'] = cmd, kw.get('cwd')
            self.stdout = iter(['board_usb_serial: VSER\n', 'RESULT: 7/7 PASS\n'])

        def wait(self):
            return 0

    real = pg.subprocess.Popen
    pg.subprocess.Popen = FakeProc
    try:
        res = captured(lambda: seen.update(
            out=pg.run_bench(r, 'radio_link_bench.py', 'abc123', 'radio link',
                             extra=['--vehicle-serial', 'V1', '--station-serial', 'S1'])))
    finally:
        pg.subprocess.Popen = real
    cmd = seen.get('cmd', [])
    check('script path is <folder>/scripts/radio_link_bench.py',
          any(str(c).endswith(str(Path('scripts') / 'radio_link_bench.py')) for c in cmd)
          and Path(seen.get('cwd', '')) == r, str(cmd))
    check('passes --commit and the role serials',
          '--commit' in cmd and cmd[cmd.index('--commit') + 1] == 'abc123'
          and cmd[-4:] == ['--vehicle-serial', 'V1', '--station-serial', 'S1'], str(cmd))
    check('reads RESULT: n/m PASS', seen.get('out', ('',))[0] == '7/7 PASS', res)


def irl_workflow_tests(repo: Path, pg, td: Path, base: str) -> None:
    """2026-11-30 workflow: fold-commit refusal, tip-then-bisect push bench
    with one automatic re-run (FLAKY reported, never a clean pass), the
    'every' alternative, Option P shape rules, and the 12/12-only record."""
    print('test_fold_commits_block_the_push')
    git(repo, 'checkout', '-q', '-b', 'irl', base)
    f1 = commit(repo, 'src/main.cpp', '// irl 1', 'irl fw 1')
    fx = commit(repo, 'src/main.cpp', '// irl fix', 'fixup! irl fw 1')
    rc, out = gate(repo, [f'refs/heads/irl {fx} refs/heads/irl {ZERO}'])
    check('fixup! commit in the push -> blocked before any bench',
          rc == 1 and 'must be folded first' in out and STUB not in out
          and 'fixup! irl fw 1' in out and '--autosquash' in out, out)
    for word in ('squash!', 'amend!'):
        git(repo, 'reset', '-q', '--hard', f1)
        sq = commit(repo, 'src/main.cpp', f'// {word}', f'{word} irl fw 1')
        rc, out = gate(repo, [f'refs/heads/irl {sq} refs/heads/irl {ZERO}'])
        check(f'{word} commit in the push -> blocked',
              rc == 1 and 'must be folded first' in out, out)
    git(repo, 'reset', '-q', '--hard', f1)
    rc, out = gate(repo, [f'refs/heads/irl {f1} refs/heads/irl {ZERO}'])
    check('"fixup" only in the body or another word -> not refused',
          'must be folded' not in out, out)

    print('test_bisect_next (pure)')
    fw = ['c0', 'c1', 'c2', 'c3', 'c4']
    check('no FAIL -> none', pg.bisect_next(fw, {}) == ('none', None))
    check('tip FAIL -> bench the midpoint',
          pg.bisect_next(fw, {'c4': ['FAIL', 'FAIL']}) == ('bench', 'c1'))
    check('midpoint PASS (not next to the FAIL) is trusted -> next midpoint',
          pg.bisect_next(fw, {'c4': ['FAIL'], 'c1': ['PASS']}) == ('bench', 'c2'))
    check('PASS right before the FAIL, one run -> rebench',
          pg.bisect_next(fw, {'c4': ['FAIL'], 'c2': ['FAIL'], 'c1': ['PASS']})
          == ('rebench', 'c1'))
    check('PASS twice right before the FAIL, FAIL twice -> found the FAIL',
          pg.bisect_next(fw, {'c4': ['FAIL'], 'c2': ['FAIL', 'FAIL'],
                              'c1': ['PASS', 'PASS']}) == ('found', 'c2'))
    check('E1: a lone FAIL names no commit -> rebench the FAIL',
          pg.bisect_next(fw, {'c4': ['FAIL'], 'c2': ['FAIL'], 'c1': ['PASS', 'PASS']})
          == ('rebench', 'c2'))
    check('pure bisect_next: FAIL+PASS counts as FAIL (the gate stops INCONCLUSIVE first)',
          pg.bisect_next(fw, {'c4': ['FAIL'], 'c2': ['FAIL'], 'c1': ['PASS', 'FAIL']})
          == ('bench', 'c0'))
    check('no base (root commit): c0 FAILs twice -> found c0',
          pg.bisect_next(fw, {'c4': ['FAIL'], 'c0': ['FAIL', 'FAIL']}) == ('found', 'c0'))
    check('E1: no base, c0 FAILs once -> rebench c0, no commit named',
          pg.bisect_next(fw, {'c4': ['FAIL'], 'c0': ['FAIL']}) == ('rebench', 'c0'))
    f0 = {'c4': ['FAIL'], 'c0': ['FAIL', 'FAIL']}
    check('E2: c0 FAILs twice, base not benched -> bench the base, no commit named',
          pg.bisect_next(fw, f0, 'B') == ('bench', 'B'))
    check('E2: base PASS once next to the FAIL -> rebench the base',
          pg.bisect_next(fw, dict(f0, B=['PASS']), 'B') == ('rebench', 'B'))
    check('E2: base PASS twice, c0 FAIL twice -> found c0',
          pg.bisect_next(fw, dict(f0, B=['PASS', 'PASS']), 'B') == ('found', 'c0'))
    check('E2: base FAIL once -> rebench the base',
          pg.bisect_next(fw, dict(f0, B=['FAIL']), 'B') == ('rebench', 'B'))
    check('E2: base FAIL twice -> base-bad, no commit named',
          pg.bisect_next(fw, dict(f0, B=['FAIL', 'FAIL']), 'B') == ('base-bad', 'B'))
    check('E2: the base is not benched while a lower PASS is known (c1 PASS twice)',
          pg.bisect_next(fw, {'c4': ['FAIL'], 'c2': ['FAIL', 'FAIL'],
                              'c1': ['PASS', 'PASS']}, 'B') == ('found', 'c2'))
    check('a trusted PASS once far from the FAIL is re-benched when it becomes adjacent',
          pg.bisect_next(fw, {'c4': ['FAIL'], 'c1': ['PASS'], 'c2': ['FAIL']})
          == ('rebench', 'c1'))

    print('test_bench_budget (brute force over every first failing commit)')

    def bisect_runs(n: int, bad: int, base_bad: bool = False) -> int:
        """Extra bench runs after the tip FAILed twice. ``bad``: index of the
        first failing commit; ``base_bad``: the base fails too (every commit
        then fails and the gate stops at 'base-bad')."""
        cs = [f'k{i}' for i in range(n)]
        res = {cs[-1]: ['FAIL', 'FAIL']}
        runs = 0
        while True:
            move, c = pg.bisect_next(cs, res, 'BASE')
            if move == 'base-bad':
                assert base_bad, (n, bad)
                return runs
            if move == 'found':
                assert not base_bad and c == cs[bad], (n, bad, c)
                return runs
            bad_now = base_bad or (c != 'BASE' and cs.index(c) >= bad)
            res.setdefault(c, []).append('FAIL' if bad_now else 'PASS')
            runs += 1
            assert runs < 40, (n, bad)
    worst = max(max(bisect_runs(pg.MAX_FIRMWARE_COMMITS, b)
                    for b in range(pg.MAX_FIRMWARE_COMMITS)),
                bisect_runs(pg.MAX_FIRMWARE_COMMITS, 0, True))
    check(f'{pg.MAX_FIRMWARE_COMMITS} firmware commits cost at most '
          f'{pg.MAX_EXTRA_BENCH_RUNS} extra bench runs (worst case {worst})',
          worst == pg.MAX_EXTRA_BENCH_RUNS == 5)
    worsts = {n: max(max(bisect_runs(n, b) for b in range(n)), bisect_runs(n, 0, True))
              for n in range(1, 41)}
    check('extra_bench_budget(n) holds for every n = 1 to 40 (worst case <= budget)',
          all(w <= pg.extra_bench_budget(n) for n, w in worsts.items()), worsts)
    check('extra_bench_budget(n) is the exact worst case for n = 2 to 40',
          all(w == pg.extra_bench_budget(n) for n, w in worsts.items() if n >= 2), worsts)
    check('extra_bench_budget: 2-3 -> 4, 4-7 -> 5, 8-15 -> 6, 16-31 -> 7, 32 -> 8',
          [pg.extra_bench_budget(n) for n in (2, 3, 4, 7, 8, 15, 16, 31, 32)]
          == [4, 4, 5, 5, 6, 6, 7, 7, 8])

    print('test_tip_then_bisect_flow (bench faked)')
    shas = [commit(repo, 'src/main.cpp', f'// b{i}', f'bisect fw {i}') for i in range(4)]
    tip = commit(repo, 'docs/irl.md', 'notes', 'docs after the chunk')
    calls: list = []
    outcomes: dict = {}

    fail_text: dict = {}

    def fake_bench_one(repo_, ctx, sha, record):
        calls.append((sha, record))
        res = outcomes[sha].pop(0)
        if res == 'R75':  # R-75 TEMP: what bench_one does with a marked station FAIL
            exc = pg.BenchFail(f'fake R-75 {sha[:7]}', output=(
                '[station bench]\n  [FAIL]  2. Hardware Status -- GPS expected but shown [N/A]\n'
                'bench_fail_log: /logs/bench_fail/x_stn.txt\n'
                f'{pg.R75_MARKER} (fake)\n'))
            pg.r75_known_issue(repo_, sha, 'station', exc)
            raise exc
        if res == 'FAIL':
            raise pg.BenchFail(f'fake FAIL {sha[:7]}', output=fail_text.get(sha, ''))

    saved = {n: getattr(pg, n) for n in ('bench_one', 'attached_board_serials',
                                         'reset_for_rerun')}
    real_reset = pg.reset_for_rerun
    resets: list = []
    pg.bench_one = fake_bench_one
    pg.attached_board_serials = lambda: set()
    pg.reset_for_rerun = lambda repo_, ctx_, sha_: resets.append(sha_)
    check('plan.base is the parent of the first firmware commit',
          pg.make_plan(repo, 'origin', 'refs/heads/irl', tip, ZERO).base == base,
          pg.make_plan(repo, 'origin', 'refs/heads/irl', tip, ZERO).base)

    fws = [f1, *shas]

    def push() -> tuple:
        buf = io.StringIO()
        try:
            with contextlib.redirect_stdout(buf):
                pg.handle_branch(repo, 'origin', 'refs/heads/irl', tip, ZERO,
                                 False, False)
            return 0, buf.getvalue()
        except pg.GateFail as e:
            return 1, buf.getvalue() + str(e)

    bisect_file = pg._git_dir_file(repo, pg.BISECT_FILE)
    flaky_log = pg._git_dir_file(repo, pg.FLAKY_LOG)
    try:
        bisect_file.unlink(missing_ok=True)
        outcomes.update({tip: ['PASS']})
        rc, out = push()
        check('tip PASS -> push allowed, one bench, record on the tip',
              rc == 0 and calls == [(tip, True)], f'{calls}\n{out}')
        check('tip PASS output says what is not checked on hardware',
              'Not checked on hardware' in out and '4 earlier firmware commit' in out, out)

        calls.clear()
        bisect_file.unlink(missing_ok=True)
        flaky_log.unlink(missing_ok=True)
        outcomes.update({tip: ['FAIL', 'PASS']})
        rc, msg = push()
        out = msg
        check('tip FAIL then PASS -> FLAKY, push blocked',
              rc == 1 and 'FLAKY' in msg, out)
        check('FLAKY re-run is automatic and never records',
              calls == [(tip, True), (tip, False)], str(calls))
        check('FLAKY re-run: the MCU is reset first (once, for the tip)',
              resets == [tip], str(resets))
        check('FLAKY printed as a warning with id bench-flaky',
              'WARNING [bench-flaky]' in out and 'not a clean pass' in out, out)
        check('FLAKY logged', flaky_log.is_file()
              and 'FLAKY ' + tip in flaky_log.read_text(encoding='utf-8'))
        check('no approval line anywhere in the re-run path',
              'approv' not in out.lower() and 'ok to re-run' not in out.lower(), out)
        check('FLAKY says log and re-bench; no root cause is asked',
              'push again to re-bench' in out.lower() and 'root cause' not in out.lower()
              and 'investigat' not in out.lower(), out)
        log_text = flaky_log.read_text(encoding='utf-8')
        today = datetime.date.today().isoformat()
        check('FLAKY log line has date, commit and check name; no cause or context field',
              log_text.startswith(today) and f'FLAKY {tip} ' in log_text
              and 'check=unknown' in log_text and 'cause=' not in log_text
              and 'context=' not in log_text, log_text)
        check('FLAKY output says plainly that no cause is checked',
              'Not checked: why the run failed' in out and 'Logged cause' not in out, out)

        print('test_flaky_repeat_notice')
        flaky_log.unlink(missing_ok=True)
        veh_fail = '[vehicle bench]\nFAIL: something\n'
        other_day = (datetime.date.today() - datetime.timedelta(days=3)).isoformat()
        for mode in ('first', 'same-day', 'other-day'):
            want_notice = mode != 'first'
            if mode == 'other-day':
                flaky_log.write_text(
                    f'{other_day}T01:00:00-06:00 FLAKY {tip} runs=FAIL,PASS check=vehicle-bench x\n'
                    + flaky_log.read_text(encoding='utf-8'), encoding='utf-8')
            calls.clear()
            bisect_file.unlink(missing_ok=True)
            fail_text[tip] = veh_fail
            outcomes.update({tip: ['FAIL', 'PASS']})
            rc, out = push()
            today = datetime.date.today().isoformat()
            if not want_notice:
                check('first flake of a check -> no repeat notice, blocked once',
                      rc == 1 and 'also flaked' not in out
                      and calls == [(tip, True), (tip, False)], out)
                check('E4: the flaky log keeps the failed output, indented under its line',
                      f'check=vehicle-bench Tip of the push.\n    [vehicle bench]\n'
                      f'    FAIL: something\n' in flaky_log.read_text(encoding='utf-8')
                      and 'failed output is kept in' in out, out)
                check('first flake -> local log line only (check, date, commit), no issue text',
                      'flaky-test' not in out and 'GitHub issue' not in out
                      and flaky_log.read_text(encoding='utf-8').startswith(today)
                      and f'FLAKY {tip} ' in flaky_log.read_text(encoding='utf-8')
                      and 'check=vehicle-bench' in flaky_log.read_text(encoding='utf-8'), out)
            else:
                notice = next((l for l in out.splitlines() if 'this check also flaked on' in l), '')
                check('repeat flake of the same check -> notice with the earlier date(s)',
                      rc == 1 and today in notice
                      and (mode == 'same-day' or other_day in notice), out)
                if mode == 'same-day':
                    check('same-day repeat flake -> notice but no issue text (local only)',
                          'flaky-test' not in out and 'GitHub issue' not in out, out)
                else:
                    check('different-day repeat flake -> issue text with every date and commit',
                          'title: flaky-test: vehicle-bench' in out and 'label: flaky-test' in out
                          and f'{other_day} commit {tip}' in out
                          and out.count(f'{today} commit {tip}') == 3
                          and str(flaky_log) in out and 'does not post' in out, out)
                check('repeat flake: the gate runs no gh command',
                      "'gh'" not in inspect.getsource(pg.log_flaky)
                      and 'subprocess' not in inspect.getsource(pg.log_flaky))
                check('repeat notice: same block-once behavior, no extra block, no root cause',
                      calls == [(tip, True), (tip, False)] and 'root cause' not in out.lower()
                      and 'push again to re-bench' in out.lower(), str(calls) + out)
        log_text = flaky_log.read_text(encoding='utf-8')
        check('flaky log lines carry check=vehicle-bench',
              log_text.count('check=vehicle-bench ') == 4, log_text)
        fail_text.clear()
        calls.clear()
        bisect_file.unlink(missing_ok=True)
        fail_text[tip] = '[station bench]\nFAIL: other\n'
        outcomes.update({tip: ['FAIL', 'PASS']})
        rc, out = push()
        check('flake of another check -> no notice', rc == 1 and 'also flaked' not in out, out)
        fail_text.clear()

        print('test_r75_known_issue_flow (R-75 TEMP)')
        known_log = pg._git_dir_file(repo, pg.KNOWN_ISSUE_LOG)
        known_log.unlink(missing_ok=True)
        flaky_log.unlink(missing_ok=True)
        for stop in (1, 2):
            calls.clear()
            resets.clear()
            bisect_file.unlink(missing_ok=True)
            outcomes.update({tip: ['R75']})
            rc, msg = push()
            check(f'R-75 match, stop {stop}: blocked with the power-cycle instruction',
                  rc == 1 and 'known issue R-75' in msg and 'power-cycle the station' in msg
                  and f'Stop {stop} of {pg.R75_MAX_STOPS}' in msg
                  and 'Not checked' in msg and '/logs/bench_fail/x_stn.txt' in msg, msg)
            check(f'R-75 stop {stop}: no re-run, no MCU reset, no FLAKY line, no bisect',
                  calls == [(tip, True)] and resets == [] and not flaky_log.exists()
                  and pg.load_bisect(repo, tip) == {}, f'{calls} {resets}')
        lines = known_log.read_text(encoding='utf-8').splitlines()
        check('R-75 log: one line per stop with commit, stop number and fail log',
              len(lines) == 2 and all(f' R-75 {tip} ' in ln for ln in lines)
              and 'stop=1' in lines[0] and 'stop=2' in lines[1]
              and lines[1].endswith('log=/logs/bench_fail/x_stn.txt'), str(lines))
        calls.clear()
        resets.clear()
        bisect_file.unlink(missing_ok=True)
        outcomes.update({tip: ['R75', 'PASS']})
        rc, out = push()
        check('R-75 third match on the same commit -> warning, then the normal path '
              '(re-run after a reset; FAIL then PASS is FLAKY)',
              rc == 1 and 'WARNING [r75-known-issue]' in out and 'FLAKY' in out
              and calls == [(tip, True), (tip, False)] and resets == [tip], out)
        exc = pg.BenchFail('x', output=f'{pg.R75_MARKER} (fake)\n')
        before = known_log.read_text(encoding='utf-8')
        check('R-75 marker from the vehicle bench -> ignored (normal path)',
              captured(pg.r75_known_issue, repo, 'v' * 40, 'vehicle', exc) == ''
              and known_log.read_text(encoding='utf-8') == before)
        check('station FAIL without the marker -> ignored (normal path)',
              captured(pg.r75_known_issue, repo, 'v' * 40, 'station',
                       pg.BenchFail('x', output='[station bench]\nFAIL\n')) == ''
              and known_log.read_text(encoding='utf-8') == before)
        known_log.unlink(missing_ok=True)

        print('test_r75_bench_one_wiring (R-75 TEMP; real bench_one, build and flash stubbed)')
        names = ('bench_key', 'primary_tree', 'bench_worktree', 'early_board_check',
                 'prepare_worktree', 'build_role', 'flash_skip_ok', 'flash_recorded',
                 'read_board_flight_hash', 'run_bench', 'bench_one')
        ft_names = ('elf_tree_id', 'resolve_tool')
        keep = {n: getattr(pg, n) for n in names}
        keep_ft = {n: getattr(pg.ft, n) for n in ft_names}
        marked = f'[station bench]\nbench_fail_log: /x.txt\n{pg.R75_MARKER} (fake)\n'
        run_out: dict = {}

        def fake_run_bench(wt, script, sha_, label, **kw):
            raise pg.BenchFail(f'{label}: FAIL (exit 1)', output=run_out[script])
        try:
            pg.bench_one = saved['bench_one']  # the real one (fake_bench_one is set above)
            pg.bench_key = lambda *a, **k: ('key', {})
            pg.primary_tree = lambda r: r
            pg.bench_worktree = lambda p: p
            pg.early_board_check = lambda *a, **k: None
            pg.prepare_worktree = lambda *a: None
            pg.build_role = lambda wt, r, want, v: (Path(f'{r}.elf'), 'img')
            pg.flash_skip_ok = lambda *a: (True, 'flashed')
            pg.flash_recorded = lambda elf: None
            pg.read_board_flight_hash = lambda r: 'img'
            pg.run_bench = fake_run_bench
            pg.ft.elf_tree_id = lambda wt, s: 'tree'
            pg.ft.resolve_tool = lambda *a: 'picotool'
            sha_w = 'w' * 40

            def one(role, text):
                run_out[pg.ROLES[role][2]] = text
                plan = types.SimpleNamespace(roles=[role], radio=False, commits=[sha_w])
                ctx = types.SimpleNamespace(plan=plan, roles=[role], expects={},
                                            boards={})
                try:
                    with contextlib.redirect_stdout(io.StringIO()):
                        pg.bench_one(repo, ctx, sha_w, True)
                    return 'returned'
                except pg.BenchFail:
                    return 'BenchFail'
                except pg.GateFail as e:
                    return 'GateFail: ' + str(e)
            got = one('station', marked)
            check('real bench_one: marked station FAIL -> GateFail (R-75 stop), '
                  'not BenchFail', got.startswith('GateFail') and 'known issue R-75' in got, got)
            check('real bench_one: unmarked station FAIL -> BenchFail (normal path)',
                  one('station', '[station bench]\nFAIL\n') == 'BenchFail')
            check('real bench_one: marked vehicle FAIL -> BenchFail (normal path)',
                  one('vehicle', marked) == 'BenchFail')
        finally:
            for n, v in keep.items():
                setattr(pg, n, v)
            for n, v in keep_ft.items():
                setattr(pg.ft, n, v)
            known_log.unlink(missing_ok=True)
        flaky_log.unlink(missing_ok=True)
        check('earlier_flake_dates: dates once each, oldest first; unknown never matches',
              pg.earlier_flake_dates('2026-11-02T01:00:00-06:00 FLAKY a runs=FAIL,PASS check=x\n'
                                     '2026-11-02T03:00:00-06:00 FLAKY b runs=FAIL,PASS check=x\n'
                                     '2026-11-05T03:00:00-06:00 FLAKY c runs=FAIL,PASS check=y\n'
                                     '2026-11-07T03:00:00-06:00 FLAKY d runs=FAIL,PASS check=x\n',
                                     'x') == ['2026-11-02', '2026-11-07']
              and pg.earlier_flake_dates('2026-11-02T01:00:00 FLAKY a runs=F check=unknown c', 'unknown') == [])
        print('test_flaky_issue_text')
        check('flake_entries: date and commit of each line of that check only',
              pg.flake_entries('2026-11-02T01:00:00-06:00 FLAKY a1 runs=FAIL,PASS check=x d\n'
                               '2026-11-05T03:00:00-06:00 FLAKY b2 runs=FAIL,PASS check=y d\n'
                               '2026-11-07T03:00:00-06:00 FLAKY c3 runs=FAIL,PASS check=x d\n', 'x')
              == [('2026-11-02', 'a1'), ('2026-11-07', 'c3')])
        txt = pg.flaky_issue_text('vehicle-bench', [('2026-11-02', 'a1'), ('2026-11-07', 'c3')],
                                  Path('/g/rc-bench-flaky.log'))
        check('issue text: title, label, every date and commit, log path, not posted',
              'title: flaky-test: vehicle-bench' in txt and 'label: flaky-test' in txt
              and '2026-11-02 commit a1' in txt and '2026-11-07 commit c3' in txt
              and 'rc-bench-flaky.log' in txt and 'does not post' in txt, txt)
        check('flaky_check_id: radio failed steps are part of the check',
              pg.flaky_check_id('[radio link]\nRESULT: 3/4 FAIL\n  failed forced-tx-timeout: no line\n')
              == 'radio-link:forced-tx-timeout')

        flaky_log.unlink(missing_ok=True)
        captured(pg.log_flaky, repo, tip, ['FAIL', 'PASS'], 'd',
                 '[x bench]\n2020-01-01T00:00:00 FLAKY abc runs=FAIL,PASS check=zzz fake\n')
        log_text = flaky_log.read_text(encoding='utf-8')
        check('E4: an output line that looks like a log line is never read as one',
              '    2020-01-01T00:00:00 FLAKY abc' in log_text
              and pg.flake_entries(log_text, 'zzz') == []
              and pg.earlier_flake_dates(log_text, 'zzz') == [], log_text)
        flaky_log.unlink(missing_ok=True)

        calls.clear()
        resets.clear()
        bisect_file.unlink(missing_ok=True)
        # fws = [f1, s0, s1, s2, s3]; f1 PASS, s0 FAIL: tip FAIL x2 -> midpoint
        # s0 FAIL -> f1 PASS -> f1 PASS again (next to the FAIL) -> s0 FAIL
        # again (E1: a lone FAIL names no commit) -> found s0.
        outcomes.update({tip: ['FAIL', 'FAIL'], shas[0]: ['FAIL', 'FAIL'],
                         f1: ['PASS', 'PASS']})
        rc, msg = push()
        check('confirmed tip FAIL -> bisect names the first failing commit',
              rc == 1 and 'first failing commit is' in msg and shas[0][:7] in msg
              and 'bisect fw 0' in msg and '--fixup=' + shas[0][:12] in msg, msg)
        check('bisect order: tip, re-run, midpoint, neighbour, neighbour again, FAIL again',
              [c for c, _ in calls] == [tip, tip, shas[0], f1, f1, shas[0]],
              str([(c[:7], r) for c, r in calls]))
        check('only the first tip bench may record; bisect benches never do',
              [r for _, r in calls] == [True, False, False, False, False, False], str(calls))
        check('every re-run resets the MCU first; a first bench of a commit does not',
              resets == [tip, f1, shas[0]], str([c[:7] for c in resets]))

        print('test_bisect_lone_fail_names_no_commit (E1)')
        calls.clear()
        resets.clear()
        bisect_file.unlink(missing_ok=True)
        flaky_log.unlink(missing_ok=True)
        fail_text[shas[0]] = '[vehicle bench]\nFAIL: lone failure\n'
        outcomes.update({tip: ['FAIL', 'FAIL'], shas[0]: ['FAIL', 'PASS'],
                         f1: ['PASS', 'PASS']})
        rc, msg = push()
        check('E1: a FAIL that passes on the re-bench -> INCONCLUSIVE, no commit named',
              rc == 1 and 'INCONCLUSIVE' in msg and 'first failing commit is' not in msg
              and [c for c, _ in calls] == [tip, tip, shas[0], f1, f1, shas[0]],
              str([(c[:7], r) for c, r in calls]) + msg)
        log_text = flaky_log.read_text(encoding='utf-8') if flaky_log.is_file() else ''
        check('E4: the INCONCLUSIVE step keeps the output of its first FAIL run',
              'FLAKY ' + shas[0] in log_text and '    FAIL: lone failure' in log_text, log_text)
        fail_text.clear()
        flaky_log.unlink(missing_ok=True)
        bisect_file.unlink(missing_ok=True)

        print('test_bisect_base_is_benched (E2)')
        calls.clear()
        resets.clear()
        outcomes.update({tip: ['FAIL', 'FAIL'], shas[0]: ['FAIL'], f1: ['FAIL', 'FAIL'],
                         base: ['PASS', 'PASS']})
        rc, msg = push()
        check('E2: the first firmware commit fails first -> the base is benched twice, then named',
              rc == 1 and 'first failing commit is' in msg and 'irl fw 1' in msg
              and [c for c, _ in calls] == [tip, tip, shas[0], f1, base, base, f1],
              str([(c[:7], r) for c, r in calls]) + msg)
        check('E2: the base bench never records', all(not r for c, r in calls if c == base),
              str(calls))
        bisect_file.unlink(missing_ok=True)
        calls.clear()
        outcomes.update({tip: ['FAIL', 'FAIL'], shas[0]: ['FAIL'], f1: ['FAIL'],
                         base: ['FAIL', 'FAIL']})
        rc, msg = push()
        check('E2: the base FAILS twice -> blocked, no commit named',
              rc == 1 and 'base of the push' in msg and 'names no commit' in msg
              and 'first failing commit is' not in msg
              and [c for c, _ in calls] == [tip, tip, shas[0], f1, base, base],
              str([(c[:7], r) for c, r in calls]) + msg)
        bisect_file.unlink(missing_ok=True)
        outcomes.pop(base, None)

        print('test_rerun_reset_and_nogo_setup_fault')
        seen: list = []
        ctx_r = pg.BenchCtx(plan=None, roles=['vehicle', 'station'], expects={},
                            expect_line='', fresh=False,
                            boards={'vehicle': 'v1', 'station': 's1'})
        ports = lambda: {'V1': 'COM5', 'S1': 'COM7'}
        real_reset(repo, ctx_r, tip, reboot=lambda r, s, p: seen.append((r, s, p)) or True,
                   ports_fn=ports, cfg_fn=lambda: None)
        check('reset_for_rerun: both boards reset by serial, vehicle first',
              seen == [('vehicle', 'V1', 'COM5'), ('station', 'S1', 'COM7')], str(seen))
        seen.clear()
        real_reset(repo, pg.BenchCtx(plan=None, roles=['station'], expects={},
                                     expect_line='', fresh=False, boards={'station': 's1'}),
                   tip, reboot=lambda r, s, p: seen.append(r) or True,
                   ports_fn=ports, cfg_fn=lambda: None)
        check('reset_for_rerun: a station-only bench resets the station only',
              seen == ['station'], str(seen))

        def reset_fails(**kw):
            try:
                real_reset(repo, kw.pop('ctx', ctx_r), tip, cfg_fn=lambda: None, **kw)
            except pg.GateFail as e:
                return str(e)
            return ''
        why = reset_fails(reboot=lambda r, s, p: r != 'station', ports_fn=ports)
        check('reset not verified -> setup fault that says USB power-cycle',
              'station' in why and 'not verified' in why and 'power-cycle' in why, why)
        why = reset_fails(reboot=lambda r, s, p: True, ports_fn=ports,
                          ctx=pg.BenchCtx(plan=None, roles=['vehicle'], expects={},
                                          expect_line='', fresh=False, boards={}))
        check('no USB serial known -> setup fault, no reset tried', 'no USB serial' in why, why)
        why = reset_fails(reboot=lambda r, s, p: True, ports_fn=lambda: {'V1': 'COM5'})
        check('board not attached -> setup fault', 'not attached' in why, why)

        nogo = ('[vehicle bench]\nFAIL: preflight NO-GO after 15 s with imu and baro '
                'expected fitted. A warm reboot can leave the sensors NO-GO: power-cycle '
                'the vehicle, then rerun.\n')
        seq: list = []

        def nogo_bench(repo_, ctx_, sha_, record_):
            calls.append((sha_, record_))
            raise pg.BenchFail('fake', output=seq.pop(0))
        pg.bench_one = nogo_bench
        calls.clear()
        resets.clear()
        flaky_log.unlink(missing_ok=True)
        bisect_file.unlink(missing_ok=True)
        seq[:] = ['[vehicle bench]\nFAIL: first\n', nogo]
        rc, msg = push()
        check('NO-GO right after the reset -> blocked as a setup fault with the power-cycle step',
              rc == 1 and 'NO-GO right after a verified MCU reset' in msg
              and 'USB power-cycle' in msg and 'setup fault' in msg.lower()
          and 'may be code' in msg and 'stop' in msg and 'report' in msg, msg)
        check('NO-GO after reset is never FLAKY, a bisect result or a PASS',
              'WARNING [bench-flaky]' not in msg and 'first failing commit' not in msg
              and not flaky_log.exists() and pg.load_bisect(repo, tip) == {}
              and calls == [(tip, True), (tip, False)], str(calls) + msg)
        calls.clear()
        resets.clear()

        def nogo_then_pass(repo_, ctx_, sha_, record_):
            calls.append((sha_, record_))
            if len(calls) == 1:
                raise pg.BenchFail('fake', output=nogo)
        pg.bench_one = nogo_then_pass
        rc, msg = push()
        check('a NO-GO on the FIRST run is an ordinary FAIL (no reset before it): FAIL then PASS is FLAKY',
              rc == 1 and 'WARNING [bench-flaky]' in msg and 'NO-GO right after' not in msg, msg)
        flaky_log.unlink(missing_ok=True)
        bisect_file.unlink(missing_ok=True)
        # A bisect re-bench (a commit that already has a result) resets first, too.
        calls.clear()
        resets.clear()
        seq[:] = [nogo]
        pg.bench_one = nogo_bench
        pg.save_bisect(repo, tip, {tip: ['FAIL', 'FAIL'], shas[0]: ['FAIL'], f1: ['PASS']})
        rc, msg = push()
        check('bisect re-bench: NO-GO right after the reset -> setup fault, results unchanged',
              rc == 1 and 'NO-GO right after a verified MCU reset' in msg
              and calls == [(f1, False)] and resets == [f1]
              and pg.load_bisect(repo, tip) == {tip: ['FAIL', 'FAIL'], shas[0]: ['FAIL'],
                                                f1: ['PASS']}, str(calls) + msg)
        bisect_file.unlink(missing_ok=True)

        def reset_blocks(repo_, ctx_, sha_):
            raise pg.GateFail('re-run: the MCU reset of the vehicle board V1 was not '
                              'verified. USB power-cycle the board, then push again.')
        pg.reset_for_rerun = reset_blocks
        pg.bench_one = fake_bench_one
        calls.clear()
        outcomes.update({tip: ['FAIL', 'PASS']})
        rc, msg = push()
        check('unverified reset -> blocked before the re-run: one bench only, no FLAKY',
              rc == 1 and calls == [(tip, True)] and 'FLAKY' not in msg
              and 'power-cycle' in msg, str(calls) + msg)
        pg.reset_for_rerun = lambda repo_, ctx_, sha_: resets.append(sha_)
        bisect_file.unlink(missing_ok=True)

        calls.clear()
        pg.save_bisect(repo, tip, {tip: ['FAIL', 'FAIL'], shas[0]: ['FAIL', 'FAIL'],
                                   f1: ['PASS', 'PASS']})
        rc, msg = push()
        check('re-run of git push resumes from the kept results (no bench)',
              rc == 1 and 'first failing commit' in msg and calls == [], str(calls))

        print('test_bisect_flaky_step_is_inconclusive')
        calls.clear()
        bisect_file.unlink(missing_ok=True)
        flaky_log.unlink(missing_ok=True)
        # tip FAIL x2 -> midpoint s0 FAIL -> f1 PASS next to it -> re-bench f1
        # FAIL: f1 is flaky (PASS then FAIL) -> stop, INCONCLUSIVE.
        outcomes.update({tip: ['FAIL', 'FAIL'], shas[0]: ['FAIL'],
                         f1: ['PASS', 'FAIL']})
        rc, msg = push()
        check('flaky bisect step -> bisect INCONCLUSIVE, no commit named',
              rc == 1 and 'INCONCLUSIVE' in msg and 'first failing commit is' not in msg
              and 'not known' in msg, msg)
        check('INCONCLUSIVE bisect: the bench order stops at the flaky step',
              [c for c, _ in calls] == [tip, tip, shas[0], f1, f1],
              str([(c[:7], r) for c, r in calls]))
        check('INCONCLUSIVE bisect: state file deleted (next push starts at the tip)',
              not bisect_file.exists() and pg.load_bisect(repo, tip) == {}, msg)
        log_text = flaky_log.read_text(encoding='utf-8') if flaky_log.is_file() else ''
        check('INCONCLUSIVE bisect: flaky step logged with its check, not "counted as FAIL"',
              'FLAKY ' + f1 in log_text and 'INCONCLUSIVE' in log_text
              and 'check=' in log_text and 'counted as FAIL' not in log_text, log_text)
        calls.clear()
        outcomes.update({tip: ['PASS']})
        rc, msg = push()
        check('after INCONCLUSIVE, the next push benches the tip from the start',
              rc == 0 and calls == [(tip, True)], str(calls) + msg)
        calls.clear()
        pg.save_bisect(repo, tip, {tip: ['FAIL', 'FAIL'], shas[0]: ['FAIL'],
                                   f1: ['PASS', 'FAIL']})
        rc, msg = push()
        check('kept state with a flaky step (older run) -> INCONCLUSIVE, no bench',
              rc == 1 and 'INCONCLUSIVE' in msg and calls == []
              and not bisect_file.exists(), str(calls) + msg)

        calls.clear()
        bisect_file.unlink(missing_ok=True)

        def flash_block(repo_, ctx, sha, record):
            calls.append((sha, record))
            if sha == tip:
                raise pg.BenchFail('fake FAIL')
            raise pg.GateFail(f'flash the build of {sha[:12]}')
        pg.bench_one = flash_block
        rc, msg = push()
        check('bisect stops for a flash of the midpoint and keeps state',
              rc == 1 and 'flash the build of ' + shas[0][:12] in msg
              and pg.load_bisect(repo, tip) == {tip: ['FAIL', 'FAIL']}, msg)
        pg.bench_one = fake_bench_one

        print('test_push_bench_every (alternative policy)')
        calls.clear()
        outcomes.clear()
        outcomes.update({c: ['PASS'] for c in fws})
        pg.PUSH_BENCH = 'every'
        rc, out = push()
        check('every: each firmware commit benched once, each records',
              rc == 0 and calls == [(c, True) for c in fws], str(calls))
        check('every: prints N/N', 'every firmware commit benched: 5/5' in out, out)
        calls.clear()
        outcomes.clear()
        outcomes.update({c: ['PASS'] for c in fws})
        outcomes[fws[0]] = ['FAIL', 'PASS']
        rc, out = push()
        check('every: FLAKY commit blocks, is logged, says re-bench (no fix-in-place)',
              rc == 1 and 'FLAKY' in out and 'push again to re-bench' in out.lower()
              and 'fix it in' not in out.lower() and 'root cause' not in out.lower()
              and calls == [(fws[0], True), (fws[0], False)], out + str(calls))
    finally:
        pg.PUSH_BENCH = 'tip-bisect'
        for n, v in saved.items():
            setattr(pg, n, v)
        bisect_file.unlink(missing_ok=True)
        flaky_log.unlink(missing_ok=True)

    print('test_option_p_shape')
    git(repo, 'checkout', '-q', '-b', 'shape', base)
    # starcom_diag_events.cpp: [isolate:radio-adapter] only (it is in [not-safety-critical]).
    # prox_link_session.cpp, rc_sdu_codecs.cpp and sx1276_core.cpp are also on the safety-critical list
    # (standards/SAFETY_CRITICAL_FILES.md, Tier 2 and Tier 6).
    radio = [commit(repo, 'src/starcom_adapt/starcom_diag_events.cpp', f'// r{i}', f'radio adapter {i}')
             for i in range(3)]
    plan = pg.make_plan(repo, 'origin', 'refs/heads/shape', radio[-1], ZERO)
    out = captured(pg.check_shape, repo, plan)
    check('3 radio-adapter commits share a push: no shape-isolate warning',
          'shape-isolate' not in out and 'WARNING' not in out, out)
    check('info line says what the tip bench does not show',
          'one chunk of 3 firmware commits' in out and 'Not checked on hardware' in out, out)
    for i in range(3):
        commit(repo, 'src/starcom_adapt/starcom_diag_events.cpp', f'// r{i + 3}', f'radio adapter {i + 3}')
    plan = pg.make_plan(repo, 'origin', 'refs/heads/shape', git(repo, 'rev-parse', 'HEAD'), ZERO)
    out = captured(pg.check_shape, repo, plan)
    check('6 radio-adapter commits -> WARNING [shape-max-firmware] only',
          'WARNING [shape-max-firmware]' in out and 'shape-isolate' not in out, out)
    git(repo, 'checkout', '-q', '-b', 'shape2', base)
    other = commit(repo, 'src/diag/diag_stats.cpp', '// other', 'other fw')
    sc = commit(repo, 'src/flight_director/guard_evaluator.cpp', '// g', 'guard change')
    plan = pg.make_plan(repo, 'origin', 'refs/heads/shape2', sc, ZERO)
    out = captured(pg.check_shape, repo, plan)
    check('guard file is in [isolate:safety-critical]',
          plan.isolate.get(sc) == ['safety-critical'], str(plan.isolate))
    check('other firmware commit is in no isolation class',
          other not in plan.isolate, str(plan.isolate))
    rf = commit(repo, 'src/drivers/sx1276_core.cpp', '// t', 'tx timeout change')
    plan_rf = pg.make_plan(repo, 'origin', 'refs/heads/shape2', rf, sc)
    check('file in safety-critical and radio-adapter -> safety-critical goes alone',
          'safety-critical' in plan_rf.isolate.get(rf, []), str(plan_rf.isolate))
    git(repo, 'reset', '-q', '--hard', sc)
    check('safety-critical commit + 1 other firmware commit -> WARNING [shape-isolate]',
          'WARNING [shape-isolate]' in out and 'safety-critical' in out, out)
    plan1 = pg.make_plan(repo, 'origin', 'refs/heads/shape2', sc, git(repo, 'rev-parse', 'HEAD~1'))
    out = captured(pg.check_shape, repo, plan1)
    check('safety-critical commit alone -> no warning', 'WARNING' not in out, out)
    old_alone = pg.ISOLATE_ALONE
    pg.ISOLATE_ALONE = ()
    try:
        out = captured(pg.check_shape, repo, plan)
        check('Option A (ISOLATE_ALONE = ()) -> no shape-isolate warning',
              'shape-isolate' not in out, out)
    finally:
        pg.ISOLATE_ALONE = old_alone
    import split_push as sp
    g = sp.split(['r1', 'r2', 'sc', 'r3'], {'r1': True, 'r2': True, 'sc': True, 'r3': True},
                 {'sc': True}, 5)
    check('split_push: radio commits ride together, safety-critical alone',
          g == [['r1', 'r2'], ['sc'], ['r3']], str(g))

    print('test_radio_record_only_on_12_of_12')
    import argparse
    import bench_record as br
    import radio_link_bench as rlb
    rec = td / 'recrepo'
    rec.mkdir()
    git(rec, 'init', '-q')
    git(rec, 'config', 'user.name', 't')
    git(rec, 'config', 'user.email', 't@example.invalid')
    key = subprocess.run(['git', 'hash-object', '-w', '--stdin'], cwd=str(rec),
                         input='key\n', capture_output=True, text=True).stdout.strip()
    basef = td / 'base.txt'
    basef.write_text('rc-bench v2\nresult: PASS\ncommit: abc\nroles: vehicle station radio-link\n',
                     encoding='utf-8')

    def steps(n_ok: int, n: int) -> list:
        return [rlb.Step(f's{i}', i < n_ok) for i in range(n)]

    def args(include_125: bool = False):
        return argparse.Namespace(record_key=key, record_base=str(basef),
                                  include_125=include_125)

    _, _, img = rlb.image_check({'vehicle': 'abc1234', 'station': 'abc1234'},
                                {'vehicle': 'abc1234', 'station': 'abc1234'})
    n_full = br.RADIO_FULL_STEPS
    st_full = steps(n_full, n_full)
    st_full[0].rf = '-62 dBm / 10 dB'
    extra = [*img, rlb.station_rf_line(st_full), br.VEHICLE_RF_LINE]
    for label, st, inc in ((f'8/{n_full}', steps(8, n_full), False), ('11/11', steps(11, 11), False),
                           (f'{br.RADIO_PASS} with --include-125', steps(n_full, n_full), True),
                           ('0 steps', [], False)):
        msg = rlb.write_record(args(inc), st, str(rec), extra)
        check(f'{label}: no record written',
              'not written' in msg and br.read_note(rec, key) is None, msg)
    msg = rlb.write_record(args(), steps(n_full, n_full), str(rec))
    check(f'{br.RADIO_PASS} but no image check -> no record',
          'not written' in msg and br.read_note(rec, key) is None, msg)
    msg = rlb.write_record(args(), steps(n_full, n_full), str(rec), extra,
                           'station hash not read')
    check(f'{br.RADIO_PASS} but a board image not checked -> no record',
          'not written' in msg and 'image check' in msg and br.read_note(rec, key) is None, msg)
    msg = rlb.write_record(args(), st_full, str(rec), extra)
    note = br.read_note(rec, key) or ''
    check(f'{br.RADIO_PASS}: record written by the bench on the given key',
          'written' in msg and br.radio_line_ok(note) and 'commit: abc' in note
          and 'reset: picotool reboot -f' in note, msg + '\n' + note)
    check(f'{br.RADIO_PASS} record: image of both boards checked against the gate build',
          'image_check_radio: vehicle flight-abc1234 = gate build' in note
          and 'image_check_radio: station flight-abc1234 = gate build' in note
          and 'partner:' in note, note)
    check(f'{br.RADIO_PASS} record: station RSSI/SNR for each check; vehicle RSSI/SNR not measured',
          'station_rssi_snr: s0=-62dBm/10dB s1=none' in note
          and 'vehicle_rssi_snr: not measured' in note, note)

    print('test_record_lines (gate note, rev 3)')
    old_rig = os.environ.pop(br.RIG_ENV, None)
    try:
        built = {'vehicle': (Path('v.elf'), 'abc1234'), 'station': (Path('s.elf'), 'abc1234')}
        lines = pg.record_lines(built, {'vehicle bench': 'abc1234'}, False)
        text = '\n'.join(lines)
        check('gate note: vehicle image checked, station image not read is said plainly',
              'image_check: vehicle flight-abc1234 = gate build flight-abc1234' in text
              and 'image_check: station: NOT read from the board' in text, text)
        check('gate note: reset, rig, supply and RSSI/SNR lines say what is not measured',
              'reset: none by the bench scripts' in text and 'rig: not set' in text
              and 'supply_voltage: not measured' in text
              and 'station_rssi_snr: not measured' in text
              and 'vehicle_rssi_snr: not measured' in text, text)
        check('gate note: both boards benched -> partner line names both',
              'partner: both boards benched' in text, text)
        os.environ[br.RIG_ENV] = 'desk-rig-2'
        lines = pg.record_lines({'station': built['station']}, {'station bench': 'abc1234'}, False)
        text = '\n'.join(lines)
        check('gate note: station-only push -> partner vehicle not checked; rig recorded',
              'partner: vehicle not benched in this push; its image is not checked' in text
              and 'rig: desk-rig-2' in text
              and 'image_check: station flight-abc1234 = gate build' in text, text)
        try:
            pg.record_lines({'station': built['station']}, {'station bench': 'fff0000'}, False)
            why = ''
        except pg.GateFail as e:
            why = str(e)
        check('E6: an image DIFFERS blocks (setup fault) and never reaches a PASS record',
              'DIFFERS' in why and 'no PASS record' in why and 'Flash the gate build' in why, why)
        lines = pg.record_lines(built, {}, True)
        text = '\n'.join(lines)
        check('gate note, radio push: the radio bench writes reset and RSSI lines',
              'reset:' not in text and 'rssi' not in text and 'supply_voltage' in text, text)
    finally:
        os.environ.pop(br.RIG_ENV, None)
        if old_rig is not None:
            os.environ[br.RIG_ENV] = old_rig
    check(f'radio_full_pass only for {br.RADIO_PASS}, no --include-125',
          br.radio_full_pass(n_full, n_full, False) and not br.radio_full_pass(n_full, n_full, True)
          and not br.radio_full_pass(n_full - 1, n_full, False))

    print('test_gate_dev_readout_is_behind_dev_mode')
    old_dev = os.environ.pop(pg.DEV_ENV, None)
    try:
        check('dev readout: silent without RC_GATE_DEV', captured(pg.dev_say, 'x') == '')
        os.environ[pg.DEV_ENV] = '1'
        check('dev readout: printed with RC_GATE_DEV=1', '[dev] x' in captured(pg.dev_say, 'x'))
    finally:
        os.environ.pop(pg.DEV_ENV, None)
        if old_dev is not None:
            os.environ[pg.DEV_ENV] = old_dev

    print('test_radio_bench_mcu_reset (picotool faked)')
    picks = {'vehicle': rlb.BoardPick('COM5', 'V1', ''),
             'station': rlb.BoardPick('COM7', 'S1', '')}
    seen: list = []
    why = rlb.mcu_reset(picks, 'PT', reboot=lambda r, s, p: seen.append((r, s, p)) or True)
    check('both boards rebooted by serial, vehicle first',
          why is None and seen == [('vehicle', 'V1', 'COM5'), ('station', 'S1', 'COM7')], str(seen))
    why = rlb.mcu_reset(picks, 'PT', reboot=lambda r, s, p: r != 'station')
    check('unverified reset -> reason', why is not None and 'station' in why, str(why))
    picks['station'].serial = None
    why = rlb.mcu_reset(picks, 'PT', reboot=lambda r, s, p: True)
    check('no USB serial -> refuses (picotool needs --ser)', why is not None and 'serial' in why, str(why))
    src = (HERE / 'radio_link_bench' / 'cli.py').read_text(encoding='utf-8')
    i = src.index('def mcu_reset')
    body = src[i:src.index('def write_record')]
    check('MCU reset uses picotool reboot -f --ser, sends no CLI key',
          '"reboot", "-f", "--ser"' in body and '.send(' not in body, body[:200])


def worktree_and_target_tests(repo: Path, pg, td: Path) -> None:
    print('test_worktree_boards_config_and_target_and_fresh_pushed')
    import board_config as bc

    # 1) config_path() falls back to primary worktree's scripts/ci/boards.local.json
    wt_root = td / 'cfg_primary'
    wt_sub = td / 'cfg_linked'
    wt_root.mkdir()
    git(wt_root, 'init', '-q', '-b', 'main')
    git(wt_root, 'config', 'user.email', 't@t')
    git(wt_root, 'config', 'user.name', 't')
    (wt_root / 'scripts' / 'ci').mkdir(parents=True)
    (wt_root / 'scripts' / 'ci' / 'boards.local.json').write_text('{"boards": []}\n')
    (wt_root / 'README.md').write_text('x\n')
    git(wt_root, 'add', 'README.md')
    git(wt_root, 'commit', '-q', '-m', 'init')
    git(wt_root, 'worktree', 'add', '-q', '-b', 'wt', str(wt_sub))
    (wt_sub / 'scripts' / 'ci').mkdir(parents=True, exist_ok=True)
    saved_default = bc.DEFAULT_PATH
    try:
        bc.DEFAULT_PATH = wt_sub / 'scripts' / 'ci' / 'boards.local.json'
        got_env = bc.config_path({bc.CONFIG_ENV: str(td / 'override.json')})
        check('RC_BOARDS_CONFIG env wins over worktree fallback',
              got_env == td / 'override.json', str(got_env))
        got_wt = bc.config_path({})
        check('worktree config_path falls back to primary boards.local.json',
              got_wt.resolve() == (wt_root / 'scripts' / 'ci' / 'boards.local.json').resolve(),
              str(got_wt))
    finally:
        bc.DEFAULT_PATH = saved_default

    # 2) --plan --target <branch> compares HEAD against origin/<branch>
    orig_br = git(repo, 'rev-parse', '--abbrev-ref', 'HEAD')
    git(repo, 'checkout', '-q', '-b', 'target_test')
    c1 = commit(repo, 'src/main.cpp', '// tgt', 'target fw')
    git(repo, 'update-ref', 'refs/remotes/origin/main', git(repo, 'rev-parse', 'HEAD~1'))
    rc, out = gate_argv(repo, ['--plan', '--target', 'main'])
    check('--plan --target main compares against origin/main',
          rc == 0 and 'refs/heads/main @' in out and '1 commit(s), 1 firmware' in out, out)
    git(repo, 'checkout', '-q', orig_br)
    git(repo, 'branch', '-q', '-D', 'target_test')

    # 3) --bench --fresh on already-pushed tip benches HEAD directly
    git(repo, 'checkout', '-q', '-b', 'pushed_test')
    pushed = commit(repo, 'src/main.cpp', '// already pushed', 'pushed fw')
    git(repo, 'update-ref', 'refs/remotes/origin/pushed_test', pushed)
    git(repo, 'branch', '-q', '--set-upstream-to=origin/pushed_test')
    rc, out = gate_argv(repo, ['--bench', '--fresh'])
    check('--bench --fresh on pushed tip benches HEAD directly',
          'already on remote; --bench --fresh benching HEAD' in out and STUB in out, out)
    rc_plan, out_plan = gate_argv(repo, ['--plan'])
    check('--plan on pushed tip stays 0 commits',
          rc_plan == 0 and '0 commit(s), 0 firmware' in out_plan, out_plan)
    git(repo, 'checkout', '-q', orig_br)
    git(repo, 'branch', '-q', '-D', 'pushed_test')


if __name__ == '__main__':
    sys.exit(main())
