#!/usr/bin/env python3
"""Host test: scripts/audit/scf_graph.py (include/link graph vs the safety-critical list).

No hardware. Part A uses canned ninja output over a small temporary repo
(always runs). Part B builds a tiny CMake + Ninja fixture with the host C
compiler and runs the real queries (ninja -t deps, compile_commands.json,
ninja -t inputs <elf>, ninja -t query build.ninja) and the CLI. Part B is
SKIPPED when cmake, ninja or a C compiler is missing.
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / 'ci'))
sys.path.insert(0, str(HERE / 'audit'))
sys.path.insert(0, str(HERE))
import scf_graph as sg  # noqa: E402
import firmware_tree as ft  # noqa: E402

FAILS = 0


def check(name: str, ok: bool, detail: str = '') -> None:
    global FAILS
    print(f'  [{"PASS" if ok else "FAIL"}] {name}')
    if not ok:
        FAILS += 1
        if detail:
            print('    ' + str(detail).replace('\n', '\n    '))


def write(p: Path, text: str = '') -> Path:
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(text, encoding='utf-8', newline='\n')
    return p


def part_parsers() -> None:
    print('test_parsers')
    deps = ('CMakeFiles/r.dir/src/main.c.obj: #deps 2, deps mtime 1 (VALID)\n'
            '    ../src/main.c\n    ../include/a.h\n\n'
            'CMakeFiles/r.dir/src/util.c.obj: #deps 1, deps mtime 1 (STALE)\n'
            '    ../src/util.c\n')
    got = sg.parse_deps_by_target(deps)
    check('[R4] deps: one list per object target',
          got == {'CMakeFiles/r.dir/src/main.c.obj': ['../src/main.c', '../include/a.h'],
                  'CMakeFiles/r.dir/src/util.c.obj': ['../src/util.c']}, got)
    cdb = ('[{"directory": "/b", "file": "../src/m.c", "output": "CMakeFiles/m.obj"},'
           ' {"directory": "/b", "file": "/abs/n.c"}]')
    ents = sg.parse_compdb_entries(cdb)
    check('[R3] compdb: file and output with the directory applied',
          ents[0]['file'] == os.path.join('/b', '../src/m.c')
          and ents[0]['output'] == os.path.join('/b', 'CMakeFiles/m.obj')
          and not ents[0]['has_flags']
          and ents[1]['file'] == '/abs/n.c' and ents[1]['output'] == '', ents)
    q, a = sg.parse_include_dirs(['cc', '-Iinc', '-I', '/abs/i2', '-isystem', 'sys',
                                  '-iquote', 'q', '-c', 'x.c'], '/b')
    j = lambda p: os.path.join('/b', p)  # noqa: E731
    check('[R5] include dirs: "x" order is -iquote, -I, -isystem; <x> order is -I, -isystem',
          q == [j('q'), j('inc'), '/abs/i2', j('sys')] and a == [j('inc'), '/abs/i2', j('sys')],
          (q, a))
    check('[R5][R7] include lines keep the delimiter; "#include MACRO" is not parsed',
          sg.parse_include_lines('#include <s.h>\n#include "y.h"\n#define H "z.h"\n#include H\n')
          == [('<', 's.h'), ('"', 'y.h')])
    text = ('#include "a.h"\n  # include <sub/b.h>\n// #include "no.h"\n'
            '/* x */ #include "no2.h"\n#include_next <z.h>\n#include "c.h" // tail\n')
    check('[R6] includes: line-start #include only, quotes and angles',
          sg.parse_includes(text) == ['a.h', 'sub/b.h', 'c.h'], sg.parse_includes(text))


def make_repo(td: Path, name: str) -> Path:
    repo = td / name
    write(repo / 'src/main.c', '#include "a.h"\n#ifdef NEVER_DEFINED\n#include "tools/x.h"\n'
          '#endif\nint main(void){return 0;}\n')
    write(repo / 'src/util.c', '#include "a.h"\n#include "tools/x.h"\n')
    write(repo / 'src/orphan.c', '#include "b.h"\n')
    write(repo / 'include/a.h', '#include "b.h"\n')
    write(repo / 'include/b.h')
    write(repo / 'include/c.h')
    write(repo / 'tools/x.h')
    write(repo / 'build_flight/CMakeCache.txt')
    write(repo / 'build_flight_field/CMakeCache.txt')
    return repo


def raw_for(with_util: bool) -> dict:
    obj = 'CMakeFiles/r.dir/src/%s.obj'
    deps = {obj % 'main.c': ['../src/main.c', '../include/a.h', '../include/b.h'],
            obj % 'orphan.c': ['../src/orphan.c', '../include/b.h']}
    comp = [{'file': '../src/main.c', 'output': obj % 'main.c'},
            {'file': '../src/orphan.c', 'output': obj % 'orphan.c'}]
    linked = [obj % 'main.c']
    if with_util:
        deps[obj % 'util.c'] = ['../src/util.c', '../include/a.h', '../include/b.h',
                                '../tools/x.h']
        comp.append({'file': '../src/util.c', 'output': obj % 'util.c'})
        linked.append(obj % 'util.c')
    return {'deps_by_target': deps, 'compdb': comp,
            'inputs': linked + ['../src/main.c'], 'regen': ['../CMakeLists.txt']}


def fix_compdb(repo: Path, bdir: Path, raw: dict) -> dict:
    """compdb entries carry the build dir, as the real file does."""
    out = dict(raw)
    out['compdb'] = [{'file': os.path.join(str(bdir), e['file']),
                      'output': os.path.join(str(bdir), e['output'])} for e in raw['compdb']]
    return out


def part_canned(td: Path) -> None:
    print('test_graph_and_list_canned')
    repo = make_repo(td, 'repoA')
    write(repo / 'CMakeLists.txt')
    lst = repo / 'scripts/ci/firmware_paths.txt'
    base = '[elf]\nsrc/\ninclude/\ntools/\nCMakeLists.txt\n'
    b1, b2 = repo / 'build_flight', repo / 'build_flight_field'
    raws = {b1.name: fix_compdb(repo, b1, raw_for(True)),
            b2.name: fix_compdb(repo, b2, raw_for(False))}
    tree = ['src/main.c', 'src/util.c', 'src/orphan.c', 'include/a.h', 'include/b.h',
            'include/c.h', 'tools/x.h', 'CMakeLists.txt']

    def go(text: str, strict: bool = False):
        write(lst, base + text)
        return sg.run(repo, [b1, b2], query=lambda b: raws[b.name], strict=strict,
                      tree=tree)

    # Complete list: SC = main.c, b.h; NSC = the rest. c.h exists but nothing uses it.
    full = ('[isolate:safety-critical]\nsrc/main.c\ninclude/b.h\ninclude/c.h\n'
            '[not-safety-critical]\nsrc/util.c\nsrc/orphan.c\ninclude/a.h\ntools/x.h\n'
            'CMakeLists.txt\n')
    graphs, rep, _ = go(full)
    g1, g2 = graphs
    check('[R3] link graph: TUs in the ELF, and a TU compiled but not linked',
          g1.linked_tus == {'src/main.c', 'src/util.c'}
          and g1.unlinked_tus == {'src/orphan.c'}, (g1.linked_tus, g1.unlinked_tus))
    check('[R3][R4] link graph: headers = closure of linked TUs minus the TUs',
          g1.headers == {'include/a.h', 'include/b.h', 'tools/x.h'}, g1.headers)
    check('[R1][R3] second build without util.c links one TU', g2.linked_tus == {'src/main.c'},
          g2.linked_tus)
    check('[R5] include graph: direct edges only',
          g1.edges.get('src/main.c') == {'include/a.h'}
          and g1.edges.get('include/a.h') == {'include/b.h'}
          and g1.edges.get('src/util.c') == {'include/a.h', 'tools/x.h'}, g1.edges)
    check('[R6] include graph: an #include the compiler did not read (disabled branch) is no edge',
          'tools/x.h' not in g1.edges.get('src/main.c', set())
          and 'tools/x.h' in g1.used, (g1.edges, g1.used))
    check('[R10] complete list: no missing, no both, nothing outside [elf]',
          not (rep.missing or rep.both or rep.not_elf), (rep.missing, rep.both, rep.not_elf))
    check('[R11] listed file that no build uses -> STALE (NOT BUILT), not an error',
          rep.not_built == [('isolate:safety-critical', 'include/c.h')] and not rep.deleted
          and not rep.errors, (rep.not_built, rep.deleted))
    check('[R11][R13] --strict makes NOT BUILT an error', go(full, strict=True)[1].errors)
    check('[R12] entry used by only some builds -> INFO',
          ('not-safety-critical', 'src/util.c', ['build_flight']) in rep.partial
          and ('not-safety-critical', 'tools/x.h', ['build_flight']) in rep.partial,
          rep.partial)
    check('[R9a] REVIEW: not-safety-critical file reaches a safety-critical file',
          rep.reach == {'include/a.h': (['include/b.h'], 1),
                        'src/orphan.c': (['include/b.h'], 1),
                        'src/util.c': ([], 1)}, rep.reach)
    check('[R9b] REVIEW: safety-critical file includes a not-safety-critical file',
          rep.sc_on_nsc.get('src/main.c') == ['include/a.h'], rep.sc_on_nsc)
    check('[R3] link summary counts the linked TUs by class',
          rep.link['build_flight']['tu_sc'] == 1 and rep.link['build_flight']['tu_nsc'] == 1,
          rep.link)
    txt = sg.format_report(rep)
    check('[R11] report says STALE (NOT BUILT) and names the file',
          'STALE (NOT BUILT): [isolate:safety-critical] include/c.h' in txt, txt)

    # Compiled file missing from the list.
    _, rep, _ = go('[isolate:safety-critical]\nsrc/main.c\ninclude/b.h\ninclude/c.h\n'
                   '[not-safety-critical]\nsrc/util.c\nsrc/orphan.c\ninclude/a.h\n'
                   'CMakeLists.txt\n')
    check('[R10] compiled header in neither section -> MISSING FROM LIST, error',
          set(rep.missing) == {'tools/x.h'} and rep.errors, rep.missing)
    check('[R10] message says MISSING FROM LIST and names both sections',
          'MISSING FROM LIST: tools/x.h' in sg.format_report(rep)
          and '[isolate:safety-critical]' in sg.format_report(rep), sg.format_report(rep))
    # A source file that is compiled but not linked still counts as compiled.
    _, rep, _ = go('[isolate:safety-critical]\nsrc/main.c\ninclude/b.h\n'
                   '[not-safety-critical]\nsrc/util.c\ninclude/a.h\ntools/x.h\n'
                   'CMakeLists.txt\n')
    check('[R3][R10] a TU compiled but not linked still counts as compiled (orphan.c missing)',
          set(rep.missing) == {'src/orphan.c'} and not rep.not_built, (rep.missing, rep.not_built))
    # In both sections.
    _, rep, _ = go('[isolate:safety-critical]\nsrc/main.c\ninclude/b.h\nsrc/util.c\n'
                   '[not-safety-critical]\nsrc/util.c\nsrc/orphan.c\ninclude/a.h\n'
                   'tools/x.h\nCMakeLists.txt\n')
    check('[R10] file in both sections -> IN BOTH SECTIONS, error',
          set(rep.both) == {'src/util.c'} and rep.errors, rep.both)
    # Used but not in [elf].
    write(lst, '[elf]\nsrc/\ninclude/\nCMakeLists.txt\n[isolate:safety-critical]\nsrc/\n'
          '[not-safety-critical]\ninclude/\nCMakeLists.txt\n')
    rep = sg.run(repo, [b1, b2], query=lambda b: raws[b.name], tree=tree)[1]
    check('[R10] used file not in [elf] -> NOT IN [elf], error',
          set(rep.not_elf) == {'tools/x.h'} and rep.errors, rep.not_elf)
    # Listed path gone from the tree.
    write(lst, base + full.replace('include/c.h\n', 'include/c.h\ninclude/gone.h\n'))
    rep = sg.run(repo, [b1, b2], query=lambda b: raws[b.name], tree=tree)[1]
    check('[R11] listed path with no file in the tree -> STALE (DELETED), error',
          rep.deleted == [('isolate:safety-critical', 'include/gone.h')] and rep.errors,
          rep.deleted)
    # Directory and prefix entries count as used when any file under them is.
    write(lst, base + '[isolate:safety-critical]\nsrc/main.c\nsrc/ut*\ntools/\nnone/\n'
          'dead*\n[not-safety-critical]\ninclude/\nsrc/orphan.c\nCMakeLists.txt\n')
    rep = sg.run(repo, [b1, b2], query=lambda b: raws[b.name], tree=tree)[1]
    check('[R11] dir and prefix entries: used ones pass, an empty dir entry is DELETED',
          rep.deleted == [('isolate:safety-critical', 'none/'),
                          ('isolate:safety-critical', 'dead*')] and not rep.not_built
          and not rep.missing, (rep.deleted, rep.not_built, rep.missing))
    # Fail closed.
    write(lst, base + full)
    try:
        sg.run(repo, [b1], query=lambda b: dict(raws[b.name], deps_by_target={}), tree=tree)
        check('[R2] empty deps fails closed', False)
    except sg.GraphError as exc:
        check('[R2] empty deps fails closed', 'recorded nothing' in str(exc), exc)
    try:
        sg.run(repo, [b1], query=lambda b: dict(raws[b.name], inputs=[]), tree=tree)
        check('[R2] empty ELF inputs fails closed', False)
    except sg.GraphError as exc:
        check('[R2] empty ELF inputs fails closed', 'inputs' in str(exc), exc)
    write(lst, '[elf]\nsrc/\n')
    try:
        sg.run(repo, [b1], query=lambda b: raws[b.name], tree=tree)
        check('[R2] no class sections fails closed', False)
    except sg.GraphError as exc:
        check('[R2] no class sections fails closed', 'neither' in str(exc), exc)


FIXTURE_CMAKE = '''cmake_minimum_required(VERSION 3.20)
project(fx C)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
add_executable(rocketchip src/main.c src/util.c)
target_include_directories(rocketchip PRIVATE include)
set_target_properties(rocketchip PROPERTIES SUFFIX .elf)
add_library(side STATIC src/side.c)
target_include_directories(side PRIVATE include)
'''


def part_b(td: Path) -> None:
    print('test_real_cmake_ninja_fixture')
    cmake = shutil.which('cmake')
    ninja = shutil.which('ninja')
    cc = shutil.which('cc') or shutil.which('gcc') or shutil.which('clang')
    if not (cmake and ninja and cc):
        print('  [SKIP] needs cmake, ninja and a host C compiler')
        return
    repo = td / 'repoB'
    write(repo / 'CMakeLists.txt', FIXTURE_CMAKE)
    write(repo / 'include/a.h', '#include "b.h"\n#define A 1\n')
    write(repo / 'include/b.h', '#define B 2\n')
    write(repo / 'src/main.c', '#include "a.h"\nint main(void) { return A; }\n')
    write(repo / 'src/util.c', '#include "a.h"\nint util(void) { return A + B; }\n')
    write(repo / 'src/side.c', '#include "b.h"\nint side(void) { return B; }\n')
    lst = write(repo / 'scripts/ci/firmware_paths.txt',
                '[elf]\nsrc/\ninclude/\nCMakeLists.txt\n'
                '[isolate:safety-critical]\nsrc/main.c\ninclude/a.h\n'
                '[not-safety-critical]\nsrc/util.c\nsrc/side.c\ninclude/b.h\n'
                'CMakeLists.txt\ninclude/old.h\n')
    write(repo / 'include/old.h')
    bdir = repo / 'build_flight'
    r = subprocess.run([cmake, '-S', str(repo), '-B', str(bdir), '-G', 'Ninja',
                        f'-DCMAKE_MAKE_PROGRAM={ninja}'], capture_output=True, text=True)
    r2 = subprocess.run([cmake, '--build', str(bdir)], capture_output=True, text=True)
    if r.returncode or r2.returncode:
        check('fixture builds', False, r.stdout + r.stderr + r2.stdout + r2.stderr)
        return
    subprocess.run(['git', 'init', '-q'], cwd=str(repo), capture_output=True)
    graphs, rep, _ = sg.run(repo, [bdir])
    g = graphs[0]
    check('[R3] real link graph: TUs in rocketchip.elf, the static lib TU is not linked',
          g.linked_tus == {'src/main.c', 'src/util.c'} and g.unlinked_tus == {'src/side.c'},
          (g.linked_tus, g.unlinked_tus))
    check('[R5] real include graph: a.h includes b.h; both TUs include a.h',
          g.edges.get('include/a.h') == {'include/b.h'}
          and g.edges.get('src/main.c') == {'include/a.h'}
          and g.edges.get('src/util.c') == {'include/a.h'}, g.edges)
    check('[R9] real graph: SC a.h includes NSC b.h; NSC util.c reaches SC a.h',
          rep.sc_on_nsc.get('include/a.h') == ['include/b.h']
          and rep.reach.get('src/util.c', ([], 0))[0] == ['include/a.h'],
          (rep.sc_on_nsc, rep.reach))
    check('[R10][R11] real list: only the stale entry is flagged',
          rep.not_built == [('not-safety-critical', 'include/old.h')]
          and not (rep.missing or rep.both or rep.not_elf or rep.deleted),
          (rep.not_built, rep.missing, rep.both, rep.not_elf, rep.deleted))
    out_json = td / 'g.json'
    cli = [sys.executable, str(HERE / 'audit' / 'scf_graph.py'), str(bdir), '--json', str(out_json)]
    rc = subprocess.run(cli, cwd=str(repo), capture_output=True, text=True)
    check('[R11][R13] CLI exit 0 and OK line; NOT BUILT is a flag, not a failure',
          rc.returncode == 0 and 'scf_graph: OK' in rc.stdout
          and 'STALE (NOT BUILT): [not-safety-critical] include/old.h' in rc.stdout,
          rc.stdout + rc.stderr)
    data = json.loads(out_json.read_text(encoding='utf-8'))
    check('[R13] JSON dump has the link graph and the stale entry',
          data['builds']['build_flight']['linked_tus'] == ['src/main.c', 'src/util.c']
          and data['stale_not_built'] == [['not-safety-critical', 'include/old.h']], data)
    rc = subprocess.run(cli + ['--strict'], cwd=str(repo), capture_output=True, text=True)
    check('[R11][R13] CLI --strict exits 1 on the stale entry', rc.returncode == 1, rc.stdout)
    # A new compiled file nobody classified: exit 1, the message names it.
    write(repo / 'src/new.c', '#include "b.h"\nint nw(void) { return B; }\n')
    write(repo / 'CMakeLists.txt', FIXTURE_CMAKE.replace('src/util.c)', 'src/util.c src/new.c)'))
    r2 = subprocess.run([cmake, '--build', str(bdir)], capture_output=True, text=True)
    rc = subprocess.run(cli, cwd=str(repo), capture_output=True, text=True)
    check('[R10][R13] CLI exit 1 with MISSING FROM LIST for a new compiled file',
          r2.returncode == 0 and rc.returncode == 1
          and 'MISSING FROM LIST: src/new.c' in rc.stdout, rc.stdout + rc.stderr)
    del lst


def part_search_order(td: Path) -> None:
    print('test_include_search_order')
    repo = td / 'repoS'
    write(repo / 'src/x.c', '#include <s.h>\n#include "y.h"\n')
    write(repo / 'src/y.h', '#include "s.h"\n')
    write(repo / 'src/s.h')       # same dir as x.c: only "s.h" may find it
    write(repo / 'include/s.h')   # on -I: what <s.h> finds
    bdir = repo / 'build_flight'
    write(bdir / 'CMakeCache.txt')
    obj = 'CMakeFiles/r.dir/src/x.c.obj'
    cdb = json.dumps([{'directory': str(bdir), 'file': '../src/x.c', 'output': obj,
                       'command': 'cc -I../include -c ../src/x.c'}])
    raw = {'deps_by_target': {obj: ['../src/x.c', '../include/s.h', '../src/y.h', '../src/s.h']},
           'compdb': sg.parse_compdb_entries(cdb), 'inputs': [obj], 'regen': []}
    g = sg.build_graph(repo, bdir, raw)
    check('[R5] <x> does not look in the includer\'s dir; "x" does, first',
          g.edges.get('src/x.c') == {'include/s.h', 'src/y.h'}
          and g.edges.get('src/y.h') == {'src/s.h'}, g.edges)
    raw2 = dict(raw, deps_by_target={obj: ['../src/x.c', '../src/y.h', '../src/s.h']})
    g2 = sg.build_graph(repo, bdir, raw2)
    check('[R6] a header the compiler did not read is no edge, even when it resolves',
          g2.edges.get('src/x.c') == {'src/y.h'}, g2.edges)


FIXTURE_DIR = HERE / 'audit' / 'scf_fixture'
NSC_FILES_THAT_MAY_REACH = {
    # bad twin -> expected direct safety-critical targets ([] = transitive only)
    'src/f1_bad.c': ['include/sc_a.h'],
    'src/f3_bad.c': [],
    'include/f3_mid_bad.h': ['include/sc_a.h'],
    'src/f4_bad.c': ['include/sc_a.h'],
    'src/sub/f5_bad.c': ['include/sc_a.h'],
    'src/f10_bad.c': ['include/sc_a.h'],
}


def part_twins(td: Path) -> None:
    """Planted faults 1-10 as bad/good twins in scripts/audit/scf_fixture."""
    print('test_bad_and_good_twins')
    cmake = shutil.which('cmake')
    ninja = shutil.which('ninja')
    cc = shutil.which('cc') or shutil.which('gcc') or shutil.which('clang')
    if not (cmake and ninja and cc):
        print('  [SKIP] needs cmake, ninja and a host C compiler')
        return
    repo = td / 'twins'
    shutil.copytree(FIXTURE_DIR, repo)
    on, off = repo / 'build_flight', repo / 'build_flight_field'
    for bdir, dev in ((on, 'ON'), (off, 'OFF')):
        r = subprocess.run([cmake, '-S', str(repo), '-B', str(bdir), '-G', 'Ninja',
                            f'-DCMAKE_MAKE_PROGRAM={ninja}', f'-DDEV_MODE={dev}'],
                           capture_output=True, text=True)
        r2 = subprocess.run([cmake, '--build', str(bdir)], capture_output=True, text=True)
        if r.returncode or r2.returncode:
            check('twin fixture builds', False, r.stdout + r.stderr + r2.stdout + r2.stderr)
            return
    _, rep, _ = sg.run(repo, [on, off])
    reach = {f: d for f, (d, _n) in rep.reach.items()}
    check('[R5][R9a] fault 1 bad: NSC .c includes SC header -> flagged',
          reach.get('src/f1_bad.c') == ['include/sc_a.h'], reach)
    check('[R5][R9a] fault 1 good: NSC .c includes NSC header -> not flagged',
          'src/f1_good.c' not in reach, reach)
    check('[R5][R9b] fault 2 bad: SC .c includes NSC header -> flagged',
          rep.sc_on_nsc.get('src/f2_bad.c') == ['include/nsc_b.h'], rep.sc_on_nsc)
    check('[R5][R9b] fault 2 good: SC .c includes SC header -> not flagged',
          'src/f2_good.c' not in rep.sc_on_nsc, rep.sc_on_nsc)
    check('[R9a] fault 3 bad: reach only through a same-section header -> flagged',
          'src/f3_bad.c' in reach and reach['src/f3_bad.c'] == []
          and rep.reach['src/f3_bad.c'][1] == 1, rep.reach)
    check('[R9a] fault 3 good: same chain, NSC at the end -> not flagged',
          'src/f3_good.c' not in reach and 'include/f3_mid_good.h' not in reach, reach)
    check('[R8][R9a] fault 4 bad: DEV_MODE-only include -> flagged with the ON build',
          reach.get('src/f4_bad.c') == ['include/sc_a.h'], reach)
    check('[R8] fault 4 good: DEV_MODE-only NSC include -> not flagged',
          'src/f4_good.c' not in reach, reach)
    _, rep_off, _ = sg.run(repo, [off])
    _, rep_on, _ = sg.run(repo, [on])
    check('[R6][R8] fault 4: the OFF build alone does not show it; the ON build alone does',
          'src/f4_bad.c' not in rep_off.reach and 'src/f4_bad.c' in rep_on.reach,
          (sorted(rep_off.reach), sorted(rep_on.reach)))
    check('[R5][R9a] fault 5 bad: relative-path include -> flagged',
          reach.get('src/sub/f5_bad.c') == ['include/sc_a.h'], reach)
    check('[R5] fault 5 good: relative-path NSC include -> not flagged',
          'src/sub/f5_good.c' not in reach, reach)
    check('[R6] fault 6: #if 0 and comment-block includes -> not flagged',
          'src/f6_bad.c' not in reach, reach)
    check('[R6] fault 6 good: #if 0 NSC include -> not flagged',
          'src/f6_good.c' not in reach, reach)
    check('[R10] fault 7 bad: compiled .c not on the list -> MISSING FROM LIST',
          'src/f7_bad_new.c' in rep.missing, rep.missing)
    check('[R10] fault 7 good: compiled and listed -> not reported',
          'src/f7_good_new.c' not in rep.missing, rep.missing)
    check('[R11] fault 8 bad: listed path not in the tree -> STALE (DELETED)',
          ('not-safety-critical', 'include/f8_gone.h') in rep.deleted, rep.deleted)
    check('[R11] fault 8 good: listed, present and read -> not reported',
          not any(e == 'include/f8_here.h' for _s, e in rep.deleted + rep.not_built),
          (rep.deleted, rep.not_built))
    check('[R10] fault 9 bad: entry in both sections -> IN BOTH SECTIONS',
          'src/f9_dup.c' in rep.both, rep.both)
    check('[R10] fault 9 good: entry in one section -> not reported',
          'src/f9_single.c' not in rep.both, rep.both)
    check('[R7][R9a] fault 10 bad: #include MACRO of an SC header -> flagged',
          reach.get('src/f10_bad.c') == ['include/sc_a.h'], reach)
    check('[R7] fault 10 good: #include MACRO of an NSC header -> not flagged',
          'src/f10_good.c' not in reach, reach)
    check('[R9] no extra flags: reach and sc-on-nsc are exactly the bad twins',
          reach == NSC_FILES_THAT_MAY_REACH
          and rep.sc_on_nsc == {'src/f2_bad.c': ['include/nsc_b.h']},
          (reach, rep.sc_on_nsc))
    check('[R10][R11][R12] no extra list findings',
          set(rep.missing) == {'src/f7_bad_new.c'} and set(rep.both) == {'src/f9_dup.c'}
          and rep.deleted == [('not-safety-critical', 'include/f8_gone.h')]
          and rep.not_built == [('not-safety-critical', 'include/f11_unused.h')]
          and rep.partial == [('not-safety-critical', 'src/f4_devonly.c', ['build_flight'])]
          and not rep.not_elf,
          (rep.missing, rep.both, rep.deleted, rep.not_built, rep.partial, rep.not_elf))
    cli = [sys.executable, str(HERE / 'audit' / 'scf_graph.py'), str(on), str(off)]
    rc = subprocess.run(cli, cwd=str(repo), capture_output=True, text=True)
    check('[R13] CLI exits 1 on the planted list errors',
          rc.returncode == 1 and 'MISSING FROM LIST: src/f7_bad_new.c' in rc.stdout
          and 'IN BOTH SECTIONS: src/f9_dup.c' in rc.stdout
          and 'STALE (DELETED): [not-safety-critical] include/f8_gone.h' in rc.stdout,
          rc.stdout + rc.stderr)


def part_real_list() -> None:
    print('test_real_list_is_readable')
    sec = ft.load(HERE.parent)
    check('[R2] real list has both class sections for the graph check',
          bool(sec.get(sg.SC)) and bool(sec.get(sg.NSC)), sorted(sec))


def main() -> int:
    td = Path(tempfile.mkdtemp(prefix='rc_scfgraph_'))
    try:
        part_real_list()
        part_parsers()
        part_canned(td)
        part_b(td)
        part_search_order(td)
        part_twins(td)
    finally:
        shutil.rmtree(td, ignore_errors=True)
    print('ALL CHECKS PASS' if FAILS == 0 else f'{FAILS} CHECK(S) FAILED')
    return 0 if FAILS == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
