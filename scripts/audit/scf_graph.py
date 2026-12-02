#!/usr/bin/env python3
"""Include/link graph of the flight ELFs, checked against the safety-critical list.

UNTESTED ON HARDWARE (it needs no board). Draft 2026-12-02. PRELIMINARY, like
the list it checks (standards/SAFETY_CRITICAL_FILES.md).

Spec: standards/SAFETY_CRITICAL_FILES.md line 20 ("a planned script that reads
the include and link graph is meant to replace this hand list as the
baseline") and step 5 of "Build-failing check for an unclassified new source
file" (line 533): the script reports any file that the graph says reaches a
Tier 1-7 file but is in [not-safety-critical]. That is a review flag, not a
build failure, until Nathan marks the list active. The list-completeness
part (a compiled file in neither section or in both) is the same rule as
scripts/ci/check_elf_paths.py; this script repeats it from the graph so the
two can be compared, and adds the stale-entry check.

    python scripts/audit/scf_graph.py [<build dir> ...] [--json PATH] [--strict]

Requirements (each test in scripts/test_scf_graph.py names the ones it covers):
  R1  Builds. Default: the four dirs the pre-commit hook (Gate 4) builds:
      build_flight (vehicle, DEV_MODE ON), build_station_flight (station,
      DEV_MODE ON), build_flight_field and build_station_flight_field (DEV_MODE
      OFF). Other dirs can be named on the command line.
  R2  Fail closed. Exit 1 with "ERROR" when a build dir has no
      compile_commands.json, `ninja -t deps` records nothing, `ninja -t inputs
      rocketchip.elf` gives nothing, or the list has neither class section.
  R3  Link graph. A translation unit (TU) is linked when its object file is an
      input of rocketchip.elf (`ninja -t inputs`, joined to the source through
      compile_commands.json). An archive member counts as linked even when ld
      does not pull it, and so does an object whose sections --gc-sections
      drops (conservative; the linker map shows both). A TU compiled but not
      linked is still a used file. The report gives, per build, the linked TU
      count by class.
  R4  Used files. The TUs, every repo file the compiler read for them (`ninja
      -t deps`), and the non-object inputs of the ELF and of the CMake
      regeneration. A file outside the repo or inside a build dir is not used.
  R5  Direct include edge. File f includes t when a `#include "x"` or
      `#include <x>` line in f resolves, in the compiler search order of a TU
      that read f ("x": f's own dir, -iquote, -I, -isystem; <x>: -I,
      -isystem), to repo file t, and the compiler read t for a TU that read f.
      Relative paths ("../x.h") resolve the same way.
  R6  Not an edge. An #include the compiler did not read in any TU (#if 0, a
      comment block, a DEV_MODE branch in a DEV_MODE-OFF build), and a name
      that resolves to an SDK or toolchain header. Limit: the check is per TU,
      not per line, so a disabled-branch #include in a header still counts
      when the same TU reads the target through another path (an extra edge,
      never a missing one).
  R7  Unparsed includes. A repo file that the compiler read for a TU but that
      no parsed edge reaches from that TU (for example `#include MACRO`) gets
      an edge from the TU itself (counted as 'unattributed').
  R8  Builds are merged for reach. An edge live in any build counts, so a
      DEV_MODE-only include is caught through the DEV_MODE-ON builds.
  R9  Cross-section flags (REVIEW, never an error): (a) a [not-safety-critical]
      file that reaches a safety-critical file through edges, directly or
      transitively (direct targets listed, then the count of safety-critical
      files reached); (b) a safety-critical file with a direct edge to a
      [not-safety-critical] file.
  R10 List completeness (ERROR): a used repo file in [elf] that is in neither
      [isolate:safety-critical] nor [not-safety-critical] (MISSING FROM LIST)
      or in both (IN BOTH SECTIONS); a used file in neither [elf] nor
      [elf-exempt] (NOT IN [elf]). Same rule as scripts/ci/check_elf_paths.py.
  R11 Stale entries: a listed entry with no path in the tree is an ERROR
      (STALE (DELETED)). A listed entry in the tree that no build uses is a
      FLAG (STALE (NOT BUILT)); --strict makes it an ERROR. The list holds
      documented exceptions (no current image, test-only, process scripts).
  R12 INFO (SOME BUILDS ONLY): a listed entry that some, not all, of the
      builds read (for example DEV_MODE inject code).
  R13 Exit 0: no ERROR. Exit 1: an ERROR, a failed query (R2), or a FLAG with
      --strict. --json PATH writes the graphs and every finding.
  R14 Link reach is not listed per file: every linked TU shares one memory
      domain (SAFETY_CRITICAL_FILES.md, "Known limit: one memory domain").

It is a report, not a gate: it lives in scripts/audit/ (not the [gate] path
scripts/ci/) and no hook runs it. pre-commit Gate 4 runs check_elf_paths.py,
which already blocks the MISSING FROM LIST, IN BOTH SECTIONS and NOT IN [elf]
cases. The spec does not ask for a hook.
"""
from __future__ import annotations

import argparse
import json
import os
import posixpath
import re
import shlex
import subprocess
import sys
from collections import deque
from pathlib import Path
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Set, Tuple

_SCRIPTS = Path(__file__).resolve().parents[1]
if str(_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(_SCRIPTS))
sys.path.insert(0, str(_SCRIPTS / 'ci'))
import check_elf_paths as cep  # noqa: E402
import firmware_tree as ft  # noqa: E402

ELF_TARGET = cep.ELF_TARGET
SC = cep.SAFETY_SECTION
NSC = cep.NOT_SAFETY_SECTION
DEFAULT_BUILDS = ('build_flight', 'build_station_flight',
                  'build_flight_field', 'build_station_flight_field')
SOURCE_SUFFIXES = ('.c', '.cc', '.cpp', '.cxx', '.s')
SCAN_SUFFIXES = SOURCE_SUFFIXES + ('.h', '.hh', '.hpp', '.hxx', '.inc', '.ipp')
OBJ_SUFFIXES = ('.obj', '.o')
_NT = os.name == 'nt'
_INCLUDE_RE = re.compile(r'^[ \t]*#[ \t]*include[ \t]*([<"])([^>"\r\n]+)[>"]', re.MULTILINE)


class GraphError(RuntimeError):
    """A query failed or gave nothing. The check fails closed."""


def _k(s: str) -> str:
    """Comparison key. Paths are case-folded on Windows (os.path.normcase)."""
    return s.lower() if _NT else s


# ---------------------------------------------------------------------------
# Parsers (pure; host-tested with canned output)
# ---------------------------------------------------------------------------

def parse_deps_by_target(text: str) -> Dict[str, List[str]]:
    """`ninja -t deps`: {object target: [dep paths]}. A target line is
    '<target>: #deps N, ...'; its deps follow, indented."""
    out: Dict[str, List[str]] = {}
    cur: Optional[str] = None
    for line in text.splitlines():
        if not line.strip():
            continue
        if line.startswith((' ', '\t')):
            if cur is not None:
                out[cur].append(line.strip())
        elif ': #deps' in line:
            cur = line.split(': #deps', 1)[0].strip()
            out[cur] = []
        else:
            cur = None
    return out


def _command_args(e: Dict[str, object]) -> List[str]:
    args = e.get('arguments')
    if isinstance(args, list):
        return [str(a) for a in args]
    cmd = str(e.get('command', '') or '')
    return [a[1:-1] if len(a) > 1 and a[0] == a[-1] == '"' else a
            for a in shlex.split(cmd, posix=False)] if cmd else []


def parse_include_dirs(args: Sequence[str], directory: str) -> Tuple[List[str], List[str]]:
    """Search dirs of one compile command, in compiler order (R5):
    (dirs for "x" after the includer's own dir: -iquote then -I then -isystem,
     dirs for <x>: -I then -isystem). Paths get the compdb directory applied."""
    quote: List[str] = []
    norm: List[str] = []
    system: List[str] = []
    i = 0
    while i < len(args):
        a = args[i]
        for flag, bucket in (('-iquote', quote), ('-isystem', system), ('-I', norm)):
            if a == flag and i + 1 < len(args):
                bucket.append(args[i + 1])
                i += 1
                break
            if a.startswith(flag) and len(a) > len(flag):
                bucket.append(a[len(flag):])
                break
        i += 1
    absd = lambda p: p if os.path.isabs(p) else os.path.join(directory, p)  # noqa: E731
    quote, norm, system = ([absd(p) for p in b] for b in (quote, norm, system))
    return quote + norm + system, norm + system


def parse_compdb_entries(text: str) -> List[Dict[str, object]]:
    """compile_commands.json: [{file, output, has_flags, quote_dirs, angle_dirs}]
    with the directory applied."""
    out: List[Dict[str, object]] = []
    for e in json.loads(text):
        f = e.get('file', '')
        if not f:
            continue
        d = e.get('directory', '')
        o = e.get('output', '')
        args = _command_args(e)
        q, a = parse_include_dirs(args, d)
        out.append({'file': f if os.path.isabs(f) else os.path.join(d, f),
                    'output': (o if os.path.isabs(o) else os.path.join(d, o)) if o else '',
                    'has_flags': bool(args), 'quote_dirs': q, 'angle_dirs': a})
    return out


def parse_include_lines(text: str) -> List[Tuple[str, str]]:
    """(delimiter, header name) of the #include lines in one file's text.
    The delimiter is '"' or '<'. "#include MACRO" lines are not parsed (R6)."""
    return [(m.group(1), m.group(2).strip()) for m in _INCLUDE_RE.finditer(text)]


def parse_includes(text: str) -> List[str]:
    """Header names of the #include lines in one file's text."""
    return [name for _, name in parse_include_lines(text)]


# ---------------------------------------------------------------------------
# Queries (real build dir)
# ---------------------------------------------------------------------------

def query_graph(bdir: Path) -> Dict[str, object]:
    """Raw data for one build dir: deps_by_target, compdb entries, inputs of
    the ELF, and the CMake regeneration inputs."""
    compdb = bdir / 'compile_commands.json'
    if not compdb.is_file():
        raise GraphError(f'{compdb} missing (CMAKE_EXPORT_COMPILE_COMMANDS)')
    try:
        return {
            'deps_by_target': parse_deps_by_target(cep.run_ninja(bdir, '-t', 'deps')),
            'compdb': parse_compdb_entries(compdb.read_text(encoding='utf-8')),
            'inputs': cep.parse_inputs(cep.run_ninja(bdir, '-t', 'inputs', ELF_TARGET)),
            'regen': cep.parse_query_inputs(
                cep.run_ninja(bdir, '-t', 'query', 'build.ninja')),
        }
    except cep.CheckError as exc:
        raise GraphError(str(exc))


# ---------------------------------------------------------------------------
# Graph
# ---------------------------------------------------------------------------

class BuildGraph:
    """One build dir. All paths are repo-relative, '/' separators, case-folded
    on Windows."""

    def __init__(self, name: str) -> None:
        self.name = name
        self.linked_tus: Set[str] = set()      # repo TUs whose object is in the ELF
        self.unlinked_tus: Set[str] = set()    # repo TUs compiled but not in the ELF
        self.closure: Dict[str, Set[str]] = {}  # TU -> every repo file it read
        self.edges: Dict[str, Set[str]] = {}   # file -> repo files it #includes
        self.used: Set[str] = set()            # every repo file any source names
        self.counts: Dict[str, int] = {'external': 0, 'generated': 0, 'missing': 0,
                                       'ambiguous': 0, 'unresolved': 0, 'unattributed': 0}

    @property
    def headers(self) -> Set[str]:
        files: Set[str] = set()
        for tu in self.linked_tus:
            files |= self.closure.get(tu, set())
        return files - self.linked_tus


def _locator(repo: Path, bdir: Path, exists: Callable[[str], bool]):
    root = cep._norm(str(repo))
    bnorm = cep._norm(str(bdir))
    tops = {cep._norm(str(d)) for d in Path(repo).iterdir()
            if d.is_dir() and (d / 'CMakeCache.txt').is_file()} | {bnorm}

    def locate(p: str, counts: Dict[str, int]) -> Optional[str]:
        """Repo-relative path of p, or None (counted) when it is outside the
        repo, a generated build file, or gone."""
        p = p.replace('\\', '/')
        full = cep._norm(p if os.path.isabs(p) else os.path.join(str(bdir), p))
        if not exists(full):
            counts['missing'] += 1
            return None
        if any(full == b or full.startswith(b + os.sep) for b in tops):
            counts['generated'] += 1
            return None
        if not (full == root or full.startswith(root + os.sep)):
            counts['external'] += 1
            return None
        return os.path.relpath(full, root).replace('\\', '/')

    return locate, bnorm


def build_graph(repo: Path, bdir: Path, raw: Dict[str, object],
                exists: Callable[[str], bool] = os.path.exists,
                read_text: Optional[Callable[[Path], str]] = None,
                text_cache: Optional[Dict[str, str]] = None) -> BuildGraph:
    """Link graph, include graph and the used-file set of one build dir."""
    deps_by_target: Dict[str, List[str]] = raw.get('deps_by_target') or {}  # type: ignore
    compdb: List[Dict[str, str]] = raw.get('compdb') or []  # type: ignore
    inputs: List[str] = raw.get('inputs') or []  # type: ignore
    regen: List[str] = raw.get('regen') or []  # type: ignore
    if not deps_by_target:
        raise GraphError(f'{bdir}: ninja -t deps recorded nothing (build it first)')
    if not compdb:
        raise GraphError(f'{bdir}: compile_commands.json is empty')
    if not inputs:
        raise GraphError(f'{bdir}: ninja -t inputs {ELF_TARGET} returned nothing')
    g = BuildGraph(bdir.name)
    locate, bnorm = _locator(repo, bdir, exists)
    root = cep._norm(str(repo))

    def obj_key(p: str) -> str:
        p = p.replace('\\', '/')
        return cep._norm(p if os.path.isabs(p) else os.path.join(str(bdir), p))

    linked_objs = {obj_key(p) for p in inputs if p.lower().endswith(OBJ_SUFFIXES)}
    deps_norm = {obj_key(t): d for t, d in deps_by_target.items()}
    tu_flags: Dict[str, Dict[str, object]] = {}
    for e in compdb:
        tu = locate(e['file'], g.counts)
        if tu is None:
            continue
        if e.get('has_flags'):
            tu_flags[tu] = e
        g.used.add(tu)
        okey = obj_key(e['output']) if e['output'] else ''
        (g.linked_tus if okey in linked_objs else g.unlinked_tus).add(tu)
        files = {tu}
        for d in deps_norm.get(okey, ()):
            rel = locate(d, g.counts)
            if rel is not None:
                files.add(rel)
        g.closure.setdefault(tu, set()).update(files)
        g.used |= files
    for p in list(inputs) + list(regen):
        if p.lower().endswith(OBJ_SUFFIXES):
            continue
        rel = locate(p, g.counts)
        if rel is not None:
            g.used.add(rel)

    # Direct #include edges (R5-R7). Each #include line is resolved the way
    # the compiler does it, with the search dirs of every TU that read the
    # file: "x" looks in the includer's own dir, then -iquote, -I, -isystem;
    # <x> looks in -I, -isystem. A hit outside the repo (SDK, toolchain) or
    # in a build dir is no edge. A compdb entry without a command (canned
    # tests) falls back to a basename match. Then only files the compiler
    # read with f are kept, so an #include in a branch no TU compiled
    # (#if 0, DEV_MODE off) is no edge.
    members: Dict[str, Set[str]] = {}
    for tu, files in g.closure.items():
        for f in files:
            members.setdefault(f, set()).add(tu)
    by_name: Dict[str, List[str]] = {}
    for f in g.used:
        by_name.setdefault(posixpath.basename(f), []).append(f)
    cache = text_cache if text_cache is not None else {}
    hit_cache: Dict[Tuple[str, str, Tuple[str, ...]], Optional[str]] = {}
    scratch: Dict[str, int] = {k: 0 for k in g.counts}

    def search(name: str, dirs: Sequence[str]) -> Optional[str]:
        key = ('', name, tuple(dirs))
        if key not in hit_cache:
            found: Optional[str] = None
            for d in dirs:
                cand = os.path.join(d, name)
                if exists(cep._norm(cand)):
                    found = cand
                    break
            hit_cache[key] = found
        return hit_cache[key]

    for f in sorted(members):
        if not f.lower().endswith(SCAN_SUFFIXES):
            continue
        if f not in cache:
            path = Path(repo) / f
            try:
                cache[f] = (read_text(path) if read_text
                            else path.read_text(encoding='utf-8', errors='replace'))
            except OSError:
                cache[f] = ''
        read_with_f: Set[str] = set()
        for tu in members[f]:
            read_with_f |= g.closure[tu]
        flagged = [tu for tu in members[f] if tu_flags.get(tu, {}).get('has_flags')]
        targets: Set[str] = set()
        for delim, raw_inc in parse_include_lines(cache[f]):
            inc = raw_inc.replace('\\', '/')
            if flagged:
                own = [os.path.join(str(repo), posixpath.dirname(f))] if delim == '"' else []
                hits: Set[str] = set()
                for tu in flagged:
                    fl = tu_flags[tu]
                    dirs = own + list(fl['quote_dirs'] if delim == '"' else fl['angle_dirs'])
                    full = search(inc, dirs)
                    if full is not None:
                        rel = locate(full, scratch)
                        if rel is not None:
                            hits.add(_k(rel))
                if not hits:
                    g.counts['unresolved'] += 1   # SDK, toolchain or generated header
                targets |= hits
                continue
            inc = _k(inc)
            same = posixpath.normpath(posixpath.join(posixpath.dirname(f), inc))
            if delim == '"' and same in g.used:
                targets.add(same)
                continue
            cands = [c for c in by_name.get(posixpath.basename(inc), ())
                     if (c == inc or c.endswith('/' + inc)) and c in read_with_f]
            if not cands:
                g.counts['unresolved'] += 1
                continue
            if len(cands) > 1:
                g.counts['ambiguous'] += 1
            targets.update(cands)
        targets.discard(f)
        targets &= read_with_f
        if targets:
            g.edges[f] = targets

    # R7: a repo file the compiler read for a TU but that no parsed edge
    # reaches from that TU (for example "#include MACRO", or an include
    # through a generated header) gets an edge from the TU itself, so the
    # reach checks still see it. Counted as 'unattributed'.
    for tu, files in g.closure.items():
        seen: Set[str] = {tu}
        q = deque([tu])
        while q:
            cur = q.popleft()
            for t in g.edges.get(cur, ()):
                if t in files and t not in seen:
                    seen.add(t)
                    q.append(t)
        rest = files - seen
        if rest:
            g.edges.setdefault(tu, set()).update(rest)
            g.counts['unattributed'] += len(rest)
    return g


# ---------------------------------------------------------------------------
# Comparison with the list
# ---------------------------------------------------------------------------

class Report:
    def __init__(self) -> None:
        self.link: Dict[str, Dict[str, int]] = {}          # build -> counts
        self.missing: Dict[str, Set[str]] = {}             # in neither section
        self.both: Dict[str, Set[str]] = {}                # in both sections
        self.not_elf: Dict[str, Set[str]] = {}             # used, not in [elf]
        self.deleted: List[Tuple[str, str]] = []           # (section, entry)
        self.not_built: List[Tuple[str, str]] = []
        self.partial: List[Tuple[str, str, List[str]]] = []  # section, entry, builds
        self.reach: Dict[str, Tuple[List[str], int]] = {}  # NSC file -> (direct SC, all SC count)
        self.sc_on_nsc: Dict[str, List[str]] = {}          # SC file -> NSC it includes
        self.strict = False

    @property
    def errors(self) -> bool:
        return bool(self.missing or self.both or self.not_elf or self.deleted
                    or (self.strict and self.not_built))


def _matches_any(key: str, entries: Sequence[str], excludes: Sequence[str]) -> bool:
    return any(ft.entry_matches(key, e, excludes) for e in entries)


def _entry_exists(entry: str, repo: Path, tree: Sequence[str]) -> bool:
    if entry.endswith('*'):
        return any(t.startswith(entry[:-1]) for t in tree)
    return (Path(repo) / entry.rstrip('/')).exists()


def tree_files(repo: Path) -> List[str]:
    """Repo files as '/' paths: `git ls-files`, else a directory walk."""
    try:
        r = subprocess.run(['git', '-c', 'core.quotePath=false', 'ls-files'],
                           cwd=str(repo), capture_output=True, text=True,
                           encoding='utf-8', check=False)
        if r.returncode == 0 and r.stdout.strip():
            return [ln for ln in r.stdout.splitlines() if ln]
    except OSError:
        pass
    out: List[str] = []
    for dp, dns, fns in os.walk(str(repo)):
        dns[:] = [d for d in dns if d != '.git']
        for fn in fns:
            out.append(os.path.relpath(os.path.join(dp, fn), str(repo)).replace('\\', '/'))
    return out


def analyze(repo: Path, graphs: Sequence[BuildGraph],
            sections: Dict[str, List[str]], tree: Sequence[str],
            strict: bool = False) -> Report:
    rep = Report()
    rep.strict = strict
    ex = sections.get(ft.EXCLUDE_KEY, [])
    ex_cmp = [e[1:].strip() if e.startswith('!') else e for e in ex]
    ex_cmp = [_k(e) for e in ex_cmp if e]
    inc = cep._includes
    elf = [_k(e) for e in inc(sections.get('elf', []))]
    exempt = [_k(e) for e in inc(sections.get('elf-exempt', []))]
    sc = [_k(e) for e in inc(sections.get(SC, []))]
    nsc = [_k(e) for e in inc(sections.get(NSC, []))]

    def cls(f: str) -> Tuple[bool, bool]:
        return _matches_any(f, sc, ex_cmp), _matches_any(f, nsc, ex_cmp)

    used_by: Dict[str, Set[str]] = {}
    for g in graphs:
        for f in g.used:
            used_by.setdefault(f, set()).add(g.name)
        n_sc = n_nsc = n_none = 0
        for tu in g.linked_tus:
            a, b = cls(tu)
            if a and not b:
                n_sc += 1
            elif b and not a:
                n_nsc += 1
            else:
                n_none += 1
        rep.link[g.name] = {'linked_tus': len(g.linked_tus), 'unlinked_tus': len(g.unlinked_tus),
                            'headers': len(g.headers), 'used': len(g.used),
                            'tu_sc': n_sc, 'tu_nsc': n_nsc, 'tu_other': n_none}

    # 1. Compiled or used file against [elf] and the two class sections.
    for f, builds in sorted(used_by.items()):
        if _matches_any(f, elf, ex_cmp):
            a, b = cls(f)
            if a and b:
                rep.both[f] = builds
            elif not (a or b):
                rep.missing[f] = builds
        elif not _matches_any(f, exempt, ex_cmp):
            rep.not_elf[f] = builds

    # 2. Listed entry against the files the builds used.
    all_builds = {g.name for g in graphs}
    for section, entries in ((SC, sections.get(SC, [])), (NSC, sections.get(NSC, []))):
        for entry in inc(entries):
            ek = _k(entry)
            hit: Set[str] = set()
            for f, builds in used_by.items():
                if ft.entry_matches(f, ek, ex_cmp):
                    hit |= builds
            if not hit:
                if _entry_exists(entry, repo, tree):
                    rep.not_built.append((section, entry))
                else:
                    rep.deleted.append((section, entry))
            elif hit != all_builds and len(all_builds) > 1:
                rep.partial.append((section, entry, sorted(hit)))

    # 3. Include reach. Edges of all builds are merged.
    edges: Dict[str, Set[str]] = {}
    for g in graphs:
        for f, ts in g.edges.items():
            edges.setdefault(f, set()).update(ts)
    cache: Dict[str, Tuple[bool, bool]] = {}

    def only(f: str) -> str:
        if f not in cache:
            cache[f] = cls(f)
        a, b = cache[f]
        return 'sc' if a and not b else 'nsc' if b and not a else 'other'

    for f in sorted(edges):
        kind = only(f)
        if kind == 'nsc':
            direct = sorted(t for t in edges[f] if only(t) == 'sc')
            seen: Set[str] = {f}
            q = deque([f])
            reached: Set[str] = set()
            while q:
                cur = q.popleft()
                for t in edges.get(cur, ()):
                    if t in seen:
                        continue
                    seen.add(t)
                    if only(t) == 'sc':
                        reached.add(t)
                    q.append(t)
            if reached:
                rep.reach[f] = (direct, len(reached))
        elif kind == 'sc':
            down = sorted(t for t in edges[f] if only(t) == 'nsc')
            if down:
                rep.sc_on_nsc[f] = down
    return rep


def _display(rel: str, canon: Dict[str, str]) -> str:
    return canon.get(rel, rel)


def format_report(rep: Report, canon: Optional[Dict[str, str]] = None,
                  review_limit: int = 0) -> str:
    canon = canon or {}
    d = lambda p: _display(p, canon)  # noqa: E731
    lines: List[str] = ['scf_graph: link graph (rocketchip.elf), by build:']
    for name, c in rep.link.items():
        lines.append(f'  {name:<28} linked TUs {c["linked_tus"]:>4} (safety-critical '
                     f'{c["tu_sc"]}, not {c["tu_nsc"]}, other {c["tu_other"]})  '
                     f'headers {c["headers"]:>4}  not linked {c["unlinked_tus"]}  '
                     f'used {c["used"]}')
    lines.append('  Every linked TU shares one memory domain '
                 '(standards/SAFETY_CRITICAL_FILES.md, "Known limit").')
    for f in sorted(rep.missing):
        lines.append(f'  MISSING FROM LIST: {d(f)}   (used by {", ".join(sorted(rep.missing[f]))}). '
                     f'Add it to [{SC}] or [{NSC}].')
    for f in sorted(rep.both):
        lines.append(f'  IN BOTH SECTIONS: {d(f)}   (used by {", ".join(sorted(rep.both[f]))}). '
                     f'Remove it from one.')
    for f in sorted(rep.not_elf):
        lines.append(f'  NOT IN [elf]: {d(f)}   (used by {", ".join(sorted(rep.not_elf[f]))})')
    for section, entry in rep.deleted:
        lines.append(f'  STALE (DELETED): [{section}] {entry}   (no such path in the tree)')
    for section, entry in rep.not_built:
        lines.append(f'  STALE (NOT BUILT): [{section}] {entry}   (in the tree; no build used it)')
    for section, entry, builds in rep.partial:
        lines.append(f'  INFO (SOME BUILDS ONLY): [{section}] {entry}   (used by {", ".join(builds)})')
    items = sorted(rep.reach.items())
    lines.append(f'  REVIEW: {len(items)} [{NSC}] file(s) reach a safety-critical file '
                 f'through #include (direct includes shown, then the transitive count):')
    for f, (direct, n) in items[:review_limit or None]:
        lines.append(f'    {d(f)} -> {n} safety-critical'
                     + (f'; direct: {", ".join(d(t) for t in direct)}' if direct else ''))
    sc_items = sorted(rep.sc_on_nsc.items())
    lines.append(f'  REVIEW: {len(sc_items)} safety-critical file(s) include a [{NSC}] file:')
    for f, down in sc_items[:review_limit or None]:
        lines.append(f'    {d(f)} -> {", ".join(d(t) for t in down)}')
    lines.append(f'  Totals: missing {len(rep.missing)}, both {len(rep.both)}, '
                 f'not in [elf] {len(rep.not_elf)}, stale deleted {len(rep.deleted)}, '
                 f'stale not built {len(rep.not_built)}, some-builds-only {len(rep.partial)}, '
                 f'review reach {len(rep.reach)}, review sc-on-nsc {len(rep.sc_on_nsc)}')
    return '\n'.join(lines)


def to_json(graphs: Sequence[BuildGraph], rep: Report) -> Dict[str, object]:
    return {
        'builds': {g.name: {
            'linked_tus': sorted(g.linked_tus), 'unlinked_tus': sorted(g.unlinked_tus),
            'headers': sorted(g.headers), 'used': sorted(g.used),
            'edges': {f: sorted(t) for f, t in sorted(g.edges.items())},
            'counts': g.counts} for g in graphs},
        'missing_from_list': {f: sorted(b) for f, b in sorted(rep.missing.items())},
        'in_both_sections': {f: sorted(b) for f, b in sorted(rep.both.items())},
        'not_in_elf': {f: sorted(b) for f, b in sorted(rep.not_elf.items())},
        'stale_deleted': [list(x) for x in rep.deleted],
        'stale_not_built': [list(x) for x in rep.not_built],
        'some_builds_only': [[s, e, b] for s, e, b in rep.partial],
        'review_reach': {f: {'direct': d, 'safety_critical_reached': n}
                         for f, (d, n) in sorted(rep.reach.items())},
        'review_sc_includes_nsc': {f: t for f, t in sorted(rep.sc_on_nsc.items())},
    }


def run(repo: Path, bdirs: Iterable[Path],
        query: Callable[[Path], Dict[str, object]] = query_graph,
        strict: bool = False,
        tree: Optional[Sequence[str]] = None) -> Tuple[List[BuildGraph], Report, Dict[str, str]]:
    sections = ft.load(repo)
    if SC not in sections and NSC not in sections:
        raise GraphError(f'{ft.LIST_REL} has neither [{SC}] nor [{NSC}]. Fail closed.')
    tree = list(tree) if tree is not None else tree_files(repo)
    graphs: List[BuildGraph] = []
    texts: Dict[str, str] = {}
    for bdir in bdirs:
        graphs.append(build_graph(repo, bdir, query(bdir), text_cache=texts))
    rep = analyze(repo, graphs, sections, tree, strict=strict)
    canon = {_k(t): t for t in tree} if _NT else {}
    return graphs, rep, canon


def main(argv: List[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n', 1)[0])
    ap.add_argument('builds', nargs='*', help='build dirs (default: the four flight builds)')
    ap.add_argument('--json', metavar='PATH', help='write the graphs and findings as JSON')
    ap.add_argument('--strict', action='store_true',
                    help='a listed entry that no build used is an error')
    ap.add_argument('--review-limit', type=int, default=0, metavar='N',
                    help='print at most N REVIEW lines per kind (0 = all)')
    args = ap.parse_args(argv[1:])
    repo = Path(subprocess.run(['git', 'rev-parse', '--show-toplevel'],
                               capture_output=True, text=True).stdout.strip() or '.')
    names = args.builds or list(DEFAULT_BUILDS)
    bdirs = [Path(a) if os.path.isabs(a) else repo / a for a in names]
    try:
        graphs, rep, canon = run(repo, bdirs, strict=args.strict)
    except (GraphError, ft.FirmwareTreeError, ValueError) as exc:
        print(f'scf_graph: ERROR: {exc}')
        return 1
    print(format_report(rep, canon, args.review_limit))
    if args.json:
        Path(args.json).write_text(json.dumps(to_json(graphs, rep), indent=1) + '\n',
                                   encoding='utf-8', newline='\n')
        print(f'scf_graph: wrote {args.json}')
    if rep.errors:
        print('scf_graph: FAIL. Fix scripts/ci/firmware_paths.txt as the lines above say\n'
              '  (a classification change needs review: standards/SAFETY_CRITICAL_FILES.md).')
        return 1
    print('scf_graph: OK (no ERROR; read the STALE, INFO and REVIEW lines)')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
