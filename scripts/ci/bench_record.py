#!/usr/bin/env python3
"""The rc-bench PASS record: who may write it and what it must say.

UNTESTED ON HARDWARE. Draft 2026-11-30 (Nathan: no commit message or person
claims a bench by hand; the bench scripts write the record).

A record is a git note on refs/notes/rc-bench, attached to the bench key
blob of scripts/firmware_tree.py (bench_key: tools + presets + [elf] +
[gate] listing). Only two writers exist:

  * scripts/radio_link_bench.py, after a full radio run passes (every step
    of RADIO_FULL_STEPS, no --include-125), when the gate gives it
    --record-key. The gate gives the key for the TIP of a push only.
  * scripts/ci/pre_push_gate.py, for a push with no radio path, after both
    role benches pass on the tip.

Nothing else writes the note. A partial pass (for example 8/12), a manual
sweep, or a bisect bench of a commit that is not the tip writes nothing.

Record lines added in rev 3 (PRELIMINARY, under testing until the pre-FSK
plan item 3 pushes are done and Nathan marks them active): the image hash
of each board checked against the gate build, the partner board, the reset
method, a rig version string, station RSSI and SNR for each radio check,
and "not measured" for vehicle RSSI and SNR and for the supply voltage.
"""
from __future__ import annotations

import re
import subprocess
from pathlib import Path
from typing import List, Mapping, Optional

NOTES_REF = 'refs/notes/rc-bench'
NOTE_FORMAT = 'rc-bench v2'
# Steps of a full radio_link_bench.py run without --include-125
# (STEP lines: open-ports .. power-2dBm-after-hop). A different count is
# not a full run, so it writes no record.
RADIO_FULL_STEPS = 12
RADIO_ROLE = 'radio-link'
RADIO_PASS = f'{RADIO_FULL_STEPS}/{RADIO_FULL_STEPS} PASS'
# Reset method (rev 3 record lines, PRELIMINARY). The radio bench resets
# the MCU of both boards itself (--mcu-reset). The role benches reset
# nothing: the boards run from their last flash or power-up.
MCU_RESET_LINE = ('reset: picotool reboot -f --ser on both boards by the radio '
                  'bench (--mcu-reset), each reset verified; MCU only, the '
                  'sensors and the radio stay powered; not a power cycle')
NO_RESET_LINE = ('reset: none by the bench scripts; the boards run from their '
                 'last flash or power-up (the time of that boot is not recorded)')
RIG_ENV = 'RC_RIG_VERSION'
# Values the bench does not measure. Each note says so by name.
SUPPLY_LINE = 'supply_voltage: not measured'
VEHICLE_RF_LINE = ('vehicle_rssi_snr: not measured (no vehicle-side reading in '
                   'the bench; needs a firmware or bench script change)')
STATION_RF_NO_RADIO_LINE = ('station_rssi_snr: not measured (no radio bench in '
                            'this push)')
# Station dashboard status line, e.g. "RSSI: -62 dBm  SNR: 10 dB".
RSSI_RE = re.compile(r'RSSI:\s*(-?\d+)\s*dBm', re.I)
SNR_RE = re.compile(r'SNR:\s*(-?\d+(?:\.\d+)?)\s*dB', re.I)


def rig_line(env: Mapping[str, str]) -> str:
    """rig: <RC_RIG_VERSION>, set by the operator on the bench PC. The gate
    does not check that the string matches the rig on the desk."""
    v = (env.get(RIG_ENV) or '').strip()
    return (f'rig: {v} (from {RIG_ENV}; not checked against the desk)' if v
            else f'rig: not set ({RIG_ENV} is empty on the bench PC)')


def last_rssi_snr(text: str) -> Optional[str]:
    """'-62 dBm / 10 dB' from the last RSSI and SNR in ``text``, or None
    when either one is missing."""
    r = RSSI_RE.findall(text)
    s = SNR_RE.findall(text)
    return f'{r[-1]} dBm / {s[-1]} dB' if r and s else None


def same_image(a: Optional[str], b: Optional[str]) -> bool:
    """Two flight-<hash> values name the same build: one is a prefix of
    the other and the shorter has at least 7 hex digits."""
    if not a or not b:
        return False
    a, b = a.lower(), b.lower()
    return min(len(a), len(b)) >= 7 and (a.startswith(b) or b.startswith(a))


def radio_full_pass(passed: int, total: int, include_125: bool) -> bool:
    """True only for a full 12/12 run (no --include-125, no missing step)."""
    return (not include_125 and total == RADIO_FULL_STEPS
            and passed == RADIO_FULL_STEPS)


def radio_line_ok(note: str) -> bool:
    """The note holds the full radio pass line written by the radio bench."""
    return re.search(rf'^{RADIO_ROLE}: {re.escape(RADIO_PASS)}\b', note,
                     re.MULTILINE) is not None


def radio_record_lines(base: List[str], extra: Optional[List[str]] = None
                       ) -> List[str]:
    """The record the radio bench writes: the gate's base lines (role bench
    results, boards, tools, rig), then the radio result, the reset line and
    the radio bench's own lines (image check on both boards, station RSSI
    and SNR for each check, vehicle RSSI and SNR not measured)."""
    return [*base, f'{RADIO_ROLE}: {RADIO_PASS}', MCU_RESET_LINE, *(extra or [])]


def write_note(repo: Path, key: str, lines: List[str]) -> None:
    """git notes --ref rc-bench add -f -F - <key>. Raises RuntimeError."""
    r = subprocess.run(['git', 'notes', '--ref', NOTES_REF, 'add', '-f',
                        '-F', '-', key], cwd=str(repo),
                       input='\n'.join(lines) + '\n', capture_output=True,
                       text=True, encoding='utf-8')
    if r.returncode != 0:
        raise RuntimeError(f'git notes add failed: {r.stderr.strip()}')


def read_note(repo: Path, key: str) -> Optional[str]:
    r = subprocess.run(['git', 'notes', '--ref', NOTES_REF, 'show', key],
                       cwd=str(repo), capture_output=True, text=True)
    return r.stdout if r.returncode == 0 else None
