#!/usr/bin/env python3
"""Shared helpers for RocketChip host-side test scripts.

Council-reviewed 2026-04-27 (ArduPilot Core Contributor, Retired NASA/JPL
Avionics Lead, Embedded Systems Professor, Senior Aerospace Student).
Origin: 2026-04-27 incident triage --- station_bench_sim was sending
station-only key sequences (notably 'x', which is Erase-Flights confirm
on vehicle main menu) to vehicle firmware because of a stale fallback in
its auto-detect path. The lesson generalised: tests written against a
single board/configuration silently rot as the project grows multi-tier.

This module is the foundation for closing the rot. It provides:

- start_watchdog(deadline_s, label)
    Daemon thread that calls os._exit(2) at deadline. Bypasses Python
    finalizers (intentional --- we are already wedged) and is the only
    reliable escape from a hung serial.Serial() open in C library code
    on Windows USB CDC.

- Banner (frozen dataclass) + Role + Build (enums)
    Immutable classification of what firmware a serial port has on it,
    parsed from the boot banner / help text content. NEVER from VID/PID
    alone --- both vehicle and station expose VID 0x2E8A PID 0x0009.

- classify_banner(text) -> Banner
    Pure function: text in, classification out. Handles vehicle, station,
    bench/flight, version capture, board name extraction.

- peek_banner(port_name, ...) -> Banner
    Thread-bounded open + brief read. PermissionError or held-port can
    no longer block. Returns Banner with role=UNKNOWN if classification
    fails for any reason.

- find_target_port(target, override, verbose) -> (port, banner) or (None, reason)
    Strict, classifier-based port detection. NO fallback to "first
    candidate." If no port matches the requested target, returns
    (None, reason) so the caller can exit with code 2 (skip).

- @rc_test(target=..., watchdog_s=...)
    Decorator that:
      * stashes the declared target on the function for introspection
      * starts a watchdog (if watchdog_s given)
      * enforces the 0/1/2 exit-code contract
      * wraps uncaught exceptions to exit 1 with stderr summary
      * treats KeyboardInterrupt as exit 2 (skip --- user-initiated)

The decorator is metadata + wrapper; it does NOT take over arg parsing
or port opening. Scripts keep their existing main() shape and call
find_target_port + open_classified_port themselves. This is the lightest-
touch refactor that still gives us a uniform contract.

Exit-code contract (council-enforced, identical across all scripts):
    0 = pass / success
    1 = real test failure (block in CI)
    2 = environment skip (no target present, wrong build, watchdog
        fired, user interrupt) --- pre-commit hooks treat as SKIP

Usage:
    from _rc_test_common import (
        rc_test, find_target_port, open_classified_port,
        TARGET_VEHICLE_ANY,
    )

    @rc_test(target=TARGET_VEHICLE_ANY, watchdog_s=120)
    def main():
        parser = argparse.ArgumentParser(...)
        # ... script-specific args ...
        args = parser.parse_args()

        port, banner = find_target_port(TARGET_VEHICLE_ANY, override=args.port)
        if port is None:
            print(f'INFO: skipping --- {banner}')
            return 2

        with open_classified_port(port, target=TARGET_VEHICLE_ANY) as ser:
            # ... run tests ...
            return 0

    if __name__ == '__main__':
        main()
"""

from __future__ import annotations

import enum
import hashlib
import json
import os
import re
import subprocess
import sys
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Iterator, Optional, Tuple

import serial
import serial.tools.list_ports

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)
import firmware_tree  # noqa: E402  (scripts/firmware_tree.py)
if os.path.join(_THIS_DIR, 'ci') not in sys.path:
    sys.path.insert(0, os.path.join(_THIS_DIR, 'ci'))
import board_config  # noqa: E402  (scripts/ci/board_config.py)


# ============================================================================
# Constants
# ============================================================================

# 2E8A:0009 is the VID:PID our firmware's USB descriptor sets (pico-sdk
# stdio_usb descriptor, pico_enable_stdio_usb in CMakeLists.txt). Keep the
# filter; roles come from board_config, never from this ID.
ROCKETCHIP_USB_VID = 0x2E8A
ROCKETCHIP_USB_PID = 0x0009

# Banner content tokens used for role classification. All comparisons are
# done lowercase. Keep these aligned with the firmware banners printed by:
#   - src/cli/rc_os_commands.cpp (vehicle boot banner, preflight)
#   - src/cli/rc_os.cpp (vehicle main-menu help, [main]/[debug]/[cal]/[flight])
#   - src/active_objects/ao_rcos.cpp:enter_cli_menu (station kMenu banner)
#   - src/cli/rc_os_dashboard.cpp (station kAnsi dashboard frame text)
_STATION_TOKENS = ('ground station', 'fruit jam', 'station rx')
_VEHICLE_TOKENS = (
    'profile: rocket', 'erase all',
    'h-help  p-preflight  c-calibration  f-flight',
    # Post-open re-classify sends h after draining the boot banner
    # (Profile: Rocket already consumed). Live leftover on 0.16.3-dev
    # (2026-08-28, COM5): multi-line help, not the compact one-liner.
    'h  help',
    'x  erase flights',
    # Table-driven console (grok/rcos-rework): generated help lines.
    'c  calibration',
    'inject launch',
)

# Mode-distinguishing tokens. Station boots in kAnsi (dashboard) and only
# enters kMenu via 'x'; vehicle boots straight into kMenu. Dashboard tokens
# are unique frame fragments that don't appear in any kMenu output.
_KMENU_TOKENS = ('[main]', '[debug]', '[cal]', '[flight]', '--- help ---')
_DASHBOARD_TOKENS = (
    '=== rocketchip ground station ===',  # full dashboard header
    "'m' mode cycle  'x' menu",           # dashboard footer
    'waiting for vehicle packets',         # dashboard "no telem" state
)

# Build tag suffix on the boot banner:
#   "RocketChip <version-string> flight-<sha>"  (standards/VERSIONING.md)
#   Also accepts the pre-2026-08-26 form with a v prefix and RCOS field.
# Post-R-26 (2026-05-15) `kBuildConfig` is hardcoded "flight" — the historical
# dev-/bench- suffixes can no longer be emitted by any firmware build.
_RE_BUILD_TAG = re.compile(r'\bflight-([0-9a-f]{6,12})\b')
_RE_VERSION = re.compile(r'rocketchip\s+v?(\d+\.\d+\.\d+(?:-[0-9A-Za-z.]+)?)')
_RE_BOARD = re.compile(r'board:\s*([^\n\r]+)')


# ============================================================================
# Watchdog
# ============================================================================

def start_watchdog(deadline_s: float, label: str = 'rc_test') -> threading.Thread:
    """Start a daemon thread that hard-kills the process at deadline.

    Uses os._exit(2) intentionally --- bypasses Python finalizers because
    we are typically already wedged in a serial.Serial() C call when the
    watchdog fires. The 2 exit code matches the project-wide "skip / could
    not run" semantics.

    Returns the thread so callers can introspect (rare) but normally just
    fire-and-forget.
    """
    def _bark() -> None:
        time.sleep(deadline_s)
        sys.stderr.write(
            f'\n[WATCHDOG] {label} exceeded --max-runtime '
            f'{deadline_s:.0f}s wall-clock; force-exiting (code 2)\n')
        sys.stderr.flush()
        os._exit(2)

    t = threading.Thread(target=_bark, daemon=True, name=f'watchdog-{label}')
    t.start()
    return t


# ============================================================================
# Target classification
# ============================================================================

class Role(enum.Enum):
    VEHICLE = 'vehicle'
    STATION = 'station'
    EITHER  = 'either'    # rare --- only Stage T multi-port runners use this
    UNKNOWN = 'unknown'


class Build(enum.Enum):
    # Post-R-26 (2026-05-15) firmware only emits `flight-<sha>` on the boot
    # banner. FLIGHT is the only meaningful value; ANY skips the build check
    # entirely; UNKNOWN means the regex didn't match (e.g. station dashboard
    # banner has no build tag, garbled banner, etc.).
    FLIGHT  = 'flight'
    ANY     = 'any'
    UNKNOWN = 'unknown'


@dataclass(frozen=True)
class Target:
    """What firmware configuration a host script requires.

    Frozen so a Target value can never be mutated mid-test --- a script's
    declared target is immutable contract.
    """
    role: Role
    build: Build = Build.ANY

    def __str__(self) -> str:
        if self.build is Build.ANY:
            return f'{self.role.value}-any'
        return f'{self.role.value}-{self.build.value}'

    def matches(self, banner: 'Banner') -> bool:
        """Does the firmware described by `banner` satisfy this target?

        EITHER means "vehicle OR station", NOT "anything goes" --- an
        unknown / unclassified banner is rejected even by EITHER. The
        only way through with role=UNKNOWN is to never have classification
        gating in the first place, which is not what callers want.
        """
        if banner.role is Role.UNKNOWN:
            return False
        if self.role is Role.EITHER:
            # Accept any *known* role.
            pass
        elif banner.role is not self.role:
            return False
        if self.build is Build.ANY:
            return True
        if banner.build is Build.UNKNOWN:
            # Banner didn't expose a build tag (typical for station
            # dashboard, garbled boot output, etc.). Permissive on UNKNOWN
            # — let the script try, it'll fail at runtime if the firmware
            # actually doesn't match.
            return True
        return banner.build is self.build


# Convenience constants --- the targets we actually use.
TARGET_VEHICLE_ANY    = Target(Role.VEHICLE, Build.ANY)
TARGET_VEHICLE_FLIGHT = Target(Role.VEHICLE, Build.FLIGHT)
TARGET_STATION_ANY    = Target(Role.STATION, Build.ANY)
TARGET_STATION_FLIGHT = Target(Role.STATION, Build.FLIGHT)
TARGET_EITHER_ANY     = Target(Role.EITHER,  Build.ANY)


# =============================================================================
# Station state hygiene helper (added 2026-05-27 during WSL pivot baseline)
#
# When the "default dashboard functionality" was added, station firmware now
# boots into (or can legitimately be in) kmenu state after flashes, reboots,
# or prior 'x' navigation. The bench script's early safety guard (post-open
# re-classify) was written when station always presented dashboard on first
# open, and it treats kmenu as "vehicle (kmenu)" even on known station hardware.
#
# This helper is called early for station targets to drive the board into the
# dashboard state the existing classification + tests expect, without weakening
# the safety rule that we must never send station-only keys (especially 'x' =
# Erase-Flights) to a vehicle.
# =============================================================================

def ensure_station_in_dashboard_state(ser: serial.Serial, max_attempts: int = 5) -> bool:
    """Drive a station board from kmenu (if present) back to a clean dashboard state.

    Returns True if we end up seeing dashboard tokens, False on timeout.
    This is the "ensure good state" step for station_bench_sim.py.
    """
    for attempt in range(max_attempts):
        ser.reset_input_buffer()
        time.sleep(0.6)
        data = ser.read(12000).decode('utf-8', errors='replace')

        if any(tok in data.lower() for tok in _DASHBOARD_TOKENS):
            return True

        if any(tok in data.lower() for tok in _KMENU_TOKENS):
            # 'x' from kmenu on station should return us toward dashboard
            # (or at worst cycle safely). This is the same key used in the
            # navigation helpers, just applied here early for classification.
            ser.write(b'x')
            time.sleep(1.4)
            continue

        # Unclear state after flash/reboot — send 'x' as a safe probe
        ser.write(b'x')
        time.sleep(1.2)

    # Final read — best effort
    ser.reset_input_buffer()
    time.sleep(0.4)
    data = ser.read(8000).decode('utf-8', errors='replace')
    return any(tok in data.lower() for tok in _DASHBOARD_TOKENS)


class Mode(enum.Enum):
    """Active CLI mode of the firmware at the time we peeked.

    Vehicle boots in kMenu and never enters a dashboard.
    Station boots in kAnsi (dashboard) and enters kMenu via 'x'.
    The kMavlink / kCsv station modes are dashboard-equivalent for
    keystroke handling (most keys ignored).
    """
    KMENU      = 'kmenu'       # CLI prompt visible ([main] / [debug] / [cal] / [flight])
    DASHBOARD  = 'dashboard'   # station kAnsi --- only 'x', 'a', 'D', 'm' accepted
    UNKNOWN    = 'unknown'


@dataclass(frozen=True)
class Banner:
    """Immutable firmware classification from a banner peek.

    `raw` is the lowercase text we classified from --- kept for diagnostics
    so callers don't have to re-read the port to print useful errors.

    `mode` is the active CLI mode the firmware was in when we peeked.
    Critical for scripts that intend to send CLI keys: a station fresh
    out of boot is in DASHBOARD and must be transitioned to KMENU via
    enter_cli_menu(ser) before any CLI command will be honored.
    """
    role: Role
    build: Build
    version: Optional[str]    # e.g. "0.16.3-dev"
    board: Optional[str]      # e.g. "Adafruit Feather RP2350 HSTX"
    git_hash: Optional[str] = None  # banner flight-<sha> (standards/VERSIONING.md)
    mode: Mode = Mode.UNKNOWN
    raw: str = ''

    def is_vehicle(self) -> bool: return self.role is Role.VEHICLE
    def is_station(self) -> bool: return self.role is Role.STATION
    def is_known(self) -> bool:   return self.role is not Role.UNKNOWN
    def in_dashboard(self) -> bool: return self.mode is Mode.DASHBOARD
    def in_kmenu(self) -> bool: return self.mode is Mode.KMENU

    def short_summary(self) -> str:
        """One-line description suitable for INFO/ERROR messages."""
        if not self.is_known():
            return 'unknown firmware'
        parts = [self.role.value]
        if self.build is not Build.UNKNOWN and self.build is not Build.ANY:
            parts.append(self.build.value)
        if self.version is not None:
            parts.append(f'v{self.version}')
        if self.git_hash is not None:
            parts.append(self.git_hash)
        if self.mode is not Mode.UNKNOWN:
            parts.append(f'({self.mode.value})')
        return ' '.join(parts)


def classify_banner(text: str) -> Banner:
    """Pure classifier: banner text -> Banner. Never raises.

    Detects role (vehicle/station/unknown), build type (bench/flight),
    version, board, and active CLI mode (kmenu/dashboard/unknown).
    """
    t = (text or '').lower()

    role = Role.UNKNOWN
    if any(tok in t for tok in _STATION_TOKENS):
        role = Role.STATION
    elif any(tok in t for tok in _VEHICLE_TOKENS):
        role = Role.VEHICLE

    build = Build.UNKNOWN
    git_hash: Optional[str] = None
    m_build = _RE_BUILD_TAG.search(t)
    if m_build is not None:
        build = Build.FLIGHT
        git_hash = m_build.group(1)

    version: Optional[str] = None
    m_ver = _RE_VERSION.search(t)
    if m_ver is not None:
        version = m_ver.group(1)

    board: Optional[str] = None
    m_brd = _RE_BOARD.search(t)
    if m_brd is not None:
        board = m_brd.group(1).strip()

    # Mode detection. Dashboard markers are checked first because a
    # dashboard frame can also contain residual kMenu text from history
    # buffers; if we see active dashboard markers, prefer that
    # classification --- the firmware will not honor CLI keys until we
    # exit dashboard.
    mode = Mode.UNKNOWN
    if any(tok in t for tok in _DASHBOARD_TOKENS):
        mode = Mode.DASHBOARD
    elif any(tok in t for tok in _KMENU_TOKENS):
        mode = Mode.KMENU

    return Banner(role=role, build=build, version=version, board=board,
                  git_hash=git_hash, mode=mode, raw=t)


def passive_dump_needs_help(banner: Banner) -> bool:
    """True if peek_banner should send 'h' (passive dump did not classify a role)."""
    return not banner.is_known()


# ============================================================================
# Port probing
# ============================================================================

def open_cdc_hold_dtr(port_name: str, baud: int = 115200,
                      timeout: float = 0.1,
                      dtr_low_s: float = 0.0) -> serial.Serial:
    """Open TinyUSB CDC without the pyserial DTR-high pulse.

    FLASHING.md rule 5: default Serial() USB-resets Core 0 into bootrom
    so post-open re-classify sees unknown firmware. DTR low at open, then
    SETDTR so tud_cdc_connected() is true.

    dtr_low_s > 0: hold DTR low that long after open before raising it, so
    the firmware sees DTR drop and rise again (a fresh connect). The CLI
    banner keys on the DTR level, polled: src/cli/rc_os.cpp:80-85
    cli_terminal_connected() = tud_cdc_connected(); a DTR-low poll resets
    g_wasConnected (rc_os.cpp:409-413), and the banner prints
    kUsbSettlePolls (5) polls after DTR is seen high again (rc_os.cpp:31,
    291-308). A close/reopen faster than one poll is never seen as a
    disconnect, so no banner.
    """
    ser = serial.Serial()
    ser.port = port_name
    ser.baudrate = baud
    ser.timeout = timeout
    ser.write_timeout = 1.0
    ser.dsrdtr = False
    ser.rtscts = False
    ser.dtr = False
    ser.rts = False
    ser.open()
    if dtr_low_s > 0:
        ser.dtr = False
        time.sleep(dtr_low_s)
    ser.dtr = True
    time.sleep(0.5)
    return ser


def peek_banner(port_name: str,
                peek_timeout: float = 2.0,
                open_timeout: float = 3.0,
                retries: int = 2,
                retry_delay: float = 0.6) -> Banner:
    """Briefly open `port_name`, read whatever banner is available, classify.

    Uses thread-with-join-timeout because serial.Serial() can block in C
    library code on Windows USB CDC if the port is held by another
    process or the device is wedged. Python's own timeout parameter
    applies only to reads, not to the open itself.

    Retries once by default --- on Windows, calling peek_banner twice
    back-to-back on the same port hits a USB CDC release race where the
    second open returns PermissionError because the OS has not yet
    finished closing the previous handle. A short retry_delay between
    attempts is sufficient to clear it. On retry attempts (`attempt >= 1`),
    pulse DTR low briefly (`dtr_low_s=0.15`) so firmware (`ao_rcos.cpp`)
    sees a fresh connect edge and emits its boot/connect banner.

    Returns Banner with role=UNKNOWN on persistent failure (port held,
    no response, classification fails). Never raises.

    Strategy: read passively first. Send 'h' only if the dump did not
    classify a role (passive_dump_needs_help). Dump length is not the
    proxy — a HEALTH ring dump can be long and still UNKNOWN.
    """
    text = ''
    for attempt in range(retries):
        result: list[str] = ['']
        opened = threading.Event()
        dtr_low = 0.15 if attempt >= 1 else 0.0

        def _go() -> None:
            s = None
            try:
                s = open_cdc_hold_dtr(port_name, baud=115200,
                                      timeout=0.3, dtr_low_s=dtr_low)
                opened.set()
                time.sleep(0.5)
                data = s.read(8000)
                text_so_far = data.decode('utf-8', errors='replace')
                result[0] = text_so_far
                if passive_dump_needs_help(classify_banner(text_so_far)):
                    s.write(b'h')
                    s.flush()
                    time.sleep(peek_timeout)
                    text_so_far += s.read(8000).decode('utf-8',
                                                       errors='replace')
                    result[0] = text_so_far
            except (serial.SerialException, OSError, PermissionError):
                pass
            finally:
                if s is not None:
                    try:
                        s.dtr = False
                    except Exception:
                        pass
                    try:
                        s.close()
                    except Exception:
                        pass

        t = threading.Thread(target=_go, daemon=True,
                             name=f'peek-{port_name}-{attempt}')
        t.start()
        if opened.wait(timeout=open_timeout):
            t.join(timeout=peek_timeout + 2.5)
        text = result[0]
        if text:
            break
        if t.is_alive():
            t.join(timeout=1.0)
        if attempt < retries - 1:
            time.sleep(retry_delay)
    return classify_banner(text)


def _candidate_ports() -> list[str]:
    """All USB CDC ports matching RocketChip VID:PID."""
    return [
        info.device for info in serial.tools.list_ports.comports()
        if info.vid == ROCKETCHIP_USB_VID and info.pid == ROCKETCHIP_USB_PID
    ]


def find_target_port(target: Target,
                     override: Optional[str] = None,
                     verbose: bool = False) -> Tuple[Optional[str], object]:
    """Locate a serial port whose firmware satisfies `target`.

    Returns (port_name, banner) on success, or (None, reason_string) on
    failure. NEVER falls back to a non-matching port --- the caller is
    expected to exit with code 2 (skip) when target is not present.

    `override` (e.g. from argparse --port) is honored but still
    classified. A user-specified port that's the wrong target is refused
    with the same exit-2 semantics --- "manual override doesn't bypass
    safety" is policy.
    """
    if override is not None:
        banner = peek_banner(override)
        if not banner.is_known():
            if verbose:
                print(f'  --port {override}: unknown firmware')
            return None, f'--port {override} returned no recognisable banner'
        if not target.matches(banner):
            if verbose:
                print(f'  --port {override}: {banner.short_summary()} '
                      f'(needed {target})')
            return None, (f'--port {override} is {banner.short_summary()}, '
                          f'not {target}')
        return override, banner

    candidates = _candidate_ports()
    if verbose:
        print(f'  candidates (VID 0x{ROCKETCHIP_USB_VID:04X} PID '
              f'0x{ROCKETCHIP_USB_PID:04X}): {candidates}')
    if not candidates:
        return None, 'no RocketChip USB CDC ports plugged in'

    # First pass: exact match.
    seen: list[Tuple[str, Banner]] = []
    for port in candidates:
        banner = peek_banner(port)
        seen.append((port, banner))
        if verbose:
            print(f'  {port}: {banner.short_summary()}')
        if target.matches(banner) and banner.is_known():
            return port, banner

    # No exact match. Build a useful diagnostic.
    if not any(b.is_known() for _, b in seen):
        return None, f'{len(seen)} candidate(s) but none responded to a banner peek'

    summaries = ', '.join(f'{p}={b.short_summary()}' for p, b in seen)
    return None, f'no port matches {target}: {summaries}'


def board_usb_serial(port_name: str) -> Optional[str]:
    """USB serial number of a CDC port (enumeration only; the port is not
    opened). On RP2350 it comes from the MCU board's flash chip, so it
    follows the MCU board, not the radio board. None when unknown, and
    None for a port that is not a RocketChip board CDC port (VID:PID), so
    the debug probe (PID 0x000C) is never recorded as a board."""
    for info in serial.tools.list_ports.comports():
        if info.device == port_name:
            if (getattr(info, 'vid', None) != ROCKETCHIP_USB_VID
                    or getattr(info, 'pid', None) != ROCKETCHIP_USB_PID):
                return None
            return info.serial_number or None
    return None


def print_board_usb_serial(port_name: str) -> None:
    """Print the line the pre-push gate records in its PASS note
    (scripts/ci/pre_push_gate.py, ``boards:``)."""
    print(f'board_usb_serial: {board_usb_serial(port_name) or "unknown"}')


def find_vehicle_and_station_ports(
    station_override: Optional[str] = None,
    vehicle_override: Optional[str] = None,
    verbose: bool = False,
) -> Tuple[Optional[str], Optional[str], Optional[Banner], Optional[Banner], str]:
    """Resolve two distinct RocketChip USB CDC ports: vehicle + station.

    For Stage T dual-port harnesses. Manual overrides are classified the
    same way as ``find_target_port``; remaining roles are filled by scanning
    unplugged candidates (first station + first vehicle that match).

    Returns ``(vehicle_port, station_port, veh_banner, stn_banner, reason)``.
    On failure all ports and banners are ``None`` and ``reason`` explains why.
    """
    st_p: Optional[str] = None
    st_b: Optional[Banner] = None
    veh_p: Optional[str] = None
    veh_b: Optional[Banner] = None

    if station_override is not None:
        p, br = find_target_port(
            TARGET_STATION_ANY, override=station_override, verbose=verbose)
        if p is None or not isinstance(br, Banner):
            return None, None, None, None, str(br)
        st_p, st_b = p, br

    if vehicle_override is not None:
        p, br = find_target_port(
            TARGET_VEHICLE_ANY, override=vehicle_override, verbose=verbose)
        if p is None or not isinstance(br, Banner):
            return None, None, None, None, str(br)
        veh_p, veh_b = p, br

    if st_p is not None and veh_p is not None and st_p == veh_p:
        return (None, None, None, None,
                'station and vehicle cannot be the same port')

    used = {x for x in (st_p, veh_p) if x is not None}
    for dev in _candidate_ports():
        if dev in used:
            continue
        b = peek_banner(dev)
        if not b.is_known():
            continue
        if st_p is None and TARGET_STATION_ANY.matches(b):
            st_p, st_b = dev, b
            used.add(dev)
            continue
        if veh_p is None and TARGET_VEHICLE_ANY.matches(b):
            veh_p, veh_b = dev, b
            used.add(dev)

    if st_p is None:
        return (None, None, None, None,
                'no station port found (plug station or use --station-port)')
    if veh_p is None:
        return (None, None, None, None,
                'no vehicle port found (plug vehicle or use --vehicle-port)')

    return veh_p, st_p, veh_b, st_b, ''


def enter_cli_menu(ser: serial.Serial,
                   settle_s: float = 1.0,
                   verify: bool = True) -> bool:
    """Transition firmware from kAnsi dashboard -> kMenu CLI.

    Station firmware boots into the kAnsi dashboard, which only honors
    keys 'x' (enter menu), 'a' (ARM-confirm), 'D' (DISARM), 'm' (mode
    cycle). All other keys are ignored. Scripts that intend to send CLI
    commands (q, d, b, p, ...) MUST first send 'x' to enter kMenu.

    On vehicle this is a no-op since vehicle boots in kMenu directly ---
    sending 'x' to vehicle main menu would trigger the Erase-Flights
    confirm prompt, so we ONLY send 'x' if we have evidence we're in a
    dashboard state.

    Strategy:
      1. Drain any pending output, send 'h' to elicit a response.
      2. Classify the response.
         - kmenu -> already there, return True.
         - dashboard -> send 'x', drain, send 'h' again, re-classify.
         - unknown -> last resort: send '\\n' (rejects any erase confirm)
                       then 'h', re-classify.
      3. If verify=True, return True iff final classification is kmenu.

    Returns True on success, False if we couldn't reach kmenu.
    Never raises; safe to call defensively on any opened port.
    """
    def _peek_mode() -> Mode:
        try:
            ser.reset_input_buffer()
        except (serial.SerialException, OSError):
            pass
        try:
            ser.write(b'h')
            ser.flush()
        except (serial.SerialException, OSError):
            return Mode.UNKNOWN
        time.sleep(settle_s)
        try:
            data = ser.read(16000)
        except (serial.SerialException, OSError):
            return Mode.UNKNOWN
        return classify_banner(data.decode('utf-8', errors='replace')).mode

    mode = _peek_mode()
    if mode is Mode.KMENU:
        return True

    if mode is Mode.DASHBOARD:
        try:
            ser.write(b'x')
            ser.flush()
        except (serial.SerialException, OSError):
            return False
        time.sleep(settle_s)
        try:
            ser.read(16000)
        except (serial.SerialException, OSError):
            pass
        return _peek_mode() is Mode.KMENU if verify else True

    # Unknown: defensively reject any pending y/n confirm prompt with '\n'
    # (which is NOT 'yes\n' so any erase prompt rejects), then re-peek.
    try:
        ser.write(b'\n')
        ser.flush()
    except (serial.SerialException, OSError):
        return False
    time.sleep(0.3)
    return _peek_mode() is Mode.KMENU if verify else False


@contextmanager
def open_classified_port(port_name: str,
                         target: Target,
                         baud: int = 115200,
                         timeout: float = 0.1,
                         retries: int = 5,
                         retry_delay: float = 1.5,
                         open_timeout: float = 3.0,
                         post_open_re_classify: bool = True,
                         auto_enter_cli_menu: Optional[bool] = None
                         ) -> Iterator[serial.Serial]:
    """Open a port with retries, re-verify target, optionally enter kMenu.

    Per JPL council guidance: every script that opens a port and sends
    destructive keys should re-classify after `connect()` returns.
    Defaults to ON. Set post_open_re_classify=False only when the script
    will not send any keystrokes that depend on firmware role.

    `auto_enter_cli_menu` controls whether we transition station
    firmware from its default kAnsi dashboard into kMenu before yielding
    the port to the caller. Three values:
      - None (default): enter kMenu iff target is station (because
        station boots in dashboard and most scripts want CLI access).
      - True:  always enter kMenu.
      - False: leave the port in whatever mode it was in after open
        (use this only if the script is itself dashboard-aware, e.g.
        mavlink_validate.py or stage_t_wilson_ci.py which toggle modes).

    On Windows USB CDC, serial.Serial() can hang in C-library code; each
    open attempt is bounded by `open_timeout` via thread-with-join.

    Raises RuntimeError if the port cannot be opened, or
    SystemExit(2) if post-open re-classify reveals the wrong firmware
    (with a clear stderr message).
    """
    last_err: object = None
    ser: Optional[serial.Serial] = None

    for attempt in range(retries):
        result: list[object] = [None]

        def _try_open() -> None:
            try:
                p = open_cdc_hold_dtr(port_name, baud=baud, timeout=timeout)
                time.sleep(1.0)
                p.read(10000)
                time.sleep(0.3)
                p.read(10000)
                result[0] = p
            except (serial.SerialException, OSError, PermissionError) as exc:
                result[0] = exc

        t = threading.Thread(target=_try_open, daemon=True,
                             name=f'open-{port_name}-{attempt}')
        t.start()
        t.join(timeout=open_timeout)
        if t.is_alive():
            last_err = (f'open hung > {open_timeout:.1f}s '
                        f'(port held by another process?)')
        elif isinstance(result[0], serial.Serial):
            ser = result[0]
            if attempt > 0:
                print(f'  (connected on attempt {attempt + 1})')
            break
        else:
            last_err = result[0]

        if attempt < retries - 1:
            print(f'  open attempt {attempt + 1}/{retries}: {last_err}; '
                  f'retrying in {retry_delay}s')
            time.sleep(retry_delay)

    if ser is None:
        raise RuntimeError(
            f'Could not open {port_name} after {retries} attempts: {last_err}')

    if post_open_re_classify:
        # Read whatever the firmware emitted on connect; if too short,
        # nudge with 'h' (help) which is a safe no-op on every menu and
        # in the station dashboard (where it's silently ignored).
        time.sleep(0.3)
        data = ser.read(16000)
        if len(data) < 64:
            ser.write(b'h')
            ser.flush()
            time.sleep(1.0)
            data += ser.read(16000)
        banner = classify_banner(data.decode('utf-8', errors='replace'))
        # pyserial DTR-pulse USB-resets; STEMMA/GPS boot is several seconds
        # of I2C/radio lines before "Profile: Rocket". Long dump ≠ classified.
        deadline = time.time() + 12.0
        while not target.matches(banner) and time.time() < deadline:
            time.sleep(1.0)
            data += ser.read(16000)
            banner = classify_banner(data.decode('utf-8', errors='replace'))
        if not target.matches(banner):
            sys.stderr.write(
                f'ERROR: post-open re-classify on {port_name} found '
                f'{banner.short_summary()}, needed {target}.\n'
                f'  Did the board hot-swap, or is the firmware out of date?\n')
            sys.stderr.flush()
            ser.close()
            sys.exit(2)

        # Station boots in kAnsi dashboard. Most scripts want kMenu so
        # they can send CLI keys. Default to entering kMenu for station
        # targets unless the caller opts out (mavlink_validate, the
        # stage_t scripts, anyone explicitly mode-aware).
        if auto_enter_cli_menu is None:
            should_enter = banner.is_station()
        else:
            should_enter = bool(auto_enter_cli_menu)
        if should_enter:
            ok = enter_cli_menu(ser, settle_s=1.0, verify=True)
            if not ok:
                sys.stderr.write(
                    f'WARNING: could not confirm kMenu mode on {port_name} '
                    f'after sending \'x\'. Script may need to retry navigation '
                    f'manually.\n')
                sys.stderr.flush()

    try:
        yield ser
    finally:
        try:
            ser.dtr = False
            ser.close()
        except (serial.SerialException, OSError):
            pass


# ============================================================================
# @rc_test decorator
# ============================================================================

def rc_test(*,
            target: Target,
            watchdog_s: Optional[float] = None,
            label: Optional[str] = None
            ) -> Callable[[Callable[..., Optional[int]]], Callable[..., None]]:
    """Declare a script's target firmware + enforce the exit-code contract.

    Per the 2026-04-27 council review, the decorator:
      * stashes `target` on the function (and on the wrapper) for
        machine-readable introspection by CI / dev tooling
      * starts a watchdog daemon if `watchdog_s` is given
      * enforces the 0 / 1 / 2 exit-code contract:
          - main returns int     -> sys.exit(int)
          - main returns None    -> sys.exit(0)
          - SystemExit propagates as-is (allows main() to do sys.exit(2)
            for skip without uncaught-exception handling)
          - KeyboardInterrupt    -> sys.exit(2) (skip --- user-initiated)
          - Any other Exception  -> stderr summary + sys.exit(1)

    The decorator is intentionally lightweight. It does NOT take over arg
    parsing, port opening, or test orchestration --- scripts keep their
    existing main() shape and call find_target_port + open_classified_port
    explicitly. This is the lightest-touch refactor that still gives
    every script a uniform contract.

    Usage:
        @rc_test(target=TARGET_VEHICLE_ANY, watchdog_s=120)
        def main():
            ...
            return 0

        if __name__ == '__main__':
            main()
    """
    def decorator(fn: Callable[..., Optional[int]]) -> Callable[..., None]:
        # Stash on the original function for introspection (e.g. by a
        # future "list every test target" utility).
        fn.__rc_target__ = target           # type: ignore[attr-defined]
        fn.__rc_watchdog_s__ = watchdog_s   # type: ignore[attr-defined]

        def wrapped(*args, **kwargs) -> None:
            if watchdog_s is not None:
                start_watchdog(watchdog_s, label=label or fn.__module__)
            try:
                rc = fn(*args, **kwargs)
                sys.exit(0 if rc is None else int(rc))
            except SystemExit:
                raise
            except KeyboardInterrupt:
                sys.stderr.write('\n[INFO] interrupted by user (exit 2)\n')
                sys.stderr.flush()
                sys.exit(2)
            except Exception as exc:  # noqa: BLE001 -- top-level guard, intentional
                import traceback
                sys.stderr.write(
                    f'\n[ERROR] uncaught {type(exc).__name__}: {exc}\n')
                traceback.print_exc(file=sys.stderr)
                sys.stderr.flush()
                sys.exit(1)

        wrapped.__name__ = fn.__name__
        wrapped.__doc__ = fn.__doc__
        wrapped.__rc_target__ = target           # type: ignore[attr-defined]
        wrapped.__rc_watchdog_s__ = watchdog_s   # type: ignore[attr-defined]
        return wrapped

    return decorator


# ============================================================================
# Image identity (leftover-firmware refuse)
# ============================================================================
# The gate does not flash. Without these checks, bench_sim PASSes on
# whatever leftover image is already on the chip (Rule 5 hole, desk
# 2026-09-07). Positive control: this firmware tree built this ELF, this
# ELF was the last recorded flash, and the banner flight-<sha> is that ELF.
# Build ID = firmware-tree hash over scripts/ci/firmware_paths.txt [elf]
# (kFirmwareTreeId), so a docs-only commit after the flash stays valid.
# Hashing the whole tree (git describe --dirty) made every commit a
# rebuild + reflash - the --no-verify pressure the council named.
# standards/VERSIONING.md SWE-084; standards/HW_GATE_DISCIPLINE.md Rule 5.

_ROLE_BUILD_DIR = {
    'vehicle': 'build_flight',
    'station': 'build_station_flight',
}

# Firmware paths come from the ONE tracked list (scripts/firmware_tree.py
# reads scripts/ci/firmware_paths.txt). No copy here (LL 40).

_RE_K_GIT_HASH = re.compile(
    r'constexpr const char\*\s+kGitHash\s*=\s*"([^"]*)"')
_RE_K_BUILD_IDENTITY = re.compile(
    r'constexpr const char\*\s+kBuildIdentity\s*=\s*"([^"]*)"')
_RE_K_FIRMWARE_TREE_ID = re.compile(
    r'constexpr const char\*\s+kFirmwareTreeId\s*=\s*"([^"]*)"')


@dataclass(frozen=True)
class ExpectedImage:
    """Identity of the ELF the gate claims to be testing."""
    role: str
    elf: Path
    version_header: Path
    git_hash: str
    build_identity: str
    sha256: str
    firmware_tree_id: str = ''


def flashed_sidecar_path(elf: Path) -> Path:
    return elf.with_name(elf.name + '.flashed.json')


def elf_sha256(elf: Path) -> str:
    h = hashlib.sha256()
    with elf.open('rb') as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def record_flashed_elf(elf: Path) -> Path:
    """Write the sidecar bench_sim requires. Call after verify_image OK."""
    elf = elf.resolve()
    sidecar = flashed_sidecar_path(elf)
    payload = {
        'sha256': elf_sha256(elf),
        'elf': str(elf),
        'name': elf.name,
    }
    sidecar.write_text(json.dumps(payload, indent=2) + '\n', encoding='utf-8')
    return sidecar


def _parse_version_header(path: Path) -> Tuple[Optional[str], Optional[str]]:
    text = path.read_text(encoding='utf-8')
    m_git = _RE_K_GIT_HASH.search(text)
    m_id = _RE_K_BUILD_IDENTITY.search(text)
    git_hash = m_git.group(1) if m_git else None
    ident = m_id.group(1) if m_id else None
    return git_hash, ident


def _parse_firmware_tree_id(path: Path) -> Optional[str]:
    m = _RE_K_FIRMWARE_TREE_ID.search(path.read_text(encoding='utf-8'))
    return m.group(1) if m else None


def _git(repo: Path, *args: str) -> Tuple[int, str]:
    r = subprocess.run(
        ['git', *args],
        cwd=str(repo),
        capture_output=True,
        text=True,
        check=False,
    )
    return r.returncode, (r.stdout or '').strip()



def load_expected_image(repo: Path, role: str) -> Tuple[Optional[ExpectedImage], Optional[str]]:
    """Load ELF + generated version.h for vehicle|station. Error if missing."""
    if role not in _ROLE_BUILD_DIR:
        return None, f'unknown firmware role {role!r}'
    build_dir = repo / _ROLE_BUILD_DIR[role]
    elf = build_dir / 'rocketchip.elf'
    header = build_dir / 'generated' / 'rocketchip' / 'version.h'
    if not elf.is_file():
        return None, (
            f'no {elf.as_posix()} — build the {role} image, flash it '
            f'(scripts/flash_elf_halt_write.py), wait LED+CDC '
            f'(docs/FLASHING.md), then retry'
        )
    if not header.is_file():
        return None, (
            f'no {header.as_posix()} — reconfigure/build so CMake writes '
            f'kGitHash (standards/VERSIONING.md)'
        )
    git_hash, ident = _parse_version_header(header)
    if not git_hash or git_hash == 'unknown':
        return None, f'{header.as_posix()} has no live kGitHash'
    if not ident or ident == 'unknown':
        return None, f'{header.as_posix()} has no live kBuildIdentity'
    return ExpectedImage(
        role=role,
        elf=elf,
        version_header=header,
        git_hash=git_hash,
        build_identity=ident,
        sha256=elf_sha256(elf),
        firmware_tree_id=_parse_firmware_tree_id(header) or '',
    ), None


def tree_matches_elf_error(repo: Path, expected: ExpectedImage,
                           commit: Optional[str] = None) -> Optional[str]:
    """ELF must be built from this firmware tree (firmware-tree hash).

    commit=None  (working-tree mode, manual / canary runs): the ELF's
                 kFirmwareTreeId must equal the STAGED tree's firmware-tree
                 hash (firmware_tree.staged_tree_id; the build stamps the
                 index, not HEAD), and any unstaged or untracked firmware
                 file must be older than the ELF.
    commit=<sha> (pre-push mode): the ELF must be a clean build whose
                 kFirmwareTreeId equals that commit's firmware-tree hash.
                 Docs-only commits after the build do not change the hash.
    """
    elf_id = expected.firmware_tree_id
    if not elf_id or elf_id == 'unknown':
        return (
            f'{expected.version_header.as_posix()} has no kFirmwareTreeId\n'
            f'  reconfigure + rebuild (cmake/rc_version.cmake reads '
            f'scripts/ci/firmware_paths.txt), flash, then retry'
        )
    base, _, tag = elf_id.partition('-')
    rev = commit or 'staged tree'
    try:
        want = (firmware_tree.elf_tree_id(repo, commit) if commit
                else firmware_tree.staged_tree_id(repo))
    except firmware_tree.FirmwareTreeError as exc:
        return f'cannot compute the firmware-tree hash of {rev}: {exc}'
    if base != want:
        return (
            f'ELF firmware tree {base[:12]} != {rev[:12]} firmware tree '
            f'{want[:12]}\n'
            f'  rebuild {expected.elf.as_posix()} from {rev[:12]}, flash, '
            f'wait LED+CDC (docs/FLASHING.md), then retry'
        )
    if commit is not None:
        if tag:
            return (
                f'ELF was built from a dirty firmware tree ({elf_id[:20]})\n'
                f'  the push gate needs a clean build of {commit[:12]} '
                f'(bench worktree)'
            )
        return None
    try:
        dirty = firmware_tree.unstaged_firmware_paths(repo)
    except firmware_tree.FirmwareTreeError as exc:
        return f'git status failed: {exc}'
    if not dirty:
        if tag:
            return (
                'ELF was built from unstaged firmware edits that are no '
                'longer in the tree - rebuild, flash, then retry'
            )
        return None
    elf_mtime = expected.elf.stat().st_mtime
    stale = []
    for rel in dirty:
        p = repo / rel
        if p.is_file() and p.stat().st_mtime > elf_mtime:
            stale.append(rel)
    if stale:
        return (
            'firmware files newer than the ELF (rebuild before bench_sim):\n  '
            + '\n  '.join(stale)
        )
    return None


def flash_stamp_error(expected: ExpectedImage) -> Optional[str]:
    """This exact ELF file must be the last halt-write recorded next to it."""
    sidecar = flashed_sidecar_path(expected.elf)
    if not sidecar.is_file():
        return (
            f'no flash record {sidecar.as_posix()}\n'
            f'  leftover image would still PASS bench_sim without this.\n'
            f'  flash {expected.elf.as_posix()} with '
            f'scripts/flash_elf_halt_write.py (writes the record), '
            f'wait LED+CDC (docs/FLASHING.md), then retry'
        )
    try:
        payload = json.loads(sidecar.read_text(encoding='utf-8'))
    except (OSError, json.JSONDecodeError) as exc:
        return f'unreadable flash record {sidecar.as_posix()}: {exc}'
    recorded = payload.get('sha256')
    if recorded != expected.sha256:
        return (
            f'ELF sha256 {expected.sha256[:12]}… != last flashed '
            f'{str(recorded)[:12]}…\n'
            f'  {expected.elf.as_posix()} was rebuilt and not flashed.\n'
            f'  flash it, wait LED+CDC (docs/FLASHING.md), then retry'
        )
    return None


def banner_matches_elf_error(banner: Banner, expected: ExpectedImage) -> Optional[str]:
    """Running banner flight-<sha> must be this ELF's kGitHash."""
    if not banner.git_hash:
        return (
            'banner has no flight-<sha> — cannot prove the chip is this ELF\n'
            f'  expected flight-{expected.git_hash} from '
            f'{expected.version_header.as_posix()}'
        )
    if banner.git_hash != expected.git_hash:
        return (
            f'chip is leftover firmware: banner flight-{banner.git_hash} != '
            f'ELF flight-{expected.git_hash}\n'
            f'  flash {expected.elf.as_posix()}, wait LED+CDC '
            f'(docs/FLASHING.md), then retry'
        )
    return None


def refuse_stale_tree_and_elf(repo: Path, role: str,
                              commit: Optional[str] = None,
                              ) -> Tuple[Optional[ExpectedImage], Optional[str]]:
    """Pre-connect: ELF is this firmware tree and was the last recorded flash.

    ``commit``: the sha being pushed (pre-push gate). None = working tree.
    """
    expected, err = load_expected_image(repo, role)
    if err:
        return None, err
    assert expected is not None
    err = tree_matches_elf_error(repo, expected, commit=commit)
    if err:
        return expected, err
    err = flash_stamp_error(expected)
    if err:
        return expected, err
    return expected, None


# ============================================================================
# Test-mode arming via debug probe
# ============================================================================
# R-25-exec (2026-05-13, Approach A): the bench tier no longer exists.
# Test affordances (fault_force_*, debug submenu state-mutating commands)
# live in the single flight binary, gated by rc::test_mode_active(). To
# arm test mode, a host-side script:
#   1. Halts the chip via probe (OpenOCD :3333).
#   2. Writes rc::kTestModeMagic (0x7E57BABE) to rc::g_test_mode_arm_magic.
#   3. Resets to run; test_mode_init() reads + clears the magic on boot.
#   4. Within ~30 s of boot AND while flight phase == kIdle, the gate
#      evaluates to enabled.
# See safety/test_mode.h for the three-condition AND gate.

_TEST_MODE_MAGIC = 0x7E57BABE  # matches rc::kTestModeMagic in safety/test_mode.h
_GDB_PATH = r'C:\Users\pow-w\.pico-sdk\toolchain\14_2_Rel1\bin\arm-none-eabi-gdb.exe'


def arm_test_mode_via_probe(elf_path: str,
                            gdb_port: int = 3333,
                            timeout_s: float = 20.0) -> bool:
    """Arm test mode by probe-writing the SRAM magic and resetting.

    Caller must have OpenOCD listening on `gdb_port` (default 3333) and
    a flashed firmware that matches the supplied ELF. Returns True if
    the GDB session completed without error, False otherwise.

    The runtime confirms arming via the banner / preflight VERDICT
    when the flight binary boots into kIdle within the kTestModeArmWindowMs
    window; this function only writes the magic + triggers a reset.
    """
    import subprocess
    cmds = [
        _GDB_PATH, elf_path, '-batch',
        '-ex', f'target extended-remote localhost:{gdb_port}',
        '-ex', 'monitor reset halt',
        '-ex', f'set var rc::g_test_mode_arm_magic = {_TEST_MODE_MAGIC:#x}',
        '-ex', 'monitor resume',
        '-ex', 'detach',
    ]
    try:
        r = subprocess.run(cmds, capture_output=True, text=True,
                           timeout=timeout_s)
        return r.returncode == 0
    except subprocess.TimeoutExpired:
        return False


# =============================================================================
# USB fault handling: bounded port wait + uptime check (exit 2 / 3 / 4)
# =============================================================================
EXIT_NO_BOARD = 2    # board not there at the start / not this role (gate: hard fail)
EXIT_UPTIME_NOT_RISING = 3   # uptime flat, or port lost mid-check and not back (gate: hard fail)
EXIT_UPTIME_RESET = 4  # uptime dropped between samples: board reset (gate: hard fail)
PORT_LOST_MSG = 'port lost mid-check'
NO_BANNER_MSG = 'no banner after retries'          # vehicle: every try gave no Uptime
BANNER_WAIT_ENV = 'RC_BANNER_WAIT_S'
BANNER_WAIT_DEFAULT_S = 5.0
VEHICLE_RETRIES = 2            # per missing reading, gap_s apart
REOPEN_SETTLE_S = 2.0          # before the first reopen after the main connection closes
DTR_LOW_S = 0.3                # vehicle reopen: DTR low before high (fresh connect edge)
NO_DASH_UPTIME_MSG = 'no dashboard uptime after retry'  # station: poll gave no Up twice
PORT_WAIT_ENV = 'RC_PORT_WAIT_S'
PORT_WAIT_DEFAULT_S = 20.0
UPTIME_GAP_ENV = 'RC_UPTIME_GAP_S'  # test-only: seconds between the 3 uptime readings
STATION_UPTIME_GAP_S = 1.5         # default gap, station dashboard polls
VEHICLE_UPTIME_GAP_S = 3.0         # default gap, vehicle reopens
UPTIME_HOLD_ENV = 'RC_UPTIME_HOLD_S'  # test-only: keep reading after the 3 until a reset
HOLD_EXPIRED_MSG = 'hold expired: no reset seen'      # hold ran out, no drop (exit 3)
UPTIME_GAP_MARGIN_S = 10.0         # watchdog margin when RC_UPTIME_GAP_S widens the check
# Station dashboard "Up: Ns" (src/cli/rc_os_dashboard_format.h). Vehicle
# "Uptime: Ns" (rc_os_commands.cpp cli_print_boot_summary) prints on every
# fresh CDC open (connect banner; a reopen does not reset the board, bench
# 2026-10-19). No key reaches it ('b' is the find-me beacon, never sent), so
# the vehicle uptime check closes and reopens the port (vehicle_reopen_uptimes).
UPTIME_RE = re.compile(r'Up(?:time)?: (\d+)s')
VEHICLE_UPTIME_KEYS = ()            # nothing is sent: the banner prints on open
STATION_UPTIME_KEYS = (b'z',)        # harmless; dashboard redraws itself
PICOTOOL_HINT = ('  Manual last resort, only when no probe is attached: '
                 'picotool info -f\n'
                 '  (it reboots the board to BOOTSEL and destroys the frozen '
                 'state; the scripts never run it).')


def port_wait_budget() -> float:
    """Total seconds to wait for the port (RC_PORT_WAIT_S, default 20)."""
    try:
        v = float(os.environ.get(PORT_WAIT_ENV, PORT_WAIT_DEFAULT_S))
    except ValueError:
        v = PORT_WAIT_DEFAULT_S
    return v if v > 0 else PORT_WAIT_DEFAULT_S


def _serial_to_port() -> dict:
    return {i.serial_number.upper(): i.device
            for i in serial.tools.list_ports.comports()
            if i.vid == ROCKETCHIP_USB_VID and i.pid == ROCKETCHIP_USB_PID
            and i.serial_number}


@dataclass
class PortWait:
    port: Optional[str]
    meta: object             # Banner on success, reason string on failure
    appeared: bool           # any RocketChip CDC port seen in the window
    seconds: Optional[float]  # time until the target port matched
    method: str              # 'USB serial <x>' / 'VID:PID + banner' / '--port'


def wait_for_target_port(target: Target,
                         override: Optional[str] = None,
                         verbose: bool = False,
                         prefer_serial: Optional[str] = None,
                         strict: bool = False,
                         budget_s: Optional[float] = None,
                         poll_s: float = 1.0,
                         find: Callable = None,
                         ports: Callable = None,
                         sleep: Callable = time.sleep,
                         clock: Callable = time.monotonic) -> PortWait:
    """find_target_port, retried within a total budget. The port is
    located by USB serial first when one is given (RC_<ROLE>_USB_SERIAL),
    else by VID:PID + banner (find_target_port). Never flashes, never
    reboots. Every match is still classified by banner. strict (role from
    boards.local.json): only prefer_serial may match; no banner fallback to
    another board."""
    find = find or find_target_port
    ports = ports or _serial_to_port
    budget = port_wait_budget() if budget_s is None else budget_s
    t0 = clock()
    appeared = False
    meta: object = 'not tried'
    while True:
        seen = ports()
        appeared = appeared or bool(seen)
        use, method = override, ('--port' if override else 'VID:PID + banner')
        seen = {k.upper(): v for k, v in seen.items()}
        if override is None and prefer_serial and prefer_serial.upper() in seen:
            use, method = seen[prefer_serial.upper()], f'USB serial {prefer_serial}'
        if strict and override is None and use is None:
            port, meta = None, (f'USB serial {prefer_serial} (boards.local.json) '
                                'not attached' if prefer_serial else
                                'role not listed in boards.local.json')
            method = 'boards.local.json'
        else:
            port, meta = find(target, override=use, verbose=verbose)
        if port is not None:
            dt = clock() - t0
            print(f'  port {port} located by {method} after {dt:.1f}s')
            return PortWait(port, meta, True, dt, method)
        if clock() - t0 + poll_s > budget:
            return PortWait(None, meta, appeared, None, method)
        sleep(poll_s)


def role_usb_serial(role: str, cfg_fn: Callable = None,
                    ports: Callable = None,
                    env=os.environ) -> Tuple[Optional[str], bool]:
    """(USB serial to look for, strict) for a role: boards.local.json, else
    RC_<ROLE>_USB_SERIAL, else (None, False) = banner peek. Prints the
    source and reports every attached serial the config does not list.
    Raises board_config.BoardConfigError for a malformed file."""
    cfg = (cfg_fn or board_config.load)()
    ser, source, strict = board_config.role_serial(role, cfg, env)
    print(f'  {role} board: ' + (f'USB serial {ser} from {source}' if ser else
          ('NOT LISTED in boards.local.json' if strict else source)))
    for u in board_config.unknown_serials((ports or _serial_to_port)().keys(), cfg):
        print('  ' + board_config.unknown_message(u))
    return ser, strict


def banner_wait_s() -> float:
    """Max seconds to wait for an Uptime line (RC_BANNER_WAIT_S, default 5)."""
    try:
        v = float(os.environ.get(BANNER_WAIT_ENV, BANNER_WAIT_DEFAULT_S))
    except ValueError:
        v = BANNER_WAIT_DEFAULT_S
    return v if v > 0 else BANNER_WAIT_DEFAULT_S


def uptime_gap_s(default: float) -> float:
    """Seconds between uptime readings: RC_UPTIME_GAP_S (test-only, widens
    the window for reset/unplug bench tests), else `default` (unset, bad or
    <= 0). Retry spacing and every pass rule are unchanged."""
    try:
        v = float(os.environ[UPTIME_GAP_ENV])
    except (KeyError, ValueError):
        return default
    return v if v > 0 else default


def uptime_gap_extra_s(default: float, gaps: int = 2) -> float:
    """Extra watchdog seconds for RC_UPTIME_GAP_S: gaps * (gap - default)
    + UPTIME_GAP_MARGIN_S when the var widens the gap, else 0 (unset, bad,
    <= 0 or not wider), so the --max-runtime limit is unchanged by default."""
    extra = max(0.0, gaps * (uptime_gap_s(default) - default))
    hold = uptime_hold_s()
    if hold > 0:   # hold + one last gap + port-return wait + banner wait
        extra += hold + uptime_gap_s(default) + port_wait_budget() + banner_wait_s()
    return extra + UPTIME_GAP_MARGIN_S if extra > 0 else 0.0


def uptime_hold_s() -> float:
    """RC_UPTIME_HOLD_S (test-only) in seconds, else 0 (unset, bad, <= 0)."""
    try:
        v = float(os.environ[UPTIME_HOLD_ENV])
    except (KeyError, ValueError):
        return 0.0
    return v if v > 0 else 0.0


def _hold_banner(hold: float) -> None:
    print(f'  HOLD: press reset now (up to {hold:.0f} s)', flush=True)


def _port_present(prefer_serial: Optional[str], port: Optional[str]) -> Optional[bool]:
    """Enumeration only (never opens): is the board's port listed right now?
    USB serial when known, else the port name among RocketChip VID:PID
    ports. None if enumeration itself fails."""
    try:
        if prefer_serial:
            return prefer_serial.upper() in _serial_to_port()
        return port in _candidate_ports() if port else None
    except Exception:  # noqa: BLE001
        return None


def _hold_log(n: int, t: float, uptime: Optional[int], present: Optional[bool],
              reopens: int, note: str = '') -> None:
    """One flushed line per hold poll, so a live run shows what was read."""
    up = f'{uptime}s' if uptime is not None else 'no uptime'
    pr = {True: 'present', False: 'ABSENT', None: 'unknown'}[present]
    print(f'  HOLD poll {n} {time.strftime("%H:%M:%S")} t+{t:.1f}s: uptime {up}, '
          f'port {pr}, reopens {reopens}' + (f' ({note})' if note else ''), flush=True)


def read_uptime(ser, keys, listen_s: float = 2.5,
                sleep: Callable = time.sleep,
                clock: Callable = time.monotonic,
                until_match: bool = False,
                max_s: Optional[float] = None) -> Optional[int]:
    """Send the keys, listen, return the last Up/Uptime seconds or None.
    until_match: return as soon as an Uptime line is read (fresh open, no
    stale data). max_s: if nothing matched after listen_s, keep listening
    up to max_s in total (station: RC_BANNER_WAIT_S)."""
    for k in keys:
        ser.write(k)
        ser.flush()
        sleep(0.3)
    buf = b''
    t0 = clock()
    end = t0 + listen_s
    while True:
        while clock() < end:
            chunk = ser.read(4096)
            if chunk:
                buf += chunk
                if until_match and UPTIME_RE.search(buf.decode('utf-8', errors='replace')):
                    break
            else:
                sleep(0.05)
        found = UPTIME_RE.findall(buf.decode('utf-8', errors='replace'))
        if found or max_s is None or t0 + max_s <= end:
            return int(found[-1]) if found else None
        end = t0 + max_s


def _station_read(ser, keys):
    return read_uptime(ser, keys, max_s=banner_wait_s())


def check_uptime(ser, keys, polls: int = 3, gap_s: float = STATION_UPTIME_GAP_S,
                 read: Callable = _station_read,
                 sleep: Callable = time.sleep,
                 reconnect: Optional[Callable] = None,
                 clock: Callable = time.monotonic,
                 present: Optional[Callable] = None) -> Tuple[str, list, object]:
    """Uptime check on an open port: read on every poll, must rise strictly.
    If the port vanishes mid-check (read raises), reconnect() is called once
    per loss; it waits RC_PORT_WAIT_S (USB serial first) and returns a new
    open port or None. A poll that reads no uptime (None) is retried once
    after gap_s; still None -> NO_DASH_UPTIME_MSG (exit 3). It still takes
    `polls` real readings, strictly rising. Returns (verdict, values, ser):
    verdict is classify_uptimes() ('ok' / 'reset' / 'not rising'),
    PORT_LOST_MSG or NO_DASH_UPTIME_MSG. USB only; no probe."""
    vals: list = []
    for i in range(polls):
        v = None
        for attempt in range(2):          # one retry for a None reading
            if attempt:
                sleep(gap_s)
            try:
                v = read(ser, keys)
            except (serial.SerialException, OSError):
                ser = reconnect() if reconnect else None
                if ser is None:
                    return PORT_LOST_MSG, vals, None
                try:
                    v = read(ser, keys)
                except (serial.SerialException, OSError):
                    return PORT_LOST_MSG, vals, None
            if v is not None:
                break
        vals.append(v)
        if v is None:
            return NO_DASH_UPTIME_MSG, vals, ser
        if i < polls - 1:
            sleep(uptime_gap_s(gap_s))
    verdict = classify_uptimes(vals)
    hold = uptime_hold_s()
    if verdict != 'ok' or hold <= 0:
        return verdict, vals, ser
    # RC_UPTIME_HOLD_S: keep polling until a drop (reset, exit 4), a port
    # that never returns (exit 3) or the hold runs out (HOLD_EXPIRED_MSG, 3).
    # A held-open Windows CDC handle can go stale across a board reset and
    # read empty instead of raising (inference, Goddard 2026-10-19), so a
    # poll with no uptime also closes and reopens via reconnect().
    _hold_banner(hold)
    t0 = clock()
    end = t0 + hold
    n = reopens = 0
    present_fn = present or (lambda: None)
    while clock() < end:
        sleep(uptime_gap_s(gap_s))
        n += 1
        note = ''
        try:
            v = read(ser, keys)
        except (serial.SerialException, OSError):
            v, note = None, 'read raised'
        if v is None and reconnect:
            reopens += 1
            ser = reconnect()
            if ser is None:
                _hold_log(n, clock() - t0, None, present_fn(), reopens, 'port not back')
                return PORT_LOST_MSG, vals, None
            try:
                v = read(ser, keys)
            except (serial.SerialException, OSError):
                _hold_log(n, clock() - t0, None, present_fn(), reopens, 'read raised after reopen')
                return PORT_LOST_MSG, vals, None
            note = (note + ', ' if note else '') + 'reopened'
        _hold_log(n, clock() - t0, v, present_fn(), reopens, note)
        if v is None:
            continue
        vals.append(v)
        if v < vals[-2]:
            return 'reset', vals, ser
    return HOLD_EXPIRED_MSG, vals, ser


def make_reconnect(target: 'Target', old_ser, override: Optional[str] = None,
                   prefer_serial: Optional[str] = None,
                   wait: Callable = None, open_fn: Callable = None) -> Callable:
    """reconnect() for check_uptime: close the dead port, wait the normal
    RC_PORT_WAIT_S for it to come back (USB serial first, banner-classified),
    reopen with DTR held. None if it never comes back."""
    def _reconnect():
        try:
            old_ser.close()
        except Exception:  # noqa: BLE001
            pass
        pw = (wait or wait_for_target_port)(target, override=override,
                                            prefer_serial=prefer_serial)
        if pw.port is None:
            return None
        try:
            return (open_fn or open_cdc_hold_dtr)(pw.port)
        except (serial.SerialException, OSError):
            return None
    return _reconnect


OPEN_TIMEOUT_S = 5.0   # serial open can block in C code on Windows (see peek_banner)


def _open_with_timeout(open_fn: Callable, port: str,
                       timeout_s: float = OPEN_TIMEOUT_S):
    """open_fn(port) in a daemon thread joined with a timeout. None if it
    raises or does not return in time (a late open is closed when it lands)."""
    box: dict = {}
    late = threading.Event()

    def _go() -> None:
        try:
            s = open_fn(port)
        except (serial.SerialException, OSError):
            return
        if late.is_set():
            try:
                s.close()
            except Exception:  # noqa: BLE001
                pass
            return
        box['s'] = s
    t = threading.Thread(target=_go, daemon=True, name=f'open-{port}')
    t.start()
    t.join(timeout_s)
    if 's' not in box:
        late.set()
        if t.is_alive():
            print(f'  open {port}: no return after {timeout_s:.0f}s (treated as no reading)', flush=True)
        return box.get('s')
    return box['s']


def banner_uptime(port: str, listen_s: Optional[float] = None,
                  open_fn: Callable = None,
                  sleep: Callable = time.sleep,
                  clock: Callable = time.monotonic) -> Optional[int]:
    """Fresh open (DTR held, FLASHING rule 5), read the connect banner,
    close. Waits up to RC_BANNER_WAIT_S (default 5 s) for the Uptime line,
    returning as soon as it arrives. The open drops DTR, pauses DTR_LOW_S,
    then raises it, so the firmware always sees a fresh connect (see
    open_cdc_hold_dtr). 'Uptime: Ns' or None. Sends nothing."""
    open_fn = open_fn or (lambda p: open_cdc_hold_dtr(p, dtr_low_s=DTR_LOW_S))
    listen_s = banner_wait_s() if listen_s is None else listen_s
    ser = _open_with_timeout(open_fn, port)
    if ser is None:
        return None
    try:
        return read_uptime(ser, VEHICLE_UPTIME_KEYS, listen_s=listen_s,
                           sleep=sleep, clock=clock, until_match=True)
    finally:
        try:
            ser.close()
        except Exception:  # noqa: BLE001
            pass


def classify_uptimes(vals: list) -> str:
    """'ok' (all read, strictly rising), 'reset' (a drop), else 'not rising'."""
    if any(v is None for v in vals):
        return 'not rising'
    if any(b < a for a, b in zip(vals, vals[1:])):
        return 'reset'
    if all(b > a for a, b in zip(vals, vals[1:])):
        return 'ok'
    return 'not rising'


def vehicle_reopen_uptimes(target: Target, override: Optional[str] = None,
                           prefer_serial: Optional[str] = None,
                           samples: int = 3, gap_s: float = VEHICLE_UPTIME_GAP_S,
                           wait: Callable = None, read: Callable = None,
                           sleep: Callable = time.sleep,
                           retries: int = VEHICLE_RETRIES,
                           settle_s: float = REOPEN_SETTLE_S,
                           clock: Callable = time.monotonic,
                           present: Optional[Callable] = None) -> Tuple[str, list, Optional[str]]:
    """Uptime check, vehicle: close/reopen the port `samples` times, gap_s
    apart. Each reopen re-resolves the port with wait_for_target_port
    (RC_PORT_WAIT_S, USB serial first), so a port that vanished and came
    back is found again; a lower uptime then classifies as 'reset'. If the
    port does not come back (wait fails, or the banner read fails and a
    second wait fails too) the verdict is PORT_LOST_MSG (exit 3). The board
    was already found before this runs, so a miss here is never exit 2.
    settle_s pause before the first reopen (the main connection just closed;
    Buzz, e53d0771: COM5 took 7 s to reappear). Each open waits up to
    RC_BANNER_WAIT_S for the banner. A reopen with no banner / no uptime is
    retried up to `retries` times, gap_s apart, each with the serial-first
    wait; every try empty -> NO_BANNER_MSG (exit 3). It still takes
    `samples` real readings, strictly rising; a drop is 'reset' (exit 4).
    Returns (verdict, values, last port)."""
    wait = wait or wait_for_target_port
    read = read or banner_uptime
    vals: list = []
    port: Optional[str] = None
    if settle_s > 0:
        sleep(settle_s)
    for i in range(samples):
        v = None
        for attempt in range(1 + retries):  # retries if no banner / no uptime
            if attempt:
                sleep(gap_s)
            pw = wait(target, override=override, prefer_serial=prefer_serial)
            if pw.port is None:
                return PORT_LOST_MSG, vals, port
            port = pw.port
            v = read(port)
            if v is not None:
                break
        vals.append(v)
        if v is None:
            return NO_BANNER_MSG, vals, port
        if i < samples - 1:
            sleep(uptime_gap_s(gap_s))
    verdict = classify_uptimes(vals)
    hold = uptime_hold_s()
    if verdict != 'ok' or hold <= 0:
        return verdict, vals, port
    # RC_UPTIME_HOLD_S: keep reopening until a drop (reset, exit 4), a port
    # that never returns within RC_PORT_WAIT_S (exit 3) or the hold runs out.
    _hold_banner(hold)
    present_fn = present or (lambda: _port_present(prefer_serial, port))
    t0 = clock()
    end = t0 + hold
    n = 0
    while clock() < end:
        sleep(uptime_gap_s(gap_s))
        n += 1
        seen = present_fn()
        pw = wait(target, override=override, prefer_serial=prefer_serial)
        if pw.port is None:
            _hold_log(n, clock() - t0, None, seen, n, 'port not back')
            return PORT_LOST_MSG, vals, port
        port = pw.port
        v = read(port)
        _hold_log(n, clock() - t0, v, seen, n)
        if v is None:
            continue
        vals.append(v)
        if v < vals[-2]:
            return 'reset', vals, port
    return HOLD_EXPIRED_MSG, vals, port


def report_usb_fault(kind: str, role: str, *, appeared: bool,
                     seconds: Optional[float], last_uptime: Optional[int],
                     port: Optional[str] = None,
                     transport: str = 'USB CDC') -> None:
    """One failure block. kind: 'port never appeared' / 'not this role' /
    'uptime not rising' / PORT_LOST_MSG."""
    print(f'ERROR: {role} USB fault: {kind}')
    print(f'  port appeared: {"yes" if appeared else "no"}'
          + (f' ({port})' if port else ''))
    print('  time to appear: '
          + (f'{seconds:.1f}s' if seconds is not None else
             f'not within {port_wait_budget():.0f}s ({PORT_WAIT_ENV})'))
    print(f'  last uptime: {last_uptime if last_uptime is not None else "none read"}')
    print(f'  transport: {transport}')
    print(PICOTOOL_HINT)



__all__ = [
    # Watchdog
    'start_watchdog',
    # Classification
    'Role', 'Build', 'Mode', 'Target', 'Banner',
    'TARGET_VEHICLE_ANY', 'TARGET_VEHICLE_FLIGHT',
    'TARGET_STATION_ANY', 'TARGET_STATION_FLIGHT',
    'TARGET_EITHER_ANY',
    'classify_banner', 'passive_dump_needs_help',
    # Port probing + navigation
    'peek_banner', 'find_target_port', 'find_vehicle_and_station_ports',
    'board_usb_serial', 'print_board_usb_serial',
    'open_classified_port', 'enter_cli_menu',
    'ROCKETCHIP_USB_VID', 'ROCKETCHIP_USB_PID',
    # Test-mode arming (R-25-exec, Approach A)
    'arm_test_mode_via_probe',
    # Image identity (leftover-firmware refuse)
    'ExpectedImage', 'flashed_sidecar_path', 'elf_sha256',
    'record_flashed_elf', 'load_expected_image',
    'tree_matches_elf_error', 'flash_stamp_error',
    'banner_matches_elf_error', 'refuse_stale_tree_and_elf',
    # USB fault handling
    'EXIT_NO_BOARD', 'EXIT_UPTIME_NOT_RISING', 'UPTIME_RE', 'PortWait',
    'wait_for_target_port', 'read_uptime', 'check_uptime', 'uptime_gap_s',
    'uptime_gap_extra_s', 'STATION_UPTIME_GAP_S', 'VEHICLE_UPTIME_GAP_S',
    'uptime_hold_s', 'HOLD_EXPIRED_MSG',
    'report_usb_fault', 'port_wait_budget', 'EXIT_UPTIME_RESET',
    'banner_uptime', 'classify_uptimes', 'vehicle_reopen_uptimes',
    'PORT_LOST_MSG', 'NO_BANNER_MSG', 'NO_DASH_UPTIME_MSG', 'make_reconnect', 'banner_wait_s', 'role_usb_serial',
    'VEHICLE_UPTIME_KEYS', 'STATION_UPTIME_KEYS',
    # Decorator
    'rc_test',
]
