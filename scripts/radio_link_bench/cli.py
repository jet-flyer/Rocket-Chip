"""CLI argument parsing, MCU reset, record writer, and main entry point."""
from __future__ import annotations

import argparse
import datetime as dt
import os
import sys
import time

import serial

from radio_link_bench.constants import *  # noqa: F403
from radio_link_bench.constants import _SCRIPTS_DIR
from radio_link_bench.parsers import *  # noqa: F403
from radio_link_bench.steps import run_bench, run_relay_bench
from radio_link_bench.transport import Bench, PortLogger, open_cdc, resolve_boards


def parse_args(argv: list[str]) -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        description="Two-board radio-link bench (power, round trip, forced TX "
                    "timeout, preset hop and back)."
    )
    ap.add_argument("--commit", default=None,
                    help="commit sha; accepted for pre_push_gate.py --commit")
    ap.add_argument("--vehicle-port", default=None)
    ap.add_argument("--station-port", default=None)
    ap.add_argument("--vehicle-serial", default=None,
                    help="vehicle USB serial (default: boards.local.json)")
    ap.add_argument("--station-serial", default=None,
                    help="station USB serial (default: boards.local.json)")
    ap.add_argument("--include-125", action="store_true",
                    help="name the 125 kHz transits on the hop-back path as steps")
    ap.add_argument("--max-runtime", type=float, default=None,
                    help=f"overall deadline in seconds (default "
                         f"{DEFAULT_RUNTIME_S:.0f}, or {CHECKS_RUNTIME_S:.0f} "
                         f"with --checks)")
    ap.add_argument("--log-dir", default=None,
                    help="log directory (default <repo>/logs/radio_link_bench)")
    ap.add_argument("--self-check", action="store_true",
                    help="catalog, key-guard and parser checks only; opens no ports")
    ap.add_argument("--key-gap", type=float, default=0.45,
                    help="seconds between station/vehicle CLI keys")
    ap.add_argument("--mcu-reset", action="store_true",
                    help="reset the MCU of both boards with picotool reboot -f "
                         "before step 1 and verify each reset; sensors and "
                         "radio stay powered (the gate passes it)")
    ap.add_argument("--picotool", default="picotool",
                    help="picotool for --mcu-reset (the gate passes the "
                         "one in the bench key)")
    ap.add_argument("--record-key", default=None,
                    help="bench key; on a full 12/12 PASS write the rc-bench "
                         "note on it (the gate passes it for the push tip)")
    ap.add_argument("--record-base", default=None,
                    help="file with the gate's note lines for --record-key")
    ap.add_argument("--checks", default=None,
                    help="opt-in W2b checks after the default steps (comma list "
                         "or 'all'): " + ", ".join(CHECK_ORDER) + ". They are "
                         "not part of the gate run, and a run with them never "
                         "writes the 12/12 record")
    ap.add_argument("--reboot-ends", default="vehicle,station",
                    help="reboot-one-end: which board to reboot, vehicle, "
                         "station or both (default both, vehicle first)")
    ap.add_argument("--sweep", default=None,
                    help="sweep: BW/NAV:MS,... target presets and the dwell "
                         "after each (default: the next --sweep-hops presets "
                         "on the n path from 250/10)")
    ap.add_argument("--sweep-hops", type=int, default=SWEEP_HOPS,
                    help=f"sweep: hops of the default list (default {SWEEP_HOPS})")
    ap.add_argument("--sweep-dwell-ms", type=int, default=SWEEP_DWELL_MS,
                    help=f"sweep: dwell after each hop of the default list "
                         f"(default {SWEEP_DWELL_MS})")
    ap.add_argument("--false-lock-window", type=float, default=FALSE_LOCK_WINDOW_S,
                    help=f"false-lock: window in seconds (default "
                         f"{FALSE_LOCK_WINDOW_S:.0f})")
    ap.add_argument("--max-false-locks", type=int, default=None,
                    help="false-lock: fail when a board counts more false locks "
                         "than this (default: the count is recorded, not limited)")
    ap.add_argument("--vehicle-image", default=None,
                    help="flight-<hash> of the expected vehicle image "
                         "(the gate passes it); overrides the HEAD default")
    ap.add_argument("--station-image", default=None,
                    help="flight-<hash> of the expected station image "
                         "(the gate passes it); overrides the HEAD default")
    ap.add_argument("--expect-image", default=None,
                    help="override expected images: VEH=<hash>,STA=<hash> "
                         "(either role may be omitted; flight- prefix optional)")
    ap.add_argument("--image-verified-by-flash", nargs="?",
                    const="vehicle,station", default=None, metavar="ROLES",
                    help="skip the image check for these boards (vehicle, "
                         "station, or both). The pre-push gate passes this "
                         "after it has flashed and banner-verified the "
                         "boards. Standalone runs do the check by default.")
    ap.add_argument("--relay-bench", action="store_true",
                    help="standalone 2-board relay-forward check (relay image "
                         "on vehicle port, station-flight on station port); "
                         "never writes the 12/12 rc-bench note")
    ap.add_argument("--relay-timeout", type=float, default=35.0,
                    help="relay-bench: seconds to wait for forwarded PLTU (default 35)")
    args = ap.parse_args(argv)
    names = parse_checks(args.checks)
    if isinstance(names, str):
        ap.error(names)
    args.check_list = names
    verified = parse_verified_by_flash(args.image_verified_by_flash)
    if isinstance(verified, str):
        ap.error(verified)
    args.verified_by_flash = verified
    ends = parse_reboot_ends(args.reboot_ends)
    if isinstance(ends, str):
        ap.error(ends)
    args.reboot_ends = ends
    try:
        args.sweep_pairs = (parse_sweep(args.sweep) if args.sweep else
                            default_sweep(DEFAULT_PRESET, args.sweep_hops,
                                          args.sweep_dwell_ms))
    except ValueError as exc:
        ap.error(str(exc))
    if args.max_runtime is None:
        args.max_runtime = CHECKS_RUNTIME_S if names else DEFAULT_RUNTIME_S
    return args


def mcu_reset(picks: dict, picotool: str, reboot=None) -> str | None:
    """Reset the MCU of both boards (picotool reboot -f --ser), each a
    verified reset (scripts/warm_reboot_audit.reboot_step). Only the RP2350
    resets; sensors and radio stay powered. None on success, else the
    reason. ``reboot(role, serial, port) -> bool`` is for host tests."""
    for role in ("vehicle", "station"):
        if not picks[role].serial:
            return (f"{role}: no USB serial, so picotool cannot pick the "
                    f"board (name it in boards.local.json or --{role}-serial)")
    if reboot is None:
        reboot = picotool_reboot_fn(picotool)
    for role in ("vehicle", "station"):
        p = picks[role]
        if not reboot(role, p.serial, p.port):
            return f"{role} board {p.serial}: reset not verified (see above)"
    return None


def picotool_reboot_fn(picotool: str):
    """reboot(role, usb_serial, port) -> bool: one verified MCU reset with
    picotool reboot -f --ser, as scripts/warm_reboot_audit.reboot_step checks
    it (the port leaves the bus and comes back, and the banner uptime shows a
    new boot). Sensors and the radio stay powered."""
    import warm_reboot_audit as wra

    def reboot(role: str, ser: str, port: str) -> bool:
        board = wra.Board(port=port, usb_serial=ser)
        return wra.reboot_step(
            "mcu-reset", f"{role} picotool reboot -f", board,
            lambda: wra._popen([picotool, "reboot", "-f", "--ser", ser]),
            wra.PICOTOOL_TIMEOUT_S, wra.PICOTOOL_RESET_SETTLE_S)
    return reboot

def write_record(args: argparse.Namespace, steps: list, repo: str,
                 extra: list[str] | None = None,
                 image_err: str | None = None) -> str:
    """Write the PASS record when --record-key is set, the run is a full
    12/12 and the image of both boards matches the gate build. ``extra``:
    this script's record lines (image check, RSSI and SNR); None means no
    image check was done, so no record. Returns the line to print."""
    if getattr(args, "check_list", None):
        return ("record: not written (extra checks ran: --checks "
                + ",".join(args.check_list) + ")")
    passed = sum(1 for s in steps if s.ok)
    total = len(steps)
    if not bench_record.radio_full_pass(passed, total, args.include_125):
        return (f"record: not written ({passed}/{total}; only a full "
                f"{bench_record.RADIO_PASS} run without --include-125 writes it)")
    if not args.record_base:
        return "record: not written (--record-key needs --record-base)"
    if extra is None:
        return "record: not written (no image check of the two boards)"
    if image_err:
        return f"record: not written (image check: {image_err})"
    with open(args.record_base, encoding="utf-8") as f:
        base = [ln.rstrip("\r\n") for ln in f if ln.strip()]
    from pathlib import Path
    bench_record.write_note(Path(repo), args.record_key,
                            bench_record.radio_record_lines(base, extra))
    return (f"record: written on bench key {args.record_key[:12]} "
            f"({bench_record.NOTES_REF}, {bench_record.RADIO_PASS})")


def main(argv: list[str] | None = None) -> int:
    args = parse_args(sys.argv[1:] if argv is None else argv)
    if args.self_check:
        from radio_link_bench.self_check import run_self_check
        return run_self_check()

    if args.commit:
        print(f"commit: {args.commit}", flush=True)

    t_start = time.monotonic()
    deadline = t_start + args.max_runtime

    log_dir = args.log_dir or os.path.normpath(os.path.join(_SCRIPTS_DIR, "..", "logs", "radio_link_bench"))
    os.makedirs(log_dir, exist_ok=True)
    stamp = dt.datetime.now().strftime("%Y-%m-%d_%H%M%S")
    veh_path = os.path.join(log_dir, f"{stamp}_veh.txt")
    stn_path = os.path.join(log_dir, f"{stamp}_stn.txt")

    picks = resolve_boards(args)
    if isinstance(picks, str):
        print(f"STEP open-ports: FAIL  {picks}", flush=True)
        print("RESULT: 0/1 FAIL", flush=True)
        return 2
    if args.mcu_reset:
        why = mcu_reset(picks, args.picotool)
        if why:
            print(f"STEP open-ports: FAIL  MCU reset: {why}", flush=True)
            print("RESULT: 0/1 FAIL", flush=True)
            return 2
        print("MCU reset: both RP2350s reset by picotool (verified); "
              "sensors and radio stayed powered; no CLI key sent",
              flush=True)
        picks = resolve_boards(args)  # a port can move on re-enumeration
        if isinstance(picks, str):
            print(f"STEP open-ports: FAIL  after the MCU reset: {picks}",
                  flush=True)
            print("RESULT: 0/1 FAIL", flush=True)
            return 2
    veh_port, stn_port = picks["vehicle"].port, picks["station"].port
    print(picks["vehicle"].how, flush=True)
    print(picks["station"].how, flush=True)
    print(f"  vehicle {veh_port} -> {veh_path}", flush=True)
    print(f"  station {stn_port} -> {stn_path}", flush=True)

    veh_ser = None
    stn_ser = None
    veh = None
    stn = None
    bench = None
    try:
        try:
            veh_ser = open_cdc(veh_port)
            print(f"  {veh_port} open ok", flush=True)
        except (serial.SerialException, OSError, PermissionError) as exc:
            print(f"STEP open-ports: FAIL  vehicle {veh_port}: {exc}", flush=True)
            print("RESULT: 0/1 FAIL", flush=True)
            return 2
        try:
            stn_ser = open_cdc(stn_port)
            print(f"  {stn_port} open ok", flush=True)
        except (serial.SerialException, OSError, PermissionError) as exc:
            print(f"STEP open-ports: FAIL  station {stn_port}: {exc}", flush=True)
            print("RESULT: 0/1 FAIL", flush=True)
            return 2

        print(f"board_usb_serial: {picks['vehicle'].serial or 'unknown'}", flush=True)
        print(f"board_usb_serial: {picks['station'].serial or 'unknown'}", flush=True)

        veh = PortLogger("veh", veh_ser, veh_path)
        stn = PortLogger("stn", stn_ser, stn_path)
        veh.start()
        stn.start()
        bench = Bench(veh=veh, stn=stn, deadline=deadline, key_gap_s=args.key_gap,
                      picks=picks, picotool=args.picotool)
        bench.record("open-ports", True, f"vehicle {veh_port}, station {stn_port}")

        if args.relay_bench:
            rc = run_relay_bench(bench, args)
        else:
            rc = run_bench(bench, args)
    finally:
        time.sleep(0.3)
        if bench is not None:
            # A W2b reboot check replaces a logger and its port: close the
            # current ones, not the ones the run opened.
            veh, stn = bench.veh, bench.stn
            veh_ser, stn_ser = veh.ser, stn.ser
        if veh is not None:
            veh.stop()
        if stn is not None:
            stn.stop()
        for ser in (veh_ser, stn_ser):
            if ser is not None:
                try:
                    ser.close()
                except OSError:
                    pass

    elapsed = time.monotonic() - t_start
    print(f"elapsed: {elapsed:.1f}s (budget {args.max_runtime:.0f}s)", flush=True)
    if args.relay_bench:
        return rc
    extra: list[str] | None = None
    image_err: str | None = None
    if bench is not None:
        skip = getattr(args, "verified_by_flash", set())
        seen = board_images(bench.veh.snapshot_text(), bench.stn.snapshot_text())
        want = expected_images(args)
        if skip == {"vehicle", "station"}:
            image_err, img_lines = None, [
                "image_check_radio: vehicle: skipped (verified by flash)",
                "image_check_radio: station: skipped (verified by flash)",
            ]
            for ln in img_lines:
                print(ln, flush=True)
        elif isinstance(want, str):
            print(f"image check: FAIL  {want}", flush=True)
            image_err, img_lines = want, []
            rc = 2
        else:
            image_err, hard, img_lines = image_check(seen, want, skip=skip)
            for ln in img_lines:
                print(ln, flush=True)
            if hard:
                print("image check: FAIL. A board does not run the expected "
                      "image, so this run would test another image. Setup "
                      f"fault: exit 2. {image_err}. Flash the expected build "
                      "and run again.", flush=True)
                rc = 2
        extra = [*img_lines, station_rf_line(bench.steps),
                 bench_record.VEHICLE_RF_LINE]
        print(extra[-2], flush=True)
        print(extra[-1], flush=True)
    if args.record_key and bench is not None:
        try:
            print(write_record(args, bench.steps if rc == 0 else [],
                               os.getcwd(), extra, image_err), flush=True)
        except (OSError, RuntimeError) as exc:
            print(f"record: NOT written: {exc}", flush=True)
            return 1
    return rc

