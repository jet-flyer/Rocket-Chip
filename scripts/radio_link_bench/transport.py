"""USB CDC serial discovery, background logger, and Bench controller."""
from __future__ import annotations

import threading
import time

import serial
import serial.tools.list_ports

from radio_link_bench.constants import *  # noqa: F403
from radio_link_bench.constants import _ANSI_RE
from radio_link_bench.parsers import ts


def open_cdc(port: str) -> serial.Serial:
    """Open TinyUSB CDC without peek_banner / find_target_port.

    Open with DTR low (FLASHING rule 5: pyserial default DTR-high pulse
    USB-resets Core 0 into bootrom). Then SETDTR so tud_cdc_connected()
    is true and rc_log drains. Do not use DTR_CONTROL_HANDSHAKE
    (dsrdtr=True) - that never presents CDC DTR.
    """
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 0.2
    ser.write_timeout = 1.0
    ser.dsrdtr = False
    ser.rtscts = False
    ser.dtr = False
    ser.rts = False
    ser.open()
    ser.dtr = True
    time.sleep(0.5)
    return ser


def attached_ports() -> dict[str, str]:
    """USB serial (upper case) -> COM port of the attached RocketChip CDC ports."""
    out: dict[str, str] = {}
    for info in serial.tools.list_ports.comports():
        if (getattr(info, "vid", None) == ROCKETCHIP_USB_VID
                and getattr(info, "pid", None) == ROCKETCHIP_USB_PID
                and info.serial_number and info.device):
            out[info.serial_number.upper()] = info.device
    return out


def port_serial(port: str) -> str | None:
    """USB serial of a RocketChip CDC port (enumeration only), or None."""
    return rct.board_usb_serial(port)



def resolve_boards(args: argparse.Namespace,
                   cfg_fn=board_config.load,
                   ports_fn=attached_ports,
                   serial_of=port_serial,
                   banner_fn=rct.find_vehicle_and_station_ports,
                   ) -> dict[str, BoardPick] | str:
    """Pick the vehicle and station port. Returns {role: BoardPick} or an
    error string. Order: --<role>-serial, boards.local.json, RC_*_USB_SERIAL
    (board_config.role_serial), then the banner peek."""
    try:
        cfg = cfg_fn()
    except board_config.BoardConfigError as exc:
        return str(exc)
    attached = ports_fn()
    picks: dict[str, BoardPick] = {}
    banner_roles: list[str] = []
    for role in ("vehicle", "station"):
        port_arg = getattr(args, f"{role}_port")
        serial_arg = getattr(args, f"{role}_serial")
        if serial_arg:
            want, source, strict = serial_arg.strip().upper(), f"--{role}-serial", True
        else:
            want, source, strict = board_config.role_serial(role, cfg)
        if port_arg:
            picks[role] = BoardPick(port_arg, want, f"{role}: --{role}-port {port_arg}")
        elif want:
            port = attached.get(want)
            if port is None:
                return (f"{role} board {want} ({source}) is not attached. "
                        f"Attached: {', '.join(sorted(attached)) or 'none'}")
            picks[role] = BoardPick(port, want,
                                    f"{role}: USB serial {want} ({source}) -> {port}")
        elif strict:
            return (f"no {role} board is listed in {board_config.config_path()}. "
                    f"Add it, then run again.")
        else:
            banner_roles.append(role)
    if banner_roles:
        veh_p, stn_p, _vb, _sb, reason = banner_fn(
            station_override=picks["station"].port if "station" in picks else None,
            vehicle_override=picks["vehicle"].port if "vehicle" in picks else None,
        )
        if veh_p is None or stn_p is None:
            return f"banner peek found no board pair: {reason}"
        found = {"vehicle": veh_p, "station": stn_p}
        for role in banner_roles:
            picks[role] = BoardPick(found[role], None,
                                    f"{role}: banner peek -> {found[role]}")
    for role, pick in picks.items():
        got = serial_of(pick.port)
        if pick.serial and got and got.upper() != pick.serial.upper():
            return (f"{role} {pick.port}: USB serial {got} does not match "
                    f"{pick.serial}")
        if got:
            pick.serial = got.upper()
    if picks["vehicle"].port == picks["station"].port:
        return "vehicle and station resolved to the same port"
    return picks


def _stamp_chunk(norm: bytes, at_bol: bool, stamp_str: str) -> tuple[bytes, bool]:
    """Prefix [stamp_str] only at line starts so split reads never inject timestamps mid-line."""
    if not norm:
        return b"", at_bol
    prefix = f"[{stamp_str}] ".encode()
    out = bytearray()
    for part in norm.splitlines(keepends=True):
        if at_bol:
            out.extend(prefix)
        out.extend(part)
        at_bol = part.endswith(b"\n")
    return bytes(out), at_bol


class PortLogger:
    def __init__(self, name: str, ser: serial.Serial, path: str) -> None:
        self.name = name
        self.ser = ser
        self.path = path
        self.raw = bytearray()
        self._at_bol = True
        self._forbidden = STATION_FORBIDDEN_KEYS if name == "stn" else FORBIDDEN_KEYS
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._closed = False
        self._fh = open(path, "wb")
        self._thr = threading.Thread(target=self._run, name=f"log-{name}", daemon=True)

    @property
    def is_open(self) -> bool:
        return not self._closed

    def start(self) -> None:
        self._thr.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                chunk = self.ser.read(4096)
            except serial.SerialException as exc:
                line = f"[{ts()}] SERIAL_ERR {exc}\n".encode()
                with self._lock:
                    if not self._at_bol:
                        self._fh.write(b"\n")
                    self._at_bol = True
                    self.raw.extend(line)
                    self._fh.write(line)
                    self._fh.flush()
                break
            if not chunk:
                continue
            norm = chunk.replace(b"\r\n", b"\n")
            stamp_str = ts()
            with self._lock:
                stamped, self._at_bol = _stamp_chunk(norm, self._at_bol, stamp_str)
                self.raw.extend(chunk)
                self._fh.write(stamped)
                self._fh.flush()

    def send(self, data: bytes) -> None:
        for b in data:
            if b in self._forbidden:
                if b == ord("X"):
                    raise RuntimeError(
                        f"refusing to send CLI key {data!r} on {self.name}: "
                        f"X on station is menu DISARM"
                    )
                raise RuntimeError(
                    f"refusing to send CLI key {data!r} on {self.name}: "
                    f"b/B is the find-me beacon, k/K is I2C quiesce+reboot"
                )
        if self._closed:
            raise RuntimeError(f"{self.name} port logger is closed")
        note = f"[{ts()}] >>> {data!r}\n".encode()
        with self._lock:
            if not self._at_bol:
                self._fh.write(b"\n")
            self._at_bol = True
            self._fh.write(note)
            self._fh.flush()
        self.ser.write(data)
        self.ser.flush()

    def snapshot_text(self) -> str:
        return self.snapshot_from(0)

    def snapshot_from(self, origin: int) -> str:
        with self._lock:
            blob = bytes(self.raw[origin:]) if 0 <= origin <= len(self.raw) else b""
        clean = _ANSI_RE.sub(b"", blob)
        return clean.decode("utf-8", errors="replace")

    def mark(self) -> int:
        with self._lock:
            return len(self.raw)

    def stop(self) -> None:
        self._closed = True
        self._stop.set()
        if self._thr.ident is not None:
            self._thr.join(timeout=2.0)
        try:
            self._fh.close()
        except OSError:
            pass



def _reopen_cdc_with_retry(
    pick: BoardPick,
    attempts: int = 6,
    delay_s: float = 0.35,
    open_fn=None,
    ports_fn=None,
    sleep_fn=time.sleep,
) -> tuple[str, serial.Serial]:
    open_cb = open_cdc if open_fn is None else open_fn
    ports_cb = attached_ports if ports_fn is None else ports_fn
    last_exc: Exception | None = None
    for idx in range(attempts):
        port = ports_cb().get(pick.serial.upper(), pick.port)
        try:
            return port, open_cb(port)
        except (serial.SerialException, OSError, PermissionError) as exc:
            last_exc = exc
            if idx + 1 < attempts:
                sleep_fn(delay_s)
    assert last_exc is not None
    raise last_exc



@dataclass
class Bench:
    veh: PortLogger
    stn: PortLogger
    deadline: float
    key_gap_s: float = 0.45
    steps: list[Step] = field(default_factory=list)
    # Station log position at the end of the last check (RSSI/SNR window).
    stn_mark: int = 0
    # For reboot_role (W2b checks): the board picks, the picotool to use, a
    # stand-in for the reset (host tests) and the number of resets so far.
    picks: dict | None = None
    picotool: str = "picotool"
    reboot_fn: object = None
    reboots: int = 0
    # Seq of the last DISARM ACK'd by send_disarm (R-60). None after a reboot:
    # a session restart can start the seq count again.
    last_ack_seq: int | None = None

    def remain(self) -> float:
        return max(0.0, self.deadline - time.monotonic())

    def cap(self, seconds: float) -> float:
        return min(seconds, self.remain())

    def log(self, msg: str) -> None:
        print(msg, flush=True)

    def record(self, name: str, ok: bool, detail: str) -> Step:
        window = self.stn.snapshot_from(self.stn_mark)
        self.stn_mark = self.stn.mark()
        step = Step(name, ok, detail, rf=bench_record.last_rssi_snr(window))
        self.steps.append(step)
        status = "PASS" if ok else "FAIL"
        self.log(f"STEP {name}: {status}  {detail}")
        self.log(f"  station RSSI/SNR during {name}: {step.rf or 'none seen'}")
        return step

    def wait(self, timeout: float, pred, label: str) -> bool:
        timeout = self.cap(timeout)
        if timeout <= 0:
            return False
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return True
            time.sleep(0.05)
        self.log(f"  timeout ({timeout:.0f}s) waiting for {label}")
        return False

    def send_stn(self, keys: str, after: float | None = None) -> None:
        gap = self.key_gap_s if after is None else after
        for ch in keys:
            self.stn.send(ch.encode("ascii"))
            time.sleep(gap)

    def send_veh(self, keys: str, after: float | None = None) -> None:
        gap = self.key_gap_s if after is None else after
        for ch in keys:
            self.veh.send(ch.encode("ascii"))
            time.sleep(gap)

    def stn_on_pad(self, text: str | None = None) -> bool:
        t = self.stn.snapshot_text() if text is None else text
        # After x, enter_cli_menu prints "Station RX" and help, then [main].
        menu = max(t.rfind("Station RX"), t.rfind("[main]"), t.rfind("[settings]"),
                   t.rfind("[debug]"), t.rfind("[clock]"), t.rfind("[gps]"))
        pad = max(t.rfind("=== RocketChip Ground Station ==="),
                  t.rfind("'x' menu"))
        return pad >= 0 and pad > menu

    def enter_station_settings(self, timeout: float = 8.0) -> bool:
        """Leave the ANSI pad if needed, then open the settings menu."""
        text = self.stn.snapshot_text()
        if "[settings]" in text[text.rfind("[main]") if "[main]" in text else 0:]:
            # In settings if the latest prompt is [settings], not a later [main].
            last_settings = text.rfind("[settings]")
            last_main = text.rfind("[main]")
            last_pad = max(text.rfind("=== RocketChip Ground Station ==="),
                           text.rfind("'x' menu"))
            if last_settings > last_main and last_settings > last_pad:
                return True
        if self.stn_on_pad(text):
            mark = self.stn.mark()
            self.send_stn("x")
            if not self.wait(
                timeout,
                lambda: (
                    "[main]" in self.stn.snapshot_from(mark)
                    or "Station RX" in self.stn.snapshot_from(mark)
                ),
                "station menu after x",
            ):
                return False
        mark = self.stn.mark()
        self.send_stn("s")
        return self.wait(
            timeout,
            lambda: "[settings]" in self.stn.snapshot_from(mark),
            "[settings] prompt",
        )

    def return_station_main(self, timeout: float = 6.0) -> bool:
        text = self.stn.snapshot_text()
        if self.stn_on_pad(text):
            mark = self.stn.mark()
            self.send_stn("x")
            return self.wait(
                timeout,
                lambda: "[main]" in self.stn.snapshot_from(mark)
                or "Station RX" in self.stn.snapshot_from(mark),
                "station menu after x",
            )
        last_settings = text.rfind("[settings]")
        last_main = text.rfind("[main]")
        last_debug = text.rfind("[debug]")
        if last_settings > last_main or last_debug > last_main:
            mark = self.stn.mark()
            self.send_stn("z")
            return self.wait(
                timeout,
                lambda: "[main]" in self.stn.snapshot_from(mark),
                "[main] after z",
            )
        return True

    def vehicle_t(self) -> str:
        """Send t on the vehicle. Wait for the last line (LINK) so the PA
        and CFG lines are in the text that comes back."""
        mark = self.veh.mark()
        self.send_veh("t")
        self.wait(
            3.0,
            lambda: "LINK delivered=" in self.veh.snapshot_from(mark),
            "vehicle CLI t (LINK line)",
        )
        return self.veh.snapshot_from(mark)

    def station_t(self) -> str:
        if not self.return_station_main():
            return ""
        mark = self.stn.mark()
        self.send_stn("t")
        self.wait(
            3.0,
            lambda: "LINK delivered=" in self.stn.snapshot_from(mark),
            "station CLI t (LINK line)",
        )
        return self.stn.snapshot_from(mark)

    def station_rx_status(self, timeout: float = 6.0) -> str:
        """Station debug q then s (RX status): cli_print_station_status.
        From the pad: x to [main], q to [debug], s. Returns to [main] with z.
        This is the CLI output that prints the station COP-P line and
        Last: N.Ds ago. Station t does not print COP-P."""
        if not self.return_station_main(timeout):
            return ""
        mark = self.stn.mark()
        self.send_stn("q")
        if not self.wait(
            timeout,
            lambda: "[debug]" in self.stn.snapshot_from(mark),
            "station [debug] after q",
        ):
            return ""
        mark = self.stn.mark()
        self.send_stn("s")
        self.wait(
            timeout,
            lambda: (
                "=== RocketChip Station ===" in self.stn.snapshot_from(mark)
                or "COP-P:" in self.stn.snapshot_from(mark)
                or "Radio: not initialized" in self.stn.snapshot_from(mark)
            ),
            "station RX status after debug s",
        )
        text = self.stn.snapshot_from(mark)
        back = self.stn.mark()
        self.send_stn("z")
        self.wait(
            timeout,
            lambda: "[main]" in self.stn.snapshot_from(back),
            "[main] after z from debug",
        )
        return text

    def vehicle_menu(self, timeout: float = 4.0) -> str | None:
        """Name of the vehicle menu from its newest prompt. h is help in
        every menu, so it is safe and gives a fresh prompt."""
        mark = self.veh.mark()
        self.send_veh("h")
        self.wait(
            timeout,
            lambda: PROMPT_RE.search(self.veh.snapshot_from(mark)) is not None,
            "vehicle prompt after h",
        )
        hits = PROMPT_RE.findall(self.veh.snapshot_from(mark)) or \
            PROMPT_RE.findall(self.veh.snapshot_text())
        return hits[-1] if hits else None

    def vehicle_to_main(self, timeout: float = 4.0) -> bool:
        """True when the vehicle is at [main]. Leaves debug, settings,
        flight, clock and gps with z. Does not leave the cal menu (back is x
        there, and cal has write keys), so that case returns False."""
        menu = self.vehicle_menu(timeout)
        if menu == "main":
            return True
        if menu in ("debug", "settings", "flight", "clock", "gps"):
            mark = self.veh.mark()
            self.send_veh("z")
            return self.wait(
                timeout,
                lambda: "[main]" in self.veh.snapshot_from(mark),
                "[main] after z",
            )
        return False

    def reboot_role(self, role: str) -> str | None:
        """Reset the MCU of ONE board (picotool reboot -f --ser, verified the
        way mcu_reset does) and reopen its port with a new logger. The other
        board is not touched. None on success, else the reason."""
        self.last_ack_seq = None
        if self.picks is None:
            return "no board picks (reboot_role needs a live run)"
        pick = self.picks[role]
        if not pick.serial:
            return (f"{role}: no USB serial, so picotool cannot pick the "
                    f"board (name it in boards.local.json or --{role}-serial)")
        old = self.veh if role == "vehicle" else self.stn
        old.stop()
        try:
            old.ser.close()
        except OSError:
            pass
        if self.reboot_fn is not None:
            reboot = self.reboot_fn
        else:
            from radio_link_bench.cli import picotool_reboot_fn
            reboot = picotool_reboot_fn(self.picotool)
        why = None
        if not reboot(role, pick.serial, pick.port):
            why = f"{role} board {pick.serial}: reset not verified (see above)"
        try:
            port, ser = _reopen_cdc_with_retry(pick)
        except (serial.SerialException, OSError, PermissionError) as exc:
            return f"{role}: could not reopen {pick.port} after the reset: {exc}"
        pick.port = port
        self.reboots += 1
        base = old.path[:-4] if old.path.endswith(".txt") else old.path
        new = PortLogger(old.name, ser, f"{base}.reboot{self.reboots}.txt")
        new.start()
        if role == "vehicle":
            self.veh = new
        else:
            self.stn = new
            self.stn_mark = 0
        return why

