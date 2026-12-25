#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2025-2026 Rocket Chip Project
"""
RocketChip Flight Log Decoder (Format 3 CCSDS Space Packets & SPG1 v1-v3 Pages)

Supports:
  - Serial list ('g') and non-blocking binary LOGDUMP download ('d') over USB CDC
  - Offline decoding of raw 256-byte SPG1 page binaries (Formats 1, 2, and 3)
  - Offline decoding of captured binary LOGDUMP streams and historical hex LOGDUMP text
  - Raw concatenated CCSDS Space Packet (.ccsds) export for Yamcs XTCE 1.2 ingest

Usage:
    python decode_flight_log.py --port COM5 --list
    python decode_flight_log.py --port COM5 --flight 1 --output flight1.csv --ccsds-out flight1.ccsds
    python decode_flight_log.py --decode raw.bin --output decoded.csv --ccsds-out flight.ccsds
"""

from __future__ import annotations

import argparse
import csv
import os
import re
import struct
import sys
import time
import zlib

_SCRIPTS_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, _SCRIPTS_DIR)

from _rc_test_common import (  # noqa: E402
    Banner,
    TARGET_VEHICLE_ANY,
    find_target_port,
    open_classified_port,
)
from log_format3_spec_gen import (  # noqa: E402
    APID_SPECS,
    LOG_EVENT_NAMES as V3_EVENT_NAMES,
    decode_space_packet_sdu,
)

# ---------------------------------------------------------------------------
# SPG1 Page Constants (src/logging/sensor_page_log.h)
# ---------------------------------------------------------------------------

SPG1_PAGE_BYTES = 256
SPG1_HEADER_BYTES = 12
SPG1_TRAILER_BYTES = 8
SPG1_PAYLOAD_BYTES = SPG1_PAGE_BYTES - SPG1_HEADER_BYTES - SPG1_TRAILER_BYTES
SPG1_MAGIC = 0x31475053  # "SPG1" little-endian
SPG1_VERSIONS = (1, 2, 3)
SPG1_ERASED = b"\xff" * SPG1_PAGE_BYTES

SPG1_LEGACY_RECORDS = {
    1: {
        1: ("session", "<IBBHHB"),
        2: ("imu", "<Ihhhhhhh"),
        3: ("baro", "<Iff"),
        4: ("mag", "<Ihhh"),
        5: ("status", "<III"),
    },
    2: {
        1: ("session", "<IBBBBBBBBBHI"),
        2: ("imu", "<IHhhhhhhh"),
        3: ("baro", "<Iff"),
        4: ("mag", "<Ihhh"),
        5: ("status", "<IIIIIIHBHH"),
        6: ("trigger", "<IBHI"),
    },
}

ACCEL_LSB_PER_G = [16384.0, 8192.0, 4096.0, 2048.0]
GYRO_LSB_PER_DPS = [131.0, 65.5, 32.8, 16.4]
IMU_TEMP_SENS = 333.87
IMU_TEMP_OFFSET_C = 21.0
MAG_UT_PER_LSB = 0.15

SPG1_CSV_COLUMNS = [
    "session", "page_seq", "format", "page_flags", "apid", "packet_name",
    "seq_count", "t_s", "cuc_l1_tai_s",
    "imu_sample", "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps",
    "pressure_pa", "baro_temp_c",
    "mx_ut", "my_ut", "mz_ut",
    "event_id", "event_name", "event_d0", "event_d1", "event_d2", "event_d3",
    "flight_state", "health", "baro_alt_m", "battery_mv",
    "i2c_errors", "dropped_records", "imu_gaps",
    "flash_prog_max_us", "core0_wcet_max_us", "fault_mask", "logger_state",
    "fw_git_hash", "reset_reason", "imu_odr_hz", "baro_hz",
]


def crc32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def is_spg1_stream(data: bytes) -> bool:
    """True if binary buffer looks like 256-byte SPG1 pages (or erased prefix + SPG1)."""
    if len(data) < SPG1_PAGE_BYTES or (len(data) % SPG1_PAGE_BYTES) != 0:
        return False
    for off in range(0, min(len(data), SPG1_PAGE_BYTES * 64), SPG1_PAGE_BYTES):
        page = data[off:off + SPG1_PAGE_BYTES]
        if page == SPG1_ERASED:
            continue
        magic = struct.unpack_from("<I", page, 0)[0]
        return magic == SPG1_MAGIC
    return False


def spg1_page_valid(page: bytes) -> bool:
    if len(page) != SPG1_PAGE_BYTES:
        return False
    magic, version = struct.unpack_from("<IB", page, 0)
    used, _count, crc = struct.unpack_from("<HHI", page, SPG1_PAGE_BYTES - SPG1_TRAILER_BYTES)
    return (
        magic == SPG1_MAGIC
        and version in SPG1_VERSIONS
        and used <= SPG1_PAYLOAD_BYTES
        and crc == crc32(page[:SPG1_PAGE_BYTES - 4])
    )


def _spg1_is_torn(pages: list[bytes], index: int) -> bool:
    """A bad page is torn if no later valid page exists or the next one starts seq 0."""
    for page in pages[index + 1:]:
        if page == SPG1_ERASED:
            continue
        return spg1_page_valid(page) and struct.unpack_from("<I", page, 8)[0] == 0
    return True


# ---------------------------------------------------------------------------
# LOGDUMP Stream Parsers (Binary Format 3 & Legacy Hex Bringup)
# ---------------------------------------------------------------------------

def parse_logdump_binary(raw: bytes) -> bytes | None:
    """Extract raw SPG1 page payload from a binary LOGDUMP BEGIN/END stream.

    Wire format (src/logging/log_page_download.cpp):
        LOGDUMP BEGIN <session_id> <page_count> <total_bytes>\\n
        <total_bytes of raw 256 B SPG1 pages>
        LOGDUMP END <crc32_hex>\\n
    """
    marker = b"LOGDUMP BEGIN "
    idx = raw.find(marker)
    if idx < 0:
        return None
    nl = raw.find(b"\n", idx)
    if nl < 0:
        raise ValueError("Unterminated LOGDUMP BEGIN header")
    header_tokens = raw[idx:nl].decode("ascii", errors="replace").strip().split()
    if len(header_tokens) != 5 or "=" in header_tokens[2]:
        return None
    _sid = int(header_tokens[2])
    _page_count = int(header_tokens[3])
    total_bytes = int(header_tokens[4])

    payload_start = nl + 1
    payload_end = payload_start + total_bytes
    if len(raw) < payload_end:
        raise ValueError(
            f"Truncated binary LOGDUMP payload: got {len(raw) - payload_start} B, expected {total_bytes} B"
        )
    payload = raw[payload_start:payload_end]

    trailer = raw[payload_end:].decode("ascii", errors="replace")
    m_err = re.search(r"LOGDUMP ERR\s+(\S+)\s+(\d+)", trailer)
    if m_err:
        raise ValueError(f"Device reported LOGDUMP ERR {m_err.group(1)} at {m_err.group(2)} B")
    m_end = re.search(r"LOGDUMP END\s+([0-9A-Fa-f]{8})", trailer)
    if not m_end:
        raise ValueError("Missing LOGDUMP END <crc32> footer")
    expected_crc = int(m_end.group(1), 16)
    actual_crc = crc32(payload)
    if actual_crc != expected_crc:
        raise ValueError(f"LOGDUMP CRC-32 mismatch: got 0x{actual_crc:08X}, expected 0x{expected_crc:08X}")
    return payload


def parse_logdump_text(text: str) -> bytes | None:
    """Parse historical hex 'LOGDUMP BEGIN offset=... length=...' text, if present."""
    if "LOGDUMP BEGIN" not in text:
        return None
    begin = None
    end = None
    chunks: dict[int, bytes] = {}
    line_re = re.compile(r"^([0-9A-Fa-f]{6}):([0-9A-Fa-f]+)\s*$")
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if line.startswith("LOGDUMP BEGIN"):
            parts = line.split()[2:]
            if not parts or "=" not in parts[0]:
                return None
            begin = dict(kv.split("=") for kv in parts)
            chunks = {}
            end = None
        elif line.startswith("LOGDUMP END") and begin is not None:
            end = dict(kv.split("=") for kv in line.split()[2:])
        elif begin is not None and end is None:
            m = line_re.match(line)
            if m:
                chunks[int(m.group(1), 16)] = bytes.fromhex(m.group(2))
    if begin is None or end is None:
        raise ValueError("Incomplete hex LOGDUMP BEGIN/END block")
    start = int(begin["offset"], 16)
    length = int(begin["length"])
    data = bytearray()
    for off in sorted(chunks):
        if off != start + len(data):
            raise ValueError(f"Gap in LOGDUMP at 0x{start + len(data):06X}")
        data += chunks[off]
    out = bytes(data[:length])
    if len(out) != length or int(end["length"]) != length:
        raise ValueError(f"LOGDUMP length mismatch: {len(out)} vs {length}")
    if crc32(out) != int(end["crc32"], 16):
        raise ValueError("LOGDUMP CRC-32 mismatch")
    return out


# ---------------------------------------------------------------------------
# SPG1 Page Decoder (Formats 1, 2, and 3)
# ---------------------------------------------------------------------------

def _decode_spg1_legacy_page(
    version: int, sid: int, seq: int, pflags: int, payload: bytes,
    sess: dict, rows: list[dict], stats: dict,
) -> None:
    recs = SPG1_LEGACY_RECORDS[version]
    pos = 0
    while pos < len(payload):
        tag = payload[pos]
        pos += 1
        if tag not in recs:
            break
        rname, fmt = recs[tag]
        rsize = struct.calcsize(fmt)
        if pos + rsize > len(payload):
            break
        vals = struct.unpack_from(fmt, payload, pos)
        pos += rsize
        stats["packets"] += 1
        sess["packets"] += 1
        row = {
            "session": sid, "page_seq": seq, "format": version,
            "page_flags": f"0x{pflags:02X}", "apid": "",
            "packet_name": f"v{version}_{rname}", "seq_count": "",
            "t_s": f"{vals[0] / 1e6:.6f}",
        }
        if rname == "session":
            sess["accel_fs"] = vals[1] & 3
            sess["gyro_fs"] = vals[2] & 3
        elif rname == "imu":
            a_lsb = ACCEL_LSB_PER_G[sess["accel_fs"]]
            g_lsb = GYRO_LSB_PER_DPS[sess["gyro_fs"]]
            idx0 = 2 if version == 2 else 1
            row.update(
                imu_sample=vals[1] if version == 2 else "",
                ax_g=f"{vals[idx0 + 0] / a_lsb:.5f}",
                ay_g=f"{vals[idx0 + 1] / a_lsb:.5f}",
                az_g=f"{vals[idx0 + 2] / a_lsb:.5f}",
                gx_dps=f"{vals[idx0 + 3] / g_lsb:.4f}",
                gy_dps=f"{vals[idx0 + 4] / g_lsb:.4f}",
                gz_dps=f"{vals[idx0 + 5] / g_lsb:.4f}",
            )
            sess["imu_samples"] += 1
        elif rname == "baro":
            row.update(pressure_pa=f"{vals[1]:.2f}", baro_temp_c=f"{vals[2]:.2f}")
            sess["baro"] += 1
        elif rname == "mag":
            row.update(
                mx_ut=f"{vals[1] * MAG_UT_PER_LSB:.3f}",
                my_ut=f"{vals[2] * MAG_UT_PER_LSB:.3f}",
                mz_ut=f"{vals[3] * MAG_UT_PER_LSB:.3f}",
            )
        rows.append(row)


def decode_spg1_pages(
    data: bytes,
    output_path: str | None = None,
    ccsds_out_path: str | None = None,
) -> dict:
    """Decode SPG1 pages (Formats 1, 2, and 3) into SI rows and optional .ccsds stream."""
    stats: dict = {
        "valid_pages": 0,
        "erased_pages": 0,
        "torn_pages": 0,
        "bad_pages": 0,
        "packets": 0,
        "rows": 0,
        "sessions": {},
    }
    pages = [data[i:i + SPG1_PAGE_BYTES] for i in range(0, len(data), SPG1_PAGE_BYTES)]
    rows: list[dict] = []
    ccsds_stream = bytearray()

    for idx, page in enumerate(pages):
        if len(page) != SPG1_PAGE_BYTES:
            stats["bad_pages"] += 1
            continue
        if page == SPG1_ERASED:
            stats["erased_pages"] += 1
            continue
        if not spg1_page_valid(page):
            if _spg1_is_torn(pages, idx):
                stats["torn_pages"] += 1
            else:
                stats["bad_pages"] += 1
            continue

        stats["valid_pages"] += 1
        _magic, version, pflags, sid, seq = struct.unpack_from("<IBBHI", page, 0)
        used, _count, _crc = struct.unpack_from("<HHI", page, SPG1_PAGE_BYTES - SPG1_TRAILER_BYTES)
        payload = page[SPG1_HEADER_BYTES:SPG1_HEADER_BYTES + used]

        sess = stats["sessions"].setdefault(
            sid,
            {
                "format": version,
                "pages": 0,
                "packets": 0,
                "imu_samples": 0,
                "baro": 0,
                "events": 0,
                "accel_fs": 3,
                "gyro_fs": 3,
            },
        )
        sess["pages"] += 1

        if version in (1, 2):
            _decode_spg1_legacy_page(version, sid, seq, pflags, payload, sess, rows, stats)
            continue

        # Format 3: concatenated CCSDS 133.0-B-2 Space Packets
        pos = 0
        while pos + 6 <= len(payload):
            w0, w1, data_len = struct.unpack_from(">HHH", payload, pos)
            pkt_len = 6 + data_len + 1
            if pos + pkt_len > len(payload):
                stats["bad_pages"] += 1
                break
            pkt = payload[pos:pos + pkt_len]
            pos += pkt_len
            ccsds_stream += pkt

            apid = w0 & 0x07FF
            seq_count = w1 & 0x3FFF
            sdu = pkt[6:]
            spec = APID_SPECS.get(apid)
            pname, fields = decode_space_packet_sdu(apid, sdu) if spec else (f"APID_0x{apid:03X}", {})
            stats["packets"] += 1
            sess["packets"] += 1
            t_s = ""
            if "cuc_l2_coarse_s" in fields and "cuc_l2_fine" in fields:
                t_val = fields["cuc_l2_coarse_s"] + (fields["cuc_l2_fine"] / 65536.0)
                t_s = f"{t_val:.6f}"

            base_row = {
                "session": sid,
                "page_seq": seq,
                "format": version,
                "page_flags": f"0x{pflags:02X}",
                "apid": f"0x{apid:03X}",
                "packet_name": pname,
                "seq_count": seq_count,
                "t_s": t_s,
            }

            if apid == 0x010:
                sess["accel_fs"] = fields["sess_accel_fs_sel"] & 3
                sess["gyro_fs"] = fields["sess_gyro_fs_sel"] & 3
                base_row.update(
                    cuc_l1_tai_s=fields["sess_cuc_l1_tai_epoch_s"],
                    fw_git_hash=f"0x{fields['sess_fw_git_hash']:08X}",
                    reset_reason=f"0x{fields['sess_reset_reason']:08X}",
                    imu_odr_hz=fields["sess_imu_odr_hz"],
                    baro_hz=fields["sess_baro_hz"],
                )
                rows.append(base_row)
            elif apid == 0x011:
                a_lsb = ACCEL_LSB_PER_G[sess["accel_fs"]]
                g_lsb = GYRO_LSB_PER_DPS[sess["gyro_fs"]]
                base_t = fields["cuc_l2_coarse_s"] + (fields["cuc_l2_fine"] / 65536.0)
                period_s = fields["imu_period_us"] / 1e6
                cur_seq = fields["imu_first_sample_seq"]
                dt_accum = 0.0
                for s_idx, smp in enumerate(fields["imu_samples"]):
                    if s_idx > 0:
                        dt_accum += smp["delta_ticks"] * period_s
                        cur_seq = (cur_seq + smp["delta_ticks"]) & 0xFFFF
                    r = dict(base_row)
                    r.update(
                        t_s=f"{base_t + dt_accum:.6f}",
                        imu_sample=cur_seq,
                        ax_g=f"{smp['ax'] / a_lsb:.5f}",
                        ay_g=f"{smp['ay'] / a_lsb:.5f}",
                        az_g=f"{smp['az'] / a_lsb:.5f}",
                        gx_dps=f"{smp['gx'] / g_lsb:.4f}",
                        gy_dps=f"{smp['gy'] / g_lsb:.4f}",
                        gz_dps=f"{smp['gz'] / g_lsb:.4f}",
                    )
                    rows.append(r)
                    sess["imu_samples"] += 1
            elif apid == 0x012:
                base_row.update(
                    pressure_pa=f"{fields['baro_pressure_pa']:.2f}",
                    baro_temp_c=f"{fields['baro_temp_c']:.2f}",
                )
                rows.append(base_row)
                sess["baro"] += 1
            elif apid == 0x013:
                base_row.update(
                    mx_ut=f"{fields['mag_raw_x'] * MAG_UT_PER_LSB:.3f}",
                    my_ut=f"{fields['mag_raw_y'] * MAG_UT_PER_LSB:.3f}",
                    mz_ut=f"{fields['mag_raw_z'] * MAG_UT_PER_LSB:.3f}",
                )
                rows.append(base_row)
            elif apid == 0x014:
                base_row.update(
                    i2c_errors=fields["status_i2c_errors"],
                    dropped_records=fields["status_dropped_records"],
                    imu_gaps=fields["status_imu_gaps"],
                    flash_prog_max_us=fields["status_flash_prog_max_us"],
                    core0_wcet_max_us=fields["status_core0_wcet_max_us"],
                    fault_mask=f"0x{fields['status_fault_mask']:02X}",
                    logger_state=fields["status_logger_state"],
                )
                rows.append(base_row)
            elif apid == 0x015:
                eid = fields["event_id"]
                base_row.update(
                    event_id=eid,
                    event_name=V3_EVENT_NAMES.get(eid, f"EVENT_{eid}"),
                    event_d0=fields["event_d0"],
                    event_d1=fields["event_d1"],
                    event_d2=fields["event_d2"],
                    event_d3=fields["event_d3"],
                )
                rows.append(base_row)
                sess["events"] += 1
            elif apid == 0x001:
                base_row.update(
                    cuc_l1_tai_s=fields["cuc_l1_tai_s"],
                    flight_state=fields["flight_state"],
                    health=f"0x{fields['health']:02X}",
                    baro_alt_m=f"{fields['baro_alt_mm'] / 1000.0:.3f}",
                    battery_mv=fields["battery_mv"],
                )
                rows.append(base_row)
            else:
                rows.append(base_row)

    stats["rows"] = len(rows)
    if output_path:
        with open(output_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=SPG1_CSV_COLUMNS)
            writer.writeheader()
            for r in rows:
                writer.writerow(r)
        print(f"Wrote {len(rows)} SPG1 rows to {output_path}")

    if ccsds_out_path:
        with open(ccsds_out_path, "wb") as f:
            f.write(ccsds_stream)
        print(f"Wrote {len(ccsds_stream)} bytes raw CCSDS Space Packets to {ccsds_out_path}")

    print(
        f"SPG1: {stats['valid_pages']} valid pages, {stats['erased_pages']} erased, "
        f"{stats['torn_pages']} torn, {stats['bad_pages']} bad, "
        f"{stats['packets']} packets, {stats['rows']} CSV rows"
    )
    for sid, sinfo in sorted(stats["sessions"].items()):
        print(
            f"  session {sid} (fmt v{sinfo['format']}): {sinfo['pages']} pages, "
            f"{sinfo['packets']} pkts, {sinfo['imu_samples']} IMU, "
            f"{sinfo['baro']} baro, {sinfo['events']} events"
        )
    return stats


# ---------------------------------------------------------------------------
# Serial Operations (CLI 'g' list, 'd' binary LOGDUMP download)
# ---------------------------------------------------------------------------

def serial_list_flights(port) -> str:
    """Send 'g' to list stored Format 3 flight sessions."""
    time.sleep(0.5)
    port.read(8192)
    time.sleep(0.1)
    port.write(b"g")
    time.sleep(1.0)
    data = port.read(8192)
    text = data.decode("utf-8", errors="replace")
    try:
        print(text)
    except UnicodeEncodeError:
        print(text.encode("ascii", errors="replace").decode("ascii"))
    return text


def serial_download_flight(
    port,
    flight_num: int,
    output_path: str | None = None,
    raw_path: str | None = None,
    ccsds_out_path: str | None = None,
) -> int:
    """Download flight N via CLI 'd' (binary LOGDUMP BEGIN/END + CRC-32)."""
    time.sleep(0.5)
    port.read(8192)
    time.sleep(0.1)

    port.write(b"d")
    time.sleep(0.3)
    prompt = port.read(4096).decode("utf-8", errors="replace")
    if "No flights" in prompt:
        print("Device reports no flights stored.")
        return 1

    port.write(f"{flight_num}\r\n".encode("ascii"))

    buf = bytearray()
    deadline = time.monotonic() + 120.0
    total_expected: int | None = None
    payload_start: int | None = None

    while time.monotonic() < deadline:
        chunk = port.read(4096)
        if chunk:
            buf.extend(chunk)
            if total_expected is None and b"LOGDUMP BEGIN " in buf:
                idx = buf.find(b"LOGDUMP BEGIN ")
                nl = buf.find(b"\n", idx)
                if nl >= 0:
                    toks = buf[idx:nl].decode("ascii", errors="replace").strip().split()
                    if len(toks) == 5:
                        total_expected = int(toks[4])
                        payload_start = nl + 1
            if payload_start is not None and total_expected is not None:
                if len(buf) >= payload_start + total_expected:
                    tail = bytes(buf[payload_start + total_expected:])
                    if b"LOGDUMP END " in tail and b"\n" in tail[tail.find(b"LOGDUMP END "):]:
                        break
            if b"LOGDUMP ERR " in buf and b"\n" in buf[buf.find(b"LOGDUMP ERR "):]:
                break
        elif total_expected is None and (b"Invalid flight" in buf or b"Busy" in buf):
            print(buf.decode("utf-8", errors="replace").strip())
            return 1

    payload = parse_logdump_binary(bytes(buf))
    if payload is None:
        print(f"Did not receive valid LOGDUMP stream ({len(buf)} bytes captured).")
        return 1

    if raw_path:
        with open(raw_path, "wb") as f:
            f.write(payload)
        print(f"Saved {len(payload)} bytes raw SPG1 pages to {raw_path}")

    csv_path = output_path if output_path else f"flight{flight_num}.csv"
    stats = decode_spg1_pages(payload, csv_path, ccsds_out_path)
    return 0 if stats["bad_pages"] == 0 else 1


def serial_interactive(
    port,
    output_path: str | None = None,
    raw_path: str | None = None,
    ccsds_out_path: str | None = None,
) -> int:
    text = serial_list_flights(port)
    if "No flights stored" in text:
        return 0
    choice = input("Flight # to download (or Enter to quit): ").strip()
    if not choice:
        return 0
    flight_num = int(choice)
    csv_path = output_path if output_path else f"flight{flight_num}.csv"
    bin_path = raw_path if raw_path else f"flight{flight_num}.bin"
    return serial_download_flight(port, flight_num, csv_path, bin_path, ccsds_out_path)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="RocketChip Format 3 Flight Log Decoder",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument("--port", help="Serial port (e.g. COM5, /dev/ttyACM0)")
    parser.add_argument("--list", action="store_true", help="List flights on device")
    parser.add_argument("--flight", type=int, help="Download and decode flight N from device")
    parser.add_argument("--decode", metavar="FILE", help="Decode SPG1 binary or LOGDUMP capture offline")
    parser.add_argument("--output", "-o", metavar="FILE", help="Output CSV path")
    parser.add_argument("--ccsds-out", metavar="FILE", help="Export raw CCSDS Space Packets (.ccsds)")
    parser.add_argument("--raw", metavar="FILE", help="Save raw SPG1 binary (with --flight)")
    args = parser.parse_args()

    if args.decode:
        if not os.path.exists(args.decode):
            print(f"File not found: {args.decode}")
            return 1
        with open(args.decode, "rb") as f:
            data = f.read()
        if b"LOGDUMP BEGIN" in data:
            parsed = parse_logdump_binary(data)
            if parsed is None:
                parsed = parse_logdump_text(data.decode("utf-8", errors="replace"))
            if parsed is not None:
                data = parsed
        if not is_spg1_stream(data):
            print(f"Error: {args.decode} ({len(data)} bytes) is not a valid SPG1 page stream.")
            return 1
        stats = decode_spg1_pages(data, args.output, args.ccsds_out)
        return 0 if stats["bad_pages"] == 0 else 1

    try:
        import serial  # noqa: F401
    except ImportError:
        print("pyserial required: pip install pyserial")
        return 1

    port_name, meta = find_target_port(TARGET_VEHICLE_ANY, override=args.port, verbose=True)
    if port_name is None:
        print(f"No vehicle port: {meta}\n  Plug the vehicle or pass --port.")
        return 2
    if not isinstance(meta, Banner):
        print("ERROR: internal: expected Banner from find_target_port")
        return 2

    print(f"Using {port_name} ({meta.short_summary()})")
    with open_classified_port(port_name, target=TARGET_VEHICLE_ANY, timeout=10.0) as port:
        if args.list:
            serial_list_flights(port)
            return 0
        if args.flight is not None:
            return serial_download_flight(port, args.flight, args.output, args.raw, args.ccsds_out)
        return serial_interactive(port, args.output, args.raw, args.ccsds_out)


if __name__ == "__main__":
    raise SystemExit(main())
