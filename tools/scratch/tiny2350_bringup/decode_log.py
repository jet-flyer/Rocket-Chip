#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Rocket Chip Project
"""Decode a captured 'd' log dump into CSV (format: src/logging/sensor_page_log.h).

Usage: python decode_log.py capture.txt out.csv
Reads page formats 1 and 2. Exit 0 when the dump is complete and every
non-erased page passes its CRC, except a torn page (power cut mid-program):
a bad page that is the last page of the dump or is followed by a new session
(seq 0) is reported and skipped. Prints a per-session summary (samples,
sample-counter gaps, trigger, config readback, faults).
"""

import csv
import re
import struct
import sys
import zlib

PAGE_BYTES = 256
HEADER_BYTES = 12
TRAILER_BYTES = 8
PAYLOAD_BYTES = PAGE_BYTES - HEADER_BYTES - TRAILER_BYTES
PAGE_MAGIC = 0x31475053
VERSIONS = (1, 2)
ERASED = b"\xff" * PAGE_BYTES

# Per format: type tag -> (name, struct format of the body after the tag).
RECORDS = {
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

# ICM-20948 DS-000189 full-scale steps (index = FS_SEL), matching icm20948.cpp.
ACCEL_LSB_PER_G = [16384.0, 8192.0, 4096.0, 2048.0]
GYRO_LSB_PER_DPS = [131.0, 65.5, 32.8, 16.4]
TEMP_SENSITIVITY = 333.87  # DS-000189, raw -> degC: raw / 333.87 + 21
TEMP_OFFSET_C = 21.0
MAG_UT_PER_LSB = 0.15  # AK09916
ODR_BASE_HZ = 1125.0  # DS-000189 Tables 16/18: 1125 / (1 + div)
TRIGGER_REASONS = {1: "accel", 2: "manual"}
FAULT_BITS = [(0x01, "imu_read"), (0x02, "baro_read"), (0x04, "bus_recover"),
              (0x08, "imu_down"), (0x10, "baro_down"), (0x20, "dropped"),
              (0x40, "baro_reject")]

COLUMNS = ["session", "page_seq", "format", "type", "t_us",
           "imu_sample", "imu_gap",
           "ax_raw", "ay_raw", "az_raw", "gx_raw", "gy_raw", "gz_raw", "temp_raw",
           "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps", "imu_temp_c",
           "accel_overrange", "gyro_overrange_flag",
           "pressure_pa", "baro_temp_c",
           "mx_raw", "my_raw", "mz_raw", "mx_ut", "my_ut", "mz_ut",
           "boot_flags", "reset_reason", "sensors", "accel_fs", "gyro_fs",
           "gyro_smplrt_div", "gyro_config1", "accel_smplrt_div1", "accel_smplrt_div2",
           "accel_config", "imu_odr_hz", "imu_hz", "baro_hz",
           "i2c_errors", "dropped_records", "imu_gaps", "accel_overrange_count",
           "gyro_overrange_count", "i2c_recoveries", "faults",
           "baro_range_rejects", "baro_settle_discards",
           "trigger_reason", "pretrigger_records", "above_since_us"]


def read_dump(path):
    """Return (bytes, start_offset) from a capture, verifying length and CRC."""
    begin = None
    end = None
    chunks = {}
    line_re = re.compile(r"^([0-9A-Fa-f]{6}):([0-9A-Fa-f]+)\s*$")
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if line.startswith("LOGDUMP BEGIN"):
                begin = dict(kv.split("=") for kv in line.split()[2:])
                chunks = {}
                end = None
            elif line.startswith("LOGDUMP END") and begin is not None:
                end = dict(kv.split("=") for kv in line.split()[2:])
            elif begin is not None and end is None:
                m = line_re.match(line)
                if m:
                    chunks[int(m.group(1), 16)] = bytes.fromhex(m.group(2))
    if begin is None or end is None:
        sys.exit("error: no complete LOGDUMP BEGIN/END block in capture")
    start = int(begin["offset"], 16)
    length = int(begin["length"])
    data = bytearray()
    for off in sorted(chunks):
        if off != start + len(data):
            sys.exit("error: gap in dump at 0x%06X" % (start + len(data)))
        data += chunks[off]
    data = bytes(data[:length])
    if len(data) != length or int(end["length"]) != length:
        sys.exit("error: dump length %d, expected %d" % (len(data), length))
    if zlib.crc32(data) != int(end["crc32"], 16):
        sys.exit("error: whole-dump crc32 mismatch (dropped USB bytes?)")
    return data, start


def page_valid(page):
    magic, version = struct.unpack_from("<IB", page, 0)
    used, _count, crc = struct.unpack_from("<HHI", page, PAGE_BYTES - TRAILER_BYTES)
    return (magic == PAGE_MAGIC and version in VERSIONS and used <= PAYLOAD_BYTES
            and crc == zlib.crc32(page[:PAGE_BYTES - 4]))


def is_torn(pages, index):
    """A bad page is torn if no later page exists or the next one opens a session."""
    for page in pages[index + 1:]:
        if page == ERASED:
            continue
        return page_valid(page) and struct.unpack_from("<I", page, 8)[0] == 0
    return True


def fault_names(bits):
    return "|".join(name for mask, name in FAULT_BITS if bits & mask)


class Session:
    def __init__(self, sid):
        self.sid = sid
        self.imu = 0
        self.baro = 0
        self.gaps = 0
        self.last_sample = None
        self.trigger = None
        self.config = None
        self.status = None
        self.faults = 0
        self.first_t = None
        self.last_t = None


def decode_record(fmt, name, vals, ctx, sess, row):
    if name == "session":
        if fmt == 1:
            ctx["accel_fs"], ctx["gyro_fs"] = vals[1], vals[2]
            row.update(accel_fs=vals[1], gyro_fs=vals[2], imu_hz=vals[3],
                       baro_hz=vals[4], sensors=vals[5])
        else:
            (_t, boot, sensors, afs, gfs, gdiv, gcfg, adiv1, adiv2, acfg, baro_hz,
             reset) = vals
            ctx["accel_fs"], ctx["gyro_fs"] = afs, gfs
            odr = ODR_BASE_HZ / (1 + gdiv)
            row.update(boot_flags=boot, reset_reason="0x%08X" % reset, sensors=sensors,
                       accel_fs=afs, gyro_fs=gfs, gyro_smplrt_div=gdiv,
                       gyro_config1="0x%02X" % gcfg, accel_smplrt_div1=adiv1,
                       accel_smplrt_div2=adiv2, accel_config="0x%02X" % acfg,
                       imu_odr_hz="%.3f" % odr, baro_hz=baro_hz)
            sess.config = ("GYRO_SMPLRT_DIV=%d GYRO_CONFIG_1=0x%02X ACCEL_SMPLRT_DIV=%d "
                           "ACCEL_CONFIG=0x%02X ODR=%.1f Hz boot=0x%02X reset=0x%08X"
                           % (gdiv, gcfg, (adiv1 << 8) | adiv2, acfg, odr, boot, reset))
    elif name == "imu":
        if fmt == 1:
            accel, gyro, temp = vals[1:4], vals[4:7], None
            row["imu_temp_c"] = "%.2f" % (vals[7] / 100.0)
        else:
            sample = vals[1]
            accel, gyro, temp = vals[2:5], vals[5:8], vals[8]
            gap = 0
            if sess.last_sample is not None:
                gap = (sample - sess.last_sample - 1) & 0xFFFF
            sess.last_sample = sample
            sess.gaps += gap
            row.update(imu_sample=sample, imu_gap=gap, temp_raw=temp,
                       imu_temp_c="%.2f" % (temp / TEMP_SENSITIVITY + TEMP_OFFSET_C))
        a_lsb = ACCEL_LSB_PER_G[ctx["accel_fs"] & 3]
        g_lsb = GYRO_LSB_PER_DPS[ctx["gyro_fs"] & 3]
        for i, axis in enumerate("xyz"):
            row["a%s_raw" % axis] = accel[i]
            row["g%s_raw" % axis] = gyro[i]
            row["a%s_g" % axis] = "%.5f" % (accel[i] / a_lsb)
            row["g%s_dps" % axis] = "%.4f" % (gyro[i] / g_lsb)
        row["accel_overrange"] = int(any(v in (32767, -32768) for v in accel))
        row["gyro_overrange_flag"] = int(any(v in (32767, -32768) for v in gyro))
        sess.imu += 1
    elif name == "baro":
        row.update(pressure_pa="%.2f" % vals[1], baro_temp_c="%.3f" % vals[2])
        sess.baro += 1
    elif name == "mag":
        for i, axis in enumerate("xyz"):
            row["m%s_raw" % axis] = vals[1 + i]
            row["m%s_ut" % axis] = "%.2f" % (vals[1 + i] * MAG_UT_PER_LSB)
    elif name == "status":
        if fmt == 1:
            row.update(i2c_errors=vals[1], dropped_records=vals[2])
        else:
            row.update(i2c_errors=vals[1], dropped_records=vals[2], imu_gaps=vals[3],
                       accel_overrange_count=vals[4], gyro_overrange_count=vals[5],
                       i2c_recoveries=vals[6], faults=fault_names(vals[7]),
                       baro_range_rejects=vals[8], baro_settle_discards=vals[9])
            sess.faults |= vals[7]
        sess.status = vals
    elif name == "trigger":
        row.update(trigger_reason=TRIGGER_REASONS.get(vals[1], str(vals[1])),
                   pretrigger_records=vals[2], above_since_us=vals[3])
        sess.trigger = vals


def decode_pages(data, writer, start):
    stats = {"valid": 0, "erased": 0, "torn": 0, "bad": 0, "records": 0}
    ctx = {"accel_fs": 1, "gyro_fs": 1}
    sessions = {}
    pages = [data[b:b + PAGE_BYTES] for b in range(0, len(data) - PAGE_BYTES + 1, PAGE_BYTES)]
    for index, page in enumerate(pages):
        base = index * PAGE_BYTES
        if page == ERASED:
            stats["erased"] += 1
            continue
        if not page_valid(page):
            kind = "torn" if is_torn(pages, index) else "bad"
            stats[kind] += 1
            print("warning: %s page at 0x%06X skipped" % (kind, start + base), file=sys.stderr)
            continue
        _magic, fmt, _rsvd, session, seq = struct.unpack_from("<IBBHI", page, 0)
        used, count, _crc = struct.unpack_from("<HHI", page, PAGE_BYTES - TRAILER_BYTES)
        stats["valid"] += 1
        sess = sessions.setdefault(session, Session(session))
        pos = HEADER_BYTES
        stop = HEADER_BYTES + used
        for _ in range(count):
            if pos >= stop:
                break
            tag = page[pos]
            if tag not in RECORDS[fmt]:
                stats["bad"] += 1
                print("warning: unknown record %d at 0x%06X" % (tag, start + base + pos),
                      file=sys.stderr)
                break
            name, rfmt = RECORDS[fmt][tag]
            vals = struct.unpack_from(rfmt, page, pos + 1)
            pos += 1 + struct.calcsize(rfmt)
            row = {"session": session, "page_seq": seq, "format": fmt, "type": name,
                   "t_us": vals[0]}
            decode_record(fmt, name, vals, ctx, sess, row)
            if sess.first_t is None or vals[0] < sess.first_t:
                sess.first_t = vals[0]
            if sess.last_t is None or vals[0] > sess.last_t:
                sess.last_t = vals[0]
            writer.writerow(row)
            stats["records"] += 1
    return stats, sessions


def print_sessions(sessions):
    for sid in sorted(sessions):
        s = sessions[sid]
        span = (s.last_t - s.first_t) / 1e6 if s.first_t is not None else 0.0
        rate = s.imu / span if span > 0 else 0.0
        print("session %d: %d imu (%.1f Hz over %.2f s), %d baro, %d counter gaps"
              % (sid, s.imu, rate, span, s.baro, s.gaps))
        if s.trigger is not None:
            print("  trigger %s at %d us (above since %d us), %d pre-trigger records"
                  % (TRIGGER_REASONS.get(s.trigger[1], s.trigger[1]), s.trigger[0],
                     s.trigger[3], s.trigger[2]))
        if s.config is not None:
            print("  config " + s.config)
        if s.status is not None and len(s.status) == 10:
            st = s.status
            print("  last status: i2c_err %d dropped %d gaps %d ovr a%d g%d recoveries %d "
                  "baro rejects %d settle %d, faults seen %s"
                  % (st[1], st[2], st[3], st[4], st[5], st[6], st[8], st[9],
                     fault_names(s.faults) or "none"))


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    data, start = read_dump(sys.argv[1])
    with open(sys.argv[2], "w", newline="", encoding="utf-8") as out:
        writer = csv.DictWriter(out, fieldnames=COLUMNS)
        writer.writeheader()
        stats, sessions = decode_pages(data, writer, start)
    print("dump 0x%06X +%d bytes: %d valid pages, %d erased, %d torn, %d bad, %d records"
          % (start, len(data), stats["valid"], stats["erased"], stats["torn"], stats["bad"],
             stats["records"]))
    print_sessions(sessions)
    sys.exit(1 if stats["bad"] else 0)


if __name__ == "__main__":
    main()
