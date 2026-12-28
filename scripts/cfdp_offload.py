#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Rocket Chip Project
"""
RocketChip CCSDS 727.0-B-5 CFDP Class 1 (USB) & Class 2 (Proximity-1 RF) Offload Tool.

Implements spec-exact Python CFDP Issue 5 (727.0-B-5) receivers over APID 0x01F
Space Packets:
  - Class 1 + Transaction Closure (§4.6.3) for direct USB offload (with automatic
    fallback to raw CRC-32 LOGDUMP via scripts/decode_flight_log.py).
  - Class 2 Acknowledged Mode (§4.6.4, §4.7, §4.10; Tables 5-8 ACK, 5-10/5-11 NAK)
    over Proximity-1 RF via Station transparent USB relay (`--rf`).

Post-offload erase policy (docs/agents/IRREVERSIBLE_ACTIONS.md Class B):
  Downloads are ALWAYS read-only. Onboard flash is NEVER erased automatically
  at the end of a transfer. After a verified download, storage usage is
  reported (with an almost-full warning when >= --warn-full-pct, default 75%).
  Clearing onboard flash is a separate second step requiring an interactive
  human TTY (`sys.stdin.isatty()`) and typing exact 'ERASE' + Enter.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import hashlib
import os
import re
import struct
import sys
import time

_SCRIPTS_DIR = os.path.dirname(os.path.abspath(__file__))
if _SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, _SCRIPTS_DIR)

import _rc_test_common as rct  # noqa: E402
import decode_flight_log as dfl  # noqa: E402

CFDP_VERSION_ISSUE5 = 1
CFDP_APID = 0x01F
USB_SYNC = b"\xCF\xDF"

DIR_EOF = 0x04
DIR_FINISHED = 0x05
DIR_ACK = 0x06
DIR_METADATA = 0x07
DIR_NAK = 0x08

ACK_SUBTYPE_OTHER = 0x00     # Table 5-8: 0000 for EOF
ACK_SUBTYPE_FINISHED = 0x01  # Table 5-8: 0001 for Finished

TX_STATUS_UNDEFINED = 0
TX_STATUS_ACTIVE = 1
TX_STATUS_TERMINATED = 2

COND_NO_ERROR = 0x0
COND_POSITIVE_ACK_LIMIT = 0x1
COND_FILE_CHECKSUM_FAILURE = 0x5
COND_FILE_SIZE_ERROR = 0x6
COND_NAK_LIMIT = 0x7
COND_INACTIVITY = 0x8
COND_CHECK_LIMIT_REACHED = 0xA

FILE_STATUS_DISCARDED = 0
FILE_STATUS_RETAINED = 2

CHECKSUM_MODULAR = 0
CHECKSUM_NULL = 15

META_CLOSURE_MASK = 0x40  # Table 5-9 bit 6 (NOT 0x80)
TLV_FILESTORE_REQ = 0x00
TLV_FILESTORE_RESP = 0x01

# APID 0x01F RF control sub-protocol ("RC", matches cfdp_rf_offload.h)
CTRL_MAGIC = b"RC"
CTRL_OP_START = 0x01
CTRL_OP_LIST = 0x02
CTRL_OP_ABORT = 0x03
CTRL_OP_ERASE_ALL = 0x04
CTRL_OP_REFUSED = 0x81
CTRL_OP_SESSION_LIST = 0x82
CTRL_OP_ERASE_REPLY = 0x83
ERASE_MAGIC = b"ERAS"

# Approximate Format 3 logging rate (225 Hz IMU + 31 Hz baro + 10 Hz mag) in 256 B pages/s
ESTIMATED_LOG_PAGES_PER_SEC = 14.0
DEFAULT_WARN_FULL_PCT = 75.0

REFUSAL_NAMES = {
    1: "state gate refused (not Idle/Landed/quiescent-Abort or logger active)",
    2: "session not found",
    3: "vehicle CFDP offload busy",
    4: "vehicle logger not initialized",
}

ERASE_STATUS_NAMES = {
    0: "started (erasing used sectors in IDLE)",
    1: "state gate refused (must be in kIdle + LOGGER_HSM_IDLE)",
    2: "busy (active offload or erase already running)",
    3: "nothing to erase (flash already empty)",
    4: "bad erase confirmation magic",
    5: "vehicle logger not initialized",
}


def crc16_ccitt(data: bytes) -> int:
    """CCSDS 727.0-B-5 §4.1.2 / 232.0-B-3 CRC-16-CCITT (poly 0x1021, init 0xFFFF)."""
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def modular_checksum_update(current: int, file_offset: int, data: bytes) -> int:
    """CCSDS 727.0-B-5 §4.2.2 32-bit modular checksum."""
    acc = current & 0xFFFFFFFF
    for i, b in enumerate(data):
        off = file_offset + i
        shift = (3 - (off & 3)) * 8
        acc = (acc + (b << shift)) & 0xFFFFFFFF
    return acc


@dataclass
class CfdpHeader:
    pdu_type: int          # 0=directive, 1=file_data
    direction: int         # 0=toward receiver, 1=toward sender
    tx_mode: int           # 0=ack (Class 2), 1=unack (Class 1)
    crc_flag: bool
    large_file: bool
    entity_id_len: int
    seq_num_len: int
    src_entity_id: int
    tx_seq_num: int
    dst_entity_id: int


def _finalize_pdu(hdr: CfdpHeader, pdu_type: int, direction: int, df: bytes) -> bytes:
    wire_data_len = len(df) + (2 if hdr.crc_flag else 0)
    b0 = (
        (CFDP_VERSION_ISSUE5 << 5)
        | ((pdu_type & 1) << 4)
        | ((direction & 1) << 3)
        | ((hdr.tx_mode & 1) << 2)
        | ((1 if hdr.crc_flag else 0) << 1)
    )
    b3 = (((hdr.entity_id_len - 1) & 0x07) << 4) | ((hdr.seq_num_len - 1) & 0x07)
    out = bytearray([b0])
    out.extend(struct.pack(">H", wire_data_len))
    out.append(b3)
    out.extend(hdr.src_entity_id.to_bytes(hdr.entity_id_len, "big"))
    out.extend(hdr.tx_seq_num.to_bytes(hdr.seq_num_len, "big"))
    out.extend(hdr.dst_entity_id.to_bytes(hdr.entity_id_len, "big"))
    out.extend(df)
    if hdr.crc_flag:
        out.extend(struct.pack(">H", crc16_ccitt(bytes(out))))
    return bytes(out)


def decode_cfdp_pdu(wire: bytes) -> tuple[CfdpHeader, bytes]:
    if len(wire) < 4:
        raise ValueError("CFDP PDU truncated (< 4 B)")
    b0 = wire[0]
    ver = (b0 >> 5) & 0x07
    if ver != CFDP_VERSION_ISSUE5:
        raise ValueError(f"Unsupported CFDP version {ver} (expected {CFDP_VERSION_ISSUE5})")
    pdu_type = (b0 >> 4) & 1
    direction = (b0 >> 3) & 1
    tx_mode = (b0 >> 2) & 1
    crc_flag = bool((b0 >> 1) & 1)
    large_file = bool(b0 & 1)
    if large_file:
        raise ValueError("64-bit large files unsupported")

    wire_data_len = struct.unpack_from(">H", wire, 1)[0]
    b3 = wire[3]
    eid_len = ((b3 >> 4) & 0x07) + 1
    seq_len = (b3 & 0x07) + 1
    hdr_len = 4 + (2 * eid_len) + seq_len
    total = hdr_len + wire_data_len
    if len(wire) < total:
        raise ValueError(f"CFDP PDU truncated: have {len(wire)}, need {total}")

    pos = 4
    src_id = int.from_bytes(wire[pos:pos + eid_len], "big")
    pos += eid_len
    seq_num = int.from_bytes(wire[pos:pos + seq_len], "big")
    pos += seq_len
    dst_id = int.from_bytes(wire[pos:pos + eid_len], "big")

    payload_end = total
    if crc_flag:
        if wire_data_len < 2:
            raise ValueError("CFDP CRC flag set with data_len < 2")
        crc_off = total - 2
        got_crc = struct.unpack_from(">H", wire, crc_off)[0]
        calc_crc = crc16_ccitt(wire[:crc_off])
        if got_crc != calc_crc:
            raise ValueError(f"CFDP CRC-16 mismatch: got 0x{got_crc:04X}, expected 0x{calc_crc:04X}")
        payload_end = crc_off

    hdr = CfdpHeader(
        pdu_type=pdu_type,
        direction=direction,
        tx_mode=tx_mode,
        crc_flag=crc_flag,
        large_file=large_file,
        entity_id_len=eid_len,
        seq_num_len=seq_len,
        src_entity_id=src_id,
        tx_seq_num=seq_num,
        dst_entity_id=dst_id,
    )
    return hdr, wire[hdr_len:payload_end]


def encode_finished_pdu(
    hdr: CfdpHeader,
    condition: int,
    data_complete: bool,
    file_status: int,
    filestore_action: int | None = None,
    filestore_status: int = 0,
) -> bytes:
    b1 = ((condition & 0x0F) << 4) | (0 if data_complete else 0x04) | (file_status & 0x03)
    df = bytearray([DIR_FINISHED, b1])
    if filestore_action is not None:
        df.extend([TLV_FILESTORE_RESP, 3, ((filestore_action & 0x0F) << 4) | (filestore_status & 0x0F), 0, 0])
    return _finalize_pdu(hdr, pdu_type=0, direction=1, df=bytes(df))


def encode_ack_pdu(
    hdr: CfdpHeader,
    acked_directive: int,
    condition: int = COND_NO_ERROR,
    tx_status: int = TX_STATUS_ACTIVE,
) -> bytes:
    """Table 5-8 ACK PDU: subtype=0001 for Finished, 0000 for EOF."""
    if acked_directive not in (DIR_EOF, DIR_FINISHED):
        raise ValueError(f"Invalid ACK directive 0x{acked_directive:02X}")
    subtype = ACK_SUBTYPE_FINISHED if acked_directive == DIR_FINISHED else ACK_SUBTYPE_OTHER
    direction = 1 if acked_directive == DIR_EOF else 0
    df = bytes([
        DIR_ACK,
        ((acked_directive & 0x0F) << 4) | (subtype & 0x0F),
        ((condition & 0x0F) << 4) | (tx_status & 0x03),
    ])
    return _finalize_pdu(hdr, pdu_type=0, direction=direction, df=df)


def encode_nak_pdu(
    hdr: CfdpHeader,
    start_of_scope: int,
    end_of_scope: int,
    segments: list[tuple[int, int]],
) -> bytes:
    """Tables 5-10 & 5-11 NAK PDU (small file 32-bit offsets)."""
    df = bytearray([DIR_NAK])
    df.extend(struct.pack(">II", start_of_scope, end_of_scope))
    for s, e in segments[:16]:
        df.extend(struct.pack(">II", s, e))
    return _finalize_pdu(hdr, pdu_type=0, direction=1, df=bytes(df))


def encode_rf_ctrl_request(
    op: int, session_id: int = 0, tx_seq_num: int = 1
) -> bytes:
    """Encode read-only START / LIST / ABORT control request (never bundles erase)."""
    return CTRL_MAGIC + struct.pack(">BBHH", op, 0x00, session_id & 0xFFFF, tx_seq_num & 0xFFFF)


def encode_rf_erase_request() -> bytes:
    """Encode explicit two-step RF erase request with 4-byte 'ERAS' confirmation magic."""
    return CTRL_MAGIC + bytes([CTRL_OP_ERASE_ALL, 0x00]) + ERASE_MAGIC


def decode_rf_ctrl_reply(user_data: bytes) -> dict | None:
    if len(user_data) < 4 or user_data[:2] != CTRL_MAGIC:
        return None
    op = user_data[2]
    if op == CTRL_OP_REFUSED and len(user_data) >= 6:
        reason = user_data[3]
        sid = struct.unpack_from(">H", user_data, 4)[0]
        return {
            "op": "refused",
            "reason": reason,
            "reason_text": REFUSAL_NAMES.get(reason, f"code {reason}"),
            "session_id": sid,
        }
    if op == CTRL_OP_ERASE_REPLY and len(user_data) >= 4:
        status = user_data[3]
        return {
            "op": "erase_reply",
            "status": status,
            "status_text": ERASE_STATUS_NAMES.get(status, f"code {status}"),
        }
    if op == CTRL_OP_SESSION_LIST and len(user_data) >= 12:
        cnt = user_data[3]
        used_pages, total_pages = struct.unpack_from(">II", user_data, 4)
        sessions = []
        pos = 12
        for _ in range(cnt):
            if pos + 6 > len(user_data):
                break
            sid, total_bytes = struct.unpack_from(">HI", user_data, pos)
            pos += 6
            sessions.append((sid, total_bytes))
        return {
            "op": "session_list",
            "used_pages": used_pages,
            "total_pages": total_pages,
            "sessions": sessions,
        }
    return None


def format_storage_status(
    used_pages: int,
    total_pages: int,
    warn_pct: float = DEFAULT_WARN_FULL_PCT,
) -> tuple[str, str | None]:
    """Format storage usage summary and optional almost-full advisory."""
    if total_pages <= 0:
        return "[STORAGE] Usage unknown (total_pages=0)", None
    free_pages = max(0, total_pages - used_pages)
    used_pct = (100.0 * used_pages) / total_pages
    free_kb = (free_pages * 256) / 1024.0
    est_s = free_pages / ESTIMATED_LOG_PAGES_PER_SEC
    summary = (
        f"[STORAGE] Flash: {used_pages}/{total_pages} pages ({used_pct:.1f}% used) | "
        f"Free: {free_pages} pages ({free_kb:.0f} KiB, ~{est_s:.0f} s flight log left)"
    )
    warning = None
    if used_pct >= warn_pct:
        warning = (
            f"[STORAGE] WARNING: Flash is {used_pct:.1f}% full "
            f"({free_pages} pages / ~{est_s:.0f} s remaining) — "
            "consider archiving remaining sessions and clearing flash space."
        )
    return summary, warning


def parse_usb_storage_from_list(list_text: str) -> tuple[list[tuple[int, int]], int, int]:
    """Parse session rows and flash usage from Vehicle CLI 'g' output."""
    sessions: list[tuple[int, int]] = []
    for m in re.finditer(r"^\s*\d+\s+(\d+)\s+v\d+\s+(\d+)\s+\d+", list_text, re.MULTILINE):
        sessions.append((int(m.group(1)), int(m.group(2)) * 256))
    used_pages = sum(b // 256 for _, b in sessions)
    free_pages = 0
    m_free = re.search(r"(\d+)\s+pages\s+free", list_text)
    if m_free:
        free_pages = int(m_free.group(1))
    total_pages = used_pages + free_pages
    return sessions, used_pages, total_pages


def unwrap_usb_sp_frame(frame: bytes) -> bytes:
    """Unwrap [0xCF 0xDF len_be16][CCSDS Space Packet APID 0x01F] -> user data bytes."""
    if len(frame) < 11 or frame[:2] != USB_SYNC:
        raise ValueError("Invalid CFDP USB sync")
    sp_len = struct.unpack_from(">H", frame, 2)[0]
    sp = frame[4:4 + sp_len]
    if len(sp) < 7:
        raise ValueError("Truncated APID 0x01F Space Packet")
    w0, _w1, data_len = struct.unpack_from(">HHH", sp, 0)
    apid = w0 & 0x07FF
    if apid != CFDP_APID:
        raise ValueError(f"Unexpected APID 0x{apid:03X} (expected 0x{CFDP_APID:03X})")
    return sp[6:6 + data_len + 1]


def wrap_usb_sp_frame(user_data: bytes, seq_count: int = 0, telecommand: bool = True) -> bytes:
    """Wrap user data in [0xCF 0xDF len_be16][CCSDS Space Packet APID 0x01F]."""
    w0 = ((1 if telecommand else 0) << 12) | (CFDP_APID & 0x07FF)
    w1 = (0b11 << 14) | (seq_count & 0x3FFF)
    w2 = len(user_data) - 1
    sp = struct.pack(">HHH", w0, w1, w2) + user_data
    return USB_SYNC + struct.pack(">H", len(sp)) + sp


@dataclass
class CfdpClass1Receiver:
    local_entity_id: int = 2
    hdr: CfdpHeader | None = None
    closure_requested: bool = False
    checksum_type: int = CHECKSUM_MODULAR
    expected_size: int = 0
    src_name: str = ""
    dst_name: str = ""
    filestore_action: int | None = None
    checksum: int = 0
    buf: bytearray = field(default_factory=bytearray)
    bytes_rx: int = 0
    eof_received: bool = False
    eof_checksum: int = 0
    eof_size: int = 0
    condition: int = COND_NO_ERROR
    data_complete: bool = False
    finished_pdu: bytes | None = None

    def feed_pdu(self, wire_pdu: bytes) -> None:
        hdr, df = decode_cfdp_pdu(wire_pdu)
        if hdr.direction != 0 or hdr.dst_entity_id != self.local_entity_id:
            return
        if self.hdr is None:
            self.hdr = hdr

        if hdr.pdu_type == 1:
            offset = struct.unpack_from(">I", df, 0)[0]
            chunk = df[4:]
            end = offset + len(chunk)
            if end > len(self.buf):
                self.buf.extend(b"\x00" * (end - len(self.buf)))
            self.buf[offset:end] = chunk
            self.checksum = modular_checksum_update(self.checksum, offset, chunk)
            self.bytes_rx += len(chunk)
            self._check_done()
            return

        code = df[0]
        if code == DIR_METADATA:
            flags = df[1]
            self.closure_requested = bool(flags & META_CLOSURE_MASK)
            self.checksum_type = flags & 0x0F
            self.expected_size = struct.unpack_from(">I", df, 2)[0]
            pos = 6
            slen = df[pos]; pos += 1
            self.src_name = df[pos:pos + slen].decode("ascii", errors="replace"); pos += slen
            dlen = df[pos]; pos += 1
            self.dst_name = df[pos:pos + dlen].decode("ascii", errors="replace"); pos += dlen
            while pos + 2 <= len(df):
                t_type, t_len = df[pos], df[pos + 1]
                pos += 2
                if t_type == TLV_FILESTORE_REQ and t_len >= 2:
                    self.filestore_action = (df[pos] >> 4) & 0x0F
                pos += t_len
            self._check_done()
        elif code == DIR_EOF:
            self.eof_received = True
            self.eof_checksum = struct.unpack_from(">I", df, 2)[0]
            self.eof_size = struct.unpack_from(">I", df, 6)[0]
            self._check_done()

    def _check_done(self) -> None:
        if not self.eof_received or self.finished_pdu is not None:
            return
        if self.bytes_rx < self.eof_size:
            return
        if self.bytes_rx != self.eof_size:
            self.condition = COND_FILE_SIZE_ERROR
            self.data_complete = False
            fstatus = FILE_STATUS_DISCARDED
        else:
            calc = 0 if self.checksum_type == CHECKSUM_NULL else self.checksum
            if calc == self.eof_checksum:
                self.condition = COND_NO_ERROR
                self.data_complete = True
                fstatus = FILE_STATUS_RETAINED
            else:
                self.condition = COND_FILE_CHECKSUM_FAILURE
                self.data_complete = True
                fstatus = FILE_STATUS_DISCARDED
        if self.closure_requested and self.hdr is not None:
            self.finished_pdu = encode_finished_pdu(
                self.hdr,
                self.condition,
                self.data_complete,
                fstatus,
                self.filestore_action if self.condition == COND_NO_ERROR else None,
            )


@dataclass
class CfdpClass2Receiver:
    """CCSDS 727.0-B-5 §4.6.4 Class 2 Acknowledged Mode host receiver."""
    local_entity_id: int = 2
    hdr: CfdpHeader | None = None
    have_metadata: bool = False
    have_eof: bool = False
    checksum_type: int = CHECKSUM_MODULAR
    expected_size: int = 0
    src_name: str = ""
    dst_name: str = ""
    filestore_action: int | None = None
    eof_checksum: int = 0
    eof_size: int = 0
    checksum: int = 0
    buf: bytearray = field(default_factory=bytearray)
    extents: list[tuple[int, int]] = field(default_factory=list)
    high_water: int = 0
    condition: int = COND_NO_ERROR
    data_complete: bool = False
    file_status: int = FILE_STATUS_DISCARDED
    finished_sent: bool = False
    complete: bool = False
    failed: bool = False
    naks_sent: int = 0
    acks_sent: int = 0
    pdus_rx: int = 0
    dup_bytes_skipped: int = 0
    _out_queue: list[bytes] = field(default_factory=list)

    def _record_extent(self, offset: int, chunk: bytes) -> None:
        if not chunk:
            return
        end = offset + len(chunk)
        if end > len(self.buf):
            self.buf.extend(b"\x00" * (end - len(self.buf)))
        self.buf[offset:end] = chunk

        # Feed ONLY uncovered sub-ranges into modular checksum (idempotent on duplicates).
        cursor = offset
        for s, e in self.extents:
            if e <= cursor:
                continue
            if s >= end:
                break
            if s > cursor:
                self.checksum = modular_checksum_update(
                    self.checksum, cursor, chunk[cursor - offset:s - offset]
                )
            overlap_end = min(e, end)
            if overlap_end > max(s, cursor):
                self.dup_bytes_skipped += overlap_end - max(s, cursor)
            cursor = max(cursor, e)
        if cursor < end:
            self.checksum = modular_checksum_update(
                self.checksum, cursor, chunk[cursor - offset:end - offset]
            )

        # Merge interval [offset, end) into sorted self.extents.
        merged: list[tuple[int, int]] = []
        ns, ne = offset, end
        inserted = False
        for s, e in self.extents:
            if e < ns:
                merged.append((s, e))
            elif ne < s:
                if not inserted:
                    merged.append((ns, ne))
                    inserted = True
                merged.append((s, e))
            else:
                ns = min(ns, s)
                ne = max(ne, e)
        if not inserted:
            merged.append((ns, ne))
        self.extents = merged
        self.high_water = max(self.high_water, end)

    def missing_segments(self) -> list[tuple[int, int]]:
        scope_end = self.eof_size if self.have_eof else self.high_water
        segs: list[tuple[int, int]] = []
        if not self.have_metadata:
            segs.append((0, 0))
        cursor = 0
        for s, e in self.extents:
            if s > cursor:
                gap_end = min(s, scope_end)
                if gap_end > cursor:
                    segs.append((cursor, gap_end))
            cursor = max(cursor, e)
            if cursor >= scope_end:
                break
        if cursor < scope_end:
            segs.append((cursor, scope_end))
        return segs[:16]

    def unique_bytes_rx(self) -> int:
        return sum(e - s for s, e in self.extents)

    def has_all_data(self) -> bool:
        if not self.have_eof:
            return False
        if self.eof_size == 0:
            return True
        return self.extents == [(0, self.eof_size)]

    def queue_nak_if_needed(self) -> bool:
        if self.hdr is None or self.finished_sent or self.complete or self.failed:
            return False
        segs = self.missing_segments()
        if not segs:
            return False
        scope_end = self.eof_size if self.have_eof else self.high_water
        self._out_queue.append(encode_nak_pdu(self.hdr, 0, scope_end, segs))
        self.naks_sent += 1
        return True

    def queue_finished_retry(self) -> bool:
        if not self.finished_sent or self.complete or self.failed or self.hdr is None:
            return False
        self._out_queue.append(encode_finished_pdu(
            self.hdr,
            self.condition,
            self.data_complete,
            self.file_status,
            self.filestore_action if self.condition == COND_NO_ERROR else None,
        ))
        return True

    def pop_outbound(self) -> list[bytes]:
        out = list(self._out_queue)
        self._out_queue.clear()
        return out

    def feed_pdu(self, wire_pdu: bytes) -> None:
        hdr, df = decode_cfdp_pdu(wire_pdu)
        if hdr.direction != 0 or hdr.dst_entity_id != self.local_entity_id:
            return
        if self.hdr is None:
            self.hdr = hdr
        elif hdr.src_entity_id != self.hdr.src_entity_id or hdr.tx_seq_num != self.hdr.tx_seq_num:
            return
        self.pdus_rx += 1

        if hdr.pdu_type == 1:
            offset = struct.unpack_from(">I", df, 0)[0]
            self._record_extent(offset, df[4:])
            self._check_done()
            return

        code = df[0]
        if code == DIR_METADATA:
            flags = df[1]
            self.checksum_type = flags & 0x0F
            self.expected_size = struct.unpack_from(">I", df, 2)[0]
            pos = 6
            slen = df[pos]; pos += 1
            self.src_name = df[pos:pos + slen].decode("ascii", errors="replace"); pos += slen
            dlen = df[pos]; pos += 1
            self.dst_name = df[pos:pos + dlen].decode("ascii", errors="replace"); pos += dlen
            while pos + 2 <= len(df):
                t_type, t_len = df[pos], df[pos + 1]
                pos += 2
                if t_type == TLV_FILESTORE_REQ and t_len >= 2:
                    self.filestore_action = (df[pos] >> 4) & 0x0F
                pos += t_len
            self.have_metadata = True
            self._check_done()
        elif code == DIR_EOF:
            self.have_eof = True
            self.eof_checksum = struct.unpack_from(">I", df, 2)[0]
            self.eof_size = struct.unpack_from(">I", df, 6)[0]
            self.expected_size = self.eof_size
            # §4.7.2: immediately ACK(EOF)
            self._out_queue.append(encode_ack_pdu(
                self.hdr, DIR_EOF, COND_NO_ERROR,
                TX_STATUS_TERMINATED if self.complete else TX_STATUS_ACTIVE,
            ))
            self.acks_sent += 1
            self._check_done()
            if not self.finished_sent:
                self.queue_nak_if_needed()
        elif code == DIR_ACK and len(df) >= 3:
            acked = (df[1] >> 4) & 0x0F
            if acked == DIR_FINISHED and self.finished_sent:
                self.complete = (self.condition == COND_NO_ERROR)
                self.failed = not self.complete

    def _check_done(self) -> None:
        if not self.have_eof or self.finished_sent or self.hdr is None:
            return
        if self.high_water > self.eof_size:
            self.condition = COND_FILE_SIZE_ERROR
            self.data_complete = False
            self.file_status = FILE_STATUS_DISCARDED
        elif self.have_metadata and self.has_all_data():
            calc = 0 if self.checksum_type == CHECKSUM_NULL else self.checksum
            if calc == self.eof_checksum:
                self.condition = COND_NO_ERROR
                self.data_complete = True
                self.file_status = FILE_STATUS_RETAINED
            else:
                self.condition = COND_FILE_CHECKSUM_FAILURE
                self.data_complete = True
                self.file_status = FILE_STATUS_DISCARDED
        else:
            return
        self.finished_sent = True
        self._out_queue.append(encode_finished_pdu(
            self.hdr,
            self.condition,
            self.data_complete,
            self.file_status,
            self.filestore_action if self.condition == COND_NO_ERROR else None,
        ))


def _extract_usb_frames(rx_buf: bytearray) -> list[bytes]:
    """Extract all complete [0xCF 0xDF len_be16][SpacePacket] frames from rx_buf."""
    frames: list[bytes] = []
    while True:
        idx = rx_buf.find(USB_SYNC)
        if idx < 0:
            # Keep last byte if it could be start of sync
            if len(rx_buf) > 1:
                del rx_buf[:-1]
            break
        if idx > 0:
            del rx_buf[:idx]
        if len(rx_buf) < 4:
            break
        sp_len = struct.unpack_from(">H", rx_buf, 2)[0]
        if sp_len < 7 or sp_len > 240:
            del rx_buf[:2]
            continue
        if len(rx_buf) < 4 + sp_len:
            break
        frames.append(bytes(rx_buf[:4 + sp_len]))
        del rx_buf[:4 + sp_len]
    return frames


def rf_list_sessions(port, timeout_s: float = 10.0) -> dict:
    """Query Vehicle session list and flash usage over Station USB -> Proximity-1 RF."""
    req = wrap_usb_sp_frame(encode_rf_ctrl_request(CTRL_OP_LIST), seq_count=0, telecommand=True)
    rx_buf = bytearray()
    t0 = time.monotonic()
    last_send = 0.0
    while (time.monotonic() - t0) < timeout_s:
        if (time.monotonic() - last_send) >= 2.0:
            port.write(req)
            port.flush()
            last_send = time.monotonic()
        chunk = port.read(port.in_waiting or 1)
        if chunk:
            rx_buf.extend(chunk)
            for fr in _extract_usb_frames(rx_buf):
                try:
                    ud = unwrap_usb_sp_frame(fr)
                except ValueError:
                    continue
                rep = decode_rf_ctrl_reply(ud)
                if rep and rep["op"] == "session_list":
                    return rep
    raise TimeoutError("Timed out waiting for RF CFDP session list")


def rf_erase_all(port, timeout_s: float = 12.0) -> dict:
    """Send explicit two-step RF erase request (requires human confirmation first)."""
    req = wrap_usb_sp_frame(encode_rf_erase_request(), seq_count=0, telecommand=True)
    rx_buf = bytearray()
    t0 = time.monotonic()
    last_send = 0.0
    while (time.monotonic() - t0) < timeout_s:
        if (time.monotonic() - last_send) >= 2.0:
            port.write(req)
            port.flush()
            last_send = time.monotonic()
        chunk = port.read(port.in_waiting or 1)
        if chunk:
            rx_buf.extend(chunk)
            for fr in _extract_usb_frames(rx_buf):
                try:
                    ud = unwrap_usb_sp_frame(fr)
                except ValueError:
                    continue
                rep = decode_rf_ctrl_reply(ud)
                if rep and rep["op"] == "erase_reply":
                    return rep
    raise TimeoutError("Timed out waiting for RF erase confirmation reply")


def usb_erase_all(port) -> bool:
    """Trigger explicit two-step USB erase ('x' -> 'YES') after human confirmation."""
    time.sleep(0.2)
    port.read(port.in_waiting or 2048)
    port.write(b"x")
    time.sleep(0.4)
    prompt = port.read(port.in_waiting or 2048).decode("utf-8", errors="replace")
    if "YES" not in prompt:
        print(f"[USB-ERASE] Unexpected response: {prompt.strip()}")
        return False
    port.write(b"YES\r\n")
    time.sleep(0.5)
    ack = port.read(port.in_waiting or 2048).decode("utf-8", errors="replace")
    print(f"[USB-ERASE] {ack.strip()}")
    return "Erasing" in ack or "erased" in ack.lower()


def confirm_post_offload_erase(
    sessions: list[tuple[int, int]],
    used_pages: int,
    total_pages: int,
    verified_summary: str,
    transport: str,
    explicit_flag: bool,
    warn_pct: float = DEFAULT_WARN_FULL_PCT,
    stdin_obj=None,
) -> bool:
    """Interactive two-step confirmation before erasing onboard flash.

    Refuses non-interactive stdin so scripts and agents cannot bypass human
    approval. Lists ALL sessions on flash because erase clears every session.
    """
    stream = sys.stdin if stdin_obj is None else stdin_obj
    summary, warning = format_storage_status(used_pages, total_pages, warn_pct)
    print(summary)
    if warning:
        print(warning)

    is_tty = bool(getattr(stream, "isatty", lambda: False)())
    if not is_tty:
        if explicit_flag:
            print(
                "[ERASE] REFUSED: --erase-after requires an interactive human "
                "terminal (TTY). Flash was NOT erased."
            )
        return False

    if not explicit_flag and not warning:
        # Offer optional confirmation after any interactive offload too.
        pass

    print(f"\n--- Post-Offload Flash Erase Confirmation ({transport}) ---")
    print(f"Verified local offload: {verified_summary}")
    print(
        f"WARNING: Erasing clears ALL {len(sessions)} session(s) on onboard flash "
        "(not only the downloaded flight):"
    )
    for sid, nbytes in sessions:
        print(f"  session_id={sid}  bytes={nbytes} ({nbytes // 256} pages)")
    try:
        sys.stdout.write(
            "Type 'ERASE' + Enter to erase ALL onboard flash sessions "
            "(press Enter or anything else to keep flash): "
        )
        sys.stdout.flush()
        reply = stream.readline().strip()
    except (EOFError, KeyboardInterrupt):
        reply = ""
    if reply != "ERASE":
        print("[ERASE] Cancelled — onboard flash kept intact.")
        return False
    return True


def rf_offload_session(
    port,
    session_id: int,
    inject_drop: int = 0,
    timeout_s: float = 120.0,
    nak_interval_s: float = 2.0,
    fin_interval_s: float = 2.0,
) -> tuple[bytes, CfdpClass2Receiver]:
    """Download a flight session read-only via CFDP Class 2 over Proximity-1 RF."""
    seq_tx = 1
    tx_seq_num = int(time.time()) & 0x7FFF or 1
    start_frame = wrap_usb_sp_frame(
        encode_rf_ctrl_request(CTRL_OP_START, session_id=session_id,
                               tx_seq_num=tx_seq_num),
        seq_count=seq_tx, telecommand=True,
    )
    seq_tx += 1

    rx = CfdpClass2Receiver(local_entity_id=2)
    rx_buf = bytearray()
    drops_remaining = inject_drop
    drops_done = 0
    started = False
    t0 = time.monotonic()
    last_start = 0.0
    last_nak = time.monotonic()
    last_fin = time.monotonic()
    last_progress = time.monotonic()

    def send_pdu(pdu_bytes: bytes) -> None:
        nonlocal seq_tx
        port.write(wrap_usb_sp_frame(pdu_bytes, seq_count=seq_tx, telecommand=True))
        port.flush()
        seq_tx = (seq_tx + 1) & 0x3FFF

    while (time.monotonic() - t0) < timeout_s:
        now = time.monotonic()
        if not started and (now - last_start) >= 2.5:
            port.write(start_frame)
            port.flush()
            last_start = now

        chunk = port.read(port.in_waiting or 1)
        if chunk:
            rx_buf.extend(chunk)
            for fr in _extract_usb_frames(rx_buf):
                try:
                    ud = unwrap_usb_sp_frame(fr)
                except ValueError:
                    continue
                rep = decode_rf_ctrl_reply(ud)
                if rep and rep["op"] == "refused":
                    raise RuntimeError(
                        f"Vehicle refused RF CFDP offload (sid={rep['session_id']}): {rep['reason_text']}"
                    )
                if rep:
                    continue
                try:
                    hdr, _df = decode_cfdp_pdu(ud)
                except ValueError:
                    continue
                if hdr.tx_seq_num != tx_seq_num:
                    continue
                started = True
                last_progress = now
                # Optional forced drop on FileData PDUs for Class 2 NAK bench proof
                if hdr.pdu_type == 1 and drops_remaining > 0 and rx.pdus_rx >= 2:
                    drops_remaining -= 1
                    drops_done += 1
                    continue
                rx.feed_pdu(ud)
                for out_pdu in rx.pop_outbound():
                    send_pdu(out_pdu)
                    last_nak = now
                    last_fin = now

        if rx.complete:
            print(
                f"[CFDP-RF] Complete: {rx.expected_size} B, pdus_rx={rx.pdus_rx}, "
                f"naks={rx.naks_sent}, acks={rx.acks_sent}, forced_drops={drops_done}, "
                f"dup_bytes_skipped={rx.dup_bytes_skipped}"
            )
            return bytes(rx.buf[:rx.eof_size]), rx
        if rx.failed:
            raise RuntimeError(f"CFDP Class 2 transaction failed (cond=0x{rx.condition:X})")

        # Periodic NAK / Finished positive-ACK retries
        if started and not rx.finished_sent and (now - last_nak) >= nak_interval_s:
            if rx.have_eof or (not rx.have_metadata and rx.pdus_rx > 0) or (now - last_progress) >= nak_interval_s:
                if rx.queue_nak_if_needed():
                    for out_pdu in rx.pop_outbound():
                        send_pdu(out_pdu)
                    last_nak = now
        if rx.finished_sent and not rx.complete and (now - last_fin) >= fin_interval_s:
            if rx.queue_finished_retry():
                for out_pdu in rx.pop_outbound():
                    send_pdu(out_pdu)
                last_fin = now

    raise TimeoutError(
        f"CFDP Class 2 RF offload timed out after {timeout_s:.1f}s "
        f"(rx={rx.unique_bytes_rx()}/{rx.expected_size} B, eof={rx.have_eof}, fin={rx.finished_sent})"
    )


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", help="Serial port (Vehicle for USB, Station for --rf)")
    ap.add_argument("--rf", action="store_true",
                    help="Use CFDP Class 2 (727.0-B-5 §4.6.4) over Proximity-1 RF via Station USB")
    ap.add_argument("--list-rf", action="store_true",
                    help="List Vehicle flight sessions over Proximity-1 RF via Station USB")
    ap.add_argument("--flight", type=int, default=0,
                    help="Session ID (--rf: 0 = latest) or 1-based flight index (USB)")
    ap.add_argument("--erase-after", action="store_true",
                    help="Prompt interactively (TTY required) to erase flash AFTER verified offload")
    ap.add_argument("--no-erase-prompt", action="store_true",
                    help="Never prompt to erase after an interactive download (storage status still shown)")
    ap.add_argument("--warn-full-pct", type=float, default=DEFAULT_WARN_FULL_PCT,
                    help="Almost-full flash advisory threshold percent (default 75.0)")
    ap.add_argument("--inject-drop", type=int, default=0,
                    help="Drop N inbound FileData PDUs on host to test Class 2 NAK recovery")
    ap.add_argument("--timeout", type=float, default=120.0, help="RF offload timeout seconds")
    ap.add_argument("--output", "-o", help="Output CSV path")
    ap.add_argument("--raw", help="Output raw SPG1 binary path")
    ap.add_argument("--ccsds-out", help="Output raw .ccsds Space Packet stream path")
    ap.add_argument("--fallback-raw-only", action="store_true",
                    help="Skip CFDP probe and use raw CRC-32 LOGDUMP fallback (read-only)")
    args = ap.parse_args()

    try:
        import serial
    except ImportError:
        print("pyserial required: pip install pyserial")
        return 1

    if args.rf or args.list_rf:
        port_name = args.port
        if not port_name:
            port_name, meta = rct.find_target_port(
                rct.TARGET_STATION_ANY, override=None, verbose=True
            )
            if port_name is None:
                print(f"No station port: {meta}")
                return 2
        with serial.Serial(port_name, 115200, timeout=0.1) as port:
            time.sleep(0.3)
            port.reset_input_buffer()
            if args.list_rf:
                info = rf_list_sessions(port, timeout_s=min(args.timeout, 15.0))
                sessions = info["sessions"]
                print(f"[CFDP-RF] {len(sessions)} session(s) on vehicle:")
                for sid, nbytes in sessions:
                    print(f"  session_id={sid}  bytes={nbytes}")
                summary, warning = format_storage_status(
                    info["used_pages"], info["total_pages"], args.warn_full_pct
                )
                print(summary)
                if warning:
                    print(warning)
                return 0
            raw_bytes, _rx = rf_offload_session(
                port,
                session_id=args.flight,
                inject_drop=args.inject_drop,
                timeout_s=args.timeout,
            )
            sha = hashlib.sha256(raw_bytes).hexdigest()
            print(f"[CFDP-RF] SHA-256: {sha} ({len(raw_bytes)} B)")
            if args.raw:
                with open(args.raw, "wb") as fh:
                    fh.write(raw_bytes)
                print(f"[CFDP-RF] Wrote raw SPG1: {args.raw}")
            if args.output or args.ccsds_out:
                stats = dfl.decode_spg1_pages(raw_bytes, args.output, args.ccsds_out)
                if stats["bad_pages"] != 0:
                    print(f"[CFDP-RF] WARNING: {stats['bad_pages']} bad SPG1 pages — flash NOT erased.")
                    return 1
            info = rf_list_sessions(port, timeout_s=10.0)
            if args.no_erase_prompt and not args.erase_after:
                summary, warning = format_storage_status(
                    info["used_pages"], info["total_pages"], args.warn_full_pct
                )
                print(summary)
                if warning:
                    print(warning)
                return 0
            verified = f"SHA-256={sha[:16]} ({len(raw_bytes)} B)"
            if args.raw:
                verified += f" raw={args.raw}"
            if args.output:
                verified += f" csv={args.output}"
            if confirm_post_offload_erase(
                info["sessions"], info["used_pages"], info["total_pages"],
                verified, "Proximity-1 RF", explicit_flag=args.erase_after,
                warn_pct=args.warn_full_pct,
            ):
                rep = rf_erase_all(port)
                print(f"[CFDP-RF] Erase reply: {rep['status_text']}")
                return 0 if rep["status"] == 0 else 1
            return 0

    if args.flight <= 0:
        print("ERROR: --flight N (1-based) is required for USB offload")
        return 2
    port_name, meta = dfl.find_target_port(
        dfl.TARGET_VEHICLE_ANY, override=args.port, verbose=True
    )
    if port_name is None:
        print(f"No vehicle port: {meta}")
        return 2
    with dfl.open_classified_port(
        port_name, target=dfl.TARGET_VEHICLE_ANY, timeout=0.5
    ) as port:
        print(f"[CFDP] Using raw CRC-32 LOGDUMP on {port_name} (read-only download).")
        rc_code = dfl.serial_download_flight(
            port, args.flight, args.output, args.raw, args.ccsds_out
        )
        if rc_code != 0:
            return rc_code
        list_text = dfl.serial_list_flights(port)
        sessions, used_pages, total_pages = parse_usb_storage_from_list(list_text)
        if args.no_erase_prompt and not args.erase_after:
            summary, warning = format_storage_status(
                used_pages, total_pages, args.warn_full_pct
            )
            print(summary)
            if warning:
                print(warning)
            return 0
        verified = f"flight={args.flight}"
        if args.raw:
            verified += f" raw={args.raw}"
        if args.output:
            verified += f" csv={args.output}"
        if confirm_post_offload_erase(
            sessions, used_pages, total_pages, verified, f"USB {port_name}",
            explicit_flag=args.erase_after, warn_pct=args.warn_full_pct,
        ):
            return 0 if usb_erase_all(port) else 1
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
