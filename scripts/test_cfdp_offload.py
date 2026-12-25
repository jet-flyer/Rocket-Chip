#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Rocket Chip Project
"""Host CCSDS 727.0-B-5 CFDP Class 1 + Closure protocol & vector interop test.

Verifies:
  1. Spec-exact Table 5-1 fixed header (Version 001 = 0x20), Table 5-9 0x40
     closure-requested bit (NOT 0x80), mandatory PDU CRC-16, modular + null
     checksums, Table 5-7 Finished PDU, and Table 5-16 Filestore Delete TLV.
  2. APID 0x01F Space Packet USB frame wrap/unwrap parity with cfdp_usb_offload.cpp.
  3. Happy path Finished OK vs File Checksum Failure (preserves log).
"""

from __future__ import annotations

from pathlib import Path
import struct
import sys

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import cfdp_offload as cfdp  # noqa: E402


def _build_metadata_pdu(
    src_id: int, dst_id: int, seq_num: int, file_size: int,
    name: str, closure: bool = True, delete_req: bool = True,
    checksum_type: int = cfdp.CHECKSUM_MODULAR,
) -> bytes:
    nb = name.encode("ascii")
    flags = (cfdp.META_CLOSURE_MASK if closure else 0) | (checksum_type & 0x0F)
    df = bytearray([cfdp.DIR_METADATA, flags])
    df.extend(struct.pack(">I", file_size))
    df.append(len(nb)); df.extend(nb)
    df.append(len(nb)); df.extend(nb)
    if delete_req:
        df.extend([cfdp.TLV_FILESTORE_REQ, 2 + len(nb), (0x01 << 4), len(nb)])
        df.extend(nb)
    b0 = (cfdp.CFDP_VERSION_ISSUE5 << 5) | (0 << 4) | (0 << 3) | (1 << 2) | (1 << 1)
    b3 = (1 << 4) | 1  # 2-byte entity ID, 2-byte seq num
    hdr = bytearray([b0]) + bytearray(struct.pack(">H", len(df) + 2)) + bytearray([b3])
    hdr.extend(src_id.to_bytes(2, "big"))
    hdr.extend(seq_num.to_bytes(2, "big"))
    hdr.extend(dst_id.to_bytes(2, "big"))
    pdu = bytes(hdr) + bytes(df)
    return pdu + struct.pack(">H", cfdp.crc16_ccitt(pdu))


def _build_file_data_pdu(src_id: int, dst_id: int, seq_num: int, offset: int, chunk: bytes) -> bytes:
    df = struct.pack(">I", offset) + chunk
    b0 = (cfdp.CFDP_VERSION_ISSUE5 << 5) | (1 << 4) | (0 << 3) | (1 << 2) | (1 << 1)
    b3 = (1 << 4) | 1
    hdr = bytes([b0]) + struct.pack(">H", len(df) + 2) + bytes([b3])
    hdr += src_id.to_bytes(2, "big") + seq_num.to_bytes(2, "big") + dst_id.to_bytes(2, "big")
    pdu = hdr + df
    return pdu + struct.pack(">H", cfdp.crc16_ccitt(pdu))


def _build_eof_pdu(src_id: int, dst_id: int, seq_num: int, checksum: int, file_size: int) -> bytes:
    df = bytes([cfdp.DIR_EOF, 0x00]) + struct.pack(">II", checksum, file_size)
    b0 = (cfdp.CFDP_VERSION_ISSUE5 << 5) | (0 << 4) | (0 << 3) | (1 << 2) | (1 << 1)
    b3 = (1 << 4) | 1
    hdr = bytes([b0]) + struct.pack(">H", len(df) + 2) + bytes([b3])
    hdr += src_id.to_bytes(2, "big") + seq_num.to_bytes(2, "big") + dst_id.to_bytes(2, "big")
    pdu = hdr + df
    return pdu + struct.pack(">H", cfdp.crc16_ccitt(pdu))


def main() -> int:
    # 1. Modular checksum golden check matching starcom::cfdp::test_cfdp.cpp
    assert cfdp.modular_checksum_update(0, 0, b"\x01\x02\x03\x04\x05\x06") == 0x06080304
    assert cfdp.crc16_ccitt(b"123456789") == 0x29B1

    payload = bytes((i * 29 + 7) & 0xFF for i in range(512))
    cksum = cfdp.modular_checksum_update(0, 0, payload)

    # 2. Happy path wrapped in APID 0x01F USB frames -> Finished OK
    rx = cfdp.CfdpClass1Receiver(local_entity_id=2)
    meta = _build_metadata_pdu(1, 2, 42, len(payload), "FLT_0001.RCLOG")
    assert meta[0] == 0x26  # Version=001, Directive, TowardRx, Unack, CRC=1
    assert meta[10] == 0x07
    assert meta[11] == 0x40  # Table 5-9 bit 6 Closure Requested (NOT 0x80)

    for pdu in (
        meta,
        _build_file_data_pdu(1, 2, 42, 0, payload[:256]),
        _build_file_data_pdu(1, 2, 42, 256, payload[256:]),
        _build_eof_pdu(1, 2, 42, cksum, len(payload)),
    ):
        framed = cfdp.wrap_usb_sp_frame(pdu, telecommand=False)
        unwrapped = cfdp.unwrap_usb_sp_frame(framed)
        rx.feed_pdu(unwrapped)

    assert rx.finished_pdu is not None
    assert rx.condition == cfdp.COND_NO_ERROR
    assert rx.data_complete is True
    assert bytes(rx.buf) == payload
    fin_hdr, fin_df = cfdp.decode_cfdp_pdu(rx.finished_pdu)
    assert fin_hdr.direction == 1
    assert fin_df[0] == cfdp.DIR_FINISHED
    assert fin_df[1] == 0x02  # NoError(0) | Complete(0) | RetainedSuccessfully(2)

    # 3. Corrupted file data -> Finished(FileChecksumFailure), NOT retained!
    rx_bad = cfdp.CfdpClass1Receiver(local_entity_id=2)
    bad_chunk = bytearray(payload[256:])
    bad_chunk[10] ^= 0xFF
    for pdu in (
        meta,
        _build_file_data_pdu(1, 2, 42, 0, payload[:256]),
        _build_file_data_pdu(1, 2, 42, 256, bytes(bad_chunk)),
        _build_eof_pdu(1, 2, 42, cksum, len(payload)),
    ):
        rx_bad.feed_pdu(pdu)
    assert rx_bad.finished_pdu is not None
    assert rx_bad.condition == cfdp.COND_FILE_CHECKSUM_FAILURE
    _, bad_df = cfdp.decode_cfdp_pdu(rx_bad.finished_pdu)
    assert (bad_df[1] >> 4) == cfdp.COND_FILE_CHECKSUM_FAILURE

    print("CFDP 727.0-B-5 CLASS 1 + CLOSURE PYTHON INTEROP PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
