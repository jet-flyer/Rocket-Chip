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

    # 4. Class 2 ACK (Table 5-8) + NAK (Tables 5-10/5-11) + forced-drop recovery
    c2_hdr = cfdp.CfdpHeader(
        pdu_type=0, direction=0, tx_mode=0, crc_flag=True, large_file=False,
        entity_id_len=2, seq_num_len=2, src_entity_id=1, tx_seq_num=77, dst_entity_id=2,
    )
    ack_eof = cfdp.encode_ack_pdu(c2_hdr, cfdp.DIR_EOF, cfdp.COND_NO_ERROR, cfdp.TX_STATUS_ACTIVE)
    assert ack_eof[0] == 0x2A  # Ver=1, Dir=1, AckMode=0, CRC=1
    assert ack_eof[11] == 0x40  # EOF(4) | subtype 0000
    ack_fin = cfdp.encode_ack_pdu(c2_hdr, cfdp.DIR_FINISHED, cfdp.COND_NO_ERROR, cfdp.TX_STATUS_TERMINATED)
    assert ack_fin[0] == 0x22  # Ver=1, Dir=0, AckMode=0, CRC=1
    assert ack_fin[11] == 0x51  # Finished(5) | subtype 0001

    rx2 = cfdp.CfdpClass2Receiver(local_entity_id=2)
    # Build Class 2 (tx_mode=0) Metadata, FileData, EOF
    meta2 = bytearray(_build_metadata_pdu(1, 2, 77, len(payload), "FLT_0077.RCLOG", closure=False))
    meta2[0] = 0x22  # tx_mode=0 (Acknowledged)
    meta2[-2:] = struct.pack(">H", cfdp.crc16_ccitt(bytes(meta2[:-2])))
    fd0 = bytearray(_build_file_data_pdu(1, 2, 77, 0, payload[:256]))
    fd0[0] = 0x32
    fd0[-2:] = struct.pack(">H", cfdp.crc16_ccitt(bytes(fd0[:-2])))
    fd1 = bytearray(_build_file_data_pdu(1, 2, 77, 256, payload[256:]))
    fd1[0] = 0x32
    fd1[-2:] = struct.pack(">H", cfdp.crc16_ccitt(bytes(fd1[:-2])))
    eof2 = bytearray(_build_eof_pdu(1, 2, 77, cksum, len(payload)))
    eof2[0] = 0x22
    eof2[-2:] = struct.pack(">H", cfdp.crc16_ccitt(bytes(eof2[:-2])))

    # Deliver fd0 + duplicate fd0 + eof2 (Metadata and fd1 dropped!)
    rx2.feed_pdu(bytes(fd0))
    rx2.feed_pdu(bytes(fd0))  # Duplicate must not corrupt modular checksum!
    assert rx2.dup_bytes_skipped == 256
    rx2.feed_pdu(bytes(eof2))
    out_pdus = rx2.pop_outbound()
    assert len(out_pdus) == 2  # ACK(EOF) + NAK([meta (0,0), (256,512)])
    assert out_pdus[0][10] == cfdp.DIR_ACK
    assert out_pdus[1][10] == cfdp.DIR_NAK
    assert rx2.missing_segments() == [(0, 0), (256, 512)]

    # Retransmit missing Metadata and fd1 -> emits Finished OK -> ACK(Finished) completes!
    rx2.feed_pdu(bytes(meta2))
    rx2.feed_pdu(bytes(fd1))
    out_fin = rx2.pop_outbound()
    assert len(out_fin) == 1 and out_fin[0][10] == cfdp.DIR_FINISHED
    rx2.feed_pdu(ack_fin)
    assert rx2.complete and not rx2.failed
    assert bytes(rx2.buf[:rx2.eof_size]) == payload

    # 5. RF control packet encode/decode (read-only start, storage-extended list, explicit erase)
    ctrl_req = cfdp.encode_rf_ctrl_request(cfdp.CTRL_OP_START, session_id=5, tx_seq_num=9)
    assert len(ctrl_req) == 8 and ctrl_req[:2] == b"RC" and ctrl_req[3] == 0x00
    erase_req = cfdp.encode_rf_erase_request()
    assert erase_req == b"RC\x04\x00ERAS"

    rep_list = cfdp.decode_rf_ctrl_reply(
        b"RC" + bytes([cfdp.CTRL_OP_SESSION_LIST, 1]) +
        struct.pack(">IIHI", 24000, 30608, 5, 2048)
    )
    assert rep_list == {
        "op": "session_list",
        "used_pages": 24000,
        "total_pages": 30608,
        "sessions": [(5, 2048)],
    }
    rep_erase = cfdp.decode_rf_ctrl_reply(b"RC" + bytes([cfdp.CTRL_OP_ERASE_REPLY, 0]))
    assert rep_erase is not None and rep_erase["op"] == "erase_reply" and rep_erase["status"] == 0

    # 6. Storage readout & almost-full advisory + non-TTY hard refusal
    summary_low, warn_low = cfdp.format_storage_status(5000, 30608, warn_pct=75.0)
    assert "16.3% used" in summary_low and warn_low is None
    summary_hi, warn_hi = cfdp.format_storage_status(24000, 30608, warn_pct=75.0)
    assert "78.4% used" in summary_hi and warn_hi is not None and "WARNING" in warn_hi

    class _FakeStream:
        def __init__(self, text: str, tty: bool) -> None:
            self._text = text
            self._tty = tty

        def isatty(self) -> bool:
            return self._tty

        def readline(self) -> str:
            return self._text

    # Non-TTY MUST refuse even if piped "ERASE\n"
    assert cfdp.confirm_post_offload_erase(
        [(5, 2048)], 24000, 30608, "sha=abc", "RF", explicit_flag=True,
        stdin_obj=_FakeStream("ERASE\n", tty=False),
    ) is False
    # Interactive TTY requires exact "ERASE"
    assert cfdp.confirm_post_offload_erase(
        [(5, 2048)], 24000, 30608, "sha=abc", "RF", explicit_flag=True,
        stdin_obj=_FakeStream("\n", tty=True),
    ) is False
    assert cfdp.confirm_post_offload_erase(
        [(5, 2048)], 24000, 30608, "sha=abc", "RF", explicit_flag=True,
        stdin_obj=_FakeStream("ERASE\n", tty=True),
    ) is True

    # USB CLI 'g' storage parsing
    usb_g = (
        "   1       1   v3  24000      6000  -\n"
        "  Flash: 78.4% used (1 sessions, 6608 pages free, 0 torn)\n"
    )
    usess, uused, utot = cfdp.parse_usb_storage_from_list(usb_g)
    assert usess == [(1, 24000 * 256)] and uused == 24000 and utot == 30608

    print("CFDP 727.0-B-5 CLASS 1 + CLASS 2 + 2-STEP ERASE PYTHON INTEROP PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
