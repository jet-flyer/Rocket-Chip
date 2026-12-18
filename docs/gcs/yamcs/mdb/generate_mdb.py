#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2025-2026 Rocket Chip Project
"""Generate CCSDS 660.0-B-2 XTCE Mission Database (rocketchip.xml) via yamcs-pymdb.

Mirrors the exact big-endian wire layouts in src/starcom_adapt/rc_sdu_codecs.{h,cpp}
and directional APIDs in src/starcom_adapt/prox_link_session.h:
  - 0x001 NavTm        (TM, sec_hdr=1, 57 B: 6 B pri hdr + 6 B CUC L2 + 40 B nav + 1 B flags + 4 B CUC L1 TAI)
  - 0x002 DiagTm       (TM, sec_hdr=1, 43 B: 6 B pri hdr + 6 B CUC L2 + 31 B link/time correlation)
  - 0x003 CmdTc        (TC, sec_hdr=0, 30 B: 6 B pri hdr + 24 B big-endian command)
  - 0x006 CmdAckTm     (TM, sec_hdr=0, 12/18/20 B: 6 B pri hdr + 6 B base + typed sub-payload)

Usage:
  python docs/gcs/yamcs/mdb/generate_mdb.py           # write rocketchip.xml
  python docs/gcs/yamcs/mdb/generate_mdb.py --check   # verify rocketchip.xml is up to date
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

from yamcs.pymdb import (
    ArgumentEntry,
    Command,
    Container,
    EnumeratedParameter,
    FixedValueEntry,
    FloatArgument,
    FloatParameter,
    IntegerArgument,
    IntegerParameter,
    ParameterEntry,
    System,
    all_of,
    eq,
    float32_t,
    int8_t,
    int16_t,
    int32_t,
    uint1_t,
    uint2_t,
    uint3_t,
    uint8_t,
    uint11_t,
    uint14_t,
    uint16_t,
    uint32_t,
)


def build_system() -> System:
    sys_rc = System(
        "RocketChip",
        short_description="Rocket-Chip CCSDS Space Packet Mission Database (Starcom COP-P)",
    )

    # =========================================================================
    # CCSDS 133.0-B-2 Space Packet Primary Header (6 octets, big-endian)
    # =========================================================================
    ccsds_version = IntegerParameter(
        system=sys_rc, name="ccsds_version", signed=False, encoding=uint3_t
    )
    ccsds_type = IntegerParameter(
        system=sys_rc,
        name="ccsds_type",
        signed=False,
        encoding=uint1_t,
        short_description="0 = TM (telemetry), 1 = TC (telecommand)",
    )
    ccsds_sec_hdr_flag = IntegerParameter(
        system=sys_rc,
        name="ccsds_sec_hdr_flag",
        signed=False,
        encoding=uint1_t,
        short_description="1 = secondary header present (NavTm CUC L2)",
    )
    ccsds_apid = IntegerParameter(
        system=sys_rc, name="ccsds_apid", signed=False, encoding=uint11_t
    )
    ccsds_seq_flags = IntegerParameter(
        system=sys_rc, name="ccsds_seq_flags", signed=False, encoding=uint2_t
    )
    ccsds_seq_count = IntegerParameter(
        system=sys_rc, name="ccsds_seq_count", signed=False, encoding=uint14_t
    )
    ccsds_data_len = IntegerParameter(
        system=sys_rc,
        name="ccsds_data_len",
        signed=False,
        units="octets",
        encoding=uint16_t,
        short_description="Packet data field length minus 1 (133.0-B-2 §4.1.3.5.3)",
    )

    space_packet = Container(
        system=sys_rc,
        name="SpacePacket",
        abstract=True,
        short_description="CCSDS 133.0-B-2 Space Packet Primary Header",
        entries=[
            ParameterEntry(ccsds_version),
            ParameterEntry(ccsds_type),
            ParameterEntry(ccsds_sec_hdr_flag),
            ParameterEntry(ccsds_apid),
            ParameterEntry(ccsds_seq_flags),
            ParameterEntry(ccsds_seq_count),
            ParameterEntry(ccsds_data_len),
        ],
    )

    # =========================================================================
    # APID 0x001: NavTm (TM, sec_hdr=1, 51 B Packet Data Field -> 57 B total)
    # =========================================================================
    cuc_l2_coarse_s = IntegerParameter(
        system=sys_rc,
        name="cuc_l2_coarse_s",
        signed=False,
        units="s",
        encoding=uint32_t,
        short_description="CCSDS 301.0-B-4 §3.2 CUC Level 2 (P=0x2E) coarse seconds (boot or MET)",
    )
    cuc_l2_fine = IntegerParameter(
        system=sys_rc,
        name="cuc_l2_fine",
        signed=False,
        units="1/65536 s",
        encoding=uint16_t,
        short_description="CCSDS 301.0-B-4 §3.2 CUC Level 2 (P=0x2E) 16-bit fractional second",
    )
    q_w = IntegerParameter(system=sys_rc, name="q_w", signed=True, encoding=int16_t)
    q_x = IntegerParameter(system=sys_rc, name="q_x", signed=True, encoding=int16_t)
    q_y = IntegerParameter(system=sys_rc, name="q_y", signed=True, encoding=int16_t)
    q_z = IntegerParameter(system=sys_rc, name="q_z", signed=True, encoding=int16_t)
    lat_1e7 = IntegerParameter(
        system=sys_rc, name="lat_1e7", signed=True, units="1e-7 deg", encoding=int32_t
    )
    lon_1e7 = IntegerParameter(
        system=sys_rc, name="lon_1e7", signed=True, units="1e-7 deg", encoding=int32_t
    )
    alt_mm = IntegerParameter(
        system=sys_rc, name="alt_mm", signed=True, units="mm", encoding=int32_t
    )
    vel_n_cms = IntegerParameter(
        system=sys_rc, name="vel_n_cms", signed=True, units="cm/s", encoding=int16_t
    )
    vel_e_cms = IntegerParameter(
        system=sys_rc, name="vel_e_cms", signed=True, units="cm/s", encoding=int16_t
    )
    vel_d_cms = IntegerParameter(
        system=sys_rc, name="vel_d_cms", signed=True, units="cm/s", encoding=int16_t
    )
    baro_alt_mm = IntegerParameter(
        system=sys_rc, name="baro_alt_mm", signed=True, units="mm", encoding=int32_t
    )
    baro_vvel_cms = IntegerParameter(
        system=sys_rc, name="baro_vvel_cms", signed=True, units="cm/s", encoding=int16_t
    )
    gps_speed_cms = IntegerParameter(
        system=sys_rc, name="gps_speed_cms", signed=False, units="cm/s", encoding=uint16_t
    )
    gps_fix_sats = IntegerParameter(
        system=sys_rc, name="gps_fix_sats", signed=False, encoding=uint8_t
    )
    flight_state = IntegerParameter(
        system=sys_rc, name="flight_state", signed=False, encoding=uint8_t
    )
    health = IntegerParameter(
        system=sys_rc, name="health", signed=False, encoding=uint8_t
    )
    temperature_c = IntegerParameter(
        system=sys_rc, name="temperature_c", signed=True, units="degC", encoding=int8_t
    )
    battery_mv = IntegerParameter(
        system=sys_rc, name="battery_mv", signed=False, units="mV", encoding=uint16_t
    )
    flags = IntegerParameter(
        system=sys_rc,
        name="flags",
        signed=False,
        encoding=uint8_t,
        short_description="[0]=zupt [1]=met_mission [2]=tai_correlated [3]=met_days",
    )
    cuc_l1_tai_s = IntegerParameter(
        system=sys_rc,
        name="cuc_l1_tai_s",
        signed=False,
        units="s",
        encoding=uint32_t,
        short_description="CCSDS 301.0-B-4 §3.2 CUC Level 1 (P=0x1C) TAI s since 1958-01-01 (0 if uncorrelated)",
    )

    Container(
        system=sys_rc,
        name="NavTm",
        base=space_packet,
        condition=all_of(
            eq(ccsds_type, 0),
            eq(ccsds_sec_hdr_flag, 1),
            eq(ccsds_apid, 1),
        ),
        short_description="Navigation telemetry (APID 0x001, 51 B big-endian SDU)",
        entries=[
            ParameterEntry(cuc_l2_coarse_s),
            ParameterEntry(cuc_l2_fine),
            ParameterEntry(q_w),
            ParameterEntry(q_x),
            ParameterEntry(q_y),
            ParameterEntry(q_z),
            ParameterEntry(lat_1e7),
            ParameterEntry(lon_1e7),
            ParameterEntry(alt_mm),
            ParameterEntry(vel_n_cms),
            ParameterEntry(vel_e_cms),
            ParameterEntry(vel_d_cms),
            ParameterEntry(baro_alt_mm),
            ParameterEntry(baro_vvel_cms),
            ParameterEntry(gps_speed_cms),
            ParameterEntry(gps_fix_sats),
            ParameterEntry(flight_state),
            ParameterEntry(health),
            ParameterEntry(temperature_c),
            ParameterEntry(battery_mv),
            ParameterEntry(flags),
            ParameterEntry(cuc_l1_tai_s),
        ],
    )

    # =========================================================================
    # APID 0x002: DiagTm (TM, sec_hdr=1, 37 B Packet Data Field -> 43 B total)
    # =========================================================================
    diag_flags = IntegerParameter(
        system=sys_rc,
        name="diag_flags",
        signed=False,
        encoding=uint8_t,
        short_description="[0]=fsk [1]=tai [2]=td_synced [3]=tx_tag_valid [4]=rx_tag_valid",
    )
    diag_tx_rate_idx = IntegerParameter(
        system=sys_rc, name="diag_tx_rate_idx", signed=False, encoding=uint8_t
    )
    diag_rx_rate_idx = IntegerParameter(
        system=sys_rc, name="diag_rx_rate_idx", signed=False, encoding=uint8_t
    )
    diag_last_tx_fsn = IntegerParameter(
        system=sys_rc, name="diag_last_tx_fsn", signed=False, encoding=uint8_t
    )
    diag_last_rx_fsn = IntegerParameter(
        system=sys_rc, name="diag_last_rx_fsn", signed=False, encoding=uint8_t
    )
    diag_last_rssi_dbm = IntegerParameter(
        system=sys_rc,
        name="diag_last_rssi_dbm",
        signed=True,
        units="dBm",
        encoding=int16_t,
    )
    diag_last_fei_hz = IntegerParameter(
        system=sys_rc,
        name="diag_last_fei_hz",
        signed=True,
        units="Hz",
        encoding=int32_t,
    )
    diag_tx_tag_coarse_s = IntegerParameter(
        system=sys_rc,
        name="diag_tx_tag_coarse_s",
        signed=False,
        units="s",
        encoding=uint32_t,
    )
    diag_tx_tag_fine = IntegerParameter(
        system=sys_rc,
        name="diag_tx_tag_fine",
        signed=False,
        units="1/65536 s",
        encoding=uint16_t,
    )
    diag_rx_tag_coarse_s = IntegerParameter(
        system=sys_rc,
        name="diag_rx_tag_coarse_s",
        signed=False,
        units="s",
        encoding=uint32_t,
    )
    diag_rx_tag_fine = IntegerParameter(
        system=sys_rc,
        name="diag_rx_tag_fine",
        signed=False,
        units="1/65536 s",
        encoding=uint16_t,
    )
    diag_corr_err_us = IntegerParameter(
        system=sys_rc,
        name="diag_corr_err_us",
        signed=True,
        units="us",
        encoding=int32_t,
    )
    diag_time_dist_rx_count = IntegerParameter(
        system=sys_rc,
        name="diag_time_dist_rx_count",
        signed=False,
        encoding=uint16_t,
    )
    diag_rx_crc_errors = IntegerParameter(
        system=sys_rc, name="diag_rx_crc_errors", signed=False, encoding=uint16_t
    )

    Container(
        system=sys_rc,
        name="DiagTm",
        base=space_packet,
        condition=all_of(
            eq(ccsds_type, 0),
            eq(ccsds_sec_hdr_flag, 1),
            eq(ccsds_apid, 2),
        ),
        short_description="Link & time correlation diagnostics (APID 0x002, 37 B big-endian SDU)",
        entries=[
            ParameterEntry(cuc_l2_coarse_s),
            ParameterEntry(cuc_l2_fine),
            ParameterEntry(diag_flags),
            ParameterEntry(diag_tx_rate_idx),
            ParameterEntry(diag_rx_rate_idx),
            ParameterEntry(diag_last_tx_fsn),
            ParameterEntry(diag_last_rx_fsn),
            ParameterEntry(diag_last_rssi_dbm),
            ParameterEntry(diag_last_fei_hz),
            ParameterEntry(diag_tx_tag_coarse_s),
            ParameterEntry(diag_tx_tag_fine),
            ParameterEntry(diag_rx_tag_coarse_s),
            ParameterEntry(diag_rx_tag_fine),
            ParameterEntry(diag_corr_err_us),
            ParameterEntry(diag_time_dist_rx_count),
            ParameterEntry(diag_rx_crc_errors),
        ],
    )

    # =========================================================================
    # APID 0x006: CmdAckTm (TM, sec_hdr=0, 6 B base + typed sub-payload)
    # =========================================================================
    ack_cmd_seq = IntegerParameter(
        system=sys_rc, name="ack_cmd_seq", signed=False, encoding=uint8_t
    )
    ack_cmd_id = IntegerParameter(
        system=sys_rc, name="ack_cmd_id", signed=False, encoding=uint16_t
    )
    ack_result = EnumeratedParameter(
        system=sys_rc,
        name="ack_result",
        encoding=uint8_t,
        choices=[(0, "ACCEPTED"), (1, "DENIED"), (2, "FAILED")],
    )
    ack_reject_reason = IntegerParameter(
        system=sys_rc, name="ack_reject_reason", signed=False, encoding=uint8_t
    )
    ack_payload_kind = EnumeratedParameter(
        system=sys_rc,
        name="ack_payload_kind",
        encoding=uint8_t,
        choices=[(0, "NONE"), (1, "RADIO_CONFIG"), (2, "TMINUS_ECHO")],
    )

    cmd_ack_base = Container(
        system=sys_rc,
        name="CmdAckTm",
        base=space_packet,
        condition=all_of(
            eq(ccsds_type, 0),
            eq(ccsds_sec_hdr_flag, 0),
            eq(ccsds_apid, 6),
        ),
        short_description="Command execution ACK base (APID 0x006)",
        entries=[
            ParameterEntry(ack_cmd_seq),
            ParameterEntry(ack_cmd_id),
            ParameterEntry(ack_result),
            ParameterEntry(ack_reject_reason),
            ParameterEntry(ack_payload_kind),
        ],
    )

    Container(
        system=sys_rc,
        name="CmdAckNone",
        base=cmd_ack_base,
        condition=eq(ack_payload_kind, "NONE"),
        short_description="Command ACK with no trailing payload (6 B SDU)",
        entries=[],
    )

    ack_bw_khz = IntegerParameter(
        system=sys_rc, name="ack_bw_khz", signed=False, units="kHz", encoding=uint16_t
    )
    ack_nav_hz = IntegerParameter(
        system=sys_rc, name="ack_nav_hz", signed=False, units="Hz", encoding=uint8_t
    )
    ack_sf = IntegerParameter(
        system=sys_rc, name="ack_sf", signed=False, encoding=uint8_t
    )
    ack_cr = IntegerParameter(
        system=sys_rc, name="ack_cr", signed=False, encoding=uint8_t
    )
    ack_power_dbm = IntegerParameter(
        system=sys_rc, name="ack_power_dbm", signed=False, units="dBm", encoding=uint8_t
    )

    Container(
        system=sys_rc,
        name="CmdAckRadioConfig",
        base=cmd_ack_base,
        condition=eq(ack_payload_kind, "RADIO_CONFIG"),
        short_description="QUERY_RADIO_CONFIG typed ACK payload (12 B SDU)",
        entries=[
            ParameterEntry(ack_bw_khz),
            ParameterEntry(ack_nav_hz),
            ParameterEntry(ack_sf),
            ParameterEntry(ack_cr),
            ParameterEntry(ack_power_dbm),
        ],
    )

    ack_tminus_accepted_sod = IntegerParameter(
        system=sys_rc,
        name="ack_tminus_accepted_sod",
        signed=False,
        units="s",
        encoding=uint32_t,
    )
    ack_tminus_vehicle_now_sod = IntegerParameter(
        system=sys_rc,
        name="ack_tminus_vehicle_now_sod",
        signed=False,
        units="s",
        encoding=uint32_t,
    )

    Container(
        system=sys_rc,
        name="CmdAckTMinus",
        base=cmd_ack_base,
        condition=eq(ack_payload_kind, "TMINUS_ECHO"),
        short_description="T-minus appointment typed ACK payload (14 B SDU)",
        entries=[
            ParameterEntry(ack_tminus_accepted_sod),
            ParameterEntry(ack_tminus_vehicle_now_sod),
        ],
    )

    # =========================================================================
    # APID 0x003: CmdTc (TC, sec_hdr=0, 24 B Packet Data Field -> 30 B total)
    # Mirror container for TM/archive inspection + MetaCommands for TC uplink
    # =========================================================================
    tc_cmd_id = IntegerParameter(
        system=sys_rc, name="tc_cmd_id", signed=False, encoding=uint16_t
    )
    tc_cmd_seq = IntegerParameter(
        system=sys_rc, name="tc_cmd_seq", signed=False, encoding=uint8_t
    )
    tc_reserved = IntegerParameter(
        system=sys_rc, name="tc_reserved", signed=False, encoding=uint8_t
    )
    tc_p1 = FloatParameter(system=sys_rc, name="tc_p1", encoding=float32_t)
    tc_p2 = FloatParameter(system=sys_rc, name="tc_p2", encoding=float32_t)
    tc_p3 = FloatParameter(system=sys_rc, name="tc_p3", encoding=float32_t)
    tc_p4 = FloatParameter(system=sys_rc, name="tc_p4", encoding=float32_t)
    tc_p5 = FloatParameter(system=sys_rc, name="tc_p5", encoding=float32_t)

    Container(
        system=sys_rc,
        name="CmdTcInspect",
        base=space_packet,
        condition=all_of(
            eq(ccsds_type, 1),
            eq(ccsds_sec_hdr_flag, 0),
            eq(ccsds_apid, 3),
        ),
        short_description="Telecommand wire inspection container (APID 0x003, 24 B SDU)",
        entries=[
            ParameterEntry(tc_cmd_id),
            ParameterEntry(tc_cmd_seq),
            ParameterEntry(tc_reserved),
            ParameterEntry(tc_p1),
            ParameterEntry(tc_p2),
            ParameterEntry(tc_p3),
            ParameterEntry(tc_p4),
            ParameterEntry(tc_p5),
        ],
    )

    # TC MetaCommand hierarchy for Yamcs commanding (Step 4.4c ready)
    arg_cmd_id = IntegerArgument(name="cmd_id", signed=False, encoding=uint16_t)
    arg_cmd_seq = IntegerArgument(
        name="cmd_seq", signed=False, default=0, encoding=uint8_t
    )
    arg_p1 = FloatArgument(name="p1", default=0.0, encoding=float32_t)
    arg_p2 = FloatArgument(name="p2", default=0.0, encoding=float32_t)
    arg_p3 = FloatArgument(name="p3", default=0.0, encoding=float32_t)
    arg_p4 = FloatArgument(name="p4", default=0.0, encoding=float32_t)
    arg_p5 = FloatArgument(name="p5", default=0.0, encoding=float32_t)

    cmd_base = Command(
        system=sys_rc,
        name="CmdTcBase",
        abstract=True,
        short_description="Rocket-Chip Telecommand Space Packet (APID 0x003, 30 B)",
        arguments=[arg_cmd_id, arg_cmd_seq, arg_p1, arg_p2, arg_p3, arg_p4, arg_p5],
        entries=[
            FixedValueEntry(name="ccsds_pri_hdr_id", binary="1003", bits=16),
            FixedValueEntry(name="ccsds_seq_flags", binary="03", bits=2),
            FixedValueEntry(name="ccsds_seq_count", binary="0000", bits=14),
            FixedValueEntry(name="ccsds_data_len", binary="0017", bits=16),
            ArgumentEntry(arg_cmd_id),
            ArgumentEntry(arg_cmd_seq),
            FixedValueEntry(name="reserved", binary="00", bits=8),
            ArgumentEntry(arg_p1),
            ArgumentEntry(arg_p2),
            ArgumentEntry(arg_p3),
            ArgumentEntry(arg_p4),
            ArgumentEntry(arg_p5),
        ],
    )

    Command(
        system=sys_rc,
        name="ARM",
        base=cmd_base,
        assignments={"cmd_id": 400, "p1": 1.0},
        short_description="Arm vehicle flight director (MAV_CMD_COMPONENT_ARM_DISARM)",
    )
    Command(
        system=sys_rc,
        name="DISARM",
        base=cmd_base,
        assignments={"cmd_id": 400, "p1": 0.0},
        short_description="Disarm vehicle flight director",
    )
    Command(
        system=sys_rc,
        name="ABORT",
        base=cmd_base,
        assignments={"cmd_id": 185},
        short_description="Flight termination / abort (MAV_CMD_DO_FLIGHTTERMINATION)",
    )
    Command(
        system=sys_rc,
        name="SET_RADIO_CONFIG",
        base=cmd_base,
        assignments={"cmd_id": 31011},
        short_description="Set radio config (p1=bw_khz, p2=nav_hz, p3=sf, p4=cr, p5=pwr_dbm)",
    )
    Command(
        system=sys_rc,
        name="QUERY_RADIO_CONFIG",
        base=cmd_base,
        assignments={"cmd_id": 31012},
        short_description="Query vehicle live radio configuration",
    )
    Command(
        system=sys_rc,
        name="TMINUS",
        base=cmd_base,
        assignments={"cmd_id": 31013},
        short_description="Set T-minus appointment (p1=0 relative min / 1 UTC sod, p2=value)",
    )

    return sys_rc


def render_xml() -> str:
    system = build_system()
    xml = system.dumps(
        format="xtce-1.2",
        top_comment="Generated by docs/gcs/yamcs/mdb/generate_mdb.py — DO NOT EDIT BY HAND.",
    )
    return xml.replace("\r\n", "\n")


def main() -> int:
    default_out = Path(__file__).resolve().parent / "rocketchip.xml"
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=default_out)
    ap.add_argument(
        "--check",
        action="store_true",
        help="Exit non-zero if rocketchip.xml differs from generated XTCE",
    )
    args = ap.parse_args()

    rendered = render_xml()
    if args.check:
        if not args.out.exists():
            print(f"MISSING: {args.out}", file=sys.stderr)
            return 1
        existing = args.out.read_text(encoding="utf-8").replace("\r\n", "\n")
        if existing != rendered:
            print(
                f"STALE: {args.out} differs from generate_mdb.py output. "
                "Re-run: python docs/gcs/yamcs/mdb/generate_mdb.py",
                file=sys.stderr,
            )
            return 1
        print(f"OK: {args.out} matches generate_mdb.py ({len(rendered)} bytes)")
        return 0

    args.out.write_text(rendered, encoding="utf-8", newline="\n")
    print(f"Wrote {args.out} ({len(rendered)} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
