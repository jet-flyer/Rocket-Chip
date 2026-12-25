#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2025-2026 Rocket Chip Project
"""Verify C++ rc_sdu_codecs Space Packet bytes against XTCE 1.2 (rocketchip.xml)
and (in --live-yamcs mode) against a real running Yamcs 5.x Docker instance.

Two modes:
  --offline      Always-on deterministic ctest check (<1s, no Docker):
                 1) Verifies rocketchip.xml matches generate_mdb.py (--check)
                 2) Parses rocketchip.xml directly as CCSDS 660.0-B-2 XTCE 1.2
                 3) Decodes live C++ bytes from emit_sdu_vectors and asserts 100% parity
  --live-yamcs   Real Yamcs 5.x Docker XTCE oracle:
                 1) Uses running Yamcs on 127.0.0.1:8090 (or starts docker compose)
                 2) Sends C++ Space Packet bytes over UDP to Yamcs UdpTmDataLink
                 3) Queries Yamcs REST API and asserts Yamcs decoded every field
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import socket
import struct
import subprocess
import sys
import time
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET


XTCE_NS = {"xtce": "http://www.omg.org/spec/XTCE/20180204"}


class BitReader:
    def __init__(self, data: bytes) -> None:
        self.data = data
        self.bitpos = 0

    def read_uint(self, bits: int) -> int:
        val = 0
        for _ in range(bits):
            byte_i = self.bitpos // 8
            bit_in_byte = 7 - (self.bitpos % 8)
            bit = (self.data[byte_i] >> bit_in_byte) & 1
            val = (val << 1) | bit
            self.bitpos += 1
        return val

    def read_int(self, bits: int) -> int:
        raw = self.read_uint(bits)
        if raw & (1 << (bits - 1)):
            raw -= 1 << bits
        return raw

    def read_float32_be(self) -> float:
        raw = self.read_uint(32)
        return struct.unpack(">f", raw.to_bytes(4, "big"))[0]


def parse_xtce(xml_path: Path) -> tuple[dict, dict, dict]:
    root = ET.parse(xml_path).getroot()
    tm = root.find("xtce:TelemetryMetaData", XTCE_NS)
    assert tm is not None, "Missing TelemetryMetaData in XTCE XML"

    types: dict[str, dict] = {}
    pts = tm.find("xtce:ParameterTypeSet", XTCE_NS)
    assert pts is not None
    for el in pts:
        tag = el.tag.split("}")[-1]
        name = el.attrib["name"]
        if tag == "IntegerParameterType":
            enc = el.find("xtce:IntegerDataEncoding", XTCE_NS)
            assert enc is not None
            types[name] = {
                "kind": "int",
                "bits": int(enc.attrib["sizeInBits"]),
                "signed": enc.attrib.get("encoding", "unsigned") == "twosComplement",
                "byte_order": enc.attrib.get("byteOrder", "mostSignificantByteFirst"),
            }
        elif tag == "FloatParameterType":
            enc = el.find("xtce:FloatDataEncoding", XTCE_NS)
            assert enc is not None
            types[name] = {
                "kind": "float",
                "bits": int(enc.attrib["sizeInBits"]),
                "byte_order": enc.attrib.get("byteOrder", "mostSignificantByteFirst"),
            }
        elif tag == "EnumeratedParameterType":
            enc = el.find("xtce:IntegerDataEncoding", XTCE_NS)
            assert enc is not None
            choices: dict[int, str] = {}
            elist = el.find("xtce:EnumerationList", XTCE_NS)
            if elist is not None:
                for item in elist.findall("xtce:Enumeration", XTCE_NS):
                    choices[int(item.attrib["value"])] = item.attrib["label"]
            types[name] = {
                "kind": "enum",
                "bits": int(enc.attrib["sizeInBits"]),
                "choices": choices,
            }
        elif tag == "AggregateParameterType":
            members: list[tuple[str, str]] = []
            mlist = el.find("xtce:MemberList", XTCE_NS)
            if mlist is not None:
                for m in mlist.findall("xtce:Member", XTCE_NS):
                    members.append((m.attrib["name"], m.attrib["typeRef"]))
            types[name] = {
                "kind": "aggregate",
                "members": members,
            }
        elif tag == "ArrayParameterType":
            elem_ref = el.attrib["arrayTypeRef"]
            dim = el.find("xtce:DimensionList/xtce:Dimension", XTCE_NS)
            assert dim is not None
            end_el = dim.find("xtce:EndingIndex", XTCE_NS)
            assert end_el is not None
            dyn = end_el.find("xtce:DynamicValue", XTCE_NS)
            assert dyn is not None
            pref = dyn.find("xtce:ParameterInstanceRef", XTCE_NS)
            assert pref is not None
            adj = dyn.find("xtce:LinearAdjustment", XTCE_NS)
            intercept = int(adj.attrib.get("intercept", "0")) if adj is not None else 0
            types[name] = {
                "kind": "array",
                "elem_type": elem_ref,
                "len_param": pref.attrib["parameterRef"],
                "intercept": intercept,
            }

    params: dict[str, str] = {}
    pset = tm.find("xtce:ParameterSet", XTCE_NS)
    assert pset is not None
    for p in pset.findall("xtce:Parameter", XTCE_NS):
        params[p.attrib["name"]] = p.attrib["parameterTypeRef"]

    containers: dict[str, dict] = {}
    cset = tm.find("xtce:ContainerSet", XTCE_NS)
    assert cset is not None
    for c in cset.findall("xtce:SequenceContainer", XTCE_NS):
        cname = c.attrib["name"]
        entries = [
            e.attrib["parameterRef"]
            for e in c.findall("xtce:EntryList/xtce:ParameterRefEntry", XTCE_NS)
        ]
        base = None
        criteria: list[tuple[str, str]] = []
        bc = c.find("xtce:BaseContainer", XTCE_NS)
        if bc is not None:
            base = bc.attrib["containerRef"]
            for cmp_el in bc.findall(".//xtce:Comparison", XTCE_NS):
                criteria.append(
                    (cmp_el.attrib["parameterRef"], cmp_el.attrib["value"])
                )
            for cond_el in bc.findall(".//xtce:Condition", XTCE_NS):
                pref_el = cond_el.find("xtce:ParameterInstanceRef", XTCE_NS)
                val_el = cond_el.find("xtce:Value", XTCE_NS)
                if pref_el is not None and val_el is not None and val_el.text is not None:
                    criteria.append((pref_el.attrib["parameterRef"], val_el.text.strip()))
        containers[cname] = {
            "entries": entries,
            "base": base,
            "criteria": criteria,
        }
    return types, params, containers


def decode_with_xtce(
    data: bytes, types: dict, params: dict, containers: dict
) -> tuple[str, dict]:
    reader = BitReader(data)
    decoded: dict = {}
    raw_values: dict = {}

    def read_type(tname: str):
        t = types[tname]
        if t["kind"] == "int":
            assert t["byte_order"] == "mostSignificantByteFirst"
            val = reader.read_int(t["bits"]) if t["signed"] else reader.read_uint(t["bits"])
            return val, val
        if t["kind"] == "float":
            assert t["bits"] == 32 and t["byte_order"] == "mostSignificantByteFirst"
            val = reader.read_float32_be()
            return val, val
        if t["kind"] == "enum":
            raw = reader.read_uint(t["bits"])
            return t["choices"].get(raw, str(raw)), raw
        if t["kind"] == "aggregate":
            obj = {}
            for mname, mtype in t["members"]:
                mval, _ = read_type(mtype)
                obj[mname] = mval
            return obj, obj
        if t["kind"] == "array":
            end_idx = int(raw_values[t["len_param"]]) + int(t["intercept"])
            items = []
            for _ in range(end_idx + 1):
                ival, _ = read_type(t["elem_type"])
                items.append(ival)
            return items, items
        raise AssertionError(f"Unsupported XTCE type kind: {t['kind']}")

    def read_entries(cname: str) -> None:
        for pname in containers[cname]["entries"]:
            val, raw = read_type(params[pname])
            decoded[pname] = val
            raw_values[pname] = raw

    def matches(criteria: list[tuple[str, str]]) -> bool:
        for pref, want in criteria:
            if pref not in decoded:
                return False
            got_str = str(decoded[pref])
            got_raw = str(raw_values[pref])
            if got_str != want and got_raw != want:
                return False
        return True

    cur = "SpacePacket"
    read_entries(cur)
    while True:
        children = [
            cname
            for cname, info in containers.items()
            if info["base"] == cur and matches(info["criteria"])
        ]
        if not children:
            break
        assert len(children) == 1, f"Ambiguous XTCE match under {cur}: {children}"
        cur = children[0]
        read_entries(cur)

    assert reader.bitpos == len(data) * 8, (
        f"XTCE container {cur} consumed {reader.bitpos} bits != packet {len(data) * 8} bits"
    )
    return cur, decoded


def assert_values_match(vec_name: str, expected: dict, got: dict) -> None:
    for k, want in expected.items():
        if k not in got:
            raise AssertionError(f"{vec_name}: missing decoded parameter '{k}'")
        actual = got[k]
        if isinstance(want, float):
            if not math.isclose(float(actual), want, rel_tol=1e-6, abs_tol=1e-6):
                raise AssertionError(f"{vec_name}.{k}: got {actual!r}, want {want!r}")
        else:
            if actual != want:
                raise AssertionError(f"{vec_name}.{k}: got {actual!r}, want {want!r}")


def yamcs_ready(base_url: str) -> bool:
    try:
        with urllib.request.urlopen(f"{base_url}/api/instances/rocketchip", timeout=2) as r:
            return r.status == 200
    except Exception:
        return False


def docker_daemon_running() -> bool:
    try:
        r = subprocess.run(
            ["docker", "info"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=5,
        )
        return r.returncode == 0
    except Exception:
        return False


def run_live_yamcs_oracle(yamcs_dir: Path, vectors: list[dict], require_live: bool) -> int:
    base_url = "http://127.0.0.1:8090"
    started_here = False
    if not yamcs_ready(base_url):
        if not docker_daemon_running():
            msg = (
                "Docker daemon is not running; start Docker Desktop and re-run "
                "verify_xtce_parity.py --live-yamcs --require-live"
            )
            if require_live:
                print(f"FAIL: {msg}", file=sys.stderr)
                return 1
            print(f"[SKIP] {msg}")
            return 0
        print("Starting Yamcs Docker container via docker compose...")
        subprocess.run(
            ["docker", "compose", "up", "-d"],
            cwd=yamcs_dir,
            check=True,
        )
        started_here = True
        deadline = time.time() + 60.0
        while time.time() < deadline:
            if yamcs_ready(base_url):
                break
            time.sleep(1.0)
        if not yamcs_ready(base_url):
            print("FAIL: Yamcs did not become ready within 60s", file=sys.stderr)
            return 1

    try:
        from yamcs.client import YamcsClient

        client = YamcsClient("127.0.0.1:8090")
        proc = client.get_processor("rocketchip", "realtime")
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            for vec in vectors:
                raw = bytes.fromhex(vec["hex"])
                sock.sendto(raw, ("127.0.0.1", 10015))
                time.sleep(0.4)
                param_names = [f"/RocketChip/{k}" for k in vec["expected"].keys()]
                pvals = proc.get_parameter_values(param_names, from_cache=True)
                got: dict = {}
                for pname, pv in zip(vec["expected"].keys(), pvals):
                    if pv is None:
                        continue
                    got[pname] = pv.eng_value
                assert_values_match(f"Yamcs:{vec['name']}", vec["expected"], got)
                print(
                    f"LIVE YAMCS PASS: {vec['name']} ({vec['container']}, "
                    f"{len(raw)} B, {len(vec['expected'])} params)"
                )
        finally:
            sock.close()
    finally:
        if started_here:
            subprocess.run(
                ["docker", "compose", "down"],
                cwd=yamcs_dir,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
    return 0


def main() -> int:
    repo_root = Path(__file__).resolve().parents[4]
    yamcs_dir = repo_root / "docs" / "gcs" / "yamcs"
    gen_script = yamcs_dir / "mdb" / "generate_mdb.py"
    xml_path = yamcs_dir / "mdb" / "rocketchip.xml"

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--emitter", type=Path, required=True, help="Path to emit_sdu_vectors executable")
    ap.add_argument("--offline", action="store_true", help="Run deterministic XTCE XML parity check")
    ap.add_argument("--live-yamcs", action="store_true", help="Run real Yamcs Docker XTCE oracle")
    ap.add_argument(
        "--require-live",
        action="store_true",
        help="Fail instead of skipping if Docker daemon is not running",
    )
    args = ap.parse_args()

    # 1. Verify rocketchip.xml is in sync with generate_mdb.py
    r = subprocess.run([sys.executable, str(gen_script), "--check"], check=False)
    if r.returncode != 0:
        return r.returncode

    # 2. Emit live C++ Space Packet vectors (6 RF + 7 Format 3 log = 13)
    emitted = subprocess.check_output([str(args.emitter)], text=True)
    vectors = json.loads(emitted)["vectors"]
    assert len(vectors) == 13, f"Expected 13 vectors, got {len(vectors)}"

    if args.offline or not args.live_yamcs:
        types, params, containers = parse_xtce(xml_path)
        for vec in vectors:
            raw = bytes.fromhex(vec["hex"])
            cname, decoded = decode_with_xtce(raw, types, params, containers)
            if cname != vec["container"]:
                raise AssertionError(
                    f"{vec['name']}: XTCE matched container '{cname}', want '{vec['container']}'"
                )
            assert_values_match(f"XTCE:{vec['name']}", vec["expected"], decoded)
            print(
                f"XTCE PARITY PASS: {vec['name']} -> {cname} "
                f"({len(raw)} B, {len(vec['expected'])} params)"
            )

    if args.live_yamcs:
        return run_live_yamcs_oracle(yamcs_dir, vectors, args.require_live)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
