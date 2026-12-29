#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Rocket Chip Project
"""CCSDS 876.0-B-1 SEDS XML offline code generator (NPR 7150.2D SWE-146).

Validates tools/eds_codegen/rocketchip_packets.eds.xml against seds_subset.xsd
and normative 876.0-B-1 / 133.0-B-2 semantic constraints, then generates:
  1) src/logging/log_ccsds_codecs_gen.{h,cpp}      (Format 3 log C++20 codecs)
  2) src/starcom_adapt/rf_ccsds_codecs_gen.{h,cpp} (RF SDU C++20 codecs)
  3) docs/gcs/yamcs/mdb/rocketchip.xml             (CCSDS 660.0-B-2 XTCE 1.2 MDB)
  4) scripts/log_format3_spec_gen.py               (Python Space Packet decoder spec)
  5) tools/eds_codegen/GENERATION_RECORD.json      (SHA-256 provenance manifest)

Usage:
  python tools/eds_codegen/gen_eds.py          # regenerate all outputs
  python tools/eds_codegen/gen_eds.py --check  # fail if any output is stale
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import hashlib
import json
from pathlib import Path
import sys
from typing import Any

from lxml import etree
from yamcs.pymdb import (
    AggregateDataType,
    ArgumentEntry,
    ArrayParameter,
    Command,
    Container,
    EnumeratedParameter,
    FixedValueEntry,
    FloatArgument,
    FloatMember,
    FloatParameter,
    IntegerArgument,
    IntegerMember,
    IntegerParameter,
    ParameterEntry,
    ParameterValue,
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

SEDS_NS = "http://www.ccsds.org/schema/sois/seds"
NS = {"s": SEDS_NS}
GENERATOR_VERSION = "1.1.0"

# Format 3 onboard log APIDs generated into src/logging/log_ccsds_codecs_gen.{h,cpp}
LOG_CONTAINERS = (
    "LogSessionTm",
    "LogImuBatchTm",
    "LogBaroTm",
    "LogMagTm",
    "LogStatusTm",
    "LogEventTm",
    "LogDiagTier2Tm",
)

# RF Space Packet APIDs generated into src/starcom_adapt/rf_ccsds_codecs_gen.{h,cpp}
RF_FLAT_CONTAINERS = (
    "NavTm",
    "DiagTm",
    "CmdTcInspect",
)
RF_ACK_BASE_CONTAINER = "CmdAckTm"
RF_ACK_DISCRIMINATOR = "ack_payload_kind"

# Max Space Packet bytes inside one 256 B SPG1 page payload (256 - 12 - 8 = 236 B)
SPG1_PAYLOAD_BYTES = 236
SPACE_PACKET_HDR_BYTES = 6

FLOAT_PRECISION_BITS = {
    "IEEE754_2008_single": 32,
    "IEEE754_2008_double": 64,
    "IEEE754_2008_quad": 128,
}


class SedsValidationError(ValueError):
    """Raised when a SEDS XML document violates XSD or 876.0-B-1/133.0-B-2 rules."""


@dataclass(frozen=True)
class ScalarType:
    name: str
    kind: str  # "int", "float", "enum"
    bits: int
    signed: bool = False
    byte_order: str = "bigEndian"
    precision: str = ""
    choices: tuple[tuple[int, str, str], ...] = ()
    short_description: str = ""


@dataclass(frozen=True)
class FieldEntry:
    name: str
    type_name: str
    unit: str = ""
    short_description: str = ""
    is_list: bool = False
    list_length_field: str = ""
    max_count: int = 0


@dataclass(frozen=True)
class ContainerType:
    name: str
    abstract: bool
    base_type: str | None
    constraints: tuple[tuple[str, str], ...]
    entries: tuple[FieldEntry, ...]
    short_description: str = ""


@dataclass
class SedsPackage:
    name: str
    short_description: str
    scalars: dict[str, ScalarType] = field(default_factory=dict)
    containers: dict[str, ContainerType] = field(default_factory=dict)
    container_order: list[str] = field(default_factory=list)


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def load_and_validate_seds(xml_path: Path, xsd_path: Path) -> SedsPackage:
    """Validate SEDS XML against seds_subset.xsd and 876.0-B-1 semantic rules."""
    try:
        xsd_doc = etree.parse(str(xsd_path))
        schema = etree.XMLSchema(xsd_doc)
    except Exception as exc:
        raise SedsValidationError(f"Failed to parse XSD {xsd_path}: {exc}") from exc

    try:
        xml_doc = etree.parse(str(xml_path))
    except Exception as exc:
        raise SedsValidationError(f"Failed to parse XML {xml_path}: {exc}") from exc

    if not schema.validate(xml_doc):
        msgs = "; ".join(str(err) for err in schema.error_log)
        raise SedsValidationError(f"XSD validation failed: {msgs}")

    root = xml_doc.getroot()
    pkg_el = root.find("s:Package", NS)
    if pkg_el is None:
        raise SedsValidationError("Missing <Package> element")
    dts = pkg_el.find("s:DataTypeSet", NS)
    if dts is None:
        raise SedsValidationError("Missing <DataTypeSet> element")

    pkg = SedsPackage(
        name=pkg_el.attrib["name"],
        short_description=pkg_el.attrib.get("shortDescription", ""),
    )

    seen_names: set[str] = set()
    for el in dts:
        if not isinstance(el.tag, str):
            continue
        tag = etree.QName(el).localname
        name = el.attrib["name"]
        if name in seen_names:
            raise SedsValidationError(f"Duplicate DataType name '{name}'")
        seen_names.add(name)

        if tag == "IntegerDataType":
            enc = el.find("s:IntegerDataEncoding", NS)
            bits = int(enc.attrib["sizeInBits"])
            encoding = enc.attrib["encoding"]
            byte_order = enc.attrib.get("byteOrder", "bigEndian")
            pkg.scalars[name] = ScalarType(
                name=name,
                kind="int",
                bits=bits,
                signed=(encoding == "twosComplement"),
                byte_order=byte_order,
                short_description=el.attrib.get("shortDescription", ""),
            )
        elif tag == "FloatDataType":
            enc = el.find("s:FloatDataEncoding", NS)
            bits = int(enc.attrib["sizeInBits"])
            prec = enc.attrib["encodingAndPrecision"]
            byte_order = enc.attrib.get("byteOrder", "bigEndian")
            # CCSDS 876.0-B-1 §4.7.2.11: sizeInBits must match encodingAndPrecision
            expected_bits = FLOAT_PRECISION_BITS.get(prec)
            if bits != expected_bits:
                raise SedsValidationError(
                    f"876.0-B-1 §4.7.2.11 violation in FloatDataType '{name}': "
                    f"sizeInBits={bits} does not match {prec} ({expected_bits} bits)"
                )
            pkg.scalars[name] = ScalarType(
                name=name,
                kind="float",
                bits=bits,
                signed=True,
                byte_order=byte_order,
                precision=prec,
                short_description=el.attrib.get("shortDescription", ""),
            )
        elif tag == "EnumeratedDataType":
            enc = el.find("s:IntegerDataEncoding", NS)
            bits = int(enc.attrib["sizeInBits"])
            byte_order = enc.attrib.get("byteOrder", "bigEndian")
            choices: list[tuple[int, str, str]] = []
            seen_labels: set[str] = set()
            seen_vals: set[int] = set()
            for item in el.findall("s:EnumerationList/s:Enumeration", NS):
                lbl = item.attrib["label"]
                val = int(item.attrib["value"])
                if lbl in seen_labels or val in seen_vals:
                    raise SedsValidationError(
                        f"Duplicate enum label/value ({lbl}={val}) in '{name}'"
                    )
                seen_labels.add(lbl)
                seen_vals.add(val)
                choices.append((val, lbl, item.attrib.get("shortDescription", "")))
            pkg.scalars[name] = ScalarType(
                name=name,
                kind="enum",
                bits=bits,
                signed=(enc.attrib["encoding"] == "twosComplement"),
                byte_order=byte_order,
                choices=tuple(choices),
                short_description=el.attrib.get("shortDescription", ""),
            )
        elif tag == "ContainerDataType":
            abstract = el.attrib.get("abstract", "false") == "true"
            base_type = el.attrib.get("baseType")
            constraints: list[tuple[str, str]] = []
            for c_el in el.findall("s:ConstraintSet/s:ValueConstraint", NS):
                constraints.append((c_el.attrib["entry"], c_el.attrib["value"]))
            entries: list[FieldEntry] = []
            entry_list = el.find("s:EntryList", NS)
            if entry_list is not None:
                for ent in entry_list:
                    if not isinstance(ent.tag, str):
                        continue
                    etag = etree.QName(ent).localname
                    if etag == "Entry":
                        entries.append(
                            FieldEntry(
                                name=ent.attrib["name"],
                                type_name=ent.attrib["type"],
                                unit=ent.attrib.get("unit", ""),
                                short_description=ent.attrib.get("shortDescription", ""),
                            )
                        )
                    elif etag == "ListEntry":
                        entries.append(
                            FieldEntry(
                                name=ent.attrib["name"],
                                type_name=ent.attrib["type"],
                                short_description=ent.attrib.get("shortDescription", ""),
                                is_list=True,
                                list_length_field=ent.attrib["listLengthField"],
                                max_count=int(ent.attrib.get("maxCount", "0")),
                            )
                        )
            pkg.containers[name] = ContainerType(
                name=name,
                abstract=abstract,
                base_type=base_type,
                constraints=tuple(constraints),
                entries=tuple(entries),
                short_description=el.attrib.get("shortDescription", ""),
            )
            pkg.container_order.append(name)

    _validate_semantics(pkg)
    return pkg


def _container_chain(pkg: SedsPackage, cname: str) -> list[ContainerType]:
    chain: list[ContainerType] = []
    seen: set[str] = set()
    cur: str | None = cname
    while cur is not None:
        if cur in seen:
            raise SedsValidationError(f"Inheritance cycle involving container '{cur}'")
        if cur not in pkg.containers:
            raise SedsValidationError(f"Unknown baseType '{cur}' in container '{cname}'")
        seen.add(cur)
        ct = pkg.containers[cur]
        chain.append(ct)
        cur = ct.base_type
    chain.reverse()
    return chain


def _validate_semantics(pkg: SedsPackage) -> None:
    """Enforce CCSDS 876.0-B-1 and 133.0-B-2 semantic constraints."""
    apid_signatures: dict[tuple[str, str, str, tuple[tuple[str, str], ...]], str] = {}

    for cname in pkg.container_order:
        chain = _container_chain(pkg, cname)
        ct = pkg.containers[cname]

        # 876.0-B-1 §3.10.16: unique entry names across inheritance chain
        all_entries: dict[str, FieldEntry] = {}
        ordered_names: list[str] = []
        for anc in chain:
            for e in anc.entries:
                if e.name in all_entries:
                    raise SedsValidationError(
                        f"876.0-B-1 §3.10.16 violation in '{cname}': "
                        f"duplicate entry name '{e.name}' across baseType chain"
                    )
                if not e.is_list:
                    if e.type_name not in pkg.scalars:
                        raise SedsValidationError(
                            f"Unknown scalar type '{e.type_name}' for '{cname}.{e.name}'"
                        )
                    st = pkg.scalars[e.type_name]
                    if st.byte_order != "bigEndian":
                        raise SedsValidationError(
                            f"Non-bigEndian encoding in '{cname}.{e.name}' ({st.byte_order})"
                        )
                else:
                    # 876.0-B-1 §3.10.20: listLengthField must reference an earlier integer entry
                    if e.list_length_field not in all_entries:
                        raise SedsValidationError(
                            f"876.0-B-1 §3.10.20 violation in '{cname}.{e.name}': "
                            f"listLengthField '{e.list_length_field}' not defined before list"
                        )
                    len_entry = all_entries[e.list_length_field]
                    len_type = pkg.scalars.get(len_entry.type_name)
                    if len_type is None or len_type.kind != "int" or len_type.signed:
                        raise SedsValidationError(
                            f"876.0-B-1 §3.10.20 violation in '{cname}.{e.name}': "
                            f"listLengthField '{e.list_length_field}' must be an unsigned integer"
                        )
                    if e.type_name not in pkg.containers and e.type_name not in pkg.scalars:
                        raise SedsValidationError(
                            f"Unknown list element type '{e.type_name}' in '{cname}.{e.name}'"
                        )
                    if e.max_count <= 0:
                        raise SedsValidationError(
                            f"ListEntry '{cname}.{e.name}' must specify positive maxCount"
                        )
                all_entries[e.name] = e
                ordered_names.append(e.name)

        # Validate ValueConstraint entries exist in ancestor chain
        all_constraints: dict[str, str] = {}
        for anc in chain:
            for k, v in anc.constraints:
                if k not in all_entries:
                    raise SedsValidationError(
                        f"Constraint entry '{k}' not found in '{cname}' hierarchy"
                    )
                all_constraints[k] = v

        # 133.0-B-2 §4.1.3.3.4.3: APID != 0x7FF (2047)
        if "ccsds_apid" in all_constraints:
            apid = int(all_constraints["ccsds_apid"])
            if apid < 0 or apid >= 0x7FF:
                raise SedsValidationError(
                    f"133.0-B-2 §4.1.3.3.4.3 violation in '{cname}': "
                    f"APID {apid} (0x{apid:03X}) is out of range or reserved idle 0x7FF"
                )

        # Check byte-alignment and SPG1 page fit for concrete SpacePacket descendants
        if not ct.abstract and chain[0].name == "SpacePacket":
            sdu_entries = [e for anc in chain[1:] for e in anc.entries]
            fixed_bits = 0
            max_list_bytes = 0
            for e in sdu_entries:
                if e.is_list:
                    elem_bytes = _container_fixed_bytes(pkg, e.type_name)
                    max_list_bytes += elem_bytes * e.max_count
                else:
                    fixed_bits += pkg.scalars[e.type_name].bits
            if fixed_bits % 8 != 0:
                raise SedsValidationError(
                    f"Container '{cname}' SDU is not byte-aligned ({fixed_bits} bits)"
                )
            max_pkt_bytes = SPACE_PACKET_HDR_BYTES + (fixed_bits // 8) + max_list_bytes
            if cname in LOG_CONTAINERS and max_pkt_bytes > SPG1_PAYLOAD_BYTES:
                raise SedsValidationError(
                    f"Log container '{cname}' max packet size {max_pkt_bytes} B "
                    f"exceeds SPG1 payload {SPG1_PAYLOAD_BYTES} B"
                )

            extra_c = tuple(
                sorted(
                    (k, v)
                    for k, v in all_constraints.items()
                    if k not in ("ccsds_type", "ccsds_sec_hdr_flag", "ccsds_apid")
                )
            )
            sig = (
                all_constraints.get("ccsds_type", ""),
                all_constraints.get("ccsds_sec_hdr_flag", ""),
                all_constraints.get("ccsds_apid", ""),
                extra_c,
            )
            if sig in apid_signatures:
                raise SedsValidationError(
                    f"Duplicate packet constraint signature between "
                    f"'{apid_signatures[sig]}' and '{cname}': {sig}"
                )
            apid_signatures[sig] = cname


def _container_fixed_bytes(pkg: SedsPackage, type_name: str) -> int:
    if type_name in pkg.scalars:
        bits = pkg.scalars[type_name].bits
        if bits % 8 != 0:
            raise SedsValidationError(f"Type '{type_name}' is not byte-aligned")
        return bits // 8
    ct = pkg.containers[type_name]
    total_bits = 0
    for e in ct.entries:
        if e.is_list:
            raise SedsValidationError(f"Nested ListEntry not supported in '{type_name}'")
        total_bits += pkg.scalars[e.type_name].bits
    if total_bits % 8 != 0:
        raise SedsValidationError(f"Container '{type_name}' is not byte-aligned")
    return total_bits // 8


def _camel_to_snake(name: str) -> str:
    out: list[str] = []
    for idx, ch in enumerate(name):
        if ch.isupper() and idx > 0 and (not name[idx - 1].isupper()):
            out.append("_")
        out.append(ch.lower())
    return "".join(out)


def _cpp_type(pkg: SedsPackage, type_name: str) -> str:
    st = pkg.scalars[type_name]
    if st.kind == "enum":
        return st.name
    if st.kind == "float":
        return "float"
    prefix = "int" if st.signed else "uint"
    return f"{prefix}{st.bits}_t"


def _cpp_put_fn(pkg: SedsPackage, type_name: str) -> str:
    st = pkg.scalars[type_name]
    if st.kind == "float":
        return "put_f32_be"
    if st.bits == 8:
        return "put_i8" if st.signed else "put_u8"
    return f"put_{'i' if st.signed else 'u'}{st.bits}_be"


def _cpp_get_fn(pkg: SedsPackage, type_name: str) -> str:
    st = pkg.scalars[type_name]
    if st.kind == "float":
        return "get_f32_be"
    if st.bits == 8:
        return "get_i8" if st.signed else "get_u8"
    return f"get_{'i' if st.signed else 'u'}{st.bits}_be"


def _to_pascal_enum(label: str) -> str:
    parts = [p.capitalize() for p in label.lower().split("_") if p]
    return "k" + "".join(parts)


def _sdu_struct_name(cname: str) -> str:
    if cname.endswith("Tm"):
        return cname[:-2] + "Sdu"
    return cname + "Sdu"


def render_cpp_header(pkg: SedsPackage) -> str:
    lines: list[str] = [
        "// SPDX-License-Identifier: GPL-3.0-or-later",
        "// Copyright (c) 2026 Rocket Chip Project",
        "// AUTO-GENERATED by tools/eds_codegen/gen_eds.py from",
        "// tools/eds_codegen/rocketchip_packets.eds.xml (CCSDS 876.0-B-1 SEDS).",
        "// DO NOT EDIT BY HAND.",
        "",
        "#ifndef ROCKETCHIP_LOGGING_LOG_CCSDS_CODECS_GEN_H",
        "#define ROCKETCHIP_LOGGING_LOG_CCSDS_CODECS_GEN_H",
        "",
        "#include <array>",
        "#include <cstddef>",
        "#include <cstdint>",
        "",
        "namespace rc::log_ccsds {",
        "",
        "// ============================================================================",
        "// CCSDS 133.0-B-2 Space Packet APIDs (from SEDS ValueConstraint)",
        "// ============================================================================",
    ]

    for cname in pkg.container_order:
        ct = pkg.containers[cname]
        if ct.abstract or ct.base_type != "SpacePacket":
            continue
        cmap = dict(ct.constraints)
        if "ccsds_apid" not in cmap:
            continue
        apid = int(cmap["ccsds_apid"])
        const_name = "kApid" + cname.removesuffix("Tm").removesuffix("Inspect")
        lines.append(f"inline constexpr uint16_t {const_name} = 0x{apid:03X}U;")
    lines.append("inline constexpr uint16_t kApidCfdp = 0x01FU;")
    lines.append("")

    # LogEventId enum
    ev_enum = pkg.scalars["LogEventId"]
    lines.append("// Discrete flight-log event IDs (APID 0x015, SEDS LogEventId)")
    lines.append("enum class LogEventId : uint8_t {")
    for val, lbl, desc in ev_enum.choices:
        enum_id = _to_pascal_enum(lbl)
        comment = f"  // {desc}" if desc else ""
        lines.append(f"    {enum_id} = {val}U,{comment}")
    lines.append("};")
    lines.append("")

    # ImuRawSample struct
    imu_elem = pkg.containers["ImuRawSample"]
    elem_bytes = _container_fixed_bytes(pkg, "ImuRawSample")
    lines.append(f"inline constexpr size_t kImuRawSampleBytes = {elem_bytes}U;")
    lines.append("struct ImuRawSample {")
    for e in imu_elem.entries:
        lines.append(f"    {_cpp_type(pkg, e.type_name)} {e.name}{{}};")
    lines.append("};")
    lines.append("")

    # SDU structs + size constants + pack/unpack prototypes for Format 3 log APIDs
    for cname in LOG_CONTAINERS:
        ct = pkg.containers[cname]
        sname = _sdu_struct_name(cname)
        stem = _camel_to_snake(cname[:-2])
        has_list = any(e.is_list for e in ct.entries)

        fixed_bytes = sum(
            pkg.scalars[e.type_name].bits // 8 for e in ct.entries if not e.is_list
        )
        if has_list:
            list_e = next(e for e in ct.entries if e.is_list)
            ebytes = _container_fixed_bytes(pkg, list_e.type_name)
            max_bytes = fixed_bytes + ebytes * list_e.max_count
            lines.append(
                f"inline constexpr size_t k{cname[:-2]}MaxSamples = {list_e.max_count}U;"
            )
            lines.append(
                f"inline constexpr size_t k{cname[:-2]}HeaderBytes = {fixed_bytes}U;"
            )
            lines.append(
                f"inline constexpr size_t k{cname[:-2]}MaxSduBytes = {max_bytes}U;"
            )
        else:
            lines.append(f"inline constexpr size_t k{cname[:-2]}SduBytes = {fixed_bytes}U;")

        lines.append(f"struct {sname} {{")
        for e in ct.entries:
            if e.is_list:
                lines.append(
                    f"    std::array<{e.type_name}, k{cname[:-2]}MaxSamples> {e.name}{{}};"
                )
            else:
                lines.append(f"    {_cpp_type(pkg, e.type_name)} {e.name}{{}};")
        lines.append("};")
        lines.append(
            f"size_t pack_{stem}_sdu(uint8_t* out, size_t out_len, const {sname}& s) noexcept;"
        )
        lines.append(
            f"bool unpack_{stem}_sdu(const uint8_t* in, size_t in_len, {sname}* out) noexcept;"
        )
        lines.append("")

    lines.append("}  // namespace rc::log_ccsds")
    lines.append("")
    lines.append("#endif  // ROCKETCHIP_LOGGING_LOG_CCSDS_CODECS_GEN_H")
    lines.append("")
    return "\n".join(lines)


def render_cpp_source(pkg: SedsPackage) -> str:
    lines: list[str] = [
        "// SPDX-License-Identifier: GPL-3.0-or-later",
        "// Copyright (c) 2026 Rocket Chip Project",
        "// AUTO-GENERATED by tools/eds_codegen/gen_eds.py from",
        "// tools/eds_codegen/rocketchip_packets.eds.xml (CCSDS 876.0-B-1 SEDS).",
        "// DO NOT EDIT BY HAND.",
        "",
        '#include "logging/log_ccsds_codecs_gen.h"',
        "",
        "#include <bit>",
        "",
        "namespace rc::log_ccsds {",
        "",
        "namespace {",
        "",
        "constexpr uint32_t kShift8 = 8U;",
        "constexpr uint32_t kShift16 = 16U;",
        "constexpr uint32_t kShift24 = 24U;",
        "constexpr uint32_t kByteMask = 0xFFU;",
        "",
        "constexpr void put_u8(uint8_t* p, uint8_t v) noexcept { p[0] = v; }",
        "constexpr void put_i8(uint8_t* p, int8_t v) noexcept { p[0] = static_cast<uint8_t>(v); }",
        "constexpr uint8_t get_u8(const uint8_t* p) noexcept { return p[0]; }",
        "constexpr int8_t get_i8(const uint8_t* p) noexcept { return static_cast<int8_t>(p[0]); }",
        "",
        "constexpr void put_u16_be(uint8_t* p, uint16_t v) noexcept {",
        "    const uint32_t u = v;",
        "    p[0] = static_cast<uint8_t>((u >> kShift8) & kByteMask);",
        "    p[1] = static_cast<uint8_t>(u & kByteMask);",
        "}",
        "",
        "constexpr void put_i16_be(uint8_t* p, int16_t v) noexcept {",
        "    put_u16_be(p, static_cast<uint16_t>(v));",
        "}",
        "",
        "constexpr void put_u32_be(uint8_t* p, uint32_t v) noexcept {",
        "    p[0] = static_cast<uint8_t>((v >> kShift24) & kByteMask);",
        "    p[1] = static_cast<uint8_t>((v >> kShift16) & kByteMask);",
        "    p[2] = static_cast<uint8_t>((v >> kShift8) & kByteMask);",
        "    p[3] = static_cast<uint8_t>(v & kByteMask);",
        "}",
        "",
        "void put_f32_be(uint8_t* p, float v) noexcept {",
        "    put_u32_be(p, std::bit_cast<uint32_t>(v));",
        "}",
        "",
        "constexpr uint16_t get_u16_be(const uint8_t* p) noexcept {",
        "    return static_cast<uint16_t>(",
        "        (static_cast<uint32_t>(p[0]) << kShift8) | static_cast<uint32_t>(p[1]));",
        "}",
        "",
        "constexpr int16_t get_i16_be(const uint8_t* p) noexcept {",
        "    return static_cast<int16_t>(get_u16_be(p));",
        "}",
        "",
        "constexpr uint32_t get_u32_be(const uint8_t* p) noexcept {",
        "    return (static_cast<uint32_t>(p[0]) << kShift24) |",
        "           (static_cast<uint32_t>(p[1]) << kShift16) |",
        "           (static_cast<uint32_t>(p[2]) << kShift8) |",
        "           static_cast<uint32_t>(p[3]);",
        "}",
        "",
        "float get_f32_be(const uint8_t* p) noexcept {",
        "    return std::bit_cast<float>(get_u32_be(p));",
        "}",
        "",
    ]

    def off_const(prefix: str, field_name: str) -> str:
        return prefix + _to_pascal_enum(field_name)[1:]

    # Emit named byte-offset constants (clang-tidy readability-magic-numbers & naming clean)
    for cname in LOG_CONTAINERS:
        ct = pkg.containers[cname]
        prefix = f"kOff{cname[:-2]}"
        off = 0
        for e in ct.entries:
            if e.is_list:
                elem_ct = pkg.containers[e.type_name]
                eprefix = f"kOff{e.type_name}"
                eoff = 0
                for ee in elem_ct.entries:
                    lines.append(f"constexpr size_t {off_const(eprefix, ee.name)} = {eoff}U;")
                    eoff += pkg.scalars[ee.type_name].bits // 8
                continue
            lines.append(f"constexpr size_t {off_const(prefix, e.name)} = {off}U;")
            off += pkg.scalars[e.type_name].bits // 8
    lines.extend([
        "",
        "}  // namespace",
        "",
    ])

    for cname in LOG_CONTAINERS:
        ct = pkg.containers[cname]
        sname = _sdu_struct_name(cname)
        stem = _camel_to_snake(cname[:-2])
        prefix = f"kOff{cname[:-2]}"
        has_list = any(e.is_list for e in ct.entries)

        if not has_list:
            size_const = f"k{cname[:-2]}SduBytes"
            # Pack
            lines.append(
                f"size_t pack_{stem}_sdu(uint8_t* out, size_t out_len, const {sname}& s) noexcept {{"
            )
            lines.append(f"    if ((out == nullptr) || (out_len < {size_const})) {{")
            lines.append("        return 0U;")
            lines.append("    }")
            for e in ct.entries:
                st = pkg.scalars[e.type_name]
                fn = _cpp_put_fn(pkg, e.type_name)
                expr = (
                    f"static_cast<uint{st.bits}_t>(s.{e.name})"
                    if st.kind == "enum"
                    else f"s.{e.name}"
                )
                lines.append(f"    {fn}(out + {off_const(prefix, e.name)}, {expr});")
            lines.append(f"    return {size_const};")
            lines.append("}")
            lines.append("")

            # Unpack
            lines.append(
                f"bool unpack_{stem}_sdu(const uint8_t* in, size_t in_len, {sname}* out) noexcept {{"
            )
            lines.append(
                f"    if ((in == nullptr) || (out == nullptr) || (in_len != {size_const})) {{"
            )
            lines.append("        return false;")
            lines.append("    }")
            lines.append(f"    {sname} tmp{{}};")
            for e in ct.entries:
                st = pkg.scalars[e.type_name]
                fn = _cpp_get_fn(pkg, e.type_name)
                if st.kind == "enum":
                    lines.append(
                        f"    tmp.{e.name} = static_cast<{st.name}>({fn}(in + {off_const(prefix, e.name)}));"
                    )
                else:
                    lines.append(f"    tmp.{e.name} = {fn}(in + {off_const(prefix, e.name)});")
            lines.append("    *out = tmp;")
            lines.append("    return true;")
            lines.append("}")
            lines.append("")
        else:
            list_e = next(e for e in ct.entries if e.is_list)
            elem_ct = pkg.containers[list_e.type_name]
            eprefix = f"kOff{list_e.type_name}"
            hdr_const = f"k{cname[:-2]}HeaderBytes"
            max_const = f"k{cname[:-2]}MaxSamples"
            ebytes_const = f"k{list_e.type_name}Bytes"
            len_fld = list_e.list_length_field

            # Pack
            lines.append(
                f"size_t pack_{stem}_sdu(uint8_t* out, size_t out_len, const {sname}& s) noexcept {{"
            )
            lines.append(
                f"    if ((out == nullptr) || (s.{len_fld} == 0U) || (s.{len_fld} > {max_const})) {{"
            )
            lines.append("        return 0U;")
            lines.append("    }")
            lines.append(
                f"    const size_t need = {hdr_const} + (static_cast<size_t>(s.{len_fld}) * {ebytes_const});"
            )
            lines.append("    if (out_len < need) {")
            lines.append("        return 0U;")
            lines.append("    }")
            for e in ct.entries:
                if e.is_list:
                    continue
                fn = _cpp_put_fn(pkg, e.type_name)
                lines.append(f"    {fn}(out + {off_const(prefix, e.name)}, s.{e.name});")
            lines.append(f"    for (size_t i = 0U; i < s.{len_fld}; ++i) {{")
            lines.append(f"        uint8_t* dst = out + {hdr_const} + (i * {ebytes_const});")
            lines.append(f"        const {list_e.type_name}& item = s.{list_e.name}[i];")
            for ee in elem_ct.entries:
                fn = _cpp_put_fn(pkg, ee.type_name)
                lines.append(f"        {fn}(dst + {off_const(eprefix, ee.name)}, item.{ee.name});")
            lines.append("    }")
            lines.append("    return need;")
            lines.append("}")
            lines.append("")

            # Unpack
            lines.append(
                f"bool unpack_{stem}_sdu(const uint8_t* in, size_t in_len, {sname}* out) noexcept {{"
            )
            lines.append(
                f"    if ((in == nullptr) || (out == nullptr) || (in_len < {hdr_const})) {{"
            )
            lines.append("        return false;")
            lines.append("    }")
            lines.append(f"    {sname} tmp{{}};")
            for e in ct.entries:
                if e.is_list:
                    continue
                fn = _cpp_get_fn(pkg, e.type_name)
                lines.append(f"    tmp.{e.name} = {fn}(in + {off_const(prefix, e.name)});")
            lines.append(
                f"    if ((tmp.{len_fld} == 0U) || (tmp.{len_fld} > {max_const})) {{"
            )
            lines.append("        return false;")
            lines.append("    }")
            lines.append(
                f"    const size_t need = {hdr_const} + (static_cast<size_t>(tmp.{len_fld}) * {ebytes_const});"
            )
            lines.append("    if (in_len != need) {")
            lines.append("        return false;")
            lines.append("    }")
            lines.append(f"    for (size_t i = 0U; i < tmp.{len_fld}; ++i) {{")
            lines.append(f"        const uint8_t* src = in + {hdr_const} + (i * {ebytes_const});")
            lines.append(f"        {list_e.type_name}& item = tmp.{list_e.name}[i];")
            for ee in elem_ct.entries:
                fn = _cpp_get_fn(pkg, ee.type_name)
                lines.append(f"        item.{ee.name} = {fn}(src + {off_const(eprefix, ee.name)});")
            lines.append("    }")
            lines.append("    *out = tmp;")
            lines.append("    return true;")
            lines.append("}")
            lines.append("")

    lines.append("}  // namespace rc::log_ccsds")
    lines.append("")
    return "\n".join(lines)


def _rf_base_name(cname: str) -> str:
    return cname.removesuffix("Tm").removesuffix("Inspect")


def _rf_ack_derived(pkg: SedsPackage) -> list[tuple[str, str, int, ContainerType]]:
    """Return (container_name, enum_label, enum_value, ContainerType) for CmdAckTm children."""
    ack_kind_enum = pkg.scalars["AckPayloadKindEnum"]
    label_to_val = {lbl: val for val, lbl, _ in ack_kind_enum.choices}
    derived: list[tuple[str, str, int, ContainerType]] = []
    for cname in pkg.container_order:
        ct = pkg.containers[cname]
        if ct.base_type != RF_ACK_BASE_CONTAINER:
            continue
        cmap = dict(ct.constraints)
        if RF_ACK_DISCRIMINATOR not in cmap:
            raise SedsValidationError(
                f"Derived ACK container '{cname}' missing '{RF_ACK_DISCRIMINATOR}' ValueConstraint"
            )
        lbl = cmap[RF_ACK_DISCRIMINATOR]
        if lbl not in label_to_val:
            raise SedsValidationError(
                f"Derived ACK container '{cname}' references unknown AckPayloadKindEnum '{lbl}'"
            )
        derived.append((cname, lbl, label_to_val[lbl], ct))
    return derived


def render_rf_cpp_header(pkg: SedsPackage) -> str:
    lines: list[str] = [
        "// SPDX-License-Identifier: GPL-3.0-or-later",
        "// Copyright (c) 2026 Rocket Chip Project",
        "// AUTO-GENERATED by tools/eds_codegen/gen_eds.py from",
        "// tools/eds_codegen/rocketchip_packets.eds.xml (CCSDS 876.0-B-1 SEDS).",
        "// DO NOT EDIT BY HAND.",
        "",
        "#ifndef ROCKETCHIP_STARCOM_ADAPT_RF_CCSDS_CODECS_GEN_H",
        "#define ROCKETCHIP_STARCOM_ADAPT_RF_CCSDS_CODECS_GEN_H",
        "",
        "#include <cstddef>",
        "#include <cstdint>",
        "",
        "namespace rc::rf_ccsds {",
        "",
    ]

    # Emit RF ACK enums from SEDS EnumeratedDataType
    for ename in ("AckResultEnum", "AckPayloadKindEnum"):
        st = pkg.scalars[ename]
        lines.append(f"enum class {ename} : uint8_t {{")
        for val, lbl, desc in st.choices:
            enum_id = _to_pascal_enum(lbl)
            comment = f"  // {desc}" if desc else ""
            lines.append(f"    {enum_id} = {val}U,{comment}")
        lines.append("};")
        lines.append("")

    # Flat fixed-size RF containers (0x001 NavTm, 0x002 DiagTm, 0x003 CmdTcInspect)
    for cname in RF_FLAT_CONTAINERS:
        ct = pkg.containers[cname]
        bname = _rf_base_name(cname)
        sname = bname + "Sdu"
        stem = _camel_to_snake(bname)
        fixed_bytes = sum(pkg.scalars[e.type_name].bits // 8 for e in ct.entries)
        lines.append(f"inline constexpr size_t k{bname}SduBytes = {fixed_bytes}U;")
        lines.append(f"struct {sname} {{")
        for e in ct.entries:
            lines.append(f"    {_cpp_type(pkg, e.type_name)} {e.name}{{}};")
        lines.append("};")
        lines.append(
            f"size_t pack_{stem}_sdu(uint8_t* out, size_t out_len, const {sname}& s) noexcept;"
        )
        lines.append(
            f"bool unpack_{stem}_sdu(const uint8_t* in, size_t in_len, {sname}* out) noexcept;"
        )
        lines.append("")

    # Discriminated CmdAckTm (0x006) + derived sub-payload containers
    ack_base = pkg.containers[RF_ACK_BASE_CONTAINER]
    ack_base_bytes = sum(pkg.scalars[e.type_name].bits // 8 for e in ack_base.entries)
    derived = _rf_ack_derived(pkg)
    lines.append(f"inline constexpr size_t kCmdAckBaseBytes = {ack_base_bytes}U;")
    max_ack_bytes = ack_base_bytes
    for cname, _lbl, _val, dct in derived:
        ext_bytes = sum(pkg.scalars[e.type_name].bits // 8 for e in dct.entries)
        total = ack_base_bytes + ext_bytes
        if total > max_ack_bytes:
            max_ack_bytes = total
        lines.append(f"inline constexpr size_t k{cname}Bytes = {total}U;")
    lines.append(f"inline constexpr size_t kCmdAckMaxSduBytes = {max_ack_bytes}U;")
    lines.append("")

    for cname, _lbl, _val, dct in derived:
        if not dct.entries:
            continue
        lines.append(f"struct {cname}Ext {{")
        for e in dct.entries:
            lines.append(f"    {_cpp_type(pkg, e.type_name)} {e.name}{{}};")
        lines.append("};")
        lines.append("")

    lines.append("struct CmdAckSdu {")
    for e in ack_base.entries:
        lines.append(f"    {_cpp_type(pkg, e.type_name)} {e.name}{{}};")
    for cname, _lbl, _val, dct in derived:
        if not dct.entries:
            continue
        field_name = _camel_to_snake(cname.removeprefix("CmdAck"))
        lines.append(f"    {cname}Ext {field_name}{{}};")
    lines.append("};")
    lines.append("size_t cmd_ack_sdu_encoded_size(AckPayloadKindEnum kind) noexcept;")
    lines.append(
        "size_t pack_cmd_ack_sdu(uint8_t* out, size_t out_len, const CmdAckSdu& s) noexcept;"
    )
    lines.append(
        "bool unpack_cmd_ack_sdu(const uint8_t* in, size_t in_len, CmdAckSdu* out) noexcept;"
    )
    lines.append("")
    lines.append("}  // namespace rc::rf_ccsds")
    lines.append("")
    lines.append("#endif  // ROCKETCHIP_STARCOM_ADAPT_RF_CCSDS_CODECS_GEN_H")
    lines.append("")
    return "\n".join(lines)


def render_rf_cpp_source(pkg: SedsPackage) -> str:
    lines: list[str] = [
        "// SPDX-License-Identifier: GPL-3.0-or-later",
        "// Copyright (c) 2026 Rocket Chip Project",
        "// AUTO-GENERATED by tools/eds_codegen/gen_eds.py from",
        "// tools/eds_codegen/rocketchip_packets.eds.xml (CCSDS 876.0-B-1 SEDS).",
        "// DO NOT EDIT BY HAND.",
        "",
        '#include "starcom_adapt/rf_ccsds_codecs_gen.h"',
        "",
        "#include <bit>",
        "",
        "namespace rc::rf_ccsds {",
        "",
        "namespace {",
        "",
        "constexpr uint32_t kShift8 = 8U;",
        "constexpr uint32_t kShift16 = 16U;",
        "constexpr uint32_t kShift24 = 24U;",
        "constexpr uint32_t kByteMask = 0xFFU;",
        "",
        "constexpr void put_u8(uint8_t* p, uint8_t v) noexcept { p[0] = v; }",
        "constexpr void put_i8(uint8_t* p, int8_t v) noexcept { p[0] = static_cast<uint8_t>(v); }",
        "constexpr uint8_t get_u8(const uint8_t* p) noexcept { return p[0]; }",
        "constexpr int8_t get_i8(const uint8_t* p) noexcept { return static_cast<int8_t>(p[0]); }",
        "",
        "constexpr void put_u16_be(uint8_t* p, uint16_t v) noexcept {",
        "    const uint32_t u = v;",
        "    p[0] = static_cast<uint8_t>((u >> kShift8) & kByteMask);",
        "    p[1] = static_cast<uint8_t>(u & kByteMask);",
        "}",
        "",
        "constexpr void put_i16_be(uint8_t* p, int16_t v) noexcept {",
        "    put_u16_be(p, static_cast<uint16_t>(v));",
        "}",
        "",
        "constexpr void put_u32_be(uint8_t* p, uint32_t v) noexcept {",
        "    p[0] = static_cast<uint8_t>((v >> kShift24) & kByteMask);",
        "    p[1] = static_cast<uint8_t>((v >> kShift16) & kByteMask);",
        "    p[2] = static_cast<uint8_t>((v >> kShift8) & kByteMask);",
        "    p[3] = static_cast<uint8_t>(v & kByteMask);",
        "}",
        "",
        "constexpr void put_i32_be(uint8_t* p, int32_t v) noexcept {",
        "    put_u32_be(p, static_cast<uint32_t>(v));",
        "}",
        "",
        "void put_f32_be(uint8_t* p, float v) noexcept {",
        "    put_u32_be(p, std::bit_cast<uint32_t>(v));",
        "}",
        "",
        "constexpr uint16_t get_u16_be(const uint8_t* p) noexcept {",
        "    return static_cast<uint16_t>(",
        "        (static_cast<uint32_t>(p[0]) << kShift8) | static_cast<uint32_t>(p[1]));",
        "}",
        "",
        "constexpr int16_t get_i16_be(const uint8_t* p) noexcept {",
        "    return static_cast<int16_t>(get_u16_be(p));",
        "}",
        "",
        "constexpr uint32_t get_u32_be(const uint8_t* p) noexcept {",
        "    return (static_cast<uint32_t>(p[0]) << kShift24) |",
        "           (static_cast<uint32_t>(p[1]) << kShift16) |",
        "           (static_cast<uint32_t>(p[2]) << kShift8) |",
        "           static_cast<uint32_t>(p[3]);",
        "}",
        "",
        "constexpr int32_t get_i32_be(const uint8_t* p) noexcept {",
        "    return static_cast<int32_t>(get_u32_be(p));",
        "}",
        "",
        "float get_f32_be(const uint8_t* p) noexcept {",
        "    return std::bit_cast<float>(get_u32_be(p));",
        "}",
        "",
    ]

    def off_const(prefix: str, field_name: str) -> str:
        return prefix + _to_pascal_enum(field_name)[1:]

    # Byte-offset constants for flat RF containers
    for cname in RF_FLAT_CONTAINERS:
        ct = pkg.containers[cname]
        prefix = f"kOff{_rf_base_name(cname)}"
        off = 0
        for e in ct.entries:
            lines.append(f"constexpr size_t {off_const(prefix, e.name)} = {off}U;")
            off += pkg.scalars[e.type_name].bits // 8

    # Byte-offset constants for CmdAckTm base and derived containers
    ack_base = pkg.containers[RF_ACK_BASE_CONTAINER]
    derived = _rf_ack_derived(pkg)
    off = 0
    for e in ack_base.entries:
        lines.append(f"constexpr size_t {off_const('kOffCmdAck', e.name)} = {off}U;")
        off += pkg.scalars[e.type_name].bits // 8
    ack_base_bytes = off
    for cname, _lbl, _val, dct in derived:
        if not dct.entries:
            continue
        ext_off = ack_base_bytes
        for e in dct.entries:
            lines.append(f"constexpr size_t {off_const('kOff' + cname, e.name)} = {ext_off}U;")
            ext_off += pkg.scalars[e.type_name].bits // 8

    lines.append("")
    lines.append("bool decode_ack_payload_kind(uint8_t raw, AckPayloadKindEnum* out) noexcept {")
    lines.append("    switch (raw) {")
    for _cname, lbl, _val, _dct in derived:
        ev = f"AckPayloadKindEnum::{_to_pascal_enum(lbl)}"
        lines.append(f"    case static_cast<uint8_t>({ev}):")
        lines.append(f"        *out = {ev};")
        lines.append("        return true;")
    lines.append("    default:")
    lines.append("        return false;")
    lines.append("    }")
    lines.append("}")
    lines.extend([
        "",
        "}  // namespace",
        "",
    ])

    # Flat RF containers pack/unpack
    for cname in RF_FLAT_CONTAINERS:
        ct = pkg.containers[cname]
        bname = _rf_base_name(cname)
        sname = bname + "Sdu"
        stem = _camel_to_snake(bname)
        prefix = f"kOff{bname}"
        size_const = f"k{bname}SduBytes"

        lines.append(
            f"size_t pack_{stem}_sdu(uint8_t* out, size_t out_len, const {sname}& s) noexcept {{"
        )
        lines.append(f"    if ((out == nullptr) || (out_len < {size_const})) {{")
        lines.append("        return 0U;")
        lines.append("    }")
        for e in ct.entries:
            st = pkg.scalars[e.type_name]
            fn = _cpp_put_fn(pkg, e.type_name)
            expr = (
                f"static_cast<uint{st.bits}_t>(s.{e.name})"
                if st.kind == "enum"
                else f"s.{e.name}"
            )
            lines.append(f"    {fn}(out + {off_const(prefix, e.name)}, {expr});")
        lines.append(f"    return {size_const};")
        lines.append("}")
        lines.append("")

        lines.append(
            f"bool unpack_{stem}_sdu(const uint8_t* in, size_t in_len, {sname}* out) noexcept {{"
        )
        lines.append(
            f"    if ((in == nullptr) || (out == nullptr) || (in_len != {size_const})) {{"
        )
        lines.append("        return false;")
        lines.append("    }")
        lines.append(f"    {sname} tmp{{}};")
        for e in ct.entries:
            st = pkg.scalars[e.type_name]
            fn = _cpp_get_fn(pkg, e.type_name)
            if st.kind == "enum":
                lines.append(
                    f"    tmp.{e.name} = static_cast<{st.name}>({fn}(in + {off_const(prefix, e.name)}));"
                )
            else:
                lines.append(f"    tmp.{e.name} = {fn}(in + {off_const(prefix, e.name)});")
        lines.append("    *out = tmp;")
        lines.append("    return true;")
        lines.append("}")
        lines.append("")

    # CmdAckTm size + pack + unpack
    lines.append("size_t cmd_ack_sdu_encoded_size(AckPayloadKindEnum kind) noexcept {")
    lines.append("    switch (kind) {")
    for cname, lbl, _val, _dct in derived:
        ev = f"AckPayloadKindEnum::{_to_pascal_enum(lbl)}"
        lines.append(f"    case {ev}:")
        lines.append(f"        return k{cname}Bytes;")
    lines.append("    }")
    lines.append("    return 0U;")
    lines.append("}")
    lines.append("")

    lines.append(
        "size_t pack_cmd_ack_sdu(uint8_t* out, size_t out_len, const CmdAckSdu& s) noexcept {"
    )
    lines.append("    const size_t need = cmd_ack_sdu_encoded_size(s.ack_payload_kind);")
    lines.append("    if ((out == nullptr) || (need == 0U) || (out_len < need)) {")
    lines.append("        return 0U;")
    lines.append("    }")
    for e in ack_base.entries:
        st = pkg.scalars[e.type_name]
        fn = _cpp_put_fn(pkg, e.type_name)
        expr = (
            f"static_cast<uint{st.bits}_t>(s.{e.name})"
            if st.kind == "enum"
            else f"s.{e.name}"
        )
        lines.append(f"    {fn}(out + {off_const('kOffCmdAck', e.name)}, {expr});")
    non_empty = [(c, lbl, dct) for c, lbl, _v, dct in derived if dct.entries]
    for idx, (cname, lbl, dct) in enumerate(non_empty):
        kw = "if" if idx == 0 else "} else if"
        ev = f"AckPayloadKindEnum::{_to_pascal_enum(lbl)}"
        field_name = _camel_to_snake(cname.removeprefix("CmdAck"))
        lines.append(f"    {kw} (s.ack_payload_kind == {ev}) {{")
        for e in dct.entries:
            fn = _cpp_put_fn(pkg, e.type_name)
            lines.append(
                f"        {fn}(out + {off_const('kOff' + cname, e.name)}, s.{field_name}.{e.name});"
            )
    if non_empty:
        lines.append("    }")
    lines.append("    return need;")
    lines.append("}")
    lines.append("")

    lines.append(
        "bool unpack_cmd_ack_sdu(const uint8_t* in, size_t in_len, CmdAckSdu* out) noexcept {"
    )
    lines.append("    if ((in == nullptr) || (out == nullptr) || (in_len < kCmdAckBaseBytes)) {")
    lines.append("        return false;")
    lines.append("    }")
    lines.append("    AckPayloadKindEnum kind = AckPayloadKindEnum::kNone;")
    lines.append(
        f"    if (!decode_ack_payload_kind(get_u8(in + {off_const('kOffCmdAck', RF_ACK_DISCRIMINATOR)}), &kind)) {{"
    )
    lines.append("        return false;")
    lines.append("    }")
    lines.append("    if (in_len != cmd_ack_sdu_encoded_size(kind)) {")
    lines.append("        return false;")
    lines.append("    }")
    lines.append("    CmdAckSdu tmp{};")
    for e in ack_base.entries:
        st = pkg.scalars[e.type_name]
        fn = _cpp_get_fn(pkg, e.type_name)
        if e.name == RF_ACK_DISCRIMINATOR:
            lines.append(f"    tmp.{e.name} = kind;")
        elif st.kind == "enum":
            lines.append(
                f"    tmp.{e.name} = static_cast<{st.name}>({fn}(in + {off_const('kOffCmdAck', e.name)}));"
            )
        else:
            lines.append(f"    tmp.{e.name} = {fn}(in + {off_const('kOffCmdAck', e.name)});")
    for idx, (cname, lbl, dct) in enumerate(non_empty):
        kw = "if" if idx == 0 else "} else if"
        ev = f"AckPayloadKindEnum::{_to_pascal_enum(lbl)}"
        field_name = _camel_to_snake(cname.removeprefix("CmdAck"))
        lines.append(f"    {kw} (kind == {ev}) {{")
        for e in dct.entries:
            fn = _cpp_get_fn(pkg, e.type_name)
            lines.append(
                f"        tmp.{field_name}.{e.name} = {fn}(in + {off_const('kOff' + cname, e.name)});"
            )
    if non_empty:
        lines.append("    }")
    lines.append("    *out = tmp;")
    lines.append("    return true;")
    lines.append("}")
    lines.append("")
    lines.append("}  // namespace rc::rf_ccsds")
    lines.append("")
    return "\n".join(lines)


def _pymdb_encoding(st: ScalarType) -> Any:
    if st.kind == "float":
        if st.bits == 32:
            return float32_t
        raise SedsValidationError(f"Unsupported float width {st.bits}")
    table = {
        (1, False): uint1_t,
        (2, False): uint2_t,
        (3, False): uint3_t,
        (8, False): uint8_t,
        (8, True): int8_t,
        (11, False): uint11_t,
        (14, False): uint14_t,
        (16, False): uint16_t,
        (16, True): int16_t,
        (32, False): uint32_t,
        (32, True): int32_t,
    }
    key = (st.bits, st.signed)
    if key not in table:
        raise SedsValidationError(f"Unsupported integer encoding {key} for '{st.name}'")
    return table[key]


def build_xtce_system(pkg: SedsPackage) -> System:
    """Build CCSDS 660.0-B-2 XTCE 1.2 System from validated SEDS Package."""
    sys_rc = System(
        pkg.name,
        short_description=pkg.short_description,
    )

    params: dict[str, Any] = {}
    containers: dict[str, Container] = {}

    def get_or_create_param(entry: FieldEntry) -> Any:
        if entry.name in params:
            return params[entry.name]
        if entry.is_list:
            elem_ct = pkg.containers[entry.type_name]
            members = []
            for ee in elem_ct.entries:
                est = pkg.scalars[ee.type_name]
                enc = _pymdb_encoding(est)
                if est.kind == "float":
                    members.append(
                        FloatMember(
                            name=ee.name,
                            encoding=enc,
                            units=ee.unit or None,
                            short_description=ee.short_description or None,
                        )
                    )
                else:
                    members.append(
                        IntegerMember(
                            name=ee.name,
                            signed=est.signed,
                            encoding=enc,
                            units=ee.unit or None,
                            short_description=ee.short_description or None,
                        )
                    )
            agg = AggregateDataType(
                members=members,
                short_description=elem_ct.short_description or None,
            )
            len_param = params[entry.list_length_field]
            p = ArrayParameter(
                system=sys_rc,
                name=entry.name,
                data_type=agg,
                length=ParameterValue(len_param),
                short_description=entry.short_description or None,
            )
            params[entry.name] = p
            return p

        st = pkg.scalars[entry.type_name]
        enc = _pymdb_encoding(st)
        if st.kind == "float":
            p = FloatParameter(
                system=sys_rc,
                name=entry.name,
                units=entry.unit or None,
                encoding=enc,
                short_description=entry.short_description or None,
            )
        elif st.kind == "enum":
            p = EnumeratedParameter(
                system=sys_rc,
                name=entry.name,
                encoding=enc,
                choices=[(v, lbl) for v, lbl, _ in st.choices],
                short_description=entry.short_description or None,
            )
        else:
            p = IntegerParameter(
                system=sys_rc,
                name=entry.name,
                signed=st.signed,
                units=entry.unit or None,
                encoding=enc,
                short_description=entry.short_description or None,
            )
        params[entry.name] = p
        return p

    # Emit containers in SEDS topological order (skip non-SpacePacket abstract helper structs)
    for cname in pkg.container_order:
        ct = pkg.containers[cname]
        chain = _container_chain(pkg, cname)
        if chain[0].name != "SpacePacket":
            continue

        entries = [ParameterEntry(get_or_create_param(e)) for e in ct.entries]
        base_obj = containers[ct.base_type] if ct.base_type is not None else None

        cond = None
        if ct.constraints:
            exprs = []
            for k, v in ct.constraints:
                p = params[k]
                # Preserve enum label string for EnumeratedParameter, int otherwise
                val: Any = v if isinstance(p, EnumeratedParameter) else int(v)
                exprs.append(eq(p, val))
            cond = exprs[0] if len(exprs) == 1 else all_of(*exprs)

        containers[cname] = Container(
            system=sys_rc,
            name=cname,
            abstract=ct.abstract,
            base=base_obj,
            condition=cond,
            short_description=ct.short_description or None,
            entries=entries,
        )

    # TC MetaCommand hierarchy for Yamcs commanding (APID 0x003)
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


def render_xtce_xml(pkg: SedsPackage) -> str:
    system = build_xtce_system(pkg)
    xml = system.dumps(
        format="xtce-1.2",
        top_comment=(
            "Generated by tools/eds_codegen/gen_eds.py from "
            "tools/eds_codegen/rocketchip_packets.eds.xml (CCSDS 876.0-B-1 SEDS) "
            "— DO NOT EDIT BY HAND."
        ),
    )
    return xml.replace("\r\n", "\n")


def _struct_char(st: ScalarType) -> str:
    if st.kind == "float":
        return "f"
    table = {
        (8, False): "B",
        (8, True): "b",
        (16, False): "H",
        (16, True): "h",
        (32, False): "I",
        (32, True): "i",
    }
    return table[(st.bits, st.signed)]


def render_python_spec(pkg: SedsPackage) -> str:
    apid_specs: dict[int, dict[str, Any]] = {}
    for cname in pkg.container_order:
        ct = pkg.containers[cname]
        if ct.abstract or ct.base_type != "SpacePacket":
            continue
        cmap = dict(ct.constraints)
        if "ccsds_apid" not in cmap:
            continue
        apid = int(cmap["ccsds_apid"])
        fixed_entries = [e for e in ct.entries if not e.is_list]
        list_entries = [e for e in ct.entries if e.is_list]
        fmt = ">" + "".join(_struct_char(pkg.scalars[e.type_name]) for e in fixed_entries)
        spec: dict[str, Any] = {
            "name": cname,
            "type": int(cmap.get("ccsds_type", "0")),
            "sec_hdr_flag": int(cmap.get("ccsds_sec_hdr_flag", "0")),
            "struct_fmt": fmt,
            "fields": [e.name for e in fixed_entries],
        }
        if list_entries:
            le = list_entries[0]
            elem_ct = pkg.containers[le.type_name]
            spec["list_field"] = le.name
            spec["list_length_field"] = le.list_length_field
            spec["list_max_count"] = le.max_count
            spec["list_elem_fmt"] = ">" + "".join(
                _struct_char(pkg.scalars[ee.type_name]) for ee in elem_ct.entries
            )
            spec["list_elem_fields"] = [ee.name for ee in elem_ct.entries]
        apid_specs[apid] = spec

    ev_names = {v: lbl for v, lbl, _ in pkg.scalars["LogEventId"].choices}
    ack_res = {v: lbl for v, lbl, _ in pkg.scalars["AckResultEnum"].choices}
    ack_kind = {v: lbl for v, lbl, _ in pkg.scalars["AckPayloadKindEnum"].choices}

    lines = [
        "# SPDX-License-Identifier: GPL-3.0-or-later",
        "# Copyright (c) 2026 Rocket Chip Project",
        '"""AUTO-GENERATED by tools/eds_codegen/gen_eds.py from',
        "tools/eds_codegen/rocketchip_packets.eds.xml (CCSDS 876.0-B-1 SEDS).",
        'DO NOT EDIT BY HAND."""',
        "",
        "from __future__ import annotations",
        "",
        "import struct",
        "from typing import Any",
        "",
        f"LOG_EVENT_NAMES: dict[int, str] = {ev_names!r}",
        f"ACK_RESULT_NAMES: dict[int, str] = {ack_res!r}",
        f"ACK_PAYLOAD_KIND_NAMES: dict[int, str] = {ack_kind!r}",
        "",
        f"APID_SPECS: dict[int, dict[str, Any]] = {apid_specs!r}",
        "",
        "",
        "def decode_space_packet_sdu(apid: int, sdu: bytes) -> tuple[str, dict[str, Any]]:",
        '    """Decode a big-endian Space Packet Data Field using SEDS specs."""',
        "    if apid not in APID_SPECS:",
        '        raise ValueError(f"Unknown APID 0x{apid:03X}")',
        "    spec = APID_SPECS[apid]",
        '    base_fmt = spec["struct_fmt"]',
        "    base_size = struct.calcsize(base_fmt)",
        "    if len(sdu) < base_size:",
        '        raise ValueError(f"Short SDU for {spec[\'name\']}: {len(sdu)} < {base_size}")',
        '    values = dict(zip(spec["fields"], struct.unpack_from(base_fmt, sdu, 0)))',
        '    if "list_field" in spec:',
        '        cnt = int(values[spec["list_length_field"]])',
        '        if cnt < 1 or cnt > spec["list_max_count"]:',
        '            raise ValueError(f"Invalid list count {cnt} for {spec[\'name\']}")',
        '        efmt = spec["list_elem_fmt"]',
        "        esize = struct.calcsize(efmt)",
        "        need = base_size + cnt * esize",
        "        if len(sdu) != need:",
        '            raise ValueError(f"Length mismatch for {spec[\'name\']}: {len(sdu)} != {need}")',
        "        items = []",
        "        for i in range(cnt):",
        "            item = dict(",
        '                zip(spec["list_elem_fields"], struct.unpack_from(efmt, sdu, base_size + i * esize))',
        "            )",
        "            items.append(item)",
        '        values[spec["list_field"]] = items',
        "    elif len(sdu) != base_size and apid != 0x006:",
        '        raise ValueError(f"Length mismatch for {spec[\'name\']}: {len(sdu)} != {base_size}")',
        '    return spec["name"], values',
        "",
    ]
    return "\n".join(lines)


def generate_all(repo_root: Path) -> dict[Path, str]:
    eds_dir = repo_root / "tools" / "eds_codegen"
    xsd_path = eds_dir / "seds_subset.xsd"
    xml_path = eds_dir / "rocketchip_packets.eds.xml"
    gen_path = eds_dir / "gen_eds.py"

    pkg = load_and_validate_seds(xml_path, xsd_path)

    outputs: dict[Path, str] = {
        repo_root / "src" / "logging" / "log_ccsds_codecs_gen.h": render_cpp_header(pkg),
        repo_root / "src" / "logging" / "log_ccsds_codecs_gen.cpp": render_cpp_source(pkg),
        repo_root / "src" / "starcom_adapt" / "rf_ccsds_codecs_gen.h": render_rf_cpp_header(pkg),
        repo_root / "src" / "starcom_adapt" / "rf_ccsds_codecs_gen.cpp": render_rf_cpp_source(pkg),
        repo_root / "docs" / "gcs" / "yamcs" / "mdb" / "rocketchip.xml": render_xtce_xml(pkg),
        repo_root / "scripts" / "log_format3_spec_gen.py": render_python_spec(pkg),
    }

    record = {
        "schema": "NPR-7150.2D-SWE-146-generation-record/v1",
        "generator": "tools/eds_codegen/gen_eds.py",
        "generator_version": GENERATOR_VERSION,
        "standards": ["CCSDS 876.0-B-1", "CCSDS 660.0-B-2", "CCSDS 133.0-B-2", "CCSDS 301.0-B-4"],
        "inputs": {
            "tools/eds_codegen/seds_subset.xsd": _sha256_bytes(xsd_path.read_bytes()),
            "tools/eds_codegen/rocketchip_packets.eds.xml": _sha256_bytes(xml_path.read_bytes()),
            "tools/eds_codegen/gen_eds.py": _sha256_bytes(gen_path.read_bytes()),
        },
        "outputs": {
            p.relative_to(repo_root).as_posix(): _sha256_bytes(content.encode("utf-8"))
            for p, content in outputs.items()
        },
    }
    outputs[eds_dir / "GENERATION_RECORD.json"] = (
        json.dumps(record, indent=2, sort_keys=True) + "\n"
    )
    return outputs


def main() -> int:
    repo_root = Path(__file__).resolve().parents[2]
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--check",
        action="store_true",
        help="Verify all generated files and GENERATION_RECORD.json are up to date",
    )
    args = ap.parse_args()

    outputs = generate_all(repo_root)
    if args.check:
        stale: list[str] = []
        for path, expected in outputs.items():
            if not path.exists():
                stale.append(f"MISSING: {path.relative_to(repo_root).as_posix()}")
                continue
            actual = path.read_text(encoding="utf-8").replace("\r\n", "\n")
            if actual != expected:
                stale.append(f"STALE: {path.relative_to(repo_root).as_posix()}")
        if stale:
            for msg in stale:
                print(msg, file=sys.stderr)
            print(
                "Re-run: python tools/eds_codegen/gen_eds.py",
                file=sys.stderr,
            )
            return 1
        print(f"OK: {len(outputs)} SEDS-generated artifacts match rocketchip_packets.eds.xml")
        return 0

    for path, content in outputs.items():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content, encoding="utf-8", newline="\n")
        print(f"Wrote {path.relative_to(repo_root).as_posix()} ({len(content)} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
