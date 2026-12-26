#!/usr/bin/env python3

from __future__ import annotations

import argparse
import pprint
import sys
import zlib
from dataclasses import dataclass
from pathlib import Path

import yaml

SCALARS = {
    "u8": ("std::uint8_t", 1, "u8", "B", False, 0, 2**8 - 1),
    "u16": ("std::uint16_t", 2, "u16", "H", False, 0, 2**16 - 1),
    "u32": ("std::uint32_t", 4, "u32", "I", False, 0, 2**32 - 1),
    "u64": ("std::uint64_t", 8, "u64", "Q", False, 0, 2**64 - 1),
    "i8": ("std::int8_t", 1, "i8", "b", False, -(2**7), 2**7 - 1),
    "i16": ("std::int16_t", 2, "i16", "h", False, -(2**15), 2**15 - 1),
    "i32": ("std::int32_t", 4, "i32", "i", False, -(2**31), 2**31 - 1),
    "i64": ("std::int64_t", 8, "i64", "q", False, -(2**63), 2**63 - 1),
    "f32": ("float", 4, "f32", "f", True, None, None),
    "f64": ("double", 8, "f64", "d", True, None, None),
}

DESCRIPTION = """Dictionary code generator.

Reads dictionary/smallsat.yaml and emits
  * C++ headers for the flight software   (--cpp-out DIR)
  * the Python ground dictionary module   (--py-out FILE)
  * the interface control document        (--icd-out FILE)

With --check, nothing is written: the script exits non-zero if the Python
module or the ICD in the source tree differ from what would be generated,
which is how CI catches a dictionary edit that was not regenerated.
"""

SEVERITIES = ["DEBUG", "INFO", "WARNING", "ERROR", "CRITICAL"]
PARAM_TYPES = {"f32": "kF32", "u32": "kU32", "i32": "kI32"}
ASYNC_PERIOD = 0


class DictionaryError(Exception):
    pass


def number(value):
    if value is None or isinstance(value, (int, float)):
        return value
    return float(value)


def camel(name: str) -> str:
    return "".join(part.capitalize() for part in name.lower().split("_"))


@dataclass
class Field:
    name: str
    type: str
    count: int
    unit: str
    desc: str
    enum: str | None
    bits: str | None
    min: float | None
    max: float | None
    offset: int = 0

    @property
    def scalar_size(self) -> int:
        return SCALARS[self.type][1]

    @property
    def size(self) -> int:
        return self.scalar_size * self.count

    @property
    def cpp_type(self) -> str:
        base = SCALARS[self.type][0]
        return f"std::array<{base}, {self.count}>" if self.count > 1 else base

    @property
    def is_float(self) -> bool:
        return SCALARS[self.type][4]


def parse_fields(raw_fields: list[dict], owner: str, enums: dict) -> list[Field]:
    fields: list[Field] = []
    offset = 0
    seen: set[str] = set()
    for raw in raw_fields or []:
        unknown = set(raw) - {"name", "type", "count", "unit", "desc", "enum", "bits", "min", "max"}
        if unknown:
            raise DictionaryError(f"{owner}.{raw.get('name')}: unknown keys {sorted(unknown)}")
        if raw["type"] not in SCALARS:
            raise DictionaryError(f"{owner}.{raw['name']}: unknown type {raw['type']}")
        if raw["name"] in seen:
            raise DictionaryError(f"{owner}: duplicate field {raw['name']}")
        seen.add(raw["name"])
        for ref in ("enum", "bits"):
            if raw.get(ref) and raw[ref] not in enums:
                raise DictionaryError(f"{owner}.{raw['name']}: unknown enum {raw[ref]}")
        field = Field(
            name=raw["name"],
            type=raw["type"],
            count=int(raw.get("count", 1)),
            unit=str(raw.get("unit", "")),
            desc=str(raw.get("desc", "")),
            enum=raw.get("enum"),
            bits=raw.get("bits"),
            min=number(raw.get("min")),
            max=number(raw.get("max")),
            offset=offset,
        )
        offset += field.size
        fields.append(field)
    return fields


class Dictionary:
    def __init__(self, path: Path):
        self.source = path.read_bytes()
        self.crc = zlib.crc32(self.source) & 0xFFFFFFFF
        raw = yaml.safe_load(self.source)
        self.meta = raw["meta"]
        self.enums: dict[str, dict[str, int]] = raw["enums"]
        self.modes = self.enums["Mode"]

        self.telemetry = []
        for packet in raw["telemetry"]:
            fields = parse_fields(packet["fields"], packet["name"], self.enums)
            self.telemetry.append(
                {
                    "name": packet["name"],
                    "apid": int(packet["apid"]),
                    "period_ds": int(packet["period_ds"]),
                    "priority": int(packet["priority"]),
                    "origin": packet.get("origin", "flight"),
                    "desc": packet.get("desc", ""),
                    "fields": fields,
                    "size": sum(f.size for f in fields),
                }
            )

        self.commands = []
        for command in raw["commands"]:
            fields = parse_fields(command.get("args"), command["name"], self.enums)
            allowed = command.get("allowed_modes", list(self.modes))
            for mode in allowed:
                if mode not in self.modes:
                    raise DictionaryError(f"{command['name']}: unknown mode {mode}")
            self.commands.append(
                {
                    "name": command["name"],
                    "opcode": int(command["opcode"]),
                    "desc": command.get("desc", ""),
                    "fields": fields,
                    "size": sum(f.size for f in fields),
                    "allowed_modes": allowed,
                    "allowed_mask": sum(1 << self.modes[m] for m in allowed),
                }
            )

        self.events = []
        for event in raw["events"]:
            args = list(event.get("args", []))
            if len(args) > 4:
                raise DictionaryError(f"event {event['name']}: at most 4 arguments")
            if event["severity"] not in SEVERITIES:
                raise DictionaryError(f"event {event['name']}: unknown severity")
            self.events.append(
                {
                    "name": event["name"],
                    "id": int(event["id"]),
                    "severity": event["severity"],
                    "args": args,
                    "arg_types": {a: event.get("arg_types", {}).get(a, "u32") for a in args},
                    "arg_enums": dict(event.get("arg_enums", {})),
                    "format": event["format"],
                }
            )

        self.params = []
        for index, param in enumerate(raw["parameters"]):
            if param["type"] not in PARAM_TYPES:
                raise DictionaryError(f"parameter {param['name']}: type must be one of {sorted(PARAM_TYPES)}")
            if int(param["id"]) != index:
                raise DictionaryError(f"parameter {param['name']}: ids must be dense and ordered (expected {index})")
            for key in ("default", "min", "max"):
                param[key] = number(param[key])
            if not param["min"] <= param["default"] <= param["max"]:
                raise DictionaryError(f"parameter {param['name']}: default outside [min, max]")
            self.params.append(dict(param, unit=str(param.get("unit", ""))))

        self._check_unique("telemetry APID", [p["apid"] for p in self.telemetry])
        self._check_unique("telemetry name", [p["name"] for p in self.telemetry])
        self._check_unique("command opcode", [c["opcode"] for c in self.commands])
        self._check_unique("command name", [c["name"] for c in self.commands])
        self._check_unique("event id", [e["id"] for e in self.events])
        self._check_unique("event name", [e["name"] for e in self.events])
        for packet in self.telemetry:
            if not 0 <= packet["apid"] <= 0x7FF:
                raise DictionaryError(f"{packet['name']}: APID does not fit in 11 bits")

    @staticmethod
    def _check_unique(what: str, values: list) -> None:
        duplicates = {v for v in values if values.count(v) > 1}
        if duplicates:
            raise DictionaryError(f"duplicate {what}: {sorted(duplicates)}")


CPP_BANNER = """#pragma once
"""


def cpp_literal(field_type: str, value) -> str:
    if SCALARS[field_type][4]:
        text = repr(float(value))
        return text + ("F" if field_type == "f32" else "")
    return f"{int(value)}" + ("U" if field_type.startswith("u") else "")


def cpp_struct_body(fields: list[Field]) -> list[str]:
    lines = []
    for f in fields:
        lines.append(f"    {f.cpp_type} {f.name}{{}};")
    if fields:
        lines.append("")
    lines.append("    constexpr void encode(ByteWriter& w) const {")
    for f in fields:
        put = f"w.put_{SCALARS[f.type][2]}"
        if f.count > 1:
            lines.append(f"        for (const auto element : {f.name}) {{")
            lines.append(f"            {put}(element);")
            lines.append("        }")
        else:
            lines.append(f"        {put}({f.name});")
    if not fields:
        lines.append("        static_cast<void>(w);")
    lines.append("    }")
    lines.append("")
    lines.append("    [[nodiscard]] constexpr bool decode(ByteReader& r) {")
    for f in fields:
        get = f"r.get_{SCALARS[f.type][2]}()"
        if f.count > 1:
            lines.append(f"        for (auto& element : {f.name}) {{")
            lines.append(f"            element = {get};")
            lines.append("        }")
        else:
            lines.append(f"        {f.name} = {get};")
    lines.append("        return r.ok();")
    lines.append("    }")
    return lines


def cpp_range_check(fields: list[Field]) -> list[str]:
    lines = []
    for f in fields:
        checks = []
        lo, hi = SCALARS[f.type][5], SCALARS[f.type][6]
        if f.is_float:
            if f.min is None or f.max is None:
                checks.append("!std::isfinite(v)")
            else:
                checks.append(f"!(v >= {cpp_literal(f.type, f.min)} && v <= {cpp_literal(f.type, f.max)})")
        else:
            if f.min is not None and f.min > lo:
                checks.append(f"v < {cpp_literal(f.type, f.min)}")
            if f.max is not None and f.max < hi:
                checks.append(f"v > {cpp_literal(f.type, f.max)}")
        if not checks:
            continue
        condition = " || ".join(checks)
        if f.count > 1:
            lines.append(f"        for (const auto v : {f.name}) {{")
            lines.append(f"            if ({condition}) {{")
            lines.append("                return false;")
            lines.append("            }")
            lines.append("        }")
        else:
            lines.append(f"        if (const auto v = {f.name}; {condition}) {{")
            lines.append("            return false;")
            lines.append("        }")
    return lines


def gen_cpp_enums(d: Dictionary) -> str:
    out = [CPP_BANNER.format(crc=d.crc), "#include <cstdint>", "", "namespace fsw::dict {", ""]
    out.append(f"inline constexpr std::uint32_t kDictionaryCrc = 0x{d.crc:08X}U;")
    out.append(f"inline constexpr std::uint16_t kDictionaryVersion = {int(d.meta['version'])}U;")
    out.append(f"inline constexpr std::uint16_t kCommandApid = 0x{int(d.meta['command_apid']):03X}U;")
    out.append("")
    for name, values in d.enums.items():
        out.append(f"enum class {name} : std::uint8_t {{")
        for key, value in values.items():
            out.append(f"    k{camel(key)} = {value},")
        out.append("};")
        out.append(f"inline constexpr std::uint8_t k{name}Count = {len(values)};")
        out.append("")
    out.append("}")
    return "\n".join(out) + "\n"


def gen_cpp_telemetry(d: Dictionary) -> str:
    out = [
        CPP_BANNER.format(crc=d.crc),
        "#include <array>",
        "#include <cstddef>",
        "#include <cstdint>",
        "",
        '#include "fsw/core/byte_io.hpp"',
        "",
        "namespace fsw::dict {",
        "",
        "namespace tlm {",
        "",
    ]
    for p in d.telemetry:
        out.append(f"struct {camel(p['name'])} {{")
        out.append(f"    static constexpr std::uint16_t kApid = 0x{p['apid']:03X}U;")
        out.append(f"    static constexpr std::size_t kSize = {p['size']};")
        out.append("")
        out.extend(cpp_struct_body(p["fields"]))
        out.append("};")
        out.append("")
    out.append("}")
    out.append("")
    out.append("struct TelemetryDescriptor {")
    out.append("    std::uint16_t apid;")
    out.append("    std::uint16_t size;")
    out.append("    std::uint16_t period_ds;")
    out.append("    std::uint8_t priority;")
    out.append("};")
    flight = [p for p in d.telemetry if p["origin"] == "flight"]
    out.append(f"inline constexpr std::array<TelemetryDescriptor, {len(flight)}> kTelemetry{{{{")
    for p in flight:
        out.append(f"    {{0x{p['apid']:03X}U, {p['size']}U, {p['period_ds']}U, {p['priority']}U}},")
    out.append("}};")
    out.append(f"inline constexpr std::size_t kMaxTelemetrySize = {max(p['size'] for p in d.telemetry)};")
    out.append("")
    out.append("}")
    return "\n".join(out) + "\n"


def gen_cpp_commands(d: Dictionary) -> str:
    out = [
        CPP_BANNER.format(crc=d.crc),
        "#include <array>",
        "#include <cmath>",
        "#include <cstddef>",
        "#include <cstdint>",
        "#include <span>",
        "",
        '#include "fsw/core/byte_io.hpp"',
        '#include "fsw/dict/enums.hpp"',
        "",
        "namespace fsw::dict {",
        "",
        "namespace cmd {",
        "",
    ]
    for c in d.commands:
        cls = camel(c["name"])
        out.append(f"struct {cls} {{")
        out.append(f"    static constexpr std::uint16_t kOpcode = 0x{c['opcode']:04X}U;")
        out.append(f"    static constexpr std::size_t kSize = {c['size']};")
        out.append(f"    static constexpr std::uint8_t kAllowedModes = 0x{c['allowed_mask']:02X}U;")
        out.append("")
        out.extend(cpp_struct_body(c["fields"]))
        out.append("")
        checks = cpp_range_check(c["fields"])
        uses_isfinite = any("isfinite" in line for line in checks)
        out.append(f"    [[nodiscard]] {'' if uses_isfinite else 'constexpr '}bool in_range() const {{")
        out.extend(checks)
        out.append("        return true;")
        out.append("    }")
        out.append("};")
        out.append("")
    out.append("}")
    out.append("")
    out.append("namespace detail {")
    out.append("template <typename Command>")
    out.append("[[nodiscard]] inline bool args_in_range(std::span<const std::uint8_t> args) {")
    out.append("    Command command{};")
    out.append("    ByteReader reader{args};")
    out.append("    return command.decode(reader) && command.in_range();")
    out.append("}")
    out.append("}")
    out.append("")
    out.append("struct CommandDescriptor {")
    out.append("    std::uint16_t opcode;")
    out.append("    std::uint16_t arg_size;")
    out.append("    std::uint8_t allowed_modes;")
    out.append("    bool (*args_in_range)(std::span<const std::uint8_t>);")
    out.append("};")
    out.append("")
    out.append(f"inline constexpr std::array<CommandDescriptor, {len(d.commands)}> kCommands{{{{")
    for c in sorted(d.commands, key=lambda c: c["opcode"]):
        cls = camel(c["name"])
        out.append(
            f"    {{cmd::{cls}::kOpcode, {c['size']}U, cmd::{cls}::kAllowedModes, &detail::args_in_range<cmd::{cls}>}},"
        )
    out.append("}};")
    out.append(f"inline constexpr std::size_t kMaxCommandArgSize = {max(c['size'] for c in d.commands)};")
    out.append("")
    out.append("[[nodiscard]] constexpr const CommandDescriptor* find_command(std::uint16_t opcode) {")
    out.append("    for (const auto& descriptor : kCommands) {")
    out.append("        if (descriptor.opcode == opcode) {")
    out.append("            return &descriptor;")
    out.append("        }")
    out.append("    }")
    out.append("    return nullptr;")
    out.append("}")
    out.append("")
    out.append("template <typename Handler>")
    out.append("[[nodiscard]] AckReason dispatch(Handler& handler, std::uint16_t opcode, std::span<const std::uint8_t> args) {")
    out.append("    ByteReader reader{args};")
    out.append("    switch (opcode) {")
    for c in d.commands:
        cls = camel(c["name"])
        out.append(f"        case cmd::{cls}::kOpcode: {{")
        out.append(f"            cmd::{cls} command{{}};")
        out.append("            if (!command.decode(reader)) {")
        out.append("                return AckReason::kBadLength;")
        out.append("            }")
        out.append("            return handler.on(command);")
        out.append("        }")
    out.append("        default:")
    out.append("            return AckReason::kUnknownOpcode;")
    out.append("    }")
    out.append("}")
    out.append("")
    out.append("}")
    return "\n".join(out) + "\n"


def gen_cpp_events(d: Dictionary) -> str:
    out = [
        CPP_BANNER.format(crc=d.crc),
        "#include <bit>",
        "#include <cstdint>",
        "",
        '#include "fsw/core/event_log.hpp"',
        "",
        "namespace fsw::dict {",
        "",
        "enum class EventId : std::uint16_t {",
    ]
    for e in d.events:
        out.append(f"    k{camel(e['name'])} = 0x{e['id']:04X},")
    out.append("};")
    out.append("")
    out.append("namespace event {")
    out.append("")
    for e in d.events:
        params = ["EventLog& log"]
        values = []
        for arg in e["args"]:
            if e["arg_types"][arg] == "f32":
                params.append(f"float {arg}")
                values.append(f"std::bit_cast<std::uint32_t>({arg})")
            else:
                params.append(f"std::uint32_t {arg}")
                values.append(arg)
        call_args = ", ".join([f"0x{e['id']:04X}U", f"Severity::k{e['severity'].capitalize()}"] + values)
        out.append(f"inline void {e['name'].lower()}({', '.join(params)}) {{")
        out.append(f"    log.raise({call_args});")
        out.append("}")
    out.append("")
    out.append("}")
    out.append("")
    out.append("}")
    return "\n".join(out) + "\n"


def gen_cpp_params(d: Dictionary) -> str:
    out = [
        CPP_BANNER.format(crc=d.crc),
        "#include <array>",
        "#include <cstddef>",
        "#include <cstdint>",
        "",
        "namespace fsw::dict {",
        "",
        "enum class ParamType : std::uint8_t { kF32, kU32, kI32 };",
        "",
        "struct ParamDescriptor {",
        "    ParamType type;",
        "    double default_value;",
        "    double min;",
        "    double max;",
        "};",
        "",
        f"inline constexpr std::size_t kParamCount = {len(d.params)};",
        "",
        "inline constexpr std::array<ParamDescriptor, kParamCount> kParams{{",
    ]
    for p in d.params:
        out.append(
            f"    {{ParamType::{PARAM_TYPES[p['type']]}, {float(p['default'])!r}, {float(p['min'])!r}, "
            f"{float(p['max'])!r}}},"
        )
    out.append("}};")
    out.append("")
    out.append("struct ParamF32 {")
    out.append("    std::uint16_t id;")
    out.append("};")
    out.append("struct ParamU32 {")
    out.append("    std::uint16_t id;")
    out.append("};")
    out.append("struct ParamI32 {")
    out.append("    std::uint16_t id;")
    out.append("};")
    out.append("")
    out.append("namespace param {")
    for p in d.params:
        handle = {"f32": "ParamF32", "u32": "ParamU32", "i32": "ParamI32"}[p["type"]]
        out.append(f"inline constexpr {handle} k{camel(p['name'])}{{{p['id']}}};")
    out.append("}")
    out.append("")
    out.append("}")
    return "\n".join(out) + "\n"


def gen_cpp_reflect(d: Dictionary) -> str:
    out = [
        CPP_BANNER.format(crc=d.crc),
        "#include <array>",
        "#include <cstdint>",
        "#include <span>",
        "#include <string_view>",
        "",
        '#include "fsw/dict/commands.hpp"',
        '#include "fsw/dict/telemetry.hpp"',
        "",
        "namespace fsw::dict::reflect {",
        "",
    ]

    def visitors(kind: str, items: list[dict]) -> None:
        for item in items:
            cls = f"{kind}::{camel(item['name'])}"
            out.append("template <typename Visitor>")
            out.append(f"void visit({cls}& value, Visitor&& visitor) {{")
            for f in item["fields"]:
                out.append(f'    visitor("{f.name}", value.{f.name});')
            if not item["fields"]:
                out.append("    static_cast<void>(value);")
                out.append("    static_cast<void>(visitor);")
            out.append("}")
            out.append("")

    visitors("tlm", d.telemetry)
    visitors("cmd", d.commands)

    out.append("template <typename Fn>")
    out.append("void for_each_telemetry(Fn&& fn) {")
    for p in d.telemetry:
        out.append("    {")
        out.append(f"        tlm::{camel(p['name'])} packet{{}};")
        out.append(f'        fn(std::string_view{{"{p["name"]}"}}, packet);')
        out.append("    }")
    out.append("}")
    out.append("")
    out.append("template <typename Fn>")
    out.append("bool with_command(std::string_view name, Fn&& fn) {")
    for c in d.commands:
        out.append(f'    if (name == "{c["name"]}") {{')
        out.append(f"        cmd::{camel(c['name'])} command{{}};")
        out.append("        fn(command);")
        out.append("        return true;")
        out.append("    }")
    out.append("    return false;")
    out.append("}")
    out.append("")
    out.append("template <typename Fn>")
    out.append("bool with_command(std::uint16_t opcode, Fn&& fn) {")
    out.append("    switch (opcode) {")
    for c in d.commands:
        out.append(f"        case cmd::{camel(c['name'])}::kOpcode: {{")
        out.append(f"            cmd::{camel(c['name'])} command{{}};")
        out.append("            fn(command);")
        out.append("            return true;")
        out.append("        }")
    out.append("        default:")
    out.append("            return false;")
    out.append("    }")
    out.append("}")
    out.append("")

    out.append("struct NameEntry {")
    out.append("    std::uint32_t value;")
    out.append("    std::string_view name;")
    out.append("};")
    out.append("")

    def name_table(title: str, entries: list[tuple[int, str]]) -> None:
        out.append(f"inline constexpr std::array<NameEntry, {len(entries)}> k{title}Names{{{{")
        for value, name in entries:
            out.append(f'    {{{value}U, "{name}"}},')
        out.append("}};")
        out.append("")

    name_table("Event", [(e["id"], e["name"]) for e in d.events])
    name_table("Param", [(p["id"], p["name"]) for p in d.params])
    name_table("Command", [(c["opcode"], c["name"]) for c in d.commands])
    for enum_name, values in d.enums.items():
        name_table(enum_name, [(v, k) for k, v in values.items()])

    out.append("struct EnumTable {")
    out.append("    std::string_view name;")
    out.append("    std::span<const NameEntry> entries;")
    out.append("};")
    out.append(f"inline constexpr std::array<EnumTable, {len(d.enums)}> kEnumTables{{{{")
    for enum_name in d.enums:
        out.append(f'    {{"{enum_name}", k{enum_name}Names}},')
    out.append("}};")
    out.append("")

    out.append("template <typename Table>")
    out.append("[[nodiscard]] constexpr std::string_view name_of(const Table& table, std::uint32_t value) {")
    out.append("    for (const auto& entry : table) {")
    out.append("        if (entry.value == value) {")
    out.append("            return entry.name;")
    out.append("        }")
    out.append("    }")
    out.append('    return "?";')
    out.append("}")
    out.append("")
    out.append("template <typename Table>")
    out.append("[[nodiscard]] constexpr bool value_of(const Table& table, std::string_view name, std::uint32_t& value) {")
    out.append("    for (const auto& entry : table) {")
    out.append("        if (entry.name == name) {")
    out.append("            value = entry.value;")
    out.append("            return true;")
    out.append("        }")
    out.append("    }")
    out.append("    return false;")
    out.append("}")
    out.append("")
    out.append("}")
    return "\n".join(out) + "\n"


def field_dict(f: Field) -> dict:
    return {
        "name": f.name,
        "type": f.type,
        "count": f.count,
        "offset": f.offset,
        "unit": f.unit,
        "enum": f.enum,
        "bits": f.bits,
        "min": f.min,
        "max": f.max,
        "desc": f.desc,
    }


def struct_format(fields: list[Field]) -> str:
    return ">" + "".join(f"{f.count if f.count > 1 else ''}{SCALARS[f.type][3]}" for f in fields)


def gen_python(d: Dictionary) -> str:
    data = {
        "name": d.meta["name"],
        "version": int(d.meta["version"]),
        "crc": d.crc,
        "command_apid": int(d.meta["command_apid"]),
        "enums": d.enums,
        "telemetry": [
            {
                "name": p["name"],
                "apid": p["apid"],
                "period_ds": p["period_ds"],
                "priority": p["priority"],
                "origin": p["origin"],
                "size": p["size"],
                "struct": struct_format(p["fields"]),
                "fields": [field_dict(f) for f in p["fields"]],
            }
            for p in d.telemetry
        ],
        "commands": [
            {
                "name": c["name"],
                "opcode": c["opcode"],
                "size": c["size"],
                "struct": struct_format(c["fields"]),
                "allowed_modes": c["allowed_modes"],
                "fields": [field_dict(f) for f in c["fields"]],
                "desc": " ".join(c["desc"].split()),
            }
            for c in d.commands
        ],
        "events": [
            {
                "name": e["name"],
                "id": e["id"],
                "severity": e["severity"],
                "args": e["args"],
                "arg_types": e["arg_types"],
                "arg_enums": e["arg_enums"],
                "format": e["format"],
            }
            for e in d.events
        ],
        "parameters": [
            {
                "name": p["name"],
                "id": p["id"],
                "type": p["type"],
                "default": p["default"],
                "min": p["min"],
                "max": p["max"],
                "unit": p["unit"],
                "desc": p["desc"],
            }
            for p in d.params
        ],
    }
    body = pprint.pformat(data, width=110, sort_dicts=False)
    return (
        f"DICTIONARY_CRC = 0x{d.crc:08X}\n\n"
        f"DICTIONARY = {body}\n"
    )


def md_escape(text: str) -> str:
    return " ".join(str(text).split()).replace("|", "\\|")


def fmt_number(value) -> str:
    return "" if value is None else f"{value:g}" if isinstance(value, float) else str(value)


def gen_icd(d: Dictionary) -> str:
    out = [
        "# Interface Control Document",
        "",
        "> Generated from `dictionary/smallsat.yaml` by `tools/dictgen/generate.py`. Do not edit by hand.",
        ">",
        (
            f"> Dictionary `{d.meta['name']}` version {d.meta['version']}, CRC-32 `0x{d.crc:08X}`"
            " (reported in `HK_SYSTEM.dict_crc`, checked by the ground tool)."
        ),
        "",
        "## 1. Framing and packet structure",
        "",
        (
            "Every packet in both directions is a CCSDS Space Packet (CCSDS 133.0-B-2) followed by a CRC-16,"
            " COBS-encoded and terminated by a single `0x00` byte. All multi-byte fields are big-endian."
        ),
        "",
        "```",
        "byte stream : [ COBS( space packet ) ] 0x00 [ COBS( space packet ) ] 0x00 ...",
        "telemetry   : primary header (6) | time (6) | payload (n)   | CRC-16 (2)",
        "telecommand : primary header (6) | opcode (2) | arguments (n) | CRC-16 (2)",
        "```",
        "",
        "| Primary header field | Bits | Value |",
        "|---|---|---|",
        "| Packet version number | 3 | 0 |",
        "| Packet type | 1 | 0 = telemetry, 1 = telecommand |",
        "| Secondary header flag | 1 | 1 |",
        "| APID | 11 | see tables below |",
        "| Sequence flags | 2 | 3 (unsegmented) |",
        "| Sequence count | 14 | per-APID counter, wraps at 16383 |",
        "| Packet data length | 16 | bytes after the primary header, minus 1 |",
        "",
        (
            "- **Telemetry secondary header:** `u32` seconds and `u16` fraction (1/65536 s) of mission"
            " elapsed time at packet generation."
        ),
        "- **Telecommand secondary header:** `u16` opcode.",
        (
            "- **CRC-16:** CRC-16/CCITT-FALSE (poly `0x1021`, init `0xFFFF`) over every byte from the"
            " start of the primary header to the last payload byte."
        ),
        "- **COBS:** Consistent Overhead Byte Stuffing (Cheshire and Baker, 1999); frame delimiter `0x00`.",
        f"- **Telecommand APID:** `0x{int(d.meta['command_apid']):03X}`.",
        "",
        "## 2. Telemetry packets",
        "",
        "| Packet | APID | Payload bytes | Default period | Priority | Origin |",
        "|---|---|---|---|---|---|",
    ]
    for p in d.telemetry:
        period = "asynchronous" if p["period_ds"] == ASYNC_PERIOD else f"{p['period_ds'] / 10:g} s"
        out.append(
            f"| [{p['name']}](#{p['name'].lower()}) | `0x{p['apid']:03X}` | {p['size']} | {period} | {p['priority']} |"
            f" {p['origin']} |"
        )
    out.append("")
    out.append("Priority: lower value is downlinked first when the byte budget is limited.")
    out.append("")
    for p in d.telemetry:
        out.append(f"### {p['name']}")
        out.append("")
        out.append(md_escape(p["desc"]))
        out.append("")
        out.append("| Offset | Field | Type | Unit | Description |")
        out.append("|---|---|---|---|---|")
        for f in p["fields"]:
            type_text = f.type + (f"[{f.count}]" if f.count > 1 else "")
            notes = md_escape(f.desc)
            if f.enum:
                notes += f" (enum [{f.enum}](#{f.enum.lower()}))"
            if f.bits:
                notes += f" (bit flags [{f.bits}](#{f.bits.lower()}))"
            out.append(f"| {f.offset} | `{f.name}` | {type_text} | {md_escape(f.unit)} | {notes} |")
        out.append("")

    out.append("## 3. Telecommands")
    out.append("")
    out.append("Validation order: frame length, CRC-16, header (version, type, APID), opcode, argument length,")
    out.append("argument ranges, allowed in current mode. The first failing stage produces a `CMD_ACK` with stage")
    out.append("`REJECTED` and the matching [AckReason](#ackreason).")
    out.append("")
    out.append("| Command | Opcode | Argument bytes | Allowed in modes |")
    out.append("|---|---|---|---|")
    for c in d.commands:
        modes = "all" if len(c["allowed_modes"]) == len(d.modes) else ", ".join(c["allowed_modes"])
        out.append(f"| [{c['name']}](#{c['name'].lower()}) | `0x{c['opcode']:04X}` | {c['size']} | {modes} |")
    out.append("")
    for c in d.commands:
        out.append(f"### {c['name']}")
        out.append("")
        out.append(md_escape(c["desc"]))
        out.append("")
        if not c["fields"]:
            out.append("No arguments.")
            out.append("")
            continue
        out.append("| Offset | Argument | Type | Unit | Min | Max | Description |")
        out.append("|---|---|---|---|---|---|---|")
        for f in c["fields"]:
            type_text = f.type + (f"[{f.count}]" if f.count > 1 else "")
            notes = md_escape(f.desc)
            if f.enum:
                notes += f" (enum [{f.enum}](#{f.enum.lower()}))"
            if f.bits:
                notes += f" (bit flags [{f.bits}](#{f.bits.lower()}))"
            out.append(
                f"| {f.offset} | `{f.name}` | {type_text} | {md_escape(f.unit)} | {fmt_number(f.min)} |"
                f" {fmt_number(f.max)} | {notes} |"
            )
        out.append("")

    out.append("## 4. Events")
    out.append("")
    out.append("Events are downlinked in `EVENT` packets as an identifier plus up to four 32-bit arguments.")
    out.append("The text below is rendered on the ground; no strings exist on board.")
    out.append("")
    out.append("| Event | ID | Severity | Arguments | Ground text |")
    out.append("|---|---|---|---|---|")
    for e in d.events:
        args = ", ".join(
            f"{a}" + (f" ({e['arg_enums'][a]})" if a in e["arg_enums"] else "")
            + (" (f32)" if e["arg_types"][a] == "f32" else "")
            for a in e["args"]
        )
        out.append(f"| {e['name']} | `0x{e['id']:04X}` | {e['severity']} | {args} | `{md_escape(e['format'])}` |")
    out.append("")

    out.append("## 5. Parameters")
    out.append("")
    out.append("Set with `PARAM_SET`, read with `PARAM_GET`, persisted with `PARAM_SAVE`.")
    out.append("")
    out.append("| ID | Parameter | Type | Default | Min | Max | Unit | Description |")
    out.append("|---|---|---|---|---|---|---|---|")
    for p in d.params:
        out.append(
            f"| {p['id']} | `{p['name']}` | {p['type']} | {fmt_number(p['default'])} | {fmt_number(p['min'])} |"
            f" {fmt_number(p['max'])} | {md_escape(p['unit'])} | {md_escape(p['desc'])} |"
        )
    out.append("")

    out.append("## 6. Enumerations")
    out.append("")
    for name, values in d.enums.items():
        out.append(f"### {name}")
        out.append("")
        out.append("| Value | Name |")
        out.append("|---|---|")
        for key, value in values.items():
            out.append(f"| {value} | {key} |")
        out.append("")
    return "\n".join(out)


def write_if_changed(path: Path, content: str) -> None:
    if path.exists() and path.read_text() == content:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content)


def main() -> int:
    parser = argparse.ArgumentParser(description=DESCRIPTION, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("dictionary", type=Path)
    parser.add_argument("--cpp-out", type=Path, help="directory for generated C++ headers")
    parser.add_argument("--py-out", type=Path, help="path of the generated Python module")
    parser.add_argument("--icd-out", type=Path, help="path of the generated ICD markdown")
    parser.add_argument("--check", action="store_true", help="verify --py-out and --icd-out are up to date")
    args = parser.parse_args()

    try:
        dictionary = Dictionary(args.dictionary)
    except (DictionaryError, KeyError) as error:
        print(f"dictionary error: {error}", file=sys.stderr)
        return 1

    tree_outputs = {}
    if args.py_out:
        tree_outputs[args.py_out] = gen_python(dictionary)
    if args.icd_out:
        tree_outputs[args.icd_out] = gen_icd(dictionary)

    if args.check:
        stale = [str(p) for p, content in tree_outputs.items() if not p.exists() or p.read_text() != content]
        if stale:
            print("out of date (re-run the build or tools/dictgen/generate.py): " + ", ".join(stale), file=sys.stderr)
            return 1
        return 0

    if args.cpp_out:
        generators = {
            "enums.hpp": gen_cpp_enums,
            "telemetry.hpp": gen_cpp_telemetry,
            "commands.hpp": gen_cpp_commands,
            "events.hpp": gen_cpp_events,
            "params.hpp": gen_cpp_params,
            "reflect.hpp": gen_cpp_reflect,
        }
        for name, generator in generators.items():
            write_if_changed(args.cpp_out / name, generator(dictionary))
    for path, content in tree_outputs.items():
        write_if_changed(path, content)
    return 0


if __name__ == "__main__":
    sys.exit(main())
