#!/usr/bin/env python3
"""Check the linked K230 MSH command set against its expanded kernel configuration."""

import argparse
import csv
import os
from pathlib import Path
import re
import struct
import subprocess


PREFIX = "__fsym___cmd_"

# Commands whose compilation is additionally gated by SDK-level k_autoconf_comm.h
# macros outside the kernel Kconfig tree: (required_macros, forbidden_macros).
SDK_GATED_COMMANDS = {
    "ota_info": (("CONFIG_ENABLE_OTA",), ()),
    "ota_confirm": (("CONFIG_ENABLE_OTA",), ()),
    "ota_rollback": (("CONFIG_ENABLE_OTA",), ()),
    "list_sensor": ((), ("CONFIG_SDK_ENABLE_CANMV",)),
    "gmsl2_status": (("CONFIG_MPP_SENSOR_BRIDGE_GMSL2",), ()),
}


def read_sdk_defines(sdk_config: Path):
    if not sdk_config or not sdk_config.is_file():
        return None
    return set(re.findall(r"^#define\s+(CONFIG_\w+)\s+1\b", sdk_config.read_text(), re.M))


def filter_sdk_gated(commands: set, sdk_defines):
    if sdk_defines is None:
        return commands
    active = set()
    for cmd in commands:
        gate = SDK_GATED_COMMANDS.get(cmd)
        if gate is not None:
            needed, forbidden = gate
            if any(m not in sdk_defines for m in needed):
                continue
            if any(m in sdk_defines for m in forbidden):
                continue
        active.add(cmd)
    return active


def selected_commands(config: Path) -> set:
    prefix = "CONFIG_MSH_CMD_"
    return {line[len(prefix):-2].lower() for line in config.read_text().splitlines()
            if line.startswith(prefix) and line.endswith("=y")}


def read_symbols(elf: Path):
    nm = os.environ.get("NM", "nm")
    output = subprocess.check_output([nm, "--defined-only", "-PS", str(elf)], text=True)
    symbols = {}
    handlers = {}
    for line in output.splitlines():
        name, kind, address, *rest = line.split()
        address = int(address, 16)
        size = int(rest[0], 16) if rest else 0
        if name.startswith("__fsym"):
            symbols[name] = (address, size)
        elif kind in "TtWw" and size:
            handlers[address] = (name, size)
    return symbols, handlers


def read_table(elf: Path, start: int, end: int) -> bytes:
    if start == end:
        return b""
    readelf = os.environ.get("READELF", "readelf")
    output = subprocess.check_output([readelf, "-lW", str(elf)], text=True)
    for line in output.splitlines():
        fields = line.split()
        if fields[:1] != ["LOAD"]:
            continue
        offset, vaddr, _, size = (int(field, 16) for field in fields[1:5])
        if vaddr <= start < end <= vaddr + size:
            with elf.open("rb") as f:
                f.seek(offset + start - vaddr)
                return f.read(end - start)
    raise SystemExit("No loadable segment covers FSymTab")


def write_sizes(path, entries, symbols, handlers, table, start):
    """Direct RV64 symbol bytes, excluding padding, callees and other data."""
    rows = []
    aliases = {}
    for command in entries:
        key = PREFIX + command
        address, entry = symbols[key]
        # The last pointer is func, with or without FINSH_USING_DESCRIPTION.
        if entry not in (16, 24):
            raise SystemExit(f"{command}: unexpected FinSH entry size {entry}")
        func, = struct.unpack_from("<Q", table, address - start + entry - 8)
        if func not in handlers:
            raise SystemExit(f"{command}: no handler symbol at {func:#x}")
        handler, code = handlers[func]
        name = symbols[key + "_name"][1]
        desc = symbols[key + "_desc"][1] if entry == 24 else 0
        aliases.setdefault(func, set()).add(command)
        rows.append((command, handler, code, entry, name, desc, code + entry + name + desc, func))
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(("command", "handler", "code_bytes", "entry_bytes", "name_bytes",
                         "description_bytes", "direct_bytes", "shared_with", "option"))
        for *row, func in sorted(rows, key=lambda row: (-row[6], row[0])):
            command = row[0]
            shared = " ".join(sorted(aliases[func] - {command}))
            writer.writerow([*row, shared, "MSH_CMD_" + command.upper()])
    code = sum(handlers[addr][1] for addr in aliases)
    metadata = sum(entry + name + desc for _, _, _, entry, name, desc, _, _ in rows)
    print(f"{len(aliases)} distinct handlers: {code} bytes; metadata: {metadata} bytes; "
          f"direct total: {code + metadata} bytes")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", type=Path, help="rtthread.elf from the build under test")
    parser.add_argument("--config", type=Path, help="expanded .config (default: next to ELF)")
    parser.add_argument("--sdk-config", type=Path,
                        help="SDK k_autoconf_comm.h (default: next to .config or ELF if present)")
    parser.add_argument("--sizes", type=Path, metavar="CSV",
                        help="report per-command handler and metadata bytes (excludes callees and padding)")
    args = parser.parse_args()
    symbols, handlers = read_symbols(args.elf)
    # Name and description strings share the command prefix but are not entries.
    start, end = symbols["__fsymtab_start"][0], symbols["__fsymtab_end"][0]
    unsplit_start = symbols.get("__fsymtab_unsplit_start", (start, 0))[0]
    unsplit_end = symbols.get("__fsymtab_unsplit_end", (start, 0))[0]
    actual = {name[len(PREFIX):] for name, (addr, _) in symbols.items()
              if start <= addr < end and name.startswith(PREFIX)}
    unsplit = {name[len(PREFIX):] for name, (addr, _) in symbols.items()
               if unsplit_start <= addr < unsplit_end and name.startswith(PREFIX)}
    if args.sizes:
        write_sizes(args.sizes, actual, symbols, handlers, read_table(args.elf, start, end), start)
    config_path = args.config or args.elf.with_name(".config")
    sdk_config = args.sdk_config
    if sdk_config is None:
        for candidate in (config_path.with_name("k_autoconf_comm.h"),
                          args.elf.with_name("k_autoconf_comm.h")):
            if candidate.is_file():
                sdk_config = candidate
                break
    required = filter_sdk_gated(selected_commands(config_path), read_sdk_defines(sdk_config))
    missing = required - actual
    unexpected = (actual - unsplit) - required
    legacy = sorted(name for name, (addr, _) in symbols.items()
                    if start <= addr < end and name.startswith("__fsym_")
                    and not name.startswith(PREFIX))
    if legacy:
        raise SystemExit(f"Unexpected legacy FinSH exports in FSymTab: {legacy}")
    if missing or unexpected:
        raise SystemExit(f"Missing: {sorted(missing)}; unexpected: {sorted(unexpected)}")
    if unsplit:
        extra_unsplit = sorted(unsplit - required)
        if extra_unsplit:
            print(f"NOTE: {len(extra_unsplit)} unsplit prebuilt FSymTab command(s): {extra_unsplit}")
    print(f"PASS: all {len(actual)} linked MSH commands match Kconfig")


if __name__ == "__main__":
    main()
