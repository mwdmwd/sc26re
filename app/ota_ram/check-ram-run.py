#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
import argparse
import re
import struct
import subprocess
from pathlib import Path


def tool_output(tool: str, *args: str) -> str:
    result = subprocess.run(
        [tool, *args],
        check=False,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    if result.returncode:
        raise SystemExit(f"{tool} {' '.join(args)} failed:\n{result.stdout}")
    return result.stdout


def parse_int(text: str) -> int:
    return int(text, 0)


def main() -> int:
    parser = argparse.ArgumentParser(description="Check the freestanding SRAM OTA artifact")
    parser.add_argument("--elf", type=Path, required=True)
    parser.add_argument("--bin", type=Path, required=True)
    parser.add_argument("--nm", required=True)
    parser.add_argument("--readelf", required=True)
    parser.add_argument("--objdump", required=True)
    parser.add_argument("--base", type=parse_int, required=True)
    parser.add_argument("--limit", type=parse_int, required=True)
    args = parser.parse_args()

    image = args.bin.read_bytes()
    capacity = args.limit - args.base
    if not 8 <= len(image) <= capacity or len(image) % 4:
        raise SystemExit(f"invalid OTA RAM binary size {len(image)}")

    stack, entry = struct.unpack_from("<II", image)
    if stack != args.limit or stack % 8:
        raise SystemExit(f"invalid OTA stack vector 0x{stack:08x}")
    if not (entry & 1) or not (args.base <= (entry & ~1) < args.base + len(image)):
        raise SystemExit(f"invalid OTA reset vector 0x{entry:08x}")

    undefined = tool_output(args.nm, "-u", str(args.elf)).strip()
    if undefined:
        raise SystemExit(f"OTA RAM ELF has undefined imports:\n{undefined}")

    relocations = tool_output(args.readelf, "-rW", str(args.elf))
    if re.search(r"\bR_ARM_", relocations):
        raise SystemExit(f"OTA RAM ELF retains relocations:\n{relocations}")

    disassembly = tool_output(args.objdump, "-d", "-w", str(args.elf))
    linked_branches = 0
    for line in disassembly.splitlines():
        match = re.search(r"\bblx?(?:\.\w+)?\s+(\S+)", line)
        if match is None:
            continue
        linked_branches += 1
        try:
            target = int(match.group(1), 16) & ~1
        except ValueError:
            raise SystemExit(f"OTA RAM ELF has an indirect linked branch: {line.strip()}") from None
        if not (args.base <= target < args.base + len(image)):
            raise SystemExit(f"OTA RAM linked branch escapes the load image: {line.strip()}")

    program_headers = tool_output(args.readelf, "-lW", str(args.elf))
    load_count = 0
    for line in program_headers.splitlines():
        fields = line.split()
        if not fields or fields[0] != "LOAD":
            continue
        load_count += 1
        if len(fields) < 6:
            raise SystemExit(f"cannot parse LOAD header: {line}")
        virtual_address = int(fields[2], 16)
        physical_address = int(fields[3], 16)
        memory_size = int(fields[5], 16)
        if physical_address != virtual_address or not (
            args.base <= virtual_address <= virtual_address + memory_size <= args.limit
        ):
            raise SystemExit(f"LOAD segment escapes OTA SRAM window: {line}")
    if load_count == 0:
        raise SystemExit("OTA RAM ELF contains no LOAD segment")

    symbols = tool_output(args.readelf, "-sW", str(args.elf))
    for line in symbols.splitlines():
        fields = line.split()
        if len(fields) < 8 or not fields[0].rstrip(":").isdigit():
            continue
        value = int(fields[1], 16)
        symbol_type = fields[3]
        section = fields[6]
        name = fields[7]
        if section in ("UND", "ABS") or value == 0 or symbol_type in ("FILE", "SECTION"):
            continue
        if value == args.limit and name == "__stack_top":
            continue
        if not (args.base <= value < args.limit):
            raise SystemExit(f"symbol {name} is outside OTA SRAM: 0x{value:08x}")

    print(
        f"OTA RAM check: {len(image)} load bytes, stack=0x{stack:08x}, "
        f"entry=0x{entry:08x}, {linked_branches} linked branches in SRAM, "
        "no imports or relocations"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
