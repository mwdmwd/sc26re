#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Wrap a raw Zephyr image in Valve's 32-byte firmware container."""

import argparse
import struct
import zlib
from pathlib import Path

from firmware_format import CLASS_MAGIC, OTA_LAYOUTS, validate_vectors

HEADER_SIZE = 32


def package(payload: bytes, target: str) -> bytes:
    header = struct.pack(
        "<8I",
        CLASS_MAGIC[target],
        len(payload),
        zlib.crc32(payload) & 0xFFFFFFFF,
        0,
        0,
        0,
        0,
        0,
    )
    return header + payload


def verify_container(container: bytes, target: str, max_size: int) -> bytes:
    if len(container) < HEADER_SIZE:
        raise ValueError("firmware container is shorter than its header")

    magic, payload_len, expected_crc, *reserved = struct.unpack_from("<8I", container)
    payload = container[HEADER_SIZE:]
    if magic != CLASS_MAGIC[target]:
        raise ValueError(f"unexpected firmware magic 0x{magic:08x}")
    if payload_len != len(payload):
        raise ValueError(
            f"header length {payload_len} does not match payload length {len(payload)}"
        )
    if any(reserved):
        raise ValueError("reserved firmware header words are nonzero")

    actual_crc = zlib.crc32(payload) & 0xFFFFFFFF
    if actual_crc != expected_crc:
        raise ValueError(f"header CRC32 0x{expected_crc:08x} does not match 0x{actual_crc:08x}")
    validate_vectors(payload, OTA_LAYOUTS[target][0], max_size)
    return payload


def write_if_changed(path: Path, data: bytes) -> None:
    if path.exists() and path.read_bytes() == data:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)


def validate_elf(path: Path, expected: int, payload: bytes) -> None:
    data = path.read_bytes()
    if len(data) < 52 or data[:4] != b"\x7fELF" or data[4:6] != b"\x01\x01":
        raise ValueError(f"{path} is not a 32-bit little-endian ELF")

    (program_header_offset,) = struct.unpack_from("<I", data, 28)
    program_header_size, program_header_count = struct.unpack_from("<HH", data, 42)
    if program_header_size < 32:
        raise ValueError(f"{path} has invalid ELF program headers")
    load_segments = []
    for index in range(program_header_count):
        offset = program_header_offset + index * program_header_size
        if offset + program_header_size > len(data):
            raise ValueError(f"{path} has a truncated program header table")
        segment_type, file_offset, _, physical_address, file_size = struct.unpack_from(
            "<IIIII", data, offset
        )
        if segment_type == 1 and file_size:
            if file_offset + file_size > len(data):
                raise ValueError(f"{path} has a truncated load segment")
            load_segments.append((physical_address, file_offset, file_size))

    if not load_segments:
        raise ValueError(f"{path} has no loadable image")
    address, file_offset, file_size = min(load_segments)
    if address != expected:
        raise ValueError(f"ELF first load address is 0x{address:08x}, expected 0x{expected:08x}")
    if file_size < 8 or data[file_offset : file_offset + 8] != payload[:8]:
        raise ValueError("binary vector table does not match the linked ELF")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", type=Path, required=True, help="raw Zephyr binary")
    parser.add_argument(
        "--elf", type=Path, required=True, help="Zephyr ELF used to verify the link address"
    )
    parser.add_argument("--output", type=Path, required=True, help="output Valve .fw container")
    parser.add_argument("--target", choices=OTA_LAYOUTS, required=True)
    parser.add_argument("--max-size", type=lambda value: int(value, 0))
    args = parser.parse_args()

    load_address, capacity = OTA_LAYOUTS[args.target]
    max_size = capacity if args.max_size is None else min(args.max_size, capacity)
    payload = args.input.read_bytes()
    validate_elf(args.elf, load_address, payload)
    container = package(payload, args.target)
    verify_container(container, args.target, max_size)
    write_if_changed(args.output, container)

    print(
        f"{args.target.upper()} FW: {args.output} ({len(payload)} byte payload, "
        f"CRC32 0x{zlib.crc32(payload) & 0xFFFFFFFF:08X})"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
