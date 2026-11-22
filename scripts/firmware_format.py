# SPDX-License-Identifier: AGPL-3.0-or-later
"""Board IDs and application bounds used by the firmware packager and updater."""

import struct

FW_MAGIC = {
    0xD2D86467: "ibex",
    0x2E795631: "proteus",
    0x3256424D: "microbit",  # "MBV2", host-side transfer envelope
}
CLASS_MAGIC = {board: magic for magic, board in FW_MAGIC.items()}
OTA_LAYOUTS = {
    "ibex": (0x8000, 0x70000),
    "microbit": (0, 0x7A000),
}


def validate_vectors(payload: bytes, load_address: int, max_size: int) -> None:
    if len(payload) < 8:
        raise ValueError("application payload is too short for a vector table")
    if len(payload) > max_size:
        raise ValueError(f"payload exceeds application capacity ({len(payload)} > {max_size})")
    if len(payload) % 4:
        raise ValueError("application payload is not word-aligned")

    initial_sp, reset_vector = struct.unpack_from("<II", payload)
    if not 0x20000000 < initial_sp <= 0x20020000 or initial_sp % 8:
        raise ValueError(f"invalid initial SP 0x{initial_sp:08x}")
    reset_address = reset_vector & ~1
    if not reset_vector & 1 or not load_address <= reset_address < load_address + len(payload):
        raise ValueError(
            f"invalid reset vector 0x{reset_vector:08x} for image at 0x{load_address:08x}"
        )
