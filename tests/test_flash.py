#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later

import argparse
import io
import struct
import tempfile
import unittest
import zlib
from contextlib import chdir, redirect_stderr
from pathlib import Path
from unittest import mock

import flash


def firmware_container(fw_class: str, payload: bytes) -> bytes:
    header = struct.pack(
        "<8I",
        flash.CLASS_MAGIC[fw_class],
        len(payload),
        zlib.crc32(payload) & 0xFFFFFFFF,
        0,
        0,
        0,
        0,
        0,
    )
    return header + payload


class FirmwareImageTests(unittest.TestCase):
    def test_empty_payload_is_rejected(self) -> None:
        with self.assertRaises(flash.ToolError):
            flash.FirmwareImage.parse(Path("empty.fw"), firmware_container("ibex", b""))

    def test_valid_container_is_accepted(self) -> None:
        payload = bytes(64)

        image = flash.FirmwareImage.parse(Path("valid.fw"), firmware_container("ibex", payload))

        self.assertEqual(image.payload, payload)

    def test_unknown_bootloader_class_is_rejected_before_loading_or_erasing(self) -> None:
        args = argparse.Namespace(
            serial=None,
            port="/dev/ttyFAKE",
            target="ibex",
            firmware="firmware.fw",
            verbose=False,
        )

        with (
            mock.patch.object(
                flash,
                "resolve_bootloader_selection",
                return_value=(args.port, None, None),
            ),
            mock.patch.object(flash.FirmwareImage, "load") as load,
            mock.patch.object(flash, "flash_bootloader_port") as program,
        ):
            with self.assertRaises(flash.ToolError):
                flash.cmd_bl_flash(args)

        load.assert_not_called()
        program.assert_not_called()

    def test_wrong_firmware_class_is_rejected_before_erasing(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "proteus.fw"
            path.write_bytes(firmware_container("proteus", bytes(64)))
            args = argparse.Namespace(
                serial=None,
                port="/dev/ttyFAKE",
                target=None,
                firmware=str(path),
                verbose=False,
            )

            with (
                mock.patch.object(
                    flash,
                    "resolve_bootloader_selection",
                    return_value=(args.port, "ibex", None),
                ),
                mock.patch.object(flash, "flash_bootloader_port") as program,
            ):
                with self.assertRaises(flash.ToolError):
                    flash.cmd_bl_flash(args)

        program.assert_not_called()


class DeviceSelectionTests(unittest.TestCase):
    def test_unprovisioned_bootloader_selection_never_opens_a_port(self) -> None:
        with (
            mock.patch.object(flash, "list_bootloader_ports") as ports,
            mock.patch.object(flash, "out"),
        ):
            for serial in ("", "None", "XXXXXXXXXXXXX"):
                self.assertEqual(flash.main(["bl-info", "--serial", serial]), 1)
            ports.assert_not_called()

    def test_enter_bl_rejects_duplicate_usb_serial_before_reboot(self) -> None:
        entries = [dict(path=p, usage_page=0xFF00, serial_number="unit") for p in (b"a", b"b")]
        hid = mock.Mock()
        hid.enumerate.side_effect = lambda vid, pid: entries if pid == flash.PID_TRITON_USB else []
        with (
            mock.patch.dict("sys.modules", hid=hid),
            mock.patch.object(flash, "read_runtime_identity", return_value=("unit", {})),
            mock.patch.object(flash, "send_hid_reboot_to_bootloader") as reboot,
            self.assertRaisesRegex(flash.ToolError, "Multiple updateable devices"),
        ):
            flash.cmd_enter_bl(argparse.Namespace(serial="unit", verbose=False))
        reboot.assert_not_called()


class UpdateBackupTests(unittest.TestCase):
    device = flash.Device.from_type(flash.TYPE_TRITON_USB, "unit", hid_path=b"usb")
    args = argparse.Namespace(verbose=False)

    def test_only_the_unsupported_info_reply_skips_backup(self) -> None:
        with mock.patch.object(
            flash, "hid_exchange", side_effect=[b"\x00", b"", flash.ToolError("I/O")]
        ):
            self.assertIsNone(flash.cfw_nvs_read_info(None, 0))
            for message in ("Malformed", "I/O"):
                with self.assertRaisesRegex(flash.ToolError, message):
                    flash.cfw_nvs_read_info(None, 0)

    def test_failed_backup_stops_before_reboot(self) -> None:
        with (
            mock.patch.object(
                flash, "save_cfw_nvs_from_device", side_effect=flash.ToolError("read failed")
            ),
            mock.patch.object(flash, "send_hid_reboot_to_bootloader") as reboot,
            self.assertRaisesRegex(flash.ToolError, "read failed"),
        ):
            flash.flash_device(self.device, mock.Mock(fw_class="ibex"), self.args)
        reboot.assert_not_called()

    def test_failed_restore_keeps_raw_recovery_file(self) -> None:
        image = flash.CfwNvsImage(b"settings", 4)
        bootloader = flash.Device.from_type(flash.TYPE_TRITON_BL, "unit", bootloader_port="isp")
        with (
            tempfile.TemporaryDirectory() as directory,
            chdir(directory),
            mock.patch.object(flash, "save_cfw_nvs_from_device", return_value=image),
            mock.patch.object(flash, "send_hid_reboot_to_bootloader"),
            mock.patch.object(flash, "enumerate_bootloader_devices", return_value=[bootloader]),
            mock.patch.object(flash, "flash_bootloader_port"),
            mock.patch.object(flash, "wait_for_hid_device", return_value=self.device),
            mock.patch.object(
                flash, "restore_cfw_nvs_to_device", side_effect=flash.ToolError("verify failed")
            ),
            mock.patch.object(flash.time, "sleep"),
            mock.patch.object(flash, "out"),
        ):
            with self.assertRaisesRegex(flash.ToolError, "verify failed"):
                flash.flash_device(self.device, mock.Mock(fw_class="ibex"), self.args)
            (backup,) = Path(directory).glob("*.bin")
            self.assertEqual(backup.read_bytes(), image.data)


if __name__ == "__main__":
    unittest.main()
