#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later

import argparse
import io
import json
import struct
import tempfile
import unittest
import zlib
from contextlib import chdir, redirect_stderr, redirect_stdout
from pathlib import Path
from unittest import mock

import flash
import fwtool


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
            redirect_stderr(io.StringIO()),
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
            mock.patch.object(flash, "read_hid_string", return_value="unit"),
            mock.patch.object(flash, "read_hid_numeric", return_value={}),
            mock.patch.object(flash, "send_hid_reboot_to_bootloader") as reboot,
            self.assertRaisesRegex(flash.ToolError, "Multiple updateable devices"),
        ):
            flash.cmd_enter_bl(argparse.Namespace(serial="unit", verbose=False))
        reboot.assert_not_called()

    def test_erase_retry_checks_the_reopened_port(self) -> None:
        first, replacement = mock.Mock(), mock.Mock()
        with (
            mock.patch.object(flash, "class_for_port", return_value="ibex"),
            mock.patch.object(flash, "open_serial_port", side_effect=[first, replacement]),
            mock.patch.object(
                flash,
                "read_boot_info",
                side_effect=[mock.Mock(unit_serial="unit"), mock.Mock(unit_serial="other")],
            ),
            mock.patch.object(
                flash, "bootloader_command", side_effect=flash.BootloaderTimeoutError()
            ) as erase,
            mock.patch.object(flash.time, "sleep"),
            redirect_stderr(io.StringIO()),
            self.assertRaisesRegex(flash.ToolError, "no longer matches"),
        ):
            with flash.bootloader_firmware_session("isp", "ibex", "unit"):
                self.fail("Unexpected programming session")
        erase.assert_called_once_with(first, flash.MESSAGE_FW_BEGIN, verbose=False)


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
            mock.patch.object(flash, "open_update_hid_device"),
            mock.patch.object(flash, "cfw_nvs_read_info", return_value=(8, 4)),
            mock.patch.object(
                flash, "cfw_nvs_read_chunk", side_effect=[bytes(4), flash.ToolError("read failed")]
            ),
            mock.patch.object(flash, "send_hid_reboot_to_bootloader") as reboot,
            self.assertRaisesRegex(flash.ToolError, "read failed"),
        ):
            flash.flash_device(self.device, mock.Mock(fw_class="ibex"), self.args)
        reboot.assert_not_called()

    def test_recovery_file_lasts_until_verified_restore(self) -> None:
        image = flash.CfwNvsImage(b"settings", 4)
        info = mock.Mock(port="isp", unit_serial="unit")
        with (
            tempfile.TemporaryDirectory() as directory,
            chdir(directory),
            mock.patch.object(flash, "save_cfw_nvs_from_device", return_value=image),
            mock.patch.object(flash, "send_hid_reboot_to_bootloader"),
            mock.patch.object(
                flash,
                "list_bootloader_ports",
                side_effect=[[("puck", "proteus")], [("puck", "proteus"), ("isp", "ibex")]],
            ),
            mock.patch.object(flash, "query_boot_info", return_value=info) as query,
            mock.patch.object(flash, "flash_bootloader_port") as program,
            mock.patch.object(flash, "wait_for_hid_device", return_value=self.device),
            mock.patch.object(
                flash, "restore_cfw_nvs_to_device", side_effect=flash.ToolError("verify failed")
            ) as restore,
            redirect_stderr(io.StringIO()) as errors,
            mock.patch.object(flash.time, "sleep"),
            mock.patch.object(flash, "out"),
        ):
            with self.assertRaisesRegex(flash.ToolError, "verify failed"):
                flash.flash_device(self.device, mock.Mock(fw_class="ibex"), self.args)
            (backup,) = Path(directory).glob("*.bin")
            self.assertEqual(backup.read_bytes(), image.data)
            self.assertIn(str(backup), errors.getvalue())
            query.assert_called_once_with("isp", "ibex", verbose=False, deadline=mock.ANY)
            program.assert_called_once_with("isp", mock.ANY, expected_serial="unit", verbose=False)

            restore.side_effect = None
            with mock.patch.object(flash, "find_bootloader_by_serial", return_value=info):
                flash.flash_device(self.device, mock.Mock(fw_class="ibex"), self.args)
            self.assertEqual(list(Path(directory).glob("*.bin")), [backup])


class TransportTests(unittest.TestCase):
    def test_write_failures_are_reported_without_retrying_erase(self) -> None:
        class SerialException(OSError):
            pass

        class SerialTimeoutException(SerialException):
            pass

        port = mock.Mock(timeout=1)
        connection = flash.BootloaderConnection(port)
        serial = mock.Mock(
            SerialException=SerialException, SerialTimeoutException=SerialTimeoutException
        )
        with mock.patch.dict("sys.modules", serial=serial):
            for failure, message in (
                (SerialTimeoutException(), "Timed out writing"),
                (SerialException("gone"), "write failed"),
            ):
                port.write.side_effect = failure
                with self.assertRaisesRegex(flash.ToolError, message) as caught:
                    flash.bootloader_command(connection, flash.MESSAGE_FW_BEGIN)
                self.assertNotIsInstance(caught.exception, flash.BootloaderReadError)

    def test_framing_limits(self) -> None:
        payload = bytes([flash.ESCAPE_BYTE]) * 165
        with mock.patch.dict("sys.modules", serial=mock.Mock()):
            wire = flash.encode_frame(payload)
            self.assertEqual(len(wire), 332)
            self.assertEqual(flash.read_frame(io.BytesIO(wire)), (wire, payload))
            with self.assertRaises(flash.BootloaderFrameError):
                flash.read_frame(io.BytesIO(flash.encode_frame(payload + b"x")))
            port = mock.Mock()
            port.read.side_effect = io.BytesIO(
                flash.encode_frame(b"") * flash.MAX_IGNORED_BOOTLOADER_FRAMES
            ).read
            with self.assertRaisesRegex(flash.ToolError, "Too many empty"):
                flash.bootloader_command(port, flash.MESSAGE_INFO)
        hid = mock.Mock()
        hid.send_feature_report.return_value = 64
        flash.hid_exchange(hid, 0, 1, bytes(62), expect_response=False)
        with self.assertRaisesRegex(flash.ToolError, "report size"):
            flash.hid_exchange(hid, 0, 1, bytes(63))
        hid.send_feature_report.assert_called_once()

    def test_verbose_json(self) -> None:
        with (
            mock.patch.object(flash, "list_bootloader_ports", return_value=[("isp", "ibex")]),
            mock.patch.object(flash, "query_boot_info", side_effect=flash.ToolError("gone")),
            redirect_stderr(io.StringIO()) as errors,
        ):
            for args in (["--json", "bl-list", "--verbose"], ["--verbose", "bl-list", "--json"]):
                with redirect_stdout(io.StringIO()) as output:
                    self.assertEqual(flash.main(args), 0)
                    self.assertEqual(json.loads(output.getvalue()), [])
            self.assertIn("Could not query", errors.getvalue())

    def test_build_ids_in_info_and_fwtool(self) -> None:
        unit = flash.Device.from_type(flash.TYPE_TRITON_USB, "unit")
        unit.current_ts = 0xF055002A
        info = flash.hid_info_object(unit)
        self.assertEqual(info["build_revision"], 42)
        self.assertIsNone(info["build_timestamp_utc"])
        with tempfile.TemporaryDirectory() as directory:
            for suffix, expected in (("F055002A", "CFW revision: 42"), ("60000000", "2021-01-14")):
                path = Path(directory) / f"IBEX_{suffix}.fw"
                path.write_bytes(firmware_container("ibex", bytes(8)))
                with redirect_stdout(io.StringIO()) as output:
                    fwtool.parse_one(path, extract=False)
                self.assertIn(expected, output.getvalue())
                self.assertIn("crc ok:      True", output.getvalue())


if __name__ == "__main__":
    unittest.main()
