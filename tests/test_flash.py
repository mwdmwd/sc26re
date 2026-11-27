#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later

import argparse
import hashlib
import io
import json
import struct
import tempfile
import unittest
import zlib
from contextlib import chdir, nullcontext, redirect_stderr, redirect_stdout
from pathlib import Path
from unittest import mock

import flash
import fwtool
from scripts.firmware_format import CLASS_MAGIC


def firmware_container(fw_class: str, payload: bytes) -> bytes:
    header = struct.pack(
        "<8I",
        CLASS_MAGIC[fw_class],
        len(payload),
        zlib.crc32(payload) & 0xFFFFFFFF,
        0,
        0,
        0,
        0,
        0,
    )
    return header + payload


def ota_reply(**overrides: int | bool | bytes) -> flash.OtaReply:
    fields: dict[str, int | bool | bytes] = {
        "command": flash.OTA_CMD_HELLO,
        "sequence": 1,
        "status": 0,
        "phase": flash.OTA_PHASE_APPLICATION,
        "page": 0,
        "committed_pages": 0,
        "total_pages": 1,
        "invalidated": False,
        "app_base": 0x00008000,
        "app_capacity": 0x00070000,
        "chunk_bitmap": bytes(flash.OTA_CHUNK_BITMAP_BYTES),
    }
    fields.update(overrides)
    return flash.OtaReply(**fields)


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


class OtaProtocolTests(unittest.TestCase):
    def test_reply_parser_matches_wire_layout(self) -> None:
        self.assertEqual(flash.OTA_PROTOCOL_VERSION, 1)
        bitmap = bytes([0x55, 0xAA, 0x01, 0, 0, 0, 0, 0, 0, 0x03])
        base = struct.pack(
            "<BHBBHHHBII",
            flash.OTA_CMD_PAGE_BEGIN,
            0x1234,
            0,
            flash.OTA_PHASE_RAM,
            7,
            3,
            12,
            1,
            0x00008000,
            0x00070000,
        )

        reply = flash.OtaReply.parse(base + bitmap)
        self.assertEqual(reply.command, flash.OTA_CMD_PAGE_BEGIN)
        self.assertEqual(reply.sequence, 0x1234)
        self.assertEqual(reply.phase, flash.OTA_PHASE_RAM)
        self.assertEqual(reply.page, 7)
        self.assertEqual(reply.committed_pages, 3)
        self.assertEqual(reply.total_pages, 12)
        self.assertTrue(reply.invalidated)
        self.assertEqual(reply.app_base, 0x00008000)
        self.assertEqual(reply.app_capacity, 0x00070000)
        self.assertEqual(reply.chunk_bitmap, bitmap)
        self.assertEqual(reply.pack(), base + bitmap)

        with self.assertRaises(flash.HidResponseError):
            flash.OtaReply.parse(base)

    def test_page_zero_is_emitted_last_and_chunks_fit_reports(self) -> None:
        payload = bytes((index * 17) & 0xFF for index in range(9000))
        page_data = payload[8192:]

        self.assertEqual(flash.ota_page_order(payload), [1, 2, 0])
        for page, data in ((1, payload[4096:8192]), (2, page_data)):
            with self.subTest(page=page):
                padded = data + b"\xff" * (4096 - len(data))
                begin_body = flash.ota_page_begin_body(page, data)
                self.assertEqual(
                    begin_body,
                    struct.pack("<HH", page, len(data)) + hashlib.sha256(padded).digest(),
                )
                begin_encoded = flash.ota_encode_request(1, flash.OTA_CMD_PAGE_BEGIN, begin_body)
                self.assertEqual(begin_encoded[0], len(begin_encoded) - 1)
                self.assertLessEqual(len(begin_encoded), flash.HID_FEATURE_REPORT_SIZE - 2)

        for chunk_index in range(flash.ota_chunk_count(len(page_data))):
            offset = chunk_index * flash.OTA_CHUNK_DATA_MAX
            chunk = page_data[offset : offset + flash.OTA_CHUNK_DATA_MAX]
            packet = flash.ota_encode_stream_chunk(2, chunk_index, chunk)
            self.assertEqual(len(packet), flash.HID_FEATURE_REPORT_SIZE)
            self.assertEqual(
                struct.unpack_from("<I", packet, 60)[0],
                zlib.crc32(packet[1:60]) & 0xFFFFFFFF,
            )

    def test_usb_transport_name_maps_from_internal_hid_name(self) -> None:
        usb = flash.Device.from_type(flash.TYPE_TRITON_USB, "serial")
        esb = flash.Device.from_type(flash.TYPE_TRITON_ESB, "serial")

        self.assertEqual(usb.transport, "hid")
        self.assertEqual(flash.ota_transport_name(usb), "usb")
        self.assertEqual(flash.ota_transport_name(esb), "esb")

    def test_explicit_usb_selection_uses_device_type_not_internal_transport_name(self) -> None:
        usb = flash.Device.from_type(flash.TYPE_TRITON_USB, "serial", hid_path=b"usb")
        esb = flash.Device.from_type(flash.TYPE_TRITON_ESB, "serial", hid_path=b"esb")

        with mock.patch.object(flash, "enumerate_hid_devices", return_value=[esb, usb]):
            selected = flash.find_ota_device("serial", "usb")

        self.assertIs(selected, usb)

    def test_ambiguous_puck_does_not_arm_a_usb_device(self) -> None:
        pucks = [
            flash.Device.from_type(flash.TYPE_TRITON_ESB, "serial", hid_path=p)
            for p in (b"a", b"b")
        ]
        with (
            mock.patch.object(flash, "enumerate_hid_devices", return_value=pucks),
            mock.patch.object(flash, "open_ota_device") as opened,
            self.assertRaisesRegex(flash.ToolError, "Multiple controllers"),
            flash.select_ota_device("serial", "esb"),
        ):
            self.fail("selected an ambiguous puck")
        opened.assert_not_called()

    def test_missing_usb_fallback_reports_the_requested_esb_transport(self) -> None:
        with (
            mock.patch.object(flash, "enumerate_hid_devices", return_value=[]),
            self.assertRaisesRegex(flash.OtaDeviceNotFound, "over esb$"),
            flash.select_ota_device("serial", "esb"),
        ):
            self.fail("selected an absent puck")

    def test_selected_puck_must_still_have_the_same_controller(self) -> None:
        device = flash.Device.from_type(flash.TYPE_TRITON_ESB, "original", hid_path=b"puck")
        handle = mock.Mock()
        with (
            mock.patch.object(flash, "open_hid_device", return_value=handle),
            mock.patch.object(flash, "read_runtime_serial", return_value="replacement"),
            self.assertRaisesRegex(flash.ToolError, "no longer matches"),
            flash.open_ota_device(device),
        ):
            self.fail("opened a replacement controller")
        handle.close.assert_called_once()

    def test_esb_selection_can_arm_radio_through_usb(self) -> None:
        usb = flash.Device.from_type(flash.TYPE_TRITON_USB, "serial", hid_path=b"usb")
        esb = flash.Device.from_type(flash.TYPE_TRITON_ESB, "serial", hid_path=b"puck")
        application = ota_reply()

        with (
            mock.patch.object(
                flash,
                "find_ota_device",
                side_effect=[flash.OtaDeviceNotFound("radio off"), usb, esb],
            ),
            mock.patch.object(flash, "open_ota_device", return_value=nullcontext(object())),
            mock.patch.object(flash, "ota_hello", return_value=application),
            mock.patch.object(flash, "ota_request") as request,
            flash.select_ota_device("serial", "esb") as selected,
        ):
            self.assertIs(selected, esb)
        self.assertEqual(request.call_args.args[2], flash.OTA_CMD_ESB_ARM)

    def test_esb_arm_is_released_on_lost_ack_or_canceled_authorization(self) -> None:
        usb = flash.Device.from_type(flash.TYPE_TRITON_USB, "serial", hid_path=b"usb")
        esb = flash.Device.from_type(flash.TYPE_TRITON_ESB, "serial", hid_path=b"puck")
        for failure in (flash.ToolError("lost ARM reply"), KeyboardInterrupt()):
            with (
                self.subTest(failure=type(failure).__name__),
                mock.patch.object(
                    flash, "find_ota_device", side_effect=[flash.OtaDeviceNotFound(), usb, esb]
                ),
                mock.patch.object(flash, "open_ota_device", return_value=nullcontext(object())),
                mock.patch.object(flash, "ota_hello", return_value=ota_reply()),
                mock.patch.object(
                    flash,
                    "ota_request",
                    side_effect=[
                        failure if isinstance(failure, flash.ToolError) else ota_reply(),
                        ota_reply(),
                    ],
                ) as request,
                self.assertRaises(type(failure)),
                flash.select_ota_device("serial", "esb"),
            ):
                raise failure
            self.assertEqual(
                [c.args[2] for c in request.call_args_list],
                [flash.OTA_CMD_ESB_ARM, flash.OTA_CMD_ESB_DISARM],
            )

    def test_esb_discovery_timeout_disarms_the_original_usb_handle(self) -> None:
        usb = flash.Device.from_type(flash.TYPE_TRITON_USB, "serial", hid_path=b"usb")
        handle = object()
        token = struct.pack("<I", flash.OTA_ENTER_TOKEN)
        with (
            mock.patch.object(
                flash, "find_ota_device", side_effect=[flash.OtaDeviceNotFound(), usb]
            ),
            mock.patch.object(flash, "open_ota_device", return_value=nullcontext(handle)),
            mock.patch.object(flash, "ota_hello", return_value=ota_reply()),
            mock.patch.object(flash, "ota_request") as request,
            mock.patch.object(flash, "OTA_ESB_ARM_TIMEOUT_SECONDS", 0),
            self.assertRaisesRegex(flash.ToolError, "did not appear over ESB"),
            flash.select_ota_device("serial", "esb"),
        ):
            self.fail("selected an absent puck")
        self.assertEqual(
            request.call_args_list,
            [
                mock.call(handle, 2, flash.OTA_CMD_ESB_ARM, token),
                mock.call(handle, 4, flash.OTA_CMD_ESB_DISARM, token),
            ],
        )

    def test_reboot_accepts_same_controller_on_the_other_transport(self) -> None:
        for outgoing, returning, type_id in (
            ("esb", "usb", flash.TYPE_TRITON_USB),
            ("usb", "esb", flash.TYPE_TRITON_ESB),
        ):
            device = flash.Device.from_type(type_id, "serial", hid_path=b"device")
            with (
                self.subTest(outgoing=outgoing),
                mock.patch.object(
                    flash, "find_ota_device", side_effect=[flash.OtaDeviceNotFound(), device]
                ) as find,
                mock.patch.object(flash, "open_ota_device", return_value=nullcontext(object())),
                mock.patch.object(flash, "ota_hello", return_value=ota_reply()),
            ):
                self.assertEqual(flash.ota_wait_for_application("serial", outgoing), returning)
                self.assertEqual(
                    find.call_args_list,
                    [
                        mock.call("serial", outgoing, verbose=False),
                        mock.call("serial", returning, verbose=False),
                    ],
                )

    def test_request_has_explicit_record_length(self) -> None:
        response = ota_reply(sequence=7, phase=flash.OTA_PHASE_RAM).pack()

        with mock.patch.object(flash, "hid_exchange", return_value=response) as exchange:
            flash.ota_hello(object(), 7)

        encoded = exchange.call_args.args[3]
        self.assertEqual(
            encoded,
            bytes([7, flash.OTA_CMD_HELLO, 7, 0]) + struct.pack("<I", flash.OTA_PROTOCOL_VERSION),
        )

    def test_lost_commit_reply_retries_the_same_record_after_sequence_wrap(self) -> None:
        payload = ota_reply(
            command=flash.OTA_CMD_PAGE_COMMIT,
            sequence=0,
            phase=flash.OTA_PHASE_RAM,
            page=0xFFFF,
            committed_pages=1,
            total_pages=2,
            invalidated=True,
        ).pack()
        with (
            mock.patch.object(
                flash, "hid_exchange", side_effect=[flash.ToolError("timeout"), payload]
            ) as exchange,
            mock.patch.object(flash.time, "sleep"),
        ):
            reply = flash.ota_request(object(), 0x10000, flash.OTA_CMD_PAGE_COMMIT, b"\x01\x00")
        self.assertEqual(reply.committed_pages, 1)
        self.assertEqual(exchange.call_args_list[0], exchange.call_args_list[1])

    def test_activate_tolerates_the_intentional_reset_disconnect(self) -> None:
        with (
            mock.patch.object(
                flash, "hid_exchange", side_effect=flash.ToolError("disconnected")
            ) as exchange,
            mock.patch.object(flash.time, "sleep"),
        ):
            flash.ota_reset_runtime(object(), 9, flash.OTA_CMD_ACTIVATE)

        encoded = exchange.call_args_list[0].args[3]
        self.assertEqual(encoded[1], flash.OTA_CMD_ACTIVATE)
        self.assertEqual(struct.unpack_from("<H", encoded, 2)[0], 9)

    def test_reset_resynchronizes_and_retries_on_the_live_handle(self) -> None:
        for command, phase in (
            (flash.OTA_CMD_ACTIVATE, flash.OTA_PHASE_READY),
            (flash.OTA_CMD_EXIT, flash.OTA_PHASE_RAM),
        ):
            handle = object()
            with (
                self.subTest(command=command),
                mock.patch.object(flash, "ota_send_transition") as transition,
                mock.patch.object(
                    flash, "ota_hello", side_effect=[ota_reply(phase=phase), ota_reply()]
                ) as hello,
            ):
                flash.ota_reset_runtime(handle, 0xFFFF, command)
            self.assertEqual(
                transition.call_args_list,
                [mock.call(handle, 0xFFFF, command), mock.call(handle, 0x10001, command)],
            )
            self.assertEqual([c.args[1] for c in hello.call_args_list], [0x10000, 0x10002])

    def test_probe_checks_ram_after_an_unacknowledged_enter(self) -> None:
        handle = object()
        device = flash.Device.from_type(flash.TYPE_TRITON_USB, "serial", hid_path=b"usb")
        args = argparse.Namespace(
            serial="serial", transport="usb", verbose=False, requests=1, interval=0
        )
        with (
            mock.patch.object(flash, "select_ota_device", return_value=nullcontext(device)),
            mock.patch.object(flash, "open_ota_device", return_value=nullcontext(handle)),
            mock.patch.object(flash, "ota_request", return_value=ota_reply()),
            mock.patch.object(flash, "hid_exchange", side_effect=flash.ToolError("lost status")),
            mock.patch.object(flash, "ota_wait_for_ram") as wait_for_ram,
            mock.patch.object(flash, "ota_exit_if_untouched") as exit_runtime,
            mock.patch.object(flash, "ota_wait_for_application", return_value="usb"),
            mock.patch.object(flash, "out"),
        ):
            self.assertEqual(flash.cmd_ota_probe(args), 0)

        wait_for_ram.assert_called_once_with(handle, 5)
        exit_runtime.assert_called_once_with(handle, 6)

    def test_lost_probe_hello_resynchronizes_before_exit(self) -> None:
        handle = object()
        device = flash.Device.from_type(flash.TYPE_TRITON_USB, "serial", hid_path=b"usb")
        args = argparse.Namespace(
            serial="serial", transport="usb", verbose=False, requests=2, interval=0
        )
        with (
            mock.patch.object(flash, "select_ota_device", return_value=nullcontext(device)),
            mock.patch.object(flash, "open_ota_device", return_value=nullcontext(handle)),
            mock.patch.object(flash, "ota_start_handoff", return_value=4),
            mock.patch.object(
                flash, "ota_wait_for_ram", return_value=ota_reply(phase=flash.OTA_PHASE_RAM)
            ),
            mock.patch.object(
                flash,
                "ota_hello",
                side_effect=[
                    flash.ToolError("lost probe"),
                    ota_reply(phase=flash.OTA_PHASE_RAM),
                    ota_reply(),
                ],
            ) as hello,
            mock.patch.object(flash, "ota_send_transition") as transition,
            self.assertRaisesRegex(flash.ToolError, "lost probe"),
        ):
            flash.cmd_ota_probe(args)
        self.assertEqual([c.args[1] for c in hello.call_args_list], [6, 7, 9])
        transition.assert_called_once_with(handle, 8, flash.OTA_CMD_EXIT)

    def test_update_exits_an_untouched_runtime_after_layout_mismatch(self) -> None:
        handle = object()
        device = flash.Device.from_type(flash.TYPE_TRITON_USB, "serial", hid_path=b"usb")
        runtime = ota_reply(phase=flash.OTA_PHASE_RAM, app_base=0)
        args = argparse.Namespace(serial="serial", transport="usb", verbose=False, firmware="a.fw")
        with (
            mock.patch.object(flash, "select_ota_device", return_value=nullcontext(device)),
            mock.patch.object(flash, "open_ota_device", return_value=nullcontext(handle)),
            mock.patch.object(flash, "ota_hello", side_effect=[ota_reply(), runtime]),
            mock.patch.object(
                flash, "load_ota_image", return_value=mock.Mock(fw_class="ibex", payload=bytes(8))
            ),
            mock.patch.object(flash, "ota_start_handoff", return_value=4),
            mock.patch.object(flash, "ota_wait_for_ram", return_value=runtime),
            mock.patch.object(flash, "ota_reset_runtime") as exit_runtime,
            self.assertRaisesRegex(flash.ToolError, "layout changed"),
        ):
            flash.cmd_ota(args)
        exit_runtime.assert_called_once_with(handle, 6, flash.OTA_CMD_EXIT)

    def test_cleanup_checks_invalidation_after_an_unacknowledged_commit(self) -> None:
        with (
            mock.patch.object(
                flash,
                "ota_hello",
                return_value=ota_reply(invalidated=True, phase=flash.OTA_PHASE_RECEIVING),
            ),
            mock.patch.object(flash, "ota_reset_runtime") as exit_runtime,
        ):
            flash.ota_exit_if_untouched(object(), 23)
        exit_runtime.assert_not_called()

    def test_wait_for_ram_reports_an_application_phase_timeout(self) -> None:
        reply = ota_reply(sequence=4)

        with (
            mock.patch.object(flash, "ota_hello", return_value=reply),
            mock.patch.object(flash, "OTA_HANDOFF_TIMEOUT_SECONDS", 0.01),
            mock.patch.object(flash.time, "sleep"),
            self.assertRaisesRegex(flash.ToolError, "reply phase 1"),
        ):
            flash.ota_wait_for_ram(object(), 4)

    def test_wait_for_ram_preserves_the_first_device_error(self) -> None:
        payload = ota_reply(sequence=4, status=5, page=0xFFFF).pack()
        with (
            mock.patch.object(
                flash, "hid_exchange", side_effect=[flash.ToolError("busy"), payload]
            ),
            mock.patch.object(flash.time, "sleep"),
            self.assertRaisesRegex(flash.OtaStatusError, "bad transport"),
        ):
            flash.ota_wait_for_ram(object(), 4)

    def test_missing_enter_is_replayed_only_while_the_application_answers(self) -> None:
        handle = object()
        for phase in (flash.OTA_PHASE_APPLICATION, flash.OTA_PHASE_RAM):
            with (
                self.subTest(phase=phase),
                mock.patch.object(flash, "OTA_HANDOFF_RETRY_SECONDS", 0),
                mock.patch.object(flash.time, "sleep"),
                mock.patch.object(flash, "ota_send_transition") as enter,
                mock.patch.object(
                    flash,
                    "ota_hello",
                    side_effect=[
                        ota_reply(),
                        ota_reply(phase=phase),
                        ota_reply(phase=flash.OTA_PHASE_RAM),
                    ],
                ) as hello,
            ):
                reply = flash.ota_wait_for_ram(handle, 5)
            self.assertEqual(reply.phase, flash.OTA_PHASE_RAM)
            self.assertEqual([c.args[1] for c in hello.call_args_list], [5, 3, 5])
            if phase == flash.OTA_PHASE_APPLICATION:
                enter.assert_called_once_with(handle, 4, flash.OTA_CMD_ENTER)
            else:
                enter.assert_not_called()

    def test_payload_vectors_are_validated_before_handoff(self) -> None:
        valid = struct.pack("<II", 0x2001FFF0, 0x00008009) + bytes(8)

        flash.validate_vectors(valid, 0x00008000, 0x00070000)

        with self.assertRaisesRegex(ValueError, "initial SP"):
            flash.validate_vectors(
                struct.pack("<II", 0x10000000, 0x00008009), 0x00008000, 0x00070000
            )
        with self.assertRaisesRegex(ValueError, "reset vector"):
            flash.validate_vectors(
                struct.pack("<II", 0x2001FFF0, 0x00009001), 0x00008000, 0x00070000
            )

    def test_microbit_uses_valve_container_with_zero_based_payload(self) -> None:
        payload = struct.pack("<II", 0x2001A000, 0x00000009) + flash.OTA_IMAGE_MARKER.ljust(
            16, b"\0"
        )

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "microbit.fw"
            path.write_bytes(firmware_container("microbit", payload))

            image = flash.load_ota_image(path)

        self.assertEqual(image.payload, payload)

    def test_diagnostic_firmware_is_rejected_before_device_discovery(self) -> None:
        payload = struct.pack("<II", 0x2001A000, 0x8009) + bytes(32)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "IBEX_CUSTOM.fw"
            path.write_bytes(firmware_container("ibex", payload))
            with (
                mock.patch.object(flash, "select_ota_device") as select,
                self.assertRaisesRegex(flash.ToolError, "declare OTA v1"),
            ):
                flash.cmd_ota(argparse.Namespace(firmware=str(path)))
            select.assert_not_called()

    def test_payload_linked_for_other_target_is_rejected(self) -> None:
        # A real reset vector can fall inside both boards' application ranges.
        payload = (
            struct.pack("<II", 0x2001A000, 0x10001)
            + bytes(0x10000)
            + flash.OTA_IMAGE_MARKER.ljust(16, b"\0")
        )
        ibex = ota_reply()
        microbit = ota_reply(app_base=0, app_capacity=0x7A000)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "image.fw"
            for fw_class, target in (("microbit", ibex), ("ibex", microbit)):
                path.write_bytes(firmware_container(fw_class, payload))
                device = flash.Device.from_type(flash.TYPE_TRITON_USB, "serial", hid_path=b"usb")
                args = argparse.Namespace(
                    firmware=str(path), serial="serial", transport="usb", verbose=False
                )
                with (
                    self.subTest(fw_class=fw_class),
                    mock.patch.object(flash, "select_ota_device", return_value=nullcontext(device)),
                    mock.patch.object(flash, "open_ota_device", return_value=nullcontext(object())),
                    mock.patch.object(flash, "ota_hello", return_value=target),
                    mock.patch.object(flash, "ota_start_handoff") as enter,
                    self.assertRaisesRegex(flash.ToolError, "class"),
                ):
                    flash.cmd_ota(args)
                enter.assert_not_called()

    def test_unknown_target_range_is_rejected(self) -> None:
        with self.assertRaisesRegex(flash.ToolError, "invalid OTA flash range"):
            flash.ota_target(ota_reply(app_base=0x00001000))

    def test_usb_handoff_enters_without_a_button_prompt_or_wait(self) -> None:
        handle = object()
        prepared = ota_reply(command=flash.OTA_CMD_PREPARE, sequence=2)
        accepted = ota_reply(command=flash.OTA_CMD_AUTHORIZE, sequence=3)
        with (
            mock.patch.object(flash, "ota_request", side_effect=[prepared, accepted]) as request,
            mock.patch.object(flash, "hid_exchange") as exchange,
            mock.patch.object(flash, "out") as prompt,
            mock.patch.object(flash.time, "sleep") as sleep,
        ):
            sequence = flash.ota_start_handoff(handle, 4096, 0x12345678, "usb", hello=ota_reply())

        self.assertEqual(
            [call.args[2] for call in request.call_args_list],
            [flash.OTA_CMD_PREPARE, flash.OTA_CMD_AUTHORIZE],
        )
        self.assertEqual(request.call_args.kwargs["accepted_statuses"], (0,))
        self.assertEqual(sequence, 4)
        exchange.assert_called_once_with(
            handle,
            0x01,
            flash.OTA_FEATURE_OPCODE,
            flash.ota_encode_request(
                4, flash.OTA_CMD_ENTER, struct.pack("<I", flash.OTA_ENTER_TOKEN)
            ),
            expect_response=False,
            allow_disconnect=True,
        )
        prompt.assert_not_called()
        sleep.assert_not_called()

    def test_esb_handoff_waits_for_physical_authorization(self) -> None:
        denied = ota_reply(
            command=flash.OTA_CMD_AUTHORIZE,
            sequence=3,
            status=flash.OTA_STATUS_NOT_AUTHORIZED,
        )
        accepted = ota_reply(command=flash.OTA_CMD_AUTHORIZE, sequence=4)
        prepared = ota_reply(command=flash.OTA_CMD_PREPARE, sequence=2)

        for board, buttons in (("ibex", "View + Menu"), ("microbit", "A+B")):
            base, capacity = flash.OTA_LAYOUTS[board]
            application = ota_reply(app_base=base, app_capacity=capacity)
            with (
                self.subTest(board=board),
                mock.patch.object(flash, "ota_hello", return_value=application),
                mock.patch.object(
                    flash, "ota_request", side_effect=[prepared, denied, accepted]
                ) as request,
                mock.patch.object(flash, "hid_exchange") as exchange,
                mock.patch.object(flash, "out") as prompt,
                mock.patch.object(flash.time, "sleep") as sleep,
            ):
                sequence = flash.ota_start_handoff(object(), 4096, 0x12345678, "esb")
                self.assertEqual(sequence, 5)
                self.assertEqual(
                    [call.args[1:3] for call in request.call_args_list],
                    [
                        (2, flash.OTA_CMD_PREPARE),
                        (3, flash.OTA_CMD_AUTHORIZE),
                        (4, flash.OTA_CMD_AUTHORIZE),
                    ],
                )
                self.assertEqual(exchange.call_args.args[3][1], flash.OTA_CMD_ENTER)
                prompt.assert_called_once()
                self.assertIn(f"hold {buttons} for two seconds", prompt.call_args.args[0])
                sleep.assert_called_once_with(0.25)

    def test_stream_chunk_encoding(self) -> None:
        tail = bytes(range(1, 9))
        packet = flash.ota_encode_stream_chunk(3, 73, tail)
        self.assertEqual(len(packet), flash.HID_FEATURE_REPORT_SIZE)
        self.assertEqual(
            packet[:4], bytes([flash.OTA_STREAM_REPORT_ID, flash.OTA_FEATURE_OPCODE, 3, 73])
        )
        self.assertEqual(packet[4:12], tail)
        self.assertEqual(packet[12:60], bytes(48))
        self.assertEqual(
            struct.unpack_from("<I", packet, 60)[0],
            zlib.crc32(packet[1:60]) & 0xFFFFFFFF,
        )

    def test_send_page_skips_unchanged_page_without_transferring_chunks(self) -> None:
        data = bytes(200)  # 4 chunks (56 * 3 + 32)
        all_present = bytes([0x0F]) + bytes(flash.OTA_CHUNK_BITMAP_BYTES - 1)
        handle = mock.Mock()
        replies = [
            ota_reply(command=flash.OTA_CMD_PAGE_BEGIN, sequence=11, chunk_bitmap=all_present),
            ota_reply(command=flash.OTA_CMD_PAGE_COMMIT, sequence=12),
        ]
        with mock.patch.object(flash, "ota_request", side_effect=replies) as request:
            seq, skipped, interval = flash.ota_send_page(handle, 10, 1, data, 0.0)

        self.assertEqual((seq, skipped, interval), (12, True, 0.0))
        handle.write.assert_not_called()
        self.assertEqual(
            [c.args[2] for c in request.call_args_list],
            [flash.OTA_CMD_PAGE_BEGIN, flash.OTA_CMD_PAGE_COMMIT],
        )

    def test_send_page_retransmits_only_missing_chunks_and_paces_esb(self) -> None:
        data = bytes((i * 7) & 0xFF for i in range(400))  # 8 chunks
        # Chunks 0,1,3,4,6,7 received; chunks 2 and 5 missing -> 0b11011011 = 0xDB
        partial_bitmap = bytes([0xDB]) + bytes(flash.OTA_CHUNK_BITMAP_BYTES - 1)
        handle = mock.Mock()
        handle.write.return_value = flash.HID_FEATURE_REPORT_SIZE
        initial_interval = flash.OTA_ESB_CHUNK_INTERVAL_SECONDS
        replies = [
            ota_reply(command=flash.OTA_CMD_PAGE_BEGIN, sequence=21),
            ota_reply(
                command=flash.OTA_CMD_PAGE_COMMIT,
                sequence=22,
                status=flash.OTA_STATUS_INCOMPLETE,
                chunk_bitmap=partial_bitmap,
            ),
            ota_reply(command=flash.OTA_CMD_PAGE_COMMIT, sequence=23),
        ]
        with (
            mock.patch.object(flash, "ota_request", side_effect=replies),
            mock.patch.object(flash.time, "sleep"),
        ):
            seq, skipped, interval = flash.ota_send_page(handle, 20, 4, data, initial_interval)

        self.assertEqual((seq, skipped), (23, False))
        self.assertEqual(interval, initial_interval + flash.OTA_ESB_CHUNK_BACKOFF_SECONDS)
        sent_chunks = [c.args[0][3] for c in handle.write.call_args_list]
        self.assertEqual(sent_chunks, list(range(8)) + [2, 5])

    def test_uncertain_stream_write_uses_received_bitmap(self) -> None:
        for result, bitmap, retries in ((8, 1, [1, 2]), (OSError("lost ack"), 3, [2])):
            with self.subTest(result=result):
                handle = mock.Mock()
                handle.write.side_effect = [64, result] + [64] * len(retries)
                replies = [
                    ota_reply(),
                    ota_reply(
                        status=flash.OTA_STATUS_INCOMPLETE,
                        chunk_bitmap=bytes([bitmap]) + bytes(flash.OTA_CHUNK_BITMAP_BYTES - 1),
                    ),
                    ota_reply(),
                ]
                with mock.patch.object(flash, "ota_request", side_effect=replies):
                    seq, _, _ = flash.ota_send_page(handle, 10, 2, bytes(120), 0.0)
                self.assertEqual(seq, 13)
                self.assertEqual(
                    [c.args[0][3] for c in handle.write.call_args_list], [0, 1] + retries
                )

    def test_persistent_short_output_writes_exhaust_retry_budget(self) -> None:
        handle = mock.Mock()
        handle.write.return_value = -1
        with (
            mock.patch.object(
                flash,
                "ota_request",
                side_effect=[ota_reply()]
                + [ota_reply(status=flash.OTA_STATUS_INCOMPLETE)] * flash.OTA_PAGE_RETRY_ROUNDS,
            ),
            self.assertRaisesRegex(flash.ToolError, "short write"),
        ):
            flash.ota_send_page(handle, 10, 2, bytes(120), 0.0)
        self.assertEqual(handle.write.call_count, flash.OTA_PAGE_RETRY_ROUNDS)


class DeviceSelectionTests(unittest.TestCase):
    def test_puck_lists_each_live_esb_slot(self) -> None:
        attrs = {"product_id": flash.PID_TRITON_USB, "hw_id": 0x49}
        slots = {
            b"slot0": (None, attrs),
            b"slot1": None,
            b"slot2": ("microbit", attrs),
        }
        entries = [
            {
                "path": path,
                "interface_number": i,
                "release_number": 2,
                "serial_number": "puck",
                "usage_page": 0xFF00,
                "usage": 1,
            }
            for i, path in enumerate(slots, start=2)
        ]
        entries.append({**entries[-1], "usage": 2})
        hid = mock.Mock()
        hid.enumerate.side_effect = lambda vid, pid: entries if pid == flash.PID_PROTEUS_USB else []
        with (
            mock.patch.dict("sys.modules", hid=hid),
            mock.patch.object(flash, "read_hid_string", return_value="puck"),
            mock.patch.object(flash, "read_hid_numeric", return_value={}),
            mock.patch.object(flash, "read_paired_esb_controller", side_effect=slots.__getitem__),
        ):
            devices = flash.enumerate_hid_devices()
        self.assertEqual(
            [(d.serial_number, d.hid_path) for d in devices],
            [("puck", b"slot0"), (None, b"slot0"), ("microbit", b"slot2")],
        )

    def test_esb_slot_retries_missing_serial_after_identification(self) -> None:
        attrs = {"product_id": flash.PID_TRITON_USB}
        for serial in ("ibex", None):
            with (
                self.subTest(serial=serial),
                mock.patch.object(flash, "open_hid_device"),
                mock.patch.object(flash, "read_hid_string", side_effect=[None, serial]),
                mock.patch.object(flash, "read_hid_numeric", return_value=attrs),
            ):
                self.assertEqual(flash.read_paired_esb_controller(b"slot0"), (serial, attrs))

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
            flash, "hid_exchange", side_effect=[b"", b"\x00", b"\x01", flash.ToolError("I/O")]
        ):
            self.assertIsNone(flash.cfw_nvs_read_info(None, 0))
            self.assertIsNone(flash.cfw_nvs_read_info(None, 0))
            for message in ("Malformed", "I/O"):
                with self.assertRaisesRegex(flash.ToolError, message):
                    flash.cfw_nvs_read_info(None, 0)

    def test_zero_valued_setting_has_one_byte(self) -> None:
        with mock.patch.object(flash, "hid_exchange", return_value=b"\x00"):
            self.assertEqual(
                flash.read_feature_setting(None, 0, "user/wireless_transport"), b"\x00"
            )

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
