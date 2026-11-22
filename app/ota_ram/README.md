# In-place firmware updates

The default Ibex and BBC micro:bit v2 builds include a freestanding SRAM updater.
The application waits for settings writers, then transfers control to the updater.
The updater receives firmware from the host while rewriting the single application slot.

| Board | Update transport | Application flash | Preserved settings | Wired recovery |
| --- | --- | --- | --- | --- |
| Ibex | Paired ESB puck, or direct USB when HID is enabled | `0x08000–0x77fff` | CFW NVS at `0x78000–0x7bfff` and stock storage at `0x7d000–0x7ffff` | Valve ISP or SWD |
| BBC micro:bit v2 | Paired ESB puck | `0x00000–0x79fff` | `0x7a000–0x7ffff` | SWD/DAPLink |

## Initial installation

Install an OTA-capable build once through the board's wired flashing path.
For Ibex, use `make app-ibex-flash IBEX_SERIAL=<controller-serial>` from the usual USB runtime application, or `make app-ibex-bl-flash IBEX_BL_PORT=/dev/ttyACM0` from Valve ISP.
For the micro:bit, use `make app-microbit-flash`.
ESB updates require puck firmware `PROTEUS_FW_6A3BFE78` or newer.

## Updates

To build and apply a subsequent update, run the command for your board.

```sh
make app-ibex-ota IBEX_SERIAL=<controller-serial>
make app-microbit-ota MICROBIT_SERIAL=<controller-serial>
```

When updating through a puck, hold View and Menu on Ibex or A and B on the micro:bit for two seconds when prompted. The confirmation prompt expires after 60 seconds.
Ibex shows amber while waiting, green on authorization, and blinks blue as pages commit in the SRAM updater.
The micro:bit matrix shows two points while waiting and a line after authorization that blinks as pages commit.
On battery, Ibex requires at least 3.5 V.

The Make targets prefer direct USB when available. To select a link explicitly, pass `--transport usb` or `--transport esb` to the host tool.

```sh
./flash.py ota --serial <controller-serial> --transport esb \
  --firmware zephyr/build-app-ibex/zephyr/IBEX_CUSTOM_<revision>.fw
```

To exercise the handoff, exchange requests, and verify that the application returns (without writing flash), run the probe. It uses the same handoff mechanisms as a real update.

```sh
./flash.py ota-probe --serial <controller-serial> --transport esb --requests 200
```

## Handoff and transfer

On handoff, normal input stops. Meutral controller, mouse and keyboard reports are sent over HID.
The application waits for active USB transfers, stops peripheral DMA, and detaches direct USB when ESB owns the update. If a DMA
engine fails to stop, the controller reboots the untouched application.
A stackless trampoline copies the updater to `0x2001a000`, installs its vectors and stack, and enters it with interrupts masked. Zephyr can use this memory normally until handoff.

The host checks the artifact's OTA marker, board ID and flash layout before requesting authorization.
Ibex uses Valve's 32-byte firmware container. The micro:bit uses the same layout with the four-byte ID `MBV2`.

The OTA protocol uses HID feature opcode `0xd0` for control commands and 64-byte HID Output report `0x87` for chunk streaming (routed over the HID Interrupt OUT endpoint on direct USB and ESB subtype `0x05` through a puck).
Each feature record contains a length, a command and a 16-bit sequence number; an exact retry of the preceding record returns the cached response.
Each response includes a 10-byte bitmap of chunks received for the active page. The application handles the first exchange.

```text
HELLO → PREPARE(size, crc32) → AUTHORIZE → ENTER
```

The application accepts `AUTHORIZE` immediately over direct USB. Over ESB it reports that confirmation is pending until the user accepts it.

The SRAM updater receives all body pages first, then page zero last.

```text
PAGE_BEGIN(page, length, sha256)
Output 0x87 stream: (0x87, 0xd0, page, chunk, bytes[56], crc32)
PAGE_COMMIT(page)
FINALIZE
ACTIVATE
```

The SHA-256 digest covers the full 4096-byte page, including `0xff` padding after the end of the image. If a body page already matches, the updater marks its chunk bitmap complete so the host skips transferring it. Page zero is always rewritten. Missing streamed chunks cause `PAGE_COMMIT` to return `OTA_STATUS_INCOMPLETE` with the received-chunk bitmap so the host retransmits only the missing chunks.
Each received page must match its digest before erase, and programmed words are read back.
The updater leaves the reset vector erased until the full image passes CRC32. On Ibex it then writes the Valve header at `0x7cfe0`, programming its magic word last.

## Interrupted updates

Before the first erase, the OTA updater can exit to the existing application.
After the first erase, an interrupted update requires wired recovery.
After two minutes without a command, the runtime resets a complete or untouched image, or selects wired recovery for an incomplete image.
