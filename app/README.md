<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->

# SC26re firmware application

This directory contains the Zephyr application, out-of-tree Ibex board support, drivers, &c.

The primary target is `steam_controller_ibex/nrf52833`. There is also a `bbc_microbit_v2` target for experimentation. Support for other nRF528xx boards could easily be added in principle.

## Targets

### `steam_controller_ibex/nrf52833`

Out-of-tree board for the controller board.

- nRF52833 QIAA, 512 KiB flash, 128 KiB RAM
- direct GPIO buttons for A, B, Steam, View, and Menu
- SLG4L48185 GreenPAK-backed digital inputs for the rest
- LSM6DSV16X IMU
- Olympus touchpad devices
- six-channel SAADC scan for sticks and triggers
- RGBW LED on PWM1
- Valve bootloader-compatible flash layout

#### Bootloader entry chord

To stay in Valve's resident bootloader instead of loading the application, hold:

```
View + Menu + A
```

then press Steam to power the controller on.

### `bbc_microbit_v2`

Development target using Zephyr's in-tree BBC micro:bit v2 board, plus a small app overlay. It is useful for exercising the ESB/Bluetooth HID, shell (though over direct UART instead of CDC-ACM) etc without involving Ibex hardware.

The micro:bit serial is `FMBIT` followed by eight hex digits derived from the chip ID.
The PCB serial uses `MXAMB` with the same suffix.

## Building

The repository uses upstream Zephyr 4.4.1. If you don't have a
compatible version of the Zephyr SDK installed (discoverable by
CMake), it will be downloaded automatically under `sdk/`.

If no usable installed SDK is found, Make downloads SDK `1.0.1`
into `sdk/`, so no separate SDK installation is required on Linux x86-64.
Other hosts need a compatible installed SDK.
To install the SDK before building:

```sh
make zephyr-sdk-arm-install
```

To select an SDK explicitly, set Zephyr's standard `ZEPHYR_SDK_INSTALL_DIR`
environment variable or pass `ZEPHYR_SDK_DIR` to Make. `ZEPHYR_SDK_DIR` takes
precedence if both are set. Either may name an SDK directory or a directory
containing multiple SDKs:

```sh
make app-ibex ZEPHYR_SDK_DIR=/opt/zephyr-sdk-1.0.1
# Alternatively:
ZEPHYR_SDK_INSTALL_DIR=/opt/zephyr-sdk-1.0.1 make app-ibex
```

Build the micro:bit target:

```sh
make app-microbit
```

Build the Ibex target:

```sh
make app-ibex
```

`make app-ibex` also reads `ibex.local.conf` at the repository root.
For example, `CONFIG_IBEX_STICK_MARGIN_PERCENT=3` in that file makes 3% the fallback even after the controller's CFW settings are erased.

Both builds produce board-specific `.fw` containers for the OTA updater.
Ibex links at `0x08000` and also supports the Valve bootloader.
The micro:bit links at `0x00000` and also produces a `.hex` for SWD/DAPLink.

Direct `west` builds are also possible:

```sh
cd zephyr
ZEPHYR_SDK_INSTALL_DIR=../sdk/zephyr-sdk-1.0.1 \
  west build -p auto -b bbc_microbit_v2 ../app \
  -d build-app-microbit -- \
  -DEXTRA_CONF_FILE="ble.conf;esb.conf;ota.conf"

ZEPHYR_SDK_INSTALL_DIR=../sdk/zephyr-sdk-1.0.1 \
  west build -p auto -b steam_controller_ibex/nrf52833 \
  ../app -d build-app-ibex -- -DBOARD_ROOT=../app \
  -DEXTRA_CONF_FILE="ble.conf;esb.conf;ota.conf"
```

## Flashing Ibex

For a controller already in Valve ISP bootloader mode:

```sh
make app-ibex-bl-flash IBEX_BL_PORT=/dev/ttyACM0
```

For an initial flash with bootloader entry triggered over USB HID reports:

```sh
make app-ibex-flash IBEX_SERIAL=<controller serial>
```

The flasher requests ISP mode from the running firmware, waits for the bootloader serial device, matches it by serial, sends the package, and reboots.

Once the custom firmware is running, the Ibex USB runtime exposes a composite device with:

- CDC ACM shell
- normal Valve Triton HID interface (`28de:1302`)

To return to ISP mode from CFW, either use the HID helper path or run:

```text
power reboot_isp
```

from the shell.

`flash.py update` can preserve the CFW settings partition during normal CFW-to-CFW updates by saving the raw Zephyr NVS area before entering the bootloader and restoring it afterward. Starting from the bootloader directly cannot do that.

### OTA updates

Ibex can install firmware updates over USB HID or a paired ESB puck.
When updating wirelessly, release both buttons, then hold View + Menu on Ibex or A+B on the micro:bit for two seconds.
The benefit of using the OTA updater instead of the official bootloader even over USB is that it leaves the CFW settings partition intact.

## Flash layout

### Ibex

Valve's bootloader at:

```text
0x00000-0x07fff
```

The custom application starts at:

```text
0x08000
```

The CFW settings partition currently lives near the top of the application area:

```text
0x78000-0x7bfff
```

The bootloader package header page is reserved around:

```text
0x7cfe0
```

The stock firmware storage area is left alone:

```text
0x7d000-0x7ffff
```

The CFW accesses the stock firmware storage only through a dedicated read-only parser when importing factory calibration. It does not mount that partition through Zephyr's repair-capable NVS implementation. The current layout is chosen so switching firmware preserves the original firmware's state.

Valve's bootloader erases `0x08000-0x7cfff` at the start of an update, which covers the CFW settings storage at `0x78000-0x7bfff`. So OFW storage should survive CFW/OFW switches, while preserving CFW settings requires support from the host `flash.py` tool, or using the OTA updater instead.

### BBC micro:bit v2

The application occupies `0x00000-0x79fff`, and its settings partition occupies `0x7a000-0x7ffff`.
The micro:bit `.fw` uses a 32-byte transfer header with a micro:bit board ID.
For initial installation and recovery, use the ordinary `.hex` and SWD/DAPLink.

## Shell

The `steamctl` shell is available over:

- the micro:bit's usual UART, on the micro:bit target
- USB CDC ACM, on Ibex

Useful commands:

```text
status
power reboot
power reboot_isp
radio ble
radio esb
radio esb_bond <slot:0|1> <proteus_uuid> <ibex_uuid> [serial]
```

`reboot_isp` is Ibex-only. It writes the flag words used by Valve's ISP reboot path and then performs a reboot.

On Ibex, `settings stick_margin` shows the active stick outer margin and the build default.
`settings stick_margin <0..99>` saves a percentage for both sticks.
`settings stick_margin default` clears the override and restores the build default.

The Ibex FSC board carries a Cirque Olympus (Gen6, QFN64). U1 is marked
`6G10A3`. In normal touch mode, `olympus reg mdb 0x4100040c 4` returned
`04 01 ff ff` on Ibex, confirming revision 1p3 and the QFN64 package.
[FSC board photo](https://guide-images.cdn.ifixit.com/igi/MilU1lMAGMHvhEer.full) · [Cirque Gen6 F2 specification, §§4.3 and 5.3](https://www.dropbox.com/s/eo00h8br29hmkur/IC-DS-220825%20Gen6%20F2%20Spec.pdf?dl=0)

`olympus descriptor` prints the HID descriptor. `mdb`, `mdh`,
and `mdw` display bytes, little-endian halfwords, and little-endian words; the count
defaults to one and is measured in those units. Addresses select CPU memory:

```text
olympus mdb 0x21820 32
olympus mdh 0x21820 8
olympus mdw 0x21820 8
olympus dump 0x20000 0x20000
```

`dump` takes a byte length and sends a binary file through ZMODEM. Start your
terminal's ZMODEM receive action (for example, Ctrl-A R in minicom, then choose
ZMODEM). The last example produces `olympus-00020000-00020000.bin`. Ctrl-C cancels the
transfer. This command is enabled by `CONFIG_IBEX_SHELL_ZMODEM` on Ibex.

Use the same commands under `olympus reg` to access the CustomMeas virtual register map.
For example, to inspect or download SystemInfo:

```text
olympus reg mdb 0x20000808 29
olympus reg dump 0x20000808 29
```

On Ibex, `olympus loader` enters the Olympus bootloader from the running USB shell.
Entry takes five seconds and pauses GreenPAK button polling. Olympus stays
in the loader with touch input suspended. Repeating the command reads the live
loader identity (`0488:d0c1`).

`olympus reset` resets just the touch controller and prints the HID identity it
finds. When the CustomMeas application starts (`0488:1015`), the driver reapplies
its configuration and resumes touch measurements. The Ibex USB shell stays connected.

## Radio

The firmware includes BLE, ESB, and USB support. Bluetooth uses Zephyr's Host and Free `BT_LL_SW_SPLIT` controller. ESB uses a direct nRF RADIO backend. The build does not include NCS, MPSL, the SoftDevice Controller, nrfxlib, or any nonfree Nordic libraries.

BLE and ESB share the radio, so only one radio personality runs per boot. Use the `radio` commands or the boot chords to select one, changing the radio personality reboots the controller. If coexistence is needed in the future, it will be added without MPSL, how hard could it be?

BLE reconnects are restricted to bonded hosts. To pair a new host, hold A+B while powering on in BLE mode. This opens a 30-second pairing window. From another saved personality, hold RB+A+B while powering on to select BLE and open enrollment in one step. Without the pairing chord, a bonded controller advertises to its known hosts. An unbonded controller stays idle.

## Power

The current firmware has a power-button long-hold system-off path and sleep mode.
Battery level, charger detection, charging behavior, and OFW-matching idle current still need verification.

## Haptics

The micro:bit target has a tiny PWM piezo beep for button-press feedback. The Ibex target has its primary touchpad PWM and secondary GRI-v3 I2S actuator paths enabled.

The Ibex haptics master volume can be inspected or changed at runtime from the shell. It applies
to both the primary touchpad actuators and secondary PCM streaming channels:

```text
haptics volume
haptics volume -24
haptics click primary
```

The gain range is -24 dB through +6 dB, with -3 dB as the reset default. The setting is also
available as Ibex runtime setting 76 (`haptic_master_gain_db`).
