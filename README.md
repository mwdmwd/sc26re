# SC26re

> Reverse engineering tools and experimental firmware reimplementation for the Steam Controller (2026)

This is a work-in-progress firmware reimplementation project for the 2026 Steam Controller, internally referred to as Ibex/Triton.

It is not production firmware yet, and it is not an end-user mod package. But it is already good enough to play some games, despite missing haptics and polished touchpad behavior. For example, I beat *Bowser in the Sky* with this firmware.

This project is unofficial and is not affiliated with, endorsed by, or supported by Valve Corporation.
This repository does not contain Valve firmware images.

## Status

Currently working at least partially:

- direct GPIO and GreenPAK-backed buttons
- analog sticks and triggers
- LSM6DSV16X accelerometer/gyro/quaternion IMU reports
- primary PWM and secondary I2S haptics backends
- Olympus touchpad
- RGBW LED
- USB HID
- BLE HID using Zephyr's Free software Link Layer controller
- ESB (puck) HID
- ESB bonding over BLE/USB
- BLE/ESB/USB personality switching, including with boot chords
- power-button long-hold and sleep mode
- Ibex settings registry (mostly only storage)
- Valve bootloader-compatible packaging and flashing

### TODO

Stock firmware parity target: `IBEX_FW_6A628345.fw`

- [x] Olympus touchpad
  - [ ] Exactly OFW-matching pressure/click/deadzone behavior
  - [x] External power compensation
  - [ ] Update the Olympus touch firmware at startup when needed
  - [ ] Match newer battery-mode electrode scaling
- [x] Analog inputs
  - [ ] Trigger neutral deadzone seems too large
- [x] Buttons
  - [x] GreenPAK buttons
  - [x] Grip sense
  - [x] Independent 16 ms debounce for Ibex GPIO buttons, including B
- [ ] Power
  - [x] Power-button long-hold system-off path
  - [x] Sleep mode
    - [ ] Verify that idle power consumption matches OFW
  - [x] Battery level
  - [x] Charger detection
  - [x] Adjust charger settings based on power source
  - [ ] Match puck-detachment debounce and wireless shutdown/wake transitions
- [ ] LEDs
  - [x] RGBW LED
  - [ ] Identify and implement the new setting 38 LED behavior
  - [ ] IR LED
- [x] Ibex settings registry
  - [x] IMU bias-use and gyro calibration threshold settings (IDs 84 and 85)
  - [ ] Identify setting 83's behavior
  - [ ] Expand firmware consumers beyond IMU paths
- [x] ESB
  - [x] ESB bonding over BLE
  - [x] ESB bonding over USB
  - [x] Expose ESB bonds over HID commands
  - [ ] Verify the newer bond-slot selection and reconnect transitions
- [x] BLE
  - [ ] After startup/reconnect, Steam sometimes ignores input until the Steam button is pressed
- [x] Personality switching (BLE, ESB, USB)
  - [x] Over UART
  - [x] Over BLE, mainly for ESB bonding
  - [x] With R1+A / R1+B boot chords
    - [x] Second ESB bond with L1+A
- [x] Haptics
- [ ] Freefall detection
  - [ ] Wilhelm scream
  - [ ] Meow sound
- [x] Puck / Proteus / Nereid
  - [x] Puck detection/wired communication
  - [ ] Puck firmware reimplementation

## Repository layout

- [`app/`](app/) - Zephyr application, out-of-tree Ibex board support, drivers, and the main firmware.
- `flash.py`, `fwtool.py` - host tools.
- `bootstub/` - experiment for jumping into the original Ibex_FW payload on a BBC micro:bit v2, which has the same SoC. This is not part of the normal custom firmware boot path.

## Bootloader entry chord

To keep the controller in Valve's resident bootloader instead of starting the application, hold:

```text
View + Menu + A
```

then press Steam to power on the controller.

Steam is just the power button in this sequence. The chord checked by the boot path is View + Menu + A.

## Building

The app README has more detailed build instructions. The minimal command is:

```sh
make app-ibex
```

There is also a BBC micro:bit v2 target, useful as a development stand-in:

```sh
make app-microbit
```

Read [`app/README.md`](app/README.md) before flashing anything. In particular, read the notes about the Valve bootloader layout, settings storage, and what survives a firmware update.

## Flashing

For a controller already in Valve ISP bootloader mode:

```sh
make app-ibex-bl-flash IBEX_BL_PORT=/dev/ttyACM0
```

For an initial flash from the USB HID runtime, the helper can request ISP mode and match the resulting bootloader, all by serial:

```sh
make app-ibex-flash IBEX_SERIAL=<controller serial>
```

Once the custom firmware is installed, Ibex can be updated over USB HID or ESB (puck) preserving the CFW NVS.
Only ESB is supported on the micro:bit.
ESB updates require puck firmware `PROTEUS_FW_6A3BFE78` or newer.
To allow a wireless update, hold View and Menu on Ibex or A and B on the micro:bit for two seconds when prompted.

```sh
make app-ibex-ota IBEX_SERIAL=<controller-serial>
make app-microbit-ota MICROBIT_SERIAL=<controller-serial>
```

Power loss during a wireless update can require wired recovery.
For bootstrap, probing and recovery, see the [SRAM updater guide](app/ota_ram/README.md).

The HID feature channel and the `power reboot_isp` shell command can also return Ibex to the bootloader.

## Safety, warranty, etc.

Flashing this can temporarily or permanently break your controller if the assumptions are wrong, the build is wrong, your local changes are wrong, or something else is wrong. You should be comfortable with SWD, serial logs, and recovering an nRF52 board before using this on hardware you care about, especially since these controllers are so hard to get hold of.

This software comes with no warranty, express or implied, not even MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. Use at your own risk. You are solely responsible for any damage to your hardware, software, or data.

> [!CAUTION]
> **Do not flash this if this is your only controller and you are not prepared to recover it with SWD!**

The custom firmware is laid out to avoid writing the stock firmware storage area (which has some annoying consequences for firmware updating), but that is not foolproof. If you modify it, do not carelessly use flash writing functions, and think twice before changing the flash layouts.

## Firmware baseline

Custom firmware builds use upstream Zephyr 4.4.1 and its Free software Bluetooth controller. It does not use NCS, MPSL, or any nonfree Nordic libraries.

## License

This program is free software: you can redistribute it and/or modify it under the terms of the GNU Affero General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.

This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU Affero General Public License for more details.

You should have received a copy of the GNU Affero General Public License along with this program. If not, see https://www.gnu.org/licenses/.

Files under [app/src/sdl/](app/src/sdl/) are derived from SDL and retain SDL’s zlib-style license; see [app/src/sdl/LICENSE.txt](app/src/sdl/LICENSE.txt).

See [LICENSE](LICENSE) for details.
