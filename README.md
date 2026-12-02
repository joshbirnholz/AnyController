<p align="center">
  <img src="docs/banner.svg" width="100%" alt="AnyController: Switch Pro and Xbox controllers on PS5, recognized as a real DualSense">
</p>

<p align="center">
  <a href="https://github.com/BallerIsLeet/AnyController/releases/latest"><img src="https://img.shields.io/github/v/release/BallerIsLeet/AnyController" alt="Latest release"></a>
  <a href="https://github.com/BallerIsLeet/AnyController/actions/workflows/build.yml"><img src="https://github.com/BallerIsLeet/AnyController/actions/workflows/build.yml/badge.svg" alt="Build"></a>
  <a href="LICENSE"><img src="https://img.shields.io/github/license/BallerIsLeet/AnyController" alt="License: GPL-3.0"></a>
</p>

Use non-PlayStation controllers on a jailbroken PS5. AnyController is an ELF payload that reads a USB controller and registers it with the PS5 as a **virtual DualSense**, so the whole system sees a normal DualSense. That includes the home screen, the user picker, the PS button menu and every game, with no game patching.

## Supported controllers

| Controller | Connection | Status |
|---|---|---|
| Nintendo Switch Pro Controller (`057e:2009`) | USB cable | Working |
| Nintendo Switch 2 Pro Controller (`057e:2069`) | USB cable | Untested on PS5 |
| Xbox 360 / XInput controllers (`045e:028e`) | USB cable or 2.4GHz dongle | Working |
| GameSir T4 Pro | 2.4GHz dongle (X-input mode) | Working |

Many third-party pads and dongles have an X-input mode that reports as an Xbox 360 controller, so they should work too.

Up to 4 controllers can be connected at once. Each one becomes its own DualSense, so local co-op works alongside a real DualSense.

Tested on PS5 firmware **13.60**.

## Requirements

- A jailbroken PS5 running an ELF loader that accepts payloads on port 9021, such as [elfldr](https://github.com/ps5-payload-dev/elfldr).
- The controller plugged into one of the PS5's USB ports (or its dongle, for wireless pads).

## Download

Get `anycontroller.elf` from the **[latest release](https://github.com/BallerIsLeet/AnyController/releases/latest)**. No toolchain is needed. Each release also has a `SHA256SUMS` file to verify the download, and an `anycontroller.elf.json` for Payload Manager.

## Usage

1. Send the payload to the console with any payload sender, or with the script in this repo:
   ```bash
   python3 send_payload.py <PS5_IP> anycontroller.elf
   ```
   With Payload Manager, copy `anycontroller.elf` and `anycontroller.elf.json` into `/data/pldmgr/payloads/anycontroller/` and launch it from there.
2. A notification says AnyController is running. Plug in the controller. You'll get a "connected as DualSense" notification and the user picker, the same as with a real DualSense.

Sending the payload again replaces the copy that's already running.

## Button mapping

Buttons are mapped **by position**, so the bottom face button is always Cross:

<p align="center">
  <img src="docs/button-mapping.svg" width="100%" alt="Switch Pro B, A, Y, X and Xbox A, B, X, Y map by position to Cross, Circle, Square and Triangle">
</p>

| PS5 | Switch Pro / Switch 2 Pro | Xbox / XInput |
|---|---|---|
| Cross ✕ | B | A |
| Circle ○ | A | B |
| Square □ | Y | X |
| Triangle △ | X | Y |
| L1 / R1 | L / R | LB / RB |
| L2 / R2 | ZL / ZR (digital) | LT / RT (analog) |
| L3 / R3 | Stick clicks (Switch 2 Pro: also GL / GR) | Stick clicks |
| Options | + | Start |
| Create | − | Back |
| Touchpad click | Capture | — |
| PS button | Home | Guide |

The Switch 2 Pro Controller's C button presses the DualSense's mic mute button (that bit is a guess so far).

## Motion controls

Both Switch Pro Controllers pass their gyro and accelerometer to the virtual DualSense, converted to PlayStation's axes and units (angular velocity in rad/s, acceleration in g). AnyController also works out the controller's orientation from them, since nothing else does that for a virtual pad. A controller without motion sensors reports a DualSense lying still.

The gyro's drift is corrected automatically whenever the controller rests still for about a second.

## Building

Requires the PS5 payload SDK from **[ps5-payload-dev/sdk](https://github.com/ps5-payload-dev/sdk)**, v0.45 or newer. Its README covers installation (clang-18 and lld-18 on Linux or WSL).

> The older `john-tornblom/ps5-payload-sdk` repository stopped being updated in 2024. Payloads built with it crash in their startup code under current ELF loaders.

```bash
export PS5_PAYLOAD_SDK=/path/to/installed/sdk
make
make send PS5_HOST=<PS5_IP>
```

On Windows, `build_ps5.sh` runs the same build from WSL.

### Releasing

Every push to `main` is built by the [Build workflow](.github/workflows/build.yml), and the ELF is attached to the run as an artifact. To publish a release, bump the version in [`include/anycontroller.h`](include/anycontroller.h), commit, then push a matching tag:

```bash
git tag v0.1.0
git push origin v0.1.0
```

The [Release workflow](.github/workflows/release.yml) builds the payload and publishes a GitHub release with the ELF, checksums and Payload Manager metadata. It refuses to publish if the tag doesn't match the version in the header.

## How it works

<p align="center">
  <img src="docs/how-it-works.svg" width="100%" alt="Controller, then USB access through ugen, then a driver, then the /dev/hid virtual pad, then the PS5 sees a DualSense">
</p>

- **Virtual DualSense:** `/dev/hid` accepts three ioctls (add device, insert input, delete device) that libScePad uses for virtual pads, and it doesn't check who is calling. A payload can register a pad the kernel treats as a real DualSense. Interface discovered by [FGG-XSense](https://github.com/FGGstore/FGG-XSense). See [`src/vpad.c`](src/vpad.c).
- **USB access:** the PS5 has no `uhid` device. Controllers appear only as FreeBSD `ugen` nodes (`/dev/usb/B.A.E`). AnyController identifies devices by their USB descriptor, detaches Sony's HID driver, claims the interface and reads reports from the interrupt endpoints. See [`src/transport/usb.c`](src/transport/usb.c).
- **Switch Pro Controller:** over USB it drops off the bus every second or so until the host sends the USB handshake and the "no timeout" command. The driver sends the same sequence as Linux's `hid-nintendo`, then enables full 0x30 reports and the motion sensor. See [`src/controllers/switch_pro.c`](src/controllers/switch_pro.c).
- **Switch 2 Pro Controller:** next to its HID interface it has a vendor interface with bulk endpoints that takes commands. It sends no input until the host runs SDL's init sequence over bulk and asks it to start. AnyController reads the stick and gyro calibration from the controller's flash, asks for report `0x05` (which has raw gyro and accelerometer data) and starts input. See [`src/controllers/switch2_pro.c`](src/controllers/switch2_pro.c).
- **Motion:** the virtual pad's report has the orientation quaternion at `0x78`, angular velocity at `0x88` and acceleration at `0x94`, all floats (layout from [ps5-gamepad-bridge](https://github.com/thejswaggart/ps5-gamepad-bridge)). Orientation comes from a Mahony filter over gyro and accelerometer. See [`src/motion.c`](src/motion.c).
- **Xbox 360 / XInput:** standard 20-byte input reports. The driver sends the player-LED command on connect, which also makes multi-mode dongles stay in X-input mode instead of cycling. See [`src/controllers/xbox360.c`](src/controllers/xbox360.c).
- **Brief drops:** if a controller drops off USB, its virtual DualSense is kept for 3 seconds. A quick reconnect then resumes on the same pad, without a disconnect or user re-pick.

### Adding a controller

Each controller type is a `ControllerDriver` (see [`include/controller.h`](include/controller.h)): a VID/PID, an optional `setup` step for handshakes, and a `parse_input` that turns raw reports into a `NormalizedInput`, including motion in PlayStation axes. A driver that takes commands on a second, bulk interface sets `has_bulk_iface` and uses `usb_bulk_write` / `usb_bulk_read`. Register it in [`src/controller.c`](src/controller.c).

Report parsing and the motion filter have host tests that don't need the SDK: `make -C tests`.

## Debugging

AnyController logs to the kernel log. With a klog server running on the console (port 3232), you'll see attach and detach events, every change of the buttons sent to the PS5, per-5-second report counts and any errors:

```
[AnyController] usb 2.2: opened Switch Pro Controller (057e:2009)
[AnyController] slot 0: Switch Pro Controller -> vpad handle=14877453
[AnyController] slot 0: 751 reports/5s, 0 submit failures
```

## Rumble

A game's classic rumble (`scePadSetVibration`, two motors) is read back from the virtual pad with the same `/dev/hid` request Remote Play uses (layout from [ps5-gamepad-bridge](https://github.com/thejswaggart/ps5-gamepad-bridge)), and forwarded to the **Switch 2 Pro Controller** as HD rumble the way SDL drives it. The large motor plays the low band and the small motor the high band, on a square-root curve, since PS5 games often drive the motors at only about 20%. Other controllers don't get rumble yet. DualSense audio haptics aren't in that request, so games that use only haptics won't rumble. The log shows every change the system asks of the pad (`output motors … color … triggers …`).

### Output probe

On firmware 13.60 the probe found nothing else: no `/dev` entry appears for a virtual pad, and `/dev/hid` never has data to read. Games' haptics reach a virtual pad only as the system's two-motor rumble fallback. `make probe` builds `anycontroller-probe.elf`, which also logs any `/dev` entries that appear when a virtual pad is registered, and anything readable on the `/dev/hid` descriptor it was registered on (`probe:` lines). It only observes. The normal payload does the same if `/data/anycontroller.probe` exists.

## Not yet supported

- Bluetooth controllers
- DualSense audio haptics, and rumble on controllers other than the Switch 2 Pro
- The light bar and adaptive triggers
- The touchpad
- Other controller families (Xbox One/Series, DualShock 4, generic HID gamepads)
- The Create and mic mute button bits are unverified

## Credits

- [FGG-XSense](https://github.com/FGGstore/FGG-XSense): discovery of the `/dev/hid` virtual pad interface
- [ps5-payload-dev](https://github.com/ps5-payload-dev): the payload SDK, ELF loader and klog server
- [dekuNukem/Nintendo_Switch_Reverse_Engineering](https://github.com/dekuNukem/Nintendo_Switch_Reverse_Engineering): Switch controller protocol
- Linux `hid-nintendo` and `xpad` drivers: reference handshake sequences
- [SDL](https://github.com/libsdl-org/SDL)'s `SDL_hidapi_switch2.c` and [switchbrew](https://switchbrew.org/wiki/Switch_2:_Pro_Controller): Switch 2 controller USB protocol
- [ps5-gamepad-bridge](https://github.com/thejswaggart/ps5-gamepad-bridge): motion fields of the virtual pad report
- [MissionControl](https://github.com/ndeadly/MissionControl) and [PoorDS4](https://github.com/ItsBlurf/PoorDS4): inspiration

## License

GPL-3.0. See [LICENSE](LICENSE).

Not affiliated with Sony, Nintendo or Microsoft.
