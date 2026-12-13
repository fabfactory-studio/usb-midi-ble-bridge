# USB-MIDI to BLE-MIDI bridge

Turn a **LilyGO T-Display S3** into a two-way bridge between any **USB-MIDI keyboard or piano** and any
**Bluetooth LE MIDI** device (synths, pedals, iPad/phone apps, the M-VAVE FM-1, ...).

The board is a USB host for the keyboard and a BLE-MIDI central for the receiving device, just like a
phone would be. Status is shown on the built-in screen.

## Install (no tools needed)

1. Open the web installer: **https://fabfactory-studio.github.io/usb-midi-ble-bridge/**
   (Chrome or Edge on a desktop computer).
2. Plug the T-Display S3 into your computer with a data USB-C cable.
3. Click **Install firmware**, pick **USB JTAG/serial debug unit (COMx)** or **USB Serial Device (COMx)** in the port window, then wait ~30 s.

If it does not start: hold **BOOT**, tap **RST**, release **BOOT**, then try again.

## What you need

- LilyGO T-Display S3 (ESP32-S3, 16 MB flash)
- A USB-C OTG adapter or USB-C hub to plug in the keyboard
- A battery or power bank (the USB-C port is used by the keyboard, so power the board some other way, e.g. its battery connector, or a powered hub)
- A BLE-MIDI device that is not already connected to a phone or tablet

## Use

- Power on the BLE-MIDI device, then the bridge. It scans for ~4 s, connects, and remembers the device.
- **BLE device -> piano:** notes the BLE device sends (for example the FM-1's own keys) are also played on the piano, on MIDI channel 1. It is **off by default**. This needs a piano with a USB-MIDI OUT endpoint (most have one). **BOOT + KEY together for ~1 s** turns it on or off; the screen shows `<- BLE ON` / `<- BLE off`. If you hear doubled notes, turn it off.
- **BOOT** button: short press = next MIDI channel (1-16). Hold 1 s = demo song on/off.
- **KEY** button: master volume (CC7 on all 16 channels). Hold to ramp; each new press reverses direction. The level is saved and re-sent on every connect.
- If the device sends notes back (some devices do when you play on them), the bridge follows the channel they use.

### Two modes

| Mode | When | USB-C |
| --- | --- | --- |
| **PC mode** | Plugged into a computer at power-up (detected automatically, or hold KEY while powering up) | Serial logs and firmware upload work; BLE and the demo song work |
| **Host mode** | Anything else (OTG adapter + keyboard) | USB host: reads the keyboard and forwards it over BLE |

To flash again, plug into the computer and press RST (PC mode is detected).

## Notes for specific devices

- **M-VAVE FM-1:** parts are MIDI channels 1-4. It must not be connected to a phone at the same time. If it stops advertising after the bridge was powered off abruptly, restart the FM-1.

## Build from source

Requires Python and [PlatformIO](https://platformio.org/).

```powershell
cd firmware
python -m platformio run                 # build
python -m platformio run -t upload       # flash over USB
python -m platformio device monitor      # serial log, 115200 baud
```

On Windows, set a short core dir first (the ESP32 toolchain exceeds the 260-character path limit):

```powershell
$env:PLATFORMIO_CORE_DIR = "C:\pio"
```

### Publishing a new version of the web installer

```powershell
.\scripts\build-release.ps1 -Version 1.1.0
git add docs firmware
git commit -m "Release 1.1.0"
git push
```

## Repository layout

```
firmware/    PlatformIO project (src/main.cpp)
docs/        Web installer served by GitHub Pages (index.html, manifest.json, firmware.factory.bin)
scripts/     build-release.ps1 - builds and copies the firmware image into docs/
```

## Setting up GitHub Pages

Repository **Settings -> Pages -> Build and deployment -> Deploy from a branch -> `main` / `/docs`**.
Then put your name in `LICENSE`.

## Credits and licenses

- [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino) (Apache-2.0)
- [Arduino_GFX](https://github.com/moononournation/Arduino_GFX) (BSD-3-Clause)
- [ESP Web Tools](https://esphome.github.io/esp-web-tools/) (Apache-2.0), loaded from a CDN by the installer page

This project: MIT, see [LICENSE](LICENSE).
