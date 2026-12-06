# RC RF Module

A 2.4 GHz multi-protocol RC transmitter module and receiver on one board, built around the Silicon Labs®
EFR32™ MG24 wireless SoC (EFR32MG24, on an RF-BM-MG24B2I module), with an optional second radio — an SX1278 (RA-01) — that carries the same channels
on 459 MHz beside the 2.4 GHz link. One firmware serves both roles and every board: at power-up it looks for the
display and for the second radio, and takes MULTI serial frames or PPM, whichever arrives.

**Firmware 2.0** (December 2026): no build versions any more, the TX panel with four buttons and its input found
automatically, a receiver set up from the TX panel over a wire or from a PC with the setup page, and fixes to the
Jeti mode. What changed is listed in `firmware/Prebuilt/README.md`.

| | |
|---|---|
| **Transmitter module** | takes the channels from a transmitter's encoder — PPM, or Multiprotocol serial frames — and sends them on nRF24, RLINK, FrSky D8, FrSky D16 (ACCST v1/v2, EU-LBT or FCC) or DSMX — and, **experimental**, Futaba S-FHSS and FASST (`docs/FUTABA.md`) and Jeti Duplex (`docs/JETI.md`) — with the 459 MHz link beside it when the RA-01 is fitted |
| **Receiver** | 8 servo outputs, PPM and SBUS; with the RA-01 fitted it listens on both bands and takes the servos from 459 MHz when 2.4 GHz goes quiet |
| **Setup** | a setup stored in the module, written over its serial pins: from a PC with the **setup page** (`docs/SETUP_PAGE.md`), from a transmitter module with the TX panel (Rx Setup), with the hand-held **Controller**, or from a terminal. Protocol jumpers work as well |
| **TX panel (add-on)** | a small display, four buttons and a red / green LED on pins the board already has: mode, Single / Dual, input, bind and range check set on the module itself, and a receiver set up over a wire (`docs/TX_PANEL.md`) |
| **Links of its own** | RLINK (two-way 2.4 GHz with telemetry, adaptive channels and power, alarms), nRF24 (the original 11 ms link), UK 459 MHz (10-byte hopping link) |

## Two board variants, one firmware

- **2.4 GHz only** — the RA-01 and its parts are left off. The firmware notices (`no SX1278 answered`) and runs
  2.4 GHz only.
- **2.4 GHz + 459 MHz** — the RA-01 fitted. The firmware runs the 459 MHz link beside every transmitter
  mode (selectable Single / Dual) and the 459 MHz receiver beside every receiver mode.

The servo outputs are on the same pins for both variants (`firmware/servo_pins.h`).

## What is where

| Folder | |
|---|---|
| `firmware/` | the EFR32 project (Simplicity SDK 2026.6.1, RAIL), `build.ps1`, `cfg.ps1`, prebuilt hex files — see `firmware/README.md` |
| `tools/` | `module_setup.html`: the setup page for the PC (`docs/SETUP_PAGE.md`) |
| `controller/` | the RF Module Controller: an STM32F103C8 box with a 128×64 display that sets the module up over its serial pins — STM32CubeIDE project, manual |
| `hardware/rf_module/` | the module carrier board: KiCad project, Gerbers, BOM and placement files |
| `hardware/controller/` | the controller board: KiCad project, Gerbers, BOM and placement files |
| `docs/` | operating quick sheet, flashing with an ST-Link, the serial input and setup command reference, the setup page, the RLINK description, the TX panel, the experimental Futaba and Jeti modes |
| `CREDITS.md` | people, projects and components this builds on, with their licences |

## Start here

1. **Build a board** — `hardware/rf_module/README.md` (what to order, what to leave off for the 2.4 GHz-only variant).
2. **Flash it** — with only an ST-Link: `docs/FLASHING_STLINK.md` (the prebuilt firmware and a setup file for each
   role, no USB-serial adapter needed); to build it yourself: `firmware/README.md`.
3. **Use it** — `docs/QUICK_SHEET_EFR32_Module.md`: connections, roles, modes, bind, failsafe, LEDs.
4. **Feed it** — `docs/SERIAL_INPUT.md`: what a transmitter has to send (PPM or the Multiprotocol serial frame),
   and the text commands any programmer can use to set the module up.
5. **Controller** — `controller/README.md` and `controller/docs/MANUAL.md` to build and use the setup box.
6. **TX panel** — `docs/TX_PANEL.md`: the display, buttons and LED add-on for a transmitter module, its wiring,
   its menu and Rx Setup.
7. **Setup page** — `docs/SETUP_PAGE.md`: set a module up from a PC with a USB serial adapter.

## Regulatory note

The 2.4 GHz side: every mode flies at the module's full power (about +19.5 dBm); DSMX at 22 ms only, FrSky D16 EU-LBT (Sub 0/1) with listen-before-talk (the D16 FCC versions, Sub 2/3/5, are for receivers with FCC firmware and have none), RLINK
with a clear-channel check before every packet. The experimental Futaba modes (S-FHSS, FASST) have no
listen-before-talk; the experimental Jeti mode checks for a clear channel before every frame. The 459 MHz link uses the UK 458.5–459.5 MHz model-control
band at 100 mW; check what your country allows before fitting the RA-01.

## Disclaimer

This is a hobby project, shared as it is, in the hope that it is useful.

- **No warranty.** The firmware, the documents and the hardware files come without any warranty, as the licence
  says. You build, set up and fly at your own risk.
- **Radio control can hurt people and damage property.** Before every flight: check the failsafe, do a range
  check, and do not fly a mode marked experimental until you have tested it thoroughly on the ground.
- **Experimental modes** (Futaba S-FHSS, Futaba FASST, Jeti Duplex) work on the author's bench and have not been
  tried against all original equipment. `docs/FUTABA.md` and `docs/JETI.md` say what was tested.
- **Not certified.** Neither the boards nor the firmware carry a CE, UKCA, FCC or other approval. Whoever builds
  and uses a board is responsible for meeting the radio rules where it is used: frequencies, power, duty cycle and
  listen-before-talk. The 459 MHz link is for the UK model-control band only.
- **Not affiliated.** This project has no connection with FrSky, Spektrum / Horizon Hobby, Futaba, Jeti, Silicon
  Labs or any other maker named here. Their names say only which equipment a mode works with or was tested with.
  The modes were written from public descriptions and from the open-source projects named in `CREDITS.md`.

## Licence

The firmware, the documentation and the hardware design files are released under the **GNU GPL v3** (see
`LICENSE`). The Controller (`controller/`) is under the **MIT licence** (`controller/LICENSE`). Third-party
components keep their own licences, listed in `CREDITS.md`. The source builds without any file under the Silicon Labs Master Software License
Agreement (MSLA): the Silicon Labs files used are under Zlib, with Arm CMSIS under Apache-2.0 and the Tiny printf
under MIT. The Silicon Labs RAIL radio library (a binary under Zlib) is **not** in this repository: it comes with the
Simplicity SDK, and `build.ps1` copies it in. The firmware licence includes an additional permission to build it with
that library (top of `LICENSE`).

This is an independent project. It is not an official Silicon Labs project and is not endorsed by or affiliated
with Silicon Labs.
