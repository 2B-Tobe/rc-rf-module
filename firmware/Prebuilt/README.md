# Prebuilt firmware

`rc_rf_module_2.0.hex`: built by the author from this folder's sources (2.0, 6 December 2026; one file for every
board of the RF-BM-MG24 module kind, tools out) and tested on his boards. It contains no code under the Silicon Labs
MSLA (see the licence note below). **Coming from 1.9: the stored setup and the binds are kept. Coming from 1.8 or
earlier: set the module up and bind again after flashing, and use only the `setup/` files of this version** (see
the changes below). Flash it with pyOCD over SWD, no toolchain needed:

```
python -m pyocd flash -t efr32mg24a420f1536im48 C:\dev\rc-rf-module\firmware\Prebuilt\rc_rf_module_2.0.hex
```

## Changes

- **2.0 (6 Dec 2026):**
  - **One firmware for every board.** No build variants: the display and the 459 MHz radio (SX1278) are looked
    for at power-up and used when fitted. The only build setting left is `MODULE_TOOLS` in `module_config.h`
    (capture and test modes in or out; out in this hex).
  - **TX panel v0.4** (`docs/TX_PANEL.md`): four buttons, a menu that shows only what the board has, and the
    input found by itself: MULTI serial, or PPM on either input pin.
  - **Rx Setup from the panel:** the plug-in module sets a receiver board up over one wire; the receiver
    confirms by blinking both LEDs three times and restarts.
  - **Setup page for the PC** (`tools/module_setup.html`, `docs/SETUP_PAGE.md`): the `cfg` commands from a
    browser over a USB serial adapter.
  - **Jeti v0.9** (`docs/JETI.md`): a receiver binds with the plug on connector 8; the transmitter's bind ends
    when BIND goes off; telemetry to EdgeTX.
  - **Controller 1.7:** the flying modes only.
  - The setup page in flash is unchanged: the files in `setup/` are the same as for 1.9.
- **1.9, rebuilt 30 Nov 2026:** the same firmware, built with the project's own `log_putchar.c` in place of the SDK's
  `iostream_printf.c`. Nothing changes in use; the hex no longer contains code under the Silicon Labs MSLA.
- **1.9 (25 Nov 2026):**
  - **Jeti Duplex 2.4, experimental** (Prot 111, `docs/JETI.md`): transmitter and receiver roles, from EdgeTX, the
    Controller (1.6), `cfg` and the TX panel. The transmitter is a port of mpm-v2's Jeti code.
  - **The bind store and the stored setup moved** from flash pages 0x08040000 / 0x08042000 to 0x08100000 /
    0x08102000. The firmware had grown to within 2 KB of the old pages; one more mode and storing a setup or a
    bind would have erased part of the firmware. The build now stops if the firmware reaches the store.
    **After updating from 1.8 or earlier, set the module up and bind every receiver again**: the old setup and
    binds are not carried over. The files in `setup/` are rewritten for the new setup page, with two new ones
    for a Jeti receiver; **setup files from 1.8 or earlier must not be flashed onto 1.9** (they write into the
    firmware; flash the firmware again if it happened).
- **1.8 (17 Nov 2026):** full flight power in every mode: S-FHSS and FASST (were +10 dBm) and DSMX (were 18 dBm at
  22 ms, 15 dBm at 11 ms) now at the module maximum, about +19.5 dBm, as the other modes. The power shown on the TX
  panel and in EdgeTX is rounded (19.5 reads 20).
- **1.7 (17 Nov 2026), experimental Futaba modes:** Futaba S-FHSS (Prot 21) and FASST 10ch (Prot 110), transmitter
  and receiver roles, at +10 dBm, from EdgeTX, the Controller (1.4), `cfg` and the TX panel. Bench-tested between
  two boards of this kind only, **not yet with Futaba equipment** (`docs/FUTABA.md`). The binding store has 12
  slots (S-FHSS and FASST receivers in 8 and 9); slots written by 1.6 and earlier are kept.
- **1.6 (17 Nov 2026):** the TX panel (`docs/TX_PANEL.md`): a display, three or four buttons and a red / green LED
  wired to pins the board already has. A board without the display runs as 1.5. Bench-tested as part of 1.7.
- **1.5 (15 Nov 2026):** a stored transmitter setup also takes PPM on J3 RX (PA06), the pin a radio's bay pin 1
  is wired to, so a radio with External RF set to PPM works on the same wiring as MULTI; the module uses
  whichever brings three frames first. On the Taranis Q X7 the PPM frames were read from the bay and MULTI
  worked as before (protocol changes, nRF24 to flight). The binding store's work area is off the stack.
- **1.4 update (10 Nov 2026):** a board stored as a receiver, plugged into an EdgeTX radio's JR bay, now finds
  the radio's frames at start-up, stores the transmitter setup by itself and restarts once as the transmitter
  module. Bench-tested on the Taranis Q X7, including bind.
- **1.4 (8 Nov 2026):** the module works in the JR bay of an EdgeTX radio as a MULTI (4-in-1) module, using
  Multiprotocol numbers, with MiTo (120) for nRF24 / RLINK / UK459. It shows the status, the protocol list and
  telemetry (`docs/SERIAL_INPUT.md` 2.3); the same firmware still serves the encoder. Single or dual band per
  model from EdgeTX: the Option value line (MiTo, FrSky) or Max throw (DSM).
  - **Receiver setup over the air:** an encoder can now set up a receiver (RxSetup). A receiver started with a bind
    plug on servo connector 8 listens for 3 s for its owner's setup.
  - **Receiver output layouts:** 8 PWM, or 5 PWM + SBUS / PPM / both (`cfg rx <proto> [8pwm|5sbus|5ppm|5both]`).
  - **Stored transmitter:** with no jumpers, a stored transmitter takes either serial frames or PPM, whichever
    comes first.

- **1.3 (26 Oct 2026):** FrSky D16 works with real receivers: the doubled sync word now comes from the radio settings;
  the Sub picks the version (0 v1 EU-LBT, 1 v2 EU-LBT, 2 v1 FCC, 3 v2 FCC, 5 v1 FCC 8 channels); radio-timed
  transmitter with listen-before-talk on EU; receiver fixes as for D8. Tested: FrSky RX8R and RadioMaster R88 on
  Sub 2 (telemetry from every packet), and the module's receiver bound to a Taranis Q X7 in D16.
- **1.2 (25 Oct 2026):** the module's own FrSky D8 receiver works at the FrSky data rate: preamble detection 16 bits,
  hop and telemetry reply driven by the radio, every received packet processed (no more lock-up after a minute);
  reconnects by itself when the transmitter comes back.
- **1.1 (25 Oct 2026):** FrSky D8 works with real FrSky-compatible receivers (tested: RadioMaster R88, FrSky D8R-II
  Plus): the D8/D16 radio settings now run at the FrSky data rates (31,044 / 100,000 bit/s), FrSky's channel spacing,
  a fixed -20 kHz frequency tune on the D8 transmitter, and packets timed by the radio itself. Fixes servo jitter
  with serial input: a false "input lost" moment parked all channels at 1400 µs. FrSky D16 with real receivers
  not yet tested.
- **1.0 (24 Oct 2026):** first published version.

To refresh it after a build and a bench test:

```
Copy-Item C:\dev\rc-rf-module\firmware\cmake_gcc\build\base\rc_module_trx.hex C:\dev\rc-rf-module\firmware\Prebuilt\rc_rf_module_2.0.hex
```

## Setting a board up with only an SWD programmer

The files in `setup/` write only the setup page (0x08102000 from firmware 1.9; they are for 1.9 and later only), as
the `cfg` commands would: `setup_tx.hex`, `setup_tx_dual.hex`, receivers for RLINK, DSMX, D8, D16, nRF24 and Jeti
with their output layouts, and `setup_clear.hex`.
The full step-by-step guide, with the list of files: `docs/FLASHING_STLINK.md`.

## Licence of the hex files

The firmware is under the GNU GPL v3 (see `LICENSE`, with its additional permission for the RAIL library).
`rc_rf_module_2.0.hex` also contains Silicon Labs software under the Zlib licence: the RAIL radio library (which
Silicon Labs supplies in binary form only) and the platform files of the Simplicity SDK; Arm CMSIS-Core
(Apache-2.0) and the Tiny printf by Marco Paland (MIT). It contains no code under the Silicon Labs Master Software
License Agreement. The licence notices are in `CREDITS.md`. The `setup/` files hold settings only, no Silicon Labs code.
