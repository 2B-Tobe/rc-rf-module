# TX panel — display, buttons and LED for the transmitter module

The TX panel is an add-on that turns the module into a stand-alone transmitter module with its own settings:
a small display, four buttons and a red / green LED. Mode, Single / Dual, input, bind and range
check are set on the module itself, without the Controller or a radio menu. It can also set a receiver up over a
wire (Rx Setup).

- **One firmware for every board.** At power-up the firmware looks for the display. Found: TX panel (transmitter
  only). Not found: the module works exactly as before.
- **No change to the module board.** The panel uses pins the board already has: the receiver's servo pins, the
  protocol jumpers and BIND. A panel board can therefore only be fitted to a module used as a transmitter.
- **Status:** firmware panel v0.4 (firmware 2.0), bench-tested on the author's boards. The wiring below is for
  today's Multi_Mode board; a plug-in panel board (schematic, PCB, BOM) will follow in `hardware/`.
- **No build options.** Until firmware 1.9 the input and the number of buttons were set in a file before building.
  From 2.0 there is nothing to set: four buttons, and the input is found at power-up.

## 1. Parts

| Part | |
|---|---|
| Display | 0.42" OLED, 72 × 40, SSD1315 (SSD1306-compatible), I²C, 3.3 V; module about 12 × 17 mm, pins GND VCC SCK SDA |
| Buttons | 4 (Up, Down, Enter/Bind, Back), push buttons to GND |
| LED | two-colour red / green, common cathode (not RGB); a standard green (about 2.1 V), not "pure green" |
| Resistors | 2 × 150 Ω for the LED (about 8 mA from 3.3 V); 2 × 4.7 k I²C pull-ups to 3.3 V **only if the display module has none** |

## 2. Wiring on today's board

| Function | EFR32 pin | Board signal | Header pin |
|---|---|---|---|
| Display SDA | PA08 | servo 6 | J9-5 |
| Display SCK | PA09 | servo 7 | J8-6 |
| Display VCC / GND | — | +3.3 V / GND | J7-2 / J7-1 |
| Up | PC00 | protocol jumper 0 | J1-8 (GND J1-7) |
| Down | PC01 | protocol jumper 1 | J1-6 (GND J1-5) |
| Enter / Bind | PB00 | BIND | J2-6 (GND J2-5) |
| Back | PC02 | protocol jumper 2 | J1-4 (GND J1-3) |
| LED red | PA00 | servo 5 | J9-6, through 150 Ω |
| LED green | PB04 | servo 2 | J10-5, through 150 Ω |
| LED common cathode | — | GND | any GND |

- **Check the header pins on your board** against `hardware/rf_module/Multi_Mode.pdf` before soldering: the
  table was read from the schematic.
- **Take the display supply from 3.3 V**, never from the servo headers: their middle pins carry the battery
  voltage.
- **The display needs pull-ups** on SDA and SCK (most 0.42" modules have them on board). The firmware finds the
  panel by them: at power-up it reads PA08 / PA09 with the chip's pull-downs, and only when both read high does it
  try the display. Without pull-ups the module simply runs as before.
- SDA and SCK swapped is found and worked around (the log says so).
- Unchanged: J3 serial (PA06 / PA05), PPM in / telemetry out (PB01), buzzer (PD02), the RA-01 (459 MHz), LED_A /
  LED_B, RANGE and F/S (F/S is ignored with a panel).

## 3. Input

The module takes its channels in two ways and finds out by itself which one it is getting:

| Input | Where | Then |
|---|---|---|
| **MULTI** serial frames | J3 RX (in a radio's module bay: the bay's signal pin) | the radio or encoder chooses the mode, binds and range-checks, as with a 4-in-1 module |
| **PPM** | the PPM input (PB01), or J3 RX: a radio's bay puts its PPM on the same pin as MULTI | the mode chosen on the panel is used |

Whichever arrives first after power-up is used. The menu's **Input** entry can lock the module to PPM
(`PPM only`); MULTI frames are then ignored, and the PPM is still looked for on both pins.

A panel with only three buttons (no Back) still works: the menu closes by itself after 15 s without a key.

## 4. Using it

### Power-up

- The display shows `MiTo TX` and the panel version; the LED flashes yellow.
- With a panel the module is always a transmitter: a stored receiver setup, F/S and the bind plug are ignored.
  Nothing stored yet: RLINK is stored and used.
- **Enter held at power-up = BIND held**, like the BIND jumper, until it is released.

### Home page

| Line | Shows |
|---|---|
| 1 | the mode (`RLINK`, `D16v2 EU`, ...), `+UK` when the 459 MHz link runs beside it |
| 2 | the input (`MULTI`, `PPM`, `No input`); `Sngl` / `Dual` on a board with the 459 MHz radio |
| 3 | the link: `LQ` and RSSI with telemetry, otherwise the transmit power |
| 4 | what needs attention: `BIND`, `RANGE CHECK`, `LINK LOST`, `RX BATT`, otherwise the receiver battery |

### Menu

Enter on the home page opens the menu. Up / Down move, Enter chooses, Back goes one level up and never stores.
15 s without a key returns to the home page.

| Item | |
|---|---|
| **Mode** | Up / Down choose the mode; Enter held 2 s stores it and restarts; a short Enter cancels |
| **Opt** | Single / Dual (the 459 MHz link beside the 2.4 GHz one), stored the same way. Only shown on a board with the 459 MHz radio (RA-01) fitted |
| **Input** | Auto (MULTI or PPM, whichever comes) / PPM only, stored the same way |
| **Bind** | Enter held 2 s: restart and bind for 8 s |
| **Range** | range check on / off at once, no restart |
| **Rx Setup** | sets a receiver up over a wire: section 5 |
| **Info** | panel version, Prot / Sub, `459MHz yes` / `459MHz no` (whether the RA-01 answered) |

With MULTI frames the radio chooses the mode: Mode and Opt then show `Set by the radio`, while Bind, Range and
Rx Setup still work from the panel.

### LED

| | |
|---|---|
| green steady | linked (RLINK telemetry, FrSky link) or sending (modes without telemetry) |
| yellow steady | weak link |
| red blinking | link lost, receiver battery low, or a mode the module does not have |
| red / green alternating fast | binding |
| yellow slow blink | range check |
| green short blink every second | no input |
| yellow short flash | power-up |

## 5. Rx Setup: setting a receiver up from the panel

The panel can do what the Controller box does for a receiver, over two wires.

1. Connect the transmitter module's **J3 TX** to the receiver's **J3 RX**, and **GND** to **GND**.
2. Power both.
3. Menu, **Rx Setup**, Enter.
4. Choose the receiver's mode with Up / Down. Enter short.
5. Choose the outputs with Up / Down: `8 PWM`, `5+SBUS`, `5+PPM`, `5+S+P`.
6. **Hold** Enter. The display shows `Sent / see Rx LEDs`.
7. On the receiver both LEDs blink slowly three times and it restarts with the new setup. That is the confirmation;
   nothing comes back over the wire. Both LEDs alternating fast means the receiver refused the setup.
8. Take the wire off and bind (bind plug on the receiver's servo connector 8).

What is sent is the module's own command, `cfg rx <Prot> <Sub> <outputs>` at 115200 baud, on the line that
otherwise carries the log.

## 6. The log

The log UART (as in `docs/QUICK_SHEET_EFR32_Module.md`) says what the panel found: `PANEL display at 0x3C: TX
panel ...`, `PANEL no display (PA08 / PA09 not pulled up): the module as before`, and a line for every setting
stored.
