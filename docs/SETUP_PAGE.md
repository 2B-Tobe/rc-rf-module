# Setup page — setting a module up from the PC

`tools/module_setup.html` is a single page that sets a module up as receiver or transmitter from a PC, over a USB
serial adapter. Nothing is installed: open the file in **Microsoft Edge** or **Google Chrome**. It does what the
Controller box does, and shows the module's log as well.

- **Status:** version 1.0. Tested against a simulated module; reports from real boards are welcome.
- It needs a browser that can use serial ports (Edge or Chrome on a PC). Other browsers show a notice.

## 1. Wiring

A USB serial adapter set to **3.3 V** logic. The module is not 5 V tolerant.

| USB adapter | Module J3 |
|---|---|
| GND | pin 1 (GND) |
| RX | pin 2 (TX) |
| TX | pin 3 (RX) |

A transmitter with its input connected refuses a setup: unplug its input (the radio, the encoder) first.

## 2. Using it

1. Close any other program that uses the adapter's port (a terminal, for example).
2. Open `tools/module_setup.html` in Edge or Chrome.
3. **Connect…**, choose the adapter's COM port, Connect. The page uses 115200 baud, 8N1.
4. Power the module. Its start-up text appears in the log window.
5. Choose **Receiver** or **Transmitter**, the **Mode**, and the **Outputs** (receiver) or **459 MHz link** (transmitter).
   The command that will be sent is shown underneath.
6. **Send setup**.
7. The result line shows the module's answer, for example `Stored: RX Prot 111 Sub 0. The module restarts with it.`
   On the module both LEDs blink slowly three times. Both LEDs alternating fast means it refused; the result line
   then shows why.

| Button | Sends | |
|---|---|---|
| Send setup | `cfg rx <Prot> <Sub> <outputs>` or `cfg tx <Prot> <Sub> <single|dual>` | stores the setup and restarts the module |
| Read stored setup | `cfg show` | shows what is stored |
| Bind | `cfg bind` | restarts the module with BIND held for 8 s |
| Clear setup | `cfg clear` | removes the stored setup (asks for a second click) |

The box at the bottom sends any command typed into it; the commands are described in `SERIAL_INPUT.md`.

## 3. Outputs of a receiver

| Choice | Servo connectors |
|---|---|
| 8 PWM | 1 to 8 are servos |
| 5 PWM + SBUS | 1 to 5 servos, SBUS on connector 6 |
| 5 PWM + PPM | 1 to 5 servos, PPM on connector 7 |
| 5 PWM + SBUS + PPM | both |

## 4. If it says "No reply from the module"

- the three wires: adapter TX to J3 pin 3, adapter RX to J3 pin 2, GND to pin 1;
- the adapter's 3.3 V setting;
- the module has power;
- on a transmitter with the TX panel or in a radio's bay, the J3 RX pin is the signal input: unplug the input.
