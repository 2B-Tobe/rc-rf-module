# Credits and third-party licences

## Author

**Tobe (2B-Tobe)** — hardware, firmware, the RLINK, nRF24 and 459 MHz links, the Controller, the setup page, the
documentation.

## Thanks

- **Mike Kitchen**, whose VintageTx encoders for vintage radio sets are where this work began, and the members of
  the Mode Zero forum (mode-zero.uk) for years of shared know-how on bringing old transmitters back to life.
- **Raphael Coeffic** (mpm-v2) for tracing the Jeti Duplex and Futaba FASST protocols and sharing his findings and
  his sniffer; the Jeti and FASST modes here would not exist without them.
- **Pascal Langer and the contributors of the DIY Multiprotocol TX Module**, and the **Deviation**, **EdgeTX** and
  **OpenTX** projects, for the open descriptions and code that make third-party modules possible at all.
- Everyone who tests a board and reports back.

## Firmware (`firmware/`) — GPL-3.0, with these components

| Component | Where | Licence | Note |
|---|---|---|---|
| Silicon Labs Simplicity SDK 2026.6.1, Zlib parts (platform, emlib, peripherals, CLI, iostream, app_log, device init, DMA manager, CMSIS-Core port) | `firmware/simplicity_sdk_2026.6.1/` | Zlib | the subset the project uses, copied in by the Simplicity Studio project generator; `firmware/autogen/sbom/` holds Silicon Labs' bill of materials with the licence of every component |
| Silicon Labs RAIL library (`librail_efr32xg24_gcc_release.a`) | **not in this repository** | Zlib (binary only) | the SDK's `License.txt` puts the files in `platform/radio/rail_lib/autogen/librail_release` under Zlib. Kept out of the repository all the same: it comes with the Simplicity SDK 2026.6.1, importing `rc_module_trx.slcp` copies it in, and `build.ps1` copies it from the installed SDK if it is missing. The prebuilt hex files contain it built into the firmware |
| Silicon Labs RAIL headers and RAIL utility plugins | `firmware/simplicity_sdk_2026.6.1/rail_library/`, `rail_sdk/` | Zlib | |
| Arm CMSIS-Core | `firmware/simplicity_sdk_2026.6.1/cmsis/` | Apache-2.0 | |
| Tiny printf by Marco Paland | `firmware/simplicity_sdk_2026.6.1/printf/` | MIT | its output goes to the log UART through `firmware/log_putchar.c`, the project's own file. The SDK's `iostream_printf.c/.h` (Silicon Labs MSLA) are not used and are not in the repository: the source builds without any MSLA file |
| DIY Multiprotocol TX Module (Pascal Langer and contributors) | — | GPL-3.0 | the serial frame format the module takes from a transmitter (header, protocol, sub-protocol, RX number, option, 16 × 11-bit channels); the DSMX channel-list computation (`DSM_calc_dsmx_channel`) that `dsm_tx.c` / `dsm_rx.c` follow; the Futaba S-FHSS radio settings, packet and timing (`Futaba_cc2500.ino`) that `sfhss.c` follows |
| Deviation (deviationtx) | — | GPL-3.0 | the CYRF6936 PN code tables and the DSM2/DSMX framing (SOP, SDR/8DR symbols) that the DSM modes reproduce in software on the EFR32 radio; through Multiprotocol, the S-FHSS radio settings and packet (`sfhss_cc2500.c`) |
| mpm-v2 by Raphael Coeffic (github.com/raphaelcoeffic/mpmv2) | `firmware/fasst.c` (framing ported from `src/core/fasst_frame.c`), `firmware/jeti.c` (ported from `src/core/jeti_frame.c`, `src/mpm/proto_jeti.c`; the receiver's hop clock from `src/core/bench_jeti.c`) | GPL-3.0 | everything known here about Jeti Duplex 2.4 (the frame and its scrambling, channel values, the hop ring and channel sweep, carrier sense, bind, the receiver's reply) and his answers to questions about it; everything known here about Futaba FASST (traced from a TM-10 module and an R6008HS): the chips, framing, hop rule, whitening and failsafe types; the S-FHSS CRC form, measured on a CC2500 |
| FrSky D8 / D16 (ACCST) protocol descriptions | — | — | as documented by the Multiprotocol and Deviation projects and the open-source RC community; implemented here from those descriptions |
| Futaba S.BUS frame format | — | — | public description |
| Multiprotocol telemetry format ("MP" frames: status, protocol list, FrSky hub / S.Port) | — | GPL-3.0 | as defined by the DIY Multiprotocol TX Module, so an EdgeTX radio sees the module as a MULTI module (`etx_multi.c`) |
| EdgeTX (and OpenTX before it) | — | GPL-2.0 | its MULTI driver and telemetry parser were read to match what the radio sends and expects: frame polarity and timing, byte 26, the protocol scan, status and sensor handling. No EdgeTX code is copied |

The RLINK protocol, the nRF24 link, the UK 459 MHz link, the encoder serial control, the EdgeTX MULTI-module behaviour, the stored setup
(`cfg`), the receiver servo/PPM/SBUS output and the capture tools are this project's own work.

## Controller (`controller/`) — MIT, with these components

| Component | Where | Licence |
|---|---|---|
| u8glib by olikraus (display library, subset) | `controller/Core/Src/u8glib/`, `controller/Core/Inc/u8g.h` | BSD-2-Clause |
| Arm CMSIS-Core (CMSIS_5) | `controller/third_party/cmsis_core/` | Apache-2.0 |
| STMicroelectronics cmsis_device_f1 (device header, start-up file, system file) | `controller/third_party/cmsis_device_f1/` | Apache-2.0 |

## Hardware

| Part | Maker | Note |
|---|---|---|
| RF-BM-MG24B2I module (EFR32MG24) | RF-star | the 2.4 GHz radio and MCU |
| RA-01 module (Semtech SX1278) | Ai-Thinker | the 459 MHz radio |
| STM32F103C8 "Blue Pill" class board, UC1701 128×64 display (JLX12864) | various | the Controller |

## Tools

Simplicity Studio 6 and the Silicon Labs VS Code extension, GNU Arm Embedded Toolchain, CMake and Ninja,
pyOCD (Apache-2.0), STM32CubeIDE, KiCad.

## Licence notice for the Silicon Labs files (Zlib)

The Silicon Labs files in `firmware/simplicity_sdk_2026.6.1/` carry this notice in their headers, and the SDK's
`License.txt` puts the RAIL library binary under the same terms:

> The licensor of this software is Silicon Laboratories Inc.
>
> This software is provided 'as-is', without any express or implied warranty. In no event will the authors be held
> liable for any damages arising from the use of this software.
>
> Permission is granted to anyone to use this software for any purpose, including commercial applications, and to
> alter it and redistribute it freely, subject to the following restrictions:
>
> 1. The origin of this software must not be misrepresented; you must not claim that you wrote the original
>    software. If you use this software in a product, an acknowledgment in the product documentation would be
>    appreciated but is not required.
> 2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original
>    software.
> 3. This notice may not be removed or altered from any source distribution.

## Trademarks

Silicon Labs® and EFR32™ are trademarks of Silicon Laboratories Inc.; RAIL is the name of its radio library. They
are used here only to say what the module is built on. This project is not an official Silicon Labs project and is
not endorsed by or affiliated with Silicon Labs.


FrSky, ACCST, Spektrum, DSM2, DSMX, Futaba, S-FHSS, FASST, S.BUS, Jeti, Duplex, RadioMaster, Lemon RX, OrangeRX
and the other names used here belong to their owners and are used only to say which equipment the module talks to
or was tested with. This project is not affiliated with or endorsed by any of them. The modes were implemented
from public descriptions and from the open-source projects listed above.

## Disclaimer

No warranty of any kind, as the licence says. The boards and the firmware carry no CE, UKCA, FCC or other approval;
whoever builds and uses one is responsible for the radio rules where it is used and for safe operation. The modes
marked experimental have not been tried against all original equipment. See the Disclaimer in `README.md`.
