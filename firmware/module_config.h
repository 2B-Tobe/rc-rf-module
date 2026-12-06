/*
 * module_config.h — the one build setting.
 *
 * The firmware finds the rest out for itself at power-up, so one build fits every board:
 *   display fitted    -> TX panel: display, menu, four buttons (Up, Down, Enter, Back)
 *   no display        -> plain module: set up by MULTI from the radio (or the stored setup), or a receiver
 *   459 MHz radio     -> found: the 459 MHz link beside 2.4 GHz (Opt: Single / Dual on the panel)
 *                        not found: 2.4 GHz only, and no Opt entry in the menu
 *   input             -> MULTI or PPM, whichever arrives first (the panel's Input entry can lock it to PPM)
 *
 * To change the setting below: edit the line marked  <== SET , save, run .\build.ps1 and flash.
 * (Which board the build is for is a separate file, board_config.h; it stays on the module.)
 */
#ifndef MODULE_CONFIG_H
#define MODULE_CONFIG_H

/* The tools: capture modes (DSM, Jeti), the TX test and the 459 MHz-only modes.
   0 = left out: the flying modes only (nRF24, RLINK, FrSky D8 / D16, DSMX, S-FHSS, FASST, Jeti).
   1 = included in the mode lists.                                                                                 */
#define MODULE_TOOLS    0                                                                             /* <== SET */

#if MODULE_TOOLS != 0 && MODULE_TOOLS != 1
#error "module_config.h: MODULE_TOOLS must be 0 or 1"
#endif
#define BUILD_TOOLS  MODULE_TOOLS

#endif
