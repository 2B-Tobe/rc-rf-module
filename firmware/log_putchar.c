// log_putchar.c - where printf() output goes.
//
// The printf used in this firmware is the "Tiny printf" by Marco Paland
// (simplicity_sdk_2026.6.1/printf/printf.c, MIT licence). It formats the text
// and hands over one character at a time to _putchar(), which the project has
// to supply. This file supplies it: every character goes to the default
// output stream, which is the log UART.
//
// Written for this project. It takes the place of the SDK's iostream_printf.c,
// a file under the Silicon Labs MSLA that is no longer part of the build, so
// the firmware holds no MSLA code.

#include "sl_iostream.h"

void _putchar(char character)
{
  (void)sl_iostream_putchar(SL_IOSTREAM_STDOUT, character);
}
