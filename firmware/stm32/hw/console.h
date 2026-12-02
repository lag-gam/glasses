/*
 * console.h - LPUART1 debug console over the ST-LINK virtual COM port
 * (115200 8N1). Output is interrupt driven through a ring buffer so logging
 * never stalls the sensor loop; if the buffer fills, text is dropped.
 */
#ifndef CONSOLE_H
#define CONSOLE_H

#include <stdint.h>

void console_init(void);
void console_write(const char *s);
void console_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* Returns a received character, or -1 if none. */
int  console_getc(void);

#endif
