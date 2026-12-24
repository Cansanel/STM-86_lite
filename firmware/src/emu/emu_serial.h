#ifndef EMU_SERIAL_H
#define EMU_SERIAL_H

#include <stdint.h>

void emu_serial_init(void);
void emu_serial_io_write(unsigned int port, unsigned char value);
unsigned char emu_serial_io_read(unsigned int port, unsigned char raw);
void emu_serial_rx_from_host(uint8_t byte);
int  emu_serial_rx_available(void);

#endif
