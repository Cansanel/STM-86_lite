#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>

void uart_init(uint32_t baud);
void uart_deinit(void);
void uart_write_byte(uint8_t b);
void uart_write(const void *data, uint32_t len);
void uart_write_str(const char *s);
int  uart_rx_available(void);
int  uart_read_byte(void);
int  uart_peek_byte(void);
void uart_flush(void);
void uart_tx_pump(void);
void uart_poll_rx(void);
uint32_t uart_rx_overflow_count(void);

#endif
