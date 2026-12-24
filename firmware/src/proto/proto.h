#ifndef STM86_PROTO_H
#define STM86_PROTO_H

#include <stdint.h>

// CH340X USART1 protocol, version 1.
// Frame: A5 5A VER TYPE SEQ LEN_L LEN_H payload[LEN] CRC16_L CRC16_H
// CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF) over VER..payload.

#define PROTO_SOF1 0xA5
#define PROTO_SOF2 0x5A
#define PROTO_VER  0x01
#define PROTO_MAX_PAYLOAD 1024

// Host -> device
#define PROTO_T_HELLO        0x01
#define PROTO_T_PING         0x02
#define PROTO_T_SET_MODE     0x10
#define PROTO_T_GET_STATUS   0x11
#define PROTO_T_KEY          0x20
#define PROTO_T_MOUSE_REL    0x21
#define PROTO_T_MOUSE_ABS    0x22
#define PROTO_T_TEXT         0x23
#define PROTO_T_KEY_RELEASE  0x24
#define PROTO_T_DISK         0x25
#define PROTO_T_DOS_VER      0x26
#define PROTO_T_SAVE_STATE   0x27
#define PROTO_T_LOAD_STATE   0x28
#define PROTO_T_SOUND        0x29
#define PROTO_T_VIDEO        0x2A
#define PROTO_T_VIEW         0x2B
#define PROTO_T_BEEP         0x2C
#define PROTO_T_PAUSE        0x2D
#define PROTO_T_COM_RX       0x41
#define PROTO_T_MEM_WRITE    0x50
#define PROTO_T_MEM_READ     0x51
#define PROTO_T_EXEC         0x52
#define PROTO_T_GET_TEXT     0x53
#define PROTO_T_GET_CGA      0x54
#define PROTO_T_RESET        0x55
#define PROTO_T_DL_BEGIN     0x60
#define PROTO_T_DL_DATA      0x61
#define PROTO_T_DL_END       0x62
#define PROTO_T_DL_ABORT     0x63

// Device -> host
#define PROTO_T_TERM_DATA    0x30
#define PROTO_T_COM_TX       0x40
#define PROTO_T_ACK          0x80
#define PROTO_T_NACK         0x81
#define PROTO_T_PONG         0x82
#define PROTO_T_HELLO_ACK    0x83
#define PROTO_T_STATUS       0x91
#define PROTO_T_LITE_STATUS  0x92
#define PROTO_T_MEM_DATA     0xD1
#define PROTO_T_TEXT_DATA    0xD3
#define PROTO_T_CGA_DATA     0xD4
#define PROTO_T_LOG          0xFF

// Modes
#define PROTO_MODE_TERM 0
#define PROTO_MODE_HID  1
#define PROTO_MODE_COM  2
#define PROTO_MODE_ISP  3

// VIEW sub-commands (PROTO_T_VIEW payload: sub u8 + args)
#define PROTO_VIEW_SCALE  0    // u8 mode: 0 fit, 1 1:1, 2 1:2, 3 1:4
#define PROTO_VIEW_PAN    1    // i16 dx, i16 dy (source pixels)
#define PROTO_VIEW_ABS    2    // u16 x, u16 y
#define PROTO_VIEW_HOME   3    // no args
#define PROTO_VIEW_CYCLE  4    // no args, next zoom mode
#define PROTO_VIEW_OSD    5    // no args, toggle the on-panel info strip

// Download targets
#define PROTO_DL_MEM  0
#define PROTO_DL_FILE 2

// Error codes
#define PROTO_ERR_OK        0
#define PROTO_ERR_CRC       1
#define PROTO_ERR_TARGET    2
#define PROTO_ERR_SIZE      3
#define PROTO_ERR_STATE     4
#define PROTO_ERR_RANGE     5
#define PROTO_ERR_IO        6

void proto_init(void);
void proto_poll(void);
void proto_console_putc(char c);
void proto_console_flush(void);
void proto_set_mode(uint8_t mode);
uint8_t proto_mode(void);

// Firmware-side periodic status push (CS:IP/uptime/... in the info panel):
// 0 = off, otherwise 1/2/5/10 Hz. Default 1 Hz.
void proto_set_status_hz(uint8_t hz);
uint8_t proto_status_hz(void);

// How often the protocol layer takes control frames out of the UART RX ring:
// 0 = every main-loop pass, otherwise 1/2/5 ms.
void proto_set_cmd_poll_ms(uint8_t ms);
uint8_t proto_cmd_poll_ms(void);
void proto_send_com_tx(uint8_t byte);
void proto_log(const char *text);

#endif
