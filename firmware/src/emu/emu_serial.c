// ============================================================================
// Emulated 16550-style COM1 at 0x3F8-0x3FF
// ----------------------------------------------------------------------------
// TX bytes are forwarded to the host as PROTO_T_COM_TX frames (or raw in TERM
// mode); RX bytes come from PROTO_T_COM_RX / raw terminal input. No 8086 IRQ4
// is generated; DOS software can poll LSR bit 0.
// ============================================================================
#include "emu_serial.h"
#include "../proto/proto.h"

#define RX_SIZE 256
static uint8_t rx_buf[RX_SIZE];
static uint16_t rx_head, rx_tail;
static uint8_t lcr, ier, mcr, fcr, scr;
static uint8_t dll, dlm;

void emu_serial_init(void)
{
    rx_head = rx_tail = 0;
    lcr = ier = mcr = fcr = scr = 0;
    dll = 1;
    dlm = 0;
}

void emu_serial_rx_from_host(uint8_t byte)
{
    uint16_t next = (uint16_t)((rx_head + 1) % RX_SIZE);
    if (next == rx_tail)
        return;
    rx_buf[rx_head] = byte;
    rx_head = next;
}

int emu_serial_rx_available(void)
{
    return rx_head != rx_tail;
}

static uint8_t rx_pop(void)
{
    if (rx_head == rx_tail)
        return 0;
    uint8_t b = rx_buf[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1) % RX_SIZE);
    return b;
}

unsigned char emu_serial_io_read(unsigned int port, unsigned char raw)
{
    if (port < 0x3F8 || port > 0x3FF)
        return raw;

    switch (port & 7) {
    case 0: return (lcr & 0x80) ? dll : rx_pop();
    case 1: return (lcr & 0x80) ? dlm : ier;
    case 2: {
        // IIR: bit 0 = no interrupt pending, bit 2 = RX data available.
        if (rx_head != rx_tail)
            return 0x04;
        return 0x01;
    }
    case 3: return lcr;
    case 4: return mcr;
    case 5: {
        uint8_t v = 0x60;                 // THRE + TEMT
        if (rx_head != rx_tail) v |= 0x01; // DR
        return v;
    }
    case 6: return 0x30;                  // CTS + DSR asserted
    case 7: return scr;
    }
    return raw;
}

void emu_serial_io_write(unsigned int port, unsigned char value)
{
    if (port < 0x3F8 || port > 0x3FF)
        return;

    switch (port & 7) {
    case 0:
        if (lcr & 0x80) dll = value;
        else proto_send_com_tx(value);
        break;
    case 1:
        if (lcr & 0x80) dlm = value;
        else ier = value;
        break;
    case 2: fcr = value; break;
    case 3: lcr = value; break;
    case 4: mcr = value; break;
    case 7: scr = value; break;
    default: break;
    }
}
