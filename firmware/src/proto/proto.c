// ============================================================================
// STM-86 LITE USART1 protocol: terminal + HID keyboard/mouse + virtual COM1 + ISP
// ----------------------------------------------------------------------------
// Includes VIEW / BEEP commands and the LITE_STATUS frame (zoom, viewport,
// panel and board health).
// ============================================================================
#include <stdio.h>
#include <string.h>
#include "proto.h"
#include "../board.h"
#include "../bsp/bsp_uart.h"
#include "../bsp/bsp_sram.h"
#include "../bsp/bsp_sdcard.h"
#include "../bsp/bsp_lcd.h"
#include "../bsp/bsp_beep.h"
#include "../emu/emu.h"
#include "../emu/emu_mouse.h"
#include "../emu/emu_serial.h"
#include "../emu/emu_int.h"
#include "../emu/emu_state.h"
#include "../emu/emu_sound.h"
#include "../emu/emu_video.h"
#include "../emu/emu_osd.h"
#include "../emu/stm86.h"
#include "../bsp/storage.h"
#include "ff.h"

extern volatile uint32_t g_cpu_insn_count;

// Status-info rate (advertised to the host) and command-poll throttle.
static uint8_t g_status_hz = 1;
static uint8_t g_cmd_poll_ms;
static uint32_t g_cmd_last_ms;

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wr32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

// Nibble-table CRC (2 lookups per byte). Values verified against the
// previous bitwise implementation for all initial values and split lengths.
static const uint16_t g_crc16_nibble[16] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF
};

static const uint32_t g_crc32_nibble[16] = {
    0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu,
    0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
    0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu,
    0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu
};

static uint16_t crc16_update(uint16_t crc, const uint8_t *data, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        crc = (uint16_t)((crc << 4) ^ g_crc16_nibble[(crc >> 12) & 0xF]);
        crc = (uint16_t)((crc << 4) ^ g_crc16_nibble[(crc >> 12) & 0xF]);
    }
    return crc;
}

static uint32_t crc32_update(uint32_t crc, const uint8_t *data, uint32_t len)
{
    crc = ~crc;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        crc = (crc >> 4) ^ g_crc32_nibble[crc & 0xF];
        crc = (crc >> 4) ^ g_crc32_nibble[crc & 0xF];
    }
    return ~crc;
}

// ---------------------------------------------------------------------------
// Frame TX
// ---------------------------------------------------------------------------
static void send_frame(uint8_t type, uint8_t seq, const uint8_t *payload, uint16_t len)
{
    uint8_t hdr[7];
    hdr[0] = PROTO_SOF1;
    hdr[1] = PROTO_SOF2;
    hdr[2] = PROTO_VER;
    hdr[3] = type;
    hdr[4] = seq;
    hdr[5] = (uint8_t)len;
    hdr[6] = (uint8_t)(len >> 8);

    uint16_t crc = crc16_update(0xFFFF, hdr + 2, 5);
    crc = crc16_update(crc, payload, len);

    uart_write(hdr, sizeof(hdr));
    if (len)
        uart_write(payload, len);
    uint8_t tail[2] = { (uint8_t)crc, (uint8_t)(crc >> 8) };
    uart_write(tail, 2);
}

static void send_ack(uint8_t seq, uint8_t orig_type, uint8_t result)
{
    uint8_t p[2] = { orig_type, result };
    send_frame(result == PROTO_ERR_OK ? PROTO_T_ACK : PROTO_T_NACK, seq, p, 2);
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------
static uint8_t g_mode = PROTO_MODE_TERM;
volatile uint8_t g_proto_mode_mirror;   // for the Renode test harness

// RX frame parser
enum { RX_SYNC1, RX_SYNC2, RX_HDR, RX_PAYLOAD, RX_CRC_L, RX_CRC_H };
static uint8_t rx_state;
static uint8_t rx_hdr[5];
static uint8_t rx_hdr_n;
static uint8_t rx_pay[PROTO_MAX_PAYLOAD];
static uint16_t rx_pay_n, rx_len;
static uint8_t rx_crc_lo;
static uint32_t rx_sync_ms;
static uint32_t rx_last_ms;

// Console ring
#define CON_SIZE 2048
static uint8_t con_buf[CON_SIZE];
static uint16_t con_head, con_tail;
static char con_last;

// COM1 TX ring (guest -> host)
#define COM_TX_SIZE 512
static uint8_t com_tx_buf[COM_TX_SIZE];
static uint16_t com_tx_head, com_tx_tail;

// Download state
typedef struct {
    int active;
    uint8_t target;
    uint32_t base, size, received, crc;
    uint32_t expect_crc;
    FIL file;
    int file_open;
} dl_state_t;
static dl_state_t g_dl;

// ---------------------------------------------------------------------------
// Console
// ---------------------------------------------------------------------------
void proto_console_putc(char c)
{
    // ISP/download mode has no terminal consumer while the CPU is paused;
    // once EXEC resumes the guest, its output is still framed for the PC tool.
    if (g_mode == PROTO_MODE_ISP && emu_is_paused())
        return;

    if (c == '\n' && con_last != '\r') {
        uint16_t next = (uint16_t)((con_head + 1) % CON_SIZE);
        if (next != con_tail) {
            con_buf[con_head] = '\r';
            con_head = next;
        }
    }
    uint16_t next = (uint16_t)((con_head + 1) % CON_SIZE);
    if (next == con_tail)
        return;
    con_buf[con_head] = (uint8_t)c;
    con_head = next;
    con_last = c;
}

void proto_console_flush(void)
{
    if (con_head == con_tail)
        return;

    if (g_mode == PROTO_MODE_TERM) {
        while (con_tail != con_head) {
            uart_write_byte(con_buf[con_tail]);
            con_tail = (uint16_t)((con_tail + 1) % CON_SIZE);
        }
        return;
    }

    uint8_t tmp[64];
    uint16_t n = 0;
    while (con_tail != con_head && n < sizeof(tmp)) {
        tmp[n++] = con_buf[con_tail];
        con_tail = (uint16_t)((con_tail + 1) % CON_SIZE);
    }
    if (n)
        send_frame(PROTO_T_TERM_DATA, 0, tmp, n);
}

void proto_log(const char *text)
{
    uint16_t n = (uint16_t)strlen(text);
    if (n > PROTO_MAX_PAYLOAD) n = PROTO_MAX_PAYLOAD;
    send_frame(PROTO_T_LOG, 0, (const uint8_t *)text, n);
}

// ---------------------------------------------------------------------------
// COM1 TX batching
// ---------------------------------------------------------------------------
void proto_send_com_tx(uint8_t byte)
{
    // The guest COM1 bridge is only forwarded in COM mode. During BIOS boot
    // the guest probes 0x3F8; dropping those bytes avoids flooding the link.
    if (g_mode != PROTO_MODE_COM)
        return;

    uint16_t next = (uint16_t)((com_tx_head + 1) % COM_TX_SIZE);
    if (next == com_tx_tail)
        return;
    com_tx_buf[com_tx_head] = byte;
    com_tx_head = next;
}

static void com_flush(void)
{
    if (g_mode != PROTO_MODE_COM)
        return;

    uint8_t tmp[64];
    uint16_t n = 0;
    while (com_tx_tail != com_tx_head && n < sizeof(tmp)) {
        tmp[n++] = com_tx_buf[com_tx_tail];
        com_tx_tail = (uint16_t)((com_tx_tail + 1) % COM_TX_SIZE);
    }
    if (n)
        send_frame(PROTO_T_COM_TX, 0, tmp, n);
}

// ---------------------------------------------------------------------------
// Raw terminal / COM input
// ---------------------------------------------------------------------------
static void raw_input(uint8_t b)
{
    if (g_mode == PROTO_MODE_TERM || g_mode == PROTO_MODE_HID) {
        if (b == '\n')
            b = '\r';
        emu_kbd_inject(b, 0);
    } else if (g_mode == PROTO_MODE_COM) {
        emu_serial_rx_from_host(b);
    }
}

// ---------------------------------------------------------------------------
// Download
// ---------------------------------------------------------------------------
static void dl_abort(void)
{
    if (g_dl.file_open) {
        f_close(&g_dl.file);
        g_dl.file_open = 0;
    }
    memset(&g_dl, 0, sizeof(g_dl));
}

static uint8_t dl_begin(const uint8_t *p, uint16_t len)
{
    if (len < 13)
        return PROTO_ERR_SIZE;
    if (g_dl.active)
        dl_abort();

    g_dl.target = p[0];
    g_dl.base = rd32(p + 1);
    g_dl.size = rd32(p + 5);
    g_dl.expect_crc = rd32(p + 9);
    g_dl.received = 0;
    g_dl.crc = 0;
    g_dl.active = 1;

    if (g_dl.target == PROTO_DL_MEM) {
        if (g_dl.size > 0x100000u || g_dl.base + g_dl.size > 0x100000u)
            return PROTO_ERR_RANGE;
    } else if (g_dl.target == PROTO_DL_FILE) {
        FRESULT fr = f_open(&g_dl.file, "/STM86/FIRMWARE.BIN",
                            FA_CREATE_ALWAYS | FA_WRITE);
        if (fr != FR_OK)
            return PROTO_ERR_IO;
        g_dl.file_open = 1;
    } else {
        return PROTO_ERR_TARGET;
    }
    return PROTO_ERR_OK;
}

static uint8_t dl_data(const uint8_t *p, uint16_t len)
{
    if (!g_dl.active || len < 4)
        return PROTO_ERR_STATE;

    uint32_t off = rd32(p);
    const uint8_t *data = p + 4;
    uint32_t n = (uint32_t)len - 4;
    if (off + n > g_dl.size)
        return PROTO_ERR_RANGE;

    if (g_dl.target == PROTO_DL_MEM) {
        emu_load_mem(g_dl.base + off, data, n);
    } else if (g_dl.target == PROTO_DL_FILE) {
        if (f_lseek(&g_dl.file, off) != FR_OK)
            return PROTO_ERR_IO;
        UINT bw = 0;
        if (f_write(&g_dl.file, data, n, &bw) != FR_OK || bw != n)
            return PROTO_ERR_IO;
    } else {
        return PROTO_ERR_TARGET;
    }

    g_dl.crc = crc32_update(g_dl.crc, data, n);
    g_dl.received += n;
    return PROTO_ERR_OK;
}

static uint8_t dl_end(void)
{
    if (!g_dl.active)
        return PROTO_ERR_STATE;

    uint8_t result = PROTO_ERR_OK;
    if (g_dl.received != g_dl.size)
        result = PROTO_ERR_SIZE;
    else if (g_dl.crc != g_dl.expect_crc)
        result = PROTO_ERR_CRC;

    if (g_dl.file_open) {
        if (result == PROTO_ERR_OK)
            f_sync(&g_dl.file);
        f_close(&g_dl.file);
        g_dl.file_open = 0;
    }
    g_dl.active = 0;
    return result;
}

// ---------------------------------------------------------------------------
// Command dispatch
// ---------------------------------------------------------------------------
static void handle_key(const uint8_t *p, uint16_t len)
{
    if (len < 4)
        return;
    uint8_t action = p[0];
    uint8_t scan = p[1];
    uint8_t ascii = p[2];
    uint8_t mods = p[3];
    uint8_t base = (uint8_t)(scan & 0x7F);

    // Modifiers are host state only. The 8086tiny BIOS queues left Shift
    // (2Ah) into the guest keyboard buffer, where DOS sees an unknown
    // extended key and beeps. Update the BDA shift flags and drop the event.
    if (base == 0x2A || base == 0x36 || base == 0x1D || base == 0x38) {
        emu_kbd_host_mods(mods);
        return;
    }

    if (action)
        emu_kbd_inject(ascii, scan);
    else
        emu_kbd_inject(0, (uint8_t)(scan | 0x80));
}

static void handle_text(const uint8_t *p, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        uint8_t c = p[i];
        if (c == '\n')
            c = '\r';
        emu_kbd_inject(c, 0);
    }
}

static void send_status(uint8_t seq)
{
    emu_status_t st;
    emu_get_status(&st);

    uint8_t b[64];
    wr32(b + 0, st.fw_version);
    wr32(b + 4, st.uptime_ms);
    wr32(b + 8, st.mips_x10);
    wr16(b + 12, st.cs);
    wr16(b + 14, st.ip);
    wr16(b + 16, st.ax);
    wr16(b + 18, st.bx);
    wr16(b + 20, st.cx);
    wr16(b + 22, st.dx);
    b[24] = st.video_mode;
    b[25] = st.video_graphics;
    b[26] = st.running;
    b[27] = st.paused;
    wr16(b + 28, (uint16_t)st.mouse_x);
    wr16(b + 30, (uint16_t)st.mouse_y);
    b[32] = st.mouse_buttons;
    b[33] = st.card_present;
    wr32(b + 34, st.card_blocks);
    wr32(b + 38, (uint32_t)st.battery_mv);
    b[42] = g_mode;
    b[43] = (uint8_t)((con_head + CON_SIZE - con_tail) % CON_SIZE);
    b[44] = uart_rx_overflow_count() > 255 ? 255 : (uint8_t)uart_rx_overflow_count();
    wr32(b + 45, st.mips_x100);          // ~1 s window, 0.01 MIPS units
    b[49] = emu_sound_activity();        // bit0 buzzer, 1 SB, 2 AdLib, 3 Covox
    b[50] = proto_status_hz();        // info refresh rate the host should use
    memset(b + 51, 0, 3);

    // Training results (STATUS v2): TF transport and the speeds found at boot.
    const sd_speed_t *sd = sd_speed_info();
    b[54] = (uint8_t)sd->bus;
    b[55] = (uint8_t)(sd->bus == SD_BUS_SDIO ? sd->wide : sd->spi_delay);
    wr16(b + 56, (uint16_t)sd->clk_khz);
    wr16(b + 58, (uint16_t)sd->read_kbps);
    const sram_info_t *si = sram_info();
    wr16(b + 60, si->read_mbs);
    wr16(b + 62, si->write_mbs);

    send_frame(PROTO_T_STATUS, seq, b, 64);
}

// Lite-only status: panel/zoom/viewport and board health, 24 bytes.
static void send_lite_status(uint8_t seq)
{
    uint8_t b[24];
    int vx = 0, vy = 0, sw = 0, sh = 0;
    emu_video_view(&vx, &vy);
    emu_video_source_size(&sw, &sh);

    b[0] = (uint8_t)emu_video_scale_mode();
    b[1] = (uint8_t)emu_video_div();
    wr16(b + 2, (uint16_t)vx);
    wr16(b + 4, (uint16_t)vy);
    wr16(b + 6, (uint16_t)sw);
    wr16(b + 8, (uint16_t)sh);
    b[10] = (uint8_t)emu_video_adapter();
    b[11] = lcd_ok() ? 1 : 0;
    b[12] = sram_present() ? 1 : 0;
    b[13] = storage_is_mounted() ? 1 : 0;
    wr32(b + 14, g_cpu_insn_count);
    wr32(b + 18, emu_video_frames());
    wr16(b + 22, (uint16_t)emu_video_fps());

    send_frame(PROTO_T_LITE_STATUS, seq, b, sizeof(b));
}

// PROTO_T_VIEW: zoom / viewport / info strip control.
static uint8_t handle_view(const uint8_t *p, uint16_t len)
{
    if (len < 1)
        return PROTO_ERR_SIZE;

    switch (p[0]) {
    case PROTO_VIEW_SCALE:
        if (len < 2)
            return PROTO_ERR_SIZE;
        emu_video_set_scale(p[1] > EMU_SCALE_FILL ? 0 : p[1]);
        return PROTO_ERR_OK;

    case PROTO_VIEW_PAN:
        if (len < 5)
            return PROTO_ERR_SIZE;
        emu_video_pan((int16_t)rd16(p + 1), (int16_t)rd16(p + 3));
        return PROTO_ERR_OK;

    case PROTO_VIEW_ABS:
        if (len < 5)
            return PROTO_ERR_SIZE;
        emu_video_set_view(rd16(p + 1), rd16(p + 3));
        return PROTO_ERR_OK;

    case PROTO_VIEW_HOME:
        emu_video_set_view(0, 0);
        return PROTO_ERR_OK;

    case PROTO_VIEW_CYCLE:
        emu_video_set_scale((emu_video_scale_mode() + 1) % 5);
        return PROTO_ERR_OK;

    case PROTO_VIEW_OSD:
        emu_osd_set_enable(!emu_osd_enabled());
        emu_video_force_full();
        return PROTO_ERR_OK;

    default:
        return PROTO_ERR_RANGE;
    }
}

void proto_set_status_hz(uint8_t hz)
{
    if (hz != 0 && hz != 1 && hz != 2 && hz != 5 && hz != 10)
        hz = 1;
    g_status_hz = hz;
}

uint8_t proto_status_hz(void)
{
    return g_status_hz;
}

void proto_set_cmd_poll_ms(uint8_t ms)
{
    if (ms != 0 && ms != 1 && ms != 2 && ms != 5)
        ms = 0;
    g_cmd_poll_ms = ms;
    g_cmd_last_ms = millis();
}

uint8_t proto_cmd_poll_ms(void)
{
    return g_cmd_poll_ms;
}

static void dispatch(uint8_t type, uint8_t seq, const uint8_t *p, uint16_t len)
{
    switch (type) {
    case PROTO_T_HELLO: {
        uint8_t b[14];
        wr32(b + 0, 0x00010000u);
        wr32(b + 4, 0x000001FFu);      // features: bit8 = VIEW/BEEP/LITE_STATUS
        wr16(b + 8, PROTO_MAX_PAYLOAD);
        b[10] = g_mode;
        b[11] = 1;                       // protocol version
        b[12] = 0;
        b[13] = 0;
        send_frame(PROTO_T_HELLO_ACK, seq, b, sizeof(b));
        break;
    }

    case PROTO_T_PING: {
        uint8_t b[12];
        uint32_t cookie = len >= 4 ? rd32(p) : 0;
        wr32(b + 0, cookie);
        wr32(b + 4, millis());
        wr32(b + 8, emu_mips() / 100000u);
        send_frame(PROTO_T_PONG, seq, b, sizeof(b));
        break;
    }

    case PROTO_T_SET_MODE:
        if (len >= 1) {
            proto_set_mode(p[0]);
            send_ack(seq, type, PROTO_ERR_OK);
        } else {
            send_ack(seq, type, PROTO_ERR_SIZE);
        }
        break;

    case PROTO_T_GET_STATUS:
        send_status(seq);
        break;

    case PROTO_T_KEY:
        handle_key(p, len);
        send_ack(seq, type, PROTO_ERR_OK);
        break;

    case PROTO_T_MOUSE_REL:
        if (len >= 6) {
            emu_mouse_move_rel((int16_t)rd16(p), (int16_t)rd16(p + 2));
            emu_mouse_set_buttons(p[5] & 7);
            send_ack(seq, type, PROTO_ERR_OK);
        } else {
            send_ack(seq, type, PROTO_ERR_SIZE);
        }
        break;

    case PROTO_T_MOUSE_ABS:
        if (len >= 5) {
            emu_mouse_move_abs((int)rd16(p), (int)rd16(p + 2));
            emu_mouse_set_buttons(p[4] & 7);
            send_ack(seq, type, PROTO_ERR_OK);
        } else {
            send_ack(seq, type, PROTO_ERR_SIZE);
        }
        break;

    case PROTO_T_TEXT:
        handle_text(p, len);
        send_ack(seq, type, PROTO_ERR_OK);
        break;

    case PROTO_T_KEY_RELEASE:
        emu_mouse_set_buttons(0);
        send_ack(seq, type, PROTO_ERR_OK);
        break;

    case PROTO_T_DISK: {
        if (len < 2) { send_ack(seq, type, PROTO_ERR_SIZE); break; }
        uint8_t sub = p[0];
        if (sub == 0) {
            emu_set_boot_order(p[1]);
            send_ack(seq, type, PROTO_ERR_OK);
        } else if (sub == 1) {
            emu_set_write_protect(p[1]);
            send_ack(seq, type, PROTO_ERR_OK);
        } else if (sub == 2) {
            char path[128];
            uint16_t n = (uint16_t)(len - 2);
            if (n >= sizeof(path)) n = sizeof(path) - 1;
            memcpy(path, p + 2, n);
            path[n] = 0;
            int ok = emu_swap_disk(p[1], path) == 0;
            send_ack(seq, type, ok ? PROTO_ERR_OK : PROTO_ERR_IO);
        } else if (sub == 3) {
            // Cycle to the next *.IMG in /STM86/IMAGES for the drive in p[1]
            // (0 = C:, 1 = A:) - used by the host management menu.
            if (len < 2) { send_ack(seq, type, PROTO_ERR_SIZE); break; }
            int drive = p[1] ? 1 : 0;
            int ok = storage_is_mounted() && storage_cycle_image(drive) == 0;
            if (ok) {
                char m[40];
                snprintf(m, sizeof(m), "%c: %s", drive ? 'A' : 'C',
                         storage_image_name(drive));
                proto_log(m);
            }
            send_ack(seq, type, ok ? PROTO_ERR_OK : PROTO_ERR_IO);
        } else {
            send_ack(seq, type, PROTO_ERR_RANGE);
        }
        break;
    }

    case PROTO_T_PAUSE:
        if (len < 1) { send_ack(seq, type, PROTO_ERR_SIZE); break; }
        emu_set_paused(p[0] ? 1 : 0);
        send_ack(seq, type, PROTO_ERR_OK);
        break;

    case PROTO_T_DOS_VER:
        if (len < 1) { send_ack(seq, type, PROTO_ERR_SIZE); break; }
        emu_int_set_dos_version(p[0] > 4 ? 0 : p[0]);
        send_ack(seq, type, PROTO_ERR_OK);
        break;

    case PROTO_T_SOUND:
        if (len < 4) { send_ack(seq, type, PROTO_ERR_SIZE); break; }
        emu_sound_set_enable(p[0], p[1], p[2], p[3]);
        if (len >= 5)
            emu_sound_set_volume(p[4]);
        send_ack(seq, type, PROTO_ERR_OK);
        break;

    case PROTO_T_VIDEO:
        if (len < 1) { send_ack(seq, type, PROTO_ERR_SIZE); break; }
        emu_video_set_adapter(p[0] > 6 ? 0 : p[0]);
        if (len >= 2)
            emu_video_set_mode(p[1]);
        send_ack(seq, type, PROTO_ERR_OK);
        break;

    case PROTO_T_VIEW: {
        uint8_t r = handle_view(p, len);
        send_ack(seq, type, r);
        send_lite_status(seq);
        break;
    }

    case PROTO_T_BEEP:
        if (len < 4) { send_ack(seq, type, PROTO_ERR_SIZE); break; }
        beep_for(rd16(p), rd16(p + 2));
        send_ack(seq, type, PROTO_ERR_OK);
        break;

    case PROTO_T_SAVE_STATE:
    case PROTO_T_LOAD_STATE: {
        char path[128];
        uint16_t n = len;
        if (n >= sizeof(path)) n = sizeof(path) - 1;
        if (n) memcpy(path, p, n);
        path[n] = 0;
        if (!path[0])
            strcpy(path, "/STM86/SAVES/AUTO.S86");
        int ok;
        if (type == PROTO_T_SAVE_STATE)
            ok = emu_state_save(path) == 0;
        else
            ok = emu_state_load(path) == 0;
        send_ack(seq, type, ok ? PROTO_ERR_OK : PROTO_ERR_IO);
        break;
    }

    case PROTO_T_COM_RX:
        for (uint16_t i = 0; i < len; i++)
            emu_serial_rx_from_host(p[i]);
        send_ack(seq, type, PROTO_ERR_OK);
        break;

    case PROTO_T_MEM_WRITE:
        if (len >= 4) {
            emu_load_mem(rd32(p), p + 4, (uint32_t)len - 4);
            send_ack(seq, type, PROTO_ERR_OK);
        } else {
            send_ack(seq, type, PROTO_ERR_SIZE);
        }
        break;

    case PROTO_T_MEM_READ: {
        if (len < 6) { send_ack(seq, type, PROTO_ERR_SIZE); break; }
        uint32_t addr = rd32(p);
        uint16_t n = rd16(p + 4);
        if (n > PROTO_MAX_PAYLOAD - 4) n = PROTO_MAX_PAYLOAD - 4;
        uint8_t b[PROTO_MAX_PAYLOAD];
        wr32(b, addr);
        mem_block_read(addr, b + 4, n);
        send_frame(PROTO_T_MEM_DATA, seq, b, (uint16_t)(n + 4));
        break;
    }

    case PROTO_T_EXEC:
        if (len >= 4) {
            emu_set_cs_ip(rd16(p), rd16(p + 2));
            emu_set_paused(0);
            send_ack(seq, type, PROTO_ERR_OK);
        } else {
            send_ack(seq, type, PROTO_ERR_SIZE);
        }
        break;

    case PROTO_T_GET_TEXT:
    case PROTO_T_GET_CGA: {
        if (len < 4) { send_ack(seq, type, PROTO_ERR_SIZE); break; }
        uint16_t off = rd16(p);
        uint16_t n = rd16(p + 2);
        uint32_t limit = (type == PROTO_T_GET_TEXT) ? 4000u : 16384u;
        if (off >= limit) { send_ack(seq, type, PROTO_ERR_RANGE); break; }
        if ((uint32_t)off + n > limit) n = (uint16_t)(limit - off);
        if (n > PROTO_MAX_PAYLOAD - 4) n = PROTO_MAX_PAYLOAD - 4;
        uint8_t b[PROTO_MAX_PAYLOAD];
        wr16(b, off);
        wr16(b + 2, n);
        mem_block_read(0xB8000u + off, b + 4, n);
        send_frame(type == PROTO_T_GET_TEXT ? PROTO_T_TEXT_DATA : PROTO_T_CGA_DATA,
                   seq, b, (uint16_t)(n + 4));
        break;
    }

    case PROTO_T_RESET:
        emu_reset();
        if (g_mode == PROTO_MODE_ISP)
            emu_set_paused(1);
        send_ack(seq, type, PROTO_ERR_OK);
        break;

    case PROTO_T_DL_BEGIN: {
        uint8_t r = dl_begin(p, len);
        send_ack(seq, type, r);
        break;
    }
    case PROTO_T_DL_DATA: {
        uint8_t r = dl_data(p, len);
        send_ack(seq, type, r);
        break;
    }
    case PROTO_T_DL_END: {
        uint8_t r = dl_end();
        send_ack(seq, type, r);
        break;
    }
    case PROTO_T_DL_ABORT:
        dl_abort();
        send_ack(seq, type, PROTO_ERR_OK);
        break;

    default:
        send_ack(seq, type, PROTO_ERR_TARGET);
        break;
    }
}

// ---------------------------------------------------------------------------
// RX parser
// ---------------------------------------------------------------------------
static void feed_byte(uint8_t b)
{
    rx_last_ms = millis();
    switch (rx_state) {
    case RX_SYNC1:
        if (b == PROTO_SOF1) {
            rx_state = RX_SYNC2;
            rx_sync_ms = millis();
        } else {
            raw_input(b);
        }
        break;

    case RX_SYNC2:
        if (b == PROTO_SOF2) {
            rx_state = RX_HDR;
            rx_hdr_n = 0;
        } else {
            raw_input(PROTO_SOF1);
            rx_state = RX_SYNC1;
            feed_byte(b);
        }
        break;

    case RX_HDR:
        rx_hdr[rx_hdr_n++] = b;
        if (rx_hdr_n == sizeof(rx_hdr)) {
            if (rx_hdr[0] != PROTO_VER) {
                rx_state = RX_SYNC1;
                break;
            }
            rx_len = (uint16_t)(rx_hdr[3] | (rx_hdr[4] << 8));
            if (rx_len > PROTO_MAX_PAYLOAD) {
                rx_state = RX_SYNC1;
                break;
            }
            rx_pay_n = 0;
            rx_state = rx_len ? RX_PAYLOAD : RX_CRC_L;
        }
        break;

    case RX_PAYLOAD:
        rx_pay[rx_pay_n++] = b;
        if (rx_pay_n >= rx_len)
            rx_state = RX_CRC_L;
        break;

    case RX_CRC_L:
        rx_crc_lo = b;
        rx_state = RX_CRC_H;
        break;

    case RX_CRC_H: {
        uint16_t got = (uint16_t)(rx_crc_lo | (b << 8));
        uint16_t crc = crc16_update(0xFFFF, rx_hdr, sizeof(rx_hdr));
        crc = crc16_update(crc, rx_pay, rx_len);
        if (crc == got)
            dispatch(rx_hdr[1], rx_hdr[2], rx_pay, rx_len);
        rx_state = RX_SYNC1;
        break;
    }
    }
}

// ---------------------------------------------------------------------------
// Public
// ---------------------------------------------------------------------------
void proto_init(void)
{
    g_mode = PROTO_MODE_TERM;
    g_proto_mode_mirror = PROTO_MODE_TERM;
    rx_state = RX_SYNC1;
    con_head = con_tail = 0;
    con_last = 0;
    com_tx_head = com_tx_tail = 0;
    memset(&g_dl, 0, sizeof(g_dl));
    rx_pay_n = 0;
}

void proto_set_mode(uint8_t mode)
{
    if (mode > PROTO_MODE_ISP)
        return;
    g_mode = mode;
    g_proto_mode_mirror = mode;
    if (mode == PROTO_MODE_ISP) {
        con_head = con_tail = 0;
        emu_set_paused(1);
    } else {
        emu_set_paused(0);
    }
}

uint8_t proto_mode(void) { return g_mode; }

void proto_poll(void)
{
    // Keep the UART RX ring drained even when command parsing is throttled,
    // otherwise Renode's single-byte USART model would overwrite bytes.
    uart_poll_rx();
    uint32_t now = millis();
    if (g_cmd_poll_ms && now - g_cmd_last_ms < g_cmd_poll_ms) {
        proto_console_flush();
        com_flush();
        return;
    }
    g_cmd_last_ms = now;

    uint8_t buf[64];
    int n = 0;
    int b;
    while (n < (int)sizeof(buf) && (b = uart_read_byte()) >= 0)
        buf[n++] = (uint8_t)b;
    for (int i = 0; i < n; i++)
        feed_byte(buf[i]);

    // Incomplete sync byte timeout.
    if (rx_state == RX_SYNC2 && (millis() - rx_sync_ms) > 50) {
        raw_input(PROTO_SOF1);
        rx_state = RX_SYNC1;
    }

    // Abort a partial frame after a gap so one lost byte cannot swallow the
    // next complete frame. The timeout is generous because the test harness
    // paces bytes slowly through Renode's single-byte UART model.
    if (rx_state != RX_SYNC1 && (millis() - rx_last_ms) > 3000) {
        rx_state = RX_SYNC1;
    }

    proto_console_flush();
    com_flush();
}
