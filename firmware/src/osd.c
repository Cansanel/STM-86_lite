// ============================================================================
// STM-86 LITE firmware OSD / system menu
// ----------------------------------------------------------------------------
// A black-and-white menu composited into the guest panel rows by the
// presenter, so the emulator keeps running and updating outside the menu while
// it is open. The CPU/hardware error dialog still pauses the guest and owns
// the panel while shown.
//
//   F12 (host) / KEY_UP long   open / close
//   Up / Down                  select item        (board: KEY0)
//   Left / Right               change value       (board: KEY1)
//   Enter                      activate / submenu (board: KEY_UP short)
//   Esc                        back (root: close) (board: KEY0 long)
//
// The same file keeps the guest CPU fault report used by stm86_cpu.c.
// ============================================================================
#include <stdio.h>
#include <string.h>
#include "board.h"
#include "osd.h"
#include "osk.h"
#include "bsp/bsp_lcd.h"
#include "bsp/bsp_beep.h"
#include "bsp/bsp_sdcard.h"
#include "bsp/bsp_sram.h"
#include "bsp/storage.h"
#include "emu/emu.h"
#include "emu/emu_int.h"
#include "emu/emu_mouse.h"
#include "emu/emu_osd.h"
#include "emu/emu_sound.h"
#include "emu/emu_state.h"
#include "emu/emu_video.h"
#include "emu/stm86.h"
#include "proto/proto.h"

extern const unsigned char g_font8x8[256][8];

#define STATE_PATH "/STM86/SAVES/AUTO.S86"

// 320x240 panel: a compact 240x112 box leaves room for the on-screen
// keyboard below it, so opening/closing the menu never disturbs the OSK.
#define OSD_X        4
#define OSD_Y        4
#define OSD_W        240
#define OSD_H        112
#define OSD_ROW0     (OSD_Y + 19)
#define OSD_ROW_H    11
#define OSD_ROWS     8
#define OSD_PAGE_MAX 16
#define OSD_TITLE_Y  (OSD_Y + 4)
#define OSD_SEP1_Y   (OSD_Y + 16)
#define OSD_BTN_W    14
#define OSD_BTN_H    12
#define OSD_BTN_Y    (OSD_Y + 2)
#define OSD_BTN_CLOSE_X (OSD_X + OSD_W - 4 - OSD_BTN_W)
#define OSD_BTN_BACK_X  (OSD_BTN_CLOSE_X - 2 - OSD_BTN_W)
#define OSD_TITLE_CHARS 24

// Scroll arrows on the right edge of the list area, shown only when the list
// has more entries than the eight visible rows.
#define OSD_SCROLL_W    12
#define OSD_SCROLL_H    12
#define OSD_SCROLL_X    (OSD_X + OSD_W - 4 - OSD_SCROLL_W)
#define OSD_SCROLL_BOTTOM (OSD_ROW0 + OSD_ROWS * OSD_ROW_H - 2)
#define OSD_SCROLL_DOWN_Y (OSD_SCROLL_BOTTOM - OSD_SCROLL_H + 1)
#define OSD_SHADOW_END   (OSD_Y + OSD_H + 3)

#define BR_VIS       8
#define BR_PATH_MAX  64

#define CLR_BG 0x0000
#define CLR_FG 0xFFFF

// ---------------------------------------------------------------------------
// Menu model
// ---------------------------------------------------------------------------
enum { PG_ROOT, PG_DISPLAY, PG_DISK, PG_SYS, PG_BROWSE, PG_ABOUT, PG_INFO,
       PG_COUNT };

enum {
    IT_DISPLAY, IT_ADAPTER, IT_ZOOM, IT_VIEWX, IT_VIEWY, IT_HOME, IT_REFRESH,
    IT_DISKS, IT_SYS, IT_PAUSE, IT_RESET, IT_SAVE, IT_LOAD,
    IT_AIMG, IT_CIMG, IT_BOOT, IT_AWP, IT_CWP,
    IT_DOSVER, IT_BEEP, IT_SHOWFAULT, IT_TOUCHCAL, IT_ABOUT, IT_INFO,
    IT_SHOWMIPS, IT_SHOWFPS, IT_SHOWCSIP, IT_OSKALPHA, IT_OSKSIZE,
    IT_MOUSE, IT_TOUCHMOUSE,
    IT_COUNT
};

static const char *const g_labels[IT_COUNT] = {
    "DISPLAY",
    "VIDEO ADAPTER", "ZOOM", "VIEW X", "VIEW Y", "VIEW HOME", "REFRESH RATE",
    "DISK IMAGES", "SYSTEM", "PAUSE EMULATION", "RESET EMULATOR",
    "SAVE STATE", "LOAD STATE",
    "DRIVE A IMAGE", "DRIVE C IMAGE", "BOOT ORDER", "A: WRITE PROTECT",
    "C: WRITE PROTECT",
    "DOS VERSION", "BEEPER", "SHOW CPU ERRORS", "TOUCH CALIBRATION", "ABOUT",
    "INFO",
    "MIPS DISPLAY", "FPS DISPLAY", "CS:IP DISPLAY", "OSK OPACITY", "OSK SIZE",
    "MOUSE", "TOUCH MOUSE"
};

static const uint8_t g_page_items[PG_COUNT][OSD_PAGE_MAX] = {
    { IT_DISPLAY, IT_DISKS, IT_SYS, IT_PAUSE, IT_RESET, IT_SAVE, IT_LOAD },
    { IT_ADAPTER, IT_ZOOM, IT_VIEWX, IT_VIEWY, IT_HOME, IT_REFRESH },
    { IT_AIMG, IT_CIMG, IT_BOOT, IT_AWP, IT_CWP },
    { IT_DOSVER, IT_BEEP, IT_SHOWMIPS, IT_SHOWFPS, IT_SHOWCSIP,
      IT_OSKALPHA, IT_OSKSIZE, IT_MOUSE, IT_TOUCHMOUSE,
      IT_SHOWFAULT, IT_TOUCHCAL, IT_ABOUT, IT_INFO },
    { 0 },
    { 0 },
    { 0 },
};

static const uint8_t g_page_count[PG_COUNT] = { 7, 6, 5, 13, 0, 0, 0 };

static const char *const g_page_title[PG_COUNT] = {
    "SYSTEM MENU", "DISPLAY", "DISK IMAGES", "SYSTEM", "SELECT IMAGE",
    "ABOUT", "INFO"
};

static const char *const g_adapter_names[7] = {
    "AUTO", "MDA", "HGC", "CGA", "EGA", "VGA", "MCGA"
};
static const char *const g_zoom_names[5] = { "FIT", "1:1", "1:2", "1:4", "FILL" };
static const char *const g_dos_names[5] = {
    "7.10", "3.30", "5.00", "6.22", "NATIVE"
};
static const uint8_t g_refresh_rates[6] = { 5, 10, 24, 30, 48, 60 };

static int g_open;
static int g_osd_page = PG_ROOT;
static int g_sel;
static int g_top;                 // first visible row of a menu page
static char g_msg[40];
static int g_show_faults = 1;

// SD-card file browser state (directories + *.IMG under the whole card).
static char br_path[BR_PATH_MAX];
static char br_names[BR_VIS][13];
static uint8_t br_isdir[BR_VIS];
static uint8_t br_drive;
static uint8_t br_top;
static uint8_t br_sel;
static uint8_t br_rcount;
static uint8_t br_total;
static uint8_t br_error;

static void osd_title_draw(void);
static void osd_open_page(int page);
static void browse_open(int drive);
static int browse_at_root(void);

// 1-bit menu canvas; the presenter composites it over live guest rows.
#define OSD_CANVAS_STRIDE ((OSD_W + 7) / 8)
static uint8_t g_osd_canvas[OSD_H][OSD_CANVAS_STRIDE];
static uint32_t g_info_ms;

static void osd_canvas_clear(void)
{
    memset(g_osd_canvas, 0, sizeof(g_osd_canvas));
}

static void osd_canvas_dirty(void)
{
    emu_video_force_rows(OSD_Y, OSD_SHADOW_END);
}

static void osd_px(int x, int y, int on)
{
    if (x < OSD_X || x >= OSD_X + OSD_W || y < OSD_Y || y >= OSD_Y + OSD_H)
        return;
    int cx = x - OSD_X;
    int cy = y - OSD_Y;
    uint8_t mask = (uint8_t)(0x80u >> (cx & 7));
    if (on)
        g_osd_canvas[cy][cx >> 3] |= mask;
    else
        g_osd_canvas[cy][cx >> 3] &= (uint8_t)~mask;
}

static void osd_cfill(int x0, int y0, int x1, int y1, uint16_t color)
{
    if (x0 < OSD_X) x0 = OSD_X;
    if (y0 < OSD_Y) y0 = OSD_Y;
    if (x1 >= OSD_X + OSD_W) x1 = OSD_X + OSD_W - 1;
    if (y1 >= OSD_Y + OSD_H) y1 = OSD_Y + OSD_H - 1;
    if (x0 > x1 || y0 > y1)
        return;
    int on = color != 0;
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++)
            osd_px(x, y, on);
}

static void osd_ctext(int x, int y, const char *s, uint16_t fg, uint16_t bg)
{
    if (!s)
        return;
    int fg_on = fg != 0;
    int bg_on = bg != 0;
    while (*s) {
        const unsigned char *rows = g_font8x8[(unsigned char)*s++];
        for (int r = 0; r < 8; r++) {
            unsigned bits = rows[r];
            for (int c = 0; c < 8; c++)
                osd_px(x + c, y + r,
                       (bits & (0x80u >> c)) ? fg_on : bg_on);
        }
        x += 8;
    }
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
static int clamp_i(int v, int lo, int hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void msg_set(const char *m)
{
    int i = 0;
    for (; m && m[i] && i < (int)sizeof(g_msg) - 1; i++)
        g_msg[i] = m[i];
    g_msg[i] = 0;
    if (g_open)
        osd_title_draw();
}

static void msg_clear(void)
{
    if (!g_msg[0])
        return;
    g_msg[0] = 0;
    if (g_open)
        osd_title_draw();
}

static int browse_disp_total(void)
{
    return (int)br_total + (browse_at_root() ? 0 : 1);
}

static int osd_list_total(void)
{
    if (g_osd_page == PG_BROWSE)
        return browse_disp_total();
    return g_page_count[g_osd_page];
}

static int osd_list_top(void)
{
    return (g_osd_page == PG_BROWSE) ? (int)br_top : g_top;
}

static int osd_list_overflow(void)
{
    return osd_list_total() > OSD_ROWS;
}

// Right edge of the row contents: leaves a 12 px column for the scroll arrows
// when the list overflows.
static int osd_content_right(void)
{
    return osd_list_overflow() ? (OSD_SCROLL_X - 2) : (OSD_X + OSD_W - 3);
}

// Keep the selected menu item inside the visible row window.
static void osd_sel_visible(void)
{
    int n = g_page_count[g_osd_page];
    if (g_sel < g_top)
        g_top = g_sel;
    if (g_sel >= g_top + OSD_ROWS)
        g_top = g_sel - OSD_ROWS + 1;
    int max_top = n - OSD_ROWS;
    if (max_top < 0)
        max_top = 0;
    if (g_top > max_top)
        g_top = max_top;
    if (g_top < 0)
        g_top = 0;
}

static int cur_item(void)
{
    int n = g_page_count[g_osd_page];
    if (g_sel < 0 || g_sel >= n)
        return -1;
    return g_page_items[g_osd_page][g_sel];
}

// Value rows change with a left/right tap; the others run their Enter action.
static int item_is_value(int item)
{
    switch (item) {
    case IT_ADAPTER:
    case IT_ZOOM:
    case IT_VIEWX:
    case IT_VIEWY:
    case IT_REFRESH:
    case IT_BOOT:
    case IT_AWP:
    case IT_CWP:
    case IT_DOSVER:
    case IT_BEEP:
    case IT_SHOWFAULT:
    case IT_SHOWMIPS:
    case IT_SHOWFPS:
    case IT_SHOWCSIP:
    case IT_OSKALPHA:
    case IT_OSKSIZE:
    case IT_MOUSE:
    case IT_TOUCHMOUSE:
        return 1;
    default:
        return 0;
    }
}

// ---------------------------------------------------------------------------
// Item values
// ---------------------------------------------------------------------------
static void item_value(int item, char *out, int cap)
{
    int vx = 0, vy = 0;
    switch (item) {
    case IT_ADAPTER:
        snprintf(out, cap, "%s",
                 g_adapter_names[clamp_i(emu_video_adapter(), 0, 6)]);
        break;
    case IT_ZOOM:
        snprintf(out, cap, "%s",
                 g_zoom_names[clamp_i(emu_video_scale_mode(), 0, 4)]);
        break;
    case IT_VIEWX:
        emu_video_view(&vx, &vy);
        snprintf(out, cap, "%d", vx);
        break;
    case IT_VIEWY:
        emu_video_view(&vx, &vy);
        snprintf(out, cap, "%d", vy);
        break;
    case IT_HOME:
    case IT_RESET:
    case IT_SAVE:
    case IT_LOAD:
    case IT_TOUCHCAL:
        snprintf(out, cap, "ENTER");
        break;
    case IT_REFRESH:
        snprintf(out, cap, "%d FPS", emu_video_refresh_rate());
        break;
    case IT_DISPLAY:
    case IT_DISKS:
    case IT_SYS:
    case IT_ABOUT:
    case IT_INFO:
        snprintf(out, cap, "ENTER >");
        break;
    case IT_PAUSE:
        snprintf(out, cap, "%s", emu_is_paused() ? "PAUSED" : "RUN");
        break;
    case IT_AIMG:
        snprintf(out, cap, "%s", storage_has_fd() ? storage_image_name(1) : "-");
        break;
    case IT_CIMG:
        snprintf(out, cap, "%s", storage_has_hd() ? storage_image_name(0) : "-");
        break;
    case IT_BOOT:
        snprintf(out, cap, "%s", emu_boot_order() ? "C:" : "A:");
        break;
    case IT_AWP:
        snprintf(out, cap, "%s",
                 storage_drive_write_protected(1) ? "ON" : "OFF");
        break;
    case IT_CWP:
        snprintf(out, cap, "%s",
                 storage_drive_write_protected(0) ? "ON" : "OFF");
        break;
    case IT_DOSVER:
        snprintf(out, cap, "%s",
                 g_dos_names[clamp_i(emu_int_get_dos_version(), 0, 4)]);
        break;
    case IT_BEEP:
        snprintf(out, cap, "%s", emu_sound_get_master() ? "ON" : "OFF");
        break;
    case IT_SHOWFAULT:
        snprintf(out, cap, "%s", g_show_faults ? "ON" : "OFF");
        break;
    case IT_SHOWMIPS:
        snprintf(out, cap, "%s", emu_osd_enabled() ? "ON" : "OFF");
        break;
    case IT_SHOWFPS:
        snprintf(out, cap, "%s", emu_osd_fps_enabled() ? "ON" : "OFF");
        break;
    case IT_SHOWCSIP:
        snprintf(out, cap, "%s", emu_osd_csip_enabled() ? "ON" : "OFF");
        break;
    case IT_OSKALPHA:
        snprintf(out, cap, "%d%%", osk_get_opacity());
        break;
    case IT_OSKSIZE:
        snprintf(out, cap, "%s", osk_is_large() ? "LARGE" : "SMALL");
        break;
    case IT_MOUSE:
        snprintf(out, cap, "%s", emu_mouse_support_enabled() ? "ON" : "OFF");
        break;
    case IT_TOUCHMOUSE:
        snprintf(out, cap, "%s", emu_mouse_touch_enabled() ? "ON" : "OFF");
        break;
    default:
        snprintf(out, cap, "-");
        break;
    }
}

// ---------------------------------------------------------------------------
// Drawing
// ---------------------------------------------------------------------------
static void hsep(int y)
{
    osd_cfill(OSD_X + 2, y, OSD_X + OSD_W - 3, y, CLR_FG);
}

// Two title-bar buttons: 0 = back arrow, 1 = close X. The arrow and X are
// drawn as pixel icons (no text).
static void osd_button_draw(int x0, int close_icon)
{
    static const uint8_t arrow_bits[8] = {
        0x00, 0x30, 0x60, 0xFF, 0xFF, 0x60, 0x30, 0x00
    };
    static const uint8_t close_bits[8] = {
        0xC3, 0x66, 0x3C, 0x18, 0x18, 0x3C, 0x66, 0xC3
    };
    int y0 = OSD_BTN_Y;
    osd_cfill(x0, y0, x0 + OSD_BTN_W - 1, y0 + OSD_BTN_H - 1, CLR_FG);
    osd_cfill(x0 + 1, y0 + 1, x0 + OSD_BTN_W - 2, y0 + OSD_BTN_H - 2, CLR_BG);
    int ox = x0 + (OSD_BTN_W - 8) / 2;
    int oy = y0 + (OSD_BTN_H - 8) / 2;
    const uint8_t *bits = close_icon ? close_bits : arrow_bits;
    for (int r = 0; r < 8; r++) {
        for (int c = 0; c < 8; c++) {
            if (bits[r] & (0x80u >> c))
                osd_px(ox + c, oy + r, 1);
        }
    }
}

// Plain white-on-black title (not inverted) with the back/close buttons on
// the right. A transient message replaces the title text.
static void osd_title_draw(void)
{
    osd_cfill(OSD_X + 1, OSD_Y + 1, OSD_X + OSD_W - 2, OSD_SEP1_Y - 1, CLR_BG);

    char show[OSD_TITLE_CHARS + 1];
    if (g_msg[0]) {
        int n = (int)strlen(g_msg);
        if (n > OSD_TITLE_CHARS)
            n = OSD_TITLE_CHARS;
        memcpy(show, g_msg, (size_t)n);
        show[n] = 0;
    } else if (g_osd_page == PG_BROWSE) {
        if (br_error) {
            strcpy(show, "NO SD CARD");
        } else {
            char tmp[BR_PATH_MAX + 8];
            snprintf(tmp, sizeof(tmp), "%c:%s", br_drive ? 'A' : 'C', br_path);
            int n = (int)strlen(tmp);
            if (n <= OSD_TITLE_CHARS) {
                memcpy(show, tmp, (size_t)n + 1);
            } else {
                // Keep the drive prefix and the deepest part of the path.
                int tail = OSD_TITLE_CHARS - 5;
                show[0] = tmp[0];
                show[1] = tmp[1];
                show[2] = '.';
                show[3] = '.';
                show[4] = '.';
                memcpy(show + 5, tmp + n - tail, (size_t)tail);
                show[OSD_TITLE_CHARS] = 0;
            }
        }
    } else {
        const char *src = g_page_title[g_osd_page];
        int n = (int)strlen(src);
        if (n > OSD_TITLE_CHARS)
            n = OSD_TITLE_CHARS;
        memcpy(show, src, (size_t)n);
        show[n] = 0;
    }

    osd_ctext(OSD_X + 6, OSD_TITLE_Y, show, CLR_FG, CLR_BG);
    osd_button_draw(OSD_BTN_BACK_X, 0);
    osd_button_draw(OSD_BTN_CLOSE_X, 1);
    osd_canvas_dirty();
}

static void osd_row_draw_view(int view_idx)
{
    int y = OSD_ROW0 + view_idx * OSD_ROW_H;
    int right = osd_content_right();
    osd_cfill(OSD_X + 2, y, right, y + OSD_ROW_H - 2, CLR_BG);
    int idx = g_top + view_idx;
    if (idx < 0 || idx >= g_page_count[g_osd_page])
        return;

    int item = g_page_items[g_osd_page][idx];
    int sel = (idx == g_sel);
    uint16_t fg = sel ? CLR_BG : CLR_FG;
    uint16_t bg = sel ? CLR_FG : CLR_BG;
    if (sel)
        osd_cfill(OSD_X + 2, y, right, y + OSD_ROW_H - 2, CLR_FG);

    osd_ctext(OSD_X + 6, y + 2, g_labels[item], fg, bg);

    char val[20];
    item_value(item, val, sizeof(val));
    int len = (int)strlen(val);
    int x = right - 3 - len * 8;
    osd_ctext(x, y + 2, val, fg, bg);
}

static void osd_draw_browse(void)
{
    int right = osd_content_right();
    for (int i = 0; i < OSD_ROWS && i < br_rcount; i++) {
        int y = OSD_ROW0 + i * OSD_ROW_H;
        int sel = ((int)br_top + i == (int)br_sel);
        uint16_t fg = sel ? CLR_BG : CLR_FG;
        uint16_t bg = sel ? CLR_FG : CLR_BG;
        osd_cfill(OSD_X + 2, y, right, y + OSD_ROW_H - 2, bg);
        osd_ctext(OSD_X + 6, y + 2, br_names[i], fg, bg);
        if (br_isdir[i])
            osd_ctext(right - 3 - 3 * 8, y + 2, "DIR", fg, bg);
    }
}

// Small framed button with an up/down arrow icon for the list scrollbar.
static void osd_scroll_button_draw(int x0, int y0, int up)
{
    static const uint8_t up_bits[8] = {
        0x00, 0x18, 0x3C, 0x7E, 0xFF, 0x18, 0x18, 0x00
    };
    static const uint8_t down_bits[8] = {
        0x00, 0x18, 0x18, 0xFF, 0x7E, 0x3C, 0x18, 0x00
    };
    osd_cfill(x0, y0, x0 + OSD_SCROLL_W - 1, y0 + OSD_SCROLL_H - 1, CLR_FG);
    osd_cfill(x0 + 1, y0 + 1, x0 + OSD_SCROLL_W - 2,
              y0 + OSD_SCROLL_H - 2, CLR_BG);
    int ox = x0 + (OSD_SCROLL_W - 8) / 2;
    int oy = y0 + (OSD_SCROLL_H - 8) / 2;
    const uint8_t *bits = up ? up_bits : down_bits;
    for (int r = 0; r < 8; r++) {
        for (int c = 0; c < 8; c++) {
            if (bits[r] & (0x80u >> c))
                osd_px(ox + c, oy + r, 1);
        }
    }
}

// Right-side scrollbar: up/down arrow buttons plus a track and thumb.
static void osd_draw_scroll(void)
{
    if (!osd_list_overflow())
        return;
    osd_scroll_button_draw(OSD_SCROLL_X, OSD_ROW0, 1);
    osd_scroll_button_draw(OSD_SCROLL_X, OSD_SCROLL_DOWN_Y, 0);

    int y0 = OSD_ROW0 + OSD_SCROLL_H + 2;
    int y1 = OSD_SCROLL_DOWN_Y - 3;
    int cx = OSD_SCROLL_X + OSD_SCROLL_W / 2;
    if (y1 < y0)
        return;
    int track_h = y1 - y0 + 1;
    osd_cfill(cx, y0, cx, y1, CLR_FG);

    int total = osd_list_total();
    int max_top = total - OSD_ROWS;
    if (max_top <= 0)
        return;
    int thumb_h = (track_h * OSD_ROWS) / total;
    if (thumb_h < 6)
        thumb_h = 6;
    if (thumb_h > track_h)
        thumb_h = track_h;
    int top = osd_list_top();
    if (top > max_top)
        top = max_top;
    int thumb_y = y0 + ((track_h - thumb_h) * top) / max_top;
    int tx0 = cx - 2;
    if (tx0 < OSD_SCROLL_X + 1)
        tx0 = OSD_SCROLL_X + 1;
    int tx1 = tx0 + 3;
    if (tx1 > OSD_SCROLL_X + OSD_SCROLL_W - 2)
        tx1 = OSD_SCROLL_X + OSD_SCROLL_W - 2;
    osd_cfill(tx0, thumb_y, tx1, thumb_y + thumb_h - 1, CLR_FG);
}

static void osd_info_row_h(int row, int row_h, const char *label,
                           const char *value)
{
    int y = OSD_ROW0 + row * row_h;
    osd_ctext(OSD_X + 6, y + 2, label, CLR_FG, CLR_BG);
    osd_ctext(OSD_X + 6 + 11 * 8, y + 2, value, CLR_FG, CLR_BG);
}

static void osd_info_row(int row, const char *label, const char *value)
{
    osd_info_row_h(row, OSD_ROW_H, label, value);
}

// INFO fits nine rows in the content area with 10 px row pitch.
#define INFO_ROW_H 10

static void osd_draw_about(void)
{
    char buf[16];
    uint32_t blocks = storage_card_blocks();
    if (!storage_is_mounted() || blocks == 0)
        strcpy(buf, "N/A");
    else
        snprintf(buf, sizeof(buf), "%u MB", (unsigned)(blocks / 2048u));

    osd_info_row(0, "EMULATOR", "STM86 LITE");
    osd_info_row(1, "FIRMWARE", "R62");
    osd_info_row(2, "PLATFORM", "STM32F429ZGT6");
    osd_info_row(3, "SRAM INT", "192K + CCM 64K");
    osd_info_row(4, "SRAM EXT", "1024 KB");
    osd_info_row(5, "TF CARD", buf);
    osd_info_row(6, "AUTHOR", "CANSANEL");
}

static void osd_draw_info(void)
{
    osd_cfill(OSD_X + 2, OSD_ROW0, OSD_X + OSD_W - 3, OSD_Y + OSD_H - 2,
              CLR_BG);

    char v[20];
    if (storage_is_mounted()) {
        int bus = sd_bus();
        const char *bn = bus == SD_BUS_SDIO ? "SDIO"
                       : bus == SD_BUS_SPI ? "SPI" : "?";
        snprintf(v, sizeof(v), "%s %u MB", bn,
                 (unsigned)(storage_card_blocks() / 2048u));
    } else if (storage_init_result() == STORAGE_ERR_NO_CARD) {
        strcpy(v, "NO CARD");
    } else if (storage_init_result() == STORAGE_ERR_CARD) {
        strcpy(v, "CARD ERROR");
    } else {
        strcpy(v, "NOT MOUNTED");
    }
    osd_info_row_h(0, INFO_ROW_H, "TF CARD", v);

    uint32_t rk = 0, wk = 0;
    if (storage_is_mounted()) {
        const sd_speed_t *sp = sd_speed_info();
        rk = sp ? sp->read_kbps : 0;
        wk = storage_sd_write_kbps();
    }
    if (rk)
        snprintf(v, sizeof(v), "%u KB/s", (unsigned)rk);
    else
        strcpy(v, "N/A");
    osd_info_row_h(1, INFO_ROW_H, "TF READ", v);

    if (wk)
        snprintf(v, sizeof(v), "%u KB/s", (unsigned)wk);
    else
        strcpy(v, "N/A");
    osd_info_row_h(2, INFO_ROW_H, "TF WRITE", v);

    const sram_info_t *si = sram_info();
    snprintf(v, sizeof(v), "%u MB/s", (unsigned)(si ? si->read_mbs : 0));
    osd_info_row_h(3, INFO_ROW_H, "SRAM READ", v);
    snprintf(v, sizeof(v), "%u MB/s", (unsigned)(si ? si->write_mbs : 0));
    osd_info_row_h(4, INFO_ROW_H, "SRAM WRITE", v);

    emu_status_t st;
    emu_get_status(&st);
    snprintf(v, sizeof(v), "%u.%02u MIPS",
             (unsigned)(st.mips_x100 / 100u),
             (unsigned)(st.mips_x100 % 100u));
    osd_info_row_h(5, INFO_ROW_H, "MIPS", v);
    snprintf(v, sizeof(v), "%04X:%04X", (unsigned)st.cs, (unsigned)st.ip);
    osd_info_row_h(6, INFO_ROW_H, "CS:IP", v);
    snprintf(v, sizeof(v), "%u FPS", (unsigned)emu_video_fps());
    osd_info_row_h(7, INFO_ROW_H, "FPS", v);
    snprintf(v, sizeof(v), "%lu", (unsigned long)mem_cache_swap_count());
    osd_info_row_h(8, INFO_ROW_H, "SLOT SWAPS", v);
}

static void osd_draw_list(void)
{
    osd_cfill(OSD_X + 2, OSD_ROW0, OSD_X + OSD_W - 3, OSD_SCROLL_BOTTOM,
              CLR_BG);
    if (g_osd_page == PG_BROWSE) {
        osd_draw_browse();
    } else if (g_osd_page == PG_ABOUT) {
        osd_draw_about();
    } else if (g_osd_page == PG_INFO) {
        osd_draw_info();
    } else {
        for (int i = 0; i < OSD_ROWS; i++)
            osd_row_draw_view(i);
    }
    osd_draw_scroll();
    osd_canvas_dirty();
}

static void osd_draw_all(void)
{
    osd_canvas_clear();

    // One pixel frame.
    osd_cfill(OSD_X, OSD_Y, OSD_X + OSD_W - 1, OSD_Y, CLR_FG);
    osd_cfill(OSD_X, OSD_Y + OSD_H - 1, OSD_X + OSD_W - 1,
              OSD_Y + OSD_H - 1, CLR_FG);
    osd_cfill(OSD_X, OSD_Y, OSD_X, OSD_Y + OSD_H - 1, CLR_FG);
    osd_cfill(OSD_X + OSD_W - 1, OSD_Y, OSD_X + OSD_W - 1,
              OSD_Y + OSD_H - 1, CLR_FG);

    osd_title_draw();
    hsep(OSD_SEP1_Y);
    osd_draw_list();
}

// Composite the menu box and its 4 px checkerboard shadow into one guest row.
void osd_overlay_row(int py, uint16_t *dst, int w)
{
    if (!g_open || !dst || w <= 0)
        return;
    if (py < OSD_Y || py > OSD_SHADOW_END)
        return;

    if (py >= OSD_Y + 4 && py <= OSD_SHADOW_END) {
        int x1 = OSD_X + OSD_W + 3;
        if (x1 >= w)
            x1 = w - 1;
        for (int x = OSD_X + OSD_W; x <= x1; x++)
            dst[x] = ((x + py) & 1) ? CLR_BG : CLR_FG;
    }
    if (py >= OSD_Y + OSD_H && py <= OSD_SHADOW_END) {
        int x1 = OSD_X + OSD_W + 3;
        if (x1 >= w)
            x1 = w - 1;
        for (int x = OSD_X + 4; x <= x1; x++)
            dst[x] = ((x + py) & 1) ? CLR_BG : CLR_FG;
    }
    if (py >= OSD_Y && py < OSD_Y + OSD_H) {
        const uint8_t *row = g_osd_canvas[py - OSD_Y];
        int x1 = OSD_X + OSD_W;
        if (x1 > w)
            x1 = w;
        for (int x = OSD_X; x < x1; x++) {
            int cx = x - OSD_X;
            int on = (row[cx >> 3] & (0x80u >> (cx & 7))) != 0;
            dst[x] = on ? CLR_FG : CLR_BG;
        }
    }
}

// ---------------------------------------------------------------------------
// SD-card image browser (whole card: directories + *.IMG)
// ---------------------------------------------------------------------------
static int browse_at_root(void)
{
    return br_path[0] == '/' && br_path[1] == 0;
}

static void browse_list_window(void)
{
    char list[BR_VIS][13];
    uint8_t ldir[BR_VIS];
    int has_parent = !browse_at_root();
    int real_start = (int)br_top - (has_parent ? 1 : 0);
    if (real_start < 0)
        real_start = 0;

    int total = 0;
    int n = storage_browse_list(br_path, real_start, BR_VIS, list, ldir,
                               &total);
    if (n < 0) {
        br_error = 1;
        br_total = 0;
        br_rcount = 0;
        return;
    }
    br_error = 0;
    br_total = total > 250 ? 250 : (uint8_t)total;

    int disp = (int)br_total + (has_parent ? 1 : 0);
    if (disp == 0) {
        br_sel = br_top = 0;
        br_rcount = 0;
        return;
    }
    if (br_sel >= disp)
        br_sel = (uint8_t)(disp - 1);
    if (br_sel < br_top)
        br_top = br_sel;
    if (br_sel >= br_top + BR_VIS)
        br_top = (uint8_t)(br_sel - (BR_VIS - 1));

    int want_start = (int)br_top - (has_parent ? 1 : 0);
    if (want_start < 0)
        want_start = 0;
    if (want_start != real_start) {
        n = storage_browse_list(br_path, want_start, BR_VIS, list, ldir,
                                &total);
        if (n < 0) {
            br_error = 1;
            br_total = 0;
            br_rcount = 0;
            return;
        }
        br_total = total > 250 ? 250 : (uint8_t)total;
        real_start = want_start;
    }

    br_rcount = 0;
    for (int i = 0; i < BR_VIS; i++) {
        int di = (int)br_top + i;
        if (di >= disp)
            break;
        if (di == 0 && has_parent) {
            strcpy(br_names[i], "..");
            br_isdir[i] = 1;
        } else {
            int j = di - (has_parent ? 1 : 0) - real_start;
            if (j < 0 || j >= n)
                break;
            int k = 0;
            for (; list[j][k] && k < 12; k++)
                br_names[i][k] = list[j][k];
            br_names[i][k] = 0;
            br_isdir[i] = ldir[j];
        }
        br_rcount++;
    }
}

static int browse_row(void)
{
    return (int)br_sel - (int)br_top;
}

static void browse_open(int drive)
{
    br_drive = (uint8_t)drive;
    strcpy(br_path, "/STM86");
    br_top = br_sel = 0;
    br_total = br_rcount = 0;
    br_error = 0;
    g_osd_page = PG_BROWSE;
    g_sel = 0;
    g_top = 0;
    g_msg[0] = 0;
    browse_list_window();
    if (br_error) {
        /* Default directory missing: fall back to the card root. */
        br_path[0] = '/';
        br_path[1] = 0;
        br_error = 0;
        br_top = br_sel = 0;
        br_total = br_rcount = 0;
        browse_list_window();
    }
    osd_draw_all();
}

static void browse_up_dir(void)
{
    if (browse_at_root())
        return;
    int i = (int)strlen(br_path) - 1;
    while (i > 0 && br_path[i] != '/')
        i--;
    if (i <= 0) {
        br_path[0] = '/';
        br_path[1] = 0;
    } else {
        br_path[i] = 0;
    }
    br_top = br_sel = 0;
    br_total = br_rcount = 0;
    g_msg[0] = 0;
    browse_list_window();
}

static void browse_enter_dir(const char *name)
{
    int len = (int)strlen(br_path);
    if (br_path[len - 1] != '/' && len < BR_PATH_MAX - 1) {
        br_path[len++] = '/';
        br_path[len] = 0;
    }
    if (len < BR_PATH_MAX - 1) {
        int n = (int)strlen(name);
        if (len + n > BR_PATH_MAX - 1)
            n = BR_PATH_MAX - 1 - len;
        memcpy(br_path + len, name, (size_t)n);
        br_path[len + n] = 0;
    }
    br_top = br_sel = 0;
    br_total = br_rcount = 0;
    g_msg[0] = 0;
    browse_list_window();
}

static void browse_move(int dir)
{
    int disp = (int)br_total + (browse_at_root() ? 0 : 1);
    if (disp <= 0)
        return;
    int sel = (int)br_sel + dir;
    if (sel < 0)
        sel = disp - 1;
    else if (sel >= disp)
        sel = 0;
    br_sel = (uint8_t)sel;
    if (sel < br_top)
        br_top = (uint8_t)sel;
    else if (sel >= br_top + BR_VIS)
        br_top = (uint8_t)(sel - (BR_VIS - 1));
    g_msg[0] = 0;
    browse_list_window();
    osd_draw_all();
}

static void browse_enter(void)
{
    int row = browse_row();
    if (row < 0 || row >= br_rcount)
        return;
    if (!browse_at_root() && br_sel == 0) {
        browse_up_dir();
        osd_draw_all();
        return;
    }
    if (br_isdir[row]) {
        browse_enter_dir(br_names[row]);
        osd_draw_all();
        return;
    }

    char full[BR_PATH_MAX + 14];
    int n = 0;
    const char *p = br_path;
    while (*p && n < (int)sizeof(full) - 1)
        full[n++] = *p++;
    if (n > 0 && full[n - 1] != '/' && n < (int)sizeof(full) - 1)
        full[n++] = '/';
    p = br_names[row];
    while (*p && n < (int)sizeof(full) - 1)
        full[n++] = *p++;
    full[n] = 0;

    if (storage_swap(br_drive, full) == 0) {
        if (br_drive == 1)
            emu_int_set_floppy_change(1);
        osd_open_page(PG_DISK);
        msg_set(br_drive ? "FLOPPY IMAGE MOUNTED"
                         : "HARD DISK IMAGE MOUNTED");
    } else {
        msg_set("MOUNT FAILED");
    }
}

static void browse_back(void)
{
    if (browse_at_root()) {
        osd_open_page(PG_DISK);
    } else {
        browse_up_dir();
        osd_draw_all();
    }
}

// Scroll the visible list window one row with the right-side arrow buttons.
static void osd_scroll_step(int dir)
{
    if (!osd_list_overflow())
        return;
    int total = osd_list_total();
    int max_top = total - OSD_ROWS;
    if (max_top < 0)
        max_top = 0;

    if (g_osd_page == PG_BROWSE) {
        int top = (int)br_top + dir;
        if (top < 0)
            top = 0;
        if (top > max_top)
            top = max_top;
        if (top == (int)br_top)
            return;
        msg_clear();
        br_top = (uint8_t)top;
        if ((int)br_sel < top)
            br_sel = (uint8_t)top;
        if ((int)br_sel >= top + OSD_ROWS)
            br_sel = (uint8_t)(top + OSD_ROWS - 1);
        if ((int)br_sel >= total)
            br_sel = (uint8_t)(total - 1);
        browse_list_window();
        osd_draw_list();
    } else {
        int top = g_top + dir;
        if (top < 0)
            top = 0;
        if (top > max_top)
            top = max_top;
        if (top == g_top)
            return;
        msg_clear();
        g_top = top;
        if (g_sel < g_top)
            g_sel = g_top;
        if (g_sel >= g_top + OSD_ROWS)
            g_sel = g_top + OSD_ROWS - 1;
        osd_draw_list();
    }
    beep_for(1900, 10);
}

// ---------------------------------------------------------------------------
// Actions
// ---------------------------------------------------------------------------
static void osd_open_page(int page)
{
    if (page < 0 || page >= PG_COUNT)
        page = PG_ROOT;
    g_osd_page = page;
    g_sel = 0;
    g_top = 0;
    g_info_ms = millis();
    msg_set("");
    osd_draw_all();
}

static void osd_change(int dir)
{
    int item = cur_item();
    int vx = 0, vy = 0;
    if (item < 0)
        return;

    switch (item) {
    case IT_ADAPTER: {
        int cur = clamp_i(emu_video_adapter(), 0, 6);
        emu_video_set_adapter((cur + (dir > 0 ? 1 : 6)) % 7);
        msg_set("VIDEO ADAPTER");
        break;
    }
    case IT_ZOOM: {
        int m = emu_video_scale_mode() + (dir > 0 ? 1 : -1);
        if (m < 0)
            m = EMU_SCALE_FILL;
        if (m > EMU_SCALE_FILL)
            m = EMU_SCALE_FIT;
        emu_video_set_scale(m);
        msg_set("ZOOM");
        break;
    }
    case IT_VIEWX:
        emu_video_view(&vx, &vy);
        emu_video_set_view(vx + dir * 8, vy);
        msg_set("VIEW X");
        break;
    case IT_VIEWY:
        emu_video_view(&vx, &vy);
        emu_video_set_view(vx, vy + dir * 8);
        msg_set("VIEW Y");
        break;
    case IT_REFRESH: {
        int cur = emu_video_refresh_rate();
        int idx = 3;
        for (int i = 0; i < 6; i++) {
            if (g_refresh_rates[i] == cur)
                idx = i;
        }
        idx = (idx + (dir > 0 ? 1 : 5)) % 6;
        emu_video_set_refresh_rate(g_refresh_rates[idx]);
        msg_set("REFRESH RATE");
        break;
    }
    case IT_BOOT:
        emu_set_boot_order(!emu_boot_order());
        msg_set("BOOT ORDER");
        break;
    case IT_AWP:
        storage_set_drive_write_protect(1, !storage_drive_write_protected(1));
        msg_set("A: WRITE PROTECT");
        break;
    case IT_CWP:
        storage_set_drive_write_protect(0, !storage_drive_write_protected(0));
        msg_set("C: WRITE PROTECT");
        break;
    case IT_DOSVER:
        emu_int_set_dos_version((emu_int_get_dos_version() +
                                 (dir > 0 ? 1 : 4)) % 5);
        msg_set("DOS VERSION");
        break;
    case IT_BEEP:
        emu_sound_set_master(!emu_sound_get_master());
        msg_set("BEEPER");
        break;
    case IT_SHOWFAULT:
        g_show_faults = !g_show_faults;
        msg_set("SHOW CPU ERRORS");
        break;
    case IT_SHOWMIPS:
        emu_osd_set_enable(!emu_osd_enabled());
        msg_set("MIPS DISPLAY");
        break;
    case IT_SHOWFPS:
        emu_osd_set_fps_enable(!emu_osd_fps_enabled());
        msg_set("FPS DISPLAY");
        break;
    case IT_SHOWCSIP:
        emu_osd_set_csip_enable(!emu_osd_csip_enabled());
        msg_set("CS:IP DISPLAY");
        break;
    case IT_OSKALPHA: {
        static const uint8_t alphas[4] = { 25, 50, 75, 100 };
        int cur = osk_get_opacity();
        int idx = 3;
        for (int i = 0; i < 4; i++) {
            if (alphas[i] == cur)
                idx = i;
        }
        idx = (idx + (dir > 0 ? 1 : 3)) & 3;
        osk_set_opacity(alphas[idx]);
        msg_set("OSK OPACITY");
        break;
    }
    case IT_OSKSIZE:
        osk_set_large(!osk_is_large());
        msg_set("OSK SIZE");
        break;
    case IT_MOUSE:
        emu_mouse_set_support(!emu_mouse_support_enabled());
        msg_set("MOUSE");
        break;
    case IT_TOUCHMOUSE:
        emu_mouse_set_touch_enabled(!emu_mouse_touch_enabled());
        msg_set("TOUCH MOUSE");
        break;
    default:
        return;
    }

    beep_for(2000, 12);
    osd_draw_list();
}

static void osd_close(void);

static void osd_activate(void)
{
    int item = cur_item();
    if (item < 0)
        return;

    switch (item) {
    case IT_HOME:
        emu_video_set_view(0, 0);
        msg_set("VIEW HOME");
        break;
    case IT_DISPLAY:
        osd_open_page(PG_DISPLAY);
        return;
    case IT_DISKS:
        osd_open_page(PG_DISK);
        return;
    case IT_SYS:
        osd_open_page(PG_SYS);
        return;
    case IT_AIMG:
        browse_open(1);
        return;
    case IT_CIMG:
        browse_open(0);
        return;
    case IT_PAUSE:
        emu_set_paused(!emu_is_paused());
        msg_set(emu_is_paused() ? "PAUSED" : "RUNNING");
        break;
    case IT_RESET:
        emu_reset();
        osd_close();
        return;
    case IT_SAVE:
        msg_set(storage_is_mounted() && emu_state_save(STATE_PATH) == 0
                    ? "STATE SAVED" : "SAVE FAILED");
        break;
    case IT_LOAD:
        msg_set(storage_is_mounted() && emu_state_load(STATE_PATH) == 0
                    ? "STATE LOADED" : "LOAD FAILED");
        break;
    case IT_TOUCHCAL:
        // The calibration screen owns the panel; the menu must get out of the
        // way first.
        osd_close();
        osk_calibrate_begin();
        return;
    case IT_ABOUT:
        osd_open_page(PG_ABOUT);
        return;
    case IT_INFO:
        osd_open_page(PG_INFO);
        return;
    default:
        osd_change(1);
        return;
    }

    beep_for(2200, 15);
    osd_draw_list();
}

// ---------------------------------------------------------------------------
// Open / close / keys
// ---------------------------------------------------------------------------
static void osd_close(void)
{
    if (!g_open)
        return;
    g_open = 0;
    g_osd_page = PG_ROOT;
    g_sel = 0;
    g_top = 0;
    g_msg[0] = 0;
    beep_for(1500, 30);
    // Drop the overlay and repaint the guest rows it covered.
    osd_canvas_dirty();
    proto_log("osd closed");
}

static void osd_open(void)
{
    if (g_open)
        return;
    g_open = 1;
    g_osd_page = PG_ROOT;
    g_sel = 0;
    g_top = 0;
    g_msg[0] = 0;
    beep_for(2500, 40);
    osd_draw_all();
    proto_log("osd open");
}

void osd_toggle(void)
{
    if (g_open)
        osd_close();
    else
        osd_open();
}

// ---------------------------------------------------------------------------
// Guest CPU fault dialog
// ---------------------------------------------------------------------------
// A divide error, a jump to 0000:0000 or a runaway CS:IP parks the guest and
// puts a box on the panel (the SYSTEM option "SHOW CPU ERRORS" gates it). The
// guest picture is held while the box is up, so it never flickers; CONTINUE
// repaints and resumes, RESET cold-boots the guest, MENU opens the system menu.
#define FLT_X 8
#define FLT_Y 64
#define FLT_W 304
#define FLT_H 64

static int8_t g_fault_type = -1;
static uint16_t g_fault_cs, g_fault_ip;
static uint8_t g_fault_sel;
static int g_fault_drawn;
static int g_fault_muted;

static int fault_visible(void)
{
    return g_show_faults && g_fault_type >= 0 && !g_fault_muted && !g_open;
}

// 1 px warning triangle with an exclamation mark.
static void fault_icon(int cx, int y0)
{
    for (int r = 0; r < 20; r++) {
        int half = (r * 11) / 19;
        lcd_fill_rect((uint16_t)(cx - half), (uint16_t)(y0 + r),
                      (uint16_t)(cx - half), (uint16_t)(y0 + r), CLR_FG);
        lcd_fill_rect((uint16_t)(cx + half), (uint16_t)(y0 + r),
                      (uint16_t)(cx + half), (uint16_t)(y0 + r), CLR_FG);
    }
    lcd_fill_rect((uint16_t)(cx - 11), (uint16_t)(y0 + 20),
                  (uint16_t)(cx + 11), (uint16_t)(y0 + 20), CLR_FG);
    lcd_fill_rect((uint16_t)(cx - 1), (uint16_t)(y0 + 7),
                  (uint16_t)(cx + 1), (uint16_t)(y0 + 13), CLR_FG);
    lcd_fill_rect((uint16_t)(cx - 1), (uint16_t)(y0 + 16),
                  (uint16_t)(cx + 1), (uint16_t)(y0 + 17), CLR_FG);
}

static void fault_option(int x, int y, const char *s, int sel)
{
    int n = (int)strlen(s);
    uint16_t fg = sel ? CLR_BG : CLR_FG;
    uint16_t bg = sel ? CLR_FG : CLR_BG;
    lcd_fill_rect((uint16_t)x, (uint16_t)y, (uint16_t)(x + n * 8 + 7),
                  (uint16_t)(y + 9), bg);
    lcd_draw_text((uint16_t)(x + 4), (uint16_t)(y + 1), s, fg, bg, 1);
}

static int fault_option_x(int idx)
{
    int x = FLT_X + 46;
    if (idx > 0)
        x += 8 * 8 + 12;
    if (idx > 1)
        x += 5 * 8 + 12;
    return x;
}

static int fault_option_w(int idx)
{
    int n = (idx == 0) ? 8 : (idx == 1) ? 5 : 4;
    return n * 8 + 8;
}

static void fault_erase(void)
{
    if (!g_fault_drawn)
        return;
    lcd_fill_rect(FLT_X, FLT_Y, (uint16_t)(FLT_X + FLT_W - 1),
                  (uint16_t)(FLT_Y + FLT_H - 1), CLR_BG);
    g_fault_drawn = 0;
}

static void osd_draw_fault(void)
{
    lcd_fill_rect(FLT_X, FLT_Y, (uint16_t)(FLT_X + FLT_W - 1),
                  (uint16_t)(FLT_Y + FLT_H - 1), CLR_FG);
    lcd_fill_rect(FLT_X + 1, FLT_Y + 1, (uint16_t)(FLT_X + FLT_W - 2),
                  (uint16_t)(FLT_Y + FLT_H - 2), CLR_BG);
    fault_icon(FLT_X + 22, FLT_Y + 12);

    const char *title;
    const char *detail = 0;
    char line[44];
    if (g_fault_type == OSD_FAULT_NO_TF) {
        title = "TF CARD ERROR: NOT DETECTED";
        detail = "INSERT A TF CARD AND RESET";
    } else if (g_fault_type == OSD_FAULT_TF_ERROR) {
        title = "TF CARD ERROR";
        detail = "CARD INIT OR FILESYSTEM FAILED";
    } else if (g_fault_type == OSD_FAULT_NO_SRAM) {
        title = "SRAM ERROR: NOT DETECTED";
        detail = "CHECK SRAM CHIP OR SOLDER";
    } else {
        const char *lead;
        if (g_fault_type == OSD_FAULT_DIV0) {
            title = "CPU ERROR: DIVIDE BY ZERO";
            lead = "AT ";
        } else if (g_fault_type == OSD_FAULT_RUNAWAY) {
            title = "CPU RUNAWAY: VIDEO RAM";
            lead = "FROM ";
        } else {
            title = "CPU STOPPED: JUMP 0000";
            lead = "FROM ";
        }
        unsigned linear = (((unsigned)g_fault_cs << 4) + g_fault_ip) & 0xFFFFF;
        snprintf(line, sizeof(line), "%s%04X:%04X OP %02X %02X", lead,
                 (unsigned)g_fault_cs, (unsigned)g_fault_ip,
                 (unsigned)mem_read8(linear),
                 (unsigned)mem_read8((linear + 1) & 0xFFFFF));
        detail = line;
    }
    lcd_draw_text((uint16_t)(FLT_X + 46), (uint16_t)(FLT_Y + 10), title,
                  CLR_FG, CLR_BG, 1);
    lcd_draw_text((uint16_t)(FLT_X + 46), (uint16_t)(FLT_Y + 24), detail,
                  CLR_FG, CLR_BG, 1);

    int y = FLT_Y + 42;
    fault_option(fault_option_x(0), y, "CONTINUE", g_fault_sel == 0);
    fault_option(fault_option_x(1), y, "RESET", g_fault_sel == 1);
    fault_option(fault_option_x(2), y, "MENU", g_fault_sel == 2);
    g_fault_drawn = 1;
}

static void fault_key(uint8_t scan)
{
    if (scan == 0x48 || scan == 0x4B) {
        g_fault_sel = (uint8_t)((g_fault_sel + 2) % 3);
        g_fault_drawn = 0;
    } else if (scan == 0x50 || scan == 0x4D) {
        g_fault_sel = (uint8_t)((g_fault_sel + 1) % 3);
        g_fault_drawn = 0;
    } else if (scan == 0x01) {                      // Esc = continue
        g_fault_muted = 1;
        fault_erase();
        board_led_error(0);
        emu_set_paused(0);
        emu_video_set_hold(0);
    } else if (scan == 0x1C) {                      // Enter
        board_led_error(0);
        if (g_fault_sel == 0) {
            g_fault_muted = 1;
            fault_erase();
            emu_set_paused(0);
            emu_video_set_hold(0);
        } else if (g_fault_sel == 1) {
            fault_erase();
            g_fault_type = -1;
            emu_reset();
            emu_set_paused(0);
            emu_video_set_hold(0);
        } else {
            fault_erase();
            g_fault_type = -1;
            emu_video_set_hold(0);
            osd_open();
        }
    }
}

// Touch on one of the three dialog buttons activates it immediately.
static void fault_touch(int x, int y)
{
    if (y < FLT_Y + 38 || y > FLT_Y + 56)
        return;
    int idx = -1;
    int x0 = fault_option_x(0) - 4;
    int x1 = fault_option_x(1) - 2;
    int x2 = fault_option_x(2) - 2;
    int xe = fault_option_x(2) + fault_option_w(2) + 2;
    if (x >= x0 && x < x1)
        idx = 0;
    else if (x >= x1 && x < x2)
        idx = 1;
    else if (x >= x2 && x <= xe)
        idx = 2;
    if (idx < 0)
        return;
    g_fault_sel = (uint8_t)idx;
    fault_key(0x1C);
}

static void osd_back(void)
{
    if (g_osd_page == PG_BROWSE)
        browse_back();
    else if (g_osd_page != PG_ROOT)
        osd_open_page(PG_ROOT);
    else
        osd_close();
}

void osd_key(uint8_t scan)
{
    if (fault_visible()) {
        fault_key(scan);
        return;
    }
    if (!g_open)
        return;

    if (g_osd_page == PG_BROWSE) {
        switch (scan) {
        case 0x48:                       // up
            browse_move(-1);
            break;
        case 0x50:                       // down
            browse_move(1);
            break;
        case 0x1C:                       // enter: open dir / mount image
            browse_enter();
            break;
        case 0x01:                       // esc: parent dir / back to disk page
            browse_back();
            break;
        default:
            break;
        }
        return;
    }

    switch (scan) {
    case 0x48: {                     // up (wraps to the last item)
        int n = g_page_count[g_osd_page];
        if (n > 0) {
            msg_clear();
            g_sel = (g_sel > 0) ? g_sel - 1 : n - 1;
            if (g_sel >= n)
                g_sel = n - 1;
            osd_sel_visible();
            osd_draw_list();
        }
        break;
    }
    case 0x50: {                     // down (wraps to the first item)
        int n = g_page_count[g_osd_page];
        if (n > 0) {
            msg_clear();
            g_sel = (g_sel + 1 < n) ? g_sel + 1 : 0;
            osd_sel_visible();
            osd_draw_list();
        }
        break;
    }
    case 0x4B:                       // left
        osd_change(-1);
        break;
    case 0x4D:                       // right
        osd_change(1);
        break;
    case 0x1C:                       // enter
        osd_activate();
        break;
    case 0x01:                       // esc
        osd_back();
        break;
    default:
        break;
    }
}

int osd_is_open(void)
{
    // The fault box takes the navigation keys too, so the board buttons and the
    // host arrows drive it exactly like the menu.
    return g_open || fault_visible();
}

// Touch: a row selects; the left/right half of a value row changes it, an
// action row runs its Enter action; the title bar goes back and anything
// outside the box closes the menu.
void osd_touch(int x, int y)
{
    if (fault_visible()) {
        fault_touch(x, y);
        return;
    }
    if (!g_open)
        return;

    if (x < OSD_X || x >= OSD_X + OSD_W || y < OSD_Y || y >= OSD_Y + OSD_H) {
        osd_close();
        return;
    }

    if (y < OSD_ROW0) {
        // Rightmost title-bar button is the X (close); the back arrow and the
        // rest of the title bar go back one level.
        if (x >= OSD_BTN_CLOSE_X - 1)
            osd_close();
        else
            osd_back();
        return;
    }

    // Scroll buttons/column when the list overflows; a tap on the track area
    // does nothing.
    if (osd_list_overflow() && x >= OSD_SCROLL_X - 2) {
        if (y <= OSD_ROW0 + OSD_SCROLL_H + 1)
            osd_scroll_step(-1);
        else if (y >= OSD_SCROLL_DOWN_Y - 1)
            osd_scroll_step(1);
        return;
    }

    int row = (y - OSD_ROW0) / OSD_ROW_H;
    if (row < 0 || row >= OSD_ROWS)
        return;

    if (g_osd_page == PG_BROWSE) {
        if (row >= br_rcount)
            return;
        br_sel = (uint8_t)(br_top + row);
        browse_enter();
        return;
    }

    int idx = g_top + row;
    if (idx < 0 || idx >= g_page_count[g_osd_page])
        return;

    if (g_sel != idx)
        msg_clear();
    g_sel = idx;

    int item = g_page_items[g_osd_page][idx];
    if (item_is_value(item))
        osd_change(x < OSD_X + OSD_W / 2 ? -1 : 1);
    else
        osd_activate();
}

// The host injects F12 through the key queue; emu_plat.c diverts it here so
// the menu works even when the guest stopped draining the keyboard.
void osd_poll(void)
{
    if (plat_osd_hotkey_take())
        osd_toggle();

    // The INFO page refreshes its live counters four times a second while the
    // guest keeps running behind the composited menu.
    if (g_open && g_osd_page == PG_INFO) {
        uint32_t now = millis();
        if (now - g_info_ms >= 250u) {
            g_info_ms = now;
            osd_draw_info();
            osd_canvas_dirty();
        }
    }

    // Draw (or redraw after a selection change) the fault box. Holding the
    // presenter here as well covers a fault that arrived while the menu was
    // open and only becomes visible after it closes.
    if (fault_visible() && !g_fault_drawn) {
        emu_video_set_hold(1);
        osd_draw_fault();
    }
}

// ---------------------------------------------------------------------------
// Guest CPU fault report
// ---------------------------------------------------------------------------
static uint32_t g_fault_ms;
static int g_reported;

void osd_report_fault(int type, unsigned short cs, unsigned short ip)
{
    int hw = (type >= OSD_FAULT_NO_TF && type <= OSD_FAULT_NO_SRAM);
    if (!g_show_faults && !hw)
        return;

    // A halted guest re-reports the same transfer every slice: keep the dialog
    // state (selection / muted) instead of reopening it.
    if (g_fault_type == type && g_fault_cs == cs && g_fault_ip == ip)
        return;

    // A crashed guest can fault on every instruction; log at most 1/s.
    int log_now = !(g_reported && (millis() - g_fault_ms) < 1000u);
    g_reported = 1;
    g_fault_ms = millis();

    g_fault_type = (int8_t)type;
    g_fault_cs = cs;
    g_fault_ip = ip;
    g_fault_sel = 0;
    g_fault_drawn = 0;
    g_fault_muted = 0;

    // A jump to 0000:0000 is what the BIOS does when no disk could be booted,
    // which is the normal state of a board without a TF card: no dialog then.
    int no_disk = !storage_has_fd() && !storage_has_hd();
    if (!hw && type == OSD_FAULT_JUMP0 && no_disk)
        g_fault_muted = 1;

    if (log_now) {
        char msg[48];
        if (hw) {
            if (type == OSD_FAULT_NO_TF) {
                snprintf(msg, sizeof(msg), "hw error: tf card not detected");
                emu_osd_note("NO TF CARD");
            } else if (type == OSD_FAULT_TF_ERROR) {
                snprintf(msg, sizeof(msg), "hw error: tf card error");
                emu_osd_note("TF CARD ERROR");
            } else {
                snprintf(msg, sizeof(msg), "hw error: sram not detected");
                emu_osd_note("NO SRAM");
            }
        } else if (type == OSD_FAULT_JUMP0 && no_disk) {
            snprintf(msg, sizeof(msg), "no bootable disk - insert a TF card");
            emu_osd_note("NO BOOT DISK");
        } else {
            static const char *const names[] = { "jump 0000", "divide", "runaway" };
            const char *name = (type >= 0 && type <= 2) ? names[type] : "fault";
            snprintf(msg, sizeof(msg), "cpu fault: %s at %04X:%04X", name, cs, ip);
            emu_osd_note("CPU FAULT");
        }
        proto_log(msg);
    }

    // Park a guest that is stuck. A divide error is a recoverable exception:
    // INT 0 is raised right after this call, so DOS's own "divide overflow"
    // path must keep running behind the box. Hardware errors always pause.
    if (hw) {
        emu_set_paused(1);
        board_led_error(1);
    } else {
        if (type != OSD_FAULT_DIV0)
            emu_set_paused(1);
        if (!(type == OSD_FAULT_JUMP0 && no_disk))
            board_led_error(1);
    }
    if (!g_open)
        emu_video_set_hold(1);
}
