// ============================================================================
// On-screen keyboard, touch mouse and touch calibration
// ----------------------------------------------------------------------------
//   PB9 (KEY0)            open / close the keyboard (long press: calibrate)
//   touch on the picture  absolute mouse position + left click
//   touch on the keyboard key under the finger
//   PB8 (KEY1)            settings menu (touch or the other keys drive it)
//   OSD > SYSTEM          "TOUCH CALIBRATION" (four corners + centre)
//
// The keyboard does not freeze the guest: the presenter is asked to stop at
// its top edge (emu_video_set_bottom_limit), so rows above keep updating while
// the bottom half belongs to the keyboard. Closing it restores the full panel
// and forces a repaint.
//
// The keyboard is monochrome like the OSD. Keys are pushed into the guest as
// XT set-1 make/break pairs through emu_kbd_inject(), the same path the UART
// KEY frames use.
// ============================================================================
#include <stdio.h>
#include <string.h>
#include "board.h"
#include "osk.h"
#include "osd.h"
#include "bsp/bsp_lcd.h"
#include "bsp/bsp_touch.h"
#include "bsp/bsp_beep.h"
#include "emu/emu_video.h"
#include "emu/emu_mouse.h"
#include "emu/stm86.h"
#include "proto/proto.h"

extern const unsigned char g_font8x8[256][8];

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------
#define KB_ROWS       5
#define KB_KEY_H      14                  // small keyboard key height
#define KB_KEY_H_BIG  18                  // large: +2 px margin above and below
#define KB_X0         2
#define KB_W          316
#define KB_Q          60                  // 15 key units, counted in quarters

#define CLR_BG      0x0000
#define CLR_FG      0xFFFF

enum { K_CHAR = 0, K_SHIFT, K_CAPS, K_CTRL, K_ALT, K_FN, K_HIDE };

typedef struct {
    uint8_t qx;             // left edge in quarter key units
    uint8_t qw;             // width in quarter key units
    uint8_t row;
    uint8_t kind;
    uint8_t scan;           // XT set-1 make code
    uint8_t ascii;          // unshifted ASCII
    uint8_t ascii_shift;    // shifted ASCII
    uint8_t fn_scan;        // Fn-layer XT make code (0 = unchanged)
    uint8_t fn_ascii;       // Fn-layer ASCII (0 for extended keys)
    const char *label;
    const char *label_shift;
    const char *label_fn;
} osk_key_t;

#define OK(qx_, qw_, row_, kind_, scan_, a_, as_, lab_, labs_) \
    { (qx_), (qw_), (row_), (kind_), (scan_), (uint8_t)(a_), \
      (uint8_t)(as_), 0, 0, (lab_), (labs_), 0 }
#define OKF(qx_, qw_, row_, kind_, scan_, a_, as_, lab_, labs_, \
            fscan_, fa_, flab_) \
    { (qx_), (qw_), (row_), (kind_), (scan_), (uint8_t)(a_), \
      (uint8_t)(as_), (uint8_t)(fscan_), (uint8_t)(fa_), \
      (lab_), (labs_), (flab_) }

static const osk_key_t g_keys[] = {
    // Esc, number row (Fn: F1-F12), Backspace
    OK( 0, 5, 0, K_CHAR, 0x01, 27, 27, "ESC", 0),
    OKF(5, 4, 0, K_CHAR, 0x02, '1', '!', "1", "!", 0x3B, 0, "F1"),
    OKF(9, 4, 0, K_CHAR, 0x03, '2', '@', "2", "@", 0x3C, 0, "F2"),
    OKF(13, 4, 0, K_CHAR, 0x04, '3', '#', "3", "#", 0x3D, 0, "F3"),
    OKF(17, 4, 0, K_CHAR, 0x05, '4', '$', "4", "$", 0x3E, 0, "F4"),
    OKF(21, 4, 0, K_CHAR, 0x06, '5', '%', "5", "%", 0x3F, 0, "F5"),
    OKF(25, 4, 0, K_CHAR, 0x07, '6', '^', "6", "^", 0x40, 0, "F6"),
    OKF(29, 4, 0, K_CHAR, 0x08, '7', '&', "7", "&", 0x41, 0, "F7"),
    OKF(33, 4, 0, K_CHAR, 0x09, '8', '*', "8", "*", 0x42, 0, "F8"),
    OKF(37, 4, 0, K_CHAR, 0x0A, '9', '(', "9", "(", 0x43, 0, "F9"),
    OKF(41, 5, 0, K_CHAR, 0x0B, '0', ')', "0", ")", 0x44, 0, "F10"),
    OKF(46, 5, 0, K_CHAR, 0x0C, '-', '_', "-", "_", 0x57, 0, "F11"),
    OKF(51, 5, 0, K_CHAR, 0x0D, '=', '+', "=", "+", 0x58, 0, "F12"),
    OK(56, 4, 0, K_CHAR, 0x0E, 8, 8, "BS", 0),
    // Tab (Fn: Ins), QWERTY row, [ ] backslash (Fn: Del)
    OKF(0, 6, 1, K_CHAR, 0x0F, 9, 9, "TAB", 0, 0x52, 0, "INS"),
    OK( 6, 4, 1, K_CHAR, 0x10, 'q', 'Q', "q", "Q"),
    OK(10, 4, 1, K_CHAR, 0x11, 'w', 'W', "w", "W"),
    OK(14, 4, 1, K_CHAR, 0x12, 'e', 'E', "e", "E"),
    OK(18, 4, 1, K_CHAR, 0x13, 'r', 'R', "r", "R"),
    OK(22, 4, 1, K_CHAR, 0x14, 't', 'T', "t", "T"),
    OK(26, 4, 1, K_CHAR, 0x15, 'y', 'Y', "y", "Y"),
    OK(30, 4, 1, K_CHAR, 0x16, 'u', 'U', "u", "U"),
    OK(34, 4, 1, K_CHAR, 0x17, 'i', 'I', "i", "I"),
    OK(38, 4, 1, K_CHAR, 0x18, 'o', 'O', "o", "O"),
    OK(42, 4, 1, K_CHAR, 0x19, 'p', 'P', "p", "P"),
    OK(46, 4, 1, K_CHAR, 0x1A, '[', '{', "[", "{"),
    OK(50, 4, 1, K_CHAR, 0x1B, ']', '}', "]", "}"),
    OKF(54, 6, 1, K_CHAR, 0x2B, '\\', '|', "\\", "|", 0x53, 0, "DEL"),
    // Caps (Fn: Home), ASDF row (l -> Up), Enter
    OKF(0, 7, 2, K_CAPS, 0x3A, 0, 0, "CAPS", 0, 0x47, 0, "HOME"),
    OK( 7, 4, 2, K_CHAR, 0x1E, 'a', 'A', "a", "A"),
    OK(11, 4, 2, K_CHAR, 0x1F, 's', 'S', "s", "S"),
    OK(15, 4, 2, K_CHAR, 0x20, 'd', 'D', "d", "D"),
    OK(19, 4, 2, K_CHAR, 0x21, 'f', 'F', "f", "F"),
    OK(23, 4, 2, K_CHAR, 0x22, 'g', 'G', "g", "G"),
    OK(27, 4, 2, K_CHAR, 0x23, 'h', 'H', "h", "H"),
    OK(31, 4, 2, K_CHAR, 0x24, 'j', 'J', "j", "J"),
    OK(35, 4, 2, K_CHAR, 0x25, 'k', 'K', "k", "K"),
    OKF(39, 4, 2, K_CHAR, 0x26, 'l', 'L', "l", "L", 0x48, 0, "\x18"),
    OK(43, 4, 2, K_CHAR, 0x27, ';', ':', ";", ":"),
    OK(47, 4, 2, K_CHAR, 0x28, '\'', '"', "'", "\""),
    OK(51, 9, 2, K_CHAR, 0x1C, 13, 13, "ENTER", 0),
    // Shift (Fn: PgUp / PgDn), ZXCV row, , . / (Fn: Left / Down / Right)
    OKF(0, 9, 3, K_SHIFT, 0x2A, 0, 0, "SHIFT", 0, 0x49, 0, "PGUP"),
    OK( 9, 4, 3, K_CHAR, 0x2C, 'z', 'Z', "z", "Z"),
    OK(13, 4, 3, K_CHAR, 0x2D, 'x', 'X', "x", "X"),
    OK(17, 4, 3, K_CHAR, 0x2E, 'c', 'C', "c", "C"),
    OK(21, 4, 3, K_CHAR, 0x2F, 'v', 'V', "v", "V"),
    OK(25, 4, 3, K_CHAR, 0x30, 'b', 'B', "b", "B"),
    OK(29, 4, 3, K_CHAR, 0x31, 'n', 'N', "n", "N"),
    OK(33, 4, 3, K_CHAR, 0x32, 'm', 'M', "m", "M"),
    OKF(37, 4, 3, K_CHAR, 0x33, ',', '<', ",", "<", 0x4B, 0, "\x1B"),
    OKF(41, 4, 3, K_CHAR, 0x34, '.', '>', ".", ">", 0x50, 0, "\x19"),
    OKF(45, 4, 3, K_CHAR, 0x35, '/', '?', "/", "?", 0x4D, 0, "\x1A"),
    OKF(49, 11, 3, K_SHIFT, 0x2A, 0, 0, "SHIFT", 0, 0x51, 0, "PGDN"),
    // Hide, Fn, Ctrl, Alt, Space, Alt, Ctrl (Fn: End)
    OK(0, 8, 4, K_HIDE, 0, 0, 0, "HIDE", 0),
    OK(8, 4, 4, K_FN, 0, 0, 0, "FN", 0),
    OK(12, 7, 4, K_CTRL, 0x1D, 0, 0, "CTRL", 0),
    OK(19, 6, 4, K_ALT, 0x38, 0, 0, "ALT", 0),
    OK(25, 22, 4, K_CHAR, 0x39, 32, 32, "SPACE", 0),
    OK(47, 6, 4, K_ALT, 0x38, 0, 0, "ALT", 0),
    OKF(53, 7, 4, K_CTRL, 0x1D, 0, 0, "CTRL", 0, 0x4F, 0, "END"),
};

#define KEY_COUNT ((int)(sizeof(g_keys) / sizeof(g_keys[0])))

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------
static int g_open;
static int g_shift, g_caps, g_ctrl, g_alt, g_fn;
static int g_large_key;                 // 0 = small (default), 1 = large

static inline int kb_key_h(void)
{
    return g_large_key ? KB_KEY_H_BIG : KB_KEY_H;
}

static inline int kb_row_pitch(void)
{
    return kb_key_h() - 1;              // rows share their 1 px border
}

static inline int kb_total_h(void)
{
    return KB_ROWS * kb_key_h() - (KB_ROWS - 1);
}

static inline int kb_y0(void)
{
    return LCD_PANEL_H - kb_total_h();
}

static inline int kb_text_dy(void)
{
    // 1 px border + gap above the 8 px font: 2 px small, 4 px large.
    return g_large_key ? 5 : 3;
}

// 100 % is the original opaque keyboard. Below that the presenter composites
// the keyboard over the live guest picture (emu_osd-style per-row overlay).
static int g_opacity = 100;
static uint16_t g_lut5[32];             // black overlay, 5-bit channels
static uint16_t g_lut6[64];             // black overlay, green channel
static uint16_t g_add_r, g_add_g, g_add_b;   // white overlay contribution

// Key inversion: set on touch-down, cleared 50 ms after the finger lifts.
static int g_press_idx = -1;
static int g_press_down;
static uint32_t g_press_up_ms;

// Keys grouped by row, built once in osk_init(). The overlay compositor walks
// the keys of the current row instead of all KEY_COUNT entries per pixel.
#define OSK_MAX_ROW_KEYS 16
static uint8_t g_row_keys[5][OSK_MAX_ROW_KEYS];
static uint8_t g_row_count[5];

static void osk_alpha_rebuild(void)
{
    uint32_t keep = 100u - (uint32_t)g_opacity;
    for (int i = 0; i < 32; i++)
        g_lut5[i] = (uint16_t)(((uint32_t)i * keep) / 100u);
    for (int i = 0; i < 64; i++)
        g_lut6[i] = (uint16_t)(((uint32_t)i * keep) / 100u);
    g_add_r = (uint16_t)((31u * (uint32_t)g_opacity) / 100u);
    g_add_g = (uint16_t)((63u * (uint32_t)g_opacity) / 100u);
    g_add_b = g_add_r;
}

static uint32_t g_poll_ms;
static int g_sample_down;
static uint32_t g_edge_ms;
static int g_pressed;

static int g_mouse_down;
static int g_mouse_x = -1, g_mouse_y = -1;

#define CAL_POINTS 5
static const int16_t g_cal_tx[CAL_POINTS] = { 20, 299, 299, 20, 159 };
static const int16_t g_cal_ty[CAL_POINTS] = { 20, 20, 219, 219, 119 };
static const char *const g_cal_name[CAL_POINTS] = {
    "TOP LEFT", "TOP RIGHT", "BOTTOM RIGHT", "BOTTOM LEFT", "CENTER"
};
static int g_cal_active;
static int g_cal_step;
static uint32_t g_cal_diag_ms;

// ---------------------------------------------------------------------------
// Keyboard drawing (black and white, like the system menu)
// ---------------------------------------------------------------------------
static int key_grid_x(int q)
{
    return KB_X0 + (q * (KB_W - 1) + KB_Q / 2) / KB_Q;
}

static void key_bounds(const osk_key_t *k, int *x0, int *y0, int *x1, int *y1)
{
    // Adjacent keys share the boundary pixel, so the whole row/column has a
    // single 1 px border with no gap rows.
    *x0 = key_grid_x(k->qx);
    *x1 = key_grid_x(k->qx + k->qw);
    *y0 = kb_y0() + k->row * kb_row_pitch();
    *y1 = *y0 + kb_key_h() - 1;
}

static int key_active(const osk_key_t *k)
{
    if (g_fn && k->fn_scan)
        return 0;               // Fn layer replaces this key's normal action
    switch (k->kind) {
    case K_SHIFT: return g_shift;
    case K_CAPS:  return g_caps;
    case K_CTRL:  return g_ctrl;
    case K_ALT:   return g_alt;
    case K_FN:    return g_fn;
    default:      return 0;
    }
}

// Which legend to show. Letters follow SHIFT xor CAPS so the keycap always
// matches the character that will be produced; the other keys only follow
// SHIFT.
static int key_shifted_label(const osk_key_t *k)
{
    if (!k->label_shift)
        return 0;
    if (k->ascii >= 'a' && k->ascii <= 'z')
        return g_shift ^ g_caps;
    return g_shift;
}

static const char *key_label(const osk_key_t *k)
{
    if (g_fn && k->fn_scan && k->label_fn)
        return k->label_fn;
    if (key_shifted_label(k))
        return k->label_shift;
    return k->label;
}

static void key_draw(const osk_key_t *k, int pressed)
{
    if (g_opacity < 100)
        return;                 // the presenter composites in transparent mode

    int x0, y0, x1, y1;
    key_bounds(k, &x0, &y0, &x1, &y1);

    // Latched modifiers, the pressed key and HIDE are drawn inverted.
    int inv = pressed || key_active(k) || k->kind == K_HIDE;
    uint16_t face = inv ? CLR_FG : CLR_BG;
    uint16_t fg = inv ? CLR_BG : CLR_FG;

    lcd_fill_rect((uint16_t)x0, (uint16_t)y0, (uint16_t)x1, (uint16_t)y1,
                  CLR_FG);
    lcd_fill_rect((uint16_t)(x0 + 1), (uint16_t)(y0 + 1),
                  (uint16_t)(x1 - 1), (uint16_t)(y1 - 1), face);

    const char *lab = key_label(k);
    int tw = (int)strlen(lab) * 8;
    int tx = x0 + ((x1 - x0 + 1) - tw) / 2;
    // 1 px border + gap above and below the 8 px font (2 px small, 4 px big).
    int ty = y0 + kb_text_dy();
    if (tx < x0 + 1)
        tx = x0 + 1;
    lcd_draw_text((uint16_t)tx, (uint16_t)ty, lab, fg, face, 1);
}

static void osk_draw_all(void)
{
    if (g_opacity < 100) {
        // The presenter keeps drawing the full guest picture and composites
        // the keyboard over it (osk_overlay_row).
        emu_video_force_full();
        return;
    }

    // Only the bottom half: the rows above keep showing the live guest picture.
    lcd_fill_rect(0, kb_y0(), LCD_PANEL_W - 1, LCD_PANEL_H - 1, CLR_BG);
    for (int i = 0; i < KEY_COUNT; i++)
        key_draw(&g_keys[i], i == g_press_idx);
}

// ---------------------------------------------------------------------------
// Translucent keyboard
// ---------------------------------------------------------------------------
// The ILI9341 has no alpha, so the keyboard is blended into the presenter's
// line buffer before it is written to the panel: black areas (key faces and
// the gaps between keys) keep (100 - opacity) of the guest pixel, white areas
// (borders and legends) add opacity of white. 100 % keeps the old opaque path,
// where the presenter stops at kb_y0() and the keys are drawn straight to the LCD.
static inline uint16_t osk_blend(uint16_t c, int white)
{
    uint16_t r = g_lut5[(c >> 11) & 0x1F];
    uint16_t g = g_lut6[(c >> 5) & 0x3F];
    uint16_t b = g_lut5[c & 0x1F];
    if (white) {
        r = (uint16_t)(r + g_add_r);
        g = (uint16_t)(g + g_add_g);
        b = (uint16_t)(b + g_add_b);
    }
    return (uint16_t)((r << 11) | (g << 5) | b);
}

static void osk_key_repaint(int i)
{
    if (i < 0 || i >= KEY_COUNT)
        return;
    if (g_opacity < 100)
        emu_video_force_full();
    else
        key_draw(&g_keys[i], i == g_press_idx);
}

void osk_set_opacity(int percent)
{
    if (percent != 25 && percent != 50 && percent != 75 && percent != 100)
        percent = 100;
    if (percent == g_opacity)
        return;
    g_opacity = percent;
    osk_alpha_rebuild();

    if (g_open) {
        // Opaque: the keyboard owns the bottom half; translucent: the guest
        // keeps being presented behind it.
        emu_video_set_bottom_limit(percent >= 100 ? kb_y0() : LCD_PANEL_H);
        if (percent >= 100)
            osk_draw_all();
        emu_video_force_full();
    }
}

int osk_get_opacity(void)
{
    return g_opacity;
}

int osk_is_large(void)
{
    return g_large_key;
}

void osk_set_large(int large)
{
    int v = large ? 1 : 0;
    if (v == g_large_key)
        return;
    g_large_key = v;
    if (g_open) {
        emu_video_set_bottom_limit(g_opacity >= 100 ? kb_y0() : LCD_PANEL_H);
        if (g_opacity >= 100)
            osk_draw_all();
        // Repaint the rows vacated/gained when switching big <-> small.
        emu_video_force_full();
    }
}

void osk_overlay_row(int py, uint16_t *dst, int w)
{
    int kby = kb_y0();
    int pitch = kb_row_pitch();
    int kh = kb_key_h();
    if (!g_open || g_opacity >= 100 || py < kby || py >= LCD_PANEL_H || w <= 0)
        return;

    int rel = py - kby;
    int row = rel / pitch;
    if (row >= KB_ROWS)
        row = KB_ROWS - 1;
    int ky = rel - row * pitch;
    if (row < 0 || row >= KB_ROWS || ky < 0 || ky >= kh)
        return;

    int cursor = 0;
    for (int n = 0; n < g_row_count[row]; n++) {
        int i = g_row_keys[row][n];
        const osk_key_t *k = &g_keys[i];
        int bx0, by0, bx1, by1;
        key_bounds(k, &bx0, &by0, &bx1, &by1);
        int x0 = bx0, x1 = bx1;
        if (x0 < 0) x0 = 0;
        if (x1 >= w) x1 = w - 1;
        if (x1 < x0)
            continue;

        for (int x = cursor; x < x0; x++)
            dst[x] = osk_blend(dst[x], 0);
        if (x0 < cursor)
            x0 = cursor;            // left border was drawn by the neighbour

        int inv = (i == g_press_idx) || key_active(k) || k->kind == K_HIDE;
        const char *lab = key_label(k);
        int tw = lab ? (int)strlen(lab) * 8 : 0;
        int tx = bx0 + ((bx1 - bx0 + 1) - tw) / 2;
        int ty = by0 + kb_text_dy();
        if (tx < bx0 + 1)
            tx = bx0 + 1;
        int ly = py - ty;

        for (int x = x0; x <= x1; x++) {
            int glyph = 0;
            if (lab && ly >= 0 && ly < 8 && x >= tx && x < tx + tw) {
                int ci = (x - tx) >> 3;
                int gx = (x - tx) & 7;
                glyph = (g_font8x8[(unsigned char)lab[ci]][ly] &
                         (0x80u >> gx)) != 0;
            }

            int white;
            if (inv)
                white = !glyph;
            else
                white = glyph || x == bx0 || x == bx1 ||
                        ky == 0 || ky == kh - 1;
            dst[x] = osk_blend(dst[x], white);
        }
        cursor = bx1 + 1;
    }

    for (int x = cursor; x < w; x++)
        dst[x] = osk_blend(dst[x], 0);
}

static int key_at(int x, int y)
{
    if (y < kb_y0() || y >= LCD_PANEL_H)
        return -1;
    for (int i = 0; i < KEY_COUNT; i++) {
        int x0, y0, x1, y1;
        key_bounds(&g_keys[i], &x0, &y0, &x1, &y1);
        if (x >= x0 && x <= x1 && y >= y0 && y <= y1)
            return i;
    }
    return -1;
}

// ---------------------------------------------------------------------------
// Key actions
// ---------------------------------------------------------------------------
static void osk_mods(void)
{
    unsigned char m = 0;
    if (g_shift) m |= 0x01;
    if (g_ctrl)  m |= 0x02;
    if (g_alt)   m |= 0x04;
    emu_kbd_host_mods(m);
}

static void osk_open(void);
static void osk_close(void);

static void key_activate(int i)
{
    const osk_key_t *k = &g_keys[i];

    if (g_fn && k->fn_scan) {
        emu_kbd_inject(k->fn_ascii, k->fn_scan);
        emu_kbd_inject(0, (unsigned char)(k->fn_scan | 0x80));
        // Keep Fn latched, but release the one-shot character modifiers.
        g_shift = 0;
        g_ctrl = 0;
        g_alt = 0;
        osk_mods();
        osk_draw_all();
        return;
    }

    switch (k->kind) {
    case K_HIDE:
        osk_close();
        return;
    case K_FN:
        g_fn = !g_fn;
        g_shift = 0;
        g_ctrl = 0;
        g_alt = 0;
        osk_mods();
        osk_draw_all();
        return;
    case K_SHIFT:
        g_shift = !g_shift;
        osk_mods();
        osk_draw_all();
        return;
    case K_CAPS:
        g_caps = !g_caps;
        osk_draw_all();
        return;
    case K_CTRL:
        g_ctrl = !g_ctrl;
        osk_mods();
        osk_draw_all();
        return;
    case K_ALT:
        g_alt = !g_alt;
        osk_mods();
        osk_draw_all();
        return;
    default:
        break;
    }

    int letter = (k->ascii >= 'a' && k->ascii <= 'z');
    int shifted = g_shift;
    if (g_caps && letter)
        shifted = !shifted;

    unsigned char a = (unsigned char)(shifted ? k->ascii_shift : k->ascii);
    if (g_ctrl) {
        if ((a >= 'a' && a <= 'z') || (a >= 'A' && a <= 'Z') ||
            a == '[' || a == '\\' || a == ']' || a == '^' || a == '_')
            a = (unsigned char)(a & 0x1F);
    }
    if (g_alt)
        a = 0;

    emu_kbd_inject(a, k->scan);
    emu_kbd_inject(0, (unsigned char)(k->scan | 0x80));

    // SHIFT / CTRL / ALT are one-shot on a touch keyboard; CAPS stays latched.
    g_shift = 0;
    g_ctrl = 0;
    g_alt = 0;
    osk_mods();
    // The touched key stays inverted while held and for 200 ms after release.
    osk_draw_all();
}

static void osk_open(void)
{
    if (g_open || g_cal_active)
        return;
    g_open = 1;
    g_shift = g_caps = g_ctrl = g_alt = g_fn = 0;
    g_press_idx = -1;
    g_press_down = 0;
    // Opaque: the presenter stops at the keyboard's top edge. Translucent:
    // it keeps drawing the full picture and the overlay blends over it.
    emu_video_set_bottom_limit(g_opacity >= 100 ? kb_y0() : LCD_PANEL_H);
    osk_draw_all();
    beep_for(2500, 30);
    proto_log("osk open");
}

static void osk_close(void)
{
    if (!g_open)
        return;
    g_open = 0;
    g_shift = g_caps = g_ctrl = g_alt = g_fn = 0;
    g_press_idx = -1;
    g_press_down = 0;
    osk_mods();
    emu_video_set_bottom_limit(LCD_PANEL_H);
    emu_video_force_full();      // erase the translucent overlay too
    beep_for(1800, 25);
    proto_log("osk closed");
}

void osk_toggle(void)
{
    if (g_cal_active)
        return;
    if (g_open)
        osk_close();
    else
        osk_open();
}

// ---------------------------------------------------------------------------
// Touch calibration screen (four corners, then centre)
// ---------------------------------------------------------------------------
static void cal_text_center(int y, const char *s)
{
    int x = (LCD_PANEL_W - (int)strlen(s) * 8) / 2;
    lcd_draw_text((uint16_t)x, (uint16_t)y, s, CLR_FG, CLR_BG, 1);
}

static void cal_cross(int x, int y)
{
    lcd_fill_rect((uint16_t)(x - 12), (uint16_t)(y - 1),
                  (uint16_t)(x + 12), (uint16_t)(y + 1), CLR_FG);
    lcd_fill_rect((uint16_t)(x - 1), (uint16_t)(y - 12),
                  (uint16_t)(x + 1), (uint16_t)(y + 12), CLR_FG);
    lcd_fill_rect((uint16_t)x, (uint16_t)y, (uint16_t)x, (uint16_t)y, CLR_BG);
}

static void cal_draw(void)
{
    lcd_fill_rect(0, 0, LCD_PANEL_W - 1, LCD_PANEL_H - 1, CLR_BG);
    char b[32];
    snprintf(b, sizeof(b), "TOUCH CALIBRATION %d/%d",
             g_cal_step + 1, CAL_POINTS);
    cal_text_center(4, b);
    cal_text_center(16, g_cal_name[g_cal_step]);
    cal_text_center(228, "KEY0 CANCELS");
    cal_cross(g_cal_tx[g_cal_step], g_cal_ty[g_cal_step]);
}

static void cal_message(const char *s)
{
    lcd_fill_rect(0, 0, LCD_PANEL_W - 1, LCD_PANEL_H - 1, CLR_BG);
    cal_text_center(116, s);
}

void osk_calibrate_begin(void)
{
    if (g_cal_active)
        return;
    if (g_open) {
        g_open = 0;
        g_shift = g_caps = g_ctrl = g_alt = g_fn = 0;
    }
    osk_mods();
    if (g_mouse_down) {
        emu_mouse_set_buttons(0);
        g_mouse_down = 0;
    }
    g_cal_active = 1;
    g_cal_step = 0;
    g_cal_diag_ms = 0;
    touch_cal_begin();
    emu_video_set_bottom_limit(LCD_PANEL_H);
    emu_video_set_hold(1);     // the crosshairs must stay visible
    beep_for(2500, 40);
    cal_draw();
    proto_log("touch cal start");
}

void osk_calibrate_cancel(void)
{
    if (!g_cal_active)
        return;
    g_cal_active = 0;
    emu_video_set_hold(0);
    beep_for(1400, 40);
    proto_log("touch cal cancel");
}

int osk_calibrating(void)
{
    return g_cal_active;
}

static void cal_record(uint16_t rx, uint16_t ry)
{
    char b[48];
    snprintf(b, sizeof(b), "cal %d raw %u,%u", g_cal_step + 1,
             (unsigned)rx, (unsigned)ry);
    proto_log(b);

    touch_cal_point(g_cal_step, g_cal_tx[g_cal_step], g_cal_ty[g_cal_step],
                    rx, ry);
    g_cal_step++;
    if (g_cal_step < CAL_POINTS) {
        beep_for(2200, 18);
        cal_draw();
        return;
    }

    // Final point: this function blocks for the result message, so skip the
    // tone here (nothing would service it until the delay is over).
    int ok = touch_cal_finish();
    cal_message(ok ? "CALIBRATION OK" : "CALIBRATION FAILED");
    delay_ms(ok ? 600 : 1200);
    g_cal_active = 0;
    emu_video_set_hold(0);
    proto_log(ok ? "touch cal ok" : "touch cal failed");
}

// ---------------------------------------------------------------------------
// Touch: keyboard / mouse / calibration
// ---------------------------------------------------------------------------
static void mouse_move(int x, int y)
{
    int sx = 0, sy = 0;
    emu_video_panel_to_source(x, y, &sx, &sy);

    // The emulated mouse always works in a 640x400 logical screen.
    int sw = 640, sh = 400;
    emu_video_source_size(&sw, &sh);
    int mx = sw > 0 ? (sx * 640 + sw / 2) / sw : sx;
    int my = sh > 0 ? (sy * 400 + sh / 2) / sh : sy;
    if (mx < 0) mx = 0;
    if (mx > 639) mx = 639;
    if (my < 0) my = 0;
    if (my > 399) my = 399;
    if (mx != g_mouse_x || my != g_mouse_y) {
        emu_mouse_move_abs(mx, my);
        g_mouse_x = mx;
        g_mouse_y = my;
    }
}

static void touch_press(int x, int y, uint16_t rx, uint16_t ry)
{
    if (g_cal_active) {
        cal_record(rx, ry);
        return;
    }

    if (g_open && y >= kb_y0()) {
        int i = key_at(x, y);
        if (i >= 0) {
            int old = g_press_idx;
            g_press_idx = i;
            g_press_down = 1;
            g_press_up_ms = 0;
            if (old >= 0 && old != i)
                osk_key_repaint(old);   // clear a previous tap's inversion
            key_activate(i);
        }
        return;
    }

    // Anywhere else the touch is the mouse: move there and press the left
    // button, so two quick taps become a double click.
    if (!emu_mouse_support_enabled() || !emu_mouse_touch_enabled())
        return;
    mouse_move(x, y);
    emu_mouse_set_buttons(1);
    g_mouse_down = 1;
}

static void touch_drag(int x, int y)
{
    if (g_cal_active)
        return;
    if (g_open && y >= kb_y0())
        return;
    if (g_mouse_down && emu_mouse_support_enabled() &&
        emu_mouse_touch_enabled())
        mouse_move(x, y);
}

static void touch_release(void)
{
    // Keep the last key inverted for another 50 ms (osk_poll clears it).
    if (g_press_down) {
        g_press_down = 0;
        g_press_up_ms = millis();
    }
    if (g_mouse_down) {
        emu_mouse_set_buttons(0);
        g_mouse_down = 0;
    }
}

// ---------------------------------------------------------------------------
// Init / poll
// ---------------------------------------------------------------------------
void osk_init(void)
{
    touch_init();

    // Group the key table by row once; the translucent compositor walks one
    // row at a time instead of scanning all keys for every pixel.
    for (int r = 0; r < 5; r++)
        g_row_count[r] = 0;
    for (int i = 0; i < KEY_COUNT; i++) {
        int r = g_keys[i].row;
        if (r >= 0 && r < 5 && g_row_count[r] < OSK_MAX_ROW_KEYS)
            g_row_keys[r][g_row_count[r]++] = (uint8_t)i;
    }
    osk_alpha_rebuild();
}

int osk_load_cal(void)
{
    touch_cal_load();
    return touch_cal_valid();
}

void osk_poll(void)
{
    uint32_t now = millis();
    if (now - g_poll_ms < 12u)
        return;
    g_poll_ms = now;

    int menu = osd_is_open();

    // The system menu owns input while it is open, but leaves the on-screen
    // keyboard alone: the compact menu sits above the keyboard and closing it
    // must not change the keyboard state or erase it. Calibration/mouse button
    // state is still released; touches are sampled below and handed to the menu.
    if (menu) {
        if (g_cal_active)
            g_cal_active = 0;
        if (g_mouse_down) {
            emu_mouse_set_buttons(0);
            g_mouse_down = 0;
        }
    } else if (g_mouse_down &&
               (!emu_mouse_support_enabled() || !emu_mouse_touch_enabled())) {
        // A switch was turned off while a touch-mouse drag was held.
        emu_mouse_set_buttons(0);
        g_mouse_down = 0;
    }

    int x = 0, y = 0;
    uint16_t rx = 0, ry = 0;
    int down;
    if (!menu && g_cal_active) {
        down = touch_read_raw(&rx, &ry);

        // Live raw readout on the calibration screen: it shows whether the
        // XPT2046 answers at all and whether T_PEN follows the glass.
        if (now - g_cal_diag_ms >= 200u) {
            g_cal_diag_ms = now;
            uint16_t dx, dy;
            int pen;
            char b[32];
            touch_diag(&dx, &dy, &pen);
            snprintf(b, sizeof(b), "RAW %u,%u PEN%d", dx, dy, pen);
            lcd_fill_rect(70, 204, 250, 213, CLR_BG);
            lcd_draw_text(70, 205, b, CLR_FG, CLR_BG, 1);
        }
    } else {
        down = touch_read(&x, &y);
    }

    if (down != g_sample_down) {
        g_sample_down = down;
        g_edge_ms = now;
    }
    if (now - g_edge_ms < 15u)      // debounce
        return;

    if (down) {
        if (!g_pressed) {
            g_pressed = 1;
            if (menu)
                osd_touch(x, y);
            else
                touch_press(x, y, rx, ry);
        } else if (!menu) {
            touch_drag(x, y);
        }
    } else if (g_pressed) {
        g_pressed = 0;
        if (!menu)
            touch_release();
    }

    if (g_press_idx >= 0 && !g_press_down && now - g_press_up_ms >= 50u) {
        int i = g_press_idx;
        g_press_idx = -1;
        osk_key_repaint(i);
    }
}
