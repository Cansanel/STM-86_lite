// ============================================================================
// ILI9341 240x320 panel on the FMC 8080 bus (NE4, 16-bit, RS = A6)
// ----------------------------------------------------------------------------
// Panel: MCT024L6W240320PML-1618BIT (Midas, 2.4", 240xRGBx320, ILI9341).
// The module uses the "80 MCU 16-bit bus interface I" wiring: DB0..DB15 are
// used and DB16/DB17 are grounded on the FPC, which matches the board's 32-pin
// TFT connector (FSMC_D0..D15, NOE = RD, NWE = WR, A6 = RS, NE4 = CS).
//
// One 16-bit bus write carries one pixel (16 bpp, 0x3A = 0x55). Control
// parameters are 8-bit, so CASET/RASET send four writes per axis with the byte
// in D7..0, and MADCTL sends one.
//
// No GPIO reset: the connector's RST pin is the board NRST net, so the panel
// resets together with the MCU. A software reset (0x01) is issued anyway.
// ============================================================================
#include "board.h"
#include "bsp_lcd.h"
#include "mem_map.h"

// Landscape, BGR, with both axes mirrored: on this module the panel's scan
// runs right-to-left/bottom-up relative to the 8080 window.
#define LCD_MADCTL_VAL  0xE8    // MX | MY | MV | BGR

static int g_lcd_ok = -1;

// DMA2 stream 0 streams whole panel lines in memory-to-memory mode; SDIO owns
// streams 3 and 6, so the two never share a stream.
static int g_dma_line_ok;
static int g_dma_busy;

static int lcd_dma_selftest(void);

void lcd_write_cmd(uint16_t cmd)
{
    // A queued line owns the 8080 bus until it finishes: a new CASET/RASET
    // written mid-transfer would land inside the pixel stream.
    lcd_dma_flush();
    LCD_CMD_ADDR = cmd;
}
void lcd_write_data(uint16_t data) { LCD_DATA_ADDR = data; }

// One pixel per bus write (the module is a 16-bit 8080 interface).
static inline void px16(uint16_t v)
{
    LCD_DATA_ADDR = v;
}

// ---------------------------------------------------------------------------
// FMC NE4 setup
// ---------------------------------------------------------------------------
static void fmc_af(GPIO_TypeDef *port, uint32_t pin)
{
    board_pin_t p = { port, (uint8_t)pin };
    gpio_config(p, GPIO_MODE_AF, GPIO_PULL_NONE, 0, 3, 12);
}

static void lcd_bus_init(void)
{
    RCC_AHB3ENR |= RCC_AHB3ENR_FMCEN;
    (void)RCC_AHB3ENR;

    // Data bus, control lines and A6 (RS) are shared with the SRAM on NE3 and
    // already configured by sram_init(); NE4 only needs its own chip select.
    fmc_af(GPIOG, 12);                                   // NE4

    FMC_BCR4 = FMC_BCR_MBKEN | FMC_BCR_MTYP_SRAM | FMC_BCR_MWID_16 |
               FMC_BCR_FACCEN | FMC_BCR_WREN | FMC_BCR_EXTMOD;
    FMC_BTR4 = FMC_BTR_ADDSET(5) | FMC_BTR_ADDHLD(0) | FMC_BTR_DATAST(30) |
               FMC_BTR_BUSTURN(1) | FMC_BTR_ACCMOD(0);
    // Write: 5 cycles address setup (WR# high), 11 cycles data phase (WR# low),
    // no extra turnaround. 16 HCLK = 74 ns at 216 MHz and 95 ns at 168 MHz,
    // both above the ILI9341 66 ns write cycle.
    FMC_BWTR4 = FMC_BTR_ADDSET(4) | FMC_BTR_ADDHLD(0) | FMC_BTR_DATAST(10) |
                FMC_BTR_BUSTURN(0) | FMC_BTR_ACCMOD(0);

    // DMA2 is also enabled by sdio_init(); enabling it here as well lets the
    // panel stream lines before the card is probed.
    RCC_AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    (void)RCC_AHB1ENR;
}

// ---------------------------------------------------------------------------
// Init
// ---------------------------------------------------------------------------
typedef struct {
    uint8_t cmd;
    uint8_t len;
    uint8_t data[16];
} lcd_cmd_t;

// Standard ILI9341 power/gamma sequence for a 2.4" 240x320 module.
// Order matters: SWRESET, then SLPOUT *before* any configuration, otherwise the
// panel can drop commands while it is still asleep - a dropped MADCTL (0x36)
// leaves it in its native 240x320 orientation while the firmware streams a
// 320x240 window, which shears every line by 80 pixels.
static const lcd_cmd_t g_init_seq[] = {
    { 0x01, 0, { 0 } },                                   // software reset
    { 0x11, 0, { 0 } },                                   // sleep out
    { 0xCB, 5, { 0x39, 0x2C, 0x00, 0x34, 0x02 } },         // power control A
    { 0xCF, 3, { 0x00, 0xC1, 0x30 } },                     // power control B
    { 0xE8, 3, { 0x85, 0x00, 0x78 } },                     // driver timing A
    { 0xEA, 2, { 0x00, 0x00 } },                           // driver timing B
    { 0xED, 4, { 0x64, 0x03, 0x12, 0x81 } },               // power on sequence
    { 0xF7, 1, { 0x20 } },                                 // pump ratio
    { 0xC0, 1, { 0x23 } },                                 // power control 1
    { 0xC1, 1, { 0x10 } },                                 // power control 2
    { 0xC5, 2, { 0x3E, 0x28 } },                           // VCOM control 1
    { 0xC7, 1, { 0x86 } },                                 // VCOM control 2
    { 0x36, 1, { LCD_MADCTL_VAL } },                       // MADCTL (landscape)
    { 0x3A, 1, { 0x55 } },                                 // 16 bit/pixel
    { 0xB1, 2, { 0x00, 0x18 } },                           // frame rate
    { 0xB6, 3, { 0x08, 0x82, 0x27 } },                     // display function
    { 0xF2, 1, { 0x00 } },                                 // 3-gamma off
    { 0x26, 1, { 0x01 } },                                 // gamma curve 1
    { 0xE0, 15, { 0x0F, 0x31, 0x2B, 0x0C, 0x0E, 0x08, 0x4E, 0xF1,
                  0x37, 0x07, 0x10, 0x03, 0x0E, 0x09, 0x00 } },
    { 0xE1, 15, { 0x00, 0x0E, 0x14, 0x03, 0x11, 0x07, 0x31, 0xC1,
                  0x48, 0x08, 0x0F, 0x0C, 0x31, 0x36, 0x0F } },
    { 0x29, 0, { 0 } },                                    // display on
};

void lcd_init(void)
{
    lcd_bus_init();

    // RST is the board NRST net, so the panel leaves reset together with the
    // MCU. The ILI9341 needs up to 120 ms before it accepts the first command;
    // without this wait the early commands (notably MADCTL 0x36) can be
    // dropped, which shears the picture because the panel stays in its native
    // 240x320 orientation while the firmware drives a 320x240 window.
    delay_ms(150);

    for (unsigned i = 0; i < sizeof(g_init_seq) / sizeof(g_init_seq[0]); i++) {
        const lcd_cmd_t *c = &g_init_seq[i];
        lcd_write_cmd(c->cmd);
        for (unsigned j = 0; j < c->len; j++)
            lcd_write_data(c->data[j]);
        // Datasheet waits: 120 ms after reset and sleep-out, 20 ms after
        // display-on.
        if (c->cmd == 0x01)
            delay_ms(120);
        if (c->cmd == 0x11)
            delay_ms(120);
        if (c->cmd == 0x29)
            delay_ms(20);
    }

    lcd_fill_rect(0, 0, LCD_PANEL_W - 1, LCD_PANEL_H - 1, 0x0000);
    // Prove the DMA path really reaches the panel before the present path
    // relies on it; a stream that completes without moving data would leave
    // the screen frozen on this splash while the emulator keeps running.
    g_dma_line_ok = lcd_dma_selftest() ? 1 : 0;
    g_lcd_ok = 1;
}

// ---------------------------------------------------------------------------
// Drawing
// ---------------------------------------------------------------------------
void lcd_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    if (x0 >= LCD_PANEL_W) x0 = (uint16_t)(LCD_PANEL_W - 1);
    if (y0 >= LCD_PANEL_H) y0 = (uint16_t)(LCD_PANEL_H - 1);
    if (x1 >= LCD_PANEL_W) x1 = (uint16_t)(LCD_PANEL_W - 1);
    if (y1 >= LCD_PANEL_H) y1 = (uint16_t)(LCD_PANEL_H - 1);

    // CASET and RASET take four parameter bytes each (start/end, high byte
    // first); sending them as two 16-bit words makes SC > EC and the controller
    // clamps the window to a single pixel, leaving the rest of the GRAM stale.
    lcd_write_cmd(0x2A);                       // CASET
    lcd_write_data((uint16_t)(x0 >> 8));
    lcd_write_data((uint16_t)(x0 & 0xFFu));
    lcd_write_data((uint16_t)(x1 >> 8));
    lcd_write_data((uint16_t)(x1 & 0xFFu));
    lcd_write_cmd(0x2B);                       // RASET
    lcd_write_data((uint16_t)(y0 >> 8));
    lcd_write_data((uint16_t)(y0 & 0xFFu));
    lcd_write_data((uint16_t)(y1 >> 8));
    lcd_write_data((uint16_t)(y1 & 0xFFu));
    lcd_write_cmd(0x2C);                       // RAMWR
}

void lcd_write_line(uint16_t y, const uint16_t *pixels, uint16_t w)
{
    lcd_set_window(0, y, (uint16_t)(w - 1), y);
    for (uint16_t i = 0; i < w; i++)
        px16(pixels[i]);
}

// ---------------------------------------------------------------------------
// Line streaming through DMA2 (memory -> FMC, memory-to-memory mode)
// ---------------------------------------------------------------------------
// A 320-pixel line costs 320 FMC writes, ~28 us at the NE4 write timing. Done
// by the CPU every store stalls until the FMC accepts it; with DMA the line
// runs in the background and the emulator builds the next one meanwhile. The
// buffers are plain .bss (SRAM3), never CCM: DMA cannot reach CCM on the F4.
#define LCD_DMA_STREAM     0
#define LCD_DMA_LIFCR      0x3Fu    // stream 0: FEIF/DMEIF/TEIF/HTIF/TCIF

static const uint16_t *g_dma_src;
static uint16_t g_dma_y, g_dma_w;
// Why the DMA path was abandoned: 1 stream error/timeout, 2 the stream
// completed without consuming NDTR, 3 the panel read-back did not match.
static int g_dma_fail_code;

void lcd_dma_flush(void)
{
    if (!g_dma_busy)
        return;

    DMA_Stream_TypeDef *s = &DMA2->S[LCD_DMA_STREAM];
    uint32_t t = 400000u;
    int fail = 0;
    for (;;) {
        uint32_t f = DMA2->LISR & LCD_DMA_LIFCR;
        if (f & (DMA_LISR_FEIF0 | DMA_LISR_DMEIF0 | DMA_LISR_TEIF0)) {
            fail = 1;
            g_dma_fail_code = 1;
            break;
        }
        if (f & DMA_LISR_TCIF0) {
            // A "complete" transfer that did not consume NDTR means the data
            // never moved (wrong flow controller); treat it as a failure so
            // the caller falls back to the CPU path.
            if (s->NDTR != 0) {
                fail = 1;
                g_dma_fail_code = 2;
            }
            break;
        }
        if (!--t) {
            fail = 1;
            g_dma_fail_code = 1;
            break;
        }
    }

    s->CR &= ~DMA_SxCR_EN;
    t = 100000u;
    while ((s->CR & DMA_SxCR_EN) && --t) { }
    DMA2->LIFCR = LCD_DMA_LIFCR;
    g_dma_busy = 0;

    if (!fail)
        return;

    // The panel did not receive this line. Send it with the CPU and keep the
    // session on PIO: a stream that cannot reach NE4 will not start working on
    // a retry.
    const uint16_t *src = g_dma_src;
    uint16_t y = g_dma_y, w = g_dma_w;
    g_dma_line_ok = 0;
    if (src && w)
        lcd_write_line(y, src, w);
}

static void lcd_dma_start(const uint16_t *src, uint16_t count)
{
    DMA_Stream_TypeDef *s = &DMA2->S[LCD_DMA_STREAM];
    s->CR = 0;
    DMA2->LIFCR = LCD_DMA_LIFCR;
    s->PAR = (uint32_t)&LCD_DATA_ADDR;
    s->M0AR = (uint32_t)src;
    s->NDTR = count;
    s->FCR = 0;
    // Drain the store buffer first: the DMA must see the line the CPU just
    // built, not a stale copy of it.
    __asm volatile("dsb" ::: "memory");
    // PFCTRL stays 0: in memory-to-memory mode the DMA is the flow controller.
    // With PFCTRL set the stream waits for a peripheral request that the FMC
    // never sends, and the panel silently receives nothing.
    // Medium priority, below the SDIO streams: a panel line must never delay
    // the card's RX FIFO service (32 words is only ~16 us of buffer).
    s->CR = DMA_SxCR_CHSEL(0) | DMA_SxCR_DIR_MEM2MEM |
            DMA_SxCR_MINC | DMA_SxCR_MSIZE_16 | DMA_SxCR_PSIZE_16 |
            DMA_SxCR_PL_MEDIUM | DMA_SxCR_EN;
    g_dma_busy = 1;
}

void lcd_write_line_async(uint16_t y, const uint16_t *pixels, uint16_t w)
{
    if (!g_dma_line_ok) {
        lcd_write_line(y, pixels, w);
        return;
    }
    lcd_dma_flush();                        // previous line must be off the bus
    if (!g_dma_line_ok) {
        // The flush just discovered the stream is unusable; do not start
        // another transfer that would draw nothing.
        lcd_write_line(y, pixels, w);
        return;
    }
    lcd_set_window(0, y, (uint16_t)(w - 1), y);
    g_dma_src = pixels;
    g_dma_y = y;
    g_dma_w = w;
    lcd_dma_start(pixels, w);
}

// ---------------------------------------------------------------------------
// DMA self-test
// ---------------------------------------------------------------------------
// The panel is write-only in normal use, but the ILI9341 can stream GRAM back
// with 0x2E. One uniform line is pushed through the DMA path and read back:
// the row was cleared to black just before, so a single matching pixel proves
// the copy landed. If the read path itself misbehaves the answer is "no DMA",
// which only costs speed - a frozen panel is much worse.
static uint16_t g_dma_test[LCD_PANEL_W] __attribute__((aligned(4)));

// Read one already-written row back through RAMRD (0x2E). The first reads
// after the command are dummy, so look for the value in the first four.
static int lcd_read_row(uint16_t y, uint16_t expect)
{
    lcd_set_window(0, y, (uint16_t)(LCD_PANEL_W - 1), y);
    lcd_write_cmd(0x2E);
    uint16_t r[4];
    for (int i = 0; i < 4; i++)
        r[i] = LCD_DATA_ADDR;
    return (r[0] == expect || r[1] == expect ||
            r[2] == expect || r[3] == expect);
}

static int lcd_dma_selftest(void)
{
    g_dma_fail_code = 0;

    // Reference row written by the CPU. If this one reads back and the DMA row
    // does not, the stream is broken; if neither reads back, only the read
    // path is unavailable and the test cannot judge the DMA at all.
    for (int i = 0; i < LCD_PANEL_W; i++)
        g_dma_test[i] = 0x1D1D;
    lcd_write_line((uint16_t)(LCD_PANEL_H - 2), g_dma_test, LCD_PANEL_W);

    // 0x2C2C is symmetric, so a byte order mistake cannot fake a match.
    for (int i = 0; i < LCD_PANEL_W; i++)
        g_dma_test[i] = 0x2C2C;
    g_dma_line_ok = 1;
    lcd_write_line_async((uint16_t)(LCD_PANEL_H - 1), g_dma_test, LCD_PANEL_W);
    lcd_dma_flush();
    int stream_ok = g_dma_line_ok;
    g_dma_line_ok = 0;

    int ok = stream_ok &&
             lcd_read_row((uint16_t)(LCD_PANEL_H - 1), 0x2C2C);
    if (!ok && g_dma_fail_code == 0)
        g_dma_fail_code = lcd_read_row((uint16_t)(LCD_PANEL_H - 2), 0x1D1D)
                              ? 4 : 3;

    lcd_fill_rect(0, (uint16_t)(LCD_PANEL_H - 2),
                  (uint16_t)(LCD_PANEL_W - 1),
                  (uint16_t)(LCD_PANEL_H - 1), 0x0000);
    return ok;
}

int lcd_dma_enabled(void) { return g_dma_line_ok; }
int lcd_dma_test_code(void) { return g_dma_fail_code; }

void lcd_blit(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
              const uint16_t *pixels)
{
    if (!w || !h || x >= LCD_PANEL_W || y >= LCD_PANEL_H)
        return;
    if (x + w > LCD_PANEL_W) w = (uint16_t)(LCD_PANEL_W - x);
    if (y + h > LCD_PANEL_H) h = (uint16_t)(LCD_PANEL_H - y);

    lcd_set_window(x, y, (uint16_t)(x + w - 1), (uint16_t)(y + h - 1));
    uint32_t count = (uint32_t)w * h;
    for (uint32_t i = 0; i < count; i++)
        px16(pixels[i]);
}

void lcd_fill_rect(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1,
                   uint16_t color)
{
    if (x0 >= LCD_PANEL_W) x0 = LCD_PANEL_W - 1;
    if (y0 >= LCD_PANEL_H) y0 = LCD_PANEL_H - 1;
    if (x1 >= LCD_PANEL_W) x1 = LCD_PANEL_W - 1;
    if (y1 >= LCD_PANEL_H) y1 = LCD_PANEL_H - 1;

    lcd_set_window(x0, y0, x1, y1);
    uint32_t count = (uint32_t)(x1 - x0 + 1) * (uint32_t)(y1 - y0 + 1);
    while (count--)
        px16(color);
}

// ---------------------------------------------------------------------------
// 8x8 text (boot splash / boot trace / OSD)
// ---------------------------------------------------------------------------
extern const unsigned char g_font8x8[256][8];

void lcd_draw_text(uint16_t x, uint16_t y, const char *s, uint16_t fg,
                   uint16_t bg, int scale)
{
    uint16_t cell[16 * 16];
    if (scale < 1) scale = 1;
    if (scale > 2) scale = 2;

    while (*s && x + 8 * scale <= LCD_PANEL_W) {
        const unsigned char *rows = g_font8x8[(unsigned char)*s++];
        for (int r = 0; r < 8; r++) {
            unsigned bits = rows[r];
            for (int yy = 0; yy < scale; yy++) {
                uint16_t *dst = &cell[(r * scale + yy) * 8 * scale];
                for (int c = 0; c < 8; c++) {
                    uint16_t v = (bits & (0x80u >> c)) ? fg : bg;
                    for (int xx = 0; xx < scale; xx++)
                        dst[c * scale + xx] = v;
                }
            }
        }
        lcd_blit(x, y, (uint16_t)(8 * scale), (uint16_t)(8 * scale), cell);
        x += (uint16_t)(8 * scale);
    }
}

int lcd_width(void)  { return LCD_PANEL_W; }
int lcd_height(void) { return LCD_PANEL_H; }
int lcd_ok(void)     { return g_lcd_ok == 1; }
