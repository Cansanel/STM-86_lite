// ============================================================================
// STM-86 LITE - 8086 PC emulator firmware for the STM32F429ZGT6 dev board
// ----------------------------------------------------------------------------
// Hardware (see board.h for the schematic-derived pin map):
//   USART1 PA9/PA10 (CH340 USB-TTL)  - host protocol, keyboard/mouse input
//   ILI9341 320x240 on FMC NE4       - emulated video + info strip
//   TF card on SPI (bit-banged)      - A:/C: disk images, FatFs
//   IS62WV51216 1 MB on FMC NE3      - the whole 8086 address space
//   buzzer on PB10 (TIM2_CH3)        - emulated PC speaker
//   backlight on PB15 (TIM12_CH2)    - PNP switch, active low
//   XPT2046 touch on J6 (PC13/PB0/PB2/PF11/PB1)
//                                    - keyboard overlay, mouse, calibration
//   KEY_UP / KEY0 / KEY1             - menu / keyboard+calibration / settings
// ============================================================================
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "board.h"
#include "bsp/bsp_sram.h"
#include "bsp/bsp_lcd.h"
#include "bsp/bsp_touch.h"
#include "bsp/bsp_beep.h"
#include "bsp/bsp_uart.h"
#include "bsp/storage.h"
#include "bsp/bsp_sdcard.h"
#include "emu/stm86.h"
#include "emu/emu.h"
#include "emu/emu_video.h"
#include "emu/emu_osd.h"
#include "emu/emu_serial.h"
#include "proto/proto.h"
#include "osd.h"
#include "osk.h"
#include "boot_logo.h"

volatile uint32_t g_boot_ready;

// ---------------------------------------------------------------------------
// Boot splash + boot trace
// ---------------------------------------------------------------------------
static int g_trace_line;

// ---------------------------------------------------------------------------
// Boot UI: centred logo, scrolling status lines, progress bar
// ---------------------------------------------------------------------------
#define BOOT_LOGO_Y     48
#define BOOT_TEXT_X     10
#define BOOT_TEXT_Y     160
#define BOOT_TEXT_STEP  10
#define BOOT_TEXT_LINES 5
// Full-width bar at the very bottom: 1 px white frame, 1 px black gap, then
// the filled block. Eight rows keep it slim and leave room for the text.
#define BOOT_BAR_Y0     222
#define BOOT_BAR_Y1     229

static int g_progress;
static char g_trace_last[BOOT_TEXT_LINES][48];

// Expand one 1-bit logo row at a time. The bitmap is 2 KB in flash, so the
// whole splash only costs a 640-byte row buffer.
static void boot_logo_draw(void)
{
    static uint16_t row[LCD_PANEL_W];
    int x0 = (LCD_PANEL_W - g_boot_logo_w) / 2;
    int stride = (g_boot_logo_w + 7) / 8;
    for (int y = 0; y < g_boot_logo_h; y++) {
        const uint8_t *bits = &g_boot_logo_bits[y * stride];
        for (int x = 0; x < g_boot_logo_w; x++)
            row[x] = (bits[x >> 3] & (0x80u >> (x & 7))) ? 0xFFFF : 0x0000;
        lcd_blit((uint16_t)x0, (uint16_t)(BOOT_LOGO_Y + y),
                 g_boot_logo_w, 1, row);
    }
}

static void boot_bar_draw(void)
{
    // Monochrome, full width. Clear the strip, draw the 1 px frame, leave a
    // 1 px black gap, then fill the inner block from the left.
    lcd_fill_rect(0, BOOT_BAR_Y0, LCD_PANEL_W - 1, BOOT_BAR_Y1, 0x0000);
    lcd_fill_rect(0, BOOT_BAR_Y0, LCD_PANEL_W - 1, BOOT_BAR_Y0, 0xFFFF);
    lcd_fill_rect(0, BOOT_BAR_Y1, LCD_PANEL_W - 1, BOOT_BAR_Y1, 0xFFFF);
    lcd_fill_rect(0, BOOT_BAR_Y0, 0, BOOT_BAR_Y1, 0xFFFF);
    lcd_fill_rect(LCD_PANEL_W - 1, BOOT_BAR_Y0, LCD_PANEL_W - 1, BOOT_BAR_Y1,
                  0xFFFF);

    int inner = LCD_PANEL_W - 4;               // frame + gap on both sides
    int w = inner * g_progress / 100;
    if (w > 0)
        lcd_fill_rect(2, (uint16_t)(BOOT_BAR_Y0 + 2),
                      (uint16_t)(1 + w), (uint16_t)(BOOT_BAR_Y1 - 2), 0xFFFF);
}

// Repaint the last few trace lines. The list scrolls: the newest line is at
// the bottom, older lines move up and eventually leave the screen.
static void boot_text_redraw(void)
{
    lcd_fill_rect(BOOT_TEXT_X - 2, (uint16_t)(BOOT_TEXT_Y - 4),
                  LCD_PANEL_W - 1,
                  (uint16_t)(BOOT_TEXT_Y + BOOT_TEXT_LINES * BOOT_TEXT_STEP),
                  0x0000);
    int first = g_trace_line > BOOT_TEXT_LINES ? g_trace_line - BOOT_TEXT_LINES : 0;
    for (int i = 0; i < BOOT_TEXT_LINES; i++) {
        int n = first + i;
        if (n >= g_trace_line)
            break;
        lcd_draw_text(BOOT_TEXT_X,
                      (uint16_t)(BOOT_TEXT_Y + i * BOOT_TEXT_STEP),
                      g_trace_last[n % BOOT_TEXT_LINES], 0xFFFF, 0x0000, 1);
    }
}

static void boot_progress(int pct)
{
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    if (pct == g_progress)
        return;
    g_progress = pct;
    if (lcd_ok())
        boot_bar_draw();
}

// Static part of the splash: logo, caption and an empty progress bar.
static void splash_base(void)
{
    lcd_fill_rect(0, 0, LCD_PANEL_W - 1, LCD_PANEL_H - 1, 0x0000);
    boot_logo_draw();
    lcd_draw_text(10, (uint16_t)(BOOT_LOGO_Y + g_boot_logo_h + 8),
                  "INITIALISING...", 0xFFFF, 0x0000, 1);
    boot_bar_draw();
}

// One line of boot progress: printed on the panel (once the LCD is up) and as
// raw text on USART1, so a hang can be located even when the host tool only
// sees a blank screen.
static void boot_trace(const char *fmt, ...)
{
    char buf[48];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    uart_write_str("  ");
    uart_write_str(buf);
    uart_write_str("\r\n");
    proto_log(buf);        // framed copy, so the host tool shows the trace

    int slot = g_trace_line % BOOT_TEXT_LINES;
    strncpy(g_trace_last[slot], buf, sizeof(g_trace_last[0]) - 1);
    g_trace_last[slot][sizeof(g_trace_last[0]) - 1] = '\0';
    g_trace_line++;
    if (lcd_ok())
        boot_text_redraw();
}

// ---------------------------------------------------------------------------
// Bare boot banner on the serial line (raw text, before framing starts)
// ---------------------------------------------------------------------------
static void boot_banner(void)
{
    uart_write_str("\r\n");
    uart_write_str("STM-86 LITE / STM32F429ZGT6 8086 emulator  fw r62\r\n");
    uart_write_str("display: ILI9341 320x240 on FMC NE4  SRAM: IS62WV51216 1MB on NE3\r\n");
    uart_write_str("storage: SDIO/SPI TF card, 5V buzzer on PB10\r\n");
    uart_write_str("proto: A5 5A VER TYPE SEQ LEN_L LEN_H payload CRC16\r\n");
    uart_write_str("boot trace follows\r\n");
}

// ---------------------------------------------------------------------------
// Board keys: zoom / viewport / info strip
// ---------------------------------------------------------------------------
static void keys_service(void)
{
    static int last_up, last_k0, last_k1;
    static uint32_t up_ms, k0_ms;
    static int up_repeat, k0_repeat;

    int up = key_up_pressed();
    int k0 = key0_pressed();
    int k1 = key1_pressed();
    uint32_t now = millis();

    // KEY_UP long: open/close the system menu. Short: toggle the top-right
    // MIPS overlay, or activate the selected row while the menu is open.
    if (up && !last_up) {
        up_ms = now;
        up_repeat = 0;
    }
    if (up && up_ms && now - up_ms > 600 && !up_repeat) {
        up_repeat = 1;
        osd_toggle();
    }
    if (!up && last_up) {
        if (!up_repeat) {
            if (osd_is_open()) {
                osd_key(0x1C);
            } else {
                emu_osd_set_enable(!emu_osd_enabled());
                beep_for(2000, 20);
            }
        }
        up_ms = 0;
    }

    // KEY0/PB9: short press opens/closes the touch keyboard (or moves down in
    // the menu, or cancels touch calibration). Long press goes back one menu
    // level, or starts touch calibration when the menu is closed.
    if (k0 && !last_k0) {
        k0_ms = now;
        k0_repeat = 0;
    }
    if (k0 && k0_ms && now - k0_ms > 700 && !k0_repeat) {
        k0_repeat = 1;
        if (osd_is_open())
            osd_key(0x01);
        else if (osk_calibrating())
            osk_calibrate_cancel();
        else
            osk_calibrate_begin();
    }
    if (!k0 && last_k0) {
        if (!k0_repeat) {
            if (osd_is_open())
                osd_key(0x50);
            else if (osk_calibrating())
                osk_calibrate_cancel();
            else
                osk_toggle();
        }
        k0_ms = 0;
    }

    // KEY1/PB8: open or close the settings menu. The menu itself is driven by
    // touch (tap a row) or KEY0/KEY_UP; KEY1 no longer pans the viewport.
    if (!k1 && last_k1)
        osd_toggle();

    last_up = up;
    last_k0 = k0;
    last_k1 = k1;
}

// ---------------------------------------------------------------------------
// Storage housekeeping
// ---------------------------------------------------------------------------
static void storage_service(void)
{
    static uint32_t last;
    uint32_t now = millis();
    if (now - last > 5000) {
        last = now;
        storage_sync();
    }
}

int main(void)
{
    // Capture the reset cause before anything can clear it. The board button
    // shows as PINRSTF; a plug-in shows PORRSTF, which helps tell a warm reset
    // problem from a power-up one.
    uint32_t rcc_csr = RCC_CSR;
    RCC_CSR |= RCC_CSR_RMVF;

    board_init();

    uart_init(115200);
    proto_init();
    boot_banner();
    {
        static const struct {
            uint32_t bit;
            const char *name;
        } rst[] = {
            { RCC_CSR_PINRSTF, "pin" }, { RCC_CSR_PORRSTF, "por" },
            { RCC_CSR_BORRSTF, "bor" }, { RCC_CSR_SFTRSTF, "soft" },
            { RCC_CSR_IWDGRSTF, "iwdg" }, { RCC_CSR_WWDGRSTF, "wwdg" },
            { RCC_CSR_LPWRRSTF, "lpwr" },
        };
        char cause[40];
        int n = 0;
        for (unsigned i = 0; i < sizeof(rst) / sizeof(rst[0]); i++) {
            if (!(rcc_csr & rst[i].bit))
                continue;
            n += snprintf(cause + n, sizeof(cause) - (size_t)n, "%s%s",
                          n ? "+" : "", rst[i].name);
        }
        if (!n)
            snprintf(cause, sizeof(cause), "?");
        boot_trace("reset %s", cause);
    }

    // Bring the panel up first so the slow steps (SRAM/TF training) can show
    // the logo and a moving progress bar instead of a blank screen.
    sram_init();
    lcd_init();
    osk_init();
    backlight_set(40);
    splash_base();
    boot_progress(8);

    boot_trace("stm86 lite r62 320x240 sd");
    {
        // One untimed touch sample: 0,0 usually means "released" (or no
        // controller); a non-zero pair proves the SPI path is alive.
        uint16_t tx, ty;
        int pen;
        touch_diag(&tx, &ty, &pen);
        boot_trace("touch idle %u,%u pen%d", (unsigned)tx, (unsigned)ty, pen);
    }
    if (lcd_dma_enabled())
        boot_trace("lcd dma ok");
    else
        boot_trace("lcd dma pio e%d", lcd_dma_test_code());
    static const char *const clk_src[] = {
        "HSI", "HSE", "PLL-HSE", "PLL-HSI"
    };
    int src = board_clock_source();
    boot_trace("clk %uMHz %s p48=%s dwt%d",
               (unsigned)(board_sysclk_hz() / 1000000u),
               clk_src[src & 3], (src >= 2) ? "48M" : "off",
               board_dwt_ok());
    boot_progress(16);

    boot_trace("sram train 1MB...");
    int sram_ok = sram_train();
    boot_progress(44);
    {
        const sram_info_t *si = sram_info();
        boot_trace("sram 1MB %s r%d/%d w%d/%d %u/%uMB",
                   sram_ok == 0 ? "OK" : "FAIL",
                   si->r_addset, si->r_datast, si->w_addset, si->w_datast,
                   (unsigned)si->read_mbs, (unsigned)si->write_mbs);
    }

    beep_init();
    emu_serial_init();
    boot_progress(50);

    int sd_ok = storage_init();
    if (sd_ok == 0) {
        boot_trace("sd %s mounted", sd_bus() == SD_BUS_SDIO ? "sdio" : "spi");
    } else {
        board_led_error(1);            // no TF card / card init failed
        boot_trace("sd err=%d sta=%08X r8=%03X", storage_sd_error(),
                   (unsigned)storage_sd_sta(),
                   (unsigned)(storage_sd_cmd8() & 0xFFFu));
    }
    // When SPI won, the SDIO failure step is still available and is the only
    // way to tell why the fast path was abandoned.
    if (sd_bus() == SD_BUS_SPI)
        boot_trace("sdio fail e%d sta %08X", sdio_last_error(),
                   (unsigned)sdio_last_sta());
    if (sd_ok == 0) {
        const sd_speed_t *sp = sd_speed_info();
        if (sp->bus == SD_BUS_SDIO)
            boot_trace("sdio train %dMHz %dbit %uKB/s%s%s",
                       sp->clk_khz / 1000, sp->wide ? 4 : 1,
                       (unsigned)sp->read_kbps,
                       sp->fallback == 1 ? " fb1" : "",
                       sdio_dma_enabled() ? " dma" : " pio");
        else
            boot_trace("spi train delay%d %uKB/s%s", sp->spi_delay,
                       (unsigned)sp->read_kbps,
                       sp->fallback == 2 ? " fb2" : "");
        if (sp->bus == SD_BUS_SDIO) {
            if (sdio_dma_enabled())
                boot_trace("sdio dma ok");
            else
                boot_trace("sdio dma disabled e%d", sdio_last_error());
        }
    }
    boot_progress(78);
    if (sd_ok == 0)
        storage_open_images(1);
    if (osk_load_cal())
        boot_trace("touch cal loaded");
    boot_trace("A %s  C %s",
               storage_has_fd() ? storage_image_name(1) : "-",
               storage_has_hd() ? storage_image_name(0) : "-");

    // The first training ran with the LCD and the SD card already active. The
    // shared FMC data/control lines and the die temperature are different now,
    // so verify the whole chip again in the final bus state. If the margin
    // collapsed, retrain instead of booting a guest that may execute a
    // corrupted boot sector and run away into video RAM (the occasional
    // post-reset CPU RUNAWAY report).
    boot_progress(86);
    boot_trace("sram verify all...");
    if (sram_ok == 0 && sram_test() != 0) {
        boot_trace("sram reverify failed, retrain");
        sram_ok = sram_train();
    }
    {
        const sram_info_t *si = sram_info();
        boot_trace("sram final %s r%d/%d w%d/%d %u/%uMB",
                   sram_ok == 0 ? "OK" : "FAIL",
                   si->r_addset, si->r_datast, si->w_addset, si->w_datast,
                   (unsigned)si->read_mbs, (unsigned)si->write_mbs);
    }
    if (sram_ok != 0)
        board_led_error(1);            // SRAM still failing after retrain
    boot_progress(94);

    emu_init();
    board_led_init_done();             // init finished: steady unless paused/error
    boot_trace("emu init ok, cache %u slots",
               (unsigned)g_cache_slot_limit);
    boot_progress(100);

    // Boot status to the framed console.
    const char *msg = sram_ok == 0 ? "SRAM 1MB OK\r\n" : "SRAM FAIL\r\n";
    while (*msg) proto_console_putc(*msg++);
    msg = (sd_ok == STORAGE_OK) ? "SD mounted\r\n"
        : (sd_ok == STORAGE_ERR_NO_CARD ? "SD not present\r\n"
                                        : "SD error\r\n");
    while (*msg) proto_console_putc(*msg++);
    msg = storage_has_hd() ? "C: HD.IMG\r\n" : "C: no image\r\n";
    while (*msg) proto_console_putc(*msg++);
    msg = storage_has_fd() ? "A: FD.IMG\r\n" : "A: no image\r\n";
    while (*msg) proto_console_putc(*msg++);
    proto_console_flush();

    emu_osd_note(sram_ok == 0 ? "SRAM OK" : "SRAM FAIL");
    emu_video_force_full();

    // Hardware errors: show the CPU-ERROR-style dialog and pause the guest.
    if (sram_ok != 0)
        osd_report_fault(OSD_FAULT_NO_SRAM, 0, 0);
    else if (sd_ok == STORAGE_ERR_NO_CARD)
        osd_report_fault(OSD_FAULT_NO_TF, 0, 0);
    else if (sd_ok != STORAGE_OK)
        osd_report_fault(OSD_FAULT_TF_ERROR, 0, 0);

    // Adaptive emulation slice: keep one slice near SLICE_TARGET_MS so the
    // UART command poll and the panel stay responsive during heavy graphics.
    #define SLICE_MAX 6000u
    #define SLICE_MIN 512u
    #define SLICE_TARGET_MS 5u
    static uint32_t slice_insns = SLICE_MAX;

    g_boot_ready = 0x4C495445u;    // "LITE"

    for (;;) {
        proto_poll();
        uart_tx_pump();
        keys_service();
        osd_poll();
        osk_poll();
        board_led_paused(emu_is_paused());

        if (!emu_is_paused()) {
            uint32_t t0 = millis();
            emu_run_slice(slice_insns);
            uint32_t dt = millis() - t0;
            if (dt > SLICE_TARGET_MS + 1 && dt <= 40) {
                uint32_t m = slice_insns - (slice_insns >> 2);
                if (m < SLICE_MIN) m = SLICE_MIN;
                slice_insns = m;
            } else if (dt < SLICE_TARGET_MS - 1) {
                uint32_t m = slice_insns + (slice_insns >> 3);
                slice_insns = m > SLICE_MAX ? SLICE_MAX : m;
            }
        }

        emu_video_tick();
        emu_sound_service();
        storage_service();
    }
}
