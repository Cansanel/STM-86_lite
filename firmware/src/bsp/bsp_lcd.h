#ifndef BSP_LCD_H
#define BSP_LCD_H

#include <stdint.h>

// MCT024L6W240320PML: ILI9341, 240x320 native, 8080 MCU bus.
// Driven in landscape (MADCTL MX|MY|MV|BGR), so the addressable window is
// 320x240 and the panel acts as a pure viewport for the emulated screen.
#define LCD_PANEL_W 320
#define LCD_PANEL_H 240

void lcd_init(void);
void lcd_write_cmd(uint16_t cmd);
void lcd_write_data(uint16_t data);
void lcd_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);
void lcd_fill_rect(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1,
                   uint16_t color);
void lcd_blit(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
              const uint16_t *pixels);
// Stream one already-windowed panel line. Used by the emulator present path.
void lcd_write_line(uint16_t y, const uint16_t *pixels, uint16_t w);
// Queue a line through DMA2 and return immediately; the emulator builds the
// next line while this one is still on the bus. The buffer must live in SRAM
// (DMA cannot reach CCM) and stay untouched until the next call.
void lcd_write_line_async(uint16_t y, const uint16_t *pixels, uint16_t w);
// Wait for the queued line. Every other panel access does this implicitly.
void lcd_dma_flush(void);
// 1 when the boot self-test proved that DMA lines reach the panel.
int  lcd_dma_enabled(void);
// Failure code from that test: 1 stream error/timeout, 2 stream reported
// complete without moving the data, 3 panel read path unusable, 4 the CPU row
// reads back but the DMA row does not.
int  lcd_dma_test_code(void);
int  lcd_width(void);
int  lcd_height(void);
int  lcd_ok(void);

// 8x8 text with an optional 2x scale (boot splash, boot trace, OSD).
void lcd_draw_text(uint16_t x, uint16_t y, const char *s, uint16_t fg,
                   uint16_t bg, int scale);

#endif
