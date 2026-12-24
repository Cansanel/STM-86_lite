// ============================================================================
// STM-86 LITE / STM32F429ZGT6 development board - pin map and board API
// ----------------------------------------------------------------------------
// Pin assignments are for the STM-86 LITE board (STM32F407ZGT6 LQFP144
// footprint populated with an STM32F429ZGT6). Pin numbers below are the
// LQFP144 pin numbers on the schematic symbol.
//
//   function        MCU pin (LQFP144)  schematic net / header
//   --------------- -----------------  ---------------------------------
//   USART1 TX       PA9  (101)         PA9/TXD1   -> CH340 USB-TTL
//   USART1 RX       PA10 (102)         PA10/RXD1  <- CH340 USB-TTL
//   buzzer          PB10 (69)          header PB10 (TIM2_CH3, AF1)
//   KEY_UP          PA0  (34)          KEY_UP, active high
//   KEY0            PB9  (139)         KEY0,   active low
//   KEY1            PB8  (137)         KEY1,   active low
//   TF card         PC8 PC9 PC10 PC11  SDIO D0/D1/D2/D3
//                   PC12 PD2           SDIO CLK/CMD            (AF12)
//
// Display: MCT024L6W240320PML (ILI9341, 240x320, 16-bit 8080-I MCU bus) on
// the board's 32-pin TFT FFC "J6", which is wired straight to FMC NE4:
//   J6  1  RST      (board NRST net, no GPIO control)
//   J6  3..18       FSMC_D15..D0   -> panel DB15..DB0
//   J6 19  FSMC_NOE (RD)           J6 20 FSMC_NWE (WR)
//   J6 21  FSMC_A6  (RS / D/C)     J6 22 FSMC_NE4 (CS)
//   J6 23..27       touch: T_SCK/T_CS/T_MOSI/T_MISO/T_PEN (see below)
//   J6 28           LCD BL switch (Q2 9012 PNP, base = PB15 "LCD BL")
//   J6 29/30 GND, J6 31/32 3.3V
// FMC NE4 maps to 0x6C000000; with a 16-bit bus FMC_A6 is HADDR[7], so the
// command register sits at 0x6C000000 and data at 0x6C000080.
//
// SRAM IS62WV51216 (FMC NE3, 0x68000000, 16-bit)
//                   D0-D15  PD14 PD15 PD0 PD1 PE7..PE15 PD8 PD9 PD10
//                   A0-A18  PF0..PF5 PF12..PF15 PG0..PG5 PD11 PD12 PD13
//                   NWE PD5  NOE PD4  NBL0 PE0  NBL1 PE1  NE3 PG10
//
// Not present on this board: battery ADC, extra key matrix, audio DAC/ADC,
// USB, RTC crystal, I2C and IP5306 power management. The display uses the
// 8080 ILI9341 path described above rather than SPI.
// ============================================================================
#ifndef BOARD_H
#define BOARD_H

#include "regs.h"
#include <stdint.h>

// ---------------------------------------------------------------------------
// Pin helpers
// ---------------------------------------------------------------------------
typedef struct {
    GPIO_TypeDef *port;
    uint8_t pin;
} board_pin_t;

#define PIN_DEF(port_, pin_) ((board_pin_t){ (port_), (pin_) })

// --- LCD backlight (J6 pin 26/28 through Q2 9012 PNP, active low) ----------
#define PIN_LCD_BL      PIN_DEF(GPIOB, 15)  // TIM12_CH2, AF9

// --- TFT touch controller (XPT2046 on the panel module, J6 pins 22-27) ------
#define PIN_T_CS        PIN_DEF(GPIOC, 13)  // J6 24
#define PIN_T_SCK       PIN_DEF(GPIOB, 0)   // J6 23
#define PIN_T_MISO      PIN_DEF(GPIOB, 2)   // J6 26, BOOT1, R12 10K pull-down
#define PIN_T_MOSI      PIN_DEF(GPIOF, 11)  // J6 25
#define PIN_T_PEN       PIN_DEF(GPIOB, 1)   // J6 27 through R17 10K, active low

// --- buzzer ----------------------------------------------------------------
#define PIN_BEEP        PIN_DEF(GPIOB, 10)  // TIM2_CH3, AF1

// --- push buttons ----------------------------------------------------------
#define PIN_KEY_UP      PIN_DEF(GPIOA, 0)   // active high
#define PIN_KEY0        PIN_DEF(GPIOB, 9)   // active low
#define PIN_KEY1        PIN_DEF(GPIOB, 8)   // active low

// --- USART1 (CH340 USB-TTL) ------------------------------------------------
#define PIN_USART1_TX   PIN_DEF(GPIOA, 9)
#define PIN_USART1_RX   PIN_DEF(GPIOA, 10)

// --- status LEDs -----------------------------------------------------------
#define PIN_LED_HDD     PIN_DEF(GPIOF, 9)   // disk activity
#define PIN_LED_STATUS  PIN_DEF(GPIOF, 10)  // steady / slow blink / fast blink

// --- TF card (SDIO, 4-bit) -------------------------------------------------
#define PIN_SDIO_D0     PIN_DEF(GPIOC, 8)
#define PIN_SDIO_D1     PIN_DEF(GPIOC, 9)
#define PIN_SDIO_D2     PIN_DEF(GPIOC, 10)
#define PIN_SDIO_D3     PIN_DEF(GPIOC, 11)
#define PIN_SDIO_CLK    PIN_DEF(GPIOC, 12)
#define PIN_SDIO_CMD    PIN_DEF(GPIOD, 2)

// ---------------------------------------------------------------------------
// GPIO
// ---------------------------------------------------------------------------
void gpio_config(board_pin_t p, uint32_t mode, uint32_t pupd, uint32_t otype,
                 uint32_t speed, uint32_t af);
void gpio_write(board_pin_t p, int value);
int  gpio_read(board_pin_t p);
void gpio_set_af(board_pin_t p, uint32_t af);

// ---------------------------------------------------------------------------
// Clock / time
// ---------------------------------------------------------------------------
void board_init(void);
void board_clock_init(void);
uint32_t board_sysclk_hz(void);
uint32_t board_apb1_hz(void);
uint32_t board_apb2_hz(void);
uint32_t board_tim2_hz(void);
uint32_t board_tim12_hz(void);
int  board_clock_source(void);   // 0 HSI, 1 HSE direct, 2 PLL-HSE, 3 PLL-HSI
int  board_dwt_ok(void);         // 1 when delay_us() uses the cycle counter
uint32_t millis(void);
void delay_ms(uint32_t ms);
void delay_us(uint32_t us);
// 1 when DWT_CYCCNT was proven to advance (0 on simulators without a cycle
// counter; delay_us then uses a busy loop).
int  board_dwt_ok(void);

// ---------------------------------------------------------------------------
// Board services
// ---------------------------------------------------------------------------
// percent = 0 turns the backlight off; 1..100 sets the PWM duty. The switch is
// a PNP, so the firmware inverts the duty internally.
void backlight_set(uint8_t percent);
// PF9 = disk activity, PF10 = status. The status LED is steady on when running,
// blinks slowly during init/pause and fast on errors (no TF card, CPU fault).
void board_leds_init(void);
void board_led_hdd(int on);
void board_led_error(int on);
void board_led_paused(int on);
void board_led_init_done(void);
int  key_up_pressed(void);
int  key0_pressed(void);
int  key1_pressed(void);
void board_uptime_clock(int *year, int *mon, int *day, int *hour, int *min,
                        int *sec);

#endif // BOARD_H
