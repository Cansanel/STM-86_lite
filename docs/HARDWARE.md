# STM-86 LITE Hardware Description

This document describes the board-level circuit, pin assignments, bus timing
and memory map used by the STM-86 LITE firmware. All pin definitions live in
[`firmware/src/board.h`](../firmware/src/board.h) and
[`firmware/src/mem_map.h`](../firmware/src/mem_map.h).

## 1. Board overview

```text
                 +--------------------------------------+
   USB 5V -------|  LDO 3.3V   power / reset / BOOT0    |
                 +------------------+-------------------+
                                    |
                         +----------+-----------+
                         | STM32F429ZGT6        |
                         | LQFP144, 216 MHz     |
                         +--+--------+--------+--+
                            |        |        |
             FMC NE4 (8080) |        |        | FMC NE3 (16-bit)
             +--------------+        |        +-----------------+
             |                       |                          |
      +------v-------+        +------v------+          +--------v---------+
      | ILI9341      |        | TF card     |          | IS62WV51216      |
      | 320x240 TFT  |        | SDIO 4-bit  |          | 512K x 16 = 1 MB |
      | XPT2046 touch|        | + SPI fallb.|          | 8086 guest RAM   |
      +--------------+        +-------------+          +------------------+
                                    |
                           USART1 PA9/PA10 -> CH340X USB-TTL
                           (115200 8N1, binary protocol)

      Keys: KEY_UP PA0, KEY0 PB9, KEY1 PB8
      LEDs: HDD PF9, STATUS PF10
      Buzzer: PB10 / TIM2_CH3 (5 V active buzzer, low-active)
      Backlight: PB15 / TIM12_CH2 through Q2 9012 PNP switch
```

The board is a generic STM32F407ZGT6 LQFP144 development board populated with
an **STM32F429ZGT6** (pin-compatible LQFP144, with FMC and more SRAM). The
firmware uses a minimal bare-metal register header
([`firmware/src/regs.h`](../firmware/src/regs.h)) and does not depend on HAL
or vendor libraries.

## 2. Power, reset and clock tree

- Supply: 5 V from USB or the 5 V rail; the board provides 3.3 V for the MCU,
  the TFT panel and the TF card. Decoupling capacitors are fitted per board
  design.
- Reset: the board `NRST` net resets the MCU and is also wired to the TFT
  panel reset (J6 pin 1). The reset button is wired to `NRST`.
- **Important:** `NRST` does **not** remove power from the TF card or erase
  external SRAM/CCM contents; the firmware therefore performs a full TF card
  recovery and speed retraining at every boot.
- Boot mode: `BOOT0` is pulled down through a 10 kOhm resistor (shared with
  the touch MISO line on PB2). The on-board CH340X auto-ISP circuit drives
  `RST`/`BOOT0` from DTR/RTS; host software keeps DTR/RTS inactive after
  opening the serial port to avoid entering the system bootloader.

Clock configuration (`board_clock_init()`):

| Item | Value |
|---|---|
| HSE | 8 MHz crystal (fallback: 16 MHz HSI through PLL) |
| SYSCLK | 216 MHz with overdrive, 168 MHz fallback |
| PLL setup | M=8 (HSE), N=432, P=2, Q=9 -> 48 MHz PLL48CLK |
| Flash latency | 6 wait states at 216 MHz, 5 WS at 168 MHz |
| APB1 / APB2 | 27 MHz / 54 MHz at 216 MHz (42 / 84 MHz fallback) |
| Timers | APB timer clock = 2 x PCLK when the APB prescaler is not 1 |
| SDIO clock | derived from PLL48CLK (48 MHz) |

If overdrive fails the firmware falls back to 168 MHz; if the HSE crystal
fails it runs the PLL from HSI; if every PLL path fails it stays on 16 MHz
HSI (the boot trace prints the active source and `SDIO has no card clock` in
that case).

## 3. Pin map

### 3.1 MCU side

| Function | MCU pin | LQFP144 pin | Notes |
|---|---|---:|---|
| USART1 TX | PA9 | 101 | to CH340X RX, 115200 8N1 |
| USART1 RX | PA10 | 102 | from CH340X TX, pull-up |
| Buzzer | PB10 | 69 | TIM2_CH3 AF1, active-low 5 V active buzzer |
| KEY_UP | PA0 | 34 | active high |
| KEY0 | PB9 | 139 | active low |
| KEY1 | PB8 | 137 | active low |
| T_CS | PC13 | — | XPT2046 chip select |
| T_SCK | PB0 | — | software SPI clock |
| T_MISO | PB2 | — | BOOT1, 10 kOhm pull-down R12 |
| T_MOSI | PF11 | — | software SPI data out |
| T_PEN | PB1 | — | touch pen-down, 10 kOhm R17, active low |
| TF D0..D3 | PC8..PC11 | — | SDIO D0..D3 |
| TF CLK | PC12 | — | SDIO CLK |
| TF CMD | PD2 | — | SDIO CMD |
| LCD backlight | PB15 | — | TIM12_CH2, through Q2 9012 PNP, active low |
| HDD LED | PF9 | — | active low |
| STATUS LED | PF10 | — | active low |
| FMC NE3 | PG10 | — | external SRAM chip select (`0x68000000`) |
| FMC NE4 | PG12 | — | TFT panel chip select (`0x6C000000`) |

### 3.2 FMC external SRAM (IS62WV51216)

The 512K x 16 asynchronous SRAM is connected to FMC bank 1 / NE3 in
non-multiplexed 16-bit mode with separate address lines, mapped to
`0x68000000`.

| SRAM signal | MCU pin(s) |
|---|---|
| D0-D1 | PD14, PD15 |
| D2-D3 | PD0, PD1 |
| D4-D12 | PE7..PE15 |
| D13-D15 | PD8, PD9, PD10 |
| A0-A5 | PF0..PF5 |
| A6-A9 | PF12..PF15 |
| A10-A15 | PG0..PG5 |
| A16-A18 | PD11, PD12, PD13 |
| NWE | PD5 |
| NOE | PD4 |
| NBL0 / NBL1 | PE0 / PE1 |
| NE3 | PG10 |

FMC timing is not hard-coded. `bsp_sram.c` trains `ADDSET/DATAST/BUSTURN`
using 32 KB pattern probes, full 1 MB multi-pattern verification, a minimum
write-pulse constraint, and re-verifies after LCD/SD initialisation so the
selected timing stays reliable with other FMC masters active. The chosen
timing and measured streaming bandwidth appear in the boot trace and OSD INFO
page.

### 3.3 TFT panel and touch (J6 32-pin FFC)

Panel: **MCT024L6W240320PML-1618BIT**, 2.4 inch, 240 x RGB x 320, ILI9341
controller with an XPT2046 resistive touch controller on the same flex cable.
The firmware drives it in landscape orientation (320 x 240).

| J6 pin | Function | MCU connection |
|---|---|---|
| 1 | RST | board `NRST` (no GPIO control) |
| 3..18 | DB15..DB0 | FMC_D15..D0 |
| 19 | RD | FMC_NOE |
| 20 | WR | FMC_NWE |
| 21 | RS / D/C | FMC_A6 (HADDR[7] on a 16-bit bus) |
| 22 | CS | FMC_NE4 (PG12) |
| 23 | T_SCK | PB0 |
| 24 | T_CS | PC13 |
| 25 | T_MOSI | PF11 |
| 26 | T_MISO | PB2 (BOOT1, R12 10K pull-down) |
| 27 | T_PEN | PB1 (through R17 10K, active low) |
| 28 | Backlight switch | PB15 -> Q2 9012 PNP base |
| 29, 30 | GND | ground |
| 31, 32 | 3.3 V | supply |

The 16-bit 8080 bus maps the panel to FMC NE4 at `0x6C000000`:

- command register: `*(volatile uint16_t *)0x6C000000`
- data register: `*(volatile uint16_t *)0x6C000080`

`FMC_A6` is `HADDR[7]` on a 16-bit bus, so the data register is offset by
`0x80`. The firmware initialises the ILI9341 power/gamma sequence, sets
`MADCTL = 0xE8` (landscape, BGR, mirrored axes) and RGB565 pixel format.

Panel line streaming uses **DMA2 stream 0** in memory-to-memory mode from
line buffers in SRAM3 (DMA cannot reach CCM). A boot self-test verifies that
DMA actually moves pixels to the panel; on failure the presenter falls back
to PIO automatically. SDIO uses DMA2 streams 3 and 6, so the panel stream and
card streams never collide.

The XPT2046 is driven by **bit-banged SPI mode 0** because the touch pins do
not map to a hardware SPI peripheral. Raw 12-bit ADC samples can be mapped
with a default 300..3800 range or with a five-point affine calibration saved
to `/STM86/TOUCH.CAL` (fallback `/TOUCH.CAL`).

### 3.4 TF card socket

| TF card signal | MCU pin |
|---|---|
| D0 | PC8 |
| D1 | PC9 |
| D2 | PC10 |
| D3 | PC11 |
| CLK | PC12 |
| CMD | PD2 |

The storage stack tries **SDIO 4-bit**, then **SDIO 1-bit**, then a
**bit-banged SPI** fallback on the same pins. SDIO speed training tries
multiple clock dividers (24/16/12/9.6/8/6.86/6/5.33 MHz), filters each step
with a 32 KB read and confirms the final clock with a 512 KB read; a DMA read
self-test decides whether DMA or PIO is used. Runtime errors step the speed
cap down and re-initialise the card without losing the mounted volume.

The card is **not power-cycled by NRST**, so boot code allows recovery time
after a warm reset or debugger reset.

### 3.5 USB-UART and auto-ISP circuit

- USART1 (PA9/PA10) connects to a **CH340X** USB-TTL bridge at 115200 8N1.
- The CH340X DTR/RTS lines drive two transistors connected to `RST` and
  `BOOT0` (the common auto-ISP circuit). Opening a port can assert these
  lines and reset the MCU into its system bootloader; `stm86_host.py`
  explicitly keeps DTR/RTS inactive for the whole session.

### 3.6 Buttons, LEDs and buzzer

| Item | Pin | Behaviour |
|---|---|---|
| KEY_UP | PA0 | active high; short press toggles overlay / menu action; long press opens/closes OSD |
| KEY0 | PB9 | active low; short press toggles OSK / moves down in menu; long press goes back or starts touch calibration |
| KEY1 | PB8 | active low; short press toggles OSD |
| HDD LED | PF9 | active low; lights on disk activity |
| STATUS LED | PF10 | active low; steady on when running, slow blink during init/pause, fast blink on error |
| Buzzer | PB10 / TIM2_CH3 | 5 V DC-driven active buzzer, low-active; the timer holds a steady low level while a tone is requested, so the buzzer generates its own pitch |

LCD backlight: PB15 / TIM12_CH2 drives the base of **Q2 (9012 PNP)**; the
firmware inverts the PWM duty so `backlight_set(0)` turns it off and
`backlight_set(100)` gives full brightness.

## 4. Memory map

### 4.1 On-chip memory and linker regions

```text
0x20000000  32 KB  HOT_LOW      guest page 0 (0x00000-0x07FFF)
0x20008000  32 KB  HOT_BIOS     guest page 30 (0xF0000-0xF7FFF)
0x20010000  32 KB  HOT_PAGE31   guest page 31 (0xF8000-0xFFFFF, fonts/ROM stub)
0x20018000  52 KB  HOT_CACHE    13 x 4 KB code-cache slots
0x20025000  44 KB  RAM          .data/.bss + main stack (8 KB reserved)
0x10000000  32 KB  video block  guest page 23 (0xB8000-0xBFFFF)
0x10008000  ~3 KB  registers, page/block tables, decode tables
0x10008C60  28 KB  7 x 4 KB code-cache slots (CCM)
```

Guest RAM is addressed through a 256-entry 4 KB block table (`g_blk4k`).
Hot blocks (pages 0, 30, 31) and video page 23 live in internal SRAM/CCM;
other pages live in the external SRAM. Twenty unified code-cache slots (7 in
CCM + 13 in SRAM) cache frequently executed 4 KB pages with write-through and
bulk invalidation.

### 4.2 Guest 8086 address space

| Guest physical range | Page | Backing store |
|---|---:|---|
| `0x00000-0x07FFF` | 0 | internal `g_hot_low` |
| `0x08000-0xB7FFF` | 1-22 | external SRAM (normal RAM; `A0000-AFFFF` VGA plane 0, `B0000-B7FFF` plane 1 low half) |
| `0xB8000-0xBFFFF` | 23 | CCM `g_video_block` (text/CGA window, plane 1 high half) |
| `0xC0000-0xEFFFF` | 24-29 | open-bus/EMS window; physical bytes used for EGA/VGA plane 2/3 and EMS pool |
| `0xF0000-0xF7FFF` | 30 | internal `g_hot_bios` |
| `0xF8000-0xFFFFF` | 31 | internal `g_hot_page31` (fonts/ROM stub) |

### 4.3 External SRAM physical layout

| Offset from `0x68000000` | Size | Use |
|---|---:|---|
| `0x00000-0x07FFF` | 32 KB | unused as canonical backing (page 0 lives in internal SRAM) |
| `0x08000-0xB7FFF` | 704 KB | guest normal RAM + VGA plane 0 / plane 1 low half |
| `0xB8000-0xBFFFF` | 32 KB | unused as canonical backing (page 23 lives in CCM) |
| `0xC0000-0xDFFFF` | 128 KB | EGA/VGA plane 2 + plane 3 |
| `0xE0000-0xFFFFF` | 128 KB | EMS page pool (8 x 16 KB) |

Do not place new buffers in `0x00000-0x07FFF` or `0xB8000-0xBFFFF` without
checking the linear memory and video/EMS mapping logic.
