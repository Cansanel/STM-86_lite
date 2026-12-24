# Porting Guide

This guide explains how to port the STM-86 LITE firmware to another MCU or
board, and what must be checked to preserve emulator behaviour.

## 1. Minimum platform requirements

A practical target needs:

- Cortex-M4F (or better) with FPU, at least ~300 KB Flash and ~36 KB static
  RAM plus stack; 216 MHz gives roughly 1.3-1.4 MIPS reported by STATUS on the
  reference board.
- **64 KB of CCM / tightly coupled RAM** (or equivalent fast internal SRAM)
  for the hot 8086 blocks, video block and 7 code-cache slots. Without CCM,
  sections must be moved to normal SRAM and cache slot counts reduced.
- **1 MB of external 16-bit asynchronous SRAM** on FMC/FSMC (or a custom
  memory backend) to hold the 8086 guest address space.
- A 16-bit 8080 parallel LCD interface (or an adapter driver) for the panel.
- A TF/SD card interface (SDIO or SPI) and one UART with a framed protocol.
- Optional but expected for full functionality: resistive touch controller,
  three buttons, two LEDs, an active buzzer and backlight switch.

## 2. Files to change per board

| Area | Files | What to change |
|---|---|---|
| Pin map | `firmware/src/board.h` | `PIN_*` definitions, active levels and comments |
| MCU registers | `firmware/src/regs.h` | Minimal register layout for the target MCU family |
| Clock/GPIO | `firmware/src/board.c` | Clock tree (PLL, PLL48CLK, APB prescalers, Flash wait states), GPIO/AF setup, SysTick, LED polarity |
| Linker layout | `firmware/linker/STM32F429ZGTx_LITE.ld` | FLASH/RAM/CCM regions and section placements (`.ccm`, `HOT_*`, video block) |
| Memory constants | `firmware/src/mem_map.h`, `firmware/src/emu/stm86_mem.c` | External SRAM base/size, LCD command/data addresses, block table assumptions |
| FMC/FSMC SRAM | `firmware/src/bsp/bsp_sram.c` | Chip-select setup, timing training registers, full-test patterns |
| LCD panel | `firmware/src/bsp/bsp_lcd.c/.h` | Command/data access, init sequence, geometry, DMA stream/self-test or PIO path |
| Touch | `firmware/src/bsp/bsp_touch.c` | Bit-bang SPI pins/timing, ADC mapping, calibration path |
| Storage | `firmware/src/bsp/bsp_sdio.c`, `bsp_sdspi.c`, `bsp_sdcard.c` | SDIO peripheral base/DMA streams, SPI fallback pins, clock training limits |
| UART | `firmware/src/bsp/bsp_uart.c` | USART instance, pins, baud generator, IRQ handlers |
| Buzzer/backlight | `firmware/src/bsp/bsp_beep.c`, `firmware/src/board.c` | Timer channel, active level, PWM polarity |
| Startup | `firmware/src/startup.c` | Vector table, memory copy/zero init, FPU enable |
| Build | `firmware/build.ps1` | CPU/FPU flags, include paths, linker script path, hot-file `-O3` list |

Everything under `firmware/src/emu/` (CPU, memory, video, sound, mouse, EMS,
state), `firmware/src/proto/`, `osd.c` and `osk.c` is hardware-independent
apart from the interfaces in `board.h`, `bsp_*` headers and `mem_map.h`.

## 3. Porting steps

### Step 1: Bring up clock and UART

1. Implement `board_clock_init()` so the core clock, APB clocks and PLL48CLK
   (needed by SDIO) are valid; keep the boot fallback paths (overdrive ->
   168 MHz, HSE -> HSI) or adapt them.
2. Implement `bsp_uart.c` for USART1 (115200 8N1) and verify the raw boot
   banner and `proto_log()` frames are visible on a serial terminal.

### Step 2: Adapt linker and memory layout

1. Place `g_hot_low`, `g_hot_bios`, `g_hot_page31`, `g_hot_cache` and
   `g_video_block` in fast internal/CCM regions per `mem_map.h` and
   `stm86_mem.c`. The linker script in the release defines the exact section
   names (`.ccm`, `.hot_low`, `.hot_bios`, `.hot_page31`, `.hot_cache`,
   `.video_block`).
2. Keep at least ~8 KB of stack; the main RAM region is already tight.
3. Check that DMA-accessible buffers (LCD line buffers, SDIO buffers) stay in
   normal SRAM, not CCM: DMA cannot access CCM on STM32F4.

If the target has no CCM, reduce the code-cache slots and relocate hot pages;
do not exceed the block table assumptions in `stm86_mem.c`.

### Step 3: External SRAM (FMC/FSMC)

1. Wire a 16-bit asynchronous SRAM to a chip select and set the mapping base in
   `mem_map.h` (`EXT_SRAM_BASE`) and `stm86_mem.c`.
2. Adapt `bsp_sram.c` FMC timing training. The trainer measures read/write
   patterns and full-chip integrity; keep the re-verify step after LCD/SD
   initialisation.
3. Confirm the external SRAM layout in `docs/HARDWARE.md`: normal guest RAM,
   VGA plane 0/1 low half, EGA/VGA plane 2/3 and EMS pool all share the same
   1 MB, while pages 0/23 stay in internal memory.

### Step 4: Display adapter

1. Implement `bsp_lcd.c` accessors for command/data (the reference uses an
   8080 16-bit bus on FMC NE4 with RS on FMC_A6).
2. Port the panel init sequence for the chosen controller and set landscape
   orientation + RGB565.
3. Keep the line-streaming API (`lcd_write_line_async`/`lcd_dma_flush`) and
   the DMA self-test, or implement the same functions with PIO. The emulator
   presenter relies on double-buffered line writes; it does not need a full
   frame buffer.
4. Set `LCD_PANEL_W`/`LCD_PANEL_H` and adjust `recalc_view()` assumptions if
   the panel is not 320x240.

### Step 5: Touch, storage and user I/O

1. Adapt `bsp_touch.c` for the touch controller pins/timing and keep the
   calibration save path `/STM86/TOUCH.CAL` (fallback `/TOUCH.CAL`).
2. Adapt SDIO/SPI storage. Preserve the layered fallback:
   SDIO 4-bit -> SDIO 1-bit -> bit-banged SPI, plus speed training and runtime
   recovery (`bsp_sdcard.c`). If the board has only SPI, `bsp_sdcard.c` can be
   configured to start/only use SPI.
3. Map keys, LEDs, buzzer and backlight in `board.h`/`board.c`; note the
   reference wiring is active-low for LEDs, buzzer, touch PEN and backlight
   PNP switch.
4. Keep the boot-time checks (`splash_base`, `boot_trace`, SRAM/LCD/SD
   training logs) so failures are diagnosable from the serial banner.

### Step 6: Host protocol and tools

`protocol.c/.h` is portable. The PC host (`pc/stm86_host.py`) expects:

- USART1 at 115200 8N1 with the A5 5A frame format.
- STATUS (`0x91`) payload layout and LITE_STATUS (`0x92`) payload layout as
  decoded in `proto.c`.
- DTR/RTS kept inactive if the board uses the CH340X auto-ISP circuit.
- Disk images in `/STM86/IMAGES` (default `HD.IMG`/`FD.IMG`) on a FAT volume.

If the target changes the UART instance or baud rate, update the host
argument (`--port`, `--baud`) and documentation.

## 4. Bring-up checklist

1. Serial boot banner shows expected clock, SRAM, LCD, SD and emulator init
   lines; no error dialog on the panel.
2. SRAM trainer reports 1 MB OK and measured read/write MB/s.
3. LCD DMA self-test passes (or PIO fallback is intentional); boot splash is
   clean and no rows are missing.
4. TF card mounts; `/STM86/IMAGES/HD.IMG` and/or `FD.IMG` open; FreeDOS reaches
   `A:\>`.
5. OSD opens; DISPLAY zoom/pan, DISK image browser (starts at `/STM86`),
   SYSTEM info and touch calibration work.
6. `python pc/stm86_host.py --selftest` passes; real serial link reports
   STATUS/LITE_STATUS and keyboard/mouse/text input works.
7. Keyboard/mouse/touch/PS2 paths work in a known guest (e.g. Windows 3.0
   desktop and a text-mode DOS application).
8. Snapshot save/load writes `/STM86/SAVES/AUTO.S86` and restores CPU/video
   state.

## 5. Common pitfalls

- **DMA and CCM:** placing LCD line buffers or SDIO buffers in CCM breaks DMA
  silently. Keep them in SRAM.
- **Cache coherency:** disk loads, snapshot restores and REP bulk writes must
  call `mem_cache_invalidate()`; otherwise stale code-cache slots execute.
- **External SRAM overlap:** do not place new buffers at canonical offsets
  used by VGA planes/EMS pool or hot pages without updating the block table.
- **Clock/PLL48:** SDIO needs PLL48CLK; verify `RCC_PLLCFGR` and the SDIO
  clock divider source on the target.
- **Reset behaviour:** if the target does not reset the TF card on NRST,
  keep the card recovery/retraining delays and `sd_recover_card()` logic.
- **Panel bus width:** on a 16-bit FMC 8080 bus, FMC_A6 becomes HADDR[7], so
  the data register offset is `base + 0x80`; a different bus width changes the
  RS offset.
