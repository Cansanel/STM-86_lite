# STM-86 LITE Firmware Architecture

This document describes the firmware structure, boot flow, 8086 emulation core,
memory/video pipeline, host protocol and storage conventions.

## 1. Source layout

```text
firmware/src/
├── main.c              boot sequence, splash/boot trace, adaptive main loop
├── board.c / board.h   clock tree, GPIO, keys, LEDs, board services
├── startup.c           vector table, .data/.bss/.ccm copy/zero, clock handoff
├── regs.h              minimal bare-metal STM32F429 register definitions
├── mem_map.h           FMC external SRAM/LCD addresses
├── boot_logo.c/.h      generated boot splash bitmap
├── osd.c / osd.h       OSD menu, disk browser, fault dialogs, INFO pages
├── osk.c / osk.h       on-screen keyboard, touch calibration UI, touch mouse
├── bsp/
│   ├── bsp_lcd.c/.h    ILI9341 8080 bus, DMA line streaming, boot self-test
│   ├── bsp_sram.c/.h   FMC NE3 timing training and full pattern tests
│   ├── bsp_sdio.c/.h   SDIO 4-bit/1-bit driver, speed and DMA training
│   ├── bsp_sdspi.c     bit-banged SPI fallback on the same TF pins
│   ├── bsp_sdcard.c/.h card recovery, speed step-down, fallback coordination
│   ├── bsp_touch.c/.h  XPT2046 bit-bang SPI, filtering, 5-point calibration
│   ├── bsp_uart.c/.h   USART1 + ring buffers
│   ├── bsp_beep.c/.h   TIM2_CH3 active buzzer driver
│   ├── storage.c/.h    FatFs mount, disk images, swap/cycle, remount
│   └── third_party/fatfs/  FatFs R0.x
├── emu/
│   ├── stm86_cpu.c     8086 interpreter, fast dispatch, interrupts, snapshots
│   ├── stm86_mem.c     4 KB block table, code cache, bulk writes
│   ├── stm86.h         CPU/register/memory interfaces
│   ├── emu_plat.c      BIOS load/patch, disk/memory/console platform calls
│   ├── emu_int.c       DOS version spoof, INT hooks, BIOS PS/2 stub
│   ├── emu_video.c/.h  MDA/HGC/CGA/EGA/VGA/MCGA adapters, renderer, OSD overlay
│   ├── emu_sound.c/.h  8253 PIT, IRQ0, PC speaker
│   ├── emu_mouse.c/.h  INT 33h + PS/2 mouse queue and callbacks
│   ├── emu_ems.c/.h    LIM EMS 4.0 subset
│   ├── emu_serial.c/.h virtual COM1 bridge to the host protocol
│   ├── emu_osd.c/.h    top-right MIPS/FPS/CS:IP overlay
│   ├── emu_state.c/.h  S86S snapshot save/load (CPU + I/O + memory)
│   ├── bios_image.c    8086tiny-style BIOS image
│   ├── font_data.c/.h  VGA/EGA/CGA font tables (VileR Oldschool PC Font Pack)
│   ├── rom_fonts.c/.h  ROM font copies
│   └── font8x8.c       small OSD font
└── proto/
    └── proto.c/.h      framed UART protocol + console redirection
```

## 2. Boot flow and main loop

```text
Reset_Handler (startup.c)
  └─ copy .data, zero .bss/.ccm, enable FPU, call main()

main.c
  ├─ board_init()                GPIO defaults (LEDs, buzzer off, keys, ...)
  ├─ uart_init(115200)
  ├─ proto_init()
  ├─ boot_banner()               raw ASCII banner on USART1
  ├─ sram_init() / sram_train()  FMC NE3 timing + full 1 MB verification
  ├─ lcd_init()                  ILI9341 init + DMA line self-test
  ├─ osk_init(), backlight_set(40)
  ├─ splash_base() / boot_trace() boot logo, progress bar, log lines
  ├─ storage_init()              FatFs mount, open HD.IMG/FD.IMG
  ├─ beep_init(), touch_init(), touch_cal_load()
  ├─ emu_init()                  memory, CPU, BIOS, video, sound, EMS, INT hooks
  └─ main loop:
       emu_run_slice(adaptive budget)  # execute 8086 instructions
       emu_video_tick()                # present dirty rows / overlay
       emu_mouse_service()
       osd_poll() / osk_poll()
       proto_poll()                    # UART frames / console
       storage_service()               # periodic f_sync
       beep_service() / uart_tx_pump()
```

The main loop uses an adaptive slice: the number of guest instructions per
pass is adjusted from the previous pass duration, keeping input, video and
UART responsiveness while maximizing throughput when idle.

## 3. 8086 CPU core

- Real-mode 8086/8088 model with a flat 20-bit, 1 MB address space.
- Register file and decode tables reside in CCM (`g_ccm`, `g_op_info`,
  `g_op_len`, `g_rm_info`, `g_cond_info`) so per-instruction access never
  contends with FMC/SDIO.
- `cpu_run_slice()` uses local `ip/evt/remaining` variables; events (PIT tick,
  video tick, host input, trap flag, IRQ) are polled every 64 instructions.
- Hot instruction paths are dispatched through a 256-entry computed-goto
  table: MOV/ALU/TEST/XCHG/LEA/LES/LDS, Jcc, LOOP/JCXZ, near/far CALL/JMP,
  RET/RETF/IRET, PUSH/POP/PUSHA/POPA/PUSH imm, ENTER/LEAVE, IMUL immediate,
  INC/DEC, shifts/rotates, MOVS/STOS/LODS/REP, IN/OUT and common no-op
  prefixes. Cold/complex opcodes use the generic interpreter.
- Supported 186/286 helper forms include PUSHA/POPA, ENTER/LEAVE, IMUL
  immediate, BOUND, INS/OUTS and C0/C1 immediate shifts, needed by DOS drivers
  and Windows-era software.
- Flags are packed into a 32-bit word in CCM for fast updates; the byte view
  (`regs8[FLAG_*]`) is synchronised for interrupts, snapshots and slow paths.
- Interrupt handling covers BIOS/DOS vectors, INT 10h graphics, INT 13h disk,
  INT 15h mouse/PS2, INT 16h keyboard, INT 21h DOS hooks, INT 2Fh, INT 33h
  mouse and INT 67h EMS. The BIOS image is patched at runtime with fonts, PS/2
  and mouse stubs and EMS entry points.
- 8253 PIT channel 0 raises IRQ0 (18.2 Hz default, reprogrammable by the
  guest); channel 2 plus port 0x61 drives the PC speaker/buzzer.
- Snapshot state is 96 bytes of registers/flags plus I/O port state and guest
  memory; see `emu_state.c`.

## 4. Memory subsystem

- Guest RAM is a 1 MB flat space backed by:
  - internal hot blocks (pages 0, 30, 31),
  - CCM video block (page 23),
  - external FMC SRAM (remaining pages),
  - 20 unified 4 KB code-cache slots (7 in CCM, 13 in SRAM).
- `g_blk4k[256]` maps each 4 KB guest block to its backing pointer plus flags
  (`MEM_BLK_CACHED`, ...). Writes to cached blocks update both the slot and
  the canonical backing (write-through), so self-modifying code never sees
  stale instructions.
- Bulk writers (disk load, snapshot restore, REP MOVS fast path) call
  `mem_cache_invalidate()` before writing canonical memory directly.
- Fetch windows are precomputed per 4 KB block (`fetch_start`/`fetch_limit`)
  and combine zero-page parking, register overlay, video/ROM exclusions and
  cross-block checks into a few range comparisons.
- The `/STM86` TF card directory is mounted through FatFs; disk images are
  accessed as files and mapped to BIOS INT 13h drive 0 (C:) and drive 1 (A:).

## 5. Video subsystem

- Adapters: `AUTO / MDA / HGC / CGA / EGA / VGA / MCGA`.
- Text modes: MDA 9x14, EGA 8x14, VGA 8x16/9x16, 80x25 grids, cursor, blink,
  CRTC start address/paging.
- Planar EGA/VGA: four independent 64 KB planes in the CPU aperture
  (`A0000/B0000/C0000/D0000`), with sequencer, graphics controller, attribute
  controller and CRTC registers, write modes 0-3, latches, bit mask,
  set/reset, ALU, rotate, odd/even mode and map mask.
- VGA mode 13h: 256-entry DAC palette, RGB565 lookup table, linear VRAM.
- CGA/HGC/MCGA modes: CGA 2/4 colour, Hercules 720x348, MCGA 1 bpp.
- BIOS INT 10h subset for mode set, cursor, scroll, character/pixel output,
  pixel read and palette.
- Rendering samples guest VRAM directly into the 320x240 panel without a full
  framebuffer:
  - text mode uses per-row dirty bits and redraws only changed character rows;
  - graphics mode tracks dirty source scanlines and rebuilds only affected
    panel rows, plus forced rows when overlays/view change;
  - rows are copied into double-buffered line buffers in SRAM and streamed to
    the panel via DMA2 stream 0 (PIO fallback if the boot self-test fails);
  - refresh rates 5/10/24/30/48/60 FPS (default 30) and a 200 ms no-write
    self-heal full repaint prevent holes;
  - optional top-right overlay shows MIPS/FPS/CS:IP on a solid black box.
- Scaling modes are managed by `recalc_view()`: FIT fractional scaling
  centred, 1:1 clipped with pannable origin, 1:2/1:4 integer downscale and
  FILL stretch. Planar 2x2 downsampling uses nibble-spread lookup tables and a
  precomputed 16x16 palette average table.

## 6. Input, sound and storage

- Touch: raw samples are filtered/calibrated to panel coordinates, then mapped
  through the current zoom/viewport to guest source pixels and internal
  640x400 mouse coordinates. INT 33h receives absolute positions and
  relative mickeys; PS/2 packets carry source-pixel deltas and are injected
  through IRQ12/INT 15h C2. Text mode draws a firmware mouse cursor.
- OSK: on-screen keyboard with opacity and small/large key modes; key presses
  invert colours until release.
- Sound: PIT channel 0 IRQ0 and channel 2/port 0x61 speaker state; the board
  buzzer is driven by TIM2_CH3 as a steady active-low level.
- Storage: FatFs on TF card; default `/STM86` layout; OSD image browser and
  protocol disk commands support cycle/swap/write-protect/boot-order. Errors
  trigger remount and speed-cap step-down without dropping the guest drive.

## 7. OSD and fault UI

The OSD is a 240x112 one-bit canvas with shadow, title bar buttons (back,
close), scrolling arrows when the list has more than 8 rows, and pages:

- **DISPLAY**: adapter, zoom, view X/Y, view home, refresh rate
- **DISK IMAGES**: drive A/C image browser, boot order, write protect
- **SYSTEM**: DOS version (7.10/3.30/5.00/6.22/NATIVE), beeper, MIPS/FPS/CS:IP
  display, OSK opacity, OSK size, MOUSE, TOUCH MOUSE, show CPU errors, touch
  calibration, ABOUT, INFO
- **PAUSE / RESET / SAVE STATE / LOAD STATE**

Dedicated dialogs cover CPU faults (`CPU STOPPED`), missing TF card, TF I/O
errors, missing SRAM and touch calibration. The OSD is composited over live
guest rows so emulation continues while the menu is open.

## 8. Host UART protocol

Frame on USART1 (115200 8N1):

```text
A5 5A | VER=01 | TYPE | SEQ | LEN_L | LEN_H | PAYLOAD[LEN] | CRC_L | CRC_H
```

CRC is CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF) over `VER..PAYLOAD`;
maximum payload is 1024 bytes. Modes: `TERM` (raw terminal + logs), `HID`
(keyboard/mouse/text), `COM` (virtual serial bridge) and `ISP` (paused
firmware download).

Key command groups in [`firmware/src/proto/proto.h`](../firmware/src/proto/proto.h):

| Group | Commands |
|---|---|
| Session/status | HELLO, PING, GET_STATUS, SET_MODE |
| Input | KEY, KEY_RELEASE, MOUSE_REL, MOUSE_ABS, TEXT |
| Disk/state | DISK, DOS_VER, SAVE_STATE, LOAD_STATE |
| Sound/video | SOUND, BEEP, VIDEO, VIEW |
| Memory/debug | MEM_WRITE, MEM_READ, EXEC, GET_TEXT, GET_CGA, RESET |
| Download | DL_BEGIN, DL_DATA, DL_END, DL_ABORT |
| Serial | COM_RX / COM_TX |

Responses: ACK `0x80`, NACK `0x81`, PONG `0x82`, HELLO_ACK `0x83`, STATUS
`0x91` (64 bytes), LITE_STATUS `0x92` (24 bytes), MEM_DATA `0xD1`,
TEXT_DATA `0xD3`, CGA_DATA `0xD4`, LOG `0xFF`, plus terminal/com TX streams.

## 9. Snapshot format (S86S)

`emu_state_save()` writes a 32-byte header followed by CPU state (96 bytes),
1024 bytes of I/O port state and guest memory (`0x00000-0xBFFFF` and
`0xF0000-0xFFFFF`), protected by CRC32. Magic is `"S86S"`, version 1. The
`C0000-EFFFF` window is intentionally skipped because it is open-bus/EMS
scratch backed by EGA plane 3/EMS pool bytes.

## 10. Fonts and third-party code

- FatFs is vendored under `third_party/fatfs` with its original license.
- VGA/EGA/CGA fonts are derived from the VileR Oldschool PC Font Pack
  (CC BY-SA 4.0).
- The BIOS call model follows the 8086tiny-style dispatch table approach; the
  CPU core, platform layer, video engine and board support are custom for
  STM-86 LITE.
