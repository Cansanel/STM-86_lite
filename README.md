# STM-86 LITE

<p align="center">
  <img src="logo.png" width="640" alt="STM-86 LITE logo">
</p>

STM-86 LITE is a bare-metal **8086 real-mode PC emulator** running on an
**STM32F429ZGT6** development board. A 1 MB external SRAM is used as the guest
physical memory, an ILI9341 320x240 panel on the FMC 8080 bus displays
MDA/HGC/CGA/EGA/VGA/MCGA video modes, and a TF card holds floppy/hard-disk
images. Touch, an on-screen keyboard, an OSD settings menu, a PS/2 mouse, a PC
speaker and a framed UART protocol complete the platform.

The goal is to run late-1980s/early-1990s DOS and Windows-era 8086 software at
useful speed on a small Cortex-M4 board while preserving the behaviour of a
standard PC/XT-class machine.

## Features

- **8086 real-mode CPU interpreter**
  - 1 MB / 20-bit address space, segment registers and overrides, REP string
    instructions, INT/IRET, PUSH/POP, PUSHA/POPA, ENTER/LEAVE, IMUL immediate,
    shifts/rotates and the 8253 PIT.
  - Computed-goto fast dispatch for hot opcodes; a generic interpreter handles
    rarer and complex instructions.
- **Complete display pipeline**
  - MDA / HGC / CGA / EGA / VGA / MCGA adapters, text and planar graphics.
  - VGA mode 12h (640x480 16 colours), mode 13h (320x200 256 colours) and
    common EGA/VGA/CGA/HGC modes.
  - Four-plane VGA write modes 0-3, latches, bit mask, set/reset, ALU, rotate,
    odd/even mode and map mask.
  - Zoom modes FIT / 1:1 / 1:2 / 1:4 / FILL with viewport pan and HOME.
  - Optional MIPS/FPS/CS:IP overlay.
- **Input and interaction**
  - XPT2046 resistive touch with five-point calibration saved on the TF card.
  - On-screen keyboard with adjustable opacity and key size.
  - Touch-to-mouse mapping for INT 33h and PS/2 mouse paths.
  - Three board keys, OSD menu and dedicated fault displays.
- **Storage and disks**
  - FatFs FAT12/16/32 on TF card (SDIO 4-bit, SDIO 1-bit or bit-banged SPI,
    with boot-time speed training and runtime fallback).
  - A:/C: floppy/hard-disk image selection, boot order, write protection and
    state snapshots.
- **Peripherals and sound**
  - 8253 PIT channel 0 for IRQ0, channel 2 for the PC speaker (on-board active
    buzzer).
  - LIM EMS 4.0 subset with a 128 KB page pool.
  - Virtual COM1 mode and the host UART protocol.
- **System UI**
  - Boot logo, progress bar and boot trace log.
  - OSD menu for display, disks, DOS version, overlays, OSK, mouse, touch
    calibration, ABOUT and INFO pages.
  - Snapshot save/load, CPU/SRAM/TF error screens.

## Screenshots

Real-hardware captures from the STM-86 LITE 320x240 TFT panel, showing DOS and
Windows software running on the board:

<table>
<tr>
<td align="center"><img src="screenshots/doom.jpg" width="380" alt="DOOM"><br><sub><b>DOOM</b> - id Software</sub></td>
<td align="center"><img src="screenshots/tc1.jpg" width="380" alt="Turbo C 1"><br><sub><b>Turbo C</b> - IDE (1)</sub></td>
</tr>
<tr>
<td align="center"><img src="screenshots/tc2.jpg" width="380" alt="Turbo C 2"><br><sub><b>Turbo C</b> - IDE (2)</sub></td>
<td align="center"><img src="screenshots/tc3.jpg" width="380" alt="Turbo C 3"><br><sub><b>Turbo C</b> - IDE (3)</sub></td>
</tr>
<tr>
<td align="center"><img src="screenshots/helloworld.jpg" width="380" alt="Hello World compiled with Turbo C"><br><sub><b>Hello World</b> - compiled with Turbo C</sub></td>
<td align="center"><img src="screenshots/win203logo.jpg" width="380" alt="Windows 2.03 boot logo"><br><sub><b>Windows 2.03</b> - boot logo</sub></td>
</tr>
<tr>
<td align="center"><img src="screenshots/win203.jpg" width="380" alt="Windows 2.03 desktop"><br><sub><b>Windows 2.03</b> - desktop</sub></td>
<td align="center"><img src="screenshots/win300.jpg" width="380" alt="Windows 3.0"><br><sub><b>Windows 3.0</b> - real-mode desktop</sub></td>
</tr>
<tr>
<td align="center"><img src="screenshots/word1.jpg" width="380" alt="Word for Windows (1)"><br><sub><b>Microsoft Word for Windows</b> (1)</sub></td>
<td align="center"><img src="screenshots/word2.jpg" width="380" alt="Word for Windows (2)"><br><sub><b>Microsoft Word for Windows</b> (2)</sub></td>
</tr>
<tr>
<td align="center"><img src="screenshots/word3.jpg" width="380" alt="Word for Windows (3)"><br><sub><b>Microsoft Word for Windows</b> (3)</sub></td>
<td></td>
</tr>
</table>

## Hardware at a glance

See [docs/HARDWARE.md](docs/HARDWARE.md) for the full circuit-level description
and [docs/BOM.md](docs/BOM.md) for the bill of materials.

- MCU: STM32F429ZGT6 (LQFP144, Cortex-M4F, 216 MHz with overdrive, 168 MHz
  fallback, PLL48CLK = 48 MHz for SDIO).
- Guest RAM: IS62WV51216 512K x 16 (1 MB) on FMC NE3 at `0x68000000`.
- Display: MCT024L6W240320PML 2.4" 320x240 ILI9341 panel with XPT2046 touch on
  the 32-pin FFC J6, wired to FMC NE4 (`0x6C000000`, RS = FMC_A6).
- Storage: microSD/TF socket on SDIO (PC8-PC11, PC12, PD2).
- Host link: USART1 PA9/PA10 to CH340X USB-TTL, 115200 8N1.
- User I/O: KEY_UP (PA0), KEY0 (PB9), KEY1 (PB8), HDD LED (PF9), STATUS LED
  (PF10), active-low 5 V buzzer (PB10/TIM2_CH3), LCD backlight switch
  (PB15/TIM12_CH2 via Q2 9012 PNP).

## TF card layout

The default data directory is **`/STM86`** at the root of the TF card:

```text
/STM86/
├── IMAGES/
│   ├── HD.IMG          # C: hard-disk image (default)
│   └── FD.IMG          # A: floppy image (default)
├── SAVES/
│   └── AUTO.S86        # default snapshot path
├── TOUCH.CAL           # touch calibration (written by the calibration UI)
├── FIRMWARE.BIN        # optional firmware download target
└── SPEED.TMP           # temporary write-benchmark file
```

Any `*.IMG` in `/STM86/IMAGES` can be cycled from the firmware menu or selected
through the whole-card image browser (which opens at `/STM86` and can navigate
to other directories). For compatibility, the firmware also falls back to
`/HD.IMG`, `/FD.IMG`, `/TOUCH.CAL` and `/SPEED.TMP` in the card root if the
`/STM86` copies are not present.

## Repository layout

```text
.
├── firmware/
│   ├── build.ps1                 # xPack arm-none-eabi-gcc build script
│   ├── linker/STM32F429ZGTx_LITE.ld
│   └── src/
│       ├── main.c                # boot flow and main loop
│       ├── board.c / board.h     # clock, GPIO, keys, LEDs
│       ├── osd.c / osk.c         # OSD menu, fault UI, on-screen keyboard
│       ├── bsp/                  # LCD, SRAM, SDIO/SPI, touch, UART, buzzer
│       ├── emu/                  # 8086 CPU, memory, video, sound, mouse, EMS
│       ├── proto/                # UART binary protocol
│       └── third_party/fatfs/    # FatFs
├── pc/
│   ├── stm86_host.py             # Tk serial console / keyboard / touchpad GUI
│   ├── requirements.txt
│   └── run_host.bat
├── screenshots/                  # real-hardware application screenshots used in README
├── tools/
│   └── bmp2logo.py               # regenerate boot_logo.c from logo.bmp
├── logo.bmp / logo.png           # 1-bit boot splash source and README logo
└── docs/
    ├── HARDWARE.md               # circuit and pin-level hardware description
    ├── BOM.md                    # bill of materials
    ├── ARCHITECTURE.md           # firmware architecture and memory layout
    └── PORTING.md                # porting guide for other boards
```

## Building the firmware

Requirements:

- PowerShell 5+ on Windows (or adapt the compile commands to another shell).
- `arm-none-eabi-gcc` (tested with xPack GCC 15.2.1). Put it on `PATH`, set
  `ARM_GCC_BIN`, or pass `-ToolchainBin`.

```powershell
cd firmware
powershell -ExecutionPolicy Bypass -File build.ps1
# or with an explicit toolchain directory:
powershell -ExecutionPolicy Bypass -File build.ps1 -ToolchainBin "C:\tools\arm-gcc\bin"
```

Outputs go to `firmware/build/`:

- `stm86_lite.elf`
- `stm86_lite.bin`
- `stm86_lite.hex`
- `firmware.map`

`-Opt O2|O3|Os` selects the global optimisation level (default `O2`); the hot
CPU, memory and video translation units are additionally compiled with `-O3`.

The build is tight: roughly 295 KB FLASH, 36.8 KB static RAM (44 KB region with
an 8 KB stack reserve) and 64.8 KB CCM (64 KB region). See
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) before adding buffers.

## Host tool

The Python GUI in `pc/` talks to the board over USART1 and provides a serial
console, virtual keyboard, touchpad mouse, screen zoom/pan, disk management,
pause/reset, snapshot and beeper controls.

```powershell
cd pc
python -m pip install -r requirements.txt
python stm86_host.py
python stm86_host.py --port COM3
python stm86_host.py --selftest    # protocol/self-test, no hardware or Tk needed
```

Tkinter is required for the GUI (bundled with standard Python on Windows).
`pyserial` is only needed to open a real port; `--selftest` runs without it.

The host keeps DTR/RTS inactive while opening the port so the on-board CH340X
auto-ISP circuit does not hold BOOT0 low and enter the STM32 bootloader.

## Running software

- **FreeDOS** boots from `FD.IMG` to the FreeCOM prompt.
- **Windows 3.0 (real mode)** runs in VGA mode 12h with PS/2 mouse and disk
  images.
- **Microsoft Word for Windows 1.1a** included in the test Windows 2.03 image
  starts normally (the 8086 `POP SP` semantics are implemented correctly).
- Other 8086 real-mode DOS programs that use standard PC BIOS/DOS interfaces
  (INT 10h/13h/16h/33h, PIT, PC speaker, EMS subset) generally run as long as
  they do not require unsupported hardware.

Limitations:

- The CPU is an 8086 real-mode interpreter: no 286/386 protected mode, no
  virtual-8086 mode, paging or 32-bit instructions.
- Video is rendered by sampling guest VRAM into the 320x240 panel, not by
  generating original VGA timing.
- Only FAT12/16/32 is supported on the TF card (no NTFS/exFAT, no XMS).
- Audio is limited to the PC speaker buzzer; no Sound Blaster/AdLib, RTC
  crystal, USB device or I2C peripherals are fitted.

## Documentation

- [Hardware circuit description](docs/HARDWARE.md)
- [Bill of materials](docs/BOM.md)
- [Firmware architecture and memory map](docs/ARCHITECTURE.md)
- [Porting guide](docs/PORTING.md)

## Third-party components and credits

- FatFs by ChaN (`firmware/src/third_party/fatfs`, see its `LICENSE.txt`).
- VGA/EGA/CGA font data derived from the VileR Oldschool PC Font Pack
  (CC BY-SA 4.0, https://int10h.org/oldschool-pc-fonts/).
- BIOS interrupt model inspired by 8086tiny-style dispatch tables.

## Protocol summary

Frame format over USART1 (115200 8N1):

```text
A5 5A | VER=01 | TYPE | SEQ | LEN_L | LEN_H | PAYLOAD[LEN] | CRC_L | CRC_H
```

`CRC16-CCITT-FALSE` (poly `0x1021`, init `0xFFFF`) covers `VER..PAYLOAD`; the
maximum payload is 1024 bytes. Command definitions live in
[firmware/src/proto/proto.h](firmware/src/proto/proto.h). Device responses
include ACK/NACK, STATUS (`0x91`), LITE_STATUS (`0x92`), MEM_DATA (`0xD1`),
TEXT_DATA (`0xD3`), CGA_DATA (`0xD4`) and LOG (`0xFF`).
