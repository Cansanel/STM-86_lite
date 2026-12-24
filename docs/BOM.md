# Bill of Materials

This is the bill of materials for the STM-86 LITE hardware configuration used
by this firmware. Quantity is per assembled board. Where a value is not fixed
by the firmware (resistor/capacitor values, transistor part numbers), the
note asks you to confirm against the assembled board/schematic; the firmware
only relies on the electrical behaviour described in
[HARDWARE.md](HARDWARE.md).

## 1. Core and clock

| Ref | Part / value | Qty | Notes |
|---|---|---:|---|
| U1 | STM32F429ZGT6, LQFP144 | 1 | Cortex-M4F, 1 MB Flash, 192 KB SRAM + 64 KB CCM, FMC |
| Y1 | 8 MHz crystal (HSE) | 1 | With load capacitors; 16 MHz HSI is used as fallback |
| C_HSE | Crystal load capacitors | 2 | Value depends on crystal CL specification |
| C_DEC | 100 nF decoupling capacitors | multiple | One per VDD/VSS pair, placed close to MCU |
| C_BULK | 4.7 uF / 10 uF bulk capacitor | 1-2 | 3.3 V rail |
| SW_RST | Tactile reset switch | 1 | Connects NRST to GND |
| R_BOOT0 | 10 kOhm pull-down (R12) | 1 | Shared with touch MISO / BOOT0 |
| U_LDO | 3.3 V LDO regulator | 1 | Board-dependent (on-board regulator) |

## 2. External SRAM (guest memory)

| Ref | Part / value | Qty | Notes |
|---|---|---:|---|
| U2 | IS62WV51216, 512K x 16 (1 MB) asynchronous SRAM | 1 | FMC NE3, 16-bit, 3.3 V, package as fitted on board |
| C_SRAM | 100 nF decoupling capacitors | 1-2 | Near U2 VDD pins |

## 3. Display and touch

| Ref | Part / value | Qty | Notes |
|---|---|---:|---|
| LCD1 | MCT024L6W240320PML-1618BIT | 1 | 2.4" 240 x 320 TFT, ILI9341 controller, 4-wire resistive touch |
| T1 | XPT2046 touch controller | 1 | Usually integrated on the TFT module FPC |
| J6 | 32-pin FFC connector | 1 | 0.5 mm pitch; connects TFT module to FMC/touch signals |
| Q2 | 9012 PNP transistor | 1 | SOT-23; LCD backlight switch, base driven by PB15 |
| R_BL | Backlight base/limit resistors | as fitted | Board-dependent; confirm resistor values |
| R12, R17 | 10 kOhm resistors | 2 | R12 BOOT0/touch MISO pull-down; R17 series resistor on T_PEN |

## 4. Storage

| Ref | Part / value | Qty | Notes |
|---|---|---:|---|
| J_SD | MicroSD / TF card socket | 1 | Wired to SDIO D0-D3, CLK, CMD |
| R_SD | Pull-up resistors on CMD/D0-D3 | as fitted | Board-dependent; confirm card socket circuit |
| C_SD | 100 nF local decoupling | 1 | Near the TF socket |

## 5. Host interface and user I/O

| Ref | Part / value | Qty | Notes |
|---|---|---:|---|
| U3 | CH340X USB-to-UART bridge | 1 | USB connector to USART1 (PA9/PA10), 3.3 V logic |
| J_USB | USB connector | 1 | 5 V supply and serial bridge |
| Q_ISP | Auto-ISP dual NPN transistors | 2 | DTR/RTS -> RST/BOOT0, with bias resistors (board-dependent) |
| R_ISP | Auto-ISP bias resistors | as fitted | Confirm values on board |
| SW_UP, SW0, SW1 | Tactile push buttons | 3 | KEY_UP (PA0), KEY0 (PB9), KEY1 (PB8) |
| LED_HDD, LED_STATUS | 3 mm / 0805 LEDs | 2 | PF9 (disk activity), PF10 (system status), active low |
| R_LED | LED series resistors | 2 | Board-dependent |
| BZ1 | 5 V DC active buzzer | 1 | PB10 / TIM2_CH3, low-active; on IO header |
| J_IO | Expansion IO header | 1 | Exposes PB10 and other spare pins |

## 6. Not populated / not used

The firmware is designed for a reduced board without the following
peripherals (none are required):

- Battery ADC and battery fuel gauge / IP5306 power management.
- RTC 32.768 kHz crystal, I2C peripherals, USB device port.
- Audio codec or DAC/ADC (sound is limited to the PC speaker buzzer).
- Legacy handheld keyboard matrix and extra status LEDs.

## 7. Tooling / accessories

| Item | Notes |
|---|---|
| USB cable | Power + CH340X serial console |
| MicroSD/TF card | FAT12/16/32, at least large enough for disk images (e.g. 64 MB image used by the host/test setup) |
| Windows PowerShell + arm-none-eabi-gcc | Firmware build (xPack GCC 15.2.1 tested) |
| Python 3 + Tk + pyserial | Host GUI tool (`pc/stm86_host.py`) |

> Note: Always verify passive component values and transistor/resistor part
> numbers against the actual board revision or schematic before ordering. The
> firmware functionality depends on pin assignments and electrical polarity
> (active-low buzzer/backlight/LEDs/PEN, PNP backlight switch, pull-down on
> BOOT0/MISO), which are listed in [HARDWARE.md](HARDWARE.md).
