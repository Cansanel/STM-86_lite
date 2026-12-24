// ============================================================================
// STM-86 LITE - memory map
// ----------------------------------------------------------------------------
// The board wires the IS62WV51216 (512K x 16 = 1 MB) to FMC chip select NE3,
// which maps to 0x68000000 (schematic net FSMC_NE3 = PG10). The 8086 guest
// address space is a flat 1 MB, so the whole chip is the guest RAM.
//
// The ILI9341 panel sits on FMC NE4 (0x6C000000) as a 16-bit 8080 device with
// RS on FMC_A6. Because the bus is 16 bits wide, FMC_A6 is driven by HADDR[7],
// so the command register is the NE4 base and the data register is base+0x80.
// ============================================================================
#ifndef STM86_MEM_MAP_H
#define STM86_MEM_MAP_H

#include <stdint.h>

// FMC external SRAM (IS62WV51216, 512K x 16), NE3
#define EXT_SRAM_BASE   0x68000000u
#define EXT_SRAM_SIZE   0x00100000u

// FMC 8080 LCD (ILI9341), NE4, RS = A6
#define LCD_CMD_ADDR    (*(volatile uint16_t *)0x6C000000u)
#define LCD_DATA_ADDR   (*(volatile uint16_t *)0x6C000080u)
#define LCD_BASE        0x6C000000u

// Emulated 8086 memory is a flat 1 MB (20-bit) address space.

#endif
