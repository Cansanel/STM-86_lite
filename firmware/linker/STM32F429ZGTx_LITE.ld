/* STM-86 LITE / STM32F429ZGT6 linker script
 *
 * SRAM (192 KB: SRAM1 112 KB + SRAM2 16 KB + SRAM3 64 KB) and CCM (64 KB) are
 * partitioned as:
 *   0x20000000  32 KB  hot block 0   (8086 0x00000-0x07FFF, internal SRAM)
 *   0x20008000  32 KB  hot block 30  (8086 0xF0000-0xF7FFF)
 *   0x20010000  32 KB  hot block 31  (8086 0xF8000-0xFFFFF; BIOS fonts/stub)
 *   0x20018000  52 KB  hot cache pool (13 x 4 KB code slots)
 *   0x20025000  44 KB  .data/.bss/stack (SRAM3)
 *   0x10000000  32 KB  video block 23 (8086 0xB8000-0xBFFFF, CCM)
 *               28 KB  7 of the 20 unified code-cache slots (CCM)
 *               ~4 KB  register file, page/block tables and decode tables
 *   0x68000000  external 1 MB SRAM (IS62WV51216 on FMC NE3), blocks 1..29
 *   0x6C000000  ILI9341 8080 panel (FMC NE4, not cached / not linked)
 */
ENTRY(Reset_Handler)

MEMORY
{
  FLASH    (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
  HOT_LOW   (rwx) : ORIGIN = 0x20000000, LENGTH = 32K
  HOT_BIOS  (rwx) : ORIGIN = 0x20008000, LENGTH = 32K
  HOT_PAGE31(rwx) : ORIGIN = 0x20010000, LENGTH = 32K
  HOT_CACHE (rwx) : ORIGIN = 0x20018000, LENGTH = 52K
  RAM       (rwx) : ORIGIN = 0x20025000, LENGTH = 44K
  CCM       (rwx) : ORIGIN = 0x10000000, LENGTH = 64K
}

_estack = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector))
    . = ALIGN(4);
  } > FLASH

  .text :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)
    KEEP(*(.init))
    KEEP(*(.fini))
    . = ALIGN(4);
    _etext = .;
  } > FLASH

  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    . = ALIGN(4);
  } > FLASH

  .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
  .ARM :
  {
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
  } > FLASH

  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } > RAM AT> FLASH

  .bss (NOLOAD) :
  {
    . = ALIGN(4);
    _sbss = .;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
  } > RAM

  /* 8086 hot blocks (NOLOAD: zeroed by mem_init / startup). */
  .hot_low (NOLOAD) :
  {
    . = ALIGN(32);
    _shot_low = .;
    KEEP(*(.hot_low))
    . = ALIGN(32);
    _ehot_low = .;
  } > HOT_LOW

  .hot_bios (NOLOAD) :
  {
    . = ALIGN(32);
    _shot_bios = .;
    KEEP(*(.hot_bios))
    . = ALIGN(32);
    _ehot_bios = .;
  } > HOT_BIOS

  .hot_page31 (NOLOAD) :
  {
    . = ALIGN(32);
    _shot_page31 = .;
    KEEP(*(.hot_page31))
    . = ALIGN(32);
    _ehot_page31 = .;
  } > HOT_PAGE31

  .hot_cache (NOLOAD) :
  {
    . = ALIGN(32);
    KEEP(*(.hot_cache))
    . = ALIGN(32);
  } > HOT_CACHE

  /* CGA/text video block 23 lives in CCM. The rest of CCM stays free for
     future use (the panel is presented straight over the 8080 bus). */
  .ccm_video (NOLOAD) :
  {
    . = ALIGN(32);
    _svideo = .;
    KEEP(*(.ccm_video))
    . = ALIGN(32);
    _evideo = .;
  } > CCM

  .ccm (NOLOAD) :
  {
    . = ALIGN(4);
    _sccm = .;
    *(.ccm)
    *(.ccm*)
    . = ALIGN(4);
    _eccm = .;
  } > CCM

  PROVIDE(end = _ebss);

  .ARM.attributes 0 : { *(.ARM.attributes) }

  ASSERT(_ebss + 0x2000 <= _estack, "RAM/stack overflow")
  ASSERT((_evideo - _svideo) <= 32K, "video block overflow")
}
