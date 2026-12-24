// ============================================================================
// STM86 - 8086 emulator core for the STM-86 LITE STM32F429 firmware
// ----------------------------------------------------------------------------
// Based on the 8086tiny-style BIOS dispatch table and a portable 8086 core.
// The platform layer provides:
//   - 0x00000-0xFFFFF : 1 MB guest RAM (mostly external FMC SRAM)
//   - 0xF0000-0xF003F : register file overlay (regs8[])
//   - 0xF8000-0xFFFFF : BIOS fonts/stub page in internal SRAM (writable)
//   - console / disk / RTC / mouse / video are provided by emu_plat.c,
//     emu_video.c, emu_mouse.c and storage.c
// ============================================================================

#ifndef STM86_H
#define STM86_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <time.h>

// ---------------------------------------------------------------------------
// System constants
// ---------------------------------------------------------------------------
#define MEMORY_SIZE        0x00100000u
#define MEMORY_BLOCK_SIZE  0x00008000u
#define MEMORY_BLOCK_COUNT 32
#define MEMORY_BLOCK_MASK  0x00007FFFu

// Fine-grained block table used by the CPU fast paths and the hot cache.
// Guest memory is split into 4 KB blocks; each entry points either at the
// canonical backing store (external FMC SRAM or an internal hot block) or at
// one of the CCM cache slots (bit 0 set).
#define MEMORY_BLOCK4K_SIZE  0x00001000u
#define MEMORY_BLOCK4K_COUNT (MEMORY_SIZE / MEMORY_BLOCK4K_SIZE)
#define MEMORY_BLOCK4K_MASK  0x00000FFFu

// g_blk4k entry flags. The pointer is 4 KB aligned, so the low bits are free:
// bit 0 = backed by a CCM/SRAM cache slot.
#define MEM_BLK_CACHED 1u
#define MEM_BLK_ADDR_MASK (~3u)

#define IO_PORT_REAL_SIZE  1024

#define REGS_BASE  0xF0000u
#define REGS_SIZE  64
#define REGS_BLOCK (REGS_BASE / MEMORY_BLOCK_SIZE)

#define REG_ADDR_FLAG  0x01000000u
#define IS_REG_ADDR(addr) ((addr) & REG_ADDR_FLAG)
#define REG_BYTE_OFFSET(addr) ((unsigned int)((addr) & ~REG_ADDR_FLAG))

#define GFX_UPDATE_DELAY 100000

// Report IBM PC-DOS 3.30 to guest software (Windows 2.x check).
#define DOS_VERSION_SPOOF 0x1E03

// ---------------------------------------------------------------------------
// Register indices
// ---------------------------------------------------------------------------
#define REG_AX 0
#define REG_CX 1
#define REG_DX 2
#define REG_BX 3
#define REG_SP 4
#define REG_BP 5
#define REG_SI 6
#define REG_DI 7
#define REG_ES 8
#define REG_CS 9
#define REG_SS 10
#define REG_DS 11
#define REG_ZERO 12
#define REG_SCRATCH 13

#define REG_AL 0
#define REG_AH 1
#define REG_CL 2
#define REG_CH 3
#define REG_DL 4
#define REG_DH 5
#define REG_BL 6
#define REG_BH 7

#define FLAG_CF 40
#define FLAG_PF 41
#define FLAG_AF 42
#define FLAG_ZF 43
#define FLAG_SF 44
#define FLAG_TF 45
#define FLAG_IF 46
#define FLAG_DF 47
#define FLAG_OF 48

// Packed x86 flags in the standard EFLAGS bit layout, kept in CCM so hot
// flag updates become one 32-bit read-modify-write instead of 5-9 byte
// accesses. The byte view at regs8[FLAG_*] is kept only for the rare
// register-overlay/snapshot/interrupt paths (cpu_flags_to_regs/from_regs).
#define XF_CF 0x0001u
#define XF_PF 0x0004u
#define XF_AF 0x0010u
#define XF_ZF 0x0040u
#define XF_SF 0x0080u
#define XF_TF 0x0100u
#define XF_IF 0x0200u
#define XF_DF 0x0400u
#define XF_OF 0x0800u
#define XF_MASK 0x0FD5u
typedef union {
    struct {
        unsigned char seg_en, host, rep_en, intr_shadow;
    } f;
    struct {
        unsigned short lo, hi;
    } w;
    uint32_t all;
} stm86_hot_t;
struct stm86_ccm_state {
    unsigned char regs[REGS_SIZE];
    uint32_t flags;
    uint8_t parity[256];
    stm86_hot_t hot;
    uint16_t fault_cs, fault_ip;
    uint16_t seg_override;
    uint16_t seg_pad0;
    uint32_t segovr_base;
    uint32_t segb[16];
};
extern struct stm86_ccm_state g_ccm;
#define regs8 (g_ccm.regs)
#define regs16 ((unsigned short *)(void *)g_ccm.regs)
#define g_flags (g_ccm.flags)
#define g_parity (g_ccm.parity)
#define g_hot (g_ccm.hot)
#define seg_override (g_ccm.seg_override)
extern uint8_t g_hot_low[0x8000];

// Cached (segment << 4) bases, indexed by the segment register id 8..11.
// Every segment register write goes through seg_set()/seg_refresh() so the
// hot effective-address paths can add the base directly.
static inline __attribute__((always_inline)) void seg_refresh(void)
{
    g_ccm.segb[8]  = (uint32_t)regs16[8]  << 4;
    g_ccm.segb[9]  = (uint32_t)regs16[9]  << 4;
    g_ccm.segb[10] = (uint32_t)regs16[10] << 4;
    g_ccm.segb[11] = (uint32_t)regs16[11] << 4;
    g_ccm.segb[12] = 0;
    g_ccm.segb[13] = 0;
    g_ccm.segb[14] = 0;
    g_ccm.segb[15] = 0;
}
static inline __attribute__((always_inline)) void seg_set(unsigned int idx,
                                                          unsigned short v)
{
    regs16[idx] = v;
    if ((unsigned int)(idx - 8u) < 4u)
        g_ccm.segb[idx] = (uint32_t)v << 4;
}
void cpu_flags_to_regs(void);
void cpu_flags_from_regs(void);
void cpu_flags_overlay_updated(void);

#define TABLE_XLAT_OPCODE 8
#define TABLE_XLAT_SUBFUNCTION 9
#define TABLE_STD_FLAGS 10
#define TABLE_PARITY_FLAG 11
#define TABLE_BASE_INST_SIZE 12
#define TABLE_I_W_SIZE 13
#define TABLE_I_MOD_SIZE 14
#define TABLE_COND_JUMP_DECODE_A 15
#define TABLE_COND_JUMP_DECODE_B 16
#define TABLE_COND_JUMP_DECODE_C 17
#define TABLE_COND_JUMP_DECODE_D 18
#define TABLE_FLAGS_BITFIELDS 19

#define FLAGS_UPDATE_SZP 1
#define FLAGS_UPDATE_AO_ARITH 2
#define FLAGS_UPDATE_OC_LOGIC 4

// g_op_info bits 27-28: register-operand class, decided once at boot from the
// opcode. Lets the decoder skip effective-address work and the opcode-range
// compares for MOV/ALU reg,reg forms. The flag byte only uses bits 0-2, so
// these bits never reach set_flags_type.
#define OPF_REG_MOV (1u << 27)
#define OPF_REG_ALU (2u << 27)

#define TOP_BIT 8*(i_w + 1)
#define SIGN_OF(a) (1 & (i_w ? (short)(a) : (a)) >> (TOP_BIT - 1))

#define SEGREG(reg_seg, reg_ofs, op) \
    (g_ccm.segb[reg_seg] + (unsigned short)(op regs16[reg_ofs]))

#define GET_REG_ADDR(reg_id) \
    (REG_ADDR_FLAG + (i_w ? 2 * (reg_id) : ((2 * (reg_id) + (reg_id) / 4) & 7)))

// ModR/M decode table (built at boot from BIOS tables 0-7): one packed load
// replaces the four byte-table lookups. Layout:
//   bits 0-7 base reg id | 8-15 index reg id | 16-23 disp scale | 24-31 seg id
// First index is !i_mod (0: mod != 0, 1: mod == 0).
extern uint32_t g_rm_info[2][8];
// Conditional-jump descriptor table (BIOS tables 15-18 packed the same way):
// four regs8 flag indices used as A || B || (C ^ D).
extern uint32_t g_cond_info[8];

#define DECODE_RM_REG \
    scratch2_uint = g_rm_info[!i_mod][i_rm], \
    op_to_addr = rm_addr = i_mod < 3 \
        ? SEGREG(seg_override_en ? seg_override : (unsigned char)(scratch2_uint >> 24), \
                 (unsigned char)scratch2_uint, \
                 regs16[(unsigned char)(scratch2_uint >> 8)] + \
                 (unsigned char)(scratch2_uint >> 16) * i_data1+) \
        : GET_REG_ADDR(i_rm), \
    op_from_addr = GET_REG_ADDR(i_reg), \
    i_d && (scratch_uint = op_from_addr, op_from_addr = rm_addr, op_to_addr = scratch_uint)

#define OPCODE ;break; case
#define OPCODE_CHAIN ; case

#define INDEX_INC(reg_id) (regs16[reg_id] -= (2 * (int)((g_flags >> 10) & 1u) - 1) * (i_w + 1))

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------
extern unsigned short reg_ip;
extern unsigned char bios_table_lookup[20][256];

// ---------------------------------------------------------------------------
// Memory access (stm86_mem.c)
// ---------------------------------------------------------------------------
void mem_init(void);
void mem_cleanup(void);
unsigned char mem_read8(unsigned int addr);
unsigned short mem_read16(unsigned int addr);
void mem_write8(unsigned int addr, unsigned char dat);
void mem_write16(unsigned int addr, unsigned short dat);

unsigned char io_read8(unsigned int addr);
unsigned short io_read16(unsigned int addr);
unsigned char io_raw_read8(unsigned int addr);
unsigned short io_raw_read16(unsigned int addr);
void io_write8(unsigned int addr, unsigned char dat);
void io_write16(unsigned int addr, unsigned short dat);

void mem_copy_to(unsigned int addr, const unsigned char *buf, unsigned int len);
void mem_copy_from(unsigned int addr, unsigned char *buf, unsigned int len);
void io_state_save(unsigned char *buf);
void io_state_load(const unsigned char *buf);
void mem_block_write(unsigned int addr, const unsigned char *buf, unsigned int len);
void mem_block_read(unsigned int addr, unsigned char *buf, unsigned int len);
unsigned char *mem_ptr(unsigned int addr);

// Page table for the paged memory map (defined in stm86_mem.c). Entry b points
// at the byte that backs emulated address b * 32 KB.
extern unsigned char *g_page[MEMORY_BLOCK_COUNT];

// 4 KB block table + hot-code cache (stm86_mem.c). Cacheable blocks live in
// 0x08000-0x9FFFF; their canonical backing is EXT_SRAM + address. Cached
// entries have bit 0 set and point at a CCM slot (write-through: the external
// copy is always up to date).
extern uint32_t g_blk4k[MEMORY_BLOCK4K_COUNT];
extern uint8_t *const g_ext_sram;
extern volatile uint32_t g_code_hint_blk;
extern volatile uint32_t g_cache_slot_limit;   // slots in the LRU code cache

// Packed opcode decode tables (built from bios_table_lookup at boot, resident
// in CCM). One 32-bit load replaces four byte-table lookups per instruction:
//   bits 0-7  xlat id | 8-15 extra | 16-23 ModR/M size | 24-31 std flags
// g_op_len packs the instruction length data used by the IP update:
//   bits 0-7  base size | 8-15 i_w size adder
extern uint32_t g_op_info[256];
extern uint16_t g_op_len[256];

void mem_cache_init(void);
void mem_cache_hint_code(unsigned int addr);
void mem_cache_invalidate(unsigned int addr, unsigned int len);
// Total code-slot fills/swaps from external SRAM into internal cache slots.
uint32_t mem_cache_swap_count(void);
// Drop the decoded-instruction cache (called with the code-slot invalidate).

static inline __attribute__((always_inline))
uint8_t *mem_blk4k_ptr(unsigned int addr)
{
    uint32_t e = g_blk4k[addr >> 12];
    return (uint8_t *)(e & MEM_BLK_ADDR_MASK) + (addr & MEMORY_BLOCK4K_MASK);
}

// Fast accessors for the CPU core. Addresses below 0xA0000 can never hit the
// register overlay (0xF0000), the CGA window (0xA0000) or the EMS/open-bus
// window (0xC0000). Any 16-bit access that would cross a 4 KB block (or the
// 0x9FFF/0xA000 boundary) falls back to the full accessors. The B8000 text
// window is linear CCM RAM like low guest RAM, so it gets the same inline path.
extern uint32_t g_video_write_seq;
extern uint32_t g_video_write_bytes;
extern void emu_video_note_write(unsigned int addr);
extern void emu_video_note_write_range(unsigned int addr, unsigned int len);

static inline __attribute__((always_inline))
unsigned char mem_read8_fast(unsigned int addr)
{
    if (__builtin_expect(addr < 0x8000u, 1))
        return g_hot_low[addr];
    if (__builtin_expect(addr < 0xA0000u, 1))
        return *mem_blk4k_ptr(addr);
    if (__builtin_expect((addr - 0xB8000u) < 0x8000u, 0))
        return *mem_blk4k_ptr(addr);
    return mem_read8(addr);
}

static inline __attribute__((always_inline))
unsigned short mem_load16_linear(const uint8_t *p, unsigned int addr)
{
    if (__builtin_expect((addr & 1u) == 0, 1)) {
        // Aligned linear SRAM: let the compiler emit one 16-bit load. memcpy
        // keeps the access free of strict-aliasing/alignment assumptions.
        unsigned short v;
        memcpy(&v, p, 2);
        return v;
    }
    return (unsigned short)(p[0] | ((unsigned short)p[1] << 8));
}

static inline __attribute__((always_inline))
unsigned short mem_read16_fast(unsigned int addr)
{
    if (__builtin_expect(addr < 0x8000u && !(addr & 1u), 1)) {
        unsigned short v;
        memcpy(&v, g_hot_low + addr, sizeof v);
        return v;
    }
    if (__builtin_expect((addr < 0x9FFFFu || (addr - 0xB8000u) < 0x7FFFu), 1) &&
        __builtin_expect((addr & MEMORY_BLOCK4K_MASK) != MEMORY_BLOCK4K_MASK, 1)) {
        return mem_load16_linear(mem_blk4k_ptr(addr), addr);
    }
    if (__builtin_expect(addr >= 0xF0040u && addr < MEMORY_SIZE, 0) &&
        (addr & MEMORY_BLOCK4K_MASK) != MEMORY_BLOCK4K_MASK) {
        // BIOS (above the 64-byte register overlay) is linear SRAM.
        return mem_load16_linear(mem_blk4k_ptr(addr), addr);
    }
    return mem_read16(addr);
}

static inline __attribute__((always_inline))
void mem_write8_fast(unsigned int addr, unsigned char dat)
{
    if (__builtin_expect(addr < 0x8000u, 1)) {
        g_hot_low[addr] = dat;
        return;
    }
    if (__builtin_expect(addr < 0xA0000u, 1)) {
        uint32_t e = g_blk4k[addr >> 12];
        uint8_t *p = (uint8_t *)(e & MEM_BLK_ADDR_MASK) + (addr & MEMORY_BLOCK4K_MASK);
        *p = dat;
        if (__builtin_expect((e & MEM_BLK_CACHED) != 0, 0))
            g_ext_sram[addr] = dat;     // write-through backing store
        return;
    }
    if (__builtin_expect((addr - 0xB8000u) < 0x8000u, 0)) {
        // Text/CGA window: plain backing store plus dirty tracking.
        uint32_t e = g_blk4k[addr >> 12];
        *((uint8_t *)(e & MEM_BLK_ADDR_MASK) + (addr & MEMORY_BLOCK4K_MASK)) = dat;
        if (__builtin_expect((e & MEM_BLK_CACHED) != 0, 0))
            g_ext_sram[addr] = dat;
        g_video_write_seq++;
        g_video_write_bytes++;
        emu_video_note_write(addr);
        return;
    }
    mem_write8(addr, dat);
}

static inline __attribute__((always_inline))
void mem_write16_fast(unsigned int addr, unsigned short dat)
{
    if (__builtin_expect(addr < 0x8000u && !(addr & 1u), 1)) {
        memcpy(g_hot_low + addr, &dat, sizeof dat);
        return;
    }
    if (__builtin_expect((addr < 0x9FFFFu || (addr - 0xB8000u) < 0x7FFFu), 1) &&
        __builtin_expect((addr & MEMORY_BLOCK4K_MASK) != MEMORY_BLOCK4K_MASK, 1)) {
        uint32_t e = g_blk4k[addr >> 12];
        uint8_t *p = (uint8_t *)(e & MEM_BLK_ADDR_MASK) + (addr & MEMORY_BLOCK4K_MASK);
        if (addr & 1u) {
            p[0] = (uint8_t)dat;
            p[1] = (uint8_t)(dat >> 8);
            if (__builtin_expect((e & MEM_BLK_CACHED) != 0, 0)) {
                g_ext_sram[addr] = (uint8_t)dat;
                g_ext_sram[addr + 1] = (uint8_t)(dat >> 8);
            }
        } else {
            *(uint16_t *)p = dat;       // single 16-bit bus cycle when aligned
            if (__builtin_expect((e & MEM_BLK_CACHED) != 0, 0))
                *(uint16_t *)(g_ext_sram + addr) = dat;
        }
        if (__builtin_expect(addr >= 0xB8000u, 0)) {
            g_video_write_seq++;
            g_video_write_bytes += 2;
            emu_video_note_write_range(addr, 2);
        }
        return;
    }
    if (__builtin_expect(addr >= 0xF0040u && addr < MEMORY_SIZE, 0) &&
        (addr & MEMORY_BLOCK4K_MASK) != MEMORY_BLOCK4K_MASK) {
        uint32_t e = g_blk4k[addr >> 12];
        uint8_t *p = (uint8_t *)(e & MEM_BLK_ADDR_MASK) + (addr & MEMORY_BLOCK4K_MASK);
        if (addr & 1u) {
            p[0] = (uint8_t)dat;
            p[1] = (uint8_t)(dat >> 8);
        } else {
            *(uint16_t *)p = dat;
        }
        return;
    }
    mem_write16(addr, dat);
}

// ---------------------------------------------------------------------------
// CPU core (stm86_cpu.c)
// ---------------------------------------------------------------------------
// Flag setters are tiny and hit by nearly every arithmetic instruction; keep
// them inline so call sites do not pay a branch-and-link per flag update.
static inline __attribute__((always_inline)) char set_CF(int new_CF)
{
    unsigned int v = !!new_CF;
    g_flags = (g_flags & ~XF_CF) | v;
    return (char)v;
}

static inline __attribute__((always_inline)) char set_AF(int new_AF)
{
    unsigned int v = !!new_AF;
    g_flags = (g_flags & ~XF_AF) | (v << 4);
    return (char)v;
}

static inline __attribute__((always_inline)) char set_OF(int new_OF)
{
    unsigned int v = !!new_OF;
    g_flags = (g_flags & ~XF_OF) | (v << 11);
    return (char)v;
}

void make_flags(void);
void set_flags(int new_flags);
void set_opcode(unsigned char opcode);
char pc_interrupt(unsigned char interrupt_num);
void cpu_run_slice(unsigned int max_instructions);
void cpu_init(void);

// Snapshot helpers.
uint32_t cpu_state_size(void);
void cpu_state_save(unsigned char *buf);
void cpu_state_load(const unsigned char *buf);

// ---------------------------------------------------------------------------
// Platform layer
// ---------------------------------------------------------------------------
int  plat_disk_open(int index, const char *path, int writable);
void plat_disk_close(int index);
void plat_disk_close_all(void);
int  plat_disk_read(int index, unsigned char *buf, unsigned int count);
int  plat_disk_write(int index, const unsigned char *buf, unsigned int count);
int  plat_disk_seek(int index, unsigned int offset);
unsigned int plat_disk_get_size(int index);

void plat_putchar(char ch);
int  plat_kbd_pop(unsigned char *ascii, unsigned char *scan);
int  plat_kbd_peek(unsigned char *ascii, unsigned char *scan);
// F12 pressed since the last call (consumed). Kept out of the HID queue so
// the firmware menu hotkey works even when the guest stops reading keys.
int  plat_osd_hotkey_take(void);
void plat_get_rtc(struct tm *buf);
void plat_wait_key(void);

// Video / mouse / sound are serviced by the firmware's emulator glue.
void emu_video_tick(void);
void emu_video_reset(void);
void emu_video_io_write(unsigned int port, unsigned char value);
void emu_mouse_int33(void);
void emu_mouse_reset(void);
void emu_sound_io_write(unsigned int port, unsigned char value);
unsigned char emu_sound_io_read(unsigned int port, unsigned char raw);
void emu_sound_service(void);
void emu_kbd_inject(unsigned char ascii, unsigned char scan);
// Host modifier state (bit0 Shift, bit1 Ctrl, bit2 Alt): update BDA flags
// without queueing a scancode for the guest.
void emu_kbd_host_mods(unsigned char mods);

// CPU-owned IRQ pending bitmap (delivered at instruction boundaries).
void emu_irq_raise(int irq);

#endif // STM86_H
