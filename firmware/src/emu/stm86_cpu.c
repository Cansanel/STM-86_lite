// ============================================================================
// STM86 - 8086 CPU Core Module (bare-metal build)
// ============================================================================

#include "stm86.h"
#include "../board.h"
#include "emu_int.h"
#include "emu_sound.h"
#include "emu_mouse.h"
#include "emu_video.h"
#include "../osd.h"

// ============================================================================
// Global Variable Definitions
// ============================================================================

// Register file and the per-instruction decode tables live in CCM: they are
// touched on every instruction and CCM is core-coupled, so they never contend
// with the FMC/SDIO paths through the SRAM bus matrix. Startup zeroes .ccm and
// the boot code fills the tables before the guest starts.
__attribute__((section(".ccm"), aligned(4)))
struct stm86_ccm_state g_ccm;

__attribute__((section(".ccm"), aligned(4)))
unsigned short reg_ip;

void cpu_flags_to_regs(void)
{
    uint32_t f = g_flags;
    regs8[FLAG_CF] = (unsigned char)((f >> 0) & 1u);
    regs8[FLAG_PF] = (unsigned char)((f >> 2) & 1u);
    regs8[FLAG_AF] = (unsigned char)((f >> 4) & 1u);
    regs8[FLAG_ZF] = (unsigned char)((f >> 6) & 1u);
    regs8[FLAG_SF] = (unsigned char)((f >> 7) & 1u);
    regs8[FLAG_TF] = (unsigned char)((f >> 8) & 1u);
    regs8[FLAG_IF] = (unsigned char)((f >> 9) & 1u);
    regs8[FLAG_DF] = (unsigned char)((f >> 10) & 1u);
    regs8[FLAG_OF] = (unsigned char)((f >> 11) & 1u);
}

void cpu_flags_from_regs(void)
{
    uint32_t f = 0;
    if (regs8[FLAG_CF]) f |= XF_CF;
    if (regs8[FLAG_PF]) f |= XF_PF;
    if (regs8[FLAG_AF]) f |= XF_AF;
    if (regs8[FLAG_ZF]) f |= XF_ZF;
    if (regs8[FLAG_SF]) f |= XF_SF;
    if (regs8[FLAG_TF]) f |= XF_TF;
    if (regs8[FLAG_IF]) f |= XF_IF;
    if (regs8[FLAG_DF]) f |= XF_DF;
    if (regs8[FLAG_OF]) f |= XF_OF;
    g_flags = f;
    seg_refresh();
}

// Instruction decode variables (internal to CPU core)
// Packed decode descriptor, same layout as g_op_info: xlat id in bits 0-7,
// extra in 8-15, i_mod_size in 16-23, standard flags in 24-31, op class in
// 27-28. One 32-bit store replaces four separate byte/word stores per
// instruction; readers extract fields from this word instead of loading.
static uint32_t g_decode;
#define xlat_opcode_id  ((unsigned char)(g_decode))
#define extra           ((unsigned char)(g_decode >> 8))
#define i_mod_size      ((unsigned char)(g_decode >> 16))
#define set_flags_type  (g_decode >> 24)
#define SET_MOD_SIZE(v) (g_decode = (g_decode & ~0xFF0000u) | ((uint32_t)(v) << 16))
static unsigned char raw_opcode_id = 0;
static unsigned char rep_mode = 0, int8_asap = 0, io_hi_lo = 0;
// Per-instruction state that must be tested on every instruction. Packed into
// one word so the common all-zero case is a single load and branch instead of
// one load/branch per flag.
#define seg_override_en g_hot.f.seg_en
#define rep_override_en g_hot.f.rep_en
#define g_intr_shadow   g_hot.f.intr_shadow
#define g_host_state    g_hot.f.host
#define HOST_MOUSE      1u
#define HOST_IRQ0       2u
#define HOST_EVENT      4u

static unsigned int scratch_uint = 0, scratch2_uint = 0;
static unsigned int op_source = 0, op_dest = 0, op_result = 0;
// One 64-instruction countdown drives the PIT, video tick and host-input
// polls; separate per-instruction countdowns cost three read-modify-writes.
// 64 halves the per-instruction bookkeeping cost; the slowdown in PIT tick
// delivery is irrelevant at the emulated 8086's instruction rate.
#define EVENT_POLL_INTERVAL 64
#define GFX_EVENT_DELAY (GFX_UPDATE_DELAY / EVENT_POLL_INTERVAL)
static unsigned int event_countdown = 1;
static unsigned int gfx_countdown = GFX_EVENT_DELAY;
static struct {
    uint32_t pending, pit;
    unsigned char trap;
} g_events;
#define g_irq_pending g_events.pending
#define g_pit_accum   g_events.pit
#define trap_flag     g_events.trap
// Cached OR of all per-instruction event sources, kept in CCM so the common
// "anything pending?" test in the loop is one byte load instead of four
// global loads plus ORs. Recomputed whenever any source changes.
static inline __attribute__((always_inline)) void event_recompute(void)
{
    uint8_t busy = (g_irq_pending || g_pit_accum || trap_flag ||
                    (g_flags & XF_TF)) ? 1 : 0;
    if (busy)
        g_host_state |= HOST_EVENT;
    else
        g_host_state &= (unsigned char)~HOST_EVENT;
}

void cpu_flags_overlay_updated(void)
{
    cpu_flags_from_regs();
    event_recompute();
}
// Minimum instruction gap between back-to-back IRQ0 deliveries. emu_sound
// releases at most one tick per poll and caps its own credit, so this only
// paces the next tick when a guest handler re-enables interrupts early.
static int irq0_gate;
// IRQ0 re-entrancy guard: the emulated CPU is far slower than the 8086 the
// guest was written for, so a 7-22 kHz sound ISR that re-enables interrupts
// early would nest inside itself without end and bury the guest stack. While
// the handler runs, further PIT ticks are dropped; delivery resumes as soon as
// execution is back at the interrupted CS:IP. The flag itself lives in
// g_hot.f.host (HOST_IRQ0).
static uint16_t g_irq0_ret_cs, g_irq0_ret_ip;
static uint32_t g_irq0_ms;
static uint8_t g_kbd_last_scan;

// Guest callbacks injected at instruction boundaries (PS/2 IRQ12 and the
// INT 33h AX=000Ch user handler). The guest returns to the saved CS:IP.
// The active flag lives in g_hot.f.host (HOST_MOUSE).
static uint8_t g_mouse_saved_regs[REGS_SIZE];
static uint16_t g_mouse_saved_ip;
static uint16_t g_mouse_ret_cs, g_mouse_ret_ip;
static uint32_t g_mouse_call_guard;
static uint32_t g_mouse_call_start;

// BIOS lookup tables (resident in RAM, loaded from BIOS image at startup)
unsigned char bios_table_lookup[20][256] = {0};

// Packed decode tables used by the per-instruction hot path; filled from
// bios_table_lookup by load_bios_tables(). They live in the spare CCM together
// with the register file (see above).
__attribute__((section(".ccm"), aligned(4)))
uint32_t g_op_info[256];

__attribute__((section(".ccm"), aligned(4)))
uint16_t g_op_len[256];

// Folded ModR/M descriptor (2 x 8) and conditional-jump descriptors (8).
__attribute__((section(".ccm"), aligned(4)))
uint32_t g_rm_info[2][8];

__attribute__((section(".ccm"), aligned(4)))
uint32_t g_cond_info[8];

// Rough instruction counter for the MIPS display / status command.
volatile uint32_t g_cpu_insn_count = 0;



// Video dirty counter owned by stm86_mem.c; REP bulk writes bump it once.
extern uint32_t g_video_write_seq;

// Static disk I/O chunk buffer (small, replaces the old 64KB disk_buf)
static unsigned char disk_chunk[512];

// ============================================================================
// Internal Helper Macros
// ============================================================================

// Even words in conventional RAM cannot straddle a 4 KB block.
static inline __attribute__((always_inline)) uint16_t stack_read16(unsigned addr)
{
    if (__builtin_expect(addr < 0x8000u && !(addr & 1u), 1)) {
        uint16_t v;
        memcpy(&v, g_hot_low + addr, sizeof v);
        return v;
    }
    if (__builtin_expect(addr < 0xA0000u && !(addr & 1u), 1)) {
        uint16_t v;
        memcpy(&v, mem_blk4k_ptr(addr), sizeof v);
        return v;
    }
    return mem_read16_fast(addr);
}

static inline __attribute__((always_inline)) void stack_write16(unsigned addr, uint16_t v)
{
    if (__builtin_expect(addr < 0x8000u && !(addr & 1u), 1)) {
        memcpy(g_hot_low + addr, &v, sizeof v);
        return;
    }
    if (__builtin_expect(addr < 0xA0000u && !(addr & 1u), 1)) {
        uint32_t e = g_blk4k[addr >> 12];
        uint8_t *p = (uint8_t *)(e & MEM_BLK_ADDR_MASK) + (addr & MEMORY_BLOCK4K_MASK);
        memcpy(p, &v, sizeof v);
        if (__builtin_expect(e & MEM_BLK_CACHED, 0))
            memcpy(g_ext_sram + addr, &v, sizeof v);
        return;
    }
    mem_write16_fast(addr, v);
}

// Read 16-bit operand (handles both register and memory addresses)
#define READ_OP16(addr) (IS_REG_ADDR(addr) ? \
    (unsigned int)regs16[REG_BYTE_OFFSET(addr) >> 1] : \
    (unsigned int)mem_read16_fast(addr))

// Write 16-bit operand
#define WRITE_OP16(addr, val) do { \
    if (IS_REG_ADDR(addr)) { \
        unsigned int _ri = REG_BYTE_OFFSET(addr) >> 1; \
        unsigned short _rv = (unsigned short)(val); \
        regs16[_ri] = _rv; \
        if ((unsigned int)(_ri - 8u) < 4u) \
            g_ccm.segb[_ri] = (uint32_t)_rv << 4; \
    } else { \
        mem_write16_fast(addr, (unsigned short)(val)); \
    } \
} while(0)

// Read 8-bit operand
#define READ_OP8(addr) (IS_REG_ADDR(addr) ? \
    (unsigned int)regs8[REG_BYTE_OFFSET(addr)] : \
    (unsigned int)mem_read8_fast(addr))

// Write 8-bit operand
#define WRITE_OP8(addr, val) do { \
    if (IS_REG_ADDR(addr)) regs8[REG_BYTE_OFFSET(addr)] = (unsigned char)(val); \
    else mem_write8_fast(addr, (unsigned char)(val)); \
} while(0)

// Read operand (8-bit or 16-bit based on i_w flag)
#define READ_OP(addr) (i_w ? READ_OP16(addr) : READ_OP8(addr))

// Write operand (8-bit or 16-bit based on i_w flag)
#define WRITE_OP(addr, val) do { \
    if (i_w) WRITE_OP16(addr, val); \
    else WRITE_OP8(addr, val); \
} while(0)

// Read I/O port operand
#define READ_IO_OP(addr) (i_w ? io_read16(addr) : io_read8(addr))

// Write I/O port operand
#define WRITE_IO_OP(addr, val) do { \
    if (i_w) io_write16(addr, (unsigned short)(val)); \
    else io_write8(addr, (unsigned char)(val)); \
} while(0)

// ============================================================================
// Flag Operations
// ============================================================================
// set_CF/set_AF/set_OF are inline in stm86.h.

// i_w is passed in because the operand width is now per-instruction loop state.
static inline __attribute__((always_inline)) char set_AF_OF_arith(unsigned char i_w)
{
    set_AF((op_source ^= op_dest ^ op_result) & 0x10);
    if (op_result == (int)op_dest)
        return set_OF(0);
    else
        return set_OF(1 & (((g_flags & XF_CF) ? 1u : 0u) ^
                           (op_source >> (TOP_BIT - 1))));
}

// 8-bit register byte offset from a 0..7 ModR/M register index.
static inline __attribute__((always_inline)) unsigned int breg_off(unsigned int r)
{
    return (2u * r + (r >> 2)) & 7u;
}

// Packed-flag helpers for the hot ALU fast paths.
static inline __attribute__((always_inline))
uint32_t fl_szp(uint32_t f, uint32_t res, uint32_t sign_mask)
{
    f &= ~(XF_SF | XF_ZF | XF_PF);
    if (res == 0)
        f |= XF_ZF;
    if (res & sign_mask)
        f |= XF_SF;
    if (g_parity[res & 0xFF])
        f |= XF_PF;
    return f;
}

static inline __attribute__((always_inline))
uint32_t fl_arith(uint32_t f, uint32_t d, uint32_t s, uint32_t res,
                  uint32_t cf, uint32_t sign_mask)
{
    f = fl_szp(f, res, sign_mask);
    f &= ~(XF_CF | XF_AF | XF_OF);
    if (cf)
        f |= XF_CF;
    if ((s ^ d ^ res) & 0x10)
        f |= XF_AF;
    if (res != d) {
        uint32_t of = ((f & XF_CF) ? 1u : 0u) ^
                      ((s ^ d ^ res) & sign_mask ? 1u : 0u);
        if (of)
            f |= XF_OF;
    }
    return f;
}

static inline __attribute__((always_inline))
uint32_t fl_alu_do(uint32_t alu, uint32_t *fp, uint32_t d, uint32_t s,
                   uint32_t mask, uint32_t sign_mask)
{
    uint32_t f = *fp;
    uint32_t res;
    uint32_t cf;
    switch (alu) {
    case 0:
        res = (d + s) & mask;
        f = fl_arith(f, d, s, res, res < d, sign_mask);
        break;
    case 1:
        res = (d | s) & mask;
        f = fl_szp(f & ~(XF_CF | XF_OF), res, sign_mask);
        break;
    case 2:
        cf = (f & XF_CF) ? 1u : 0u;
        res = (d + s + cf) & mask;
        f = fl_arith(f, d, s, res, (cf && res == d) || res < d, sign_mask);
        break;
    case 3:
        cf = (f & XF_CF) ? 1u : 0u;
        res = (d - s - cf) & mask;
        f = fl_arith(f, d, s, res, (cf && res == d) || res > d, sign_mask);
        break;
    case 4:
        res = (d & s) & mask;
        f = fl_szp(f & ~(XF_CF | XF_OF), res, sign_mask);
        break;
    case 5:
        res = (d - s) & mask;
        f = fl_arith(f, d, s, res, res > d, sign_mask);
        break;
    case 6:
        res = (d ^ s) & mask;
        f = fl_szp(f & ~(XF_CF | XF_OF), res, sign_mask);
        break;
    default:
        res = (d - s) & mask;
        f = fl_arith(f, d, s, res, res > d, sign_mask);
        break;
    }
    *fp = f;
    return res;
}

// ============================================================================
// FLAGS Register Pack/Unpack
// ============================================================================

void make_flags(void)
{
    // g_flags already uses the x86 EFLAGS bit layout; bit1 and bits12-15
    // read back set, matching the original packed FLAGS image.
    scratch_uint = 0xF002u | (g_flags & XF_MASK);
}

void set_flags(int new_flags)
{
    g_flags = ((uint32_t)new_flags) & XF_MASK;
    event_recompute();
}

// ============================================================================
// Opcode Decoding
// ============================================================================

void set_opcode(unsigned char opcode)
{
    // Reuse the packed table read on the main fetch path: fields are identical
    // to the four legacy tables, but one 32-bit load replaces four lookups.
    raw_opcode_id = opcode;
    g_decode = g_op_info[opcode];
}

// ============================================================================
// Interrupt Handling
// ============================================================================

void emu_irq_raise(int irq)
{
    if (irq >= 0 && irq < 16) {
        g_irq_pending |= (1u << irq);
        g_host_state |= HOST_EVENT;
    }
}

unsigned char emu_kbd_io_read(unsigned int port, unsigned char raw)
{
    if (port == 0x60)
        return g_kbd_last_scan;
    if (port == 0x64)
        return 0x14;    // self-test OK, output buffer empty
    return raw;
}

void emu_kbd_host_mods(unsigned char mods)
{
    unsigned char f = mem_read8(0x417);
    f &= (unsigned char)~(0x02 | 0x04 | 0x08);   // left shift, ctrl, alt
    if (mods & 0x01)
        f |= 0x02;
    if (mods & 0x02)
        f |= 0x04;
    if (mods & 0x04)
        f |= 0x08;
    mem_write8(0x417, f);

    unsigned char e = mem_read8(0x418);
    e &= (unsigned char)~0x03;                   // left ctrl, left alt
    if (mods & 0x02)
        e |= 0x01;
    if (mods & 0x04)
        e |= 0x02;
    mem_write8(0x418, e);
}

static void update_kbd_flags(uint8_t scancode)
{
    int brk = (scancode & 0x80) != 0;
    switch (scancode & 0x7F) {
    case 0x2A:
        if (brk) mem_write8(0x417, mem_read8(0x417) & (uint8_t)~0x02);
        else mem_write8(0x417, mem_read8(0x417) | 0x02);
        break;
    case 0x36:
        if (brk) mem_write8(0x417, mem_read8(0x417) & (uint8_t)~0x01);
        else mem_write8(0x417, mem_read8(0x417) | 0x01);
        break;
    case 0x1D:
        if (brk) {
            mem_write8(0x417, mem_read8(0x417) & (uint8_t)~0x04);
            mem_write8(0x418, mem_read8(0x418) & (uint8_t)~0x01);
        } else {
            mem_write8(0x417, mem_read8(0x417) | 0x04);
            mem_write8(0x418, mem_read8(0x418) | 0x01);
        }
        break;
    case 0x38:
        if (brk) {
            mem_write8(0x417, mem_read8(0x417) & (uint8_t)~0x08);
            mem_write8(0x418, mem_read8(0x418) & (uint8_t)~0x02);
        } else {
            mem_write8(0x417, mem_read8(0x417) | 0x08);
            mem_write8(0x418, mem_read8(0x418) | 0x02);
        }
        break;
    default:
        break;
    }
}

static void mouse_push16(uint16_t v)
{
    regs16[REG_SP] -= 2;
    mem_write16(g_ccm.segb[REG_SS] + regs16[REG_SP], v);
}

static void mouse_restore(void)
{
    memcpy(regs8, g_mouse_saved_regs, REGS_SIZE);
    cpu_flags_from_regs();
    event_recompute();
    reg_ip = g_mouse_saved_ip;
    g_host_state &= (unsigned char)~HOST_MOUSE;
}

static void mouse_inject_ps2(void)
{
    uint16_t voff = mem_read16(0x74 * 4);
    uint16_t vseg = mem_read16(0x74 * 4 + 2);
    // No guard on the BIOS stub (F000:2F00): INT 15h C207 deliberately leaves
    // INT 74 pointing at the BIOS dispatcher, which reads the packet from
    // F000:2F44..2F46 and far-calls the registered user callback at
    // F000:2F40. Skipping injection while INT 74 == F000:2F00 broke the
    // standard C207 path (Windows 3.0 MOUSE.DRV) completely.

    unsigned short status, mx, my, seg, off;
    if (!emu_mouse_take_ps2_event(&status, &mx, &my, &seg, &off))
        return;

    mem_write8(0xF0000u + 0x2F44u, (unsigned char)status);
    mem_write8(0xF0000u + 0x2F45u, (unsigned char)mx);
    mem_write8(0xF0000u + 0x2F46u, (unsigned char)my);

    cpu_flags_to_regs();
    memcpy(g_mouse_saved_regs, regs8, REGS_SIZE);
    g_mouse_saved_ip = reg_ip;
    g_mouse_ret_cs = regs16[REG_CS];
    g_mouse_ret_ip = reg_ip;

    make_flags();
    mouse_push16((uint16_t)scratch_uint);
    mouse_push16(g_mouse_ret_cs);
    mouse_push16(g_mouse_ret_ip);
    seg_set(REG_CS, vseg);
    reg_ip = voff;
    g_flags &= ~(XF_IF | XF_TF);
    trap_flag = 0;
    g_host_state |= HOST_MOUSE;
    g_mouse_call_guard = 0;
    g_mouse_call_start = millis();
    event_recompute();
}

static void mouse_inject_cb(void)
{
    unsigned short mask, buttons, x, y, mx, my, seg, off;
    if (!emu_mouse_take_cb_event(&mask, &buttons, &x, &y, &mx, &my, &seg, &off))
        return;
    if ((seg | off) == 0)
        return;

    cpu_flags_to_regs();
    memcpy(g_mouse_saved_regs, regs8, REGS_SIZE);
    g_mouse_saved_ip = reg_ip;
    g_mouse_ret_cs = regs16[REG_CS];
    g_mouse_ret_ip = reg_ip;

    // Far-call return address.
    mouse_push16(g_mouse_ret_cs);
    mouse_push16(g_mouse_ret_ip);

    regs16[REG_AX] = mask;
    regs16[REG_BX] = buttons;
    regs16[REG_CX] = x;
    regs16[REG_DX] = y;
    regs16[REG_SI] = mx;
    regs16[REG_DI] = my;
    seg_set(REG_CS, seg);
    reg_ip = off;
    g_flags &= ~(XF_IF | XF_TF);
    trap_flag = 0;
    g_host_state |= HOST_MOUSE;
    g_mouse_call_guard = 0;
    g_mouse_call_start = millis();
    event_recompute();
}

char pc_interrupt(unsigned char interrupt_num)
{    unsigned int ss_base;
    unsigned int int_vec = (unsigned int)interrupt_num << 2;
    // INT 19h is the BIOS warm-boot entry.  The 8086tiny BIOS boots the disk
    // directly from INT 19h without running POST again, so the video card must
    // be put back into its power-on text mode here.
    if (interrupt_num == 0x19)
        emu_video_reset();

    if (__builtin_expect(interrupt_num >= 0x10, 0)) {
        // Only a few vectors are emulated in firmware. IRQ0 (INT 0Ah) and the
        // other hardware vectors skip this dispatch with one compare.
        switch (interrupt_num) {
        case 0x10: if (emu_int10()) return 0; break;
        case 0x11: if (emu_int11()) return 0; break;
        case 0x15: if (emu_int15()) return 0; break;
        case 0x21: if (emu_int21()) return 0; break;
        case 0x2F: if (emu_int2f()) return 0; break;
        case 0x33: if (emu_int33()) return 0; break;
        case 0x67: if (emu_int67()) return 0; break;
        default: break;
        }
    }

    set_opcode(0xCD);

    make_flags();
    ss_base = g_ccm.segb[REG_SS];
    regs16[REG_SP] -= 2;
    mem_write16_fast(ss_base + regs16[REG_SP], (unsigned short)scratch_uint);
    regs16[REG_SP] -= 2;
    mem_write16_fast(ss_base + regs16[REG_SP], regs16[REG_CS]);
    regs16[REG_SP] -= 2;
    mem_write16_fast(ss_base + regs16[REG_SP], reg_ip);

    seg_set(REG_CS, mem_read16_fast(int_vec + 2));
    reg_ip = mem_read16_fast(int_vec);

    g_flags &= ~(XF_IF | XF_TF);
    event_recompute();
    return 0;
}

// Divide error (division by zero or quotient overflow): report it to the OSD
// CPU-fault dialog, then raise INT 0 like the real CPU. Callers pass the
// instruction start, because reg_ip already points past the ModR/M here.
static void div_fault(unsigned short cs, unsigned short ip)
{
    osd_report_fault(OSD_FAULT_DIV0, cs, ip);
    pc_interrupt(0);
}

// ============================================================================
// AAA/AAS Instruction Helper
// ============================================================================

int AAA_AAS(char which_operation)
{
    return (regs16[REG_AX] += 262 * which_operation *
            set_AF(set_CF(((regs8[REG_AL] & 0x0F) > 9) ||
                          (g_flags & XF_AF))),
            regs8[REG_AL] &= 0x0F);
}

// ============================================================================
// CPU Initialization
// ============================================================================

void cpu_init(void)
{
    seg_set(REG_CS, 0xF000);
    regs8[FLAG_TF] = 0;
    regs8[REG_DL] = 0;
    cpu_flags_from_regs();
    g_hot.all = 0;
    event_recompute();
}

// ============================================================================
// CPU Main Execution Loop
// ============================================================================

static inline int jcc_taken(unsigned int op)
{
    uint32_t f = g_flags;
    uint32_t r;
    switch ((op >> 1) & 7u) {
    case 0: r = (f >> 11) & 1u; break;                    // O:  OF
    case 1: r = f & 1u; break;                            // B:  CF
    case 2: r = (f >> 6) & 1u; break;                     // E:  ZF
    case 3: r = (f & (XF_CF | XF_ZF)) != 0; break;        // BE: CF|ZF
    case 4: r = (f >> 7) & 1u; break;                     // S:  SF
    case 5: r = (f >> 2) & 1u; break;                     // P:  PF
    case 6: r = ((f >> 7) ^ (f >> 11)) & 1u; break;       // L:  SF^OF
    default: r = ((f >> 6) & 1u) | (((f >> 7) ^ (f >> 11)) & 1u); break; // LE
    }
    return (int)(r ^ (op & 1u));
}

// Bulk REP MOVS/STOS (DF=0, CX>1) shared by the generic OPCODE 17 path and the
// fast string handler: linear SRAM copies split per 32 KB backing page, plus
// the planar VGA paths. Returns 1 when the whole run was handled.
static __attribute__((noinline))
int cpu_rep_string_bulk(unsigned int seg, unsigned int kind, unsigned int step)
{
    if (!rep_override_en || regs16[REG_CX] <= 1 || kind >= 2 ||
        (g_flags & XF_DF))
        return 0;
    const unsigned int cnt = regs16[REG_CX];
    const unsigned int span = cnt * step;
    const unsigned int dst_addr = g_ccm.segb[REG_ES] + regs16[REG_DI];
    const unsigned int src_addr = g_ccm.segb[seg] + regs16[REG_SI];

    // Planar colour VRAM: STOS fill bypasses per-byte decode/latch hooks.
    if (__builtin_expect(kind == 1 && dst_addr >= 0xA0000u &&
                         dst_addr + span <= 0xB0000u &&
                         (unsigned int)regs16[REG_DI] + span - step <= 0xFFFFu, 0)) {
        if (emu_video_rep_stos(dst_addr, regs8[REG_AL], regs8[REG_AH],
                               cnt, step)) {
            regs16[REG_DI] = (unsigned short)(regs16[REG_DI] + span);
            regs16[REG_CX] = 0;
            return 1;
        }
    }

    // Planar colour VRAM MOVS from a linear source buffer (Windows GDI).
    if (__builtin_expect(kind == 0 && dst_addr >= 0xA0000u &&
                         dst_addr + span <= 0xB0000u &&
                         (unsigned int)regs16[REG_DI] + span - step <= 0xFFFFu &&
                         emu_video_is_planar_color(), 0)) {
        unsigned int send = src_addr + span;
        int sok = (unsigned int)regs16[REG_SI] + span - step <= 0xFFFFu &&
                  src_addr < MEMORY_SIZE && span <= MEMORY_SIZE - src_addr &&
                  (send <= 0xA0000u ||
                   (src_addr >= 0xB0000u && send <= 0xC0000u)) &&
                  (dst_addr + span <= src_addr ||
                   src_addr + span <= dst_addr);
        if (sok && step == 2 && (src_addr & 1u) &&
            (src_addr >> 15) != ((send - 1u) >> 15))
            sok = 0;
        if (sok) {
            unsigned int s = src_addr, off = 0;
            int moved = 1;
            while (off < span) {
                unsigned int chunk = span - off;
                unsigned int srem = 0x8000u - (s & 0x7FFFu);
                if (chunk > srem)
                    chunk = srem;
                if (step == 2u && (chunk & 1u))
                    chunk &= ~1u;
                if (chunk < step) {
                    moved = 0;
                    break;
                }
                const unsigned char *sp =
                    g_page[s >> 15] + (s & MEMORY_BLOCK_MASK);
                if (!emu_video_rep_movs(dst_addr + off, sp,
                                        chunk / step, step)) {
                    moved = 0;
                    break;
                }
                s += chunk;
                off += chunk;
            }
            if (moved) {
                regs16[REG_SI] = (unsigned short)(regs16[REG_SI] + span);
                regs16[REG_DI] = (unsigned short)(regs16[REG_DI] + span);
                regs16[REG_CX] = 0;
                return 1;
            }
        }
    }

    int ok = (unsigned int)regs16[REG_DI] + span - step <= 0xFFFFu &&
             dst_addr < MEMORY_SIZE && span <= MEMORY_SIZE - dst_addr;
    if (ok) {
        unsigned int dend = dst_addr + span;
        ok = (dend <= 0xA0000u) ||
             (dst_addr >= 0xB0000u && dend <= 0xC0000u) ||
             (dst_addr >= 0xA0000u && dend <= 0xB0000u &&
              !emu_video_is_planar_color());
    }
    if (kind == 0) {
        ok = ok &&
             (unsigned int)regs16[REG_SI] + span - step <= 0xFFFFu &&
             src_addr < MEMORY_SIZE && span <= MEMORY_SIZE - src_addr;
        if (ok) {
            unsigned int send = src_addr + span;
            ok = (send <= 0xA0000u) ||
                 (src_addr >= 0xB0000u && send <= 0xC0000u) ||
                 (src_addr >= 0xA0000u && send <= 0xB0000u &&
                  !emu_video_is_planar_color());
        }
        ok = ok && (dst_addr + span <= src_addr ||
                    src_addr + span <= dst_addr);
    }
    if (!ok)
        return 0;

    unsigned int d = dst_addr, s = src_addr, remain = span;
    unsigned int fill_phase = 0;
    while (remain) {
        unsigned int chunk = remain;
        unsigned int drem = 0x8000u - (d & 0x7FFFu);
        if (chunk > drem)
            chunk = drem;
        if (kind == 0) {
            unsigned int srem = 0x8000u - (s & 0x7FFFu);
            if (chunk > srem)
                chunk = srem;
        }
        mem_cache_invalidate(d, chunk);
        unsigned char *dp = g_page[d >> 15] + (d & MEMORY_BLOCK_MASK);
        if (kind == 1) {
            if (step == 2) {
                uint8_t lo = regs8[REG_AL], hi = regs8[REG_AH];
                unsigned int ph = fill_phase;
                for (unsigned int k = 0; k < chunk; k++) {
                    dp[k] = (ph & 1u) ? hi : lo;
                    ph ^= 1u;
                }
                fill_phase = ph;
            } else {
                memset(dp, regs8[REG_AL], chunk);
            }
        } else {
            unsigned char *sp = g_page[s >> 15] + (s & MEMORY_BLOCK_MASK);
            memcpy(dp, sp, chunk);
            s += chunk;
        }
        d += chunk;
        remain -= chunk;
    }
    if (kind == 1) {
        regs16[REG_DI] = (unsigned short)(regs16[REG_DI] + span);
    } else {
        regs16[REG_SI] = (unsigned short)(regs16[REG_SI] + span);
        regs16[REG_DI] = (unsigned short)(regs16[REG_DI] + span);
    }
    if (dst_addr >= 0xA0000u && dst_addr < 0xC0000u) {
        g_video_write_seq++;
        g_video_write_bytes += span;
        emu_video_note_write_range(dst_addr, span);
    }
    regs16[REG_CX] = 0;
    return 1;
}

// Generic instruction step: handles every opcode the compact fast-fetch
// dispatcher does not cover. Kept out of line so the hot loop stays small and
// its state stays in registers. Returns non-zero (the decremented evt) when a
// prefix was consumed and the caller should skip finish_simple.
static __attribute__((noinline))
unsigned int cpu_generic_insn(unsigned int cs_ip, const uint8_t *p,
                              unsigned int evt)
{
    unsigned int i_data0, i_data1, i_data2;
    unsigned char i_d, i_reg4bit;
    unsigned char i_rm, i_w, i_reg, i_mod;
    unsigned int rm_addr, op_to_addr, op_from_addr;
    uint32_t op_class;
    uint32_t oi;
    unsigned int op;
    uint32_t w;
    uint32_t op_len_info;

    if (p) {
        op = *p;
        memcpy(&w, p + 1, 4);
        i_data0 = (unsigned int)(short)(unsigned short)w;
        i_data1 = (unsigned int)(short)(unsigned short)(w >> 8);
        i_data2 = (unsigned int)(short)(unsigned short)(w >> 16);
    } else {
        op = mem_read8(cs_ip);
        i_data0 = (unsigned int)(short)mem_read16(cs_ip + 1);
        i_data1 = (unsigned int)(short)mem_read16(cs_ip + 2);
        i_data2 = (unsigned int)(short)mem_read16(cs_ip + 3);
    }
    oi = g_op_info[op & 0xFFu];
    raw_opcode_id = (unsigned char)op;
    g_decode = oi;
    op_class = oi >> 27;


        i_w = (i_reg4bit = raw_opcode_id & 7) & 1;
        i_d = (i_reg4bit >> 1) & 1;

        // Prefix fast path: segment overrides (id 27) and REPxx (id 23) are
        // one-byte state setters. Handle them inline instead of walking the
        // operand decode, switch dispatch and post-insn length/flag path.
        // The poll cadence and single-step timing are preserved: the countdown
        // is decremented here, and the full path is taken on the instruction
        // where a poll is due or when the trap flag is set.
        if (__builtin_expect((xlat_opcode_id == 27 || xlat_opcode_id == 23) &&
                             !trap_flag && evt > 1, 0)) {
            evt--;
            if (xlat_opcode_id == 27) {
                seg_override_en = 2;
                seg_override = extra;
                g_ccm.segovr_base = g_ccm.segb[extra & 15u];
                if (rep_override_en) rep_override_en++;
            } else {
                rep_override_en = 2;
                rep_mode = i_w;
                if (seg_override_en) seg_override_en++;
            }
            reg_ip += 1;
            return evt;
        }

        // Register-operand class comes from the packed descriptor, so the
        // decoder no longer re-tests the opcode byte against MOV/ALU ranges.
        int op_reg_form;
        if (__builtin_expect(i_mod_size != 0, 1)) {
            i_mod = (i_data0 & 0xFF) >> 6;
            i_rm = i_data0 & 7;
            i_reg = (i_data0 >> 3) & 7;

            // Register-form MOV/ALU never touch the decoded operand
            // addresses, so the address computation is skipped entirely.
            op_reg_form = (op_class != 0u) & (i_mod == 3);
            if (!op_reg_form) {
                unsigned int disp_len = (i_mod == 1u) ? 1u :
                    (((i_mod == 2u) || (!i_mod && i_rm == 6u)) ? 2u : 0u);

                // MOV r/m,r and MOV r,r/m memory forms (0x88-0x8B, mod 00/01).
                if ((raw_opcode_id & 0xFCu) == 0x88u && i_mod < 2u) {
                    if (i_mod == 1u)
                        i_data1 = (signed char)i_data1;
                    uint32_t rmi = g_rm_info[!i_mod][i_rm];
                    unsigned int seg = seg_override_en ? seg_override
                                         : (unsigned char)(rmi >> 24);
                    unsigned int ea = g_ccm.segb[seg] +
                        (unsigned short)(regs16[(unsigned char)(rmi >> 8)] +
                            (unsigned char)(rmi >> 16) * i_data1 +
                            regs16[(unsigned char)rmi]);
                    unsigned int roff = REG_BYTE_OFFSET(GET_REG_ADDR(i_reg));
                    if (i_d) {
                        if (i_w)
                            regs16[roff >> 1] = mem_read16_fast(ea);
                        else
                            regs8[roff] = mem_read8_fast(ea);
                    } else {
                        if (i_w)
                            mem_write16_fast(ea, regs16[roff >> 1]);
                        else
                            mem_write8_fast(ea, regs8[roff]);
                    }
                    reg_ip += 2 + disp_len;
                    return 0u;
                }

                if ((!i_mod && i_rm == 6) || (i_mod == 2))
                    i_data2 = (unsigned int)(short)mem_read16_fast(cs_ip + 4);
                else if (i_mod != 1)
                    i_data2 = i_data1;
                else
                    i_data1 = (signed char)i_data1;
                DECODE_RM_REG;

                // LEA r16, m16 (0x8D, mod != 3).
                if (raw_opcode_id == 0x8D && i_mod < 3) {
                    unsigned int seg = seg_override_en ? seg_override
                                         : (unsigned char)(scratch2_uint >> 24);
                    unsigned int off = rm_addr - g_ccm.segb[seg];
                    regs16[i_reg] = (unsigned short)off;
                    reg_ip += 2 + disp_len;
                    return 0u;
                }

                // POP r/m16 (0x8F).
                if (raw_opcode_id == 0x8F) {
                    unsigned int ss = g_ccm.segb[REG_SS];
                    unsigned short sp = regs16[REG_SP];
                    unsigned short v = stack_read16(ss + sp);
                    regs16[REG_SP] = (unsigned short)(sp + 2);
                    WRITE_OP16(rm_addr, v);
                    reg_ip += 2 + disp_len;
                    return 0u;
                }

                // MOV r/m16, Sreg and MOV Sreg, r/m16 (0x8C / 0x8E).
                if (raw_opcode_id == 0x8Cu || raw_opcode_id == 0x8Eu) {
                    if (raw_opcode_id == 0x8Eu) {
                        if (i_reg == 2)
                            g_intr_shadow = 2;
                        unsigned short sv = (i_mod < 3)
                            ? mem_read16_fast(rm_addr) : regs16[i_rm];
                        seg_set(i_reg + 8u, sv);
                    } else {
                        unsigned short sv = regs16[i_reg + 8];
                        if (i_mod < 3)
                            mem_write16_fast(rm_addr, sv);
                        else
                            regs16[i_rm] = sv;
                    }
                    reg_ip += 2 + disp_len;
                    return 0u;
                }

                // Group 1 ALU r/m, imm (0x80-0x83).
                if ((raw_opcode_id & 0xFCu) == 0x80u) {
                    unsigned int op = raw_opcode_id;
                    unsigned int imm_off = 2u + disp_len;
                    uint32_t f = g_flags;
                    uint32_t s;
                    unsigned int res;
                    if (op == 0x81u) {
                        s = mem_read16_fast(cs_ip + imm_off);
                    } else if (op == 0x83u) {
                        s = (uint16_t)(int16_t)(int8_t)mem_read8_fast(cs_ip + imm_off);
                    } else {
                        s = mem_read8_fast(cs_ip + imm_off);
                    }
                    uint32_t d = READ_OP(rm_addr);
                    res = fl_alu_do(i_reg, &f, d, s,
                                    i_w ? 0xFFFFu : 0xFFu,
                                    i_w ? 0x8000u : 0x80u);
                    if (i_reg != 7u) {
                        if (i_w)
                            WRITE_OP16(rm_addr, (unsigned short)res);
                        else
                            WRITE_OP8(rm_addr, (unsigned char)res);
                    }
                    g_flags = f;
                    reg_ip += 2 + disp_len + ((op == 0x81u) ? 2u : 1u);
                    return 0u;
                }

                // TEST r/m, r (0x84 / 0x85).
                if (raw_opcode_id == 0x84u || raw_opcode_id == 0x85u) {
                    uint32_t f = g_flags;
                    uint32_t d = READ_OP(op_to_addr);
                    uint32_t s = READ_OP(op_from_addr);
                    uint32_t res = (d & s) & (i_w ? 0xFFFFu : 0xFFu);
                    g_flags = fl_szp(f & ~(XF_CF | XF_OF), res,
                                     i_w ? 0x8000u : 0x80u);
                    reg_ip += 2 + disp_len;
                    return 0u;
                }

                // MOV r/m, imm (0xC6 / 0xC7).
                if (raw_opcode_id == 0xC6u || raw_opcode_id == 0xC7u) {
                    if (raw_opcode_id == 0xC6u) {
                        WRITE_OP8(rm_addr, mem_read8_fast(cs_ip + 2 + disp_len));
                        reg_ip += 3 + disp_len;
                    } else {
                        WRITE_OP16(rm_addr, mem_read16_fast(cs_ip + 2 + disp_len));
                        reg_ip += 4 + disp_len;
                    }
                    return 0u;
                }

                // INC/DEC/PUSH r/m (0xFE / 0xFF).
                if (raw_opcode_id == 0xFEu || raw_opcode_id == 0xFFu) {
                    if (i_reg < 2u) {
                        unsigned int mask = i_w ? 0xFFFFu : 0xFFu;
                        unsigned int smask = i_w ? 0x8000u : 0x80u;
                        uint32_t d = READ_OP(rm_addr);
                        uint32_t res = (d + (i_reg ? -1 : 1)) & mask;
                        uint32_t f = fl_szp(g_flags, res, smask);
                        f &= ~(XF_AF | XF_OF);
                        if ((1u ^ d ^ res) & 0x10)
                            f |= XF_AF;
                        if (i_reg == 0u) {
                            if (d + 1 == smask)
                                f |= XF_OF;
                        } else {
                            if (d == smask)
                                f |= XF_OF;
                        }
                        g_flags = f;
                        if (i_w)
                            WRITE_OP16(rm_addr, (unsigned short)res);
                        else
                            WRITE_OP8(rm_addr, (unsigned char)res);
                        reg_ip += 2 + disp_len;
                        return 0u;
                    }
                    if (i_reg == 6u) {
                        unsigned short sp = (unsigned short)(regs16[REG_SP] - 2);
                        regs16[REG_SP] = sp;
                        unsigned short v = READ_OP16(rm_addr);
                        stack_write16(g_ccm.segb[REG_SS] + sp, v);
                        reg_ip += 2 + disp_len;
                        return 0u;
                    }
                }

                // LES/LDS reg, m16:32 (0xC4 / 0xC5, mod != 3).
                if ((raw_opcode_id == 0xC4u || raw_opcode_id == 0xC5u) &&
                    i_mod < 3u) {
                    unsigned short off = mem_read16_fast(rm_addr);
                    unsigned short segv = mem_read16_fast(rm_addr + 2);
                    regs16[i_reg] = off;
                    seg_set(raw_opcode_id == 0xC4u ? REG_ES : REG_DS, segv);
                    reg_ip += 2 + disp_len;
                    return 0u;
                }
            }
        } else {
            op_reg_form = 0;
        }

        // Register-operand fast paths: MOV first, otherwise ALU. Both skip the
        // group dispatch and generic operand macros while leaving the common
        // event and interrupt checks intact.
        if (__builtin_expect(op_reg_form != 0, 0)) {
        if (op_class == 1u) {
            unsigned int rm_off = REG_BYTE_OFFSET(GET_REG_ADDR(i_rm));
            unsigned int reg_off = REG_BYTE_OFFSET(GET_REG_ADDR(i_reg));
            if (i_w) {
                unsigned short v = regs16[(i_d ? rm_off : reg_off) >> 1];
                regs16[(i_d ? reg_off : rm_off) >> 1] = v;
            } else {
                unsigned char v = regs8[i_d ? rm_off : reg_off];
                regs8[i_d ? reg_off : rm_off] = v;
            }
            reg_ip += 2;
            return 0u;
        } else {

        // ALU reg,reg fast path (class from the descriptor). Both operands live
        // in the register file, so the generic ModR/M address decode plus the
        // READ_OP/WRITE_OP register tests are pure overhead. CF is produced
        // here; AF/OF stay in post_insn for add/sub/cmp (their table entry
        // carries the AO flag) and are produced here for adc/sbb, exactly
        // like the group handler.
            unsigned int rm_off = REG_BYTE_OFFSET(GET_REG_ADDR(i_rm));
            unsigned int reg_off = REG_BYTE_OFFSET(GET_REG_ADDR(i_reg));
            unsigned int dst_off = i_d ? reg_off : rm_off;
            unsigned int src_off = i_d ? rm_off : reg_off;
            unsigned int alu = (raw_opcode_id >> 3) & 7;

            if (i_w) {
                unsigned int d = regs16[dst_off >> 1];
                unsigned int s = regs16[src_off >> 1];
                unsigned int res;
                uint32_t f = g_flags;
                op_dest = d;
                op_source = s;
                switch (alu) {
                case 0:     // ADD
                    res = (uint16_t)(d + s);
                    regs16[dst_off >> 1] = (unsigned short)res;
                    f = fl_arith(f, d, s, res, res < d, 0x8000u);
                    break;
                case 1:     // OR
                    res = (uint16_t)(d | s);
                    regs16[dst_off >> 1] = (unsigned short)res;
                    f = fl_szp(f & ~(XF_CF | XF_OF), res, 0x8000u);
                    break;
                case 2: {   // ADC
                    unsigned int carry = (f & XF_CF) ? 1u : 0u;
                    res = (uint16_t)(d + s + carry);
                    regs16[dst_off >> 1] = (unsigned short)res;
                    f = fl_arith(f, d, s, res,
                                 (carry && res == d) || res < d, 0x8000u);
                    break;
                }
                case 3: {   // SBB
                    unsigned int carry = (f & XF_CF) ? 1u : 0u;
                    res = (uint16_t)(d - s - carry);
                    regs16[dst_off >> 1] = (unsigned short)res;
                    f = fl_arith(f, d, s, res,
                                 (carry && res == d) || res > d, 0x8000u);
                    break;
                }
                case 4:     // AND
                    res = (uint16_t)(d & s);
                    regs16[dst_off >> 1] = (unsigned short)res;
                    f = fl_szp(f & ~(XF_CF | XF_OF), res, 0x8000u);
                    break;
                case 5:     // SUB
                    res = (uint16_t)(d - s);
                    regs16[dst_off >> 1] = (unsigned short)res;
                    f = fl_arith(f, d, s, res, res > d, 0x8000u);
                    break;
                case 6:     // XOR
                    res = (uint16_t)(d ^ s);
                    regs16[dst_off >> 1] = (unsigned short)res;
                    f = fl_szp(f & ~(XF_CF | XF_OF), res, 0x8000u);
                    break;
                default:    // CMP
                    res = (uint16_t)(d - s);
                    f = fl_arith(f, d, s, res, res > d, 0x8000u);
                    break;
                }
                op_result = res;
                g_flags = f;
            } else {
                unsigned int d = regs8[dst_off];
                unsigned int s = regs8[src_off];
                unsigned int res;
                uint32_t f = g_flags;
                op_dest = d;
                op_source = s;
                switch (alu) {
                case 0:     // ADD
                    res = (unsigned char)(d + s);
                    regs8[dst_off] = (unsigned char)res;
                    f = fl_arith(f, d, s, res, res < d, 0x80u);
                    break;
                case 1:     // OR
                    res = (unsigned char)(d | s);
                    regs8[dst_off] = (unsigned char)res;
                    f = fl_szp(f & ~(XF_CF | XF_OF), res, 0x80u);
                    break;
                case 2: {   // ADC
                    unsigned int carry = (f & XF_CF) ? 1u : 0u;
                    res = (unsigned char)(d + s + carry);
                    regs8[dst_off] = (unsigned char)res;
                    f = fl_arith(f, d, s, res,
                                 (carry && res == d) || res < d, 0x80u);
                    break;
                }
                case 3: {   // SBB
                    unsigned int carry = (f & XF_CF) ? 1u : 0u;
                    res = (unsigned char)(d - s - carry);
                    regs8[dst_off] = (unsigned char)res;
                    f = fl_arith(f, d, s, res,
                                 (carry && res == d) || res > d, 0x80u);
                    break;
                }
                case 4:     // AND
                    res = (unsigned char)(d & s);
                    regs8[dst_off] = (unsigned char)res;
                    f = fl_szp(f & ~(XF_CF | XF_OF), res, 0x80u);
                    break;
                case 5:     // SUB
                    res = (unsigned char)(d - s);
                    regs8[dst_off] = (unsigned char)res;
                    f = fl_arith(f, d, s, res, res > d, 0x80u);
                    break;
                case 6:     // XOR
                    res = (unsigned char)(d ^ s);
                    regs8[dst_off] = (unsigned char)res;
                    f = fl_szp(f & ~(XF_CF | XF_OF), res, 0x80u);
                    break;
                default:    // CMP
                    res = (unsigned char)(d - s);
                    f = fl_arith(f, d, s, res, res > d, 0x80u);
                    break;
                }
                op_result = res;
                g_flags = f;
            }
            reg_ip += 2;
            return 0u;
        }
        }

        // === Instruction Execution ===
        switch (xlat_opcode_id) {
        // OPCODE 0: Conditional Jumps
        OPCODE_CHAIN 0: {
            reg_ip += (signed char)i_data0 * jcc_taken(raw_opcode_id);
        }

        // OPCODE 1: MOV reg, imm
        OPCODE 1: {
            i_w = !!(raw_opcode_id & 8);
            if (i_w)
                WRITE_OP16(GET_REG_ADDR(i_reg4bit), (unsigned short)i_data0);
            else
                WRITE_OP8(GET_REG_ADDR(i_reg4bit), (unsigned char)i_data0);
        }

        // OPCODE 3: PUSH regs16
        OPCODE 3: {
            {
                unsigned short sp = (unsigned short)(regs16[REG_SP] - 2);
                regs16[REG_SP] = sp;
                stack_write16(g_ccm.segb[REG_SS] + sp,
                              regs16[i_reg4bit]);
            }
            reg_ip++;
            return 0u;
        }

        // OPCODE 4: POP regs16
        OPCODE 4: {
            {
                unsigned short sp = regs16[REG_SP];
                unsigned short v = stack_read16(g_ccm.segb[REG_SS] + sp);
                if (i_reg4bit == REG_SP)
                    regs16[REG_SP] = v;
                else {
                    regs16[i_reg4bit] = v;
                    regs16[REG_SP] = (unsigned short)(sp + 2);
                }
            }
            reg_ip++;
            return 0u;
        }

        // OPCODE 2: INC|DEC regs16
        OPCODE 2: {
            i_w = 1;
            i_d = 0;
            i_reg = i_reg4bit;
            DECODE_RM_REG;
            i_reg = extra;
        }

        // OPCODE 5: INC|DEC|JMP|CALL|PUSH (ModR/M form)
        OPCODE_CHAIN 5: {
            if (i_reg < 2) {
                op_dest = READ_OP(op_from_addr);
                op_source = 1;
                op_result = i_w ? (unsigned short)(op_dest + (1 - 2 * i_reg))
                                : (unsigned char)(op_dest + (1 - 2 * i_reg));
                WRITE_OP(op_from_addr, op_result);
                set_AF_OF_arith(i_w);
                set_OF(op_dest + 1 - i_reg == 1 << (TOP_BIT - 1));
                if (xlat_opcode_id == 5) {
                    set_opcode(0x10);
                }
            } else if (i_reg != 6) {
                unsigned int ss_base5 = g_ccm.segb[REG_SS];
                if (i_reg - 3 == 0 || (i_reg > 3 && (i_reg & 2))) {
                    if (i_reg == 3 || i_reg == 5) {
                        regs16[REG_SP] -= 2;
                        mem_write16_fast(ss_base5 + regs16[REG_SP], regs16[REG_CS]);
                    }
                }
                if (i_reg & 2) {
                    regs16[REG_SP] -= 2;
                    mem_write16_fast(ss_base5 + regs16[REG_SP],
                        (unsigned short)(reg_ip + 2 + i_mod * (i_mod != 3) + 2 * (!i_mod && i_rm == 6)));
                }
                if (i_reg & 1) {
                    seg_set(REG_CS, mem_read16_fast(rm_addr + 2));
                }
                reg_ip = READ_OP16(op_from_addr);
                set_opcode(0x9A);
            } else {
                unsigned int ss_base5 = g_ccm.segb[REG_SS];
                regs16[REG_SP] -= 2;
                mem_write16_fast(ss_base5 + regs16[REG_SP], READ_OP(rm_addr));
            }
        }

        // OPCODE 6: TEST/NOT/NEG/MUL/IMUL/DIV/IDIV reg
        OPCODE 6: {
            op_to_addr = op_from_addr;

            switch (i_reg) {

            OPCODE_CHAIN 0: {
                set_opcode(0x20);
                reg_ip += i_w + 1;
                if (i_w) {
                    op_dest = READ_OP16(op_to_addr);
                    op_source = (unsigned short)i_data2;
                    op_result = (unsigned short)(op_dest & op_source);
                } else {
                    op_dest = READ_OP8(op_to_addr);
                    op_source = (unsigned char)i_data2;
                    op_result = (unsigned char)(op_dest & op_source);
                }
            }

            OPCODE 2: {
                if (i_w) {
                    unsigned short val = READ_OP16(op_to_addr);
                    WRITE_OP16(op_to_addr, (unsigned short)(~val));
                    op_result = ~val;
                } else {
                    unsigned char val = READ_OP8(op_to_addr);
                    WRITE_OP8(op_to_addr, (unsigned char)(~val));
                    op_result = ~val;
                }
            }

            OPCODE 3: {
                if (i_w) {
                    op_dest = 0;
                    op_source = READ_OP16(op_to_addr);
                    op_result = (unsigned short)(0 - op_source);
                    WRITE_OP16(op_to_addr, (unsigned short)op_result);
                } else {
                    op_dest = 0;
                    op_source = READ_OP8(op_to_addr);
                    op_result = (unsigned char)(0 - op_source);
                    WRITE_OP8(op_to_addr, (unsigned char)op_result);
                }
                set_opcode(0x28);
                set_CF(op_result > op_dest);
            }

            // MUL r/m (unsigned multiply)
            OPCODE 4: {
                set_opcode(0x10);
                if (i_w) {
                    unsigned short val = READ_OP16(rm_addr);
                    unsigned int result = (unsigned int)val * regs16[REG_AX];
                    regs16[REG_AX] = (unsigned short)result;
                    regs16[REG_DX] = (unsigned short)(result >> 16);
                    op_result = result;
                    set_OF(set_CF(op_result - (unsigned short)op_result));
                } else {
                    unsigned char val = READ_OP8(rm_addr);
                    unsigned short result = (unsigned short)val * regs8[REG_AL];
                    regs8[REG_AL] = (unsigned char)result;
                    regs8[REG_AH] = (unsigned char)(result >> 8);
                    op_result = result;
                    set_OF(set_CF(op_result - (unsigned char)op_result));
                }
            }

            // IMUL r/m (signed multiply)
            OPCODE 5: {
                set_opcode(0x10);
                if (i_w) {
                    short val = (short)READ_OP16(rm_addr);
                    int result = val * (short)regs16[REG_AX];
                    regs16[REG_AX] = (unsigned short)result;
                    regs16[REG_DX] = (unsigned short)((unsigned int)result >> 16);
                    op_result = result;
                    set_OF(set_CF(op_result - (short)op_result));
                } else {
                    signed char val = (signed char)READ_OP8(rm_addr);
                    short result = val * (signed char)regs8[REG_AL];
                    regs8[REG_AL] = (unsigned char)result;
                    regs8[REG_AH] = (unsigned char)(result >> 8);
                    op_result = result;
                    set_OF(set_CF(op_result - (signed char)op_result));
                }
            }

            // DIV r/m (unsigned divide)
            OPCODE 6: {
                if (i_w) {
                    unsigned short val = READ_OP16(rm_addr);
                    if (val == 0) { div_fault(regs16[REG_CS], reg_ip); break; }
                    unsigned int dividend = ((unsigned int)regs16[REG_DX] << 16) | regs16[REG_AX];
                    unsigned int full_quotient = dividend / val;
                    if (full_quotient > 0xFFFF) { div_fault(regs16[REG_CS], reg_ip); break; }
                    regs16[REG_AX] = (unsigned short)full_quotient;
                    regs16[REG_DX] = (unsigned short)(dividend % val);
                } else {
                    unsigned char val = READ_OP8(rm_addr);
                    if (val == 0) { div_fault(regs16[REG_CS], reg_ip); break; }
                    unsigned short dividend = regs16[REG_AX];
                    unsigned short full_quotient = dividend / val;
                    if (full_quotient > 0xFF) { div_fault(regs16[REG_CS], reg_ip); break; }
                    regs8[REG_AL] = (unsigned char)full_quotient;
                    regs8[REG_AH] = (unsigned char)(dividend % val);
                }
            }

            // IDIV r/m (signed divide)
            OPCODE 7: {
                if (i_w) {
                    short val = (short)READ_OP16(rm_addr);
                    if (val == 0) { div_fault(regs16[REG_CS], reg_ip); break; }
                    int dividend = ((int)(short)regs16[REG_DX] << 16) | regs16[REG_AX];
                    int full_quotient = dividend / val;
                    if (full_quotient > 32767 || full_quotient < -32768) { div_fault(regs16[REG_CS], reg_ip); break; }
                    regs16[REG_AX] = (unsigned short)(short)full_quotient;
                    regs16[REG_DX] = (unsigned short)(short)(dividend % val);
                } else {
                    signed char val = (signed char)READ_OP8(rm_addr);
                    if (val == 0) { div_fault(regs16[REG_CS], reg_ip); break; }
                    short dividend = (short)regs16[REG_AX];
                    int full_quotient = (int)dividend / (int)val;
                    if (full_quotient > 127 || full_quotient < -128) { div_fault(regs16[REG_CS], reg_ip); break; }
                    regs8[REG_AL] = (unsigned char)(signed char)full_quotient;
                    regs8[REG_AH] = (unsigned char)(signed char)(dividend % val);
                }
            }
            } // switch(i_reg)
        }

        // OPCODE 7: ADD|OR|ADC|SBB|AND|SUB|XOR|CMP AL/AX, immed
        OPCODE 7: {
            rm_addr = REG_ADDR_FLAG;
            i_data2 = i_data0;
            i_mod = 3;
            i_reg = extra;
            reg_ip--;
        }

        // OPCODE 8: ADD|OR|ADC|SBB|AND|SUB|XOR|CMP reg, immed
        OPCODE_CHAIN 8: {
            op_to_addr = rm_addr;
            if (i_d |= !i_w)
                regs16[REG_SCRATCH] = (short)(signed char)i_data2;
            else
                regs16[REG_SCRATCH] = i_data2;
            op_from_addr = REG_ADDR_FLAG + 2 * REG_SCRATCH;
            reg_ip += !i_d + 1;
            set_opcode((unsigned char)(i_reg << 3));
        }

        // OPCODE 9: ADD|OR|ADC|SBB|AND|SUB|XOR|CMP|MOV reg, r/m
        OPCODE_CHAIN 9: {
            if (i_w) {
                op_dest = READ_OP16(op_to_addr);
                op_source = READ_OP16(op_from_addr);
            } else {
                op_dest = READ_OP8(op_to_addr);
                op_source = READ_OP8(op_from_addr);
            }

            switch (extra) {
            case 0: // ADD
                if (i_w) {
                    op_result = (unsigned short)(op_dest + op_source);
                    WRITE_OP16(op_to_addr, (unsigned short)op_result);
                } else {
                    op_result = (unsigned char)(op_dest + op_source);
                    WRITE_OP8(op_to_addr, (unsigned char)op_result);
                }
                set_CF(op_result < op_dest);
                break;
            case 1: // OR
                if (i_w) {
                    op_result = (unsigned short)(op_dest | op_source);
                    WRITE_OP16(op_to_addr, (unsigned short)op_result);
                } else {
                    op_result = (unsigned char)(op_dest | op_source);
                    WRITE_OP8(op_to_addr, (unsigned char)op_result);
                }
                break;
            case 2: // ADC
            {
                unsigned int carry = (g_flags & XF_CF) ? 1u : 0u;
                if (i_w) {
                    op_result = (unsigned short)(op_dest + op_source + carry);
                    WRITE_OP16(op_to_addr, (unsigned short)op_result);
                } else {
                    op_result = (unsigned char)(op_dest + op_source + carry);
                    WRITE_OP8(op_to_addr, (unsigned char)op_result);
                }
                set_CF((carry && (op_result == op_dest)) || (op_result < op_dest));
                set_AF_OF_arith(i_w);
                break;
            }
            case 3: // SBB
            {
                unsigned int carry = (g_flags & XF_CF) ? 1u : 0u;
                if (i_w) {
                    op_result = (unsigned short)(op_dest - op_source - carry);
                    WRITE_OP16(op_to_addr, (unsigned short)op_result);
                } else {
                    op_result = (unsigned char)(op_dest - op_source - carry);
                    WRITE_OP8(op_to_addr, (unsigned char)op_result);
                }
                set_CF((carry && (op_result == op_dest)) || (op_result > op_dest));
                set_AF_OF_arith(i_w);
                break;
            }
            case 4: // AND
                if (i_w) {
                    op_result = (unsigned short)(op_dest & op_source);
                    WRITE_OP16(op_to_addr, (unsigned short)op_result);
                } else {
                    op_result = (unsigned char)(op_dest & op_source);
                    WRITE_OP8(op_to_addr, (unsigned char)op_result);
                }
                break;
            case 5: // SUB
                if (i_w) {
                    op_result = (unsigned short)(op_dest - op_source);
                    WRITE_OP16(op_to_addr, (unsigned short)op_result);
                } else {
                    op_result = (unsigned char)(op_dest - op_source);
                    WRITE_OP8(op_to_addr, (unsigned char)op_result);
                }
                set_CF(op_result > op_dest);
                break;
            case 6: // XOR
                if (i_w) {
                    op_result = (unsigned short)(op_dest ^ op_source);
                    WRITE_OP16(op_to_addr, (unsigned short)op_result);
                } else {
                    op_result = (unsigned char)(op_dest ^ op_source);
                    WRITE_OP8(op_to_addr, (unsigned char)op_result);
                }
                break;
            case 7: // CMP
                if (i_w) {
                    op_result = (unsigned short)(op_dest - op_source);
                } else {
                    op_result = (unsigned char)(op_dest - op_source);
                }
                set_CF(op_result > op_dest);
                break;
            case 8: // MOV
                if (i_w) {
                    WRITE_OP16(op_to_addr, (unsigned short)op_source);
                    op_result = op_source;
                } else {
                    WRITE_OP8(op_to_addr, (unsigned char)op_source);
                    op_result = op_source;
                }
                break;
            }
        }

        // OPCODE 10: MOV sreg, r/m | POP r/m | LEA reg, r/m
        OPCODE 10: {
            if (!i_w) {
                // MOV SS, r/m16: one-instruction interrupt shadow.
                if (raw_opcode_id == 0x8E && i_reg == 2)
                    g_intr_shadow = 2;
                i_w = 1;
                i_reg += 8;
                DECODE_RM_REG;
                WRITE_OP16(op_to_addr, READ_OP16(op_from_addr));
            } else if (!i_d) {
                seg_override_en = 1;
                seg_override = REG_ZERO;
                g_ccm.segovr_base = 0;
                DECODE_RM_REG;
                WRITE_OP16(op_from_addr, (unsigned short)rm_addr);
            } else {
                unsigned short val = mem_read16_fast(SEGREG(REG_SS, REG_SP, ));
                regs16[REG_SP] += 2;
                WRITE_OP(rm_addr, val);
            }
        }

        // OPCODE 11: MOV AL/AX, [loc]
        OPCODE 11: {
            i_mod = 0;
            i_reg = 0;
            i_rm = 6;
            i_data1 = i_data0;
            DECODE_RM_REG;
            if (i_w)
                WRITE_OP16(op_from_addr, READ_OP16(op_to_addr));
            else
                WRITE_OP8(op_from_addr, READ_OP8(op_to_addr));
        }

        // OPCODE 12: ROL|ROR|RCL|RCR|SHL|SHR|???|SAR reg/mem, 1/CL/imm
        OPCODE 12: {
            unsigned int shift_count;
            unsigned int shift_val = READ_OP(rm_addr);
            op_dest = shift_val;
            scratch2_uint = SIGN_OF(shift_val);

            if (extra) {
                // 80186 C0/C1: the shift count is the imm8 after ModR/M and
                // any displacement. Reading it from i_data1 used the
                // displacement for mod=1/mod=2/rm=6 memory forms; the
                // immediate is opcode_stream[2+disp].
                unsigned int disp = (i_mod == 1) ? 1u :
                                    ((i_mod == 2) ||
                                     (!i_mod && i_rm == 6)) ? 2u : 0u;
                shift_count = 31u & (unsigned int)mem_read8_fast(cs_ip + 2 + disp);
            } else if (i_d) {
                shift_count = 31 & regs8[REG_CL];
            } else {
                shift_count = 1;
            }

            if (shift_count) {
                if (i_reg < 4) {
                    shift_count %= ((i_reg >> 1) + TOP_BIT);
                    scratch2_uint = shift_val;
                }

                if (i_reg & 1) {
                    if (i_w)
                        op_result = (unsigned short)((unsigned short)shift_val >> shift_count);
                    else
                        op_result = (unsigned char)((unsigned char)shift_val >> shift_count);
                } else {
                    if (i_w)
                        op_result = (unsigned short)((unsigned short)shift_val << shift_count);
                    else
                        op_result = (unsigned char)((unsigned char)shift_val << shift_count);
                }

                // Match original R_M_OP behavior: set op_source for shift operations
                // Original: R_M_OP(mem[rm_addr], <<= or >>=, scratch_uint)
                // sets op_source = CAST(unsigned char/short)scratch_uint
                if (i_reg > 3) {
                    op_source = i_w ? (unsigned short)shift_count : (unsigned char)shift_count;
                    // 0x10's base size counts opcode+ModR/M but has no
                    // immediate, so account for the C0/C1 imm8 here. Rotates
                    // (i_reg < 4) keep the C0/C1 length (base already
                    // includes it) and must not bump the IP. Read `extra`
                    // before set_opcode() overwrites it.
                    if (extra)
                        reg_ip++;
                    set_opcode(0x10);
                }
                if (i_reg > 4) set_CF(op_dest >> (shift_count - 1) & 1);

                switch (i_reg) {
                case 0: // ROL
                    op_result += scratch2_uint >> (TOP_BIT - shift_count);
                    set_OF(SIGN_OF(op_result) ^ set_CF(op_result & 1));
                    break;
                case 1: // ROR
                    scratch2_uint &= (1 << shift_count) - 1;
                    op_result += scratch2_uint << (TOP_BIT - shift_count);
                    set_OF(SIGN_OF(op_result * 2) ^ set_CF(SIGN_OF(op_result)));
                    break;
                case 2: // RCL
                    op_result += (((g_flags & XF_CF) ? 1u : 0u) << (shift_count - 1)) +
                                 (scratch2_uint >> (1 + TOP_BIT - shift_count));
                    set_OF(SIGN_OF(op_result) ^ set_CF(scratch2_uint & (1 << (TOP_BIT - shift_count))));
                    break;
                case 3: // RCR
                    op_result += (((g_flags & XF_CF) ? 1u : 0u) << (TOP_BIT - shift_count)) +
                                 (scratch2_uint << (1 + TOP_BIT - shift_count));
                    set_CF(scratch2_uint & (1 << (shift_count - 1)));
                    set_OF(SIGN_OF(op_result) ^ SIGN_OF(op_result * 2));
                    break;
                case 4: // SHL
                    set_OF(SIGN_OF(op_result) ^ set_CF(SIGN_OF(op_dest << (shift_count - 1))));
                    break;
                case 5: // SHR
                    set_OF(SIGN_OF(op_dest));
                    break;
                case 7: // SAR
                    if (shift_count < TOP_BIT || set_CF(scratch2_uint)) {}
                    set_OF(0);
                    {
                        // Original: R_M_OP(mem[rm_addr], +=, scratch2_uint *= mask)
                        // Second R_M_OP sets: op_dest = shifted value, op_source = sign_ext
                        unsigned int mask = ~(((1 << TOP_BIT) - 1) >> shift_count);
                        unsigned int sign_ext = scratch2_uint * mask;
                        op_dest = op_result;  // op_dest = shifted value (before sign extension)
                        op_source = i_w ? (unsigned short)sign_ext : (unsigned char)sign_ext;
                        op_result = i_w ? (unsigned short)(op_result + sign_ext)
                                        : (unsigned char)(op_result + sign_ext);
                    }
                    break;
                }

                WRITE_OP(rm_addr, op_result);
            }
        }

        // OPCODE 13: LOOPxx|JCXZ
        OPCODE 13: {
            scratch_uint = !!--regs16[REG_CX];

            switch (i_reg4bit) {
            case 0: // LOOPNZ
                scratch_uint &= !(g_flags & XF_ZF);
                break;
            case 1: // LOOPZ
                scratch_uint &= !!(g_flags & XF_ZF);
                break;
            case 3: // JCXZ
                scratch_uint = !++regs16[REG_CX];
                break;
            }
            reg_ip += scratch_uint * (signed char)i_data0;
        }

        // OPCODE 14: JMP | CALL short/near
        OPCODE 14: {
            reg_ip += 3 - i_d;
            if (!i_w) {
                if (i_d) {
                    reg_ip = 0;
                    seg_set(REG_CS, i_data2);
                } else {
                    regs16[REG_SP] -= 2;
                    mem_write16_fast(SEGREG(REG_SS, REG_SP, ), reg_ip);
                }
            }
            if (i_d && i_w)
                reg_ip += (signed char)i_data0;
            else
                reg_ip += i_data0;
        }

        // OPCODE 15: TEST reg, r/m
        OPCODE 15: {
            if (i_w) {
                op_dest = READ_OP16(op_from_addr);
                op_source = READ_OP16(op_to_addr);
                op_result = (unsigned short)(op_dest & op_source);
            } else {
                op_dest = READ_OP8(op_from_addr);
                op_source = READ_OP8(op_to_addr);
                op_result = (unsigned char)(op_dest & op_source);
            }
        }

        // OPCODE 16: XCHG AX, regs16
        OPCODE 16: {
            i_w = 1;
            op_to_addr = REG_ADDR_FLAG;
            op_from_addr = GET_REG_ADDR(i_reg4bit);
        }

        // OPCODE 24: NOP|XCHG reg, r/m
        OPCODE_CHAIN 24: {
            if (op_to_addr != op_from_addr) {
                unsigned int a = READ_OP(op_to_addr);
                unsigned int b = READ_OP(op_from_addr);
                a ^= b;
                b ^= a;
                a ^= b;
                WRITE_OP(op_to_addr, a);
                WRITE_OP(op_from_addr, b);
                op_result = a;
            }
        }

        // OPCODE 17: MOVSx|STOSx|LODSx
        OPCODE 17: {
            unsigned short seg = seg_override_en ? seg_override : REG_DS;
            unsigned int step = (unsigned int)i_w + 1;
            scratch_uint = rep_override_en ? regs16[REG_CX] : 1;

            // REP MOVS/STOS inside linear SRAM: move the whole run in one
            // pass, splitting only where the 32 KB backing page changes.
            // DF=1, LODS, video/open-bus/EMS windows, offset wrap and
            // overlapping MOVS keep the byte loop below.
            if (__builtin_expect(rep_override_en && scratch_uint > 1 && extra < 2 &&
                                 !(g_flags & XF_DF), 1)) {
                const unsigned int cnt = scratch_uint;
                const unsigned int span = cnt * step;
                const unsigned int dst_addr = g_ccm.segb[REG_ES] + regs16[REG_DI];
                const unsigned int src_addr = g_ccm.segb[seg] + regs16[REG_SI];

                // Planar colour VRAM: a plain REP STOS fill can bypass the
                // per-byte decode + latch hook entirely.
                if (__builtin_expect(extra == 1 && dst_addr >= 0xA0000u &&
                                     dst_addr + span <= 0xB0000u &&
                                     (unsigned int)regs16[REG_DI] + span - step <= 0xFFFFu, 0)) {
                    if (emu_video_rep_stos(dst_addr, regs8[REG_AL], regs8[REG_AH],
                                           cnt, step)) {
                        regs16[REG_DI] = (unsigned short)(regs16[REG_DI] + span);
                        regs16[REG_CX] = 0;
                        break;
                    }
                }

                // Planar colour VRAM MOVS (Windows GDI BitBlt / bitmap draws):
                // linear source buffer in conventional/low video RAM, split
                // only where the 32 KB backing page changes.
                if (__builtin_expect(extra == 0 && dst_addr >= 0xA0000u &&
                                     dst_addr + span <= 0xB0000u &&
                                     (unsigned int)regs16[REG_DI] + span - step <= 0xFFFFu &&
                                     emu_video_is_planar_color(), 0)) {
                    unsigned int send = src_addr + span;
                    int sok = (unsigned int)regs16[REG_SI] + span - step <= 0xFFFFu &&
                              src_addr < MEMORY_SIZE && span <= MEMORY_SIZE - src_addr &&
                              (send <= 0xA0000u ||
                               (src_addr >= 0xB0000u && send <= 0xC0000u)) &&
                              (dst_addr + span <= src_addr ||
                               src_addr + span <= dst_addr);
                    if (sok && step == 2 && (src_addr & 1u) &&
                        (src_addr >> 15) != ((send - 1u) >> 15))
                        sok = 0;
                    if (sok) {
                        unsigned int s = src_addr, off = 0;
                        int moved = 1;
                        while (off < span) {
                            unsigned int chunk = span - off;
                            unsigned int srem = 0x8000u - (s & 0x7FFFu);
                            if (chunk > srem)
                                chunk = srem;
                            if (step == 2u && (chunk & 1u))
                                chunk &= ~1u;
                            if (chunk < step) {
                                moved = 0;
                                break;
                            }
                            const unsigned char *sp =
                                g_page[s >> 15] + (s & MEMORY_BLOCK_MASK);
                            if (!emu_video_rep_movs(dst_addr + off, sp,
                                                    chunk / step, step)) {
                                moved = 0;
                                break;
                            }
                            s += chunk;
                            off += chunk;
                        }
                        if (moved) {
                            regs16[REG_SI] = (unsigned short)(regs16[REG_SI] + span);
                            regs16[REG_DI] = (unsigned short)(regs16[REG_DI] + span);
                            regs16[REG_CX] = 0;
                            break;
                        }
                    }
                }

                // Low conventional RAM, the A0000 linear video window (when it
                // is not planar-latched) or the B0000-BFFFF linear block, with
                // no 1 MB wrap and no 16-bit offset wrap.
                int ok = (unsigned int)regs16[REG_DI] + span - step <= 0xFFFFu &&
                         dst_addr < MEMORY_SIZE && span <= MEMORY_SIZE - dst_addr;
                if (ok) {
                    unsigned int dend = dst_addr + span;
                    ok = (dend <= 0xA0000u) ||
                         (dst_addr >= 0xB0000u && dend <= 0xC0000u) ||
                         (dst_addr >= 0xA0000u && dend <= 0xB0000u &&
                          !emu_video_is_planar_color());
                }
                if (extra == 0) {
                    ok = ok &&
                         (unsigned int)regs16[REG_SI] + span - step <= 0xFFFFu &&
                         src_addr < MEMORY_SIZE && span <= MEMORY_SIZE - src_addr;
                    if (ok) {
                        unsigned int send = src_addr + span;
                        ok = (send <= 0xA0000u) ||
                             (src_addr >= 0xB0000u && send <= 0xC0000u) ||
                             (src_addr >= 0xA0000u && send <= 0xB0000u &&
                              !emu_video_is_planar_color());
                    }
                    ok = ok && (dst_addr + span <= src_addr ||
                                src_addr + span <= dst_addr);
                }

                if (__builtin_expect(ok, 1)) {
                    unsigned int d = dst_addr, s = src_addr, remain = span;
                    unsigned int fill_phase = 0;
                    while (remain) {
                        unsigned int chunk = remain;
                        unsigned int drem = 0x8000u - (d & 0x7FFFu);
                        if (chunk > drem)
                            chunk = drem;
                        if (extra == 0) {
                            unsigned int srem = 0x8000u - (s & 0x7FFFu);
                            if (chunk > srem)
                                chunk = srem;
                        }
                        mem_cache_invalidate(d, chunk);
                        unsigned char *dp = g_page[d >> 15] + (d & MEMORY_BLOCK_MASK);
                        if (extra == 1) {
                            if (i_w) {
                                uint8_t lo = regs8[REG_AL], hi = regs8[REG_AH];
                                unsigned int ph = fill_phase;
                                for (unsigned int k = 0; k < chunk; k++) {
                                    dp[k] = (ph & 1u) ? hi : lo;
                                    ph ^= 1u;
                                }
                                fill_phase = ph;
                            } else {
                                memset(dp, regs8[REG_AL], chunk);
                            }
                        } else {
                            unsigned char *sp = g_page[s >> 15] + (s & MEMORY_BLOCK_MASK);
                            memcpy(dp, sp, chunk);
                            s += chunk;
                        }
                        d += chunk;
                        remain -= chunk;
                    }
                    if (extra == 1) {
                        regs16[REG_DI] = (unsigned short)(regs16[REG_DI] + span);
                    } else {
                        regs16[REG_SI] = (unsigned short)(regs16[REG_SI] + span);
                        regs16[REG_DI] = (unsigned short)(regs16[REG_DI] + span);
                    }
                    if (dst_addr >= 0xA0000u && dst_addr < 0xC0000u) {
                        g_video_write_seq++;
                        g_video_write_bytes += span;
                        emu_video_note_write_range(dst_addr, span);
                    }
                    regs16[REG_CX] = 0;
                    break;
                }
            }

            for (; scratch_uint; scratch_uint--) {
                unsigned int dst_addr, src_addr;
                if (extra < 2)
                    dst_addr = SEGREG(REG_ES, REG_DI, );
                else
                    dst_addr = REG_ADDR_FLAG;
                if (extra & 1)
                    src_addr = REG_ADDR_FLAG;
                else
                    src_addr = SEGREG(seg, REG_SI, );

                if (i_w) {
                    WRITE_OP16(dst_addr, READ_OP16(src_addr));
                } else {
                    WRITE_OP8(dst_addr, READ_OP8(src_addr));
                }

                // Increment SI/DI based on instruction variant:
                //   MOVS (extra=0): increment both SI and DI  -> !(0&1)=1, !(0&2)=1
                //   STOS (extra=1): increment DI only        -> !(1&1)=0, !(1&2)=1
                //   LODS (extra=2): increment SI only        -> !(2&1)=1, !(2&2)=0
                if (!(extra & 1)) INDEX_INC(REG_SI);
                if (!(extra & 2)) INDEX_INC(REG_DI);
            }

            if (rep_override_en)
                regs16[REG_CX] = 0;
        }

        // OPCODE 18: CMPSx|SCASx
        OPCODE 18: {
            unsigned short seg = seg_override_en ? seg_override : REG_DS;
            scratch_uint = rep_override_en ? regs16[REG_CX] : 1;

            if (scratch_uint) {
                const unsigned int seg_base = g_ccm.segb[seg];
                const unsigned int es_base = g_ccm.segb[REG_ES];
                for (; scratch_uint; ) {
                    unsigned int src_addr = extra ? 0 : seg_base + regs16[REG_SI];
                    unsigned int dst_addr = es_base + regs16[REG_DI];

                    // String sources/destinations are always memory (or AX/AL
                    // for SCAS), so skip the generic register-address test.
                    if (i_w) {
                        op_dest = extra ? (unsigned int)regs16[REG_AX]
                                        : (unsigned int)mem_read16_fast(src_addr);
                        op_source = (unsigned int)mem_read16_fast(dst_addr);
                        op_result = (unsigned short)(op_dest - op_source);
                    } else {
                        op_dest = extra ? (unsigned int)regs8[REG_AL]
                                        : (unsigned int)mem_read8_fast(src_addr);
                        op_source = (unsigned int)mem_read8_fast(dst_addr);
                        op_result = (unsigned char)(op_dest - op_source);
                    }

                    if (!extra) INDEX_INC(REG_SI);
                    INDEX_INC(REG_DI);

                    if (rep_override_en && !(--regs16[REG_CX] && ((!op_result) == rep_mode)))
                        scratch_uint = 0;
                    else if (!rep_override_en)
                        scratch_uint--;
                }

                g_decode = (g_decode & 0x00FFFFFFu) |
                           ((uint32_t)(FLAGS_UPDATE_SZP | FLAGS_UPDATE_AO_ARITH) << 24);
                set_CF(op_result > op_dest);
            }
        }

        // OPCODE 19: RET|RETF|IRET
        OPCODE 19: {
            unsigned int ss_base19 = g_ccm.segb[REG_SS];
            i_d = i_w;
            reg_ip = mem_read16_fast(ss_base19 + regs16[REG_SP]);
            regs16[REG_SP] += 2;

            if (extra) {
                seg_set(REG_CS, mem_read16_fast(ss_base19 + regs16[REG_SP]));
                regs16[REG_SP] += 2;
            }

            if (extra & 2) {
                make_flags();
                scratch_uint = mem_read16_fast(ss_base19 + regs16[REG_SP]);
                regs16[REG_SP] += 2;
                set_flags(scratch_uint);
            } else if (!i_d) {
                regs16[REG_SP] += i_data0;
            }
        }

        // OPCODE 20: MOV r/m, immed
        OPCODE 20: {
            if (i_w)
                WRITE_OP16(op_from_addr, (unsigned short)i_data2);
            else
                WRITE_OP8(op_from_addr, (unsigned char)i_data2);
        }

        // OPCODE 21: IN AL/AX, DX/imm8
        // Original: R_M_OP(regs8[REG_AL], =, io_ports[scratch_uint])
        // R_M_OP sets op_dest/op_result/op_source AND writes back to dest
        OPCODE 21: {
            scratch_uint = extra ? regs16[REG_DX] : (unsigned char)i_data0;

            if (scratch_uint == 0x3D5 && (io_read8(0x3D4) >> 1 == 7)) {
                // Original: CAST(short)mem[0x4AD] - signed 16-bit arithmetic
                int cursor16 = (int)(short)mem_read16_fast(0x4AD);
                int cursor = (int)mem_read8_fast(0x49E) * 80 + (int)mem_read8_fast(0x49D) + cursor16;
                unsigned char val = (unsigned char)((cursor & (io_read8(0x3D4) & 1 ? 0xFF : 0xFF00))
                                   >> (io_read8(0x3D4) & 1 ? 0 : 8));
                io_write8(0x3D5, val);
            }

            // Match original R_M_OP behavior: set op_dest/op_result/op_source AND write to register
            if (i_w) {
                unsigned short port_val = io_read16(scratch_uint);
                op_source = port_val;
                op_dest = regs16[REG_AX];
                op_result = port_val;
                regs16[REG_AX] = port_val;
            } else {
                unsigned char port_val = io_read8(scratch_uint);
                op_source = port_val;
                op_dest = regs8[REG_AL];
                op_result = port_val;
                regs8[REG_AL] = port_val;
            }
        }

        // OPCODE 22: OUT DX/imm8, AL/AX
        // Original: R_M_OP(io_ports[scratch_uint], =, regs8[REG_AL])
        // R_M_OP sets op_dest/op_result/op_source AND writes back to dest
        // NO_GRAPHICS mode: OUT 0x43 does NOT reset io_hi_lo (inside #ifndef NO_GRAPHICS)
        OPCODE 22: {
            scratch_uint = extra ? regs16[REG_DX] : (unsigned char)i_data0;

            // Match original R_M_OP behavior: set op_dest/op_result/op_source AND write to port
            if (i_w) {
                op_source = regs16[REG_AX];
                op_dest = io_raw_read16(scratch_uint);
                op_result = regs16[REG_AX];
                io_write16(scratch_uint, regs16[REG_AX]);
            } else {
                op_source = regs8[REG_AL];
                op_dest = io_raw_read8(scratch_uint);
                op_result = regs8[REG_AL];
                io_write8(scratch_uint, regs8[REG_AL]);
            }

            // Port 0x61: Speaker control - reset hi/lo byte order
            if (scratch_uint == 0x61) {
                io_hi_lo = 0;
            }

            // Port 0x40/0x42: PIT channel 0/2 rate programming
            // io_ports[0x43] & 6 checks if channel 0 or 2 is in lo/hi byte mode
            // io_hi_lo toggles between 0 (lo byte) and 1 (hi byte) on each write
            if ((scratch_uint == 0x40 || scratch_uint == 0x42) &&
                (io_read8(0x43) & 6)) {
                mem_write8(0x469 + scratch_uint - (io_hi_lo ^= 1), regs8[REG_AL]);
            }

            // Port 0x3D5: CRT video RAM start offset (when CRTC register 12 or 13)
            if (scratch_uint == 0x3D5 && (io_read8(0x3D4) >> 1 == 6)) {
                unsigned char reg_3d4 = io_read8(0x3D4);
                mem_write8_fast(0x4AD + !(reg_3d4 & 1), regs8[REG_AL]);
            }

            // Port 0x3D5: CRT cursor position (when CRTC register 14 or 15)
            // Original uses CAST(short)mem[0x4AD] - signed 16-bit arithmetic
            if (scratch_uint == 0x3D5 && (io_read8(0x3D4) >> 1 == 7)) {
                unsigned char reg_3d4 = io_read8(0x3D4);
                int cursor16 = (int)(short)mem_read16_fast(0x4AD);
                int pos = (int)mem_read8_fast(0x49E) * 80 + (int)mem_read8_fast(0x49D) + cursor16;
                pos = (pos & (reg_3d4 & 1 ? 0xFF00 : 0xFF)) +
                      ((int)regs8[REG_AL] << (reg_3d4 & 1 ? 0 : 8));
                pos -= cursor16;
                mem_write8_fast(0x49D, (unsigned char)((unsigned int)pos % 80));
                mem_write8_fast(0x49E, (unsigned char)((unsigned int)pos / 80));
            }
        }

        // OPCODE 23: REPxx
        OPCODE 23: {
            rep_override_en = 2;
            rep_mode = i_w;
            if (seg_override_en) seg_override_en++;
        }

        // OPCODE 25: PUSH reg
        OPCODE 25: {
            regs16[REG_SP] -= 2;
            mem_write16_fast(SEGREG(REG_SS, REG_SP, ), regs16[extra]);
        }

        // OPCODE 26: POP reg
        OPCODE 26: {
            if (extra == REG_SS)
                g_intr_shadow = 2;      // POP SS: one-instruction shadow
            seg_set(extra, mem_read16_fast(SEGREG(REG_SS, REG_SP, )));
            regs16[REG_SP] += 2;
        }

        // OPCODE 27: xS: Segment override prefix
        OPCODE 27: {
            seg_override_en = 2;
            seg_override = extra;
            g_ccm.segovr_base = g_ccm.segb[extra & 15u];
            if (rep_override_en) rep_override_en++;
        }

        // OPCODE 28: DAA/DAS
        OPCODE 28: {
            i_w = 0;
            scratch2_uint = regs8[REG_AL];

            if (extra) {
                if (((regs8[REG_AL] & 0x0F) > 9) || (g_flags & XF_AF)) {
                    op_result = (unsigned char)(regs8[REG_AL] - 6);
                    set_CF((g_flags & XF_CF) ||
                           (op_result >= (unsigned char)scratch2_uint));
                    set_AF(1);
                    regs8[REG_AL] = (unsigned char)op_result;
                } else {
                    set_AF(0);
                }
                if ((scratch2_uint > 0x99) || (g_flags & XF_CF)) {
                    op_result = (unsigned char)(regs8[REG_AL] - 0x60);
                    set_CF(1);
                    regs8[REG_AL] = (unsigned char)op_result;
                }
            } else {
                if (((regs8[REG_AL] & 0x0F) > 9) || (g_flags & XF_AF)) {
                    op_result = (unsigned char)(regs8[REG_AL] + 6);
                    set_CF((g_flags & XF_CF) ||
                           (op_result < (unsigned char)scratch2_uint));
                    set_AF(1);
                    regs8[REG_AL] = (unsigned char)op_result;
                } else {
                    set_AF(0);
                }
                if (((regs8[REG_AL] & 0xF0) > 0x90) || (g_flags & XF_CF)) {
                    op_result = (unsigned char)(regs8[REG_AL] + 0x60);
                    set_CF(1);
                    regs8[REG_AL] = (unsigned char)op_result;
                }
            }
        }

        // OPCODE 29: AAA/AAS
        OPCODE 29: {
            op_result = AAA_AAS(extra - 1);
        }

        // OPCODE 30: CBW
        OPCODE 30: {
            regs8[REG_AH] = -SIGN_OF(regs8[REG_AL]);
        }

        // OPCODE 31: CWD
        OPCODE 31: {
            regs16[REG_DX] = -SIGN_OF(regs16[REG_AX]);
        }

        // OPCODE 32: CALL FAR imm16:imm16
        OPCODE 32: {
            unsigned int ss_base32 = g_ccm.segb[REG_SS];
            regs16[REG_SP] -= 2;
            mem_write16_fast(ss_base32 + regs16[REG_SP], regs16[REG_CS]);
            regs16[REG_SP] -= 2;
            mem_write16_fast(ss_base32 + regs16[REG_SP], reg_ip + 5);
            seg_set(REG_CS, i_data2);
            reg_ip = i_data0;
        }

        // OPCODE 33: PUSHF
        OPCODE 33: {
            make_flags();
            regs16[REG_SP] -= 2;
            mem_write16_fast(SEGREG(REG_SS, REG_SP, ), (unsigned short)scratch_uint);
        }

        // OPCODE 34: POPF
        // OPCODE 34: POPF
        OPCODE 34: {
            scratch_uint = mem_read16_fast(SEGREG(REG_SS, REG_SP, ));
            regs16[REG_SP] += 2;
            set_flags(scratch_uint);
            // 80186+: POPF that enables interrupts has the one-instruction
            // interrupt shadow, like STI.
            if (g_flags & XF_IF)
                g_intr_shadow = 2;
        }

        // OPCODE 35: SAHF
        OPCODE 35: {
            make_flags();
            set_flags((scratch_uint & 0xFF00) + regs8[REG_AH]);
        }

        // OPCODE 36: LAHF
        OPCODE 36: {
            make_flags();
            regs8[REG_AH] = (unsigned char)scratch_uint;
        }

        // OPCODE 37: LES|LDS reg, r/m
        OPCODE 37: {
            i_w = 1;
            i_d = 1;
            DECODE_RM_REG;
            WRITE_OP16(op_to_addr, READ_OP16(op_from_addr));
            WRITE_OP16(REG_ADDR_FLAG + extra, mem_read16_fast(rm_addr + 2));
        }

        // OPCODE 38: INT 3
        OPCODE 38: {
            ++reg_ip;
            pc_interrupt(3);
        }

        // OPCODE 39: INT imm8
        OPCODE 39: {
            reg_ip += 2;
            pc_interrupt(i_data0);
        }

        // OPCODE 40: INTO
        OPCODE 40: {
            ++reg_ip;
            if (g_flags & XF_OF)
                pc_interrupt(4);
        }

        // OPCODE 41: AAM
        OPCODE 41: {
            if (i_data0 &= 0xFF) {
                regs8[REG_AH] = regs8[REG_AL] / i_data0;
                op_result = regs8[REG_AL] %= i_data0;
                regs8[REG_AL] = op_result;
            } else {
                pc_interrupt(0);
            }
        }

        // OPCODE 42: AAD
        OPCODE 42: {
            i_w = 0;
            op_result = 0xFF & (regs8[REG_AL] + i_data0 * regs8[REG_AH]);
            regs16[REG_AX] = (unsigned short)op_result;
        }

        // OPCODE 43: SALC
        OPCODE 43: {
            regs8[REG_AL] = (g_flags & XF_CF) ? 0xFF : 0x00;
        }

        // OPCODE 44: XLAT
        OPCODE 44: {
            unsigned int xlat_addr = SEGREG(seg_override_en ? seg_override : REG_DS, REG_BX, regs8[REG_AL] +);
            regs8[REG_AL] = mem_read8_fast(xlat_addr);
        }

        // OPCODE 45: CMC
        OPCODE 45: {
            g_flags ^= XF_CF;
        }

        // OPCODE 46: CLC|STC|CLI|STI|CLD|STD
        OPCODE 46: {
            unsigned int fo = extra >> 1;
            unsigned int fm = (fo == FLAG_CF) ? XF_CF :
                              (fo == FLAG_IF) ? XF_IF : XF_DF;
            if (extra & 1)
                g_flags |= fm;
            else
                g_flags &= ~fm;
            // STI: interrupts are not recognized until after the instruction
            // that follows (one-instruction shadow).
            if (raw_opcode_id == 0xFB)
                g_intr_shadow = 2;
        }

        // OPCODE 47: TEST AL/AX, immed
        OPCODE 47: {
            if (i_w) {
                op_dest = regs16[REG_AX];
                op_source = i_data0;
                op_result = (unsigned short)(op_dest & op_source);
            } else {
                op_dest = regs8[REG_AL];
                op_source = (unsigned char)i_data0;
                op_result = (unsigned char)(op_dest & op_source);
            }
        }

        // OPCODE 48: Emulator-specific 0F xx opcodes
        OPCODE 48: {
            switch ((signed char)i_data0) {

                // PUTCHAR_AL
                OPCODE_CHAIN 0: {
                    plat_putchar(regs8[REG_AL]);
                }

                // GET_RTC
                OPCODE 1: {
                    struct tm rtc_buf;
                    unsigned int rtc_addr = SEGREG(REG_ES, REG_BX, );
                    plat_get_rtc(&rtc_buf);
                    mem_block_write(rtc_addr, (const unsigned char *)&rtc_buf, sizeof(struct tm));
                    // tm_msec (offset 36) drives the BIOS 18.2 Hz tick scaling.
                    mem_write16(rtc_addr + 36, (unsigned short)(millis() % 1000));
                }

                // XMS host-call (0F 04) removed with HMA; keep it a no-op.
                OPCODE 4: { }

                // INT 33h host stub (F000:C010: 0F 05; IRET).
                OPCODE 5: {
                    emu_mouse_int33();
                }

                // DISK_READ / DISK_WRITE
                // Uses chunked I/O with mem_block_write/mem_block_read to transfer
                // data directly between disk and paged memory, no large buffer needed.
                OPCODE 2:
                OPCODE_CHAIN 3: {
                    unsigned char drive = regs8[REG_DL];
                    if (drive < 3) {
                        unsigned int offset = ((unsigned int)regs16[REG_SI] << 16 | regs16[REG_BP]) << 9;
                        unsigned int mem_addr = SEGREG(REG_ES, REG_BX, );
                        unsigned int count = regs16[REG_AX];

                        if (plat_disk_seek(drive, offset) == 0) {
                            // A transfer that sits inside one linear backing
                            // store goes straight between the card and guest
                            // RAM. This lets FATFS issue multi-sector reads
                            // (one CMD18 for the whole run) and skips the
                            // 512-byte bounce buffer.
                            const int direct = count >= 512 &&
                                ((mem_addr + count <= 0x8000u) ||
                                 (mem_addr >= 0x8000u &&
                                  mem_addr + count <= 0xA0000u));

                            if ((char)i_data0 == 3) {
                                // DISK_WRITE: read from paged memory in chunks, write to disk
                                unsigned int total = 0;
                                if (direct) {
                                    int bytes = plat_disk_write(drive, mem_ptr(mem_addr), count);
                                    if (bytes > 0)
                                        total = (unsigned int)bytes;
                                }
                                while (total < count) {
                                    unsigned int chunk = count - total;
                                    if (chunk > sizeof(disk_chunk)) chunk = sizeof(disk_chunk);
                                    mem_block_read(mem_addr + total, disk_chunk, chunk);
                                    int bytes = plat_disk_write(drive, disk_chunk, chunk);
                                    if (bytes <= 0) break;
                                    total += (unsigned int)bytes;
                                }
                                regs8[REG_AL] = (total > 0) ? (unsigned char)total : 0;
                            } else {
                                // DISK_READ: read from disk in chunks, write to paged memory
                                unsigned int total = 0;
                                if (direct) {
                                    // Drop hot-code copies first: the card
                                    // fills the canonical backing store.
                                    mem_cache_invalidate(mem_addr, count);
                                    int bytes = plat_disk_read(drive, mem_ptr(mem_addr), count);
                                    if (bytes > 0)
                                        total = (unsigned int)bytes;
                                }
                                while (total < count) {
                                    unsigned int chunk = count - total;
                                    if (chunk > sizeof(disk_chunk)) chunk = sizeof(disk_chunk);
                                    int bytes = plat_disk_read(drive, disk_chunk, chunk);
                                    if (bytes <= 0) break;
                                    mem_block_write(mem_addr + total, disk_chunk, (unsigned int)bytes);
                                    total += (unsigned int)bytes;
                                }
                                regs8[REG_AL] = (total > 0) ? (unsigned char)total : 0;
                            }
                        } else {
                            regs8[REG_AL] = 0;
                        }
                        if (drive == 1)
                            emu_int_set_floppy_change(0);
                    } else {
                        regs8[REG_AL] = 0;
                    }
                }
            } // switch(i_data0)
        }

        // OPCODE 49: ENTER imm16, imm8 (80186)
        OPCODE 49: {
            unsigned int ssb = g_ccm.segb[REG_SS];
            unsigned int level = (unsigned char)(i_data1 >> 8) & 0x1F;
            unsigned short frame_size = (unsigned short)i_data0;
            unsigned short frame;

            regs16[REG_SP] -= 2;
            mem_write16_fast(ssb + regs16[REG_SP], regs16[REG_BP]);
            frame = regs16[REG_SP];
            if (level) {
                for (unsigned int i = 1; i < level; i++) {
                    regs16[REG_BP] -= 2;
                    regs16[REG_SP] -= 2;
                    mem_write16_fast(ssb + regs16[REG_SP],
                                     mem_read16_fast(ssb + regs16[REG_BP]));
                }
                regs16[REG_SP] -= 2;
                mem_write16_fast(ssb + regs16[REG_SP], frame);
            }
            regs16[REG_BP] = frame;
            regs16[REG_SP] = (unsigned short)(frame - frame_size);
        }

        // OPCODE 50: LEAVE (80186)
        OPCODE 50: {
            unsigned int ssb = g_ccm.segb[REG_SS];
            regs16[REG_SP] = regs16[REG_BP];
            regs16[REG_BP] = mem_read16_fast(ssb + regs16[REG_SP]);
            regs16[REG_SP] += 2;
        }

        // OPCODE 51: PUSHA (80186)
        OPCODE 51: {
            static const unsigned char order[8] = {
                REG_AX, REG_CX, REG_DX, REG_BX, REG_SP, REG_BP, REG_SI, REG_DI
            };
            unsigned int ssb = g_ccm.segb[REG_SS];
            unsigned short sp0 = regs16[REG_SP];
            for (int i = 0; i < 8; i++) {
                regs16[REG_SP] -= 2;
                mem_write16_fast(ssb + regs16[REG_SP],
                                 (i == 4) ? sp0 : regs16[order[i]]);
            }
        }

        // OPCODE 52: 80186 BOUND (62h) and INSx/OUTSx (6Ch-6Fh); the
        // 66h/67h prefixes mapped here stay no-ops. BOUND needs the same
        // manual ModR/M decode as IMUL because the BIOS table gives this id
        // no ModR/M fields. INSx/OUTSx are real 186 instructions and
        // 186-compiled guest code uses them to move index/data register
        // pairs, so they must not be no-ops.
        OPCODE 52: {
            if (raw_opcode_id == 0x62) {
                unsigned int modrm = mem_read8_fast(cs_ip + 1);
                unsigned int mod = (modrm >> 6) & 3;
                unsigned int rm = modrm & 7;
                unsigned int reg = (modrm >> 3) & 7;
                unsigned int disp_len = (mod == 1) ? 1u :
                                        ((mod == 2) || (mod == 0 && rm == 6)) ? 2u : 0u;
                if (mod != 3) {
                    uint32_t rmi = g_rm_info[!mod][rm];
                    unsigned int disp = 0;
                    if (disp_len == 1)
                        disp = (unsigned int)(signed char)mem_read8_fast(cs_ip + 2);
                    else if (disp_len == 2)
                        disp = mem_read16_fast(cs_ip + 2);
                    unsigned int off = (unsigned short)
                        ((unsigned int)regs16[(unsigned char)(rmi >> 8)]
                         + (unsigned char)(rmi >> 16) * disp);
                    unsigned int seg = seg_override_en ? seg_override
                                                       : (unsigned char)(rmi >> 24);
                    unsigned int ea = g_ccm.segb[seg] + off
                                    + (unsigned int)regs16[(unsigned char)rmi];
                    int idx = (int)(short)regs16[reg];
                    int lo = (int)(short)mem_read16_fast(ea);
                    int hi = (int)(short)mem_read16_fast(ea + 2);
                    if (idx < lo || idx > hi) {
                        // Return address must point past the whole instruction.
                        reg_ip += 2 + disp_len;
                        pc_interrupt(5);
                        break;
                    }
                }
                i_mod = mod;
                i_rm = rm;
                i_reg = reg;
                SET_MOD_SIZE(1);
                reg_ip++;           // length table omits the ModR/M byte
            } else if (raw_opcode_id >= 0x6C && raw_opcode_id <= 0x6F) {
                // INSB/INSW (6Ch/6Dh) and OUTSB/OUTSW (6Eh/6Fh). The BIOS
                // table maps all four to this id, so decode byte/word and
                // INS/OUTS from the opcode itself.
                unsigned int port = (unsigned int)regs16[REG_DX];
                unsigned int step = (unsigned int)i_w + 1;
                int back = (g_flags & XF_DF) ? 1 : 0;
                unsigned int count = rep_override_en ? regs16[REG_CX] : 1;
                int is_in = (raw_opcode_id <= 0x6D);
                unsigned int seg = is_in ? REG_ES
                                         : (seg_override_en ? seg_override
                                                            : REG_DS);
                unsigned int idx = is_in ? regs16[REG_DI] : regs16[REG_SI];

                for (unsigned int n = 0; n < count; n++) {
                    unsigned int ea = g_ccm.segb[seg] + idx;
                    if (is_in) {
                        if (i_w) {
                            mem_write16_fast(ea,
                                (unsigned short)io_read16(port));
                        } else {
                            mem_write8_fast(ea, io_read8(port));
                        }
                    } else {
                        if (i_w) {
                            io_write16(port,
                                (unsigned short)mem_read16_fast(ea));
                        } else {
                            io_write8(port,
                                (unsigned char)mem_read8_fast(ea));
                        }
                    }
                    idx = (unsigned short)(back ? idx - step : idx + step);
                }
                if (is_in)
                    regs16[REG_DI] = (unsigned short)idx;
                else
                    regs16[REG_SI] = (unsigned short)idx;
                if (rep_override_en)
                    regs16[REG_CX] = 0;
            }
        }

        // OPCODE 54: POPA (80186)
        OPCODE 54: {
            static const unsigned char order[8] = {
                REG_DI, REG_SI, REG_BP, REG_SP, REG_BX, REG_DX, REG_CX, REG_AX
            };
            unsigned int ssb = g_ccm.segb[REG_SS];
            for (int i = 0; i < 8; i++) {
                unsigned short v = mem_read16_fast(ssb + regs16[REG_SP]);
                regs16[REG_SP] += 2;
                if (order[i] != REG_SP)
                    regs16[order[i]] = v;
            }
        }

        // OPCODE 55: PUSH imm16 (68h) / PUSH imm8 (6Ah) / IMUL imm (69h/6Bh)
        // BIOS 1.61 maps 68h..6Bh to this id. FreeCOM's XMS_Swap uses
        // "push WORD imm16", and 286-era drivers (Windows 3.0 EGA) use
        // "imul r16, r/m16, imm16/imm8", so both forms are implemented.
        OPCODE 55: {
            if (raw_opcode_id == 0x68) {
                i_w = 1;            // 3-byte encoding, imm16 already in i_data0
                regs16[REG_SP] -= 2;
                mem_write16_fast(SEGREG(REG_SS, REG_SP, ), (unsigned short)i_data0);
            } else if (raw_opcode_id == 0x6A) {
                i_w = 0;            // 2-byte encoding, sign-extended imm8
                regs16[REG_SP] -= 2;
                mem_write16_fast(SEGREG(REG_SS, REG_SP, ),
                                 (unsigned short)(int)(signed char)mem_read8_fast(cs_ip + 1));
            } else if (raw_opcode_id == 0x69 || raw_opcode_id == 0x6B) {
                // The BIOS table maps these to the PUSH-immediate id with no
                // ModR/M decode, so decode the ModR/M and displacement here.
                unsigned int modrm = mem_read8_fast(cs_ip + 1);
                unsigned int mod = (modrm >> 6) & 3;
                unsigned int rm = modrm & 7;
                unsigned int reg = (modrm >> 3) & 7;
                unsigned int disp_len = (mod == 1) ? 1u :
                                        ((mod == 2) || (mod == 0 && rm == 6)) ? 2u : 0u;
                unsigned int imm_addr = cs_ip + 2 + disp_len;
                int32_t imm = (raw_opcode_id == 0x69)
                    ? (int32_t)(int16_t)mem_read16_fast(imm_addr)
                    : (int32_t)(int8_t)mem_read8_fast(imm_addr);
                unsigned int src_addr;

                i_w = 1;
                if (mod == 3) {
                    src_addr = GET_REG_ADDR(rm);
                } else {
                    uint32_t rmi = g_rm_info[!mod][rm];
                    unsigned int disp = 0;
                    if (disp_len == 1)
                        disp = (unsigned int)(signed char)mem_read8_fast(cs_ip + 2);
                    else if (disp_len == 2)
                        disp = mem_read16_fast(cs_ip + 2);
                    unsigned int off = (unsigned short)
                        ((unsigned int)regs16[(unsigned char)(rmi >> 8)]
                         + (unsigned char)(rmi >> 16) * disp);
                    unsigned int seg = seg_override_en ? seg_override
                                                       : (unsigned char)(rmi >> 24);
                    src_addr = g_ccm.segb[seg] + off
                             + (unsigned int)regs16[(unsigned char)rmi];
                }

                unsigned int src = READ_OP16(src_addr);
                int32_t prod = (int32_t)(int16_t)src * imm;
                int overflow = (prod != (int32_t)(int16_t)prod);
                regs16[reg] = (unsigned short)prod;
                op_dest = src;
                op_result = (unsigned short)prod;
                set_CF(overflow);
                set_OF(overflow);
                // Re-enable ModR/M length accounting for post_insn.
                i_mod = mod;
                i_rm = rm;
                i_reg = reg;
                SET_MOD_SIZE(1);
                if (raw_opcode_id == 0x69)
                    reg_ip++;       // length table counts imm8, 69h has imm16
            }
        }

        } // switch(xlat_opcode_id)

        // === Post-instruction: Update IP ===
        // Handlers may have rewritten raw_opcode_id via set_opcode(), so the
        // length must be looked up after the switch (same as the original
        // table lookups).
        op_len_info = g_op_len[raw_opcode_id];
        reg_ip += (op_len_info & 0xFF) + ((op_len_info >> 8) * (i_w + 1));
        if (i_mod_size)
            reg_ip += i_mod_size *
                      (i_mod * (i_mod != 3) + ((!i_mod && i_rm == 6) << 1));

        // === Flag Updates ===
        if (set_flags_type & FLAGS_UPDATE_SZP) {
            uint32_t f = g_flags;
            uint32_t res = op_result;
            uint32_t smask = 1u << (TOP_BIT - 1);
            f &= ~(XF_SF | XF_ZF | XF_PF);
            if (res & smask)
                f |= XF_SF;
            if (!res)
                f |= XF_ZF;
            if (g_parity[(uint8_t)res])
                f |= XF_PF;

            if (set_flags_type & FLAGS_UPDATE_AO_ARITH) {
                uint32_t x = op_source ^ op_dest ^ res;
                f &= ~(XF_AF | XF_OF);
                if (x & 0x10)
                    f |= XF_AF;
                if (res != (int)op_dest) {
                    uint32_t of = ((f & XF_CF) ? 1u : 0u) ^
                                  ((x >> (TOP_BIT - 1)) & 1u);
                    if (of)
                        f |= XF_OF;
                }
            }
            if (set_flags_type & FLAGS_UPDATE_OC_LOGIC)
                f &= ~(XF_CF | XF_OF);
            g_flags = f;
        }    return 0u;
}

// Decode a ModR/M operand for the specialized fast handlers. Declares
// modrm/md/rm/rg/dl/ea in the enclosing block; p points at the opcode byte.
#define FAST_RM_DECODE() \
    unsigned int modrm = p[1]; \
    unsigned int md = modrm >> 6; \
    unsigned int rm = modrm & 7u; \
    unsigned int rg = (modrm >> 3) & 7u; \
    unsigned int dl = 0; \
    unsigned int ea = 0; \
    if (md < 3u) { \
        int disp; \
        if (md == 1u) { \
            dl = 1; \
            disp = (signed char)p[2]; \
        } else if (md == 2u) { \
            dl = 2; \
            disp = (short)(p[2] | (p[3] << 8)); \
        } else if (rm == 6u) { \
            dl = 2; \
            disp = (short)(p[2] | (p[3] << 8)); \
        } else { \
            disp = 0; \
        } \
        uint32_t rmi = g_rm_info[!md][rm]; \
        uint32_t base; \
        if (__builtin_expect(seg_override_en == 0, 1)) \
            base = g_ccm.segb[(unsigned char)(rmi >> 24)]; \
        else \
            base = g_ccm.segovr_base; \
        ea = base + \
             (unsigned short)(regs16[(unsigned char)(rmi >> 8)] + \
                 disp + regs16[(unsigned char)rmi]); \
    }

static inline __attribute__((always_inline))
uint32_t fast_shift_core(uint32_t val, unsigned int count, unsigned int rg,
                         unsigned int w, uint32_t *fp)
{
    uint32_t f = *fp;
    unsigned int bits = w ? 16u : 8u;
    uint32_t mask = w ? 0xFFFFu : 0xFFu;
    uint32_t msb = 1u << (bits - 1u);
    val &= mask;
    uint32_t res;
    if (rg < 4u) {
        // Fast handler only enters with count==1 for rotates.
        uint32_t cf_in = f & 1u;
        switch (rg) {
        case 0u: { // ROL
            res = ((val << 1) | (val >> (bits - 1u))) & mask;
            uint32_t cf = res & 1u;
            uint32_t of = ((res & msb) ? 1u : 0u) ^ cf;
            f = (f & ~(XF_CF | XF_OF)) | cf | (of << 11);
            break;
        }
        case 1u: { // ROR
            res = ((val >> 1) | ((val & 1u) << (bits - 1u))) & mask;
            uint32_t cf = (res & msb) ? 1u : 0u;
            uint32_t of = (((res << 1) & msb) ? 1u : 0u) ^ cf;
            f = (f & ~(XF_CF | XF_OF)) | cf | (of << 11);
            break;
        }
        case 2u: { // RCL
            res = ((val << 1) & mask) | cf_in;
            uint32_t cf = (val & msb) ? 1u : 0u;
            uint32_t of = ((res & msb) ? 1u : 0u) ^ cf;
            f = (f & ~(XF_CF | XF_OF)) | cf | (of << 11);
            break;
        }
        default: { // RCR
            res = (val >> 1) | (cf_in << (bits - 1u));
            uint32_t cf = val & 1u;
            uint32_t of = ((res & msb) ? 1u : 0u) ^
                          (((res << 1) & msb) ? 1u : 0u);
            f = (f & ~(XF_CF | XF_OF)) | cf | (of << 11);
            break;
        }
        }
        *fp = f;
        return res;
    }

    uint32_t cf = (val >> (count - 1u)) & 1u;
    if (rg == 4u) { // SHL
        res = (val << count) & mask;
        uint32_t cf2 = (val >> (bits - count)) & 1u;
        uint32_t of = ((res & msb) ? 1u : 0u) ^ cf2;
        f = (f & ~(XF_CF | XF_OF)) | cf2 | (of << 11);
    } else if (rg == 5u) { // SHR
        res = val >> count;
        f = (f & ~(XF_CF | XF_OF)) | cf |
            (((val & msb) ? 1u : 0u) << 11);
    } else if (rg == 7u) { // SAR
        int32_t sv = w ? (int16_t)val : (int8_t)val;
        res = (uint32_t)(sv >> count) & mask;
        f = (f & ~(XF_CF | XF_OF)) | cf;
    } else { // rg == 6 (undefined; match generic left-shift path)
        res = (val << count) & mask;
        f = (f & ~XF_CF) | cf;
    }
    f = fl_szp(f, res, msb);
    *fp = f;
    return res;
}

// Remember the start of the most recent control transfer so the OSD fault
// dialog can show where a jump to 0000:0000 or a runaway came from.
#define FAULT_SRC_UPDATE() do { \
    g_ccm.fault_cs = regs16[REG_CS]; \
    g_ccm.fault_ip = ip; \
} while (0)

static void cpu_service_events(int poll_due) __attribute__((noinline));
static __attribute__((noinline)) unsigned short cpu_ip_get(void)
{
    return reg_ip;
}
static __attribute__((noinline)) void cpu_ip_set(unsigned short v)
{
    reg_ip = v;
}
static __attribute__((noinline)) void cpu_insn_charge(unsigned int n)
{
    g_cpu_insn_count += n;
}

void cpu_run_slice(unsigned int max_instructions)
{
    if (!max_instructions)
        return;
    // Event countdown lives in a register for the whole slice and is written
    // back once; cpu_state_save()/load() still see the global. The slice
    // budget is accounted in whole event-poll chunks so the hot loop only has
    // one countdown decrement per instruction and no per-instruction budget
    // load/store.
    unsigned int evt = event_countdown;
    unsigned int chunk_size;
    volatile unsigned int left;
    unsigned short ip = cpu_ip_get();
    unsigned int poll_saved = 0;
    int chunk_is_poll;
    if (max_instructions < evt) {
        chunk_size = max_instructions;
        left = 0;
        poll_saved = evt - max_instructions;
        chunk_is_poll = 0;
    } else {
        chunk_size = evt;
        left = max_instructions - evt;
        chunk_is_poll = 1;
    }
    evt = chunk_size;
    uint32_t op_len_info = 0;
    // Cached 4 KB fetch base for the block in g_code_hint_blk. The block table
    // entry only changes on block switches, cache resets and invalidation of
    // the current block; those all reset g_code_hint_blk to -1.
    const uint8_t *fetch_base = 0;
    // Compare the wrapped physical address against the first valid byte.
    // MEMORY_SIZE disables linear fetch even at block offset zero.
    unsigned int fetch_start = MEMORY_SIZE, fetch_limit = 0;
    if (g_code_hint_blk != 0xFFFFFFFFu) {
        unsigned int cb0 = g_code_hint_blk;
        fetch_base = (const uint8_t *)(g_blk4k[cb0] & MEM_BLK_ADDR_MASK);
        if (cb0 < 0xA0u || cb0 >= 0xF0u) {
            unsigned int skip = (cb0 == 0u) ? 1u : (cb0 == 0xF0u ? 0x40u : 0u);
            fetch_start = (cb0 << 12) + skip;
            fetch_limit = MEMORY_BLOCK4K_MASK - 4u - skip;
        }
    }

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Woverride-init"
    static void *const fast_dispatch[256] = {
        [0 ... 255] = &&fetch_window,
        [0x00] = &&fast_alu_rm_00,
        [0x01] = &&fast_alu_rm_01,
        [0x02] = &&fast_alu_rm_02,
        [0x03] = &&fast_alu_rm_03,
        [0x08] = &&fast_alu_rm_08,
        [0x09] = &&fast_alu_rm_09,
        [0x0A] = &&fast_alu_rm_0a,
        [0x0B] = &&fast_alu_rm_0b,
        [0x10] = &&fast_alu_rm_10,
        [0x11] = &&fast_alu_rm_11,
        [0x12] = &&fast_alu_rm_12,
        [0x13] = &&fast_alu_rm_13,
        [0x18] = &&fast_alu_rm_18,
        [0x19] = &&fast_alu_rm_19,
        [0x1A] = &&fast_alu_rm_1a,
        [0x1B] = &&fast_alu_rm_1b,
        [0x20] = &&fast_alu_rm_20,
        [0x21] = &&fast_alu_rm_21,
        [0x22] = &&fast_alu_rm_22,
        [0x23] = &&fast_alu_rm_23,
        [0x28] = &&fast_alu_rm_28,
        [0x29] = &&fast_alu_rm_29,
        [0x2A] = &&fast_alu_rm_2a,
        [0x2B] = &&fast_alu_rm_2b,
        [0x30] = &&fast_alu_rm_30,
        [0x31] = &&fast_alu_rm_31,
        [0x32] = &&fast_alu_rm_32,
        [0x33] = &&fast_alu_rm_33,
        [0x38] = &&fast_alu_rm_38,
        [0x39] = &&fast_alu_rm_39,
        [0x3A] = &&fast_alu_rm_3a,
        [0x3B] = &&fast_alu_rm_3b,
        [0x04] = &&fast_alu_imm_04,
        [0x05] = &&fast_alu_imm_05,
        [0x0C] = &&fast_alu_imm_0c,
        [0x0D] = &&fast_alu_imm_0d,
        [0x14] = &&fast_alu_imm_14,
        [0x15] = &&fast_alu_imm_15,
        [0x1C] = &&fast_alu_imm_1c,
        [0x1D] = &&fast_alu_imm_1d,
        [0x24] = &&fast_alu_imm_24,
        [0x25] = &&fast_alu_imm_25,
        [0x2C] = &&fast_alu_imm_2c,
        [0x2D] = &&fast_alu_imm_2d,
        [0x34] = &&fast_alu_imm_34,
        [0x35] = &&fast_alu_imm_35,
        [0x3C] = &&fast_alu_imm_3c,
        [0x3D] = &&fast_alu_imm_3d,
        [0x06] = &&fast_push_es, [0x07] = &&fast_pop_es,
        [0x0E] = &&fast_push_cs,
        [0x16] = &&fast_push_ss, [0x17] = &&fast_pop_ss,
        [0x1E] = &&fast_push_ds, [0x1F] = &&fast_pop_ds,
        [0x26] = &&fast_seg_es, [0x2E] = &&fast_seg_cs,
        [0x36] = &&fast_seg_ss, [0x3E] = &&fast_seg_ds,
        [0x40 ... 0x4F] = &&fast_incdec_reg,
        [0x50] = &&fast_push_0, [0x51] = &&fast_push_1,
        [0x52] = &&fast_push_2, [0x53] = &&fast_push_3,
        [0x54] = &&fast_push_4, [0x55] = &&fast_push_5,
        [0x56] = &&fast_push_6, [0x57] = &&fast_push_7,
        [0x58] = &&fast_pop_0, [0x59] = &&fast_pop_1,
        [0x5A] = &&fast_pop_2, [0x5B] = &&fast_pop_3,
        [0x5C] = &&fast_pop_4, [0x5D] = &&fast_pop_5,
        [0x5E] = &&fast_pop_6, [0x5F] = &&fast_pop_7,
        [0x60] = &&fast_pusha, [0x61] = &&fast_popa,
        [0x63 ... 0x67] = &&fast_nop,
        [0x68] = &&fast_push_imm, [0x6A] = &&fast_push_imm,
        [0x69] = &&fast_imul_imm, [0x6B] = &&fast_imul_imm,
        [0x70] = &&fast_jcc_0, [0x71] = &&fast_jcc_1,
        [0x72] = &&fast_jcc_2, [0x73] = &&fast_jcc_3,
        [0x74] = &&fast_jcc_4, [0x75] = &&fast_jcc_5,
        [0x76] = &&fast_jcc_6, [0x77] = &&fast_jcc_7,
        [0x78] = &&fast_jcc_8, [0x79] = &&fast_jcc_9,
        [0x7A] = &&fast_jcc_a, [0x7B] = &&fast_jcc_b,
        [0x7C] = &&fast_jcc_c, [0x7D] = &&fast_jcc_d,
        [0x7E] = &&fast_jcc_e, [0x7F] = &&fast_jcc_f,
        [0x80 ... 0x83] = &&fast_group1,
        [0x84] = &&fast_test_84, [0x85] = &&fast_test_85,
        [0x88] = &&fast_mov_rm_88, [0x89] = &&fast_mov_rm_89,
        [0x8A] = &&fast_mov_rm_8a, [0x8B] = &&fast_mov_rm_8b,
        [0x8C] = &&fast_mov_sreg_8c, [0x8E] = &&fast_mov_sreg_8e,
        [0x8D] = &&fast_lea,
        [0x8F] = &&fast_pop_rm,
        [0x86] = &&fast_xchg_rm_86, [0x87] = &&fast_xchg_rm_87,
        [0x90 ... 0x97] = &&fast_xchg,
        [0x9A] = &&fast_call_far,
        [0x9B] = &&fast_nop,
        [0xC0] = &&fast_shift_imm_c0, [0xC1] = &&fast_shift_imm_c1,
        [0xC4] = &&fast_les_lds, [0xC5] = &&fast_les_lds,
        [0xC6] = &&fast_mov_imm_rm_c6, [0xC7] = &&fast_mov_imm_rm_c7,
        [0xC8] = &&fast_enter, [0xC9] = &&fast_leave,
        [0xD0] = &&fast_shift_d0, [0xD1] = &&fast_shift_d1,
        [0xD2] = &&fast_shift_d2, [0xD3] = &&fast_shift_d3,
        [0xD7] = &&fast_xlat,
        [0xF6] = &&fast_group3_f6, [0xF7] = &&fast_group3_f7,
        [0xFE] = &&fast_fe_ff_fe, [0xFF] = &&fast_fe_ff_ff,
        [0x98] = &&fast_cbw, [0x99] = &&fast_cwd,
        [0xCD] = &&fast_int_cd,
        [0x9C] = &&fast_pushf, [0x9D] = &&fast_popf,
        [0x9E] = &&fast_sahf, [0x9F] = &&fast_lahf,
        [0xA0 ... 0xA3] = &&fast_acc_mem,
        [0xA4] = &&fast_string, [0xA5] = &&fast_string,
        [0xAA] = &&fast_string, [0xAB] = &&fast_string,
        [0xAC] = &&fast_string, [0xAD] = &&fast_string,
        [0xA8] = &&fast_test_acc_a8, [0xA9] = &&fast_test_acc_a9,
        [0xB0] = &&fast_mov_imm_0,
        [0xB1] = &&fast_mov_imm_1,
        [0xB2] = &&fast_mov_imm_2,
        [0xB3] = &&fast_mov_imm_3,
        [0xB4] = &&fast_mov_imm_4,
        [0xB5] = &&fast_mov_imm_5,
        [0xB6] = &&fast_mov_imm_6,
        [0xB7] = &&fast_mov_imm_7,
        [0xB8] = &&fast_mov_imm_8,
        [0xB9] = &&fast_mov_imm_9,
        [0xBA] = &&fast_mov_imm_a,
        [0xBB] = &&fast_mov_imm_b,
        [0xBC] = &&fast_mov_imm_c,
        [0xBD] = &&fast_mov_imm_d,
        [0xBE] = &&fast_mov_imm_e,
        [0xBF] = &&fast_mov_imm_f,
        [0xC2] = &&fast_ret, [0xC3] = &&fast_ret,
        [0xCA] = &&fast_retf, [0xCB] = &&fast_retf,
        [0xCF] = &&fast_iret,
        [0xE0 ... 0xE3] = &&fast_loop,
        [0xE4 ... 0xE7] = &&fast_io,
        [0xEC ... 0xEF] = &&fast_io,
        [0xF0] = &&fast_nop,
        [0xE8] = &&fast_call_jmp, [0xE9] = &&fast_call_jmp,
        [0xEA] = &&fast_jmp_far,
        [0xEB] = &&fast_jmp_short,
        [0xF2] = &&fast_rep_prefix, [0xF3] = &&fast_rep_prefix,
        [0xF4] = &&fast_nop,
        [0xF5] = &&fast_cmc,
        [0xF8 ... 0xFD] = &&fast_flags,
    };

    // Dispatch table with the Thumb bit pre-set so the fetch loop can branch
    // with a single ldr pc instead of loading, ORing and bx-ing per instruction.
    static uint32_t fast_dispatch_odd[256];
    if (__builtin_expect(fast_dispatch_odd[0] == 0, 0)) {
        for (unsigned int i = 0; i < 256u; i++)
            fast_dispatch_odd[i] = (uint32_t)(uintptr_t)fast_dispatch[i] | 1u;
    }

    for (;;) {
        unsigned int i_data0, i_data1, i_data2;
        unsigned char i_d, i_reg4bit;
        // Operand decode state is per-instruction. Keeping it in the loop body
        // lets the compiler hold it in registers across the handler calls
        // instead of storing and reloading each field from SRAM.
        unsigned char i_rm, i_w, i_reg, i_mod;
        unsigned int rm_addr, op_to_addr, op_from_addr;
        uint32_t op_class;

        // Hot per-instruction state: prefix countdowns, pending event handling,
        // the IRQ0 return guard and an injected mouse callback. One word test
        // keeps the common all-zero case off the critical path.
        if (__builtin_expect(g_hot.all != 0, 0)) {
            if (g_host_state) {
                if (g_host_state & HOST_EVENT) {
                    cpu_ip_set(ip);
                    cpu_service_events(0);
                    ip = cpu_ip_get();
                }
                // Return from an injected guest callback (far call / IRET frame).
                if (g_host_state & HOST_MOUSE) {
                    if (regs16[REG_CS] == g_mouse_ret_cs && ip == g_mouse_ret_ip) {
                        cpu_ip_set(ip);
                        mouse_restore();
                        ip = cpu_ip_get();
                    } else if ((++g_mouse_call_guard & 0xFFF) == 0 &&
                               millis() - g_mouse_call_start > 2000) {
                        cpu_ip_set(ip);
                        mouse_restore();
                        ip = cpu_ip_get();
                    }
                }
                // IRQ0 handler finished once execution is back at the interrupted
                // instruction.
                if (g_host_state & HOST_IRQ0) {
                    if (regs16[REG_CS] == g_irq0_ret_cs && ip == g_irq0_ret_ip)
                        g_host_state &= (unsigned char)~HOST_IRQ0;
                }
            }
            if (seg_override_en) seg_override_en--;
            if (g_hot.w.hi) {
                if (rep_override_en) rep_override_en--;
                if (g_intr_shadow) g_intr_shadow--;
            }
        }

fast_fetch: ;
        // === Fetch and Decode ===
        // One window check catches both 4 KB block changes and the special
        // non-linear windows (0:0 park marker, video/ROM, F0 overlay). Only
        // a miss enters the block-promotion path.
        {
            unsigned int op;
            uint32_t oi;
            const unsigned int linear =
                (g_ccm.segb[REG_CS] + ip) & (MEMORY_SIZE - 1u);
            int fetch_slow = __builtin_expect(linear - fetch_start > fetch_limit, 0);

            if (fetch_slow) {
                unsigned int cs_ip = g_ccm.segb[REG_CS] + ip;
                if (cs_ip == 0) {
                    // Executing at 0:0 is the "guest stopped" marker (the real-mode
                    // zero page is the interrupt vector table). Report the jump source
                    // for the OSD CPU-fault dialog, then park the guest.
                    osd_report_fault(OSD_FAULT_JUMP0, g_ccm.fault_cs, g_ccm.fault_ip);
                    cpu_insn_charge(chunk_size - evt + 1);
                    break;
                }
                if (cs_ip >= 0xA0000u && cs_ip < 0xC0000u) {
                    // Fetching from the EGA/VGA window means the guest already
                    // jumped through a bad pointer. Report the transfer that entered
                    // video RAM (the useful FROM address) instead of the garbage
                    // bytes found there, and park the guest.
                    osd_report_fault(OSD_FAULT_RUNAWAY, g_ccm.fault_cs, g_ccm.fault_ip);
                    cpu_insn_charge(chunk_size - evt + 1);
                    break;
                }
                uint32_t cb = linear >> 12;
                if (cb != g_code_hint_blk) {
                    g_code_hint_blk = cb;
                    mem_cache_hint_code(cs_ip);
                    fetch_base = (const uint8_t *)(g_blk4k[cb] & MEM_BLK_ADDR_MASK);
                    if (cb >= 0xA0u && cb < 0xF0u) {
                        fetch_start = MEMORY_SIZE;
                        fetch_limit = 0;
                    } else {
                        unsigned int skip = (cb == 0u) ? 1u : (cb == 0xF0u ? 0x40u : 0u);
                        fetch_start = (cb << 12) + skip;
                        fetch_limit = MEMORY_BLOCK4K_MASK - 4u - skip;
                    }
                    fetch_slow = (linear - fetch_start > fetch_limit);
                }
            }

            if (__builtin_expect(!fetch_slow, 1)) {
                const uint8_t *p = fetch_base + (linear & MEMORY_BLOCK4K_MASK);
                uint32_t w;
                op = *p;
                // Direct ldr pc dispatch. The computed goto after it is never
                // reached at runtime; it exists so GCC keeps the computed-goto
                // CFG and register liveness for all fast handler labels.
                __asm__ volatile ("ldr pc, [%0, %1, lsl #2]"
                                  :: "r"(fast_dispatch_odd), "r"(op));
                goto *(void *)(uintptr_t)fast_dispatch_odd[op];

#define FAST_SEG_PREFIX(name, segreg) \
fast_seg_##name: \
                if (__builtin_expect(!trap_flag && evt > 1, 1)) { \
                    evt--; \
                    seg_override = (segreg); \
                    g_ccm.segovr_base = g_ccm.segb[(segreg)]; \
                    if (__builtin_expect(!g_host_state && !g_intr_shadow, 1)) { \
                        seg_override_en = 1; \
                        if (rep_override_en) rep_override_en = 1; \
                        ++ip; \
                        goto fast_fetch; \
                    } \
                    seg_override_en = 2; \
                    if (rep_override_en) rep_override_en++; \
                    ++ip; \
                    continue; \
                } \
                goto fetch_window;
FAST_SEG_PREFIX(es, REG_ES)
FAST_SEG_PREFIX(cs, REG_CS)
FAST_SEG_PREFIX(ss, REG_SS)
FAST_SEG_PREFIX(ds, REG_DS)

fast_incdec_reg: {
                    // INC/DEC do not change CF; overflow only happens at signed boundaries.
                    unsigned int dec = (op >> 3) & 1;
                    unsigned int d = regs16[op & 7];
                    uint32_t res = (uint16_t)(d + 1 - 2 * dec);
                    regs16[op & 7] = (unsigned short)res;
                    uint32_t f = fl_szp(g_flags, res, 0x8000u);
                    f &= ~(XF_AF | XF_OF);
                    if ((1u ^ d ^ res) & 0x10)
                        f |= XF_AF;
                    if (d + 1 - dec == 0x8000u)
                        f |= XF_OF;
                    g_flags = f;
                    ++ip;
                    goto finish_simple;
                }


#define FAST_PUSH_REG(name, reg) \
fast_push_##name: { \
                    unsigned short sp = (unsigned short)(regs16[REG_SP] - 2); \
                    regs16[REG_SP] = sp; \
                    unsigned int stk = g_ccm.segb[REG_SS] + sp; \
                    unsigned short v = regs16[reg]; \
                    if (__builtin_expect(stk < 0x8000u && !(stk & 1u), 1)) \
                        memcpy(g_hot_low + stk, &v, sizeof v); \
                    else \
                        stack_write16(stk, v); \
                    ip++; \
                    goto finish_simple; \
                }
#define FAST_POP_REG(name, reg) \
fast_pop_##name: { \
                    unsigned short sp = regs16[REG_SP]; \
                    unsigned int stk = g_ccm.segb[REG_SS] + sp; \
                    unsigned short v; \
                    if (__builtin_expect(stk < 0x8000u && !(stk & 1u), 1)) \
                        memcpy(&v, g_hot_low + stk, sizeof v); \
                    else \
                        v = stack_read16(stk); \
                    regs16[reg] = v; \
                    regs16[REG_SP] = (unsigned short)(sp + 2); \
                    ip++; \
                    goto finish_simple; \
                }
#define FAST_POP_SP(name) \
fast_pop_##name: { \
                    unsigned short sp = regs16[REG_SP]; \
                    unsigned int stk = g_ccm.segb[REG_SS] + sp; \
                    unsigned short v; \
                    if (__builtin_expect(stk < 0x8000u && !(stk & 1u), 1)) \
                        memcpy(&v, g_hot_low + stk, sizeof v); \
                    else \
                        v = stack_read16(stk); \
                    regs16[REG_SP] = v; \
                    ip++; \
                    goto finish_simple; \
                }
FAST_PUSH_REG(0, REG_AX)
FAST_PUSH_REG(1, REG_CX)
FAST_PUSH_REG(2, REG_DX)
FAST_PUSH_REG(3, REG_BX)
FAST_PUSH_REG(4, REG_SP)
FAST_PUSH_REG(5, REG_BP)
FAST_PUSH_REG(6, REG_SI)
FAST_PUSH_REG(7, REG_DI)
FAST_PUSH_REG(es, REG_ES)
FAST_PUSH_REG(cs, REG_CS)
FAST_PUSH_REG(ss, REG_SS)
FAST_PUSH_REG(ds, REG_DS)
FAST_POP_REG(0, REG_AX)
FAST_POP_REG(1, REG_CX)
FAST_POP_REG(2, REG_DX)
FAST_POP_REG(3, REG_BX)
FAST_POP_SP(4)
FAST_POP_REG(5, REG_BP)
FAST_POP_REG(6, REG_SI)
FAST_POP_REG(7, REG_DI)
#define FAST_POP_SREG(name, reg) \
fast_pop_##name: { \
                    unsigned short sp = regs16[REG_SP]; \
                    unsigned int stk = g_ccm.segb[REG_SS] + sp; \
                    unsigned short v; \
                    if (__builtin_expect(stk < 0x8000u && !(stk & 1u), 1)) \
                        memcpy(&v, g_hot_low + stk, sizeof v); \
                    else \
                        v = stack_read16(stk); \
                    if ((reg) == REG_SS) g_intr_shadow = 2; \
                    seg_set(reg, v); \
                    regs16[REG_SP] = (unsigned short)(sp + 2); \
                    ip++; \
                    goto finish_simple; \
                }
FAST_POP_SREG(es, REG_ES)
FAST_POP_SREG(ss, REG_SS)
FAST_POP_SREG(ds, REG_DS)

fast_pusha: {
                    uint32_t ss = g_ccm.segb[REG_SS];
                    unsigned short sp = regs16[REG_SP];
                    unsigned short v_ax = regs16[REG_AX];
                    unsigned short v_cx = regs16[REG_CX];
                    unsigned short v_dx = regs16[REG_DX];
                    unsigned short v_bx = regs16[REG_BX];
                    unsigned short v_bp = regs16[REG_BP];
                    unsigned short v_si = regs16[REG_SI];
                    unsigned short v_di = regs16[REG_DI];
                    sp = (unsigned short)(sp - 2); stack_write16(ss + sp, v_ax);
                    sp = (unsigned short)(sp - 2); stack_write16(ss + sp, v_cx);
                    sp = (unsigned short)(sp - 2); stack_write16(ss + sp, v_dx);
                    sp = (unsigned short)(sp - 2); stack_write16(ss + sp, v_bx);
                    sp = (unsigned short)(sp - 2); stack_write16(ss + sp, regs16[REG_SP]);
                    sp = (unsigned short)(sp - 2); stack_write16(ss + sp, v_bp);
                    sp = (unsigned short)(sp - 2); stack_write16(ss + sp, v_si);
                    sp = (unsigned short)(sp - 2); stack_write16(ss + sp, v_di);
                    regs16[REG_SP] = sp;
                    ++ip;
                    goto finish_simple;
                }

fast_popa: {
                    uint32_t ss = g_ccm.segb[REG_SS];
                    unsigned short sp = regs16[REG_SP];
                    unsigned short v_di = stack_read16(ss + sp);
                    sp = (unsigned short)(sp + 2);
                    unsigned short v_si = stack_read16(ss + sp);
                    sp = (unsigned short)(sp + 2);
                    unsigned short v_bp = stack_read16(ss + sp);
                    sp = (unsigned short)(sp + 2);
                    sp = (unsigned short)(sp + 2);      // skip stored SP
                    unsigned short v_bx = stack_read16(ss + sp);
                    sp = (unsigned short)(sp + 2);
                    unsigned short v_dx = stack_read16(ss + sp);
                    sp = (unsigned short)(sp + 2);
                    unsigned short v_cx = stack_read16(ss + sp);
                    sp = (unsigned short)(sp + 2);
                    unsigned short v_ax = stack_read16(ss + sp);
                    sp = (unsigned short)(sp + 2);
                    regs16[REG_DI] = v_di;
                    regs16[REG_SI] = v_si;
                    regs16[REG_BP] = v_bp;
                    regs16[REG_BX] = v_bx;
                    regs16[REG_DX] = v_dx;
                    regs16[REG_CX] = v_cx;
                    regs16[REG_AX] = v_ax;
                    regs16[REG_SP] = sp;
                    ++ip;
                    goto finish_simple;
                }

fast_push_imm: {
                    unsigned short v;
                    if (op == 0x68u) {
                        v = (unsigned short)(p[1] | (p[2] << 8));
                        ip += 3;
                    } else {
                        v = (unsigned short)(int16_t)(int8_t)p[1];
                        ip += 2;
                    }
                    unsigned short sp = (unsigned short)(regs16[REG_SP] - 2);
                    regs16[REG_SP] = sp;
                    stack_write16(g_ccm.segb[REG_SS] + sp, v);
                    goto finish_simple;
                }

fast_imul_imm: {
                    FAST_RM_DECODE();
                    unsigned int imm_off = 2u + dl;
                    int32_t imm;
                    if (op == 0x69u) {
                        unsigned short iv = (imm_off + 1u <= 4u)
                            ? (unsigned short)(p[imm_off] | (p[imm_off + 1] << 8))
                            : mem_read16_fast((g_ccm.segb[REG_CS] + ip) + imm_off);
                        imm = (int16_t)iv;
                    } else {
                        uint8_t iv = (imm_off <= 4u)
                            ? p[imm_off]
                            : mem_read8_fast((g_ccm.segb[REG_CS] + ip) + imm_off);
                        imm = (int16_t)(int8_t)iv;
                    }
                    unsigned int src = (md == 3u) ? regs16[rm]
                                                  : mem_read16_fast(ea);
                    int32_t prod = (int32_t)(int16_t)src * imm;
                    int overflow = prod != (int32_t)(int16_t)prod;
                    regs16[rg] = (unsigned short)prod;
                    uint32_t f = g_flags & ~(XF_CF | XF_OF);
                    if (overflow)
                        f |= XF_CF | XF_OF;
                    g_flags = f;
                    ip += (op == 0x69u ? 4 : 3) + dl;
                    goto finish_simple;
                }

fast_enter: {
                    uint32_t ss = g_ccm.segb[REG_SS];
                    unsigned int level = (unsigned int)p[3] & 0x1Fu;
                    unsigned short frame_size = (unsigned short)(p[1] | (p[2] << 8));
                    unsigned short sp = (unsigned short)(regs16[REG_SP] - 2);
                    regs16[REG_SP] = sp;
                    stack_write16(ss + sp, regs16[REG_BP]);
                    unsigned short frame = sp;
                    if (level) {
                        for (unsigned int i = 1; i < level; i++) {
                            regs16[REG_BP] = (unsigned short)(regs16[REG_BP] - 2);
                            sp = (unsigned short)(regs16[REG_SP] - 2);
                            regs16[REG_SP] = sp;
                            stack_write16(ss + sp,
                                mem_read16_fast(ss + regs16[REG_BP]));
                        }
                        sp = (unsigned short)(regs16[REG_SP] - 2);
                        regs16[REG_SP] = sp;
                        stack_write16(ss + sp, frame);
                    }
                    regs16[REG_BP] = frame;
                    regs16[REG_SP] = (unsigned short)(frame - frame_size);
                    ip += 4;
                    goto finish_simple;
                }

fast_leave: {
                    uint32_t ss = g_ccm.segb[REG_SS];
                    unsigned short sp = regs16[REG_BP];
                    regs16[REG_SP] = sp;
                    regs16[REG_BP] = stack_read16(ss + sp);
                    regs16[REG_SP] = (unsigned short)(sp + 2);
                    ++ip;
                    goto finish_simple;
                }

#define FAST_JCC_HANDLER(name, cond, inv) \
fast_jcc_##name: { \
                    uint32_t f = g_flags; \
                    unsigned int r = (cond); \
                    FAULT_SRC_UPDATE(); \
                    ip += 2 + (int)(r ^ (inv)) * (int8_t)p[1]; \
                    goto finish_simple; \
                }
FAST_JCC_HANDLER(0, ((f >> 11) & 1u), 0)
FAST_JCC_HANDLER(1, ((f >> 11) & 1u), 1)
FAST_JCC_HANDLER(2, (f & 1u), 0)
FAST_JCC_HANDLER(3, (f & 1u), 1)
FAST_JCC_HANDLER(4, ((f >> 6) & 1u), 0)
FAST_JCC_HANDLER(5, ((f >> 6) & 1u), 1)
FAST_JCC_HANDLER(6, ((f & (XF_CF | XF_ZF)) != 0u), 0)
FAST_JCC_HANDLER(7, ((f & (XF_CF | XF_ZF)) != 0u), 1)
FAST_JCC_HANDLER(8, ((f >> 7) & 1u), 0)
FAST_JCC_HANDLER(9, ((f >> 7) & 1u), 1)
FAST_JCC_HANDLER(a, ((f >> 2) & 1u), 0)
FAST_JCC_HANDLER(b, ((f >> 2) & 1u), 1)
FAST_JCC_HANDLER(c, (((f >> 7) ^ (f >> 11)) & 1u), 0)
FAST_JCC_HANDLER(d, (((f >> 7) ^ (f >> 11)) & 1u), 1)
FAST_JCC_HANDLER(e, (((f >> 6) & 1u) | (((f >> 7) ^ (f >> 11)) & 1u)), 0)
FAST_JCC_HANDLER(f, (((f >> 6) & 1u) | (((f >> 7) ^ (f >> 11)) & 1u)), 1)

#define FAST_MOV_RM_HANDLER(name, W, D) \
fast_mov_rm_##name: { \
                    FAST_RM_DECODE(); \
                    if (md == 3u) { \
                        if (W) { \
                            unsigned short v = regs16[(D) ? rm : rg]; \
                            regs16[(D) ? rg : rm] = v; \
                        } else { \
                            unsigned int ro = breg_off(rg); \
                            unsigned int mo = breg_off(rm); \
                            unsigned char v = regs8[(D) ? mo : ro]; \
                            regs8[(D) ? ro : mo] = v; \
                        } \
                        ip += 2; \
                        goto finish_simple; \
                    } \
                    if (W) { \
                        if (D) \
                            regs16[rg] = mem_read16_fast(ea); \
                        else \
                            mem_write16_fast(ea, regs16[rg]); \
                    } else { \
                        unsigned int ro = breg_off(rg); \
                        if (D) \
                            regs8[ro] = mem_read8_fast(ea); \
                        else \
                            mem_write8_fast(ea, regs8[ro]); \
                    } \
                    ip += 2 + dl; \
                    goto finish_simple; \
                }
FAST_MOV_RM_HANDLER(88, 0, 0)
FAST_MOV_RM_HANDLER(89, 1, 0)
FAST_MOV_RM_HANDLER(8a, 0, 1)
FAST_MOV_RM_HANDLER(8b, 1, 1)
#define FAST_MOV_SREG_HANDLER(name, IS_LOAD) \
fast_mov_sreg_##name: { \
                    FAST_RM_DECODE(); \
                    if (IS_LOAD) { \
                        if (rg == 2) \
                            g_intr_shadow = 2; \
                        FAULT_SRC_UPDATE(); \
                        unsigned short sv = (md < 3u) \
                            ? mem_read16_fast(ea) : regs16[rm]; \
                        seg_set(rg + 8u, sv); \
                    } else { \
                        unsigned short sv = regs16[rg + 8]; \
                        if (md < 3u) \
                            mem_write16_fast(ea, sv); \
                        else \
                            regs16[rm] = sv; \
                    } \
                    ip += 2 + dl; \
                    goto finish_simple; \
                }
FAST_MOV_SREG_HANDLER(8c, 0)
FAST_MOV_SREG_HANDLER(8e, 1)
#define FAST_XCHG_RM_HANDLER(name, W) \
fast_xchg_rm_##name: { \
                    FAST_RM_DECODE(); \
                    if (W) { \
                        if (md == 3u) { \
                            if (rm != rg) { \
                                unsigned short t = regs16[rm]; \
                                regs16[rm] = regs16[rg]; \
                                regs16[rg] = t; \
                            } \
                        } else { \
                            unsigned short t = mem_read16_fast(ea); \
                            mem_write16_fast(ea, regs16[rg]); \
                            regs16[rg] = t; \
                        } \
                    } else { \
                        unsigned int ro = breg_off(rg); \
                        unsigned int mo = breg_off(rm); \
                        if (md == 3u) { \
                            if (rm != rg) { \
                                unsigned char t = regs8[mo]; \
                                regs8[mo] = regs8[ro]; \
                                regs8[ro] = t; \
                            } \
                        } else { \
                            unsigned char t = mem_read8_fast(ea); \
                            mem_write8_fast(ea, regs8[ro]); \
                            regs8[ro] = t; \
                        } \
                    } \
                    ip += 2 + dl; \
                    goto finish_simple; \
                }
FAST_XCHG_RM_HANDLER(86, 0)
FAST_XCHG_RM_HANDLER(87, 1)
fast_pop_rm: {
                    FAST_RM_DECODE();
                    unsigned int ss = g_ccm.segb[REG_SS];
                    unsigned short sp = regs16[REG_SP];
                    unsigned short v = stack_read16(ss + sp);
                    regs16[REG_SP] = (unsigned short)(sp + 2);
                    if (md < 3u)
                        mem_write16_fast(ea, v);
                    else
                        regs16[rm] = v;
                    ip += 2 + dl;
                    goto finish_simple;
                }

fast_lea: {
                    FAST_RM_DECODE();
                    if (md == 3u)
                        goto fetch_window;
                    uint32_t rmi = g_rm_info[!md][rm];
                    int disp = (md == 1u) ? (signed char)p[2] :
                        ((md == 2u || rm == 6u) ? (short)(p[2] | (p[3] << 8)) : 0);
                    unsigned short off = (unsigned short)(
                        regs16[(unsigned char)(rmi >> 8)] +
                        (unsigned char)(rmi >> 16) * disp +
                        regs16[(unsigned char)rmi]);
                    regs16[rg] = off;
                    ip += 2 + dl;
                    goto finish_simple;
                }

#define FAST_TEST_HANDLER(name, W) \
fast_test_##name: { \
                    FAST_RM_DECODE(); \
                    uint32_t mv = md < 3u \
                        ? ((W) ? mem_read16_fast(ea) : mem_read8_fast(ea)) \
                        : ((W) ? regs16[rm] : regs8[breg_off(rm)]); \
                    uint32_t rv = (W) ? regs16[rg] : regs8[breg_off(rg)]; \
                    uint32_t res = (mv & rv) & ((W) ? 0xFFFFu : 0xFFu); \
                    g_flags = fl_szp(g_flags & ~(XF_CF | XF_OF), res, \
                                     (W) ? 0x8000u : 0x80u); \
                    ip += 2 + dl; \
                    goto finish_simple; \
                }
FAST_TEST_HANDLER(84, 0)
FAST_TEST_HANDLER(85, 1)
#define FAST_MOV_IMM_RM_HANDLER(name, W) \
fast_mov_imm_rm_##name: { \
                    FAST_RM_DECODE(); \
                    unsigned int imm_off = 2u + dl; \
                    if (W) { \
                        unsigned short v = (imm_off + 1u <= 4u) \
                            ? (unsigned short)(p[imm_off] | (p[imm_off + 1] << 8)) \
                            : mem_read16_fast((g_ccm.segb[REG_CS] + ip) + imm_off); \
                        if (md < 3u) \
                            mem_write16_fast(ea, v); \
                        else \
                            regs16[rm] = v; \
                        ip += 4 + dl; \
                    } else { \
                        unsigned char v = (imm_off <= 4u) \
                            ? p[imm_off] \
                            : mem_read8_fast((g_ccm.segb[REG_CS] + ip) + imm_off); \
                        if (md < 3u) \
                            mem_write8_fast(ea, v); \
                        else \
                            regs8[breg_off(rm)] = v; \
                        ip += 3 + dl; \
                    } \
                    goto finish_simple; \
                }
FAST_MOV_IMM_RM_HANDLER(c6, 0)
FAST_MOV_IMM_RM_HANDLER(c7, 1)
fast_group1: {
                    FAST_RM_DECODE();
                    unsigned int imm_off = 2u + dl;
                    unsigned int w = op & 1u;
                    uint32_t s;
                    if (op == 0x81u)
                        s = (imm_off + 1u <= 4u)
                            ? (uint32_t)(p[imm_off] | (p[imm_off + 1] << 8))
                            : mem_read16_fast((g_ccm.segb[REG_CS] + ip) + imm_off);
                    else if (op == 0x83u)
                        s = (uint16_t)(int16_t)(int8_t)((imm_off <= 4u)
                            ? p[imm_off] : mem_read8_fast((g_ccm.segb[REG_CS] + ip) + imm_off));
                    else
                        s = (imm_off <= 4u) ? p[imm_off]
                                            : mem_read8_fast((g_ccm.segb[REG_CS] + ip) + imm_off);
                    uint32_t d = md < 3u
                        ? (w ? mem_read16_fast(ea) : mem_read8_fast(ea))
                        : (w ? regs16[rm] : regs8[breg_off(rm)]);
                    uint32_t f = g_flags;
                    uint32_t res = fl_alu_do(rg, &f, d, s,
                                             w ? 0xFFFFu : 0xFFu,
                                             w ? 0x8000u : 0x80u);
                    if (rg != 7u) {
                        if (md < 3u) {
                            if (w)
                                mem_write16_fast(ea, (unsigned short)res);
                            else
                                mem_write8_fast(ea, (unsigned char)res);
                        } else {
                            if (w)
                                regs16[rm] = (unsigned short)res;
                            else
                                regs8[breg_off(rm)] = (unsigned char)res;
                        }
                    }
                    g_flags = f;
                    ip += 2 + dl + ((op == 0x81u) ? 2u : 1u);
                    goto finish_simple;
                }

#define FAST_FE_FF_HANDLER(name, W) \
fast_fe_ff_##name: { \
                    FAST_RM_DECODE(); \
                    if (rg < 2u) { \
                        unsigned int mask = (W) ? 0xFFFFu : 0xFFu; \
                        unsigned int smask = (W) ? 0x8000u : 0x80u; \
                        uint32_t d = md < 3u \
                            ? ((W) ? mem_read16_fast(ea) : mem_read8_fast(ea)) \
                            : ((W) ? regs16[rm] : regs8[breg_off(rm)]); \
                        uint32_t res = (d + (rg ? -1 : 1)) & mask; \
                        uint32_t f = fl_szp(g_flags, res, smask); \
                        f &= ~(XF_AF | XF_OF); \
                        if ((1u ^ d ^ res) & 0x10) \
                            f |= XF_AF; \
                        if (rg == 0u) { \
                            if (d + 1 == smask) \
                                f |= XF_OF; \
                        } else { \
                            if (d == smask) \
                                f |= XF_OF; \
                        } \
                        g_flags = f; \
                        if (md < 3u) { \
                            if (W) \
                                mem_write16_fast(ea, (unsigned short)res); \
                            else \
                                mem_write8_fast(ea, (unsigned char)res); \
                        } else { \
                            if (W) \
                                regs16[rm] = (unsigned short)res; \
                            else \
                                regs8[breg_off(rm)] = (unsigned char)res; \
                        } \
                        ip += 2 + dl; \
                        goto finish_simple; \
                    } \
                    if (W && (rg == 2u || rg == 4u)) { \
                        unsigned short v = md < 3u \
                            ? mem_read16_fast(ea) : regs16[rm]; \
                        FAULT_SRC_UPDATE(); \
                        if (rg == 2u) { \
                            ip += 2 + dl; \
                            unsigned short sp = (unsigned short)(regs16[REG_SP] - 2); \
                            regs16[REG_SP] = sp; \
                            stack_write16(g_ccm.segb[REG_SS] + sp, (unsigned short)ip); \
                        } \
                        ip = v; \
                        goto finish_simple; \
                    } \
                    if (W && (rg == 3u || rg == 5u) && md < 3u) { \
                        unsigned short off = mem_read16_fast(ea); \
                        unsigned short sv = mem_read16_fast(ea + 2); \
                        FAULT_SRC_UPDATE(); \
                        if (rg == 3u) { \
                            ip += 2 + dl; \
                            unsigned short sp = (unsigned short)(regs16[REG_SP] - 2); \
                            regs16[REG_SP] = sp; \
                            stack_write16(g_ccm.segb[REG_SS] + sp, regs16[REG_CS]); \
                            sp = (unsigned short)(sp - 2); \
                            regs16[REG_SP] = sp; \
                            stack_write16(g_ccm.segb[REG_SS] + sp, (unsigned short)ip); \
                        } \
                        seg_set(REG_CS, sv); \
                        ip = off; \
                        goto finish_simple; \
                    } \
                    if (rg == 6u) { \
                        unsigned short v = md < 3u \
                            ? ((W) ? mem_read16_fast(ea) : mem_read8_fast(ea)) \
                            : ((W) ? regs16[rm] : regs8[breg_off(rm)]); \
                        unsigned short sp = (unsigned short)(regs16[REG_SP] - 2); \
                        regs16[REG_SP] = sp; \
                        stack_write16(g_ccm.segb[REG_SS] + sp, v); \
                        ip += 2 + dl; \
                        goto finish_simple; \
                    } \
                    goto fetch_window; \
                }
FAST_FE_FF_HANDLER(fe, 0)
FAST_FE_FF_HANDLER(ff, 1)
#define FAST_ALU_RM_HANDLER(name, ALU, W, D) \
fast_alu_rm_##name: { \
                    FAST_RM_DECODE(); \
                    uint32_t f = g_flags; \
                    uint32_t mv = 0; \
                    if (md < 3u) \
                        mv = (W) ? mem_read16_fast(ea) : mem_read8_fast(ea); \
                    uint32_t dval, sval; \
                    if (W) { \
                        if (D) { \
                            dval = regs16[rg]; \
                            sval = (md < 3u) ? mv : regs16[rm]; \
                        } else { \
                            dval = (md < 3u) ? mv : regs16[rm]; \
                            sval = regs16[rg]; \
                        } \
                    } else { \
                        unsigned int ro = breg_off(rg); \
                        unsigned int mo = breg_off(rm); \
                        if (D) { \
                            dval = regs8[ro]; \
                            sval = (md < 3u) ? mv : regs8[mo]; \
                        } else { \
                            dval = (md < 3u) ? mv : regs8[mo]; \
                            sval = regs8[ro]; \
                        } \
                    } \
                    uint32_t res = fl_alu_do((ALU), &f, dval, sval, \
                                             (W) ? 0xFFFFu : 0xFFu, \
                                             (W) ? 0x8000u : 0x80u); \
                    if ((ALU) != 7u) { \
                        if (md < 3u) { \
                            if (D) { \
                                if (W) \
                                    regs16[rg] = (unsigned short)res; \
                                else \
                                    regs8[breg_off(rg)] = (unsigned char)res; \
                            } else { \
                                if (W) \
                                    mem_write16_fast(ea, (unsigned short)res); \
                                else \
                                    mem_write8_fast(ea, (unsigned char)res); \
                            } \
                        } else { \
                            if (W) \
                                regs16[(D) ? rg : rm] = (unsigned short)res; \
                            else \
                                regs8[(D) ? breg_off(rg) : breg_off(rm)] = \
                                    (unsigned char)res; \
                        } \
                    } \
                    g_flags = f; \
                    ip += 2 + dl; \
                    goto finish_simple; \
                }
FAST_ALU_RM_HANDLER(00, 0, 0, 0)
FAST_ALU_RM_HANDLER(01, 0, 1, 0)
FAST_ALU_RM_HANDLER(02, 0, 0, 1)
FAST_ALU_RM_HANDLER(03, 0, 1, 1)
FAST_ALU_RM_HANDLER(06, 0, 0, 1)
FAST_ALU_RM_HANDLER(07, 0, 1, 1)
FAST_ALU_RM_HANDLER(08, 1, 0, 0)
FAST_ALU_RM_HANDLER(09, 1, 1, 0)
FAST_ALU_RM_HANDLER(0a, 1, 0, 1)
FAST_ALU_RM_HANDLER(0b, 1, 1, 1)
FAST_ALU_RM_HANDLER(0e, 1, 0, 1)
FAST_ALU_RM_HANDLER(0f, 1, 1, 1)
FAST_ALU_RM_HANDLER(10, 2, 0, 0)
FAST_ALU_RM_HANDLER(11, 2, 1, 0)
FAST_ALU_RM_HANDLER(12, 2, 0, 1)
FAST_ALU_RM_HANDLER(13, 2, 1, 1)
FAST_ALU_RM_HANDLER(16, 2, 0, 1)
FAST_ALU_RM_HANDLER(17, 2, 1, 1)
FAST_ALU_RM_HANDLER(18, 3, 0, 0)
FAST_ALU_RM_HANDLER(19, 3, 1, 0)
FAST_ALU_RM_HANDLER(1a, 3, 0, 1)
FAST_ALU_RM_HANDLER(1b, 3, 1, 1)
FAST_ALU_RM_HANDLER(1e, 3, 0, 1)
FAST_ALU_RM_HANDLER(1f, 3, 1, 1)
FAST_ALU_RM_HANDLER(20, 4, 0, 0)
FAST_ALU_RM_HANDLER(21, 4, 1, 0)
FAST_ALU_RM_HANDLER(22, 4, 0, 1)
FAST_ALU_RM_HANDLER(23, 4, 1, 1)
FAST_ALU_RM_HANDLER(26, 4, 0, 1)
FAST_ALU_RM_HANDLER(27, 4, 1, 1)
FAST_ALU_RM_HANDLER(28, 5, 0, 0)
FAST_ALU_RM_HANDLER(29, 5, 1, 0)
FAST_ALU_RM_HANDLER(2a, 5, 0, 1)
FAST_ALU_RM_HANDLER(2b, 5, 1, 1)
FAST_ALU_RM_HANDLER(2e, 5, 0, 1)
FAST_ALU_RM_HANDLER(2f, 5, 1, 1)
FAST_ALU_RM_HANDLER(30, 6, 0, 0)
FAST_ALU_RM_HANDLER(31, 6, 1, 0)
FAST_ALU_RM_HANDLER(32, 6, 0, 1)
FAST_ALU_RM_HANDLER(33, 6, 1, 1)
FAST_ALU_RM_HANDLER(36, 6, 0, 1)
FAST_ALU_RM_HANDLER(37, 6, 1, 1)
FAST_ALU_RM_HANDLER(38, 7, 0, 0)
FAST_ALU_RM_HANDLER(39, 7, 1, 0)
FAST_ALU_RM_HANDLER(3a, 7, 0, 1)
FAST_ALU_RM_HANDLER(3b, 7, 1, 1)
fast_les_lds: {
                    FAST_RM_DECODE();
                    if (md == 3u)
                        goto fetch_window;
                    unsigned short off = mem_read16_fast(ea);
                    unsigned short segv = mem_read16_fast(ea + 2);
                    regs16[rg] = off;
                    seg_set(op == 0xC4u ? REG_ES : REG_DS, segv);
                    ip += 2 + dl;
                    goto finish_simple;
                }

#define FAST_SHIFT_HANDLER(name, W, CL) \
fast_shift_##name: { \
                    FAST_RM_DECODE(); \
                    unsigned int cnt = (CL) ? (regs8[REG_CL] & 31u) : 1u; \
                    if (cnt == 0u) { \
                        ip += 2 + dl; \
                        goto finish_simple; \
                    } \
                    if (rg < 4u && cnt != 1u) \
                        goto fetch_window; \
                    if (rg >= 4u && cnt >= ((W) ? 16u : 8u)) \
                        goto fetch_window; \
                    uint32_t val = md < 3u \
                        ? ((W) ? mem_read16_fast(ea) : mem_read8_fast(ea)) \
                        : ((W) ? regs16[rm] : regs8[breg_off(rm)]); \
                    uint32_t f = g_flags; \
                    uint32_t res = fast_shift_core(val, cnt, rg, (W), &f); \
                    if (md < 3u) { \
                        if (W) \
                            mem_write16_fast(ea, (unsigned short)res); \
                        else \
                            mem_write8_fast(ea, (unsigned char)res); \
                    } else { \
                        if (W) \
                            regs16[rm] = (unsigned short)res; \
                        else \
                            regs8[breg_off(rm)] = (unsigned char)res; \
                    } \
                    g_flags = f; \
                    ip += 2 + dl; \
                    goto finish_simple; \
                }
FAST_SHIFT_HANDLER(d0, 0, 0)
FAST_SHIFT_HANDLER(d1, 1, 0)
FAST_SHIFT_HANDLER(d2, 0, 1)
FAST_SHIFT_HANDLER(d3, 1, 1)

#define FAST_SHIFT_IMM_HANDLER(name, W) \
fast_shift_imm_##name: { \
                    FAST_RM_DECODE(); \
                    unsigned int imm_off = 2u + dl; \
                    unsigned int cnt = ((imm_off <= 4u) \
                        ? p[imm_off] \
                        : mem_read8_fast((g_ccm.segb[REG_CS] + ip) + imm_off)) & 31u; \
                    if (cnt == 0u) { \
                        ip += 3u + dl; \
                        goto finish_simple; \
                    } \
                    if (rg < 4u && cnt != 1u) \
                        goto fetch_window; \
                    if (rg >= 4u && cnt >= ((W) ? 16u : 8u)) \
                        goto fetch_window; \
                    uint32_t val = md < 3u \
                        ? ((W) ? mem_read16_fast(ea) : mem_read8_fast(ea)) \
                        : ((W) ? regs16[rm] : regs8[breg_off(rm)]); \
                    uint32_t f = g_flags; \
                    uint32_t res = fast_shift_core(val, cnt, rg, (W), &f); \
                    if (md < 3u) { \
                        if (W) \
                            mem_write16_fast(ea, (unsigned short)res); \
                        else \
                            mem_write8_fast(ea, (unsigned char)res); \
                    } else { \
                        if (W) \
                            regs16[rm] = (unsigned short)res; \
                        else \
                            regs8[breg_off(rm)] = (unsigned char)res; \
                    } \
                    g_flags = f; \
                    ip += 3u + dl; \
                    goto finish_simple; \
                }
FAST_SHIFT_IMM_HANDLER(c0, 0)
FAST_SHIFT_IMM_HANDLER(c1, 1)

#define FAST_GROUP3_HANDLER(name, W) \
fast_group3_##name: { \
                    FAST_RM_DECODE(); \
                    uint32_t mask = (W) ? 0xFFFFu : 0xFFu; \
                    uint32_t smask = (W) ? 0x8000u : 0x80u; \
                    if (rg >= 6u || rg == 1u) \
                        goto fetch_window; \
                    if (rg == 0u) { \
                        unsigned int imm_off = 2u + dl; \
                        uint32_t imm; \
                        if (W) \
                            imm = (imm_off + 1u <= 4u) \
                                ? (uint32_t)(p[imm_off] | (p[imm_off + 1] << 8)) \
                                : mem_read16_fast((g_ccm.segb[REG_CS] + ip) + imm_off); \
                        else \
                            imm = (imm_off <= 4u) ? p[imm_off] \
                                : mem_read8_fast((g_ccm.segb[REG_CS] + ip) + imm_off); \
                        uint32_t val = md < 3u \
                            ? ((W) ? mem_read16_fast(ea) : mem_read8_fast(ea)) \
                            : ((W) ? regs16[rm] : regs8[breg_off(rm)]); \
                        uint32_t res = (val & imm) & mask; \
                        g_flags = fl_szp(g_flags & ~(XF_CF | XF_OF), res, smask); \
                        ip += 2 + dl + ((W) ? 2u : 1u); \
                        goto finish_simple; \
                    } \
                    uint32_t val = md < 3u \
                        ? ((W) ? mem_read16_fast(ea) : mem_read8_fast(ea)) \
                        : ((W) ? regs16[rm] : regs8[breg_off(rm)]); \
                    if (rg == 2u) { \
                        uint32_t res = (~val) & mask; \
                        if (md < 3u) { \
                            if (W) mem_write16_fast(ea, (unsigned short)res); \
                            else mem_write8_fast(ea, (unsigned char)res); \
                        } else { \
                            if (W) regs16[rm] = (unsigned short)res; \
                            else regs8[breg_off(rm)] = (unsigned char)res; \
                        } \
                        ip += 2 + dl; \
                        goto finish_simple; \
                    } \
                    if (rg == 3u) { \
                        uint32_t res = (0u - val) & mask; \
                        if (md < 3u) { \
                            if (W) mem_write16_fast(ea, (unsigned short)res); \
                            else mem_write8_fast(ea, (unsigned char)res); \
                        } else { \
                            if (W) regs16[rm] = (unsigned short)res; \
                            else regs8[breg_off(rm)] = (unsigned char)res; \
                        } \
                        uint32_t f = fl_arith(g_flags, 0u, val, res, res > 0u, smask); \
                        g_flags = f; \
                        ip += 2 + dl; \
                        goto finish_simple; \
                    } \
                    if (rg == 4u) { \
                        if (W) { \
                            uint32_t result = val * regs16[REG_AX]; \
                            regs16[REG_AX] = (unsigned short)result; \
                            regs16[REG_DX] = (unsigned short)(result >> 16); \
                            uint32_t f = g_flags & ~(XF_CF | XF_OF); \
                            if (result != (unsigned short)result) \
                                f |= XF_CF | XF_OF; \
                            g_flags = fl_szp(f, result, 0x8000u); \
                        } else { \
                            uint32_t result = (uint32_t)(val * regs8[REG_AL]); \
                            regs8[REG_AL] = (unsigned char)result; \
                            regs8[REG_AH] = (unsigned char)(result >> 8); \
                            uint32_t f = g_flags & ~(XF_CF | XF_OF); \
                            if (result != (unsigned char)result) \
                                f |= XF_CF | XF_OF; \
                            g_flags = fl_szp(f, result, 0x80u); \
                        } \
                        ip += 2 + dl; \
                        goto finish_simple; \
                    } \
                    /* rg == 5: IMUL */ \
                    if (W) { \
                        int32_t result = (int16_t)val * (int16_t)regs16[REG_AX]; \
                        regs16[REG_AX] = (unsigned short)result; \
                        regs16[REG_DX] = (unsigned short)((uint32_t)result >> 16); \
                        uint32_t f = g_flags & ~(XF_CF | XF_OF); \
                        if (result != (int16_t)result) \
                            f |= XF_CF | XF_OF; \
                        g_flags = fl_szp(f, (uint32_t)result, 0x8000u); \
                    } else { \
                        int16_t result = (int16_t)((int8_t)val * (int8_t)regs8[REG_AL]); \
                        regs8[REG_AL] = (unsigned char)result; \
                        regs8[REG_AH] = (unsigned char)((uint16_t)result >> 8); \
                        uint32_t f = g_flags & ~(XF_CF | XF_OF); \
                        if (result != (int8_t)result) \
                            f |= XF_CF | XF_OF; \
                        g_flags = fl_szp(f, (uint32_t)(int32_t)result, 0x80u); \
                    } \
                    ip += 2 + dl; \
                    goto finish_simple; \
                }
FAST_GROUP3_HANDLER(f6, 0)
FAST_GROUP3_HANDLER(f7, 1)

fast_xlat: {
                    unsigned int seg = seg_override_en ? seg_override : REG_DS;
                    unsigned int addr = g_ccm.segb[seg] +
                        (unsigned short)(regs16[REG_BX] + regs8[REG_AL]);
                    regs8[REG_AL] = mem_read8_fast(addr);
                    ++ip;
                    goto finish_simple;
                }

fast_test_acc_a8: {
                    uint32_t res = (regs8[REG_AL] & p[1]) & 0xFFu;
                    g_flags = fl_szp(g_flags & ~(XF_CF | XF_OF), res, 0x80u);
                    ip += 2;
                    goto finish_simple;
                }

fast_test_acc_a9: {
                    uint32_t imm = (uint32_t)(p[1] | (p[2] << 8));
                    uint32_t res = (regs16[REG_AX] & imm) & 0xFFFFu;
                    g_flags = fl_szp(g_flags & ~(XF_CF | XF_OF), res, 0x8000u);
                    ip += 3;
                    goto finish_simple;
                }

fast_xchg: {
                    unsigned int r = op & 7u;
                    if (r) {
                        unsigned short t = regs16[REG_AX];
                        regs16[REG_AX] = regs16[r];
                        regs16[r] = t;
                    }
                    ++ip;
                    goto finish_simple;
                }

fast_cbw:
                regs8[REG_AH] = (regs8[REG_AL] & 0x80) ? 0xFF : 0;
                ++ip;
                goto finish_simple;

fast_cwd:
                regs16[REG_DX] = (regs16[REG_AX] & 0x8000) ? 0xFFFF : 0;
                ++ip;
                goto finish_simple;

fast_pushf:
                make_flags();
                {
                    unsigned short sp = (unsigned short)(regs16[REG_SP] - 2);
                    regs16[REG_SP] = sp;
                    stack_write16(g_ccm.segb[REG_SS] + sp,
                                  (unsigned short)scratch_uint);
                }
                ++ip;
                goto finish_simple;

fast_popf: {
                    unsigned short sp = regs16[REG_SP];
                    unsigned short v = stack_read16(g_ccm.segb[REG_SS] + sp);
                    regs16[REG_SP] = (unsigned short)(sp + 2);
                    set_flags(v);
                    if (g_flags & XF_IF)
                        g_intr_shadow = 2;
                    ++ip;
                    goto finish_simple;
                }

fast_sahf:
                make_flags();
                set_flags((scratch_uint & 0xFF00) | regs8[REG_AH]);
                ++ip;
                goto finish_simple;

fast_lahf:
                make_flags();
                regs8[REG_AH] = (unsigned char)scratch_uint;
                ++ip;
                goto finish_simple;

fast_acc_mem: {
                    unsigned int off = (unsigned int)(p[1] | (p[2] << 8));
                    unsigned int seg = seg_override_en ? seg_override : REG_DS;
                    unsigned int ea = g_ccm.segb[seg] + off;
                    if (op & 2u) {
                        if (op & 1u)
                            mem_write16_fast(ea, regs16[REG_AX]);
                        else
                            mem_write8_fast(ea, regs8[REG_AL]);
                    } else {
                        if (op & 1u)
                            regs16[REG_AX] = mem_read16_fast(ea);
                        else
                            regs8[REG_AL] = mem_read8_fast(ea);
                    }
                    ip += 3;
                    goto finish_simple;
                }

// Fast path for MOVS/STOS/LODS (A4/A5/AA/AB/AC/AD), including REP and
// segment overrides. CMPS/SCAS keep the generic path because of their flag
// semantics; unsupported prefix-shadow states fall back before any write.
// Fast IN/OUT (E4-E7 imm8, EC-EF DX). Keeps the generic path's BIOS cursor
// quirk and PIT/BDA side effects, but skips the generic decode/flag pipeline.
fast_io: {
                    unsigned int w = op & 1u;
                    unsigned int port = (op & 8u) ? (unsigned int)regs16[REG_DX]
                                                  : (unsigned int)p[1];
                    if (!(op & 2u)) {
                        if (port == 0x3D5u) {
                            unsigned int idx = io_read8(0x3D4);
                            if ((idx >> 1) == 7u) {
                                int cursor16 = (int)(short)mem_read16_fast(0x4AD);
                                int cursor = (int)mem_read8_fast(0x49E) * 80 +
                                             (int)mem_read8_fast(0x49D) + cursor16;
                                unsigned char val = (unsigned char)
                                    ((cursor & ((idx & 1u) ? 0xFF : 0xFF00)) >>
                                     ((idx & 1u) ? 0 : 8));
                                io_write8(0x3D5u, val);
                            }
                        }
                        if (w)
                            regs16[REG_AX] = io_read16(port);
                        else
                            regs8[REG_AL] = io_read8(port);
                    } else {
                        if (w)
                            io_write16(port, regs16[REG_AX]);
                        else
                            io_write8(port, regs8[REG_AL]);

                        if (port == 0x61u)
                            io_hi_lo = 0;

                        if ((port == 0x40u || port == 0x42u) &&
                            (io_read8(0x43) & 6)) {
                            mem_write8(0x469 + port - (io_hi_lo ^= 1),
                                       regs8[REG_AL]);
                        }

                        if (port == 0x3D5u) {
                            unsigned char reg_3d4 = io_read8(0x3D4);
                            if ((reg_3d4 >> 1) == 6u) {
                                mem_write8_fast(0x4AD + !(reg_3d4 & 1),
                                                regs8[REG_AL]);
                            }
                            if ((reg_3d4 >> 1) == 7u) {
                                int cursor16 = (int)(short)mem_read16_fast(0x4AD);
                                int pos = (int)mem_read8_fast(0x49E) * 80 +
                                          (int)mem_read8_fast(0x49D) + cursor16;
                                pos = (pos & ((reg_3d4 & 1) ? 0xFF00 : 0xFF)) +
                                      ((int)regs8[REG_AL] <<
                                       ((reg_3d4 & 1) ? 0 : 8));
                                pos -= cursor16;
                                mem_write8_fast(0x49D,
                                    (unsigned char)((unsigned int)pos % 80));
                                mem_write8_fast(0x49E,
                                    (unsigned char)((unsigned int)pos / 80));
                            }
                        }
                    }
                    ip += (op & 8u) ? 1 : 2;
                    goto finish_simple;
                }

fast_string: {
                    if (__builtin_expect(rep_override_en > 1 || seg_override_en > 1, 0))
                        goto fetch_window;
                    unsigned int w = op & 1u;
                    unsigned int step = w ? 2u : 1u;
                    unsigned int cls = (op == 0xA4 || op == 0xA5) ? 0u :
                                       (op == 0xAA || op == 0xAB) ? 1u : 2u;
                    unsigned int seg = seg_override_en ? seg_override : REG_DS;
                    unsigned int cnt = rep_override_en ? (unsigned int)regs16[REG_CX] : 1u;
                    if (rep_override_en && cnt == 0u) {
                        ip += 1;
                        goto finish_simple;
                    }
                    if (__builtin_expect(rep_override_en && cnt > 1u &&
                                         cls < 2u && !(g_flags & XF_DF), 1)) {
                        if (cpu_rep_string_bulk(seg, cls, step)) {
                            ip += 1;
                            goto finish_simple;
                        }
                    }
                    int delta = (g_flags & XF_DF) ? -(int)step : (int)step;
                    const unsigned int es_base = g_ccm.segb[REG_ES];
                    const unsigned int src_base = g_ccm.segb[seg];
                    for (unsigned int i = 0; i < cnt; i++) {
                        if (cls == 0u) {
                            unsigned int sa = src_base + regs16[REG_SI];
                            unsigned int da = es_base + regs16[REG_DI];
                            if (w)
                                mem_write16_fast(da, mem_read16_fast(sa));
                            else
                                mem_write8_fast(da, mem_read8_fast(sa));
                            regs16[REG_SI] = (unsigned short)(regs16[REG_SI] + delta);
                            regs16[REG_DI] = (unsigned short)(regs16[REG_DI] + delta);
                        } else if (cls == 1u) {
                            unsigned int da = es_base + regs16[REG_DI];
                            if (w)
                                mem_write16_fast(da, (unsigned short)regs16[REG_AX]);
                            else
                                mem_write8_fast(da, regs8[REG_AL]);
                            regs16[REG_DI] = (unsigned short)(regs16[REG_DI] + delta);
                        } else {
                            unsigned int sa = src_base + regs16[REG_SI];
                            if (w)
                                regs16[REG_AX] = mem_read16_fast(sa);
                            else
                                regs8[REG_AL] = mem_read8_fast(sa);
                            regs16[REG_SI] = (unsigned short)(regs16[REG_SI] + delta);
                        }
                    }
                    if (rep_override_en)
                        regs16[REG_CX] = 0;
                    ip += 1;
                    goto finish_simple;
                }

#define FAST_MOV_IMM8(name, off) \
fast_mov_imm_##name: \
                regs8[off] = p[1]; \
                ip += 2; \
                goto finish_simple;
#define FAST_MOV_IMM16(name, reg) \
fast_mov_imm_##name: \
                regs16[reg] = (unsigned short)(p[1] | (p[2] << 8)); \
                ip += 3; \
                goto finish_simple;
FAST_MOV_IMM8(0, 0)
FAST_MOV_IMM8(1, 2)
FAST_MOV_IMM8(2, 4)
FAST_MOV_IMM8(3, 6)
FAST_MOV_IMM8(4, 1)
FAST_MOV_IMM8(5, 3)
FAST_MOV_IMM8(6, 5)
FAST_MOV_IMM8(7, 7)
FAST_MOV_IMM16(8, REG_AX)
FAST_MOV_IMM16(9, REG_CX)
FAST_MOV_IMM16(a, REG_DX)
FAST_MOV_IMM16(b, REG_BX)
FAST_MOV_IMM16(c, REG_SP)
FAST_MOV_IMM16(d, REG_BP)
FAST_MOV_IMM16(e, REG_SI)
FAST_MOV_IMM16(f, REG_DI)
fast_ret:
                if (op == 0xC3) {
                    FAULT_SRC_UPDATE();
                    ip = stack_read16(SEGREG(REG_SS, REG_SP, ));
                    regs16[REG_SP] += 2;
                    goto finish_simple;
                }
                {
                    FAULT_SRC_UPDATE();
                    unsigned int ss = g_ccm.segb[REG_SS];
                    unsigned short sp = regs16[REG_SP];
                    ip = stack_read16(ss + sp);
                    unsigned int imm = (unsigned int)(p[1] | (p[2] << 8));
                    regs16[REG_SP] = (unsigned short)(sp + 2 + imm);
                    goto finish_simple;
                }

fast_retf:
                if (op == 0xCB || op == 0xCA) {
                    FAULT_SRC_UPDATE();
                    unsigned int ss = g_ccm.segb[REG_SS];
                    unsigned short sp = regs16[REG_SP];
                    ip = stack_read16(ss + sp);
                    seg_set(REG_CS, stack_read16(ss + sp + 2));
                    unsigned int imm = (op == 0xCA)
                        ? (unsigned int)(p[1] | (p[2] << 8)) : 0u;
                    regs16[REG_SP] = (unsigned short)(sp + 4 + imm);
                    goto finish_simple;
                }
                goto fetch_window;

fast_iret: {
                    FAULT_SRC_UPDATE();
                    unsigned int ss = g_ccm.segb[REG_SS];
                    unsigned short sp = regs16[REG_SP];
                    ip = stack_read16(ss + sp);
                    seg_set(REG_CS, stack_read16(ss + sp + 2));
                    unsigned short v = stack_read16(ss + sp + 4);
                    regs16[REG_SP] = (unsigned short)(sp + 6);
                    set_flags(v);
                    goto finish_simple;
                }

fast_loop: {
                    FAULT_SRC_UPDATE();
                    unsigned int r = op & 3u;
                    int taken;
                    if (r == 3u) {
                        taken = (regs16[REG_CX] == 0);
                    } else {
                        unsigned short cx = (unsigned short)(regs16[REG_CX] - 1);
                        regs16[REG_CX] = cx;
                        taken = (cx != 0);
                        if (r == 0u)
                            taken &= !(g_flags & XF_ZF);
                        else if (r == 1u)
                            taken &= !!(g_flags & XF_ZF);
                    }
                    ip += 2 + (taken ? (int8_t)p[1] : 0);
                    goto finish_simple;
                }

fast_call_jmp: {
                    FAULT_SRC_UPDATE();
                    // The push may overwrite the instruction itself; read the relative offset first.
                    uint16_t rel = (unsigned short)(p[1] | (p[2] << 8));
                    ip += 3;
                    if (op == 0xE8) {
                        regs16[REG_SP] -= 2;
                        stack_write16(SEGREG(REG_SS, REG_SP, ), ip);
                    }
                    ip += rel;
                    goto finish_simple;
                }

fast_jmp_short:
                FAULT_SRC_UPDATE();
                ip += 2 + (int8_t)p[1];
                goto finish_simple;

fast_rep_prefix:
                if (__builtin_expect(!trap_flag && evt > 1, 1)) {
                    evt--;
                    rep_mode = op & 1u;
                    if (__builtin_expect(!g_host_state && !g_intr_shadow, 1)) {
                        rep_override_en = 1;
                        if (seg_override_en) seg_override_en = 1;
                        ++ip;
                        goto fast_fetch;
                    }
                    rep_override_en = 2;
                    if (seg_override_en) seg_override_en++;
                    ++ip;
                    continue;
                }
                goto fetch_window;

fast_cmc:
                g_flags ^= XF_CF;
                ++ip;
                goto finish_simple;

fast_flags: {
                    unsigned int fm = (op <= 0xF9u) ? XF_CF :
                                      (op <= 0xFBu) ? XF_IF : XF_DF;
                    if (op & 1u)
                        g_flags |= fm;
                    else
                        g_flags &= ~fm;
                    if (op == 0xFB)
                        g_intr_shadow = 2;
                    ++ip;
                    goto finish_simple;
                }
#define FAST_ALU_IMM_HANDLER(name, ALU, W) \
fast_alu_imm_##name: { \
                    uint32_t f = g_flags; \
                    if (W) { \
                        uint32_t d = regs16[REG_AX]; \
                        uint32_t sp = (uint32_t)(p[1] | (p[2] << 8)); \
                        uint32_t res = fl_alu_do((ALU), &f, d, sp, 0xFFFFu, 0x8000u); \
                        if ((ALU) != 7u) \
                            regs16[REG_AX] = (unsigned short)res; \
                        g_flags = f; \
                        ip += 3; \
                    } else { \
                        uint32_t d = regs8[REG_AL]; \
                        uint32_t sp = p[1]; \
                        uint32_t res = fl_alu_do((ALU), &f, d, sp, 0xFFu, 0x80u); \
                        if ((ALU) != 7u) \
                            regs8[REG_AL] = (unsigned char)res; \
                        g_flags = f; \
                        ip += 2; \
                    } \
                    goto finish_simple; \
                }
FAST_ALU_IMM_HANDLER(04, 0, 0)
FAST_ALU_IMM_HANDLER(05, 0, 1)
FAST_ALU_IMM_HANDLER(0c, 1, 0)
FAST_ALU_IMM_HANDLER(0d, 1, 1)
FAST_ALU_IMM_HANDLER(14, 2, 0)
FAST_ALU_IMM_HANDLER(15, 2, 1)
FAST_ALU_IMM_HANDLER(1c, 3, 0)
FAST_ALU_IMM_HANDLER(1d, 3, 1)
FAST_ALU_IMM_HANDLER(24, 4, 0)
FAST_ALU_IMM_HANDLER(25, 4, 1)
FAST_ALU_IMM_HANDLER(2c, 5, 0)
FAST_ALU_IMM_HANDLER(2d, 5, 1)
FAST_ALU_IMM_HANDLER(34, 6, 0)
FAST_ALU_IMM_HANDLER(35, 6, 1)
FAST_ALU_IMM_HANDLER(3c, 7, 0)
FAST_ALU_IMM_HANDLER(3d, 7, 1)
fast_call_far: {
                    unsigned short off = (unsigned short)(p[1] | (p[2] << 8));
                    unsigned short segv = (unsigned short)(p[3] | (p[4] << 8));
                    FAULT_SRC_UPDATE();
                    ip += 5;
                    unsigned short sp = (unsigned short)(regs16[REG_SP] - 2);
                    regs16[REG_SP] = sp;
                    stack_write16(g_ccm.segb[REG_SS] + sp, regs16[REG_CS]);
                    sp = (unsigned short)(sp - 2);
                    regs16[REG_SP] = sp;
                    stack_write16(g_ccm.segb[REG_SS] + sp, (unsigned short)ip);
                    seg_set(REG_CS, segv);
                    ip = off;
                    goto finish_simple;
                }
fast_jmp_far: {
                    unsigned short off = (unsigned short)(p[1] | (p[2] << 8));
                    unsigned short segv = (unsigned short)(p[3] | (p[4] << 8));
                    FAULT_SRC_UPDATE();
                    seg_set(REG_CS, segv);
                    ip = off;
                    goto finish_simple;
                }
fast_int_cd: {
                    FAULT_SRC_UPDATE();
                    reg_ip = (unsigned short)(ip + 2);
                    pc_interrupt(p[1]);
                    ip = reg_ip;
                    goto finish_simple;
                }
fast_nop:
                ++ip;
                goto finish_simple;
fetch_window:

                {
                    FAULT_SRC_UPDATE();
                    cpu_ip_set(ip);
                    unsigned int csi = g_ccm.segb[REG_CS] + ip;
                    unsigned int r = cpu_generic_insn(csi, p, evt);
                    ip = cpu_ip_get();
                    if (r) { evt = r; continue; }
                    goto finish_simple;
                }
            } else {
                FAULT_SRC_UPDATE();
                cpu_ip_set(ip);
                unsigned int csi = g_ccm.segb[REG_CS] + ip;
                unsigned int r = cpu_generic_insn(csi, 0, evt);
                ip = cpu_ip_get();
                if (r) { evt = r; continue; }
                goto finish_simple;
            }
        }


        // === Timer / Video / Host-Input Polling ===
        // One countdown serves all three: each 64 instructions the PIT is
        // accumulated, every ~100k instructions the video tick runs, and the
        // keyboard/mouse helpers are polled.
finish_simple: ;
        if (__builtin_expect(--evt, 0))
            continue;
        cpu_insn_charge(chunk_size);
        if (chunk_is_poll) {
            cpu_ip_set(ip);
            cpu_service_events(1);
            ip = cpu_ip_get();
            if (left == 0) {
                evt = EVENT_POLL_INTERVAL;
                chunk_size = EVENT_POLL_INTERVAL;
                break;
            }
            if (left >= EVENT_POLL_INTERVAL) {
                chunk_size = EVENT_POLL_INTERVAL;
                left -= EVENT_POLL_INTERVAL;
                chunk_is_poll = 1;
            } else {
                chunk_size = left;
                left = 0;
                chunk_is_poll = 0;
                poll_saved = EVENT_POLL_INTERVAL - chunk_size;
            }
            evt = chunk_size;
            continue;
        } else {
            evt = poll_saved;
            break;
        }
    }
    cpu_ip_set(ip);
    cpu_flags_to_regs();
    event_countdown = evt;
}

static void cpu_service_events(int poll_due)
{
if (poll_due) {
    g_pit_accum += emu_sound_pit_ticks();
    if (g_pit_accum > 1)
        g_pit_accum = 1;
    // A handler that never returns to the interrupted CS:IP (guest
    // crash) must not block the timer forever.
    if (g_host_state & HOST_IRQ0) {
        if ((millis() - g_irq0_ms) > 20)
            g_host_state &= (unsigned char)~HOST_IRQ0;
    }

    // === Video / GUI Tick (render dirty regions) ===
    if (__builtin_expect(!--gfx_countdown, 0)) {
        gfx_countdown = GFX_EVENT_DELAY;
        emu_video_tick();
    }
}

// Trap flag handling
if (__builtin_expect(trap_flag != 0, 0))
    pc_interrupt(1);
trap_flag = (g_flags & XF_TF) ? 1 : 0;

// A "safe point" (no segment/REP prefix pending, guest interrupts
// enabled, no host callback in flight) is only needed when a timer or
// device IRQ is due, or when the input poll comes up. Other
// instructions skip the five flag loads entirely.
int safe = 0;
if (__builtin_expect((g_pit_accum | g_irq_pending | (uint32_t)poll_due) != 0, 0)) {
    safe = __builtin_expect(!seg_override_en && !rep_override_en &&
                            (g_flags & XF_IF) && !(g_flags & XF_TF) &&
                            !(g_host_state & HOST_MOUSE) && !g_intr_shadow, 1);

    // 8253 IRQ0: deliver the single pending tick per safe point. BIOS
    // INT 0Ah scales the real 18.2 Hz BDA counter from the RTC and
    // chains INT 8. Never re-enter the handler: the emulated CPU is
    // far too slow to service a 7-22 kHz sound ISR that re-enables
    // interrupts early, so ticks keep being dropped until the guest
    // is back at the interrupted instruction.
    if (safe && g_pit_accum && !(g_host_state & HOST_IRQ0) && --irq0_gate <= 0) {
        irq0_gate = 16;
        g_pit_accum--;
        g_irq0_ret_cs = regs16[REG_CS];
        g_irq0_ret_ip = reg_ip;
        g_irq0_ms = millis();
        g_host_state |= HOST_IRQ0;
        pc_interrupt(0x0A);
        safe = 0;
    }

    // Pending hardware IRQs (SB DMA uses IRQ5/IRQ7).
    if (__builtin_expect(safe && g_irq_pending != 0, 0)) {
        uint32_t p = g_irq_pending;
        int irq = 0;
        while (!(p & 1u)) { p >>= 1; irq++; }
        g_irq_pending &= ~(1u << irq);
        pc_interrupt((unsigned char)(irq < 8 ? 8 + irq : 0x70 + irq - 8));
        safe = 0;
    }
}

// Host input (keyboard queue, PS/2 IRQ12, INT 33h callback): the
// three helper calls cost more than a guest instruction, so they ride
// the same 64-instruction event as the timer.
if (__builtin_expect(poll_due, 0)) {
    // Keyboard: deliver a make code through BIOS INT 9.
    if (safe) {
        unsigned char ka, ks;
        if (__builtin_expect(plat_kbd_pop(&ka, &ks) != 0, 0)) {
            mem_write8_fast(0x4A6, ka);
            g_kbd_last_scan = ks;
            update_kbd_flags(ks);
            pc_interrupt(9);
            safe = 0;
        }
    }

    // PS/2 IRQ12 / INT 33h callbacks.
    if (__builtin_expect(safe && emu_mouse_ps2_ready(), 0))
        mouse_inject_ps2();
    else if (safe && emu_mouse_cb_ready())
        mouse_inject_cb();
}
    event_recompute();
}

// ============================================================================
// CPU snapshot
// ============================================================================
#define CPU_STATE_BYTES 96

uint32_t cpu_state_size(void)
{
    return CPU_STATE_BYTES;
}

void cpu_state_save(unsigned char *buf)
{
    memset(buf, 0, CPU_STATE_BYTES);
    cpu_flags_to_regs();
    memcpy(buf, regs8, REGS_SIZE);
    buf[64] = (unsigned char)(reg_ip & 0xFF);
    buf[65] = (unsigned char)(reg_ip >> 8);
    buf[66] = seg_override_en;
    buf[67] = rep_override_en;
    buf[68] = trap_flag;
    buf[69] = int8_asap;
    buf[70] = io_hi_lo;
    buf[72] = (unsigned char)(seg_override & 0xFF);
    buf[73] = (unsigned char)(seg_override >> 8);
    memcpy(buf + 76, &event_countdown, 4);
    memcpy(buf + 80, &gfx_countdown, 4);
    memcpy(buf + 84, &g_irq_pending, 4);
    memcpy(buf + 88, &g_pit_accum, 4);
}

void cpu_state_load(const unsigned char *buf)
{
    memcpy(regs8, buf, REGS_SIZE);
    cpu_flags_from_regs();
    reg_ip = (unsigned short)(buf[64] | (buf[65] << 8));
    seg_override_en = buf[66];
    rep_override_en = buf[67];
    trap_flag = buf[68];
    int8_asap = buf[69];
    io_hi_lo = buf[70];
    seg_override = (unsigned short)(buf[72] | (buf[73] << 8));
    g_ccm.segovr_base = g_ccm.segb[seg_override & 15u];
    memcpy(&event_countdown, buf + 76, 4);
    memcpy(&gfx_countdown, buf + 80, 4);
    if (gfx_countdown > GFX_EVENT_DELAY)     // clamp snapshots from older builds
        gfx_countdown = GFX_EVENT_DELAY;
    memcpy(&g_irq_pending, buf + 84, 4);
    memcpy(&g_pit_accum, buf + 88, 4);
    g_host_state &= (unsigned char)~HOST_MOUSE;
    g_host_state &= (unsigned char)~HOST_IRQ0;
    g_intr_shadow = 0;
    g_kbd_last_scan = 0;
    event_recompute();
}
