// ============================================================================
// IS62WV51216 (512K x 16 = 1 MB) on FMC chip select NE3
// ----------------------------------------------------------------------------
// Schematic (board.pdf): FSMC_D0..D15, FSMC_A0..A18, FSMC_NWE/NOE,
// FSMC_NBL0/NBL1 and FSMC_NE3 (PG10). The FMC maps NE3 to 0x68000000, and a
// 16-bit memory puts FMC_A0 on HADDR[1], so guest byte addresses map 1:1.
//
// The timing registers are not hard-coded: this board proved slower than the
// reference design (a 36 ns NWE pulse silently lost writes, which made the
// emulated guest execute garbage), so the firmware trains them at boot with a
// pattern probe and keeps a two-cycle margin.
// ============================================================================
#include "board.h"
#include "bsp_sram.h"
#include "mem_map.h"

// Bank configuration shared by every trial.
#define SRAM_BCR_BASE (FMC_BCR_MBKEN | FMC_BCR_MTYP_SRAM | FMC_BCR_MWID_16 | \
                       FMC_BCR_FACCEN | FMC_BCR_WREN | FMC_BCR_EXTMOD)

// Search range and safety margin, in HCLK cycles. One cycle is only 4.63 ns at
// 216 MHz, so a single cycle of margin is much thinner than it was at 168 MHz;
// use two cycles on both the data phase and the address setup, and give the
// shared FMC data bus two turnaround cycles before the next access.
#define SRAM_DS_MAX    15
#define SRAM_DS_MIN    1
#define SRAM_AS_START  3
#define SRAM_AS_MIN    0
#define SRAM_AS_MAX    15
#define SRAM_DS_MARGIN 2
#define SRAM_AS_MARGIN 2
#define SRAM_BUSTURN   2

// Minimum write data-phase length taken from the SRAM's tWP (~45 ns). The
// probe alone is not trustworthy here: it writes and reads back immediately,
// and the bus turnaround after the write (BUSTURN) gives the cell extra
// recovery time. A short NWE pulse can therefore pass the probe and still be
// far below the datasheet limit - at 216 MHz the +2 margin landed on DATAST=5
// (28 ns) because the probe accepted DATAST=3. Clamp the trained value.
static int sram_wd_min(void)
{
    uint32_t mhz = board_sysclk_hz() / 1000000u;
    if (!mhz)
        mhz = 168u;
    uint32_t cycles = (45u * mhz + 999u) / 1000u;   // tWP in HCLK cycles
    if (cycles < 2u)
        cycles = 2u;
    return (int)cycles - 1;                         // DATAST value
}

// Probe window: 32 KB crosses eight 4 KB blocks. Combined with four different
// data patterns and a full-chip verify afterwards this screens marginal cells
// much harder than the old 16 KB / two-pattern probe, while keeping the boot
// delay around a few hundred milliseconds.
#define TRAIN_BYTES 0x8000u
#define TRAIN_WORDS (TRAIN_BYTES / 2u)
#define PROBE_VARIANTS 4

static sram_info_t g_info = { SRAM_AS_START, 10, SRAM_AS_START, 10, 0, 0 };
static int g_sram_ok = -1;

static void fmc_af(GPIO_TypeDef *port, uint32_t pin)
{
    board_pin_t p = { port, (uint8_t)pin };
    gpio_config(p, GPIO_MODE_AF, GPIO_PULL_NONE, 0, 3, 12);
}

static void fmc_gpio_init(void)
{
    // Address bus A0-A18
    for (int i = 0; i <= 5; i++)   fmc_af(GPIOF, i);      // A0-A5
    for (int i = 12; i <= 15; i++) fmc_af(GPIOF, i);      // A6-A9
    for (int i = 0; i <= 5; i++)   fmc_af(GPIOG, i);      // A10-A15
    fmc_af(GPIOD, 11); fmc_af(GPIOD, 12); fmc_af(GPIOD, 13); // A16-A18

    // Data bus D0-D15
    fmc_af(GPIOD, 14); fmc_af(GPIOD, 15);                 // D0-D1
    fmc_af(GPIOD, 0);  fmc_af(GPIOD, 1);                  // D2-D3
    for (int i = 7; i <= 15; i++) fmc_af(GPIOE, i);       // D4-D12
    fmc_af(GPIOD, 8); fmc_af(GPIOD, 9); fmc_af(GPIOD, 10); // D13-D15

    // Control
    fmc_af(GPIOE, 0); fmc_af(GPIOE, 1);                   // NBL0/NBL1
    fmc_af(GPIOD, 5);                                     // NWE
    fmc_af(GPIOD, 4);                                     // NOE
    fmc_af(GPIOG, 10);                                    // NE3
}

// Apply one timing set. The bank is disabled while the registers change, as the
// reference manual requires for NOR/PSRAM banks.
static void sram_apply(int ra, int rd, int wa, int wd)
{
    FMC_BCR3 = SRAM_BCR_BASE & ~FMC_BCR_MBKEN;
    (void)FMC_BCR3;
    FMC_BTR3 = FMC_BTR_ADDSET(ra) | FMC_BTR_ADDHLD(0) | FMC_BTR_DATAST(rd) |
               FMC_BTR_BUSTURN(SRAM_BUSTURN) | FMC_BTR_ACCMOD(0);
    FMC_BWTR3 = FMC_BTR_ADDSET(wa) | FMC_BTR_ADDHLD(0) | FMC_BTR_DATAST(wd) |
                FMC_BTR_BUSTURN(SRAM_BUSTURN) | FMC_BTR_ACCMOD(0);
    FMC_BCR3 = SRAM_BCR_BASE;
    (void)FMC_BCR3;
}

int sram_init(void)
{
    RCC_AHB3ENR |= RCC_AHB3ENR_FMCEN;
    (void)RCC_AHB3ENR;

    fmc_gpio_init();

    // Conservative starting point; sram_train() walks it down.
    sram_apply(SRAM_AS_START, 10, SRAM_AS_START, 10);
    return 0;
}

// ---------------------------------------------------------------------------
// Pattern helpers
// ---------------------------------------------------------------------------
static inline uint16_t train_pat(uint32_t i)
{
    return (uint16_t)((i * 2654435761u) >> 13);
}

// Four independent patterns: an address hash and its complement, plus a second
// multiplicative hash and its complement. Different data-line mixes make a
// short write pulse or a marginal read visible instead of pattern-dependent.
static inline uint16_t probe_pat(uint32_t i, int variant)
{
    switch (variant) {
    case 1:
        return (uint16_t)~train_pat(i);
    case 2:
        return (uint16_t)(i * 0x9E37u);
    case 3:
        return (uint16_t)~(uint16_t)(i * 0x9E37u);
    default:
        return train_pat(i);
    }
}

// Write a run, then read it back in separate bursts, cycling through all
// patterns: a short NWE pulse shows up as a wrong word on the way back, a
// marginal read as a mismatch even when every write landed.
static int sram_probe(void)
{
    volatile uint16_t *w = (volatile uint16_t *)EXT_SRAM_BASE;

    for (int v = 0; v < PROBE_VARIANTS; v++) {
        for (uint32_t i = 0; i < TRAIN_WORDS; i++)
            w[i] = probe_pat(i, v);
        for (uint32_t i = 0; i < TRAIN_WORDS; i++)
            if (w[i] != probe_pat(i, v))
                return -1;
    }

    return 0;
}

// ---------------------------------------------------------------------------
// Bandwidth measurement (DWT cycle counter; falls back to millis)
// ---------------------------------------------------------------------------
static uint32_t cyc_now(void)
{
    static int dwt_ok = -1;
    if (dwt_ok < 0) {
        DEMCR |= CoreDebug_DEMCR_TRCENA;
        DWT_CYCCNT = 0;
        DWT_CTRL |= 1u;
        dwt_ok = (DWT_CTRL & 1u) ? 1 : 0;
    }
    if (dwt_ok)
        return DWT_CYCCNT;
    return millis() * (board_sysclk_hz() / 1000u);
}

// bytes per second, expressed in MB/s with the HCLK in MHz.
static uint16_t sram_mbs(uint32_t bytes, uint32_t cycles)
{
    uint32_t mhz = board_sysclk_hz() / 1000000u;
    if (!cycles)
        return 0;
    uint32_t v = (bytes * mhz) / cycles;
    return (uint16_t)(v > 0xFFFFu ? 0xFFFFu : v);
}

static void sram_measure(sram_info_t *inf)
{
    volatile uint16_t *w = (volatile uint16_t *)EXT_SRAM_BASE;
    const uint32_t words = 0x10000u;                 // 128 KB
    uint32_t sum = 0, t0, dt;

    t0 = cyc_now();
    for (uint32_t i = 0; i < words; i++)
        sum += w[i];
    dt = cyc_now() - t0;
    inf->read_mbs = sram_mbs(words * 2u, dt);

    t0 = cyc_now();
    for (uint32_t i = 0; i < words; i++)
        w[i] = (uint16_t)(sum + i);
    dt = cyc_now() - t0;
    inf->write_mbs = sram_mbs(words * 2u, dt);
}

// ---------------------------------------------------------------------------
// Training
// ---------------------------------------------------------------------------
// Walk DATAST down from the slowest setting; the first failure means the limit
// was passed, so the last passing value is the fastest reliable one. A fixed
// margin is added on top, then the write pulse is trained with the read timing
// already fixed. ADDSET has a small effect and is trained last.
int sram_train(void)
{
    int as = SRAM_AS_START;
    int rd = SRAM_DS_MAX;
    int wd = SRAM_DS_MAX;

    for (int d = SRAM_DS_MAX; d >= SRAM_DS_MIN; d--) {
        sram_apply(as, rd, as, d);
        if (sram_probe() != 0)
            break;
        wd = d;
    }
    wd += SRAM_DS_MARGIN;
    {
        int wd_min = sram_wd_min();
        if (wd < wd_min)
            wd = wd_min;
    }
    if (wd > SRAM_DS_MAX) wd = SRAM_DS_MAX;

    for (int d = SRAM_DS_MAX; d >= SRAM_DS_MIN; d--) {
        sram_apply(as, d, as, wd);
        if (sram_probe() != 0)
            break;
        rd = d;
    }
    rd += SRAM_DS_MARGIN;
    if (rd > SRAM_DS_MAX) rd = SRAM_DS_MAX;

    int as_ok = SRAM_AS_START;
    for (int a = SRAM_AS_START; a >= SRAM_AS_MIN; a--) {
        sram_apply(a, rd, a, wd);
        if (sram_probe() != 0)
            break;
        as_ok = a;
    }
    as = as_ok + SRAM_AS_MARGIN;
    if (as > SRAM_AS_MAX) as = SRAM_AS_MAX;
    if (as < SRAM_AS_MIN) as = SRAM_AS_MIN;

    sram_apply(as, rd, as, wd);

    // The fast probe is still a sample; verify the whole chip and back the
    // timings off until it passes for real. A warm reset can land on a
    // slightly different silicon state, so a timing that only passed the short
    // probe is not trusted at boot.
    int ok = sram_test();
    for (int tries = 0; ok != 0 && tries < 8; tries++) {
        if (wd < SRAM_DS_MAX)
            wd++;
        else if (rd < SRAM_DS_MAX)
            rd++;
        else if (as < SRAM_AS_MAX)
            as++;
        else
            break;
        sram_apply(as, rd, as, wd);
        ok = sram_test();
    }

    // Last resort: slowest address/data phases. A boot that is a little slower
    // is better than a guest that executes a corrupted boot sector and runs
    // away into video RAM.
    if (ok != 0) {
        as = SRAM_AS_MAX;
        rd = SRAM_DS_MAX;
        wd = SRAM_DS_MAX;
        sram_apply(as, rd, as, wd);
        (void)sram_test();
    }

    g_info.r_addset = (uint8_t)as;
    g_info.r_datast = (uint8_t)rd;
    g_info.w_addset = (uint8_t)as;
    g_info.w_datast = (uint8_t)wd;
    if (g_sram_ok == 0)
        sram_measure(&g_info);
    return g_sram_ok;
}

const sram_info_t *sram_info(void)
{
    return &g_info;
}

// Destructive pattern test over the whole 1 MB (guest memory is cleared by
// mem_init() right after this, so nothing is lost). A single word written and
// read back at one address says nothing about a short NWE pulse or a marginal
// read; writing and verifying several address-dependent patterns over the
// whole span does. The first read pass is repeated so a cell that only loses
// its charge/content between two reads is caught too.
int sram_test(void)
{
    volatile uint16_t *w = (volatile uint16_t *)EXT_SRAM_BASE;
    const uint32_t words = EXT_SRAM_SIZE / 2u;    // 512K words = 1 MB
    static const uint32_t windows[8] = {
        0x00000u, 0x20000u, 0x40000u, 0x60000u,
        0x80000u, 0xA0000u, 0xC0000u, 0xE0000u
    };

    g_sram_ok = -1;

    for (uint32_t i = 0; i < words; i++)
        w[i] = train_pat(i);
    for (int pass = 0; pass < 2; pass++)
        for (uint32_t i = 0; i < words; i++)
            if (w[i] != train_pat(i))
                return g_sram_ok;

    for (uint32_t i = 0; i < words; i++)
        w[i] = (uint16_t)~train_pat(i);
    for (uint32_t i = 0; i < words; i++)
        if (w[i] != (uint16_t)~train_pat(i))
            return g_sram_ok;

    // 32-bit accesses in windows spread over the chip. The code-cache copy and
    // memcpy paths use them, and the FMC turns each one into two back-to-back
    // 16-bit cycles; a timing that only passes single 16-bit accesses can fail
    // here.
    for (int b = 0; b < 8; b++) {
        volatile uint32_t *dw =
            (volatile uint32_t *)(EXT_SRAM_BASE + windows[b]);
        uint32_t base = windows[b] / 2u;
        for (uint32_t i = 0; i < 2048u; i++) {
            uint32_t lo = train_pat(base + 2u * i);
            uint32_t hi = train_pat(base + 2u * i + 1u);
            dw[i] = lo | (hi << 16);
        }
        for (uint32_t i = 0; i < 2048u; i++) {
            uint32_t lo = train_pat(base + 2u * i);
            uint32_t hi = train_pat(base + 2u * i + 1u);
            if (dw[i] != (lo | (hi << 16)))
                return g_sram_ok;
        }
    }

    // Walking-one data pattern in eight 2 KB windows spread over the chip:
    // each data line is exercised both high and low at every location.
    for (int b = 0; b < 8; b++) {
        uint32_t base = windows[b] / 2u;
        for (int bit = 0; bit < 16; bit++)
            for (uint32_t i = 0; i < 64; i++)
                w[base + (uint32_t)bit * 64u + i] = (uint16_t)(1u << bit);
        for (int bit = 0; bit < 16; bit++)
            for (uint32_t i = 0; i < 64; i++)
                if (w[base + (uint32_t)bit * 64u + i] != (uint16_t)(1u << bit))
                    return g_sram_ok;
    }

    // Byte lanes through NBL0/NBL1, plus the power-of-two patterns, at the
    // same spread-out addresses.
    static const uint16_t pat[4] = { 0x5555, 0xAAAA, 0x0000, 0xFFFF };
    for (int b = 0; b < 8; b++) {
        volatile uint16_t *p = (volatile uint16_t *)(EXT_SRAM_BASE + windows[b]);
        volatile uint8_t *bytes = (volatile uint8_t *)p;
        for (int i = 0; i < 4; i++) {
            *p = pat[i];
            if (*p != pat[i])
                return g_sram_ok;
            bytes[1] = 0x12;
            bytes[0] = 0x34;
            if (bytes[0] != 0x34 || bytes[1] != 0x12)
                return g_sram_ok;
        }
    }
    g_sram_ok = 0;
    return 0;
}

int sram_present(void)
{
    return g_sram_ok == 0;
}
