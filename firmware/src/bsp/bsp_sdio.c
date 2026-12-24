// ============================================================================
// TF card on the SDIO peripheral (4-bit, up to 16 MHz)
// ----------------------------------------------------------------------------
// The socket is wired to the SDIO pins (CLK = PC12, CMD = PD2, D0..D3 =
// PC8..PC11), so the same card can be driven either by SDIO or by bit-banged
// SPI. SDIO is tried first because it is roughly two orders of magnitude
// faster; SPI stays as a fallback.
//
// Three details decide whether SDIO works at all on the STM32F4:
//
//  1. Every command must clear SDIO_ICR first and must not be issued while
//     CMDACT is still set. Writing SDIO_CMD with the command/path state machine
//     busy silently drops the command, and CMDACT then stays set forever - the
//     exact symptom of the first bring-up attempt.
//  2. WAITRESP must match the response type (0 = none for CMD0, 1 = 48-bit,
//     3 = 136-bit). Setting WAITINT/WAITPEND waits for a data-path event that
//     never arrives on a plain command, which also wedges CMDACT.
//  3. R3 (ACMD41, and the OCR read) carries no CRC, so the peripheral sets
//     CCRCFAIL even for a good response. It has to be accepted, not retried.
//
// CMD/DAT are open-drain during responses, so every SDIO pin is configured with
// its pull-up enabled.
// ============================================================================
#include "board.h"
#include "bsp_sdcard.h"
#include "../mem_map.h"

#define CLKDIV_INIT   118u          // 48 MHz / (118 + 2) = 400 kHz
#define CLKDIV_RUN    1u            // 48 MHz / (1 + 2)   = 16 MHz
// Blocks read to prove a clock before it is accepted. 512 KB takes ~50 ms at
// 24 MHz; a divider that cannot sustain it is rejected at boot instead of
// failing in the middle of a disk access later.
#define SDIO_CONFIRM_BLOCKS 1024u
// Transfer size used by training: 64 blocks = 32 KB per command pair. The old
// 4-block (2 KB) chunks spent more than half of the time in CMD12/restart
// overhead, which made 24 MHz 4-bit look like a 5 MB/s bus.
#define SDIO_CHUNK_BLOCKS  64u
#define SDIO_QUICK_BLOCKS  64u
#define SDIO_HS_CLK_KHZ    48000u
// CMD6 (SWITCH_FUNC): bit31 = set/check mode, one nibble per function group
// (group 1 = low nibble), 0xF = no change. Group 1 function 1 = high speed.
#define SDIO_SWITCH_CHECK_HS  0x00FFFFF0u
#define SDIO_SWITCH_SET_HS    0x80FFFFF1u
#define SDIO_SWITCH_SET_DEF   0x80FFFFF0u

// Runtime scratch for speed training/confirmation. External SRAM's first
// 32 KB (guest page 0 is backed by internal hot_low, so these physical bytes
// are never mapped to the guest) stays valid after boot, unlike g_hot_low.
// Using it makes sd_init() safe to call for runtime error recovery without
// overwriting the guest IVT/BDA.
static uint8_t *sdio_train_buf(void)
{
    return (uint8_t *)EXT_SRAM_BASE;
}

static int g_ready;
static int g_sdhc;
static int g_wide;
static int g_step;                  // failing step, see bsp_sdio.h
static uint32_t g_sta;              // SDIO->STA captured at the failure
static uint32_t g_r8;               // CMD8 response
static uint32_t g_rca;              // relative card address (for ACMD6)
static uint32_t g_resp[4];
static uint8_t g_clkdiv = CLKDIV_RUN;
static int g_train_clk_khz;
static uint32_t g_train_kbps;
static int g_dma_broken;
static int g_dma_fail;
static int g_no_dma;                // set while speed training runs on PIO
static int g_hs_mode;               // card switched to CMD6 high-speed timing
static int g_speed_cap_khz = SDIO_HS_CLK_KHZ;

static int sdio_switch_func(uint32_t arg, uint8_t *status);

// Runtime write failures can lower the negotiated SDIO speed one rung without
// a power cycle. sd_init()/sdio_train() then re-negotiate at or below this cap.
void sdio_set_speed_cap(int khz)
{
    if (khz < 0)
        khz = 0;
    g_speed_cap_khz = khz;
}

int sdio_speed_cap(void)
{
    return g_speed_cap_khz;
}

// ---------------------------------------------------------------------------
// Command path
// ---------------------------------------------------------------------------
static int sdio_wait_cmd_idle(void)
{
    uint32_t t = 2000000u;
    while ((SDIO->STA & SDIO_STA_CMDACT) && --t) { }
    return t ? 0 : -1;
}

// resp: 0 = no response, 1 = 48-bit, 3 = 136-bit.
static int sdio_cmd(uint8_t idx, uint32_t arg, uint32_t resp, int allow_crc_fail)
{
    if (sdio_wait_cmd_idle() != 0) {
        g_step = 90;
        g_sta = SDIO->STA;
        return -1;
    }

    SDIO->ICR = SDIO_ICR_ALL;       // drop every sticky flag from the last one
    SDIO->ARG = arg;
    SDIO->CMD = SDIO_CMD_CMDINDEX(idx) | SDIO_CMD_WAITRESP(resp) |
                SDIO_CMD_CPSMEN;

    uint32_t t = 4000000u;
    for (;;) {
        uint32_t sta = SDIO->STA;
        if (sta & (SDIO_STA_CMDREND | SDIO_STA_CMDSENT))
            break;
        if (sta & SDIO_STA_CTIMEOUT) {
            g_step = 91;
            g_sta = sta;
            return -1;
        }
        if (sta & SDIO_STA_CCRCFAIL) {
            if (allow_crc_fail)
                break;              // R3 has no CRC: the response is still good
            g_step = 92;
            g_sta = sta;
            return -1;
        }
        if (!--t) {
            g_step = 93;
            g_sta = sta;
            return -1;
        }
    }

    g_resp[0] = SDIO->RESP1;
    g_resp[1] = SDIO->RESP2;
    g_resp[2] = SDIO->RESP3;
    g_resp[3] = SDIO->RESP4;
    SDIO->ICR = SDIO_ICR_ALL;
    return 0;
}

// ---------------------------------------------------------------------------
// Init
// ---------------------------------------------------------------------------
static void sdio_pins_init(void)
{
    board_pin_t clk  = PIN_SDIO_CLK;
    board_pin_t cmd  = PIN_SDIO_CMD;
    // CMD and DAT are open drain during responses: the pull-up is not optional.
    gpio_config(clk, GPIO_MODE_AF, GPIO_PULL_NONE, 0, 3, 12);
    gpio_config(cmd, GPIO_MODE_AF, GPIO_PULL_UP, 0, 3, 12);
    board_pin_t d0 = PIN_SDIO_D0, d1 = PIN_SDIO_D1;
    board_pin_t d2 = PIN_SDIO_D2, d3 = PIN_SDIO_D3;
    gpio_config(d0, GPIO_MODE_AF, GPIO_PULL_UP, 0, 3, 12);
    gpio_config(d1, GPIO_MODE_AF, GPIO_PULL_UP, 0, 3, 12);
    gpio_config(d2, GPIO_MODE_AF, GPIO_PULL_UP, 0, 3, 12);
    gpio_config(d3, GPIO_MODE_AF, GPIO_PULL_UP, 0, 3, 12);
}

static void sdio_set_clock(uint32_t div)
{
    g_clkdiv = (uint8_t)div;
    SDIO->CLKCR = SDIO_CLKCR_CLKDIV(div) | SDIO_CLKCR_CLKEN |
                  (g_wide ? SDIO_CLKCR_WIDBUS_4 : 0);
}

int sdio_init(void)
{
    int was_hs = g_hs_mode;
    g_ready = 0;
    g_sdhc = 0;
    g_wide = 0;
    g_step = 0;
    g_sta = 0;
    g_r8 = 0;
    g_rca = 0;
    g_dma_broken = 0;
    g_dma_fail = 0;
    g_hs_mode = 0;

    // DMA2 stream 3/6 are used for SDIO RX/TX; the clock is otherwise unused.
    RCC_AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    (void)RCC_AHB1ENR;

    RCC_APB2ENR |= RCC_APB2ENR_SDIOEN;
    (void)RCC_APB2ENR;

    sdio_pins_init();

    SDIO->POWER = SDIO_POWER_PWRCTRL(3);
    SDIO->MASK = 0;
    SDIO->ICR = SDIO_ICR_ALL;
    // 400 kHz for identification; the clock also supplies the >= 74 clocks the
    // card needs before CMD0. Give a card that the reset button interrupted
    // mid-write time to finish its internal programming.
    sdio_set_clock(CLKDIV_INIT);
    delay_ms(50);

    // CMD0: GO_IDLE_STATE, no response. Retry: a card interrupted mid-write
    // can stay busy for a few hundred milliseconds.
    int idle = -1;
    for (int i = 0; i < 10; i++) {
        if (sdio_cmd(0, 0, 0, 0) == 0) {
            idle = 0;
            break;
        }
        delay_ms(50);
    }
    if (idle != 0) { g_step = 1; return -1; }
    delay_ms(5);

    // CMD8: interface condition. A v1 card does not answer, which is fine.
    int v2 = 0;
    if (sdio_cmd(8, 0x1AA, 1, 0) == 0) {
        g_r8 = g_resp[0];
        if ((g_r8 & 0xFFFu) == 0x1AAu)
            v2 = 1;
    }

    // ACMD41: wait until the card leaves the idle state.
    uint32_t arg = v2 ? 0x40FF8000u : 0x00FF8000u;
    int ok = 0;
    for (int i = 0; i < 200; i++) {
        if (sdio_cmd(55, 0, 1, 0) != 0) { g_step = 2; return -1; }
        if (sdio_cmd(41, arg, 1, 1) != 0) { g_step = 3; return -1; }
        if (g_resp[0] & 0x80000000u) { ok = 1; break; }
        delay_ms(5);
    }
    if (!ok) { g_step = 3; return -1; }
    g_sdhc = (g_resp[0] >> 30) & 1;

    // CID, then RCA.
    if (sdio_cmd(2, 0, 3, 0) != 0) { g_step = 4; return -1; }
    if (sdio_cmd(3, 0, 1, 0) != 0) { g_step = 5; return -1; }
    uint32_t rca = (g_resp[0] >> 16) & 0xFFFFu;
    if (!rca) { g_step = 6; return -1; }
    g_rca = rca;

    // Select the card; R1b leaves DAT0 busy for a moment.
    if (sdio_cmd(7, rca << 16, 1, 0) != 0) { g_step = 8; return -1; }
    delay_ms(2);

    // 4-bit bus, then 512-byte block length.
    if (sdio_cmd(55, rca << 16, 1, 0) != 0) { g_step = 9; return -1; }
    if (sdio_cmd(6, 2, 1, 0) == 0)
        g_wide = 1;
    if (sdio_cmd(16, 512, 1, 0) != 0) { g_step = 11; return -1; }

    // A soft re-init (runtime recovery) does not power-cycle the card. If we
    // had switched it to HS timing, put it back to default speed before the
    // clock scan so a slower cap is honored cleanly.
    if (was_hs) {
        uint8_t status[64];
        (void)sdio_switch_func(SDIO_SWITCH_SET_DEF, status);
        g_step = 0;
        g_sta = 0;
    }

    // Everything is set up: go to the transfer clock.
    SDIO->ICR = SDIO_ICR_ALL;
    sdio_set_clock(CLKDIV_RUN);
    SDIO->DTIMER = 0x00FFFFFFu;
    delay_ms(2);

    g_ready = 1;
    return 0;
}

// ---------------------------------------------------------------------------
// Data path
// ---------------------------------------------------------------------------
// The SDIO FIFO is 16 words (the half flags guarantee at least 8 words to
// read or write). Burst PIO waits for RXFIFOHF / TXFIFOHE and moves 8 words
// per status poll; polling one word per SDIO->STA read needed several APB2
// accesses per word and would not keep up with the 48 MHz high-speed clock.
// DMA2 (RX = stream 3, TX = stream 6, channel 4) moves whole block sequences
// without the CPU; PIO stays as the fallback for buffers the DMA cannot reach
// (CCM) and as a safety net if DMA fails.
#define SDIO_DATA_ERR (SDIO_STA_DTIMEOUT | SDIO_STA_DCRCFAIL | \
                       SDIO_STA_TXUNDERR | SDIO_STA_RXOVERR)

static int sdio_buf_dma_ok(const uint8_t *buf)
{
    uint32_t a = (uint32_t)buf;
    if (a & 3u)
        return 0;
    // DMA reaches SRAM1/2/3 and the FMC SRAM, but not CCM (0x10000000).
    if (a >= 0x20000000u && a < 0x20030000u)
        return 1;
    if (a >= 0x68000000u && a < 0x68100000u)
        return 1;
    return 0;
}

// Wait for one SDIO status flag; bail out on any data error or timeout.
// Returns 1 when the flag arrived, 0 with *err_sta set otherwise.
static int sdio_wait_sta(uint32_t flag, uint32_t *err_sta)
{
    uint32_t t = 4000000u;
    for (;;) {
        uint32_t sta = SDIO->STA;
        if (sta & SDIO_DATA_ERR) {
            *err_sta = sta;
            return 0;
        }
        if (sta & flag)
            return 1;
        if (!--t) {
            *err_sta = sta;
            return 0;
        }
    }
}

static int sdio_fifo_read(uint32_t *dst, uint32_t words, uint32_t *err_sta)
{
    while (words >= 8u) {
        if (!sdio_wait_sta(SDIO_STA_RXFIFOHF, err_sta))
            return -1;
        for (int i = 0; i < 8; i++)
            dst[i] = SDIO->FIFO;
        dst += 8;
        words -= 8u;
    }
    while (words) {
        if (!sdio_wait_sta(SDIO_STA_RXDAVL, err_sta))
            return -1;
        *dst++ = SDIO->FIFO;
        words--;
    }
    return 0;
}

static int sdio_fifo_write(const uint32_t *src, uint32_t words, uint32_t *err_sta)
{
    while (words) {
        uint32_t chunk = words >= 8u ? 8u : words;
        if (!sdio_wait_sta(SDIO_STA_TXFIFOHE, err_sta))
            return -1;
        for (uint32_t i = 0; i < chunk; i++)
            SDIO->FIFO = *src++;
        words -= chunk;
    }
    return 0;
}

// Stop a data transfer with CMD12. Used when CMD23 was not accepted (older
// byte-addressed cards) and to abort a failed transfer. A card can be busy for
// a moment after a failed block, so retry the stop command; keep the original
// error code instead of letting the abort's timeout (e91) overwrite it.
// There is no artificial delay before the first CMD12: the card keeps
// streaming until it sees CMD12, so every microsecond spent here wastes bus
// time (the old 50 us delay burned ~1-2 extra blocks per 2 KB chunk).
static void sdio_stop_transfer(void)
{
    int saved = g_step;
    SDIO->DCTRL = 0;
    for (int i = 0; i < 3; i++) {
        if (sdio_cmd(12, 0, 1, 0) == 0)
            break;
        delay_us(100);
    }
    SDIO->ICR = SDIO_ICR_ALL;
    g_step = saved;
}

// After a write the card holds DAT0 busy while programming its flash. Poll
// CMD13 until READY_FOR_DATA is set, otherwise the next data command would
// race the busy period and time out.
static int sdio_wait_ready(void)
{
    int saved_step = g_step;
    uint32_t saved_sta = g_sta;
    uint32_t deadline = millis() + 2000u;

    for (;;) {
        if (sdio_cmd(13, g_rca << 16, 1, 0) == 0 &&
            (g_resp[0] & 0x00000100u)) {          // READY_FOR_DATA
            g_step = saved_step;
            g_sta = saved_sta;
            return 0;
        }
        // Do not hammer CMD13 back-to-back while the card programs a block.
        delay_us(20);
        if ((int32_t)(millis() - deadline) > 0) {
            g_step = 38;
            g_sta = g_resp[0];
            return -1;
        }
    }
}

// Issue the data command. On SDHC/SDXC multi-block transfers, CMD23
// (SET_BLOCK_COUNT) lets the card stop by itself after `count` blocks, which
// removes both CMD12 and the wait for the card to finish an extra block.
// Cards that reject CMD23 keep the CMD12 stop path.
static int sdio_data_cmd(uint32_t lba, uint32_t count, int write,
                         int *need_stop)
{
    uint32_t addr = g_sdhc ? lba : (lba * 512u);
    uint8_t cmd = (uint8_t)(write ? (count == 1 ? 24 : 25)
                                 : (count == 1 ? 17 : 18));

    *need_stop = (count > 1) ? 1 : 0;
    if (count > 1 && g_sdhc) {
        int saved_step = g_step;
        uint32_t saved_sta = g_sta;
        int ok = (sdio_cmd(23, count, 1, 0) == 0);
        g_step = saved_step;
        g_sta = saved_sta;
        if (ok)
            *need_stop = 0;
        else
            SDIO->ICR = SDIO_ICR_ALL;       // fall back to CMD12 termination
    }

    if (sdio_cmd(cmd, addr, 1, 0) != 0) {
        g_step = write ? 32 : 31;
        return -1;
    }
    return 0;
}

static int sdio_transfer_pio(uint32_t lba, uint8_t *buf, uint32_t count,
                             int write)
{
    uint32_t bytes = count * 512u;
    uint32_t words = bytes / 4u;
    int need_stop = 0;

    SDIO->DCTRL = 0;
    SDIO->ICR = SDIO_ICR_ALL;
    SDIO->DTIMER = 0x00FFFFFFu;
    SDIO->DLEN = bytes;

    // Arm the data path before the command (ST HAL order): at 48 MHz the card
    // can start its data block right after the response and the DPSM must
    // already be waiting for the start bit. sdio_cmd only touches the sticky
    // flags, so DCTRL stays armed across the command.
    SDIO->DCTRL = SDIO_DCTRL_DBLOCKSIZE(9) | SDIO_DCTRL_DTEN |
                  (write ? 0 : SDIO_DCTRL_DTDIR);

    if (sdio_data_cmd(lba, count, write, &need_stop) != 0) {
        SDIO->DCTRL = 0;
        return -1;
    }

    uint32_t err_sta = 0;
    int fifo_err = write
        ? sdio_fifo_write((const uint32_t *)buf, words, &err_sta)
        : sdio_fifo_read((uint32_t *)buf, words, &err_sta);
    if (fifo_err != 0) {
        g_step = 33;
        g_sta = err_sta;
        sdio_stop_transfer();
        return -1;
    }

    uint32_t t = 8000000u;
    while (!(SDIO->STA & SDIO_STA_DATAEND)) {
        uint32_t sta = SDIO->STA;
        if (sta & SDIO_DATA_ERR) {
            g_step = 34;
            g_sta = sta;
            sdio_stop_transfer();
            return -1;
        }
        if (!--t) {
            g_step = 35;
            g_sta = sta;
            sdio_stop_transfer();
            return -1;
        }
    }

    SDIO->DCTRL = 0;
    SDIO->ICR = SDIO_ICR_ALL;

    if (count > 1 && need_stop)
        sdio_stop_transfer();
    if (write && sdio_wait_ready() != 0)
        return -1;
    return 0;
}

// DMA path. The stream is polled (no IRQ): the guest waits for the disk read
// anyway, and polling keeps the driver self-contained.
static int sdio_transfer_dma(uint32_t lba, uint8_t *buf, uint32_t count,
                             int write)
{
    uint32_t bytes = count * 512u;
    uint32_t words = bytes / 4u;
    int need_stop = 0;

    // SDIO_RX = DMA2 stream 3 channel 4, SDIO_TX = DMA2 stream 6 channel 4.
    DMA_Stream_TypeDef *s = &DMA2->S[write ? 6 : 3];
    volatile uint32_t *clr = write ? &DMA2->HIFCR : &DMA2->LIFCR;
    uint32_t tc = write ? DMA_HISR_TCIF6 : DMA_LISR_TCIF3;
    uint32_t err = write ? DMA_HISR_ERR6 : DMA_LISR_ERR3;
    // LIFCR streams 0..3 sit at 0/6/16/22; HIFCR streams 4..7 likewise, so
    // stream 3 clears bits 22..27 and stream 6 clears bits 16..21.
    uint32_t clear_mask = 0x3Fu << (write ? 16 : 22);

    // Stop and reset the stream.
    s->CR &= ~DMA_SxCR_EN;
    uint32_t t = 100000u;
    while ((s->CR & DMA_SxCR_EN) && --t) { }
    *clr = clear_mask;

    SDIO->DCTRL = 0;
    SDIO->ICR = SDIO_ICR_ALL;
    SDIO->DTIMER = 0x00FFFFFFu;
    SDIO->DLEN = bytes;

    // Program the stream before the command so that, once the card starts
    // sending, arming DCTRL is a single register write after the response.
    s->PAR = (uint32_t)&SDIO->FIFO;
    s->M0AR = (uint32_t)buf;
    s->NDTR = words;
    s->FCR = 0;                            // direct mode (no DMA FIFO)
    s->CR = DMA_SxCR_CHSEL(4) | DMA_SxCR_MSIZE_32 | DMA_SxCR_PSIZE_32 |
            DMA_SxCR_MINC | DMA_SxCR_PL_HIGH |
            (write ? DMA_SxCR_DIR_MEM2PER : 0) | DMA_SxCR_EN;
    __asm volatile("dsb" ::: "memory");

    // DMAEN is what makes the SDIO peripheral emit DMA requests at all.
    // Reads arm DPSM + DMA before the command (ST HAL order); writes arm them
    // after the command so the first data cannot leave before the card is
    // ready to receive its blocks.
    if (!write) {
        SDIO->DCTRL = SDIO_DCTRL_DBLOCKSIZE(9) | SDIO_DCTRL_DTEN |
                      SDIO_DCTRL_DMAEN | SDIO_DCTRL_DTDIR;
    }

    if (sdio_data_cmd(lba, count, write, &need_stop) != 0) {
        SDIO->DCTRL = 0;
        s->CR &= ~DMA_SxCR_EN;
        t = 100000u;
        while ((s->CR & DMA_SxCR_EN) && --t) { }
        *clr = clear_mask;
        return -1;
    }

    if (write) {
        SDIO->DCTRL = SDIO_DCTRL_DBLOCKSIZE(9) | SDIO_DCTRL_DTEN |
                      SDIO_DCTRL_DMAEN;
    }

    uint32_t deadline = millis() + 2000u;
    int ok = 1;
    for (;;) {
        uint32_t sta = SDIO->STA;
        uint32_t ds = write ? DMA2->HISR : DMA2->LISR;
        if (sta & SDIO_DATA_ERR) {
            g_step = write ? 34 : 33;
            g_sta = sta;
            ok = 0;
            break;
        }
        if (ds & err) {
            g_step = 36;
            g_sta = ds;
            ok = 0;
            break;
        }
        // Read completion is defined by DATAEND (DCOUNT reached 0). The SDIO
        // raises its DMA request at the FIFO half-full level, so once the
        // wire transfer ends a tail of up to 16 words can remain in the FIFO:
        // NDTR never reaches 0, TC never fires, and requiring TC here turned a
        // perfectly completed read into a 2 s e37 timeout. The stream is
        // stopped after this loop and the tail is drained with PIO below.
        if (!write) {
            if (sta & SDIO_STA_DATAEND)
                break;
        } else if ((ds & tc) && (sta & SDIO_STA_DATAEND)) {
            break;
        }
        if ((int32_t)(millis() - deadline) > 0) {
            g_step = 37;
            g_sta = sta;
            ok = 0;
            break;
        }
    }

    s->CR &= ~DMA_SxCR_EN;
    t = 100000u;
    while ((s->CR & DMA_SxCR_EN) && --t) { }
    *clr = clear_mask;

    if (ok && !write) {
        uint32_t left = s->NDTR;
        if (left > 16u) {
            g_step = 44;                    // DMA stopped far from the end
            g_sta = SDIO->STA;
            ok = 0;
        } else if (left) {
            uint32_t *dst = (uint32_t *)buf + (words - left);
            uint32_t guard = 400000u;
            while (left) {
                uint32_t sta = SDIO->STA;
                if (sta & SDIO_DATA_ERR) {
                    g_step = 33;
                    g_sta = sta;
                    ok = 0;
                    break;
                }
                if (sta & SDIO_STA_RXDAVL) {
                    *dst++ = SDIO->FIFO;
                    left--;
                } else if (!--guard) {
                    g_step = 45;            // tail words never showed in FIFO
                    g_sta = sta;
                    ok = 0;
                    break;
                }
            }
        }
    }

    SDIO->DCTRL = 0;
    SDIO->ICR = SDIO_ICR_ALL;

    if ((count > 1 && need_stop) || !ok)
        sdio_stop_transfer();
    if (ok && write && sdio_wait_ready() != 0)
        ok = 0;
    return ok ? 0 : -1;
}

static int sdio_transfer(uint32_t lba, uint8_t *buf, uint32_t count, int write)
{
    if (!g_no_dma && !g_dma_broken && sdio_buf_dma_ok(buf)) {
        if (sdio_transfer_dma(lba, buf, count, write) == 0) {
            g_dma_fail = 0;
            return 0;
        }
        // Two consecutive DMA failures disable it for this session; the PIO
        // path below still retries this transfer once.
        if (++g_dma_fail >= 2)
            g_dma_broken = 1;
        sdio_stop_transfer();
    }
    return sdio_transfer_pio(lba, buf, count, write);
}

int sdio_read_blocks(uint32_t lba, uint8_t *buf, uint32_t count)
{
    if (!g_ready || !count)
        return -1;
    return sdio_transfer(lba, buf, count, 0);
}

int sdio_write_blocks(uint32_t lba, const uint8_t *buf, uint32_t count)
{
    if (!g_ready || !count)
        return -1;
    return sdio_transfer(lba, (uint8_t *)buf, count, 1);
}

// ---------------------------------------------------------------------------
// Speed training
// ---------------------------------------------------------------------------
// CMD6 returns an R1 response followed by a 64-byte switch-status block.
// DCTRL is armed before the command because the block follows the response;
// the whole block fits in the 32-word FIFO.
static int sdio_switch_func(uint32_t arg, uint8_t *status)
{
    SDIO->DCTRL = 0;
    SDIO->ICR = SDIO_ICR_ALL;
    SDIO->DTIMER = 0x00FFFFFFu;
    SDIO->DLEN = 64u;
    SDIO->DCTRL = SDIO_DCTRL_DBLOCKSIZE(6) | SDIO_DCTRL_DTEN |
                  SDIO_DCTRL_DTDIR;

    if (sdio_cmd(6, arg, 1, 0) != 0) {
        g_step = 40;
        SDIO->DCTRL = 0;
        return -1;
    }

    uint32_t err_sta = 0;
    if (sdio_fifo_read((uint32_t *)status, 16u, &err_sta) != 0) {
        g_step = 41;
        g_sta = err_sta;
        SDIO->DCTRL = 0;
        return -1;
    }

    uint32_t t = 4000000u;
    while (!(SDIO->STA & SDIO_STA_DATAEND)) {
        uint32_t sta = SDIO->STA;
        if (sta & SDIO_DATA_ERR) {
            g_step = 41;
            g_sta = sta;
            SDIO->DCTRL = 0;
            return -1;
        }
        if (!--t) {
            g_step = 42;
            g_sta = sta;
            SDIO->DCTRL = 0;
            return -1;
        }
    }
    SDIO->DCTRL = 0;
    SDIO->ICR = SDIO_ICR_ALL;
    return 0;
}

static int sdio_switch_high_speed(void)
{
    uint8_t status[64];
    int saved_step = g_step;
    uint32_t saved_sta = g_sta;

    if (sdio_switch_func(SDIO_SWITCH_CHECK_HS, status) != 0 ||
        !(status[13] & 0x02u)) {
        sdio_stop_transfer();
        g_step = saved_step;
        g_sta = saved_sta;
        return -1;
    }
    if (sdio_switch_func(SDIO_SWITCH_SET_HS, status) != 0 ||
        (status[16] & 0x0Fu) != 1u) {
        // The card may have accepted the switch before the status block
        // failed; put it back to default-speed timing as best effort.
        (void)sdio_switch_func(SDIO_SWITCH_SET_DEF, status);
        sdio_stop_transfer();
        g_step = saved_step;
        g_sta = saved_sta;
        return -1;
    }
    g_step = saved_step;
    g_sta = saved_sta;
    return 0;
}

static void sdio_set_clock_48(void)
{
    SDIO->CLKCR = SDIO_CLKCR_BYPASS | SDIO_CLKCR_CLKEN |
                  (g_wide ? SDIO_CLKCR_WIDBUS_4 : 0);
}

// Quick 32 KB screen across four different areas. Rejects a clock that cannot
// even read a few blocks without falling through to the slower dividers.
static int sdio_train_screen(uint8_t *buf)
{
    for (uint32_t i = 0; i < SDIO_QUICK_BLOCKS / 16u; i++) {
        if (sdio_read_blocks(i * 16u, buf, 16u) != 0)
            return -1;
    }
    return 0;
}

// 512 KB confirmation read on different sectors, 32 KB per transfer. A clock
// that only survives the short probe is exactly what made 24 MHz look good and
// then drop back to SPI on the next reset; the CRC-checked full read is the
// real proof. Using 64-block chunks also measures the bus instead of the old
// 2 KB chunk stop/restart overhead.
static int sdio_train_confirm(uint8_t *buf, uint32_t *kbps)
{
    uint32_t t0 = millis();
    for (uint32_t i = 0; i < SDIO_CONFIRM_BLOCKS / SDIO_CHUNK_BLOCKS; i++) {
        if (sdio_read_blocks(256u + i * SDIO_CHUNK_BLOCKS,
                             buf, SDIO_CHUNK_BLOCKS) != 0)
            return -1;
    }
    uint32_t dt = millis() - t0;
    if (!dt)
        dt = 1;
    *kbps = (SDIO_CONFIRM_BLOCKS * 512u) * 1000u / (dt * 1024u);
    return 0;
}

// Walk the clock dividers from the fastest default-speed rate (48 MHz / 2 =
// 24 MHz) downwards and keep the first one whose reads stay clean. From the
// 24 MHz rung, try CMD6 high-speed mode and 48 MHz (CLKCR.BYPASS) as well.
int sdio_train(void)
{
    uint8_t *buf = sdio_train_buf();
    int best = -1;
    uint32_t best_kbps = 0;

    if (!g_ready)
        return -1;

    // The scan below measures the PIO path the guest ultimately uses, and a
    // divider the card rejects must not poison the DMA state: the failures are
    // clock problems, not DMA problems.
    g_no_dma = 1;

    for (int div = 0; div <= 7; div++) {
        int clk_khz = 48000 / (div + 2);
        if (clk_khz > g_speed_cap_khz)
            continue;
        SDIO->DCTRL = 0;
        SDIO->ICR = SDIO_ICR_ALL;
        sdio_set_clock((uint32_t)div);
        delay_ms(2);

        // Settle the card/data path after the clock change; ignore the result.
        (void)sdio_read_blocks(0, buf, 1);

        if (sdio_train_screen(buf) != 0) {
            sdio_stop_transfer();
            continue;
        }
        uint32_t kbps = 0;
        if (sdio_train_confirm(buf, &kbps) != 0) {
            sdio_stop_transfer();
            continue;
        }
        best = div;
        best_kbps = kbps;
        break;
    }

    if (best < 0) {
        best = CLKDIV_RUN;
        best_kbps = 0;
    }
    g_clkdiv = (uint8_t)best;
    g_train_kbps = best_kbps;
    g_train_clk_khz = 48000 / (best + 2);
    sdio_set_clock((uint32_t)best);
    delay_ms(2);

    // With no cap applied and a clean 24 MHz default-speed result, try CMD6
    // high-speed timing at 48 MHz. It is accepted only after another full
    // CRC-checked 512 KB read. Runtime write failures step the cap down and
    // re-negotiate, so the link always ends up at the highest usable rate.
    if (best == 0 && best_kbps && g_speed_cap_khz >= (int)SDIO_HS_CLK_KHZ &&
        sdio_switch_high_speed() == 0) {
        sdio_set_clock_48();
        g_hs_mode = 1;
        delay_ms(2);
        uint32_t kbps48 = 0;
        if (sdio_train_screen(buf) == 0 &&
            sdio_train_confirm(buf, &kbps48) == 0) {
            g_train_kbps = kbps48;
            g_train_clk_khz = (int)SDIO_HS_CLK_KHZ;
        } else {
            sdio_stop_transfer();
            g_hs_mode = 0;
            sdio_set_clock((uint32_t)best);
            delay_ms(2);
            (void)sdio_switch_func(SDIO_SWITCH_SET_DEF, buf);
            delay_ms(2);
            (void)sdio_read_blocks(0, buf, 1);
        }
    }

    // Give DMA one fair probe at the clock that was actually chosen. Without
    // this, the failed read at the first (rejected) divider marked DMA broken
    // for the whole session, and the boot log blamed a bogus e91 instead of
    // reporting that DMA was never retried at the stable clock.
    g_no_dma = 0;
    if (g_train_kbps && sdio_buf_dma_ok(buf)) {
        g_dma_broken = 0;
        g_dma_fail = 0;
        g_step = 0;
        g_sta = 0;
        (void)sdio_read_blocks(256u, buf, 16u);
        if (g_dma_fail)
            g_dma_broken = 1;
    }
    return best;
}

// Switch the selected card back to 1-bit (ACMD6 arg 0) and leave the bus at
// the identification clock. sd_init() calls this when 4-bit reads fail at
// every clock, then retrains; a card with marginal D1-D3 wiring can still run
// reliably on DAT0.
int sdio_set_1bit(void)
{
    if (!g_ready || !g_rca)
        return -1;

    sdio_set_clock(CLKDIV_INIT);
    delay_ms(2);
    if (sdio_cmd(55, g_rca << 16, 1, 0) != 0)
        return -1;
    if (sdio_cmd(6, 0, 1, 0) != 0)       // ACMD6: 0 = 1-bit bus
        return -1;

    g_wide = 0;
    sdio_set_clock(CLKDIV_INIT);
    delay_ms(2);
    return 0;
}

// Release the peripheral and its clock so the bit-banged SPI driver can take
// the same socket over after a failed SDIO training.
void sdio_shutdown(void)
{
    g_ready = 0;
    DMA2->S[3].CR &= ~DMA_SxCR_EN;
    DMA2->S[6].CR &= ~DMA_SxCR_EN;
    SDIO->CLKCR = 0;
    SDIO->POWER = 0;
    RCC_APB2ENR &= ~RCC_APB2ENR_SDIOEN;
    (void)RCC_APB2ENR;
}

// ---------------------------------------------------------------------------
// Info
// ---------------------------------------------------------------------------
int sdio_is_ready(void) { return g_ready; }
int sdio_is_wide(void) { return g_wide; }
int sdio_dma_enabled(void) { return !g_dma_broken; }
int sdio_train_clk_khz(void) { return g_train_clk_khz; }
uint32_t sdio_train_kbps(void) { return g_train_kbps; }
int sdio_last_error(void) { return g_step; }
uint32_t sdio_last_sta(void) { return g_sta; }
uint32_t sdio_cmd8_resp(void) { return g_r8; }
uint32_t sdio_block_count(void) { return 0; }
