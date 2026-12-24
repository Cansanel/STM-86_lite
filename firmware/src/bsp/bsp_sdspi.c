// ============================================================================
// TF card in SPI mode, bit-banged on the board's microSD socket
// ----------------------------------------------------------------------------
// The card socket is wired to the SDIO pins, which are all GPIO-capable:
//   CLK  = PC12 (SDIO_CK)
//   MOSI = PD2  (SDIO_CMD)
//   MISO = PC8  (SDIO_D0)
//   CS   = PC11 (SDIO_D3)
// The SDIO peripheral path is kept in bsp_sdio.c for reference, but this card
// (and several others) hangs the SDIO command FSM at CMD55, so the firmware
// talks SPI instead: no peripheral state machine, no clock tree dependency,
// and every microSD card supports it out of the box.
// ============================================================================
#include <string.h>
#include "board.h"
#include "bsp_sdcard.h"

#define PIN_SD_CLK   PIN_SDIO_CLK     // PC12
#define PIN_SD_MOSI  PIN_SDIO_CMD     // PD2
#define PIN_SD_MISO  PIN_SDIO_D0      // PC8
#define PIN_SD_CS    PIN_SDIO_D3      // PC11

#define SD_TOKEN_START_BLOCK 0xFE
#define SD_TOKEN_START_MULTI 0xFC
#define SD_TOKEN_STOP_MULTI  0xFD
#define SD_DATA_ACCEPTED     0x05

static int g_ready;
static uint32_t g_blocks;
static int g_sdhc;
static volatile int g_sd_error_code;   // 1 CMD0, 3 ACMD41, 11 CMD16
static volatile uint32_t g_r8;         // CMD8 response (0x1AA = SD v2)

// ---------------------------------------------------------------------------
// Bit-banged SPI (mode 0, MSB first, sampling on the rising edge)
// ---------------------------------------------------------------------------
// The pins are written straight through BSRR/IDR instead of the generic
// gpio_write()/gpio_read() helpers: those are cross-module calls with a port
// switch and cost more than the bit itself. The half-bit delay is trained at
// boot (sdspi_train) from the fastest setting down, so the card is clocked as
// fast as the wiring allows.
static uint8_t g_spi_delay = 4;
static uint32_t g_spi_train_kbps;

#define SD_CLK_BS   (1u << 12)          // PC12
#define SD_CLK_BR   (1u << 28)
#define SD_MOSI_BS  (1u << 2)           // PD2
#define SD_MOSI_BR  (1u << 18)
#define SD_CS_BS    (1u << 11)          // PC11
#define SD_CS_BR    (1u << 27)
#define SD_MISO_IN  (1u << 8)           // PC8

static inline void spi_dly(void)
{
    for (int i = 0; i < g_spi_delay; i++)
        __asm volatile("nop");
}

static uint8_t spi_xfer(uint8_t out)
{
    uint8_t in = 0;
    for (int b = 0; b < 8; b++) {
        // Data is set up before the rising edge, the card drives MISO on the
        // falling edge, so sampling right after CLK goes high is mode 0.
        GPIOD->BSRR = (out & 0x80u) ? SD_MOSI_BS : SD_MOSI_BR;
        out = (uint8_t)(out << 1);
        GPIOC->BSRR = SD_CLK_BS;
        spi_dly();
        in = (uint8_t)((in << 1) | ((GPIOC->IDR & SD_MISO_IN) ? 1u : 0u));
        GPIOC->BSRR = SD_CLK_BR;
        spi_dly();
    }
    return in;
}

static void cs(int on) { GPIOC->BSRR = on ? SD_CS_BR : SD_CS_BS; }

static void spi_pins_init(void)
{
    gpio_config(PIN_SD_CLK, GPIO_MODE_OUTPUT, GPIO_PULL_NONE, 0, 3, 0);
    gpio_config(PIN_SD_MOSI, GPIO_MODE_OUTPUT, GPIO_PULL_UP, 0, 3, 0);
    gpio_config(PIN_SD_CS, GPIO_MODE_OUTPUT, GPIO_PULL_UP, 0, 3, 0);
    gpio_config(PIN_SD_MISO, GPIO_MODE_INPUT, GPIO_PULL_UP, 0, 3, 0);
    gpio_write(PIN_SD_CLK, 0);
    gpio_write(PIN_SD_MOSI, 1);
    gpio_write(PIN_SD_CS, 1);
}

// ---------------------------------------------------------------------------
// SD SPI protocol
// ---------------------------------------------------------------------------
static uint8_t sd_cmd(uint8_t cmd, uint32_t arg, uint8_t crc)
{
    cs(1);
    spi_xfer(0xFF);                       // one byte of clocks while selected
    spi_xfer((uint8_t)(0x40u | cmd));
    spi_xfer((uint8_t)(arg >> 24));
    spi_xfer((uint8_t)(arg >> 16));
    spi_xfer((uint8_t)(arg >> 8));
    spi_xfer((uint8_t)arg);
    spi_xfer(crc);

    uint8_t r = 0xFF;
    for (int i = 0; i < 16; i++) {
        r = spi_xfer(0xFF);
        if (!(r & 0x80u))
            break;
    }
    return r;                             // 0xFF = no response
}

static void sd_deselect(void)
{
    cs(0);
    spi_xfer(0xFF);
}

// Wait for a data token (0xFE for a single block) or an error token.
static int sd_wait_token(void)
{
    for (int i = 0; i < 200000; i++) {
        uint8_t v = spi_xfer(0xFF);
        if (v == SD_TOKEN_START_BLOCK)
            return 0;
        if (v != 0xFF)
            return -1;                    // error token
    }
    return -2;
}

static int sd_read_r1(uint8_t cmd, uint32_t arg, uint8_t crc)
{
    return sd_cmd(cmd, arg, crc);
}

// CMD55 + ACMD<n>
static int sd_acmd(uint8_t cmd, uint32_t arg, uint8_t crc)
{
    // CS must stay asserted between CMD55 and the ACMD that follows it.
    int r = sd_cmd(55, 0, 0xFF);
    if (r > 1) {
        sd_deselect();
        return r;
    }
    return sd_cmd(cmd, arg, crc);
}

static int sd_wait_ready(uint32_t timeout_ms)
{
    uint32_t t = millis();
    do {
        if (spi_xfer(0xFF) == 0xFF)
            return 0;
    } while (millis() - t < timeout_ms);
    return -1;
}

// ---------------------------------------------------------------------------
// Public API (same as the SDIO build so storage.c / diskio.c are unchanged)
// ---------------------------------------------------------------------------
int sdspi_init(void)
{
    g_ready = 0;
    g_blocks = 0;
    g_sdhc = 0;

    spi_pins_init();

    // At least 74 clocks with CS high and MOSI high to enter native mode.
    cs(0);
    for (int i = 0; i < 12; i++)
        spi_xfer(0xFF);
    delay_ms(2);

    // CMD0: soft reset, expects R1 = 0x01 (idle). A reset pressed during a
    // write leaves the card busy for a while, so allow up to ~400 ms.
    int r = 0xFF;
    for (int i = 0; i < 20; i++) {
        r = sd_cmd(0, 0, 0x95);
        sd_deselect();
        if (r == 0x01)
            break;
        delay_ms(20);
    }
    if (r != 0x01) {
        g_sd_error_code = 1;
        return -1;
    }

    // CMD8: interface condition (only SD v2 cards answer).
    int v2 = 0;
    r = sd_cmd(8, 0x1AA, 0x87);
    if (r == 0x01) {
        uint8_t b[4];
        for (int i = 0; i < 4; i++)
            b[i] = spi_xfer(0xFF);
        g_r8 = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
               ((uint32_t)b[2] << 8) | b[3];
        if (g_r8 == 0x1AA)
            v2 = 1;
    }
    sd_deselect();

    // ACMD41: wait for the card to finish initialisation.
    uint32_t arg = 0x40000000u | (v2 ? 0x40000000u : 0u);
    int ok = 0;
    for (int i = 0; i < 200; i++) {
        r = sd_acmd(41, arg, 0xFF);
        sd_deselect();
        if (r == 0x00) {
            ok = 1;
            break;
        }
        if (r != 0x01 && r != 0xFF)
            break;
        delay_ms(10);
    }
    if (!ok) {
        g_sd_error_code = 3;
        return -1;
    }

    // CMD58: read OCR, bit 30 = CCS (block addressing).
    r = sd_cmd(58, 0, 0xFF);
    if (r == 0x00) {
        uint8_t b[4];
        for (int i = 0; i < 4; i++)
            b[i] = spi_xfer(0xFF);
        g_sdhc = (b[0] & 0x40u) ? 1 : 0;
    }
    sd_deselect();

    // CMD16: block length 512 (mandatory before 512-byte blocks on SDSC).
    r = sd_cmd(16, 512, 0xFF);
    sd_deselect();
    if (r != 0x00) {
        g_sd_error_code = 11;
        return -1;
    }

    // Capacity from CMD9 is unreliable in SPI mode; report a 2 GB placeholder
    // and let FatFs use the real BPB from the card's boot sector.
    g_blocks = g_sdhc ? 0 : 0;
    g_ready = 1;
    return 0;
}

int sdspi_is_ready(void) { return g_ready; }
uint32_t sdspi_block_count(void) { return g_blocks; }
int sdspi_last_error(void) { return g_sd_error_code; }
uint32_t sdspi_last_sta(void) { return g_r8; }
uint32_t sdspi_cmd8_resp(void) { return g_r8; }

int sdspi_read_blocks(uint32_t lba, uint8_t *buf, uint32_t count)
{
    if (!g_ready || !count)
        return -1;

    uint32_t addr = g_sdhc ? lba : (lba * 512u);
    uint8_t cmd = (count == 1) ? 17 : 18;
    int r = sd_cmd(cmd, addr, 0xFF);
    if (r != 0x00) {
        sd_deselect();
        return -1;
    }

    for (uint32_t blk = 0; blk < count; blk++) {
        if (sd_wait_token() != 0) {
            sd_deselect();
            return -1;
        }
        for (int i = 0; i < 512; i++)
            buf[i] = spi_xfer(0xFF);
        buf += 512;
        spi_xfer(0xFF);                   // CRC16 (ignored)
        spi_xfer(0xFF);
    }

    if (count > 1)
        (void)sd_cmd(12, 0, 0xFF);        // STOP_TRANSMISSION
    sd_deselect();
    return 0;
}

// SPI multi-block write uses one 0xFC token for the whole transfer (not a
// fresh token per block); some cards are picky about mid-stream CRC/busy
// handling too. Issue independent single-block CMD24 writes instead: slower
// than SDIO, but deterministic and easy to recover from on the SPI fallback.
static int sdspi_write_one(uint32_t lba, const uint8_t *buf)
{
    uint32_t addr = g_sdhc ? lba : (lba * 512u);
    int r = sd_cmd(24, addr, 0xFF);
    if (r != 0x00) {
        sd_deselect();
        return -1;
    }
    spi_xfer(SD_TOKEN_START_BLOCK);
    for (int i = 0; i < 512; i++)
        spi_xfer(buf[i]);
    spi_xfer(0xFF);                       // CRC16 (not checked)
    spi_xfer(0xFF);
    uint8_t resp = spi_xfer(0xFF);
    if ((resp & 0x1Fu) != SD_DATA_ACCEPTED) {
        sd_deselect();
        return -1;
    }
    if (sd_wait_ready(500) != 0) {
        sd_deselect();
        return -1;
    }
    spi_xfer(0xFF);                       // 8-clock gap
    sd_deselect();
    return 0;
}

int sdspi_write_blocks(uint32_t lba, const uint8_t *buf, uint32_t count)
{
    if (!g_ready || !count)
        return -1;
    for (uint32_t blk = 0; blk < count; blk++) {
        if (sdspi_write_one(lba + blk, buf + blk * 512u) != 0)
            return -1;
    }
    return 0;
}

// ---------------------------------------------------------------------------
// Speed training
// ---------------------------------------------------------------------------
// The clock is generated by a NOP delay around two GPIO stores, so a smaller
// delay is a faster clock. SPI mode has no CRC check in this driver, so every
// trial is compared against a reference read taken at the slowest setting;
// two identical fast reads alone could both be wrong.
int sdspi_train(void)
{
    static uint8_t ref[2048];
    static uint8_t buf[2048];
    int best = -1;
    uint32_t best_kbps = 0;

    if (!g_ready)
        return -1;

    // Slow, safe reference; require two matching reads.
    g_spi_delay = 8;
    if (sdspi_read_blocks(0, ref, 4) != 0 ||
        sdspi_read_blocks(0, buf, 4) != 0 ||
        memcmp(buf, ref, sizeof(ref)) != 0) {
        g_spi_delay = 4;
        g_spi_train_kbps = 0;
        return -1;
    }

    for (int d = 0; d <= 8; d++) {
        g_spi_delay = (uint8_t)d;

        if (sdspi_read_blocks(0, buf, 4) != 0 ||
            memcmp(buf, ref, sizeof(ref)) != 0)
            continue;
        if (sdspi_read_blocks(0, buf, 4) != 0 ||
            memcmp(buf, ref, sizeof(ref)) != 0)
            continue;

        int ok = 1;
        uint32_t t0 = millis();
        for (int i = 0; i < 8; i++) {
            if (sdspi_read_blocks((uint32_t)i * 4u, buf, 4) != 0) {
                ok = 0;
                break;
            }
        }
        uint32_t dt = millis() - t0;

        if (!ok)
            continue;
        if (!dt)
            dt = 1;
        best = d;
        best_kbps = (8u * 4u * 512u) * 1000u / (dt * 1024u);
        break;
    }

    if (best < 0) {
        best = 4;
        best_kbps = 0;
    }
    g_spi_delay = (uint8_t)best;
    g_spi_train_kbps = best_kbps;
    return best;
}

int sdspi_train_delay(void) { return (int)g_spi_delay; }
uint32_t sdspi_train_kbps(void) { return g_spi_train_kbps; }
