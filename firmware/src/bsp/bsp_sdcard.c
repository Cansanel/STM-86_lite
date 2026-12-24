// ============================================================================
// TF card transport dispatcher
// ----------------------------------------------------------------------------
// sd_init() tries the SDIO peripheral first (4-bit, ~16 MHz) and falls back to
// bit-banged SPI on the same pins. Every call below is forwarded to the
// transport that came up, so storage.c is transport agnostic.
// ============================================================================
#include "board.h"
#include "bsp_sdcard.h"

static int g_bus = SD_BUS_NONE;
static int g_card_detected;
static sd_speed_t g_speed = { SD_BUS_NONE, 0, 0, -1, 0, 0 };

int sd_bus(void) { return g_bus; }
int sd_card_detected(void) { return g_card_detected; }

const sd_speed_t *sd_speed_info(void)
{
    return &g_speed;
}

int sd_init(void)
{
    g_speed.bus = SD_BUS_NONE;
    g_speed.wide = 0;
    g_speed.clk_khz = 0;
    g_speed.spi_delay = -1;
    g_speed.fallback = 0;
    g_speed.read_kbps = 0;
    g_card_detected = 0;

    int sdio_train_failed = 0;

    if (sdio_init() == 0) {
        g_card_detected = 1;
        int fallback = 0;
        (void)sdio_train();

        // If 4-bit reads fail at every clock, retry the whole speed scan on
        // DAT0 only. This rescues cards with marginal D1-D3 wiring while
        // still running much faster than bit-banged SPI.
        if (sdio_train_kbps() == 0 && sdio_is_wide()) {
            if (sdio_set_1bit() == 0) {
                (void)sdio_train();
                if (sdio_train_kbps() != 0)
                    fallback = 1;
            }
        }

        if (sdio_train_kbps() != 0) {
            g_bus = SD_BUS_SDIO;
            g_speed.bus = SD_BUS_SDIO;
            g_speed.wide = sdio_is_wide();
            g_speed.clk_khz = sdio_train_clk_khz();
            g_speed.spi_delay = -1;
            g_speed.fallback = fallback;
            g_speed.read_kbps = sdio_train_kbps();
            return 0;
        }

        // SDIO is up but no clock setting produced clean reads. Release the
        // socket and let the bit-banged SPI driver take over.
        sdio_train_failed = 1;
        sdio_shutdown();
    } else {
        // SDIO identification itself failed: release the peripheral so the
        // SPI driver can use the same pins. Reaching ACMD41 or later means
        // the card answered, so a later failure is a card error, not absence.
        int step = sdio_last_error();
        if (step >= 3 && step < 90)
            g_card_detected = 1;
        sdio_shutdown();
    }

    if (sdspi_init() == 0) {
        g_card_detected = 1;
        sdspi_train();
        g_bus = SD_BUS_SPI;
        g_speed.bus = SD_BUS_SPI;
        g_speed.wide = 0;
        g_speed.clk_khz = 0;
        g_speed.spi_delay = sdspi_train_delay();
        g_speed.fallback = sdio_train_failed ? 2 : 0;
        g_speed.read_kbps = sdspi_train_kbps();
        return 0;
    }
    // SPI error 1 is "no response to CMD0" (no card); 3/11 mean the card
    // answered but initialisation failed.
    if (sdspi_last_error() != 1)
        g_card_detected = 1;
    g_bus = SD_BUS_NONE;
    return -1;
}

int sd_is_ready(void)
{
    if (g_bus == SD_BUS_SDIO) return sdio_is_ready();
    if (g_bus == SD_BUS_SPI)  return sdspi_is_ready();
    return 0;
}

uint32_t sd_block_count(void)
{
    if (g_bus == SD_BUS_SDIO) return sdio_block_count();
    if (g_bus == SD_BUS_SPI)  return sdspi_block_count();
    return 0;
}

int sd_last_error(void)
{
    if (g_bus == SD_BUS_SDIO) return sdio_last_error();
    if (g_bus == SD_BUS_SPI)  return sdspi_last_error();
    // Both transports are down: report the SDIO step, it is the more specific
    // failure and the one a debugger needs.
    return sdio_last_error();
}

uint32_t sd_last_sta(void)
{
    if (g_bus == SD_BUS_SDIO) return sdio_last_sta();
    if (g_bus == SD_BUS_SPI)  return sdspi_last_sta();
    return sdio_last_sta();
}

uint32_t sd_cmd8_resp(void)
{
    if (g_bus == SD_BUS_SDIO) return sdio_cmd8_resp();
    if (g_bus == SD_BUS_SPI)  return sdspi_cmd8_resp();
    return sdio_cmd8_resp();
}

static int g_recovering;

// Runtime card recovery: a failed write can leave DAT0 busy or the SDIO data
// path wedged. Re-run the full transport init/training chain (SDIO 4-bit ->
// 1-bit -> SPI) and retry the original block operation once. sdio_train now
// uses the unused first 32 KB of external SRAM as scratch, so this is safe
// after the guest has started using page 0 in internal SRAM.
static int sd_recover_card(void)
{
    if (g_recovering)
        return -1;
    g_recovering = 1;
    int r = -1;
    for (int attempt = 0; attempt < 2; attempt++) {
        // Give a card interrupted mid-programming time to release DAT0.
        delay_ms(100);
        r = sd_init();
        if (r == 0)
            break;
    }
    g_recovering = 0;
    return r;
}

static int sd_do_read(uint32_t lba, uint8_t *buf, uint32_t count)
{
    if (g_bus == SD_BUS_SDIO) return sdio_read_blocks(lba, buf, count);
    if (g_bus == SD_BUS_SPI) return sdspi_read_blocks(lba, buf, count);
    return -1;
}

static int sd_do_write(uint32_t lba, const uint8_t *buf, uint32_t count)
{
    if (g_bus == SD_BUS_SDIO) return sdio_write_blocks(lba, buf, count);
    if (g_bus == SD_BUS_SPI) return sdspi_write_blocks(lba, buf, count);
    return -1;
}

// Drop the SDIO negotiated speed one rung (48 -> 24 -> 16 -> 12 -> ... MHz)
// so the next sd_init() trains at or below the new cap. SPI has no faster
// rung to fall back to and returns -1.
static int sd_step_down_speed(void)
{
    if (g_bus != SD_BUS_SDIO)
        return -1;
    static const int levels[] = {
        48000, 24000, 16000, 12000, 9600, 8000, 6857, 6000, 5333
    };
    int cur = sdio_train_clk_khz();
    int cap = 0;
    for (unsigned i = 0; i < sizeof(levels) / sizeof(levels[0]); i++) {
        if (levels[i] < cur) {
            cap = levels[i];
            break;
        }
    }
    if (!cap)
        return -1;
    sdio_set_speed_cap(cap);
    return 0;
}

int sd_read_blocks(uint32_t lba, uint8_t *buf, uint32_t count)
{
    board_led_hdd(1);
    int r = sd_do_read(lba, buf, count);
    if (r != 0) {
        if (sd_recover_card() == 0)
            r = sd_do_read(lba, buf, count);
        if (r != 0 && sd_step_down_speed() == 0 &&
            sd_recover_card() == 0)
            r = sd_do_read(lba, buf, count);
    }
    board_led_hdd(0);
    return r;
}

int sd_write_blocks(uint32_t lba, const uint8_t *buf, uint32_t count)
{
    board_led_hdd(1);
    int r = sd_do_write(lba, buf, count);
    if (r != 0) {
        // A write failure at the current rate is the strongest signal that
        // this speed is not usable for programming; step down before retrying
        // so the negotiated cap tracks the highest write-clean speed.
        (void)sd_step_down_speed();
        if (sd_recover_card() == 0)
            r = sd_do_write(lba, buf, count);
        if (r != 0 && sd_step_down_speed() == 0 &&
            sd_recover_card() == 0)
            r = sd_do_write(lba, buf, count);
    }
    board_led_hdd(0);
    return r;
}
