#ifndef BSP_SDCARD_H
#define BSP_SDCARD_H

#include <stdint.h>
#include "bsp_sdio.h"

// Two transports are available on this board: the SDIO peripheral (4-bit, fast)
// and bit-banged SPI on the same socket (slow but tolerant). sd_init() tries
// SDIO first and falls back to SPI, so a board that cannot do SDIO still boots.
enum { SD_BUS_NONE = 0, SD_BUS_SDIO = 1, SD_BUS_SPI = 2 };

int sd_bus(void);            // which transport sd_init() ended up using
int sd_card_detected(void);  // 1 if the card answered during the last sd_init()

// Best transport parameters found by the boot-time speed training.
typedef struct {
    int bus;                // SD_BUS_*
    int wide;               // SDIO: 1 when the 4-bit bus was selected
    int clk_khz;            // nominal SDIO clock; 0 for bit-banged SPI
    int spi_delay;          // SPI half-bit NOP delay; -1 for SDIO
    int fallback;           // 0 none, 1 SDIO 1-bit retrain, 2 SPI after train fail
    uint32_t read_kbps;     // measured read throughput
} sd_speed_t;

const sd_speed_t *sd_speed_info(void);

// SDIO transport (bsp_sdio.c)
int      sdio_init(void);
int      sdio_is_ready(void);
int      sdio_last_error(void);
uint32_t sdio_last_sta(void);
uint32_t sdio_cmd8_resp(void);
uint32_t sdio_block_count(void);
int      sdio_read_blocks(uint32_t lba, uint8_t *buf, uint32_t count);
int      sdio_write_blocks(uint32_t lba, const uint8_t *buf, uint32_t count);

// SPI transport (bsp_sdspi.c)
int      sdspi_init(void);
int      sdspi_is_ready(void);
int      sdspi_last_error(void);
uint32_t sdspi_last_sta(void);
uint32_t sdspi_cmd8_resp(void);
uint32_t sdspi_block_count(void);
int      sdspi_read_blocks(uint32_t lba, uint8_t *buf, uint32_t count);
int      sdspi_write_blocks(uint32_t lba, const uint8_t *buf, uint32_t count);
int      sdspi_train(void);
int      sdspi_train_delay(void);
uint32_t sdspi_train_kbps(void);

#endif
