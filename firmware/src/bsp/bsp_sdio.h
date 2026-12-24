#ifndef BSP_SDIO_H
#define BSP_SDIO_H

#include <stdint.h>

int  sd_init(void);
int  sd_is_ready(void);
uint32_t sd_block_count(void);
int  sd_last_error(void);   // 1 cmd0, 2 cmd55, 3 acmd41, 4 cmd2, 5 cmd3,
                            // 6 rca, 7 csd, 8 cmd7, 9 cmd55(acmd6), 10 acmd6,
                            // 11 cmd16, 31/32 rd/wr cmd, 33/34 rd/wr data,
                            // 35 dataend, 36/37 DMA error/timeout,
                            // 38 write busy timeout
uint32_t sd_last_sta(void); // SDIO->STA captured at the failing step
uint32_t sd_cmd8_resp(void); // CMD8 response, 0x1AA proves the card answers
int  sd_read_blocks(uint32_t lba, uint8_t *buf, uint32_t count);
int  sd_write_blocks(uint32_t lba, const uint8_t *buf, uint32_t count);
// Speed training: find the fastest divider whose reads stay CRC-clean.
int  sdio_train(void);
int  sdio_set_1bit(void);      // ACMD6 0: retrain on DAT0 only
void sdio_shutdown(void);      // release the socket for the SPI fallback
int  sdio_is_wide(void);
int  sdio_dma_enabled(void);   // 0 when DMA failed and PIO took over
int  sdio_train_clk_khz(void);
uint32_t sdio_train_kbps(void);
// Limit subsequent sdio_train()/sd_init() to at most this clock (kHz).
void sdio_set_speed_cap(int khz);
int  sdio_speed_cap(void);

#endif
