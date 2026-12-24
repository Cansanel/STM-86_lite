#ifndef BSP_SRAM_H
#define BSP_SRAM_H

#include <stdint.h>

// FMC timing that the boot-time training settled on (in HCLK cycles).
typedef struct {
    uint8_t  r_addset, r_datast;    // read address setup / data phase
    uint8_t  w_addset, w_datast;    // write address setup / data phase
    uint16_t read_mbs, write_mbs;   // measured streaming bandwidth
} sram_info_t;

int  sram_init(void);        // configure FMC NE3 + GPIO, returns 0 on success
int  sram_train(void);       // find the fastest reliable timing, then verify
const sram_info_t *sram_info(void);
int  sram_test(void);        // full pattern test, 0 = OK
int  sram_present(void);     // 1 when the last sram_test()/train passed

#endif
