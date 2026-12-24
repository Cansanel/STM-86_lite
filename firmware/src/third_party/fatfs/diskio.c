// ============================================================================
// FatFs disk I/O layer for the SD card (logical drive 0)
// ============================================================================
#include "ff.h"
#include "diskio.h"
#include "bsp_sdio.h"

DSTATUS disk_status(BYTE pdrv)
{
    if (pdrv != 0)
        return STA_NOINIT;
    return sd_is_ready() ? 0 : STA_NOINIT;
}

DSTATUS disk_initialize(BYTE pdrv)
{
    if (pdrv != 0)
        return STA_NOINIT;
    if (sd_is_ready())
        return 0;
    return sd_init() == 0 ? 0 : STA_NOINIT | STA_NODISK;
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, LBA_t sector, UINT count)
{
    if (pdrv != 0 || !count)
        return RES_PARERR;
    return sd_read_blocks((uint32_t)sector, buff, count) == 0 ? RES_OK : RES_ERROR;
}

DRESULT disk_write(BYTE pdrv, const BYTE *buff, LBA_t sector, UINT count)
{
    if (pdrv != 0 || !count)
        return RES_PARERR;
    return sd_write_blocks((uint32_t)sector, buff, count) == 0 ? RES_OK : RES_ERROR;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff)
{
    if (pdrv != 0)
        return RES_PARERR;

    switch (cmd) {
    case CTRL_SYNC:
        return RES_OK;
    case GET_SECTOR_COUNT:
        *(LBA_t *)buff = sd_block_count();
        return RES_OK;
    case GET_SECTOR_SIZE:
        *(WORD *)buff = 512;
        return RES_OK;
    case GET_BLOCK_SIZE:
        *(DWORD *)buff = 1;
        return RES_OK;
    default:
        return RES_PARERR;
    }
}

DWORD get_fattime(void)
{
    // 2026-01-01 00:00:00, fixed until the RTC is wired in.
    return ((DWORD)(2026 - 1980) << 25) | (1u << 21) | (1u << 16);
}
