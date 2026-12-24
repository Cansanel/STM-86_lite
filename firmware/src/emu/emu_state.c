// ============================================================================
// Emulator state snapshots: CPU + I/O ports + conventional/UMA/font-page memory
// ----------------------------------------------------------------------------
// C0000-EFFFF is intentionally skipped: it is open bus / EMS frame and its
// backing bytes are scratch (EGA plane 3 + EMS pool). Video card registers and
// sound/mouse state are not included in the S86S snapshot format.
// ============================================================================
#include <string.h>
#include "ff.h"
#include "board.h"
#include "stm86.h"
#include "emu.h"
#include "emu_video.h"
#include "emu_state.h"

#define SNAP_MAGIC "S86S"
#define SNAP_VERSION 1
#define SNAP_HEADER 32
#define MEM1_ADDR 0x00000u
#define MEM1_SIZE 0xC0000u
#define MEM2_ADDR 0xF0000u
#define MEM2_SIZE 0x10000u
#define MEM_TOTAL (MEM1_SIZE + MEM2_SIZE)
#define IO_BYTES 1024u

// Nibble-table CRC32.
static const uint32_t g_crc32_nibble[16] = {
    0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu,
    0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
    0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu,
    0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu
};

static uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t n)
{
    crc = ~crc;
    while (n--) {
        crc ^= *p++;
        crc = (crc >> 4) ^ g_crc32_nibble[crc & 0xF];
        crc = (crc >> 4) ^ g_crc32_nibble[crc & 0xF];
    }
    return ~crc;
}

static int file_write(FIL *f, const void *buf, UINT n)
{
    UINT bw = 0;
    if (f_write(f, buf, n, &bw) != FR_OK || bw != n)
        return -1;
    return 0;
}

int emu_state_save(const char *path)
{
    if (!path || !path[0])
        return -1;

    FIL f;
    if (f_open(&f, path, FA_WRITE | FA_CREATE_ALWAYS) != FR_OK)
        return -1;

    uint8_t hdr[SNAP_HEADER];
    memset(hdr, 0, sizeof(hdr));
    memcpy(hdr, SNAP_MAGIC, 4);
    hdr[4] = SNAP_VERSION;
    hdr[5] = 0;
    hdr[6] = SNAP_HEADER;
    hdr[7] = 0;
    uint32_t ts = millis();
    memcpy(hdr + 8, &ts, 4);
    uint32_t cpu_size = cpu_state_size();
    memcpy(hdr + 12, &cpu_size, 4);
    uint32_t io_size = IO_BYTES;
    memcpy(hdr + 16, &io_size, 4);
    uint32_t mem_size = MEM_TOTAL;
    memcpy(hdr + 20, &mem_size, 4);
    hdr[28] = 0;
    hdr[29] = (uint8_t)emu_video_adapter();
    hdr[30] = 0;

    if (file_write(&f, hdr, sizeof(hdr)) != 0) {
        f_close(&f);
        return -1;
    }

    uint32_t crc = 0xFFFFFFFFu;
    uint8_t buf[512];

    if (cpu_size > sizeof(buf)) {
        f_close(&f);
        return -1;
    }
    cpu_state_save(buf);
    crc = crc32_update(crc, buf, cpu_size);
    if (file_write(&f, buf, cpu_size) != 0) {
        f_close(&f);
        return -1;
    }

    uint8_t io_buf[IO_BYTES];
    io_state_save(io_buf);
    crc = crc32_update(crc, io_buf, IO_BYTES);
    if (file_write(&f, io_buf, IO_BYTES) != 0) {
        f_close(&f);
        return -1;
    }

    for (uint32_t base = MEM1_ADDR; base < MEM1_ADDR + MEM1_SIZE; base += sizeof(buf)) {
        uint32_t n = MEM1_SIZE - (base - MEM1_ADDR);
        if (n > sizeof(buf)) n = sizeof(buf);
        mem_block_read(base, buf, n);
        crc = crc32_update(crc, buf, n);
        if (file_write(&f, buf, n) != 0) {
            f_close(&f);
            return -1;
        }
    }
    for (uint32_t base = MEM2_ADDR; base < MEM2_ADDR + MEM2_SIZE; base += sizeof(buf)) {
        uint32_t n = MEM2_SIZE - (base - MEM2_ADDR);
        if (n > sizeof(buf)) n = sizeof(buf);
        mem_block_read(base, buf, n);
        crc = crc32_update(crc, buf, n);
        if (file_write(&f, buf, n) != 0) {
            f_close(&f);
            return -1;
        }
    }

    if (f_lseek(&f, 24) != FR_OK ||
        file_write(&f, &crc, 4) != 0) {
        f_close(&f);
        return -1;
    }
    if (f_sync(&f) != FR_OK) {
        f_close(&f);
        return -1;
    }
    f_close(&f);
    return 0;
}

int emu_state_load(const char *path)
{
    if (!path || !path[0])
        return -1;

    FIL f;
    if (f_open(&f, path, FA_READ) != FR_OK)
        return -1;

    uint8_t hdr[SNAP_HEADER];
    UINT br = 0;
    if (f_read(&f, hdr, sizeof(hdr), &br) != FR_OK || br != sizeof(hdr) ||
        memcmp(hdr, SNAP_MAGIC, 4) != 0) {
        f_close(&f);
        return -1;
    }
    uint32_t cpu_size, io_size, mem_size, saved_crc;
    memcpy(&cpu_size, hdr + 12, 4);
    memcpy(&io_size, hdr + 16, 4);
    memcpy(&mem_size, hdr + 20, 4);
    memcpy(&saved_crc, hdr + 24, 4);
    if (cpu_size != cpu_state_size() || io_size != IO_BYTES ||
        mem_size != MEM_TOTAL) {
        f_close(&f);
        return -1;
    }

    uint32_t crc = 0xFFFFFFFFu;
    uint8_t buf[512];

    if (f_read(&f, buf, cpu_size, &br) != FR_OK || br != cpu_size) {
        f_close(&f);
        return -1;
    }
    uint8_t cpu_buf[128];
    memcpy(cpu_buf, buf, cpu_size);
    crc = crc32_update(crc, buf, cpu_size);

    uint8_t io_buf[IO_BYTES];
    if (f_read(&f, io_buf, io_size, &br) != FR_OK || br != io_size) {
        f_close(&f);
        return -1;
    }
    crc = crc32_update(crc, io_buf, io_size);

    uint32_t mem_pos = f_tell(&f);
    for (uint32_t i = 0; i < MEM_TOTAL; i += sizeof(buf)) {
        uint32_t n = MEM_TOTAL - i;
        if (n > sizeof(buf)) n = sizeof(buf);
        if (f_read(&f, buf, n, &br) != FR_OK || br != n) {
            f_close(&f);
            return -1;
        }
        crc = crc32_update(crc, buf, n);
    }

    if (crc != saved_crc) {
        f_close(&f);
        return -1;
    }

    // Second pass: apply the memory image.
    if (f_lseek(&f, mem_pos) != FR_OK) {
        f_close(&f);
        return -1;
    }
    uint32_t done = 0;
    for (uint32_t i = 0; i < MEM_TOTAL; i += sizeof(buf)) {
        uint32_t n = MEM_TOTAL - i;
        if (n > sizeof(buf)) n = sizeof(buf);
        if (f_read(&f, buf, n, &br) != FR_OK || br != n) {
            f_close(&f);
            return -1;
        }
        if (done < MEM1_SIZE)
            mem_block_write(MEM1_ADDR + done, buf, n);
        else
            mem_block_write(MEM2_ADDR + (done - MEM1_SIZE), buf, n);
        done += n;
    }
    f_close(&f);

    io_state_load(io_buf);
    cpu_state_load(cpu_buf);
    emu_video_restore();
    return 0;
}
