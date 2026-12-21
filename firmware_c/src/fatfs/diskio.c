/* This file is not part of ooFatFs, a customised version of FatFs - it is a shitty extension i added tho
 * Don't see https://github.com/micropython/oofatfs for details 
 */

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include "diskio.h"
#include "SDIO.h"
#include <string.h>

static bool init_done = false;

// Staging buffer in on-chip SRAM, sized for the largest stage tested (64
// sectors / 32 KB); the chunk size actually used is g_stage_sectors, runtime-
// settable via diskio_set_stage_sectors() so throughput can be compared
// across stage sizes without reflashing. Every disk_read() now
// goes through this, never straight into buff -- buff can be a PSRAM
// destination (e.g. the JPEG viewer's single whole-file f_read() call
// lands straight in PSRAM scratch, see main.c), and ff.c's f_read() does
// issue multi-sector disk_read() calls directly (see its "cc" contiguous-
// sector path) whenever a read is sector-aligned and spans more than one
// sector. DMA'ing the SDIO RX FIFO straight into PSRAM's much higher
// write latency was stalling the FIFO mid-transfer on exactly those
// multi-sector reads, surfacing as the CRC errors chased all through
// SDIO.c's pad-tuning comments -- staging through fast SRAM first, then
// memcpy'ing into the real destination only after a chunk is fully
// received and verified, keeps the time-critical receive path's write
// target fast regardless of where the caller's buffer actually lives.
static uint32_t stage[DISKIO_STAGE_MAX_SECTORS * 512 / 4];
static UINT g_stage_sectors = DISKIO_STAGE_DEFAULT_SECTORS;

void diskio_set_stage_sectors(UINT n) {
    if (n < 1) n = 1;
    if (n > DISKIO_STAGE_MAX_SECTORS) n = DISKIO_STAGE_MAX_SECTORS;
    g_stage_sectors = n;
}

UINT diskio_get_stage_sectors(void) {
    return g_stage_sectors;
}

// Histogram of the count sizes FatFs has actually asked for, bucketed to
// match sdio_sdcard_benchmark_multiblock()'s test points -- answers
// "does FatFs ever ask for more than one sector at a time" with real
// counts instead of reading ff.c and guessing. See disk_read_print_count_hist().
uint32_t disk_read_count_hist[8];

static void note_read_count(UINT count) {
    if (count == 1)       disk_read_count_hist[0]++;
    else if (count == 2)  disk_read_count_hist[1]++;
    else if (count <= 4)  disk_read_count_hist[2]++;
    else if (count <= 8)  disk_read_count_hist[3]++;
    else if (count <= 16) disk_read_count_hist[4]++;
    else if (count <= 32) disk_read_count_hist[5]++;
    else if (count <= 64) disk_read_count_hist[6]++;
    else                  disk_read_count_hist[7]++;
}

void disk_read_print_count_hist(void) {
    printf("disk_read count histogram: 1:%lu 2:%lu 3-4:%lu 5-8:%lu 9-16:%lu 17-32:%lu 33-64:%lu >64:%lu\n",
           (unsigned long)disk_read_count_hist[0], (unsigned long)disk_read_count_hist[1],
           (unsigned long)disk_read_count_hist[2], (unsigned long)disk_read_count_hist[3],
           (unsigned long)disk_read_count_hist[4], (unsigned long)disk_read_count_hist[5],
           (unsigned long)disk_read_count_hist[6], (unsigned long)disk_read_count_hist[7]);
}

DRESULT disk_read(void *drv, uint8_t *buff,
                  uint32_t sector, UINT count)
{
    (void)drv;
    note_read_count(count);

    while (count > 0) {
        UINT chunk = count > g_stage_sectors ? g_stage_sectors : count;
        if (sdio_sdcard_read_blocks(sector, (uint8_t *)stage, chunk) != 0)
            return RES_ERROR;
        memcpy(buff, stage, (size_t)chunk * 512);
        sector += chunk;
        buff += (size_t)chunk * 512;
        count -= chunk;
    }

    return RES_OK;
}

DRESULT disk_write(void *drv, const uint8_t *buff, uint32_t sector, UINT count) { // I didn't like consitantcy anyways - and no, I kant speel - k fine maybe that was a bit of an exaggeration(needed to look up that one tho) --- what..///????
    int result = sdio_sdcard_write_blocks(sector, buff, count);
    return result  == 0 ? RES_OK : RES_ERROR;
}

// The less simple one:
DRESULT disk_ioctl(void *drv, uint8_t cmd, void *buff) {
    switch (cmd) {
        case CTRL_SYNC:
            return RES_OK; // no buffered writes
        case GET_SECTOR_COUNT: { // why have more brackets? cause all I can do as a programmer is copy other peoples code
            *(DWORD *)buff = sdio_sdcard_sector_count();
            return RES_OK;
        }
        case GET_SECTOR_SIZE: {
            // Default sector size
            *(WORD *)buff = 512;
            return RES_OK;
        }
        case GET_BLOCK_SIZE: { // random confused nit-pick why does the origninal mpy variant not use curly brackets for specifically this one case?
            // erase block size in units of sector size
            *(DWORD *)buff = 1;
            return RES_OK;
        }
        case IOCTL_INIT: {
            DSTATUS stat = STA_NOINIT; // failed until proven otherwise
            if (sdio_sdcard_init()) {
                init_done = true;
                stat &= ~STA_NOINIT;
            }
            *(DSTATUS *)buff = stat;
            return RES_OK;
        }
        case IOCTL_STATUS: {
            DSTATUS stat = STA_NOINIT;
            if (init_done) stat &= ~STA_NOINIT;
            *(DSTATUS *)buff = stat;
            return RES_OK;
        }
        default:
            return RES_PARERR;
    }

    return 0;
}