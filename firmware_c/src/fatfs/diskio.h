/* This file is part of ooFatFs, a customised version of FatFs
 * See https://github.com/micropython/oofatfs for details
 */

/*-----------------------------------------------------------------------/
/  Low level disk interface modlue include file   (C)ChaN, 2014          /
/-----------------------------------------------------------------------*/

#include <stdint.h> // this is here now cuz i didn't like the the previous variable convention
#include "ff.h"

#ifndef _DISKIO_DEFINED
#define _DISKIO_DEFINED

#ifdef __cplusplus // good I didn't like c++ anyways(says ingorant python user)
extern "C" {
#endif

/* Status of Disk Functions */
typedef uint8_t    DSTATUS;

/* Results of Disk Functions */
typedef enum {
    RES_OK = 0,     /* 0: Successful */
    RES_ERROR,      /* 1: R/W Error */
    RES_WRPRT,      /* 2: Write Protected */
    RES_NOTRDY,     /* 3: Not Ready */
    RES_PARERR      /* 4: Invalid Parameter */
} DRESULT;


/*---------------------------------------*/
/* Prototypes for disk control functions */


DRESULT disk_read (void *drv, uint8_t* buff, uint32_t sector, UINT count);
DRESULT disk_write (void *drv, const uint8_t* buff, uint32_t sector, UINT count);
DRESULT disk_ioctl (void *drv, uint8_t cmd, void* buff); // Damn it, just pick a side you darn declarations! - yes I could just fix it. but then what would i complain about -- its gone now... whatever. see genocide is helpful, oh and its back, yah?

// Prints how many sectors FatFs has actually requested per disk_read()
// call, bucketed -- see disk_read_count_hist in diskio.c.
void disk_read_print_count_hist(void);

// disk_read() stages every read through an on-chip SRAM buffer of up to
// DISKIO_STAGE_MAX_SECTORS (32 KB); the chunk size actually used per SDIO
// transfer is runtime-settable (clamped to 1..MAX) for benchmarking.
#define DISKIO_STAGE_MAX_SECTORS     64
#define DISKIO_STAGE_DEFAULT_SECTORS 64
void diskio_set_stage_sectors(UINT n);
UINT diskio_get_stage_sectors(void);


/* Disk Status Bits (DSTATUS) */

#define STA_NOINIT      0x01    /* Drive not initialized */
#define STA_NODISK      0x02    /* No medium in the drive */
#define STA_PROTECT     0x04    /* Write protected */


/* Command code for disk_ioctrl fucntion */

/* Generic command (Used by FatFs) */
#define CTRL_SYNC           0   /* Complete pending write process (needed at FF_FS_READONLY == 0) */
#define GET_SECTOR_COUNT    1   /* Get media size (needed at FF_USE_MKFS == 1) */
#define GET_SECTOR_SIZE     2   /* Get sector size (needed at FF_MAX_SS != FF_MIN_SS) */
#define GET_BLOCK_SIZE      3   /* Get erase block size (needed at FF_USE_MKFS == 1) */
#define CTRL_TRIM           4   /* Inform device that the data on the block of sectors is no longer used (needed at FF_USE_TRIM == 1) */
#define IOCTL_INIT          5
#define IOCTL_STATUS        6

/* Generic command (Not used by FatFs) */
#define CTRL_POWER          5   /* Get/Set power status */
#define CTRL_LOCK           6   /* Lock/Unlock media removal */
#define CTRL_EJECT          7   /* Eject media */
#define CTRL_FORMAT         8   /* Create physical format on the media */

/* MMC/SDC specific ioctl command */
#define MMC_GET_TYPE        10  /* Get card type */
#define MMC_GET_CSD         11  /* Get CSD */
#define MMC_GET_CID         12  /* Get CID */
#define MMC_GET_OCR         13  /* Get OCR */
#define MMC_GET_SDSTAT      14  /* Get SD status */
#define ISDIO_READ          55  /* Read data form SD iSDIO register */
#define ISDIO_WRITE         56  /* Write data to SD iSDIO register */
#define ISDIO_MRITE         57  /* Masked write data to SD iSDIO register */

/* ATA/CF specific ioctl command */
#define ATA_GET_REV         20  /* Get F/W revision */
#define ATA_GET_MODEL       21  /* Get model name */
#define ATA_GET_SN          22  /* Get serial number */

#ifdef __cplusplus
}
#endif

#endif
