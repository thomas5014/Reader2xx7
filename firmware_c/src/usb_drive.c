// usb_drive.c -- see usb_drive.h.
//
// Transfers go straight between the SD card and TinyUSB's MSC class buffer
// (CFG_TUD_MSC_EP_BUFSIZE, SRAM), up to 16 sectors per SD command. They block
// whichever context runs tud_task (normally the low-priority USB IRQ) for the
// length of the SD transfer -- a few ms per 8 KB, longer when the card is busy
// committing a write -- which only stalls the UI loop, and only while shared.

#include "usb_drive.h"

#include <string.h>

#include "tusb.h"
#include "hardware/sync.h"
#include "SDIO.h"

#define SECTOR 512u

static volatile bool s_shared;     // the computer owns the card
static volatile bool s_attention;  // report "medium changed" once after sharing starts
static volatile bool s_ejected;    // the computer ejected the drive (cleared by usb_drive_ejected)
static volatile uint32_t s_rd_bytes, s_wr_bytes, s_rd_err, s_wr_err;

bool usb_drive_host_connected(void) {
    return tud_mounted();
}

void usb_drive_share(bool on) {
    if (on) {
        s_rd_bytes = s_wr_bytes = s_rd_err = s_wr_err = 0;
        s_ejected = false;
        s_attention = true;
    }
    __dmb(); // the IRQ sees the flags above before it sees s_shared
    s_shared = on;
    __dmb();
}

bool usb_drive_shared(void) {
    return s_shared;
}

bool usb_drive_ejected(void) {
    uint32_t irq = save_and_disable_interrupts();
    bool e = s_ejected;
    s_ejected = false;
    restore_interrupts(irq);
    return e;
}

void usb_drive_get_stats(usb_drive_stats_t *out) {
    out->read_bytes = s_rd_bytes;
    out->written_bytes = s_wr_bytes;
    out->read_errors = s_rd_err;
    out->write_errors = s_wr_err;
}

// ── TinyUSB MSC callbacks ─────────────────────────────────────────────

void tud_msc_inquiry_cb(uint8_t lun, uint8_t vendor_id[8], uint8_t product_id[16], uint8_t product_rev[4]) {
    (void)lun;
    // fixed-width, space-padded SCSI strings
    memcpy(vendor_id, "RPR480  ", 8);
    memcpy(product_id, "SD card         ", 16);
    memcpy(product_rev, "1.0 ", 4);
}

bool tud_msc_test_unit_ready_cb(uint8_t lun) {
    if (!s_shared) {
        tud_msc_set_sense(lun, SCSI_SENSE_NOT_READY, 0x3A, 0x00); // medium not present
        return false;
    }
    if (s_attention) { // not-ready-to-ready change: tells the host to re-read capacity and the FAT
        s_attention = false;
        tud_msc_set_sense(lun, SCSI_SENSE_UNIT_ATTENTION, 0x28, 0x00);
        return false;
    }
    return true;
}

void tud_msc_capacity_cb(uint8_t lun, uint32_t *block_count, uint16_t *block_size) {
    (void)lun;
    *block_count = s_shared ? sdio_sdcard_sector_count() : 0;
    *block_size = SECTOR;
}

bool tud_msc_start_stop_cb(uint8_t lun, uint8_t power_condition, bool start, bool load_eject) {
    (void)power_condition;
    if (load_eject && !start && s_shared) {
        s_ejected = true;   // the application takes the card back (usb_drive_share(false))
        s_attention = false;
    }
    (void)lun;
    return true;
}

bool tud_msc_is_writable_cb(uint8_t lun) {
    (void)lun;
    return true;
}

// Checks a READ(10) / WRITE(10) piece; sets the sense data and returns false
// if it can't be done.
static bool xfer_ok(uint8_t lun, uint32_t lba, uint32_t offset, uint32_t bufsize) {
    if (!s_shared) {
        tud_msc_set_sense(lun, SCSI_SENSE_NOT_READY, 0x3A, 0x00);
        return false;
    }
    uint32_t n = bufsize / SECTOR, total = sdio_sdcard_sector_count();
    if (offset != 0 || bufsize % SECTOR || lba >= total || n > total - lba) { // whole sectors inside the card only
        tud_msc_set_sense(lun, SCSI_SENSE_ILLEGAL_REQUEST, 0x21, 0x00);        // LBA out of range
        return false;
    }
    return true;
}

int32_t tud_msc_read10_cb(uint8_t lun, uint32_t lba, uint32_t offset, void *buffer, uint32_t bufsize) {
    if (!xfer_ok(lun, lba, offset, bufsize)) return -1;
    if (sdio_sdcard_read_blocks(lba, (uint8_t *)buffer, bufsize / SECTOR) != 0) {
        s_rd_err++;
        tud_msc_set_sense(lun, SCSI_SENSE_MEDIUM_ERROR, 0x11, 0x00); // unrecovered read error
        return -1;
    }
    s_rd_bytes += bufsize;
    return (int32_t)bufsize;
}

int32_t tud_msc_write10_cb(uint8_t lun, uint32_t lba, uint32_t offset, uint8_t *buffer, uint32_t bufsize) {
    if (!xfer_ok(lun, lba, offset, bufsize)) return -1;
    if (sdio_sdcard_write_blocks(lba, buffer, bufsize / SECTOR) != 0) {
        s_wr_err++;
        tud_msc_set_sense(lun, SCSI_SENSE_MEDIUM_ERROR, 0x0C, 0x00); // write error
        return -1;
    }
    s_wr_bytes += bufsize;
    return (int32_t)bufsize;
}

// SCSI commands TinyUSB doesn't handle itself.
int32_t tud_msc_scsi_cb(uint8_t lun, uint8_t const scsi_cmd[16], void *buffer, uint16_t bufsize) {
    (void)buffer;
    (void)bufsize;
    switch (scsi_cmd[0]) {
    case 0x35: // SYNCHRONIZE CACHE(10): every write above is already on the card
        if (!s_shared) {
            tud_msc_set_sense(lun, SCSI_SENSE_NOT_READY, 0x3A, 0x00);
            return -1;
        }
        return 0;
    default:
        tud_msc_set_sense(lun, SCSI_SENSE_ILLEGAL_REQUEST, 0x20, 0x00); // invalid command operation code
        return -1;
    }
}
