// usb_drive.c: the SD card as a USB mass-storage drive (TinyUSB MSC), next
// to the USB serial port.
//
// The card is either the device's (FatFs mounted here, file browser and
// viewer) or the computer's, never both: neither side knows about the other's
// FAT caches, so sharing it live would corrupt the filesystem. While it's the
// device's, the drive reports "no medium" (like an empty card reader) and the
// computer shows nothing. The application unmounts FatFs, then calls
// usb_drive_share(true); the computer then sees a removable disk and mounts it.
// When the computer ejects it (or the USB connection goes away),
// usb_drive_ejected() reports it; the application calls usb_drive_share(false)
// and remounts.
//
// The MSC callbacks run wherever TinyUSB's task does: pico_stdio_usb's
// low-priority background IRQ, or inside any printf (stdio_usb_out_chars
// calls tud_task). They touch the card only while shared, so the application
// must not use the SD card between usb_drive_share(true) and
// usb_drive_share(false).
#pragma once

#include <stdbool.h>
#include <stdint.h>

// True while a computer has the device configured (enumerated). Not affected
// by whether the drive is shared.
bool usb_drive_host_connected(void);

// Hands the card to the computer (true) or takes it back (false). The caller
// unmounts FatFs before true and remounts after false.
void usb_drive_share(bool on);
bool usb_drive_shared(void);

// True (once) after the computer ejected the shared drive.
bool usb_drive_ejected(void);

typedef struct {
    uint32_t read_bytes, written_bytes; // since the last usb_drive_share(true)
    uint32_t read_errors, write_errors;
} usb_drive_stats_t;
void usb_drive_get_stats(usb_drive_stats_t *out);
