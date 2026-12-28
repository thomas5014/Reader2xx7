// TinyUSB configuration for the composite device: USB CDC (stdio printf, as
// before), the pico-sdk reset interface (picotool / 1200-baud reset into
// BOOTSEL, as before) and USB mass storage exposing the SD card (usb_drive.c).
//
// pico_stdio_usb ships its own tusb_config.h (CDC + vendor), used only when
// the application doesn't link tinyusb_device itself. This build does (for
// MSC), so this file -- found first via the src/ include path -- replaces it.
// It keeps that file's CDC and vendor settings unchanged.
#ifndef RPR480_TUSB_CONFIG_H
#define RPR480_TUSB_CONFIG_H

#include "pico/stdio_usb.h"

#define CFG_TUSB_RHPORT0_MODE (OPT_MODE_DEVICE)

#define CFG_TUD_CDC (1)
#define CFG_TUD_CDC_RX_BUFSIZE (64)
#define CFG_TUD_CDC_TX_BUFSIZE (64)
#define CFG_TUD_CDC_EP_BUFSIZE (64)

// Vendor driver only used for the reset interface's Microsoft OS 2.0
// descriptor (pico_stdio_usb's reset_interface.c), as in the SDK's config.
#if PICO_STDIO_USB_RESET_INTERFACE_SUPPORT_MS_OS_20_DESCRIPTOR
#define CFG_TUD_VENDOR (1)
#define CFG_TUD_VENDOR_RX_BUFSIZE (256)
#define CFG_TUD_VENDOR_TX_BUFSIZE (256)
#else
#define CFG_TUD_VENDOR (0)
#endif

// One LUN: the SD card. The class buffer is the unit of each SD transfer
// (8 KB = 16 sectors per CMD18/CMD25); it lives in SRAM, so the SDIO DMA
// goes straight into / out of it.
#define CFG_TUD_MSC (1)
#define CFG_TUD_MSC_EP_BUFSIZE (8192)

#endif
