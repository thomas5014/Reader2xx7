// jpeg_decode.h -- bare-metal C wrapper around the vendored JPEGDEC decoder
// (src/jpegdec/, bitbank2/JPEGDEC, Apache-2.0). See jpeg_decode.c for how
// it's built as plain C with no C++ dependency.
#pragma once

#include <stdint.h>
#include <stdbool.h>

// Decodes a JPEG already fully loaded into `data` (size bytes) into
// `out_buf`, a caller-owned RGB565 buffer at least buf_w*buf_h*2 bytes (e.g.
// an LVGL image's pixel data), packed at the image's own width: row y starts
// at out_buf + y * out_w. Rows are assembled in SRAM and DMA'd into out_buf
// (see jpeg_strip_dma.c). Fails (false) if the image is wider than buf_w (or
// STRIP_OUT_MAX_W); taller images are clipped to buf_h rows. On success,
// *out_w/*out_h are the decoded dimensions, so the caller knows how much of
// out_buf is valid.
bool jpeg_decode_to_rgb565(const uint8_t *data, int size, uint16_t *out_buf,
                           int buf_w, int buf_h, int *out_w, int *out_h);
