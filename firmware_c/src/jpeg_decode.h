// jpeg_decode.h -- bare-metal C wrapper around the vendored JPEGDEC decoder
// (src/jpegdec/, bitbank2/JPEGDEC, Apache-2.0). See jpeg_decode.c for how
// it's built as plain C with no C++ dependency.
#pragma once

#include <stdint.h>
#include <stdbool.h>

// Decodes a JPEG already fully loaded into `data` (size bytes), printing a
// width/height/format summary and a decode-time breakdown over the USB-CDC
// console:
//   - idct: time inside JPEGIDCT() calls (patched call sites in jpeg.inl)
//   - draw_cb: time inside the draw callback (currently a no-op counting
//     stub -- see draw_cb() in jpeg_decode.c; becomes real blit cost once
//     this is wired to the display path)
//   - huffman+colorconv+other: everything else DecodeJPEG() does. The
//     library inlines entropy (Huffman/VLC) decode per-bit and colour
//     conversion per-pixel rather than as separate functions, so they
//     aren't isolable from each other without patching those inner loops --
//     this is the finest split available without that.
// Returns false on any decode error (prints JPEG_getLastError()'s code).
bool jpeg_decode_profile(const uint8_t *data, int size);

// Decodes a JPEG already fully loaded into `data` (size bytes) straight into
// `out_buf`, a caller-owned RGB565 buffer at least buf_w*buf_h*2 bytes (e.g.
// an LVGL image's pixel data). Uses JPEGDEC's setFramebuffer() path, which
// writes each decoded row directly into out_buf at the image's own width/
// height -- no draw callback, no extra tile-copy pass. Fails (false) if the
// image is larger than buf_w x buf_h in either dimension; the caller's
// buffer is sized for the display, not for an arbitrary source image.
// On success, *out_w/*out_h are set to the decoded image's real dimensions
// (<= buf_w/buf_h) so the caller knows how much of out_buf is valid.
bool jpeg_decode_to_rgb565(const uint8_t *data, int size, uint16_t *out_buf,
                           int buf_w, int buf_h, int *out_w, int *out_h);
