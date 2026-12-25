// jpeg_strip_dma.h -- double-buffered SRAM strips + async DMA into the
// decoded RGB565 frame, overlapping the transfer of one MCU row with the
// decoding of the next. See jpeg_strip_dma.c.
//
// Frame layout is packed: row y starts at frame + y * img_w (stride =
// img_w * 2 bytes, matching the LVGL image descriptor in main.c).
//
// Usage per image:
//   strip_out_begin(frame, img_w, clip_h);
//   ... JPEG_decode() with a draw callback returning strip_out_put(...) ...
//   strip_out_finish(&stats);   // always, even if decoding failed
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define STRIP_OUT_MAX_W 480
#define STRIP_OUT_MAX_H 16 // tallest MCU (16 px, 2x2 / 1x2 subsampling)

typedef struct {
    uint32_t wait_cyc;       // CPU cycles blocked on the DMA (incl. final_wait_cyc)
    uint32_t final_wait_cyc; // of which: waiting for the last row in strip_out_finish()
    uint32_t cache_cyc;      // XIP cache clean + invalidate in strip_out_begin()
    uint32_t transfers;      // DMA transfers started (one per MCU row)
    uint32_t bytes;          // bytes transferred to the frame
    uint32_t px_written;     // pixels copied into strips (coverage check)
    int max_bottom;          // lowest frame row written + 1
} strip_out_stats_t;

// frame may be a PSRAM cached-alias pointer (0x11xxxxxx: written through the
// uncached alias, with cache maintenance) or plain SRAM. img_w must be
// <= STRIP_OUT_MAX_W; rows at or beyond clip_h are dropped.
void strip_out_begin(uint16_t *frame, int img_w, int clip_h);

// Ring variant: frame holds ring_rows rows and y passed to strip_out_put()
// must be in [0, ring_rows); an MCU row that runs past the last ring row
// continues at ring row 0 (two DMA transfers). Nothing is clipped.
void strip_out_begin_ring(uint16_t *frame, int img_w, int ring_rows);

// Copies one decoder output strip (x, y, w_used x h pixels, src rows
// src_pitch pixels apart) into the current SRAM strip; when the strip ends
// an MCU row, hands that row to the DMA and switches to the other strip.
// Returns the draw-callback continue flag (false once the clip row is done).
bool strip_out_put(const uint16_t *src, int src_pitch, int x, int y, int w_used, int h);

// Waits for the last transfer and returns the stats for this image.
void strip_out_finish(strip_out_stats_t *stats);
