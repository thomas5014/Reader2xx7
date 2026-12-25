// jpeg_stream_fatfs.h -- device glue for jpeg_stream.c: a FatFs file read
// through a dedicated 32 KB SRAM window, output through the double-buffered
// DMA strips (jpeg_strip_dma.c) into an RGB565 band buffer, and the
// decoder state shared with the whole-file path (jpeg_decode.c).
//
// One session at a time: the window, the strips and the JPEGIMAGE are
// single static instances, and jpeg_decode_to_rgb565() must not be called
// while a session is open (it uses the same JPEGIMAGE).
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "ff.h"
#include "jpeg_stream.h"
#include "jpeg_strip_dma.h"

#define JSF_WIN_SIZE  (32 * 1024) // one cluster on the test card
#define JSF_WIN_ALIGN 512         // refill start: sector, not cluster, aligned

typedef struct {
    FIL f;
    bool f_open;
    jstream_t js;
    uint16_t *band;            // current render target
    strip_out_stats_t dma;     // of the last render
} jsf_t;

// Opens path on fs and parses the header. cp_store (PSRAM) holds up to
// cp_capacity checkpoints, one every cp_interval MCU rows (0 = default 8).
// Returns JSTREAM_OK, or JSTREAM_E_UNSUPPORTED for files the stream can't
// do (progressive, wider than STRIP_OUT_MAX_W) -- use the whole-file path.
int jsf_open(jsf_t *v, FATFS *fs, const char *path, JPEGCHECKPOINT *cp_store, int cp_capacity,
             int cp_interval);

// Renders image rows [top, top + rows) into band (row 0 = image row top,
// packed at the image width; PSRAM cached alias or SRAM).
int jsf_render(jsf_t *v, int top, int rows, uint16_t *band);

void jsf_close(jsf_t *v);

// The whole-file decoder's JPEGIMAGE (jpeg_decode.c), shared by the stream.
JPEGIMAGE *jpeg_decode_shared_image(void);
