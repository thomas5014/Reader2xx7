// jpeg_viewer.h -- full-screen scrolling JPEG viewer: streamed decoding
// (jpeg_stream_fatfs.c, 32 KB SRAM window) into a PSRAM ring of decoded
// rows, touch drag with inertia, and a fixed-rate frame loop that sends the
// viewport straight from the ring to the panel by DMA. Consecutive files of
// a folder scroll as one continuous image (jpeg_doc.c): the next file
// continues directly below the last row of the previous one. See
// jpeg_viewer.c for the frame loop and what is profiled.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "ff.h"

#define JV_FPS_DEFAULT       30
#define JV_CHAIN_MAX         64   // files in one multi-file document (jpeg_doc.h JDOC_MAX_FILES)

enum {
    JV_EXIT_TAP = 0,          // user tapped: back to the file list
    JV_EXIT_SCRIPT = 1,       // scripted input finished (benchmark)
    JV_E_UNSUPPORTED = -1,    // use the whole-file viewer (progressive, too wide, odd width)
    JV_E_OPEN = -2,
    JV_E_IO = -3,
};

// Touch source: returns true and the position while a finger is down.
// t_us is time since the viewer started (scripted input uses it).
typedef bool (*jv_input_fn)(void *ctx, uint32_t t_us, int *x, int *y);
typedef float (*jv_power_fn)(void *ctx);   // system power now, mW

// Display path (PSRAM ring -> panel).
typedef enum {
    JV_DISP_AUTO = 0,   // stream if a stage buffer is given, else direct
    JV_DISP_STREAM,     // psram_feed PF_STREAM: XIP stream -> 2 SRAM chunks -> PIO; no SD pausing
    JV_DISP_DIRECT,     // nt35510_draw_buf2_dma from the uncached alias; paused during SD reads
} jv_disp_t;

typedef struct {
    int ring_rows;            // decoded rows kept; 0: as many as fit (3.5 MB of PSRAM: 3822 at 480 px)
    int fps;                  // 0: JV_FPS_DEFAULT
    int cp_interval;          // 0: 8
    jv_input_fn input;        // NULL: the CST3240 touch panel
    void *input_ctx;
    uint32_t max_ms;          // 0: until tapped; else return JV_EXIT_SCRIPT after this long
    bool verbose;             // per-gesture profile lines
    jv_disp_t disp;
    uint32_t *stage;          // stream mode: SRAM staging (>= 2 * chunk_bytes, word aligned)
    uint32_t stage_bytes;
    uint32_t chunk_bytes;     // 0: 8192
    jv_power_fn power;        // optional: sampled every 100 ms (profile lines report mW)
    void *power_ctx;
    const char *tag;          // optional: printed as "jview[tag] ..."
    // Multi-file document: chain_n files in reading order (<= JV_CHAIN_MAX),
    // opened at file chain_start (`path` is then only used in messages);
    // chain_path(ctx, i, buf, len) writes file i's path and returns false if
    // there is none. Files that differ in width from the opened one, or that
    // the stream can't decode (progressive), end the document on that side.
    // chain_n 0: just `path`.
    int chain_n, chain_start;
    bool (*chain_path)(void *ctx, int i, char *buf, unsigned len);
    void *chain_ctx;
    // Scheduling, for comparison benchmarks: false (default) = deadline-aware
    // (decode runs yield between MCU rows; probes, session switches and
    // reopens start only when their estimated cost fits the frame; headers
    // probed ~250 ms / >= 256 px ahead of the decode margin; 8 sessions,
    // evictions spare the look-ahead). true = the previous policy (probe when
    // the document ends within a screen + the margin, whenever a row's time
    // is left, or over budget within two screens; whole runs; 4 sessions, LRU).
    bool sched_legacy;
    int script;               // jpeg_viewer_bench(): 0 = single-image script (23 s), 1 = chapter script (44 s)
} jv_cfg_t;

// Runs the viewer until a tap (or max_ms). Takes over the panel: the caller
// must make sure no LVGL flush is in flight, and repaint afterwards.
// JV_E_UNSUPPORTED refers to the opening file (path / chain_start).
int jpeg_viewer_run(FATFS *fs, const char *path, const jv_cfg_t *cfg);

// Boot benchmark: scripted drags and flings on `path` (base->script picks
// the script), with profile lines, with the given base configuration
// (display path, stage, power sampling, tag, chain, scheduling);
// input/max_ms/verbose are set here.
int jpeg_viewer_bench(FATFS *fs, const char *path, const jv_cfg_t *base);
