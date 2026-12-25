// jpeg_stream.h -- streamed, seekable JPEG decoding on top of the resumable
// production decoder (JPEG_decodeRows()/checkpoints, jpeg.inl local patch).
//
// The compressed file is never loaded whole: the decoder reads through a
// caller-supplied input window (32 KB of SRAM on the device, refilled through
// FatFs by jpeg_stream_fatfs.c), and any band of output rows can be rendered
// in any order. To reach a row the session continues from wherever it is,
// restores the nearest checkpoint at or above the target, or reopens at row 0
// -- whichever starts closest -- and decodes forward, discarding rows above
// the band. Checkpoints are saved every cp_interval MCU rows (contiguous
// from the top, as the decode first passes them) into caller storage
// (PSRAM on the device), so a backward seek redecodes at most
// cp_interval - 1 rows before the band.
//
// Pure C, no SDK/FatFs/DMA dependencies: the input and output are callbacks
// (jstream_src_t / jstream_sink_t), so tools/jpeg_stream_test.c runs the same
// file on the host against the single-pass decoder.
//
// Baseline JPEGs at full scale only (JPEG_openStream() + options 0); other
// files report JSTREAM_E_UNSUPPORTED and the caller falls back to the
// whole-file path (jpeg_decode_to_rgb565()).
#pragma once

#include <stdint.h>
#ifndef __LINUX__
#define __LINUX__ // JPEGDEC.h: plain stdlib headers, no Arduino.h
#endif
#include "jpegdec/JPEGDEC.h"

#define JSTREAM_CP_INTERVAL_DEFAULT 8 // MCU rows (128 px for 4:2:0)
#define JSTREAM_LAT_LOG 256           // refill latencies kept for percentiles

enum {
    JSTREAM_OK = 0,
    JSTREAM_E_OPEN = -1,        // header parse failed
    JSTREAM_E_UNSUPPORTED = -2, // progressive / unsupported layout
    JSTREAM_E_IO = -3,          // source read failed
    JSTREAM_E_DECODE = -4,      // corrupt/truncated data (incl. the EOF guard)
    JSTREAM_E_ARG = -5,
    JSTREAM_YIELD = 1,          // render(): the sink's more() asked to stop between MCU rows
};

// Input: read len bytes at file offset off into dst; *got = bytes read
// (short only at end of file). Returns 0 on success.
typedef struct {
    int (*read_at)(void *ctx, uint32_t off, uint8_t *dst, uint32_t len, uint32_t *got);
    void *ctx;
    uint32_t size; // file size in bytes
} jstream_src_t;

// Output for one rendered band: begin(w, rows) once, put() for each decoded
// strip piece (y relative to the band top, already clipped to the band),
// finish() once at the end (also after an error or a yield). more(), if
// set, is asked after every decoded MCU row (also rows decoded only to get
// past them) whether another row may follow; 0 ends the render early with
// JSTREAM_YIELD (at least one row is always decoded).
typedef struct {
    void (*begin)(void *ctx, int w, int rows);
    void (*put)(void *ctx, const uint16_t *src, int src_pitch, int x, int y, int w, int h);
    void (*finish)(void *ctx);
    void *ctx;
    int (*more)(void *ctx);
} jstream_sink_t;

typedef struct {
    uint8_t *win;              // input window (SRAM)
    uint32_t win_size;         // bytes, e.g. 32768
    uint32_t win_align;        // refill start alignment (power of 2, <= win_size), e.g. 512
    int cp_interval;           // MCU rows between checkpoints, >= 1 (0 = default)
    JPEGCHECKPOINT *cp_store;  // checkpoint storage (PSRAM), may be NULL
    int cp_capacity;           // entries in cp_store
} jstream_cfg_t;

// Cumulative counters; snapshot and subtract to measure one operation.
// Cycle counts come from JSTREAM_NOW() (DWT cycle counter on the device).
typedef struct {
    uint32_t bytes_read;       // bytes requested from the source (read_at)
    uint32_t refills;          // read_at calls
    uint32_t refill_cyc_sum, refill_cyc_max;
    uint32_t lat_n;            // refills logged in lat[] (stops at JSTREAM_LAT_LOG)
    uint32_t lat[JSTREAM_LAT_LOG];
    uint32_t rows_decoded;     // MCU rows decoded (output or discarded)
    uint32_t rows_discarded;   // MCU rows decoded only to get past them
    uint32_t row_cyc_max;      // slowest single MCU row (decode + refills + output)
    uint32_t row_max_refills;  // refills during that row
    uint32_t cp_saved, cp_restored, reopens;
    uint32_t cp_save_cyc, cp_restore_cyc, reopen_cyc;
} jstream_stats_t;

typedef struct jstream {
    JPEGIMAGE *img;            // caller-owned decoder state (~22 KB, SRAM)
    jstream_src_t src;
    jstream_cfg_t cfg;
    JPEGRESUME res;
    int w, h, mh, rows;        // image size, MCU height, MCU rows
    int pos;                   // next MCU row the session decodes (rows = done)
    int cp_count;              // checkpoints [0, cp_count) valid; k is at row (k+1)*cp_interval
    int err;                   // sticky JSTREAM_E_* once the data proved bad
    int bad_row;               // MCU row where decoding failed (rows if none seen)
    int io_err;                // set by a failed refill, consumed by the row that saw it
    uint32_t win_off, win_len; // file range currently in the window
    // current band
    const jstream_sink_t *sink;
    int band_top, band_end;    // pixel rows [top, end) go to the sink
    jstream_stats_t st;
} jstream_t;

// Opens the file and parses the header. img and cfg storage must outlive the
// session. Returns JSTREAM_OK or a JSTREAM_E_* code.
int jstream_open(jstream_t *s, JPEGIMAGE *img, const jstream_src_t *src, const jstream_cfg_t *cfg);

// Renders pixel rows [top, top + rows) (clipped to the image) to the sink.
// Returns JSTREAM_OK, or an error once a row the band needs fails to decode
// (rows before it have been delivered), or JSTREAM_YIELD when the sink's
// more() stopped it: MCU rows up to s->pos have been delivered (or, if the
// session stopped before the band, none), and the session continues from
// s->pos next time at no extra cost.
int jstream_render(jstream_t *s, int top, int rows, const jstream_sink_t *sink);

// Positions the session so the next decode starts at MCU row `row`
// (discarding rows above it); render() does this itself.
int jstream_seek_row(jstream_t *s, int row);

void jstream_close(jstream_t *s);

// Several sessions (one per file) can share one JPEGIMAGE and input window,
// taking turns: park the active session (saves its decoder state, which
// includes derived tables outside the JPEGIMAGE, into buf, JPEG_sessionSize()
// bytes) before another session uses the image -- including before
// jstream_open() of a new one -- and unpark it to make it active again. An
// unparked session continues exactly where it was parked (position,
// checkpoints, errors); only its input window is refilled, since the other
// sessions overwrote it.
void jstream_park(jstream_t *s, void *buf);
void jstream_unpark(jstream_t *s, const void *buf);
