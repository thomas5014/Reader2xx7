// jpeg_ring.h -- a ring of decoded MCU rows on top of a jpeg_stream session,
// for pixel-granular scrolling through arbitrarily tall images.
//
// Layout: the ring holds R whole MCU rows (R = ring_rows / mh, e.g. 3200 px
// / 16 = 200), packed at the image width. Image MCU row r lives in slot
// r mod R, i.e. at ring pixel row (r mod R) * mh, so every internal boundary
// is MCU-aligned, an MCU row never straddles the wrap, and any pixel row y
// is at ring row y mod (R * mh). A viewport of V pixel rows starting at any
// pixel row is one or two contiguous runs of the ring (two when it wraps).
//
// Writes are confined to a window W of R consecutive MCU rows that contains
// the viewport (jring_set_window(), biased towards the scroll direction).
// Rows of W map to distinct slots, so decoding a row of W can only evict a
// row outside W -- never a row on screen. Rows outside W stay valid until
// their slot is reused (slot[] records which image row each slot holds).
//
// Decoding is always forward and in whole MCU rows: a run [a, b) is one
// jstream_render() of pixel rows [a*mh, b*mh), so after it the session is
// paused exactly at row b and the next run starting at b continues without a
// restore. (Bands with a non-MCU-aligned bottom edge share their last MCU row
// with the next band, which then has to restore a checkpoint and redecode up
// to cp_interval - 1 rows: the cause of the 7 discarded rows per "scroll:
// next 128 px" step in the step-2 benchmark.)
//
// Pure C; output goes through jring_out_t (DMA strips on the device, memcpy
// in tools/jpeg_ring_test.c).
#pragma once

#include <stdint.h>
#include "jpeg_stream.h"

// Output of decoded pixels into the ring: put() receives strip pieces with y
// already translated to the ring pixel row; finish() returns once every
// put() of the run has landed (DMA complete).
typedef struct {
    void (*begin)(void *ctx);
    void (*put)(void *ctx, const uint16_t *src, int pitch, int x, int y_ring, int w, int h);
    void (*finish)(void *ctx);
    void *ctx;
} jring_out_t;

typedef struct {
    uint32_t runs, rows_stored, demand_runs, ahead_runs, behind_runs;
    uint32_t restores, reopens, rows_discarded; // from the jstream session, during runs
    uint32_t io_errors;
} jring_stats_t;

enum { JRING_PLAN_NONE = 0, JRING_PLAN_DEMAND, JRING_PLAN_AHEAD, JRING_PLAN_BEHIND };

typedef struct {
    jstream_t *js;
    jring_out_t out;
    int w, h, mh, rows;      // image geometry (rows = MCU rows)
    int R, RP;               // ring size in MCU rows / pixel rows (RP = R * mh)
    int32_t *slot;           // R entries: image MCU row held by each slot, -1 = none
    int wlo;                 // write window [wlo, wlo + R)
    int avail;               // MCU rows [0, avail) can be decoded (avail < rows after bad data)
    int run_a;               // during a run: first row (band top / mh)
    jring_stats_t st;
} jring_t;

// ring_px_rows is rounded down to whole MCU rows; slot_tbl needs
// ring_px_rows / mh entries (slot_cap). Returns JSTREAM_OK or JSTREAM_E_ARG
// (ring too small for vis_rows + 2 MCU rows).
int jring_init(jring_t *g, jstream_t *js, int ring_px_rows, int32_t *slot_tbl, int slot_cap,
               const jring_out_t *out, int vis_rows);

static inline int jring_has(const jring_t *g, int r) {
    return r >= 0 && r < g->rows && g->slot[r % g->R] == r;
}

// Places the write window around MCU rows [vt, vb] (the viewport), leaving
// three quarters of the spare room on the side the content scrolls towards
// (dir > 0: towards the bottom of the image, < 0: towards the top, 0: even).
void jring_set_window(jring_t *g, int vt, int vb, int dir);

// Next run to decode for viewport MCU rows [vt, vb]: missing viewport rows
// first (DEMAND), then up to `ahead` rows past the viewport in dir (AHEAD),
// then up to `behind` rows on the other side (BEHIND); at most max_rows
// rows, inside W and below avail. Returns JRING_PLAN_* and the run [*a, *b).
int jring_plan(const jring_t *g, int vt, int vb, int dir, int ahead, int behind, int max_rows,
               int *a, int *b);

// Decodes MCU rows [a, b) (clipped to W and avail) into the ring.
// Returns JSTREAM_OK or the jstream error (E_DECODE lowers avail).
int jring_decode(jring_t *g, int a, int b, int kind);

// The viewport [top, top + rows) in pixels as up to two ring runs: ring
// pixel row *r1 for *n1 rows, then ring row 0 for *n2 rows. Returns 1 if
// every MCU row it touches is in the ring.
int jring_view(const jring_t *g, int top, int rows, int *r1, int *n1, int *n2);
