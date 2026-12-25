// jpeg_doc.h -- a "document" of consecutive JPEG files stacked vertically
// (e.g. a manhwa chapter split into strips), scrolled as one continuous
// image: one decoded-row ring for the whole document, one jstream session
// per file (up to JDOC_SLOTS kept, taking turns on the shared JPEGIMAGE via
// jstream_park()/unpark()), and files probed (header parsed) lazily as the
// viewport approaches them.
//
// Document coordinates: pixel row 0 is the top of the file the document was
// opened at; files below follow at increasing rows, files above at negative
// rows, with no gap. All files have the opening file's width; a file of
// another width, or one jstream can't do (progressive, unreadable), ends the
// document on that side.
//
// Ring: RP pixel rows; document row Y lives at ring row Y mod RP, so the
// viewport is one or two contiguous runs whatever files it spans (the
// display path is the single-file one). tag[] records which document row
// each ring row holds. Writes are confined to a window W of RP consecutive
// document rows containing the viewport (jdoc_set_window(), biased towards
// the scroll direction), so decoding never evicts a row on screen. File
// boundaries are not MCU aligned in the ring, so an MCU row can straddle the
// ring's end: put() gets y_ring in [0, RP) and h rows that continue at ring
// row 0 past RP.
//
// Decoding works as in jpeg_ring.c: whole MCU rows of one file per run,
// always forward, starting from the session position or the checkpoint at
// or above the run (rows decoded on the way are stored, inside W). Rows a
// file can't decode (corrupt or truncated data) are cleared (clear()) and
// the document continues past them. A run can stop between MCU rows (the
// ops' more() callback, for frame deadlines); the session then continues
// from there.
//
// Headers: the next file on each side is probed (opened, header parsed --
// the only way to learn its height) once the known document ends within the
// look-ahead: past the rows the decoder may fill on that side (the decode
// margin, clipped to W) by a further `lead` rows, so decoding never waits
// for a header. Several short files can be probed in a row. A probe keeps
// its session (it continues at row 0 later); the slot it needs is taken
// from a file outside the look-ahead range when there is one, and the
// probe is not planned otherwise (unless urgent: the document ends within a
// screen of the viewport).
//
// Pure C; tools/jpeg_doc_test.c runs it on the host against the single-pass
// decoder.
#pragma once

#include <stdint.h>
#include "jpeg_stream.h"

#define JDOC_MAX_FILES 64
#define JDOC_SLOTS     8

typedef struct {
    // Opens chain file `file` into session slot `slot` and parses its header
    // (the doc has parked the active session first); *js = the session.
    // Returns JSTREAM_OK or a JSTREAM_E_* code (E_UNSUPPORTED: progressive,
    // too wide, ...). close() releases the slot (also after a failed open).
    int (*open)(void *ctx, int file, int slot, jstream_t **js);
    void (*close)(void *ctx, int slot);
    // Ring output, per decode run: begin(), put() per strip piece (y_ring in
    // [0, RP); rows past RP continue at ring row 0), finish() once every
    // put() has landed. clear(): fill ring rows [y_ring, y_ring + h) (never
    // past RP) for rows that can't be decoded. begin/finish may be NULL.
    void (*begin)(void *ctx);
    void (*put)(void *ctx, const uint16_t *src, int pitch, int x, int y_ring, int w, int h);
    void (*finish)(void *ctx);
    void (*clear)(void *ctx, int y_ring, int h);
    void *ctx;
    // optional: may a decode run go on with another MCU row (deadline)?
    // NULL: always. Asked after each row; a run decodes at least one.
    int (*more)(void *ctx);
    // optional: a microsecond clock, to time session switches (stats)
    uint32_t (*now_us)(void *ctx);
} jdoc_ops_t;

typedef struct {
    int probed;
    int h, mh, rows;   // geometry
    int base;          // document row of the file's top
    int avail;         // MCU rows [0, avail) decode; the rest are cleared
    int slot;          // session slot, -1: none
} jdoc_file_t;

typedef struct {
    uint32_t runs, rows_stored, demand_runs, ahead_runs, behind_runs, cleared_rows, decode_errors, io_errors;
    uint32_t probes, chain_ends, opens, evictions, switches;
    uint32_t urgent_probes;      // probes planned as urgent (the document ended within a screen)
    uint32_t kept_evictions;     // evictions that had to take a session inside the look-ahead range
    uint32_t yields;             // decode runs stopped early by more()
    uint32_t switch_us, open_us; // time in unpark (switches) / reopen after eviction (opens), with now_us
    uint32_t switch_us_max;
    // decoder counters summed over all sessions; the *_max fields are maxima
    // since the caller last zeroed them
    jstream_stats_t dec;
} jdoc_stats_t;

enum { JDOC_PLAN_NONE = 0, JDOC_PLAN_DEMAND, JDOC_PLAN_AHEAD, JDOC_PLAN_BEHIND, JDOC_PLAN_PROBE };

// What jdoc_plan() looks for, around the viewport, in pixel rows.
typedef struct {
    int ahead, behind;     // decode margins in / against the scroll direction
    int lead, lead_back;   // header look-ahead past the decode margin (clipped to W), same sides
    int max_rows;          // decode run cap, MCU rows (>= 1)
    int probe_ok;          // 0: no time for a probe now (urgent ones are still planned)
    int legacy;            // the previous policy, for comparison: probe when the document ends
                           // within a screen + the margin, LRU eviction, no look-ahead lead
} jdoc_look_t;

typedef struct {
    int kind;      // JDOC_PLAN_*
    int file;      // chain index
    int a, b;      // MCU rows [a, b) of the file (decode runs)
    int urgent;    // PROBE: the document ends within a screen of the viewport
    int keep_lo, keep_hi; // document rows whose files' sessions an eviction should spare
} jdoc_run_t;

typedef struct {
    jdoc_ops_t ops;
    int n, start;              // chain length, file opened at
    int lo, hi;                // probed files [lo, hi] (contiguous)
    int end_lo, end_hi;        // usable files lie within [end_lo, end_hi]
    int w, vis, cp_interval;
    int RP;                    // ring pixel rows
    int slots;                 // session slots used, <= JDOC_SLOTS
    int32_t *tag;              // RP entries: document row held (INT32_MIN: none)
    int wlo;                   // write window [wlo, wlo + RP)
    jstream_t *js[JDOC_SLOTS];
    void *park[JDOC_SLOTS];    // JPEG_sessionSize() bytes each
    int slot_file[JDOC_SLOTS]; // -1: free
    uint32_t slot_tick[JDOC_SLOTS], tick;
    int active;                // slot whose state is in the JPEGIMAGE, -1: none
    int run_y0;                // during a run: document row of the band top
    jdoc_file_t f[JDOC_MAX_FILES];
    jdoc_stats_t st;
} jdoc_t;

// Opens the document at chain file `start` of n, then probes further files
// (down, then up) until it is max_vis rows tall or the chain ends; the
// viewport height is min(max_vis, that height). The ring gets
// min(ring_bytes / (2 * width), tag_cap) rows (at least vis + 3 MCU rows,
// else JSTREAM_E_ARG). Sessions: `slots` (1..JDOC_SLOTS; 0: JDOC_SLOTS),
// park[0..slots). Returns JSTREAM_OK or the opening file's error.
int jdoc_open(jdoc_t *d, const jdoc_ops_t *ops, int n, int start, void *const park[JDOC_SLOTS], int slots,
              int32_t *tag, int tag_cap, uint32_t ring_bytes, int max_vis, int cp_interval);
void jdoc_close(jdoc_t *d);

// Probed extent of the document: rows [top, bottom). Grows as files are probed.
static inline int jdoc_top(const jdoc_t *d) { return d->f[d->lo].base; }
static inline int jdoc_bottom(const jdoc_t *d) { return d->f[d->hi].base + d->f[d->hi].h; }
// Highest viewport top
static inline int jdoc_max_top(const jdoc_t *d) {
    int m = jdoc_bottom(d) - d->vis;
    return m > jdoc_top(d) ? m : jdoc_top(d);
}
// File holding document row y, or -1.
int jdoc_file_at(const jdoc_t *d, int y);

// Places the write window around the viewport [top, top + vis): three
// quarters of the spare room on the side the content scrolls towards
// (dir > 0: down the document, < 0: up, 0: even).
void jdoc_set_window(jdoc_t *d, int top, int dir);

// Next thing to do for the viewport at top, scrolling in dir (>= 0: down):
//   DEMAND  missing viewport rows (carried on into the ahead margin, dir > 0)
//   PROBE   urgent: the document ends within a screen of the viewport
//   PROBE   in dir, within the look-ahead (if lk->probe_ok and a slot can
//           be had without evicting a session inside the look-ahead range)
//   AHEAD   up to lk->ahead rows past the viewport in dir
//   PROBE   against dir, within its look-ahead (same conditions)
//   BEHIND  up to lk->behind rows on the other side
// (legacy: any probe within a screen + the margin, before AHEAD.) Decode
// runs have at most lk->max_rows MCU rows. Returns run->kind.
int jdoc_plan(const jdoc_t *d, int top, int dir, const jdoc_look_t *lk, jdoc_run_t *run);

// The session work a planned run starts with: 0 none (active session, a
// clear-only run, or nothing to do), 1 unpark a parked session (park the
// active one + restore ~22 KB; the input window refills on the first row),
// 2 open the file (evicted earlier, or a probe): f_open + header.
int jdoc_run_cost(const jdoc_t *d, const jdoc_run_t *run);

// Executes a run from jdoc_plan(): decodes it (clipped to W; may start
// earlier, at the session position or a checkpoint), clears undecodable
// rows, or probes. Decode errors and chain ends are absorbed (the rows get
// cleared / the document ends); returns JSTREAM_E_IO when the run failed to
// read (nothing of it is trusted; it is planned again later), or
// JSTREAM_YIELD when more() stopped it (the rows done are stored).
int jdoc_exec(jdoc_t *d, const jdoc_run_t *run);

// The viewport [top, top + vis) as up to two ring runs: ring row *r1 for
// *n1 rows, then ring row 0 for *n2 rows. Returns 1 if every row is there.
int jdoc_view(const jdoc_t *d, int top, int *r1, int *n1, int *n2);
