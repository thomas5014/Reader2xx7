// jpeg_stream.c -- see jpeg_stream.h.
//
// Session model: the decoder is always either at a row boundary (paused,
// res.y == pos), finished (pos == rows), or dead after an error. To produce
// MCU row r it must be at row r first; jstream_seek_row() picks the closest
// start at or above r among (a) where the session already is, (b) the last
// saved checkpoint at or above r, (c) a reopen at row 0, then decodes
// forward one MCU row per JPEG_decodeRows() call, discarding the output of
// rows above the band. One row per call costs ~0.2% (measured on hardware,
// jres) and gives the per-row timing and checkpoint hook used here.
//
// Checkpoints are only ever appended (k at MCU row (k+1)*cp_interval, taken
// the first time a decode passes that row), so the valid set is always the
// prefix [0, cp_count) and needs no per-entry flags. A checkpoint restores
// the complete input state (2 KB filtered buffer + bit reservoir + file
// position + DC predictors + restart count, JPEGCHECKPOINT), so a restored
// decode is exactly the continuous one; the only thing the window has to
// get right is serving the same bytes for the same file offsets.
#ifndef __LINUX__
#define __LINUX__ // JPEGDEC.h: plain stdlib headers, no Arduino.h
#endif
#include "jpeg_stream.h"

#include <string.h>

#ifndef JSTREAM_NOW
#include "hardware/structs/m33.h"
#define JSTREAM_NOW() (m33_hw->dwt_cyccnt)
#endif

static int32_t js_read(JPEGFILE *pf, uint8_t *buf, int32_t len);
static int32_t js_seek(JPEGFILE *pf, int32_t pos);
static int js_draw(JPEGDRAW *d);

// ------------------------------------------------------------------ input

static int refill(jstream_t *s, uint32_t pos) {
    uint32_t base = pos & ~(s->cfg.win_align - 1);
    uint32_t len = s->src.size - base;
    if (len > s->cfg.win_size) len = s->cfg.win_size;
    uint32_t got = 0;
    uint32_t t0 = JSTREAM_NOW();
    int r = s->src.read_at(s->src.ctx, base, s->cfg.win, len, &got);
    uint32_t dt = JSTREAM_NOW() - t0;
    jstream_stats_t *st = &s->st;
    st->refills++;
    st->bytes_read += got;
    st->refill_cyc_sum += dt;
    if (dt > st->refill_cyc_max) st->refill_cyc_max = dt;
    if (st->lat_n < JSTREAM_LAT_LOG) st->lat[st->lat_n++] = dt;
    if (r != 0 || got <= pos - base) {
        s->win_len = 0;
        s->io_err = 1;
        return -1;
    }
    s->win_off = base;
    s->win_len = got;
    return 0;
}

// JPEG_READ_CALLBACK: same contract as readRAM() (full length unless EOF).
static int32_t js_read(JPEGFILE *pf, uint8_t *buf, int32_t len) {
    jstream_t *s = (jstream_t *)pf->fHandle;
    int32_t got = 0;
    while (got < len && pf->iPos < pf->iSize) {
        uint32_t pos = (uint32_t)pf->iPos;
        if (pos < s->win_off || pos >= s->win_off + s->win_len) {
            if (refill(s, pos)) break; // short read: the decoder sees EOF, io_err says why
        }
        uint32_t n = s->win_off + s->win_len - pos;
        if (n > (uint32_t)(len - got)) n = (uint32_t)(len - got);
        memcpy(buf + got, s->cfg.win + (pos - s->win_off), n);
        got += (int32_t)n;
        pf->iPos += (int32_t)n;
    }
    return got;
}

// JPEG_SEEK_CALLBACK: seekMem()'s clamping, so header parsing behaves exactly
// as with JPEG_openRAM(). Lazy: the window refills on the next read.
static int32_t js_seek(JPEGFILE *pf, int32_t pos) {
    if (pos < 0) pos = 0;
    else if (pos >= pf->iSize) pos = pf->iSize - 1;
    pf->iPos = pos;
    return pos;
}

// ----------------------------------------------------------------- output

static int js_draw(JPEGDRAW *d) {
    jstream_t *s = (jstream_t *)d->pUser;
    int y0 = d->y, y1 = d->y + d->iHeight;
    if (y1 > s->h) y1 = s->h;
    int a = y0 > s->band_top ? y0 : s->band_top;
    int b = y1 < s->band_end ? y1 : s->band_end;
    if (a < b && s->sink)
        s->sink->put(s->sink->ctx, d->pPixels + (size_t)(a - y0) * (size_t)d->iWidth, d->iWidth,
                     d->x, a - s->band_top, d->iWidthUsed, b - a);
    return 1; // never stop: pausing needs bContinue (jpeg.inl)
}

// ---------------------------------------------------------------- session

static int reopen(jstream_t *s) {
    uint32_t t0 = JSTREAM_NOW();
    memset(&s->res, 0, sizeof s->res);
    s->pos = 0;
    s->io_err = 0;
    int ok = JPEG_openStream(s->img, s, (int32_t)s->src.size, js_read, js_seek, js_draw);
    s->img->pUser = s;
    s->st.reopens++;
    s->st.reopen_cyc += JSTREAM_NOW() - t0;
    if (s->io_err) { // even if parsing "succeeded" on a short header read
        s->io_err = 0;
        s->pos = -1;
        return JSTREAM_E_IO;
    }
    if (!ok) {
        s->pos = -1;
        return JSTREAM_E_OPEN;
    }
    return JSTREAM_OK;
}

int jstream_open(jstream_t *s, JPEGIMAGE *img, const jstream_src_t *src, const jstream_cfg_t *cfg) {
    memset(s, 0, sizeof *s);
    if (!img || !src || !src->read_at || !cfg || !cfg->win || cfg->win_size == 0 ||
        cfg->win_align == 0 || (cfg->win_align & (cfg->win_align - 1)) || cfg->win_align > cfg->win_size ||
        src->size == 0 || src->size > 0x7fffffffu)
        return JSTREAM_E_ARG;
    s->img = img;
    s->src = *src;
    s->cfg = *cfg;
    if (s->cfg.cp_interval <= 0) s->cfg.cp_interval = JSTREAM_CP_INTERVAL_DEFAULT;
    if (!s->cfg.cp_store) s->cfg.cp_capacity = 0;
    int r = reopen(s);
    s->st.reopens = 0; // the initial open isn't a seek cost
    s->st.reopen_cyc = 0;
    if (r) return r;
    if (img->ucMode == 0xc2) return JSTREAM_E_UNSUPPORTED; // progressive: JPEGDEC draws DC only, 1/8 scale
    s->w = img->iWidth;
    s->h = img->iHeight;
    s->mh = JPEG_getMCUHeight(img, 0);
    s->rows = (s->h + s->mh - 1) / s->mh;
    s->bad_row = s->rows;
    if (s->w <= 0 || s->h <= 0) return JSTREAM_E_OPEN;
    return JSTREAM_OK;
}

void jstream_close(jstream_t *s) {
    if (s->img) JPEG_close(s->img);
    s->img = NULL;
    s->pos = -1;
}

void jstream_park(jstream_t *s, void *buf) {
    if (s->img) JPEG_saveSession(s->img, buf);
}

void jstream_unpark(jstream_t *s, const void *buf) {
    if (!s->img) return;
    JPEG_restoreSession(s->img, buf);
    s->win_off = s->win_len = 0; // the shared window holds another file's bytes now
}

// Decodes MCU row s->pos.
static int step(jstream_t *s) {
    jstream_stats_t *st = &s->st;
    int row = s->pos;
    uint32_t refills0 = st->refills;
    uint32_t t0 = JSTREAM_NOW();
    int state = JPEG_decodeRows(s->img, &s->res, 0, 0, 0, row + 1);
    uint32_t dt = JSTREAM_NOW() - t0;
    st->rows_decoded++;
    if ((row + 1) * s->mh <= s->band_top || row * s->mh >= s->band_end) st->rows_discarded++;
    if (dt > st->row_cyc_max) {
        st->row_cyc_max = dt;
        st->row_max_refills = st->refills - refills0;
    }
    if (s->io_err) {
        // A failed refill looks like a short read (EOF) to the decoder. Before
        // the real end of the file the EOF guard doesn't fire and the decoder
        // would go on with stale buffer bytes: this row's output may be wrong
        // and no checkpoint may be taken from here. Kill the session; the
        // caller retries (restore/reopen re-reads everything needed).
        s->io_err = 0;
        s->pos = -1;
        return JSTREAM_E_IO;
    }
    if (state == JPEG_RES_PAUSED) {
        s->pos = s->res.y; // == row + 1
        int I = s->cfg.cp_interval;
        if (s->pos % I == 0 && s->pos / I - 1 == s->cp_count && s->cp_count < s->cfg.cp_capacity) {
            uint32_t c0 = JSTREAM_NOW();
            JPEG_saveCheckpoint(s->img, &s->res, &s->cfg.cp_store[s->cp_count]);
            st->cp_save_cyc += JSTREAM_NOW() - c0;
            st->cp_saved++;
            s->cp_count++;
        }
        return JSTREAM_OK;
    }
    if (state == JPEG_RES_DONE) {
        s->pos = s->rows;
        return JSTREAM_OK;
    }
    // ERROR (STOPPED can't happen: js_draw never stops). The session is dead
    // until the next restore/reopen. Bad data isn't transient (a checkpoint
    // replays it exactly), so remember where it is.
    s->pos = -1;
    if (row < s->bad_row) s->bad_row = row;
    s->err = JSTREAM_E_DECODE;
    return JSTREAM_E_DECODE;
}

int jstream_seek_row(jstream_t *s, int row) {
    if (!s->img || row < 0 || row > s->rows) return JSTREAM_E_ARG;
    if (row > s->bad_row) return s->err; // rows past bad data can't be reached
    if (s->pos == row) return JSTREAM_OK;

    int I = s->cfg.cp_interval;
    int cur = (s->pos >= 0 && s->pos <= row) ? s->pos : -1;
    int k = row / I; // checkpoints at rows I..k*I lie at or above `row`
    if (k > s->cp_count) k = s->cp_count;
    int cp_row = k * I; // 0: no checkpoint, reopen
    if (cur < cp_row) {
        if (k > 0) {
            uint32_t t0 = JSTREAM_NOW();
            // into the same JPEGIMAGE: s->res keeps bQuantFixed for this session
            if (!JPEG_restoreCheckpoint(s->img, &s->res, &s->cfg.cp_store[k - 1])) return JSTREAM_E_ARG;
            s->st.cp_restore_cyc += JSTREAM_NOW() - t0;
            s->st.cp_restored++;
            s->pos = cp_row;
        } else {
            int r = reopen(s);
            if (r) return r;
        }
    }
    while (s->pos < row) {
        int r = step(s);
        if (r) return r;
        if (s->pos < row && s->sink && s->sink->more && !s->sink->more(s->sink->ctx)) return JSTREAM_YIELD;
    }
    return JSTREAM_OK;
}

int jstream_render(jstream_t *s, int top, int rows, const jstream_sink_t *sink) {
    if (!s->img || !sink) return JSTREAM_E_ARG;
    if (top < 0) { rows += top; top = 0; }
    if (top + rows > s->h) rows = s->h - top;
    if (rows <= 0) return JSTREAM_OK;
    int r0 = top / s->mh, r1 = (top + rows - 1) / s->mh;

    sink->begin(sink->ctx, s->w, rows);
    s->sink = sink;
    s->band_top = top;
    s->band_end = top + rows;
    int r = JSTREAM_OK;
    if (r1 >= s->bad_row) r = s->err; // known bad: deliver what precedes it, then fail
    int last = r ? s->bad_row - 1 : r1;
    if (last >= r0) {
        int e = jstream_seek_row(s, r0);
        while (!e && s->pos <= last) {
            e = step(s);
            if (!e && s->pos <= last && sink->more && !sink->more(sink->ctx)) e = JSTREAM_YIELD;
        }
        if (e) r = e;
    }
    sink->finish(sink->ctx);
    s->sink = NULL;
    s->band_top = s->band_end = 0;
    return r;
}
