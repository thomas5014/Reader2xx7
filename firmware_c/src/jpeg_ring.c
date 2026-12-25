// jpeg_ring.c -- see jpeg_ring.h.
#include "jpeg_ring.h"

#include <string.h>

static void rs_begin(void *ctx, int w, int rows) {
    (void)w;
    (void)rows;
    jring_t *g = (jring_t *)ctx;
    if (g->out.begin) g->out.begin(g->out.ctx);
}
static void rs_put(void *ctx, const uint16_t *src, int pitch, int x, int y, int w, int h) {
    jring_t *g = (jring_t *)ctx;
    int y_img = g->run_a * g->mh + y; // band top is MCU-aligned: one MCU row never wraps
    g->out.put(g->out.ctx, src, pitch, x, y_img % g->RP, w, h);
}
static void rs_finish(void *ctx) {
    jring_t *g = (jring_t *)ctx;
    if (g->out.finish) g->out.finish(g->out.ctx);
}

int jring_init(jring_t *g, jstream_t *js, int ring_px_rows, int32_t *slot_tbl, int slot_cap,
               const jring_out_t *out, int vis_rows) {
    memset(g, 0, sizeof *g);
    if (!js || !js->img || !out || !out->put || !slot_tbl) return JSTREAM_E_ARG;
    g->js = js;
    g->out = *out;
    g->w = js->w;
    g->h = js->h;
    g->mh = js->mh;
    g->rows = js->rows;
    g->R = ring_px_rows / g->mh;
    g->RP = g->R * g->mh;
    // a viewport starting mid-row touches ceil(vis/mh) + 1 MCU rows; keep one spare
    int need = (vis_rows + g->mh - 1) / g->mh + 2;
    if (g->R > slot_cap || g->R < need) return JSTREAM_E_ARG;
    g->slot = slot_tbl;
    for (int i = 0; i < g->R; i++) g->slot[i] = -1;
    g->avail = g->rows;
    return JSTREAM_OK;
}

void jring_set_window(jring_t *g, int vt, int vb, int dir) {
    int vis = vb - vt + 1;
    int spare = g->R - vis;
    if (spare < 0) spare = 0;
    int behind = dir > 0 ? spare / 4 : dir < 0 ? spare - spare / 4 : spare / 2;
    int wlo = vt - behind;
    int hi = g->rows - g->R;
    if (wlo > hi) wlo = hi;
    if (wlo < 0) wlo = 0;
    g->wlo = wlo;
}

static int lim_lo(const jring_t *g) { return g->wlo; }
static int lim_hi(const jring_t *g) { // exclusive
    int hi = g->wlo + g->R;
    return hi < g->avail ? hi : g->avail;
}
static int missing(const jring_t *g, int r) { return r >= lim_lo(g) && r < lim_hi(g) && !jring_has(g, r); }

// first missing row in [lo, hi] scanning down, extended into a forward run
static int run_down(const jring_t *g, int lo, int hi, int max_rows, int *a, int *b) {
    for (int r = lo; r <= hi; r++) {
        if (!missing(g, r)) continue;
        int e = r;
        while (e <= hi && missing(g, e) && e - r < max_rows) e++;
        *a = r;
        *b = e;
        return 1;
    }
    return 0;
}

// nearest missing row in [lo, hi] scanning up from hi; the run starts at the
// checkpoint boundary at or above it (or the top of the missing block, if
// lower) so the restore discards nothing, and goes forward from there
static int run_up(const jring_t *g, int lo, int hi, int max_rows, int *a, int *b) {
    int I = g->js->cfg.cp_interval;
    for (int m = hi; m >= lo; m--) {
        if (!missing(g, m)) continue;
        int s = (m / I) * I;
        // the missing block above m; past the region's own limit too, down
        // to the checkpoint boundary, so the restore lands exactly at s
        int floor_ = lo < s ? lo : s;
        int top = m;
        while (top - 1 >= floor_ && missing(g, top - 1)) top--;
        if (s < top) s = top;
        int e = m + 1;
        if (e - s > max_rows) e = s + max_rows;
        *a = s;
        *b = e;
        return 1;
    }
    return 0;
}

int jring_plan(const jring_t *g, int vt, int vb, int dir, int ahead, int behind, int max_rows,
               int *a, int *b) {
    if (max_rows < 1) max_rows = 1;
    // demand: the viewport itself, carried on into the ahead region when going down
    int dem_hi = vb + (dir > 0 ? ahead : 0);
    for (int r = vt; r <= vb; r++) {
        if (!missing(g, r)) continue;
        int e = r;
        while (e <= dem_hi && missing(g, e) && e - r < max_rows) e++;
        *a = r;
        *b = e;
        return JRING_PLAN_DEMAND;
    }
    // ahead in the scroll direction (down when idle), then the other side
    if (dir >= 0) {
        if (ahead > 0 && run_down(g, vb + 1, vb + ahead, max_rows, a, b)) return JRING_PLAN_AHEAD;
        if (behind > 0 && run_up(g, vt - behind, vt - 1, max_rows, a, b)) return JRING_PLAN_BEHIND;
    } else {
        if (ahead > 0 && run_up(g, vt - ahead, vt - 1, max_rows, a, b)) return JRING_PLAN_AHEAD;
        if (behind > 0 && run_down(g, vb + 1, vb + behind, max_rows, a, b)) return JRING_PLAN_BEHIND;
    }
    return JRING_PLAN_NONE;
}

int jring_decode(jring_t *g, int a, int b, int kind) {
    if (a < g->wlo) a = g->wlo;
    if (b > lim_hi(g)) b = lim_hi(g);
    if (a < 0) a = 0;
    if (a >= b) return JSTREAM_OK;
    // The session reaches `a` from where it is, from a checkpoint or from a
    // reopen at row 0 (the choice jstream_seek_row() makes, repeated here);
    // the rows on the way are decoded anyway, so start the band there and
    // store them (inside W) instead of discarding them.
    const jstream_t *s = g->js;
    int I = s->cfg.cp_interval;
    int k = a / I;
    if (k > s->cp_count) k = s->cp_count;
    int start = k * I;
    if (s->pos >= 0 && s->pos <= a && s->pos >= start) start = s->pos;
    if (start < a) a = start > g->wlo ? start : g->wlo;
    for (int r = a; r < b; r++) g->slot[r % g->R] = -1; // being overwritten
    const jstream_stats_t *js = &g->js->st;
    uint32_t rest0 = js->cp_restored, reop0 = js->reopens, disc0 = js->rows_discarded;
    g->run_a = a;
    jstream_sink_t sink = { rs_begin, rs_put, rs_finish, g, NULL };
    int r = jstream_render(g->js, a * g->mh, (b - a) * g->mh, &sink);
    g->st.runs++;
    if (kind == JRING_PLAN_DEMAND) g->st.demand_runs++;
    else if (kind == JRING_PLAN_AHEAD) g->st.ahead_runs++;
    else if (kind == JRING_PLAN_BEHIND) g->st.behind_runs++;
    g->st.restores += js->cp_restored - rest0;
    g->st.reopens += js->reopens - reop0;
    g->st.rows_discarded += js->rows_discarded - disc0;
    int good = b;
    if (r == JSTREAM_E_DECODE) {
        if (g->js->bad_row < g->avail) g->avail = g->js->bad_row;
        if (good > g->avail) good = g->avail;
    } else if (r != JSTREAM_OK) {
        good = a; // read error: nothing of this run is trusted; retried later
        g->st.io_errors++;
    }
    for (int row = a; row < good; row++) g->slot[row % g->R] = row;
    if (good > a) g->st.rows_stored += (uint32_t)(good - a);
    return r;
}

int jring_view(const jring_t *g, int top, int rows, int *r1, int *n1, int *n2) {
    int ok = 1;
    for (int r = top / g->mh; r <= (top + rows - 1) / g->mh; r++)
        if (!jring_has(g, r)) { ok = 0; break; }
    *r1 = top % g->RP;
    *n1 = g->RP - *r1 < rows ? g->RP - *r1 : rows;
    *n2 = rows - *n1;
    return ok;
}
