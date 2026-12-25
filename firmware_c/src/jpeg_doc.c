// jpeg_doc.c -- see jpeg_doc.h.
#include "jpeg_doc.h"

#include <limits.h>
#include <string.h>

#define TAG_NONE INT32_MIN
#define KEEP_NONE_LO INT_MAX // empty keep range
#define KEEP_NONE_HI INT_MIN

// ------------------------------------------------------------- geometry

static inline int rmod(const jdoc_t *d, int y) {
    int m = y % d->RP;
    return m < 0 ? m + d->RP : m;
}
static inline int r_y0(const jdoc_file_t *f, int r) { return f->base + r * f->mh; }
static inline int r_y1(const jdoc_file_t *f, int r) {
    int e = (r + 1) * f->mh;
    return f->base + (e < f->h ? e : f->h);
}
static inline int row_at(const jdoc_file_t *f, int y) { return (y - f->base) / f->mh; }

int jdoc_file_at(const jdoc_t *d, int y) {
    if (y < jdoc_top(d) || y >= jdoc_bottom(d)) return -1;
    for (int i = d->lo; i <= d->hi; i++)
        if (y < d->f[i].base + d->f[i].h) return i;
    return -1;
}

static int has(const jdoc_t *d, const jdoc_file_t *f, int r) {
    for (int y = r_y0(f, r), e = r_y1(f, r); y < e; y++)
        if (d->tag[rmod(d, y)] != y) return 0;
    return 1;
}
static int in_w(const jdoc_t *d, const jdoc_file_t *f, int r) {
    return r_y0(f, r) >= d->wlo && r_y1(f, r) <= d->wlo + d->RP;
}
static int missing(const jdoc_t *d, int fi, int r) {
    const jdoc_file_t *f = &d->f[fi];
    return r >= 0 && r < f->rows && in_w(d, f, r) && !has(d, f, r);
}
// rows below avail decode, the rest are cleared: a run is one or the other
static inline int same_class(const jdoc_file_t *f, int r, int e) { return (r < f->avail) == (e < f->avail); }

static void set_tags(jdoc_t *d, const jdoc_file_t *f, int a, int b, int valid) {
    if (a >= b) return;
    for (int y = r_y0(f, a), e = r_y1(f, b - 1); y < e; y++) d->tag[rmod(d, y)] = valid ? y : TAG_NONE;
}

// ------------------------------------------------------------- sessions

static void acc(jdoc_t *d, const jstream_stats_t *b, const jstream_stats_t *a) {
    jstream_stats_t *t = &d->st.dec;
    t->bytes_read += a->bytes_read - b->bytes_read;
    t->refills += a->refills - b->refills;
    t->refill_cyc_sum += a->refill_cyc_sum - b->refill_cyc_sum;
    t->rows_decoded += a->rows_decoded - b->rows_decoded;
    t->rows_discarded += a->rows_discarded - b->rows_discarded;
    t->cp_saved += a->cp_saved - b->cp_saved;
    t->cp_restored += a->cp_restored - b->cp_restored;
    t->reopens += a->reopens - b->reopens;
    t->cp_save_cyc += a->cp_save_cyc - b->cp_save_cyc;
    t->cp_restore_cyc += a->cp_restore_cyc - b->cp_restore_cyc;
    t->reopen_cyc += a->reopen_cyc - b->reopen_cyc;
    if (a->refill_cyc_max > t->refill_cyc_max) t->refill_cyc_max = a->refill_cyc_max;
    if (a->row_cyc_max > t->row_cyc_max) {
        t->row_cyc_max = a->row_cyc_max;
        t->row_max_refills = a->row_max_refills;
    }
}

static void park_active(jdoc_t *d) {
    if (d->active < 0) return;
    jstream_park(d->js[d->active], d->park[d->active]);
    d->active = -1;
}

static void detach(jdoc_t *d, int slot) {
    if (d->slot_file[slot] < 0) return;
    if (d->active == slot) d->active = -1;
    d->ops.close(d->ops.ctx, slot);
    d->f[d->slot_file[slot]].slot = -1;
    d->slot_file[slot] = -1;
    d->js[slot] = NULL;
}

static uint32_t clk(const jdoc_t *d) { return d->ops.now_us ? d->ops.now_us(d->ops.ctx) : 0u; }

// file overlaps document rows [lo, hi]
static int file_in(const jdoc_t *d, int file, int lo, int hi) {
    const jdoc_file_t *f = &d->f[file];
    return f->probed && f->base <= hi && f->base + f->h > lo;
}

// the slot to open a file in: a free one, else the least recently used one
// whose file lies outside the keep range [keep_lo, keep_hi] (*kept = 0),
// else the least recently used one (*kept = 1)
static int pick_slot(const jdoc_t *d, int keep_lo, int keep_hi, int *kept) {
    int best = -1, any = -1;
    *kept = 0;
    for (int i = 0; i < d->slots; i++) {
        if (d->slot_file[i] < 0) return i;
        if (any < 0 || d->slot_tick[i] < d->slot_tick[any]) any = i;
        if (!file_in(d, d->slot_file[i], keep_lo, keep_hi) && (best < 0 || d->slot_tick[i] < d->slot_tick[best]))
            best = i;
    }
    if (best >= 0) return best;
    *kept = 1;
    return any;
}

// pick_slot()'s slot, emptied (evicting its session); the active session
// is parked first either way, since the caller opens a file next
static int take_slot(jdoc_t *d, int keep_lo, int keep_hi) {
    park_active(d);
    int kept, s = pick_slot(d, keep_lo, keep_hi, &kept);
    if (d->slot_file[s] >= 0) {
        detach(d, s);
        d->st.evictions++;
        if (kept) d->st.kept_evictions++;
    }
    return s;
}

static void attach(jdoc_t *d, int slot, int file, jstream_t *js) {
    static const jstream_stats_t zero;
    d->js[slot] = js;
    d->slot_file[slot] = file;
    d->slot_tick[slot] = ++d->tick;
    d->f[file].slot = slot;
    d->active = slot;
    acc(d, &zero, &js->st); // header reads
}

// makes the file's session the active one (unpark, or reopen if evicted)
static int activate(jdoc_t *d, int file, int keep_lo, int keep_hi) {
    jdoc_file_t *f = &d->f[file];
    if (f->slot >= 0) {
        d->slot_tick[f->slot] = ++d->tick;
        if (d->active == f->slot) return JSTREAM_OK;
        uint32_t t0 = clk(d);
        park_active(d);
        jstream_unpark(d->js[f->slot], d->park[f->slot]);
        d->active = f->slot;
        d->st.switches++;
        uint32_t dt = clk(d) - t0;
        d->st.switch_us += dt;
        if (dt > d->st.switch_us_max) d->st.switch_us_max = dt;
        return JSTREAM_OK;
    }
    uint32_t t0 = clk(d);
    int slot = take_slot(d, keep_lo, keep_hi);
    jstream_t *js = NULL;
    int r = d->ops.open(d->ops.ctx, file, slot, &js);
    d->st.opens++;
    d->st.switches++;
    d->st.open_us += clk(d) - t0;
    if (r == JSTREAM_OK && (js->w != d->w || js->h != f->h || js->mh != f->mh)) r = JSTREAM_E_OPEN; // file changed
    if (r != JSTREAM_OK) {
        d->ops.close(d->ops.ctx, slot);
        return r == JSTREAM_E_IO ? JSTREAM_E_IO : JSTREAM_E_DECODE;
    }
    attach(d, slot, file, js);
    return JSTREAM_OK;
}

// Opens the next file on one side of the probed range (or the first file)
// and adds it to the layout. Any failure ends the document on that side.
static int probe(jdoc_t *d, int file, int keep_lo, int keep_hi) {
    int first = d->w == 0;
    int slot = take_slot(d, keep_lo, keep_hi);
    jstream_t *js = NULL;
    int r = d->ops.open(d->ops.ctx, file, slot, &js);
    d->st.probes++;
    if (r == JSTREAM_OK && !first && js->w != d->w) r = JSTREAM_E_UNSUPPORTED;
    if (r != JSTREAM_OK) {
        d->ops.close(d->ops.ctx, slot);
        if (first || file > d->hi) d->end_hi = file - 1;
        else d->end_lo = file + 1;
        d->st.chain_ends++;
        return r;
    }
    jdoc_file_t *f = &d->f[file];
    f->h = js->h;
    f->mh = js->mh;
    f->rows = js->rows;
    f->avail = js->rows;
    f->probed = 1;
    if (first) {
        f->base = 0;
        d->lo = d->hi = file;
        d->w = js->w;
    } else if (file > d->hi) {
        f->base = jdoc_bottom(d);
        d->hi = file;
    } else {
        f->base = jdoc_top(d) - f->h;
        d->lo = file;
    }
    attach(d, slot, file, js);
    return JSTREAM_OK;
}

// ----------------------------------------------------------------- open

int jdoc_open(jdoc_t *d, const jdoc_ops_t *ops, int n, int start, void *const park[JDOC_SLOTS], int slots,
              int32_t *tag, int tag_cap, uint32_t ring_bytes, int max_vis, int cp_interval) {
    memset(d, 0, sizeof *d);
    if (!ops || !ops->open || !ops->close || !ops->put || !ops->clear || !tag || n < 1 || n > JDOC_MAX_FILES ||
        start < 0 || start >= n || max_vis < 1 || slots < 0 || slots > JDOC_SLOTS)
        return JSTREAM_E_ARG;
    d->slots = slots ? slots : JDOC_SLOTS;
    d->ops = *ops;
    d->n = n;
    d->start = start;
    d->end_lo = 0;
    d->end_hi = n - 1;
    d->cp_interval = cp_interval > 0 ? cp_interval : JSTREAM_CP_INTERVAL_DEFAULT;
    d->tag = tag;
    d->active = -1;
    for (int i = 0; i < JDOC_SLOTS; i++) {
        d->park[i] = i < d->slots ? park[i] : NULL;
        d->slot_file[i] = -1;
    }
    for (int i = 0; i < n; i++) d->f[i].slot = -1;
    int r = probe(d, start, KEEP_NONE_LO, KEEP_NONE_HI);
    if (r != JSTREAM_OK) return r;
    while (jdoc_bottom(d) - jdoc_top(d) < max_vis && d->hi < d->end_hi) probe(d, d->hi + 1, KEEP_NONE_LO, KEEP_NONE_HI);
    while (jdoc_bottom(d) - jdoc_top(d) < max_vis && d->lo > d->end_lo) probe(d, d->lo - 1, KEEP_NONE_LO, KEEP_NONE_HI);
    int height = jdoc_bottom(d) - jdoc_top(d);
    d->vis = height < max_vis ? height : max_vis;
    uint32_t rows = ring_bytes / ((uint32_t)d->w * 2u);
    d->RP = rows < (uint32_t)tag_cap ? (int)rows : tag_cap;
    if (d->RP < d->vis + 3 * 16) {
        jdoc_close(d);
        return JSTREAM_E_ARG;
    }
    for (int i = 0; i < d->RP; i++) d->tag[i] = TAG_NONE;
    d->wlo = jdoc_top(d);
    return JSTREAM_OK;
}

void jdoc_close(jdoc_t *d) {
    for (int i = 0; i < d->slots; i++) detach(d, i);
}

// --------------------------------------------------------------- window

void jdoc_set_window(jdoc_t *d, int top, int dir) {
    int spare = d->RP - d->vis;
    if (spare < 0) spare = 0;
    int behind = dir > 0 ? spare / 4 : dir < 0 ? spare - spare / 4 : spare / 2;
    int wlo = top - behind;
    int hi = jdoc_bottom(d) - d->RP;
    if (wlo > hi) wlo = hi;
    if (wlo < jdoc_top(d)) wlo = jdoc_top(d);
    // whatever the bias, W holds every MCU row the viewport touches (up to
    // vis + 2 * 15 rows; RP >= vis + 48), even if that reaches past the
    // document's ends
    int ft = jdoc_file_at(d, top), fb = jdoc_file_at(d, top + d->vis - 1);
    if (ft >= 0) {
        int y0 = r_y0(&d->f[ft], row_at(&d->f[ft], top));
        if (wlo > y0) wlo = y0;
    }
    if (fb >= 0) {
        int y1 = r_y1(&d->f[fb], row_at(&d->f[fb], top + d->vis - 1));
        if (wlo < y1 - d->RP) wlo = y1 - d->RP;
    }
    d->wlo = wlo;
}

// ----------------------------------------------------------------- plan

// first missing row whose extent holds a document row in [lo, hi], scanning
// down, extended forward while its rows start at or above ext_hi
static int scan_down(const jdoc_t *d, int lo, int hi, int ext_hi, int max_rows, jdoc_run_t *run) {
    int y = lo > jdoc_top(d) ? lo : jdoc_top(d);
    while (y <= hi && y < jdoc_bottom(d)) {
        int fi = jdoc_file_at(d, y);
        if (fi < 0) break;
        const jdoc_file_t *f = &d->f[fi];
        int r = row_at(f, y);
        if (missing(d, fi, r)) {
            int e = r + 1;
            while (e < f->rows && r_y0(f, e) <= ext_hi && e - r < max_rows && same_class(f, r, e) && missing(d, fi, e))
                e++;
            run->file = fi;
            run->a = r;
            run->b = e;
            return 1;
        }
        y = r_y1(f, r);
    }
    return 0;
}

// nearest missing row in [lo, hi] scanning up from hi; the run starts at the
// checkpoint boundary at or above it (or the top of the missing block, if
// lower) so the restore discards nothing, and goes forward from there
static int scan_up(const jdoc_t *d, int lo, int hi, int max_rows, jdoc_run_t *run) {
    if (lo < jdoc_top(d)) lo = jdoc_top(d);
    int y = hi < jdoc_bottom(d) - 1 ? hi : jdoc_bottom(d) - 1;
    while (y >= lo) {
        int fi = jdoc_file_at(d, y);
        if (fi < 0) break;
        const jdoc_file_t *f = &d->f[fi];
        int m = row_at(f, y);
        if (missing(d, fi, m)) {
            int lo_row = row_at(f, lo > f->base ? lo : f->base);
            int s;
            if (m >= f->avail) { // cleared rows: just the missing block above, within the region
                int fl = lo_row > f->avail ? lo_row : f->avail;
                s = m;
                while (s - 1 >= fl && missing(d, fi, s - 1)) s--;
            } else {
                int I = f->slot >= 0 ? d->js[f->slot]->cfg.cp_interval : d->cp_interval;
                s = (m / I) * I;
                int floor_ = lo_row < s ? lo_row : s;
                int top = m;
                while (top - 1 >= floor_ && missing(d, fi, top - 1)) top--;
                if (s < top) s = top;
            }
            int e = m + 1;
            if (e - s > max_rows) e = s + max_rows;
            run->file = fi;
            run->a = s;
            run->b = e;
            return 1;
        }
        y = r_y0(f, m) - 1;
    }
    return 0;
}

static int plan_probe(jdoc_run_t *run, int file, int urgent) {
    run->file = file;
    run->urgent = urgent;
    return run->kind = JDOC_PLAN_PROBE;
}

int jdoc_plan(const jdoc_t *d, int top, int dir, const jdoc_look_t *lk, jdoc_run_t *run) {
    int max_rows = lk->max_rows < 1 ? 1 : lk->max_rows, ahead = lk->ahead, behind = lk->behind;
    int bot = top + d->vis - 1;
    run->kind = JDOC_PLAN_NONE;
    run->file = -1;
    run->a = run->b = 0;
    run->urgent = 0;
    run->keep_lo = KEEP_NONE_LO;
    run->keep_hi = KEEP_NONE_HI;
    int down = dir >= 0;
    int has_dn = d->hi < d->end_hi, has_up = d->lo > d->end_lo;
    int urgent_dn = has_dn && bot + d->vis >= jdoc_bottom(d), urgent_up = has_up && top - d->vis < jdoc_top(d);
    if (lk->legacy) {
        if (scan_down(d, top, bot, bot + (dir > 0 ? ahead : 0), max_rows, run)) return run->kind = JDOC_PLAN_DEMAND;
        int m_dn = (down ? ahead : behind) + d->vis, m_up = (down ? behind : ahead) + d->vis;
        int want_dn = has_dn && bot + m_dn >= jdoc_bottom(d);
        int want_up = has_up && top - m_up < jdoc_top(d);
        if (want_dn && (down || !want_up)) return plan_probe(run, d->hi + 1, urgent_dn);
        if (want_up) return plan_probe(run, d->lo - 1, urgent_up);
    } else {
        // look-ahead: the decode margin on each side, clipped to W, plus the lead
        int m_dn = down ? ahead : behind, l_dn = down ? lk->lead : lk->lead_back;
        int m_up = down ? behind : ahead, l_up = down ? lk->lead_back : lk->lead;
        int wend = d->wlo + d->RP - 1;
        int reach_dn = bot + m_dn < wend ? bot + m_dn : wend, reach_up = top - m_up > d->wlo ? top - m_up : d->wlo;
        if (reach_dn < bot) reach_dn = bot;
        if (reach_up > top) reach_up = top;
        int hz_dn = reach_dn + l_dn, hz_up = reach_up - l_up;
        run->keep_lo = hz_up;
        run->keep_hi = hz_dn;
        if (scan_down(d, top, bot, bot + (dir > 0 ? ahead : 0), max_rows, run)) return run->kind = JDOC_PLAN_DEMAND;
        int want_dn = has_dn && hz_dn >= jdoc_bottom(d), want_up = has_up && hz_up < jdoc_top(d);
        if (urgent_dn && (down || !urgent_up)) return plan_probe(run, d->hi + 1, 1);
        if (urgent_up) return plan_probe(run, d->lo - 1, 1);
        int kept = 1;
        if (lk->probe_ok && (want_dn || want_up)) (void)pick_slot(d, hz_up, hz_dn, &kept);
        int ok = lk->probe_ok && !kept;
        if (ok && down && want_dn) return plan_probe(run, d->hi + 1, 0);
        if (ok && !down && want_up) return plan_probe(run, d->lo - 1, 0);
        if (down) {
            if (ahead > 0 && scan_down(d, bot + 1, bot + ahead, bot + ahead, max_rows, run)) return run->kind = JDOC_PLAN_AHEAD;
            if (ok && want_up) return plan_probe(run, d->lo - 1, 0);
            if (behind > 0 && scan_up(d, top - behind, top - 1, max_rows, run)) return run->kind = JDOC_PLAN_BEHIND;
        } else {
            if (ahead > 0 && scan_up(d, top - ahead, top - 1, max_rows, run)) return run->kind = JDOC_PLAN_AHEAD;
            if (ok && want_dn) return plan_probe(run, d->hi + 1, 0);
            if (behind > 0 && scan_down(d, bot + 1, bot + behind, bot + behind, max_rows, run))
                return run->kind = JDOC_PLAN_BEHIND;
        }
        return JDOC_PLAN_NONE;
    }
    if (dir >= 0) {
        if (ahead > 0 && scan_down(d, bot + 1, bot + ahead, bot + ahead, max_rows, run)) return run->kind = JDOC_PLAN_AHEAD;
        if (behind > 0 && scan_up(d, top - behind, top - 1, max_rows, run)) return run->kind = JDOC_PLAN_BEHIND;
    } else {
        if (ahead > 0 && scan_up(d, top - ahead, top - 1, max_rows, run)) return run->kind = JDOC_PLAN_AHEAD;
        if (behind > 0 && scan_down(d, bot + 1, bot + behind, bot + behind, max_rows, run))
            return run->kind = JDOC_PLAN_BEHIND;
    }
    return JDOC_PLAN_NONE;
}

// ----------------------------------------------------------------- exec

static void sk_begin(void *ctx, int w, int rows) {
    (void)w;
    (void)rows;
    jdoc_t *d = (jdoc_t *)ctx;
    if (d->ops.begin) d->ops.begin(d->ops.ctx);
}
// Rows the ring already holds (decoded on the way from a checkpoint or the
// session position) are not written again: decoding is deterministic, so
// they'd be identical, and a row on screen is never rewritten under the
// display DMA -- nor left invalid (or with bad data) by a read error later
// in the run. Other rows are untagged before they are written; the run tags
// the rows it completed at the end.
static void sk_put(void *ctx, const uint16_t *src, int pitch, int x, int y, int w, int h) {
    jdoc_t *d = (jdoc_t *)ctx;
    int y0 = d->run_y0 + y, held = 1;
    for (int i = 0; i < h && held; i++) held = d->tag[rmod(d, y0 + i)] == y0 + i;
    if (held) return;
    for (int i = 0; i < h; i++) d->tag[rmod(d, y0 + i)] = TAG_NONE; // being overwritten
    d->ops.put(d->ops.ctx, src, pitch, x, rmod(d, y0), w, h);
}
static int sk_more(void *ctx) {
    jdoc_t *d = (jdoc_t *)ctx;
    return d->ops.more ? d->ops.more(d->ops.ctx) : 1;
}
static void sk_finish(void *ctx) {
    jdoc_t *d = (jdoc_t *)ctx;
    if (d->ops.finish) d->ops.finish(d->ops.ctx);
}

static void clear_rows(jdoc_t *d, const jdoc_file_t *f, int a, int b) {
    if (a >= b) return;
    int y0 = r_y0(f, a), n = r_y1(f, b - 1) - y0, ym = rmod(d, y0);
    int n1 = d->RP - ym < n ? d->RP - ym : n;
    d->ops.clear(d->ops.ctx, ym, n1);
    if (n > n1) d->ops.clear(d->ops.ctx, 0, n - n1);
    set_tags(d, f, a, b, 1);
    d->st.cleared_rows += (uint32_t)(b - a);
}

int jdoc_run_cost(const jdoc_t *d, const jdoc_run_t *run) {
    if (run->kind == JDOC_PLAN_PROBE) return 2;
    if (run->kind == JDOC_PLAN_NONE || run->file < d->lo || run->file > d->hi) return 0;
    const jdoc_file_t *f = &d->f[run->file];
    if (run->a >= f->avail) return 0; // clear only
    if (f->slot < 0) return 2;
    return f->slot == d->active ? 0 : 1;
}

int jdoc_exec(jdoc_t *d, const jdoc_run_t *run) {
    if (run->kind == JDOC_PLAN_PROBE) {
        int f = run->file;
        if (f < d->end_lo || f > d->end_hi || f < 0 || f >= d->n || d->f[f].probed) return JSTREAM_OK;
        if (f != d->hi + 1 && f != d->lo - 1) return JSTREAM_OK;
        if (run->urgent) d->st.urgent_probes++;
        (void)probe(d, f, run->keep_lo, run->keep_hi); // a file that won't open ends the document there
        return JSTREAM_OK;
    }
    if (run->kind == JDOC_PLAN_NONE || run->file < d->lo || run->file > d->hi) return JSTREAM_OK;
    jdoc_file_t *f = &d->f[run->file];
    // MCU rows wholly inside W: [amin, bmax)
    int amin = d->wlo <= f->base ? 0 : (d->wlo - f->base + f->mh - 1) / f->mh;
    int whi = d->wlo + d->RP;
    int bmax = f->base + f->h <= whi ? f->rows : (whi - f->base) / f->mh;
    if (bmax < 0) bmax = 0;
    int a = run->a > amin ? run->a : amin;
    int b = run->b < bmax ? run->b : bmax;
    if (b > f->rows) b = f->rows;
    if (a >= b) return JSTREAM_OK;
    if (a >= f->avail) {
        clear_rows(d, f, a, b);
        return JSTREAM_OK;
    }
    if (b > f->avail) b = f->avail;
    int r = activate(d, run->file, run->keep_lo, run->keep_hi);
    if (r == JSTREAM_E_DECODE) { // reopened file no longer matches: nothing more of it decodes
        f->avail = 0;
        return JSTREAM_OK;
    }
    if (r != JSTREAM_OK) {
        d->st.io_errors++;
        return r;
    }
    jstream_t *s = d->js[f->slot];
    // The session reaches `a` from where it is, from a checkpoint or from a
    // reopen at row 0 (jstream_seek_row()'s choice, repeated here); the rows
    // on the way are decoded anyway, so start the band there and store them.
    int I = s->cfg.cp_interval;
    int k = a / I;
    if (k > s->cp_count) k = s->cp_count;
    int start = k * I;
    if (s->pos >= 0 && s->pos <= a && s->pos >= start) start = s->pos;
    if (start < a) a = start > amin ? start : amin;
    // rows are untagged as they are written (sk_put), so rows a yield or a
    // read error leaves unwritten, and rows already held, keep their tags
    d->run_y0 = r_y0(f, a);
    s->st.refill_cyc_max = s->st.row_cyc_max = 0;
    jstream_stats_t before = s->st;
    jstream_sink_t sink = { sk_begin, sk_put, sk_finish, d, sk_more };
    int rr = jstream_render(s, a * f->mh, (b - a) * f->mh, &sink);
    acc(d, &before, &s->st);
    d->st.runs++;
    if (run->kind == JDOC_PLAN_DEMAND) d->st.demand_runs++;
    else if (run->kind == JDOC_PLAN_AHEAD) d->st.ahead_runs++;
    else if (run->kind == JDOC_PLAN_BEHIND) d->st.behind_runs++;
    int good = b;
    if (rr == JSTREAM_YIELD) {
        good = s->pos < b ? s->pos : b; // rows [a, pos) are done
        if (good < a) good = a;
        d->st.yields++;
    } else if (rr == JSTREAM_E_DECODE) {
        if (s->bad_row < f->avail) f->avail = s->bad_row;
        if (good > f->avail) good = f->avail;
        if (good < a) good = a;
        d->st.decode_errors++;
        rr = JSTREAM_OK; // the rows past the bad data get cleared
    } else if (rr != JSTREAM_OK) {
        good = a; // read error: nothing of this run is trusted; planned again
        d->st.io_errors++;
    }
    set_tags(d, f, a, good, 1);
    d->st.rows_stored += (uint32_t)(good - a);
    return rr;
}

int jdoc_view(const jdoc_t *d, int top, int *r1, int *n1, int *n2) {
    int ok = 1;
    for (int y = top; y < top + d->vis; y++)
        if (d->tag[rmod(d, y)] != y) {
            ok = 0;
            break;
        }
    *r1 = rmod(d, top);
    *n1 = d->RP - *r1 < d->vis ? d->RP - *r1 : d->vis;
    *n2 = d->vis - *n1;
    return ok;
}
