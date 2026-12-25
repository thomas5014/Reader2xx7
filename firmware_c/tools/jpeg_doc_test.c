// Host verification for src/jpeg_doc.c (multi-file scrolling document) on
// top of jpeg_stream.c (sessions parked/unparked on one shared JPEGIMAGE and
// one input window) and the production decoder options, against the
// single-pass decoder from RAM.
//
// Files are grouped by width; each chain is 1-8 files of one width (random
// order, sometimes with a file of another width or a progressive file in
// the middle to end the chain there), opened at a random file. Sessions use
// random ring sizes (from the smallest allowed), viewport heights, window
// sizes and checkpoint intervals, always including the device configuration
// (3.5 MB ring, 800-row viewport, 32 KB window, every 8 rows); 1 to
// JDOC_SLOTS sessions for up to 12 files, so evictions and reopens happen.
// Scheduling: deadline-aware (random header leads, probes allowed or not,
// decode runs stopped between MCU rows at random by more()) or legacy.
// Scroll scripts as the viewer's frame loop: set the window, demand until
// the viewport is complete, execute probes, then prefetch under a random
// per-frame row budget. Checks every frame:
//   - the viewport is complete after demand, and its pixels read from the
//     ring as the display DMA would (one or two runs) equal the reference
//     document (each file's single-pass decode, stacked; rows a corrupt file
//     can't decode are black)
//   - prefetch never evicts a viewport row (re-checked after prefetch)
//   - the document layout: files appear in chain order, contiguous, and
//     end exactly at the first file that can't join on either side
//   - steady forward scrolling (any speed, any budget) from the top of the
//     document never restores, reopens or discards (the session switches
//     at file boundaries continue exactly), and decodes every row once
//     -- as long as no session was evicted in between
// Also: a parked session's output is bit-identical to an uninterrupted one
// (the forward check above), and backward/jump statistics.
//
//   cc -O2 -w -o /tmp/jdt tools/jpeg_doc_test.c && /tmp/jdt corpus/*.jpg
#define __LINUX__
#define NO_SIMD
#define JPEG_FORCE_32BIT
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/jpegdec/JPEGDEC.h"

#define JPEG_MCU_FUSED    1
#define JPEG_MCU_STRDZERO 1
#define JPEG_INPUT_KIND   2
#define JPEG_RESUMABLE    1
#define JPEG_EOF_GUARD    1
#include "../src/jpegdec/jpeg.inl"

#define JSTREAM_NOW() 0u
#include "../src/jpeg_stream.c"
#include "../src/jpeg_doc.c"

static uint32_t rng = 0x2545F491;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }

static long n_yields, n_kept_ev, n_urgent;
static long n_fail, n_chains, n_sessions, n_frames, n_fwd_sessions, n_fwd_rows, n_fwd_evict_skip, n_switches,
    n_probes, n_evictions, n_chain_ends, n_cleared, n_back_restores, n_jump_restores, n_files_used, n_multi;
static char g_name[256];
#define FAIL(...) do { n_fail++; if (n_fail < 60) { printf("FAIL %s: ", g_name); printf(__VA_ARGS__); printf("\n"); } } while (0)

// ------------------------------------------------------------ corpus

typedef struct {
    const char *path;
    uint8_t *data;
    int size;
    int w, h, mh, rows, bad; // bad: first MCU row the decoder fails on (rows if none)
    int prog;                // progressive: jstream refuses it
    uint16_t *ref;           // reference pixels (w x h)
    uint8_t *drawn;          // pixels the reference drew (the rest aren't compared)
} cfile_t;

static cfile_t *g_f;
static int g_nf;
static JPEGIMAGE s_ref;

static cfile_t *g_cur_ref;
static int ref_draw(JPEGDRAW *d) {
    cfile_t *c = g_cur_ref;
    for (int r = 0; r < d->iHeight; r++) {
        int y = d->y + r;
        if (y >= c->h) break;
        for (int x = 0; x < d->iWidthUsed; x++) {
            c->ref[(size_t)y * c->w + d->x + x] = d->pPixels[r * d->iWidth + x];
            c->drawn[(size_t)y * c->w + d->x + x] = 1;
        }
    }
    return 1;
}
static int null_draw(JPEGDRAW *d) { (void)d; return 1; }

static int load(cfile_t *c) {
    memset(&s_ref, 0, sizeof s_ref);
    if (!JPEG_openRAM(&s_ref, c->data, c->size, null_draw)) return 0;
    c->w = s_ref.iWidth;
    c->h = s_ref.iHeight;
    c->prog = s_ref.ucMode == 0xc2;
    if (c->w <= 0 || c->h <= 0 || c->w > 480 || c->h > 6000) return 0;
    c->mh = JPEG_getMCUHeight(&s_ref, 0);
    c->rows = (c->h + c->mh - 1) / c->mh;
    if (c->prog) return 1;
    // reference: rows before the first failing MCU row, as the resumable decoder delivers them
    JPEGRESUME res = { 0 };
    int st, row = 0;
    do st = JPEG_decodeRows(&s_ref, &res, 0, 0, 0, ++row); while (st == JPEG_RES_PAUSED);
    c->bad = st == JPEG_RES_DONE ? c->rows : res.y - 1;
    if (c->bad < 0) c->bad = 0;
    c->ref = calloc((size_t)c->w * c->h, 2);
    c->drawn = calloc((size_t)c->w * c->h, 1);
    memset(&s_ref, 0, sizeof s_ref);
    JPEG_openRAM(&s_ref, c->data, c->size, ref_draw);
    g_cur_ref = c;
    JPEG_decode(&s_ref, 0, 0, 0);
    // rows from the bad MCU row on are cleared by the document
    for (int y = c->bad * c->mh; y < c->h; y++) {
        memset(&c->ref[(size_t)y * c->w], 0, (size_t)c->w * 2);
        memset(&c->drawn[(size_t)y * c->w], 1, (size_t)c->w);
    }
    return 1;
}

// ------------------------------------------------------------ platform

typedef struct { const uint8_t *data; uint32_t size; } msrc_t;
// injected read failures: percent of decode refills (none while opening a file,
// so the chain ends stay where the files say)
static int g_io_pct, g_in_open;
static long n_io;
static uint32_t rnd(void);
static int m_read_at(void *ctx, uint32_t off, uint8_t *dst, uint32_t len, uint32_t *got) {
    msrc_t *m = ctx;
    if (g_io_pct && !g_in_open && (int)(rnd() % 100) < g_io_pct) {
        *got = 0;
        n_io++;
        return -1;
    }
    uint32_t n = off >= m->size ? 0 : (m->size - off < len ? m->size - off : len);
    memcpy(dst, m->data + off, n);
    *got = n;
    return 0;
}

static JPEGIMAGE s_img;                 // shared by all sessions
static uint8_t s_win[32768];            // shared input window
static jstream_cfg_t s_cfg;             // per test session (window size, cp interval)
static struct { jstream_t js; msrc_t m; int open; } s_slot[JDOC_SLOTS];
static JPEGCHECKPOINT *s_cps;           // JDOC_SLOTS x CP_CAP
#define CP_CAP 512
static uint8_t *s_park[JDOC_SLOTS];
static int *g_chain;                    // chain index -> corpus index
static int g_chain_n;

static int t_open(void *ctx, int file, int slot, jstream_t **js) {
    (void)ctx;
    cfile_t *c = &g_f[g_chain[file]];
    s_slot[slot].m.data = c->data;
    s_slot[slot].m.size = (uint32_t)c->size;
    jstream_src_t src = { m_read_at, &s_slot[slot].m, (uint32_t)c->size };
    jstream_cfg_t cfg = s_cfg;
    cfg.cp_store = s_cps + (size_t)slot * CP_CAP;
    cfg.cp_capacity = CP_CAP;
    g_in_open = 1;
    int r = jstream_open(&s_slot[slot].js, &s_img, &src, &cfg);
    g_in_open = 0;
    s_slot[slot].open = 1;
    if (r == JSTREAM_OK && s_slot[slot].js.w > 480) r = JSTREAM_E_UNSUPPORTED;
    *js = &s_slot[slot].js;
    return r;
}
static void t_close(void *ctx, int slot) {
    (void)ctx;
    if (s_slot[slot].open) jstream_close(&s_slot[slot].js);
    s_slot[slot].open = 0;
}

static uint16_t *ring_px;
static int ring_RP, ring_W;
static long out_bad;
static void t_put(void *ctx, const uint16_t *src, int pitch, int x, int y, int w, int h) {
    (void)ctx;
    if (y < 0 || y >= ring_RP || h > 16 || x < 0 || x + w > ring_W) { out_bad++; return; }
    for (int r = 0; r < h; r++)
        memcpy(&ring_px[(size_t)((y + r) % ring_RP) * ring_W + x], &src[r * pitch], (size_t)w * 2);
}
static void t_clear(void *ctx, int y, int h) {
    (void)ctx;
    if (y < 0 || h < 0 || y + h > ring_RP) { out_bad++; return; }
    memset(&ring_px[(size_t)y * ring_W], 0, (size_t)h * ring_W * 2);
}

// ------------------------------------------------------------ checks

// reference document row y (layout from the doc, checked separately)
static const uint16_t *ref_row(const jdoc_t *d, int y, const uint8_t **drawn) {
    int fi = jdoc_file_at(d, y);
    if (fi < 0) return NULL;
    cfile_t *c = &g_f[g_chain[fi]];
    *drawn = &c->drawn[(size_t)(y - d->f[fi].base) * c->w];
    return &c->ref[(size_t)(y - d->f[fi].base) * c->w];
}

static long check_view(const jdoc_t *d, int top) {
    int r1, n1, n2;
    if (!jdoc_view(d, top, &r1, &n1, &n2)) return -1;
    long bad = 0;
    for (int i = 0; i < d->vis; i++) {
        int ry = i < n1 ? r1 + i : i - n1;
        const uint8_t *dr = NULL;
        const uint16_t *a = &ring_px[(size_t)ry * ring_W], *b = ref_row(d, top + i, &dr);
        if (!b) { bad += ring_W; continue; }
        for (int x = 0; x < ring_W; x++)
            if (dr[x] && a[x] != b[x]) bad++;
    }
    return bad;
}

static void check_layout(const jdoc_t *d) {
    for (int i = d->lo; i <= d->hi; i++) {
        if (!d->f[i].probed) FAIL("file %d in [lo, hi] not probed", i);
        if (i > d->lo && d->f[i].base != d->f[i - 1].base + d->f[i - 1].h) FAIL("file %d not contiguous", i);
        cfile_t *c = &g_f[g_chain[i]];
        if (c->w != d->w || c->prog) FAIL("file %d (w %d, prog %d) joined a w %d document", i, c->w, c->prog, d->w);
        if (d->f[i].h != c->h) FAIL("file %d height %d, expected %d", i, d->f[i].h, c->h);
    }
    if (d->f[d->start].base != 0) FAIL("start file base %d", d->f[d->start].base);
}

// the chain's ends: first non-joining file on each side of start
static void expect_ends(const jdoc_t *d, int *lo, int *hi) {
    int w = g_f[g_chain[d->start]].w;
    int i = d->start;
    while (i + 1 < g_chain_n && !g_f[g_chain[i + 1]].prog && g_f[g_chain[i + 1]].w == w) i++;
    *hi = i;
    i = d->start;
    while (i - 1 >= 0 && !g_f[g_chain[i - 1]].prog && g_f[g_chain[i - 1]].w == w) i--;
    *lo = i;
}

// scheduling of the current session
static int g_legacy, g_lead, g_probe_pct, g_yield_pct;
static int t_more(void *ctx) { (void)ctx; return g_yield_pct == 0 || (int)(rnd() % 100) >= g_yield_pct; }

// one frame: window, demand until complete (probes executed as planned),
// prefetch under a row budget
static int frame(jdoc_t *d, int top, int dir, int ahead, int behind, int budget, int *pre_rows) {
    jdoc_set_window(d, top, dir);
    jdoc_run_t run;
    jdoc_look_t lk = { ahead, behind, g_lead, g_lead / 2, 1 << 20, 0, g_legacy };
    int guard = 0;
    while (jdoc_plan(d, top, dir, &lk, &run) == JDOC_PLAN_DEMAND && guard++ < 100000) {
        int r = jdoc_exec(d, &run);
        if (r == JSTREAM_E_IO && g_io_pct) continue; // retried, as the viewer does
        if (r && r != JSTREAM_YIELD) { FAIL("demand exec %d", r); return -1; }
    }
    int used = 0;
    *pre_rows = 0;
    while (used < budget && guard++ < 200000) {
        lk.max_rows = budget - used;
        lk.probe_ok = (int)(rnd() % 100) < g_probe_pct;
        int k = jdoc_plan(d, top, dir, &lk, &run);
        if (k == JDOC_PLAN_NONE) break;
        if (k == JDOC_PLAN_DEMAND) { FAIL("demand left after demand loop"); break; }
        if (k == JDOC_PLAN_PROBE && !g_legacy && !lk.probe_ok && !run.urgent) FAIL("probe planned without probe_ok");
        uint32_t kept0 = d->st.kept_evictions;
        int r = jdoc_exec(d, &run);
        if (k == JDOC_PLAN_PROBE && !g_legacy && !run.urgent && d->st.kept_evictions != kept0)
            FAIL("non-urgent probe evicted a session inside the look-ahead");
        if (r == JSTREAM_E_IO && g_io_pct) break;
        if (r && r != JSTREAM_YIELD) { FAIL("prefetch exec %d", r); return -1; }
        if (k == JDOC_PLAN_PROBE) { used++; continue; }
        used += run.b - run.a;
        *pre_rows += run.b - run.a;
        if (r == JSTREAM_YIELD) break;
    }
    return 0;
}

static void clamp(const jdoc_t *d, int *top) {
    if (*top > jdoc_max_top(d)) *top = jdoc_max_top(d);
    if (*top < jdoc_top(d)) *top = jdoc_top(d);
}

static int32_t s_tags[16384];

static void run_session(int start, int kind) {
    s_cfg = (jstream_cfg_t){ s_win, 32768, 512, 8, NULL, 0 };
    uint32_t ring_bytes = 3584u * 1024u;
    int max_vis = 800, tag_cap = 16384;
    if (kind > 0) {
        static const uint32_t wins[] = { 1, 100, 512, 4096, 32768 };
        s_cfg.win_size = wins[rnd() % 5];
        s_cfg.win_align = s_cfg.win_size >= 512 ? 512 : 1;
        static const int iv[] = { 1, 2, 4, 8, 8, 16 };
        s_cfg.cp_interval = iv[rnd() % 6];
        max_vis = 1 + (int)(rnd() % 900);
    }
    int w = g_f[g_chain[start]].w;
    if (kind > 0) {
        switch (rnd() % 3) {
        case 0: tag_cap = max_vis + 48; break;                              // smallest allowed
        case 1: tag_cap = max_vis + 48 + (int)(rnd() % 600); break;
        default: break;
        }
        if (tag_cap > 16384) tag_cap = 16384;
    }
    jdoc_ops_t ops = { t_open, t_close, NULL, t_put, NULL, t_clear, NULL, t_more, NULL };
    void *park[JDOC_SLOTS];
    for (int i = 0; i < JDOC_SLOTS; i++) park[i] = s_park[i];
    // scheduling: device-like deadline-aware by default, legacy sometimes
    int slots = JDOC_SLOTS;
    g_legacy = 0;
    g_lead = 256;
    g_probe_pct = 100;
    g_yield_pct = 0;
    if (kind > 0) {
        g_legacy = rnd() % 4 == 0;
        slots = g_legacy ? 4 : 1 + (int)(rnd() % JDOC_SLOTS);
        g_lead = (int)(rnd() % 3000);
        static const int pp[] = { 0, 10, 50, 100 };
        g_probe_pct = pp[rnd() % 4];
        static const int yp[] = { 0, 2, 20, 60 };
        g_yield_pct = yp[rnd() % 4];
    }
    g_io_pct = kind == 2 && s_cfg.win_size >= 4096 && rnd() % 2 ? 3 : 0;
    jdoc_t *d = calloc(1, sizeof *d);
    int r = jdoc_open(d, &ops, g_chain_n, start, park, slots, s_tags, tag_cap, ring_bytes, max_vis, s_cfg.cp_interval);
    cfile_t *c0 = &g_f[g_chain[start]];
    if (c0->prog) {
        if (r != JSTREAM_E_UNSUPPORTED) FAIL("progressive start: open %d", r);
        free(d);
        return;
    }
    if (r == JSTREAM_E_ARG && tag_cap < 16384) { free(d); return; } // vis grew past the small ring
    if (r) { FAIL("open %d (start %d, w %d h %d)", r, start, w, c0->h); free(d); return; }
    ring_RP = d->RP;
    ring_W = d->w;
    ring_px = malloc((size_t)d->RP * d->w * 2);
    memset(ring_px, 0x77, (size_t)d->RP * d->w * 2);
    out_bad = 0;
    n_sessions++;
    int elo, ehi;
    expect_ends(d, &elo, &ehi);

    // phase 1: from the document top, steady forward to the end. If files
    // above the start remain to be probed, scroll up to the real top first;
    // that leaves sessions part-way through files, so the forward-only
    // invariants are only checked when the top was known at open.
    int top = jdoc_top(d), pf;
    int clean = d->lo == d->end_lo;
    for (int guard = 0; guard < 100000 && (d->lo > d->end_lo); guard++) { // reach the real top
        top = jdoc_top(d);
        if (frame(d, top, -1, 64, 0, 1000, &pf)) break;
    }
    top = jdoc_top(d);
    int speed = 1 + (int)(rnd() % (kind == 0 ? 400 : 48 + 1));
    int budget = 1 + (int)(rnd() % 12);
    int ahead = 1 + (int)(rnd() % 1024), behind = (int)(rnd() % 128);
    jstream_stats_t dec0 = d->st.dec;
    uint32_t ev0 = d->st.evictions, stored0 = d->st.rows_stored, clr0 = d->st.cleared_rows, de0 = d->st.decode_errors;
    for (int guard = 0; guard < 200000; guard++) {
        clamp(d, &top);
        if (frame(d, top, 1, ahead, behind, budget, &pf)) break;
        n_frames++;
        long cv = check_view(d, top);
        if (cv < 0) FAIL("fwd top %d: viewport incomplete (RP %d vis %d)", top, d->RP, d->vis);
        else if (cv > 0) FAIL("fwd top %d: %ld px differ (RP %d vis %d I %d)", top, cv, d->RP, d->vis, s_cfg.cp_interval);
        if (top >= jdoc_max_top(d) && d->hi >= d->end_hi) break;
        top += speed;
    }
    check_layout(d);
    if (d->hi != ehi || d->lo != elo) FAIL("layout ends [%d, %d], expected [%d, %d]", d->lo, d->hi, elo, ehi);
    uint32_t rest = d->st.dec.cp_restored - dec0.cp_restored, reop = d->st.dec.reopens - dec0.reopens,
             disc = d->st.dec.rows_discarded - dec0.rows_discarded, dec = d->st.dec.rows_decoded - dec0.rows_decoded;
    int keep_px = (d->RP - d->vis) / 4 - 16;
    if (d->st.evictions != ev0 || !clean || g_io_pct) n_fwd_evict_skip++;
    else {
        if (rest || reop || (disc && speed <= keep_px))
            FAIL("forward scroll: %u restores, %u reopens, %u discarded (speed %d budget %d ahead %d behind %d I %d RP %d vis %d)",
                 rest, reop, disc, speed, budget, ahead, behind, s_cfg.cp_interval, d->RP, d->vis);
        uint32_t stored = d->st.rows_stored - stored0, errs = d->st.decode_errors - de0;
        if (dec != stored + disc + errs)
            FAIL("forward scroll: %u rows decoded, %u stored + %u discarded + %u failed (redundant decoding)", dec, stored, disc, errs);
        n_fwd_sessions++;
        n_fwd_rows += dec;
    }
    (void)clr0;

    // phase 2: steady backward to the top
    uint32_t rs0 = d->st.dec.cp_restored;
    for (int guard = 0; guard < 200000; guard++) {
        clamp(d, &top);
        if (frame(d, top, -1, ahead, behind, budget, &pf)) break;
        n_frames++;
        long cv = check_view(d, top);
        if (cv < 0) FAIL("back top %d: viewport incomplete", top);
        else if (cv > 0) FAIL("back top %d: %ld px differ", top, cv);
        if (top <= jdoc_top(d)) break;
        top -= speed;
    }
    n_back_restores += d->st.dec.cp_restored - rs0;

    // phase 3: random jumps, reversals, pixel offsets, across files
    rs0 = d->st.dec.cp_restored;
    for (int i = 0; i < 60; i++) {
        int dir = 0;
        int span = jdoc_max_top(d) - jdoc_top(d);
        switch (rnd() % 4) {
        case 0: top = jdoc_top(d) + (int)(rnd() % (unsigned)(span + 1)); break;
        case 1: dir = 1; top += (int)(rnd() % 40); break;
        case 2: dir = -1; top -= (int)(rnd() % 40); break;
        default: break;
        }
        clamp(d, &top);
        if (frame(d, top, dir, ahead, behind, (int)(rnd() % 20), &pf)) break;
        n_frames++;
        long cv = check_view(d, top);
        if (cv < 0) FAIL("jump top %d: viewport incomplete", top);
        else if (cv > 0) FAIL("jump top %d: %ld px differ", top, cv);
    }
    n_jump_restores += d->st.dec.cp_restored - rs0;
    if (out_bad) FAIL("%ld ring writes out of range", out_bad);
    n_switches += d->st.switches;
    n_yields += d->st.yields;
    n_kept_ev += d->st.kept_evictions;
    n_urgent += d->st.urgent_probes;
    n_probes += d->st.probes;
    n_evictions += d->st.evictions;
    n_chain_ends += d->st.chain_ends;
    n_cleared += d->st.cleared_rows;
    if (d->hi > d->lo) n_multi++;
    n_files_used += d->hi - d->lo + 1;
    jdoc_close(d);
    for (int i = 0; i < JDOC_SLOTS; i++)
        if (s_slot[i].open) FAIL("slot %d left open", i);
    free(ring_px);
    free(d);
}

static int cmp_w(const void *a, const void *b) {
    const cfile_t *x = a, *y = b;
    return x->w != y->w ? x->w - y->w : strcmp(x->path, y->path);
}

int main(int argc, char **argv) {
    s_cps = malloc(sizeof(JPEGCHECKPOINT) * CP_CAP * JDOC_SLOTS);
    for (int i = 0; i < JDOC_SLOTS; i++) s_park[i] = malloc((size_t)JPEG_sessionSize());
    g_f = calloc((size_t)argc, sizeof *g_f);
    for (int a = 1; a < argc; a++) {
        FILE *fp = fopen(argv[a], "rb");
        if (!fp) continue;
        fseek(fp, 0, SEEK_END);
        long n = ftell(fp);
        fseek(fp, 0, SEEK_SET);
        if (n <= 0) { fclose(fp); continue; }
        cfile_t *c = &g_f[g_nf];
        c->path = argv[a];
        c->data = malloc((size_t)n);
        c->size = (int)fread(c->data, 1, (size_t)n, fp);
        fclose(fp);
        if (load(c)) g_nf++;
        else free(c->data);
    }
    qsort(g_f, (size_t)g_nf, sizeof *g_f, cmp_w);
    int chain[12];
    g_chain = chain;
    // walk width groups; chains of 1-8 files from the group, sometimes with an intruder
    for (int i = 0; i < g_nf;) {
        int j = i;
        while (j < g_nf && g_f[j].w == g_f[i].w) j++;
        int gn = j - i;
        int nch = gn * 2 / 3 + 1;
        for (int k = 0; k < nch; k++) {
            int n = 1 + (int)(rnd() % 12);
            for (int m = 0; m < n; m++) chain[m] = i + (int)(rnd() % (unsigned)gn);
            if (n >= 3 && rnd() % 4 == 0) chain[1 + rnd() % (unsigned)(n - 2)] = (int)(rnd() % (unsigned)g_nf); // other width / progressive
            g_chain_n = n;
            int start = (int)(rnd() % (unsigned)n);
            snprintf(g_name, sizeof g_name, "w%d chain of %d from %s (start %d)", g_f[i].w, n, g_f[chain[start]].path, start);
            n_chains++;
            for (int s = 0; s < 3; s++) run_session(start, s);
        }
        i = j;
    }
    printf("files %d, chains %ld (%ld multi-file sessions, %ld files shown), sessions %ld, frames %ld; forward-scroll "
           "sessions checked %ld (%ld rows; 0 restores/reopens/redundant rows required), %ld skipped (evictions, top unknown); "
           "session switches %ld, probes %ld, chain ends %ld, evictions %ld, cleared rows %ld; backward restores %ld, "
           "jump restores %ld; yields %ld, urgent probes %ld, evictions inside the look-ahead %ld, injected read errors %ld; FAILURES %ld\n",
           g_nf, n_chains, n_multi, n_files_used, n_sessions, n_frames, n_fwd_sessions, n_fwd_rows, n_fwd_evict_skip,
           n_switches, n_probes, n_chain_ends, n_evictions, n_cleared, n_back_restores, n_jump_restores, n_yields,
           n_urgent, n_kept_ev, n_io, n_fail);
    return n_fail != 0;
}
