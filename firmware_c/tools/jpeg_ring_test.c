// Host verification for src/jpeg_ring.c (the decoded-row ring behind the
// scrolling viewer) on top of jpeg_stream.c and the production decoder
// options, against the single-pass decoder from RAM.
//
// For every baseline file, several sessions with random ring sizes (from
// the smallest allowed to larger than the image), viewport heights, window
// sizes and checkpoint intervals (always including the device configuration:
// 3200-row ring, 800-row viewport, 32 KB window, every 8 rows), driven
// through scroll scripts like the viewer's frame loop: set the window for
// the viewport, decode demand runs until the viewport is complete, then
// prefetch runs under a random per-frame row budget.
// Checks every frame:
//   - after demand, jring_view() reports the viewport complete (or the
//     viewport lies past data that failed to decode) and its pixels, read
//     from the ring as the display DMA would (one or two runs), equal the
//     reference rows -- at pixel-granular offsets, across the wrap
//   - prefetch never evicts a viewport row (the viewport is re-checked
//     after prefetch)
//   - steady forward scrolling (any speed, any budget) from the top never
//     restores a checkpoint, reopens or discards a row, and decodes every
//     row exactly once
// Also reports restores/discards for backward scrolling and random jumps.
//
//   cc -arch x86_64 -O2 -w -o /tmp/jrg tools/jpeg_ring_test.c && /tmp/jrg corpus/*.jpg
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
#include "../src/jpeg_ring.c"

typedef struct { JPEGIMAGE img; uint8_t pad[1 << 16]; } sess_t;

static uint32_t rng = 0x9E3779B9;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }

static long n_fail, n_files, n_sessions, n_frames, n_fwd_sessions, n_fwd_rows, n_back_restores,
    n_back_discards, n_jump_restores, n_unsupported, n_dev_back_restores, n_dev_back_discards, n_dev_back_rows;
static const char *g_name;
#define FAIL(...) do { n_fail++; if (n_fail < 100) { printf("FAIL %s: ", g_name); printf(__VA_ARGS__); printf("\n"); } } while (0)

static int W, H, MH, ROWS, BAD;
static uint16_t *ref_px;
static uint8_t *ref_drawn;
static sess_t s_ref, s_dec;

static int ref_draw(JPEGDRAW *d) {
    for (int r = 0; r < d->iHeight; r++) {
        int y = d->y + r;
        if (y >= H) break;
        for (int c = 0; c < d->iWidthUsed; c++) {
            ref_px[(size_t)y * W + d->x + c] = d->pPixels[r * d->iWidth + c];
            ref_drawn[(size_t)y * W + d->x + c] = 1;
        }
    }
    return 1;
}
static int null_draw(JPEGDRAW *d) { (void)d; return 1; }

typedef struct { const uint8_t *data; uint32_t size; } msrc_t;
static int m_read_at(void *ctx, uint32_t off, uint8_t *dst, uint32_t len, uint32_t *got) {
    msrc_t *m = ctx;
    uint32_t n = off >= m->size ? 0 : (m->size - off < len ? m->size - off : len);
    memcpy(dst, m->data + off, n);
    *got = n;
    return 0;
}

static uint16_t *ring_px;
static int ring_RP;
static long out_bad;
static void o_put(void *ctx, const uint16_t *src, int pitch, int x, int y, int w, int h) {
    (void)ctx;
    if (y < 0 || y + h > ring_RP || x < 0 || x + w > W) { out_bad++; return; }
    for (int r = 0; r < h; r++) memcpy(&ring_px[(size_t)(y + r) * W + x], &src[r * pitch], (size_t)w * 2);
}

static uint8_t s_win[32768];
static JPEGCHECKPOINT *s_store;
static int32_t s_slot[8192];

// viewport pixels from the ring vs reference
static long check_view(jring_t *g, int top, int vis) {
    int r1, n1, n2;
    if (!jring_view(g, top, vis, &r1, &n1, &n2)) return -1;
    long bad = 0;
    for (int i = 0; i < vis; i++) {
        int ry = i < n1 ? r1 + i : i - n1;
        const uint16_t *a = &ring_px[(size_t)ry * W], *b = &ref_px[(size_t)(top + i) * W];
        const uint8_t *d = &ref_drawn[(size_t)(top + i) * W];
        for (int x = 0; x < W; x++)
            if (d[x] && a[x] != b[x]) bad++;
    }
    return bad;
}

// one frame: window, demand until complete, prefetch under a row budget
static int frame(jring_t *g, int top, int vis, int dir, int ahead, int behind, int budget, int *prefetch_rows) {
    int vt = top / MH, vb = (top + vis - 1) / MH;
    jring_set_window(g, vt, vb, dir);
    int a, b, k, guard = 0;
    while ((k = jring_plan(g, vt, vb, dir, ahead, behind, 1 << 20, &a, &b)) == JRING_PLAN_DEMAND && guard++ < 10000) {
        int r = jring_decode(g, a, b, k);
        if (r && r != JSTREAM_E_DECODE) { FAIL("demand decode %d", r); return -1; }
        if (r == JSTREAM_E_DECODE && a >= g->avail) break;
    }
    int used = 0;
    *prefetch_rows = 0;
    while (used < budget && (k = jring_plan(g, vt, vb, dir, ahead, behind, budget - used, &a, &b)) != JRING_PLAN_NONE) {
        if (k == JRING_PLAN_DEMAND) { FAIL("demand left after demand loop"); break; }
        int r = jring_decode(g, a, b, k);
        used += b - a;
        *prefetch_rows += b - a;
        if (r && r != JSTREAM_E_DECODE) { FAIL("prefetch decode %d", r); return -1; }
        if (guard++ > 100000) break;
    }
    return 0;
}

static void run_session(uint8_t *data, int size, int kind) {
    jstream_cfg_t cfg = { s_win, 32768, 512, 8, s_store, 4096 };
    int ring_rows = 3200, vis = 800;
    if (kind > 0) {
        static const uint32_t wins[] = { 1, 100, 512, 4096, 32768 };
        cfg.win_size = wins[rnd() % 5];
        cfg.win_align = cfg.win_size >= 512 ? 512 : 1;
        static const int iv[] = { 1, 2, 4, 8, 8, 16 };
        cfg.cp_interval = iv[rnd() % 6];
        vis = 1 + (int)(rnd() % 900);
    }
    if (vis > H) vis = H;
    if (kind > 0) {
        int minr = ((vis + MH - 1) / MH + 2) * MH;
        switch (rnd() % 4) {
        case 0: ring_rows = minr; break;
        case 1: ring_rows = minr + (int)(rnd() % (4 * MH)); break;
        case 2: ring_rows = 3200; break;
        default: ring_rows = minr + (int)(rnd() % (H + 1)); break;
        }
    }
    msrc_t m = { data, (uint32_t)size };
    jstream_src_t src = { m_read_at, &m, (uint32_t)size };
    jstream_t s;
    memset(&s_dec, 0, sizeof s_dec);
    int r = jstream_open(&s, &s_dec.img, &src, &cfg);
    if (r == JSTREAM_E_UNSUPPORTED) { n_unsupported++; return; }
    if (r) { FAIL("open %d", r); return; }
    jring_t g;
    jring_out_t out = { NULL, o_put, NULL, NULL };
    if (jring_init(&g, &s, ring_rows, s_slot, 8192, &out, vis)) { FAIL("ring init (ring %d vis %d)", ring_rows, vis); jstream_close(&s); return; }
    ring_RP = g.RP;
    ring_px = malloc((size_t)g.RP * W * 2);
    memset(ring_px, 0x77, (size_t)g.RP * W * 2);
    out_bad = 0;
    n_sessions++;

    int maxtop = H - vis;
    // phase 1: steady forward scroll from the top
    int speed = 1 + (int)(rnd() % (kind == 0 ? 400 : 3 * MH + 1)); // px per frame
    int budget = 1 + (int)(rnd() % 12);
    int ahead = 1 + (int)(rnd() % 64), behind = (int)(rnd() % 8);
    uint32_t rest0 = s.st.cp_restored, reop0 = s.st.reopens, disc0 = s.st.rows_discarded, dec0 = s.st.rows_decoded;
    int top = 0, pf;
    for (;;) {
        int lim = BAD < ROWS ? BAD * MH - vis : maxtop; // can't show past bad data
        if (lim < 0) lim = 0;
        if (top > lim) top = lim;
        if (frame(&g, top, vis, 1, ahead, behind, budget, &pf)) break;
        n_frames++;
        long c = check_view(&g, top, vis);
        if (c < 0 && (top + vis - 1) / MH < BAD) FAIL("fwd frame top %d: viewport incomplete (ring %d vis %d I %d)", top, g.RP, vis, cfg.cp_interval);
        else if (c > 0) FAIL("fwd frame top %d: %ld px differ (ring %d vis %d)", top, c, g.RP, vis);
        if (top >= lim) break;
        top += speed;
    }
    if (out_bad) FAIL("%ld ring writes out of range", out_bad);
    uint32_t rest = s.st.cp_restored - rest0, reop = s.st.reopens - reop0, disc = s.st.rows_discarded - disc0,
             dec = s.st.rows_decoded - dec0;
    // Forward-only: never a restore or reopen. Discards only when a frame
    // jumps further than the ring keeps behind the viewport (rows decoded on
    // the way can't be stored) -- impossible in the device configuration.
    int spare = g.R - ((vis + MH - 1) / MH + 1);
    int keep_px = (spare > 0 ? spare / 4 : 0) * MH;
    if (rest || reop || (disc && speed <= keep_px)) FAIL("forward scroll: %u restores, %u reopens, %u rows discarded (speed %d, budget %d, ahead %d, behind %d, I %d, ring %d vis %d)", rest, reop, disc, speed, budget, ahead, behind, cfg.cp_interval, g.RP, vis);
    // (+1: the row that fails to decode in a corrupt file, tried once)
    if (dec != g.st.rows_stored + disc + (BAD < ROWS ? 1 : 0)) FAIL("forward scroll: %u rows decoded, %u stored + %u discarded (redundant decoding)", dec, g.st.rows_stored, disc);
    n_fwd_sessions++;
    n_fwd_rows += dec;

    // phase 2: steady backward scroll to the top
    rest0 = s.st.cp_restored; disc0 = s.st.rows_discarded;
    for (;;) {
        if (frame(&g, top, vis, -1, ahead, behind, budget, &pf)) break;
        n_frames++;
        long c = check_view(&g, top, vis);
        if (c < 0 && (top + vis - 1) / MH < g.avail) FAIL("back frame top %d: viewport incomplete", top);
        else if (c > 0) FAIL("back frame top %d: %ld px differ", top, c);
        if (top == 0) break;
        top -= speed;
        if (top < 0) top = 0;
    }
    n_back_restores += s.st.cp_restored - rest0;
    n_back_discards += s.st.rows_discarded - disc0;
    if (kind == 0) { n_dev_back_restores += s.st.cp_restored - rest0; n_dev_back_discards += s.st.rows_discarded - disc0; n_dev_back_rows += (long)H / MH; }

    // phase 3: random jumps, reversals, pixel offsets
    rest0 = s.st.cp_restored;
    for (int f = 0; f < 40; f++) {
        int lim = g.avail * MH - vis;
        if (lim > maxtop) lim = maxtop;
        if (lim < 0) lim = 0;
        int dir = 0;
        switch (rnd() % 4) {
        case 0: top = (int)(rnd() % (lim + 1)); break;
        case 1: dir = 1; top += (int)(rnd() % (2 * MH + 1)); break;
        case 2: dir = -1; top -= (int)(rnd() % (2 * MH + 1)); break;
        default: break;
        }
        if (top < 0) top = 0;
        if (top > lim) top = lim;
        if (frame(&g, top, vis, dir, ahead, behind, (int)(rnd() % 20), &pf)) break;
        n_frames++;
        long c = check_view(&g, top, vis);
        if (c < 0 && (top + vis - 1) / MH < g.avail) FAIL("jump frame top %d: viewport incomplete", top);
        else if (c > 0) FAIL("jump frame top %d: %ld px differ", top, c);
    }
    n_jump_restores += s.st.cp_restored - rest0;
    if (out_bad) FAIL("%ld ring writes out of range", out_bad);
    free(ring_px);
    jstream_close(&s);
}

static void test_file(uint8_t *data, int size) {
    memset(&s_ref, 0, sizeof s_ref);
    if (!JPEG_openRAM(&s_ref.img, data, size, ref_draw)) return;
    W = s_ref.img.iWidth; H = s_ref.img.iHeight;
    if (W <= 0 || H <= 0 || W > 4096 || H > 16384 || s_ref.img.ucMode == 0xc2) return;
    MH = JPEG_getMCUHeight(&s_ref.img, 0);
    ROWS = (H + MH - 1) / MH;
    ref_px = malloc((size_t)W * H * 2);
    ref_drawn = calloc((size_t)W * H, 1);
    JPEG_decode(&s_ref.img, 0, 0, 0);
    JPEG_close(&s_ref.img);
    memset(&s_ref, 0, sizeof s_ref);
    JPEG_openRAM(&s_ref.img, data, size, null_draw);
    JPEGRESUME res = { 0 };
    int st, row = 0;
    do st = JPEG_decodeRows(&s_ref.img, &res, 0, 0, 0, ++row); while (st == JPEG_RES_PAUSED);
    BAD = st == JPEG_RES_DONE ? ROWS : res.y - 1;
    JPEG_close(&s_ref.img);
    n_files++;
    int ns = 2 + rnd() % 3;
    for (int i = 0; i < ns; i++) run_session(data, size, i);
    free(ref_px);
    free(ref_drawn);
}

int main(int argc, char **argv) {
    s_store = malloc(sizeof(JPEGCHECKPOINT) * 4096);
    for (int a = 1; a < argc; a++) {
        FILE *fp = fopen(argv[a], "rb");
        if (!fp) continue;
        fseek(fp, 0, SEEK_END);
        long n = ftell(fp);
        fseek(fp, 0, SEEK_SET);
        if (n <= 0) { fclose(fp); continue; }
        uint8_t *buf = malloc((size_t)n);
        fread(buf, 1, (size_t)n, fp);
        fclose(fp);
        g_name = argv[a];
        test_file(buf, (int)n);
        free(buf);
    }
    printf("files %ld: sessions %ld, frames %ld; forward-scroll sessions %ld (%ld rows, 0 restores/discards required); "
           "backward scroll: %ld restores, %ld rows discarded (device config: %ld restores, %ld discarded over %ld rows); "
           "jumps: %ld restores; FAILURES %ld\n",
           n_files, n_sessions, n_frames, n_fwd_sessions, n_fwd_rows, n_back_restores, n_back_discards,
           n_dev_back_restores, n_dev_back_discards, n_dev_back_rows, n_jump_restores, n_fail);
    return n_fail != 0;
}
