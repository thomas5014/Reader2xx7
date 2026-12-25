// Host verification for resumable decoding (JPEG_RESUMABLE), checkpoints and
// the EOF guard (JPEG_EOF_GUARD) in jpeg.inl, on top of the production
// entropy options (fused AC lookup, STRD zero-fill, word filter).
//
// For every file and scale option:
//   ref    original code paths, single pass, EOF guard off, from RAM
//   prod   production paths + EOF guard, single pass, from RAM
//   rows   production, opened through JPEG_openStream() with a windowed
//          reader (random window size), decoded one MCU row per call with a
//          checkpoint saved at every row boundary
//   rst-S  restore a checkpoint into the same session, decode to the end
//   rst-F  restore a checkpoint into a freshly opened session, decode to end
//   seq    restore a random sequence of checkpoints (backwards and forwards),
//          decoding a few rows after each, as a scrolling viewer would
// Checks:
//   - prod == ref (frame, drawn pixels, result) whenever prod decodes OK
//   - prod failing (EOF guard): every pixel prod drew equals ref's
//   - rows == prod exactly (frame, drawn pixels, result, error code)
//   - every restore reproduces prod's pixels from its row on, draws nothing
//     above it, and ends with the same result
//
//   cc -arch x86_64 -O2 -w -o /tmp/jrt tools/jpeg_resume_test.c
//   ASAN=1: -fsanitize=address without the padding behind JPEGIMAGE; only
//   the guarded production paths run (the original over-reads on truncated
//   input by design).
//
// KNOWN ISSUE (open) -- one unexplained failure, 2026-12-22:
//   One full-corpus run (x86_64 build under Rosetta, Apple M-series host)
//   reported 14 FAIL lines, all for photo2_odd_q50_gray.jpg (481x333
//   grayscale, q50) at opt 0: "rows != prod, 1 px (window 32768)" and "1 px
//   differ" for every restore and the seq check. prod == ref passed for that
//   file in the same run. Every failing comparison is against the prod frame
//   (fb), and all show one differing pixel at rows >= 320, so the most
//   economical reading is that fb held one pixel that every later decode
//   disagreed with -- either fb changed after the prod == ref check, or
//   prod and ref both produced it and every windowed decode didn't.
//   The random sequence is seeded (rng = 12345), so window sizes and restore
//   picks are the same on every run; the identical binary later passed.
//   Not reproduced since, in (as of 2026-12-23): 30+ full runs of this test
//   (including the same binary, a pixel-logging build, and builds with
//   -ftrivial-auto-var-init=zero and =pattern, which gave identical output
//   hashes), ASan (full corpus, no padding), UBSan (full corpus: only the
//   upstream shift UB fixed in jpeg.inl/JPEGDEC.h, which changed no output
//   on 3,768 decodes) and tools/jpeg_stream_test.c (sessions through a
//   window, ASan/UBSan clean). MemorySanitizer (uninitialised reads) needs
//   Linux and has not been run yet. Nothing in the decoder depends on time,
//   addresses or the environment, so a repeat would point at an
//   uninitialised read (MSan), a stray write into a valid heap object (which
//   ASan can't see), or the host.
#define __LINUX__
#define NO_SIMD
#define JPEG_FORCE_32BIT
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/jpegdec/JPEGDEC.h"

static int g_word, g_guard;
#define JPEG_INPUT_KIND (g_word ? 2 : 0)
#define JPEG_MCU_BODIES
#define JPEG_INPUT_BODIES
#define JPEG_WANT_FUSED 1
#define JPEG_RESUMABLE 1
#define JPEG_EOF_GUARD 1
#define JPEG_EOF_GUARD_ACTIVE g_guard
typedef int (*mcu_fn_t)(JPEGIMAGE *, int, int *);
static mcu_fn_t s_mcu;
static void gmd(JPEGIMAGE *p);
#define JPEG_DECODEMCU s_mcu
#define JPEG_GETMOREDATA gmd
#include "../src/jpegdec/jpeg.inl"

static void gmd(JPEGIMAGE *p) { if (g_word) JPEGGetMoreData_body(p, 1); else JPEGGetMoreData_body(p, 0); }
static int mcu_ref(JPEGIMAGE *p, int i, int *d) { return JPEGDecodeMCU_body(p, i, d, 0, 0, 0); }
static int mcu_prod(JPEGIMAGE *p, int i, int *d) { return JPEGDecodeMCU_body(p, i, d, 1, 1, 0); }
static void cfg_ref(void)  { s_mcu = mcu_ref;  g_word = 0; g_guard = 0; }
static void cfg_prod(void) { s_mcu = mcu_prod; g_word = 1; g_guard = 1; }

// ---------------------------------------------------------------- sessions
#ifdef ASAN
typedef struct { JPEGIMAGE img; } sess_t;
#else
// The original decoder reads past the end of JPEGIMAGE on truncated input;
// zeroed padding keeps those reads deterministic for the reference runs.
typedef struct { JPEGIMAGE img; uint8_t pad[1 << 20]; } sess_t;
#endif

#define MAXW 4096
#define MAXH 4096
typedef struct { uint16_t *px; uint8_t *drawn; int w, h; } frame_t;
static frame_t *g_fr;

static void frame_clear(frame_t *f) {
    memset(f->px, 0x5A, (size_t)MAXW * MAXH * 2);
    memset(f->drawn, 0, (size_t)MAXW * MAXH);
}

static int draw(JPEGDRAW *d) {
    frame_t *f = g_fr;
    for (int r = 0; r < d->iHeight; r++) {
        int y = d->y + r;
        if (y < 0 || y >= MAXH) continue;
        for (int c = 0; c < d->iWidthUsed && d->x + c < MAXW; c++) {
            f->px[y * MAXW + d->x + c] = d->pPixels[r * d->iWidth + c];
            f->drawn[y * MAXW + d->x + c] = 1;
        }
    }
    return 1;
}

// windowed reader over an in-memory file (stands in for FatFs + SRAM window)
typedef struct {
    const uint8_t *data;
    int size, W, win_off, win_len, fills;
    uint8_t win[32768];
} wreader_t;

static int32_t wr_read(JPEGFILE *pf, uint8_t *buf, int32_t len) {
    wreader_t *w = (wreader_t *)pf->fHandle;
    int32_t got = 0;
    while (got < len && pf->iPos < w->size) {
        if (pf->iPos < w->win_off || pf->iPos >= w->win_off + w->win_len) {
            w->win_off = (pf->iPos / w->W) * w->W;
            w->win_len = w->size - w->win_off < w->W ? w->size - w->win_off : w->W;
            memcpy(w->win, w->data + w->win_off, w->win_len);
            w->fills++;
        }
        int n = w->win_off + w->win_len - pf->iPos;
        if (n > len - got) n = len - got;
        memcpy(buf + got, w->win + (pf->iPos - w->win_off), n);
        got += n;
        pf->iPos += n;
    }
    return got;
}
static int32_t wr_seek(JPEGFILE *pf, int32_t pos) {
    wreader_t *w = (wreader_t *)pf->fHandle;
    if (pos < 0) pos = 0;
    if (pos > w->size) pos = w->size;
    pf->iPos = pos;
    return pos;
}

typedef struct { int open_ok, ok, err, w, h; } res_t;

static uint32_t rng = 12345;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }

static long n_fail;
static const char *g_name;
static int g_opt;
#define FAIL(...) do { n_fail++; printf("FAIL %s opt %d: ", g_name, g_opt); printf(__VA_ARGS__); printf("\n"); } while (0)

// single pass from RAM
static res_t run_ram(sess_t *s, uint8_t *data, int size, int opt, frame_t *f) {
    res_t r = { 0 };
    memset(s, 0, sizeof *s);
    frame_clear(f);
    g_fr = f;
    r.open_ok = JPEG_openRAM(&s->img, data, size, draw);
    if (r.open_ok) {
        r.w = s->img.iWidth; r.h = s->img.iHeight;
        if (r.w <= MAXW && r.h <= MAXH) r.ok = JPEG_decode(&s->img, 0, 0, opt);
    }
    r.err = s->img.iError;
    return r;
}

// pixels at rows >= y0: drawn masks equal and drawn pixels equal; above y0 nothing drawn
static int cmp_from(const frame_t *a, const frame_t *b, int w, int h, int y0, long *bad_px) {
    long bad = 0;
    for (int y = 0; y < h && y < MAXH; y++)
        for (int x = 0; x < w && x < MAXW; x++) {
            size_t i = (size_t)y * MAXW + x;
            if (y < y0) { if (b->drawn[i]) bad++; continue; }
            if (a->drawn[i] != b->drawn[i] || (a->drawn[i] && a->px[i] != b->px[i])) bad++;
        }
    if (bad_px) *bad_px = bad;
    return bad == 0;
}

static wreader_t s_wr, s_wr2;
static sess_t s_ref, s_prod, s_rows, s_fresh;
static JPEGCHECKPOINT *s_cp;   // one per MCU row boundary
static int s_ncp_max;
static long n_files, n_runs, n_guard, n_restores, n_cp, n_valid;

// open a session through the windowed reader
static int open_stream(sess_t *s, wreader_t *w, uint8_t *data, int size, int W) {
    memset(s, 0, sizeof *s);
    w->data = data; w->size = size; w->W = W; w->win_off = 0; w->win_len = 0; w->fills = 0;
    return JPEG_openStream(&s->img, w, size, wr_read, wr_seek, draw);
}

static void test_file(uint8_t *data, int size, int opt, frame_t *fa, frame_t *fb, frame_t *fc) {
    int asan = getenv("ASAN") != NULL;
    res_t rr = { 0 };
    if (!asan) { cfg_ref(); rr = run_ram(&s_ref, data, size, opt, fa); }
    cfg_prod();
    res_t rp = run_ram(&s_prod, data, size, opt, fb);
    n_runs += 2;
    if (!rp.open_ok || rp.w > MAXW || rp.h > MAXH) {
        if (!asan && rr.open_ok != rp.open_ok) FAIL("open differs");
        return;
    }
    int W = rp.w, H = rp.h;
    if (!rp.ok && rp.err == JPEG_DECODE_ERROR) n_guard++;
    if (!asan) {
        if (rp.ok) {
            n_valid++;
            long bad;
            if (rr.ok != rp.ok || rr.err != rp.err) FAIL("prod result %d/%d vs ref %d/%d", rp.ok, rp.err, rr.ok, rr.err);
            if (!cmp_from(fa, fb, W, H, 0, &bad)) FAIL("prod != ref, %ld px", bad);
        } else { // prefix property: whatever prod drew, ref drew identically
            long bad = 0;
            for (int y = 0; y < H; y++)
                for (int x = 0; x < W; x++) {
                    size_t i = (size_t)y * MAXW + x;
                    if (fb->drawn[i] && (!fa->drawn[i] || fa->px[i] != fb->px[i])) bad++;
                }
            if (bad) FAIL("guarded prod drew %ld px that differ from ref", bad);
        }
    }

    // rows: one MCU row per call through the windowed reader, checkpoint each boundary
    int Wwin = 1 + (int)(rnd() % 32768);
    if (rnd() & 1) Wwin = 512 << (rnd() % 7); // sector-multiple windows too
    if (!open_stream(&s_rows, &s_wr, data, size, Wwin)) { FAIL("openStream failed"); return; }
    JPEGRESUME res = { 0 };
    frame_clear(fc);
    g_fr = fc;
    int mh = JPEG_getMCUHeight(&s_rows.img, opt);
    int st, k = 0, ncp = 0, calls = 0;
    do {
        st = JPEG_decodeRows(&s_rows.img, &res, 0, 0, opt, ++k);
        calls++;
        if (st == JPEG_RES_PAUSED) {
            if (res.y != k) FAIL("paused at row %d, asked %d", res.y, k);
            if (ncp < s_ncp_max && JPEG_saveCheckpoint(&s_rows.img, &res, &s_cp[ncp])) ncp++;
        }
    } while (st == JPEG_RES_PAUSED && calls < 100000);
    n_runs++;
    n_cp += ncp;
    int rows_ok = (st == JPEG_RES_DONE);
    if (rows_ok != rp.ok || (!rp.ok && s_rows.img.iError != rp.err)) FAIL("rows state %d err %d vs prod %d/%d", st, s_rows.img.iError, rp.ok, rp.err);
    long bad;
    if (!cmp_from(fb, fc, W, H, 0, &bad)) FAIL("rows != prod, %ld px (window %d)", bad, Wwin);

    // restores: same session and fresh session, at a few rows (first, last, random)
    int picks[8], np = 0;
    if (ncp > 0) {
        picks[np++] = 0;
        picks[np++] = ncp - 1;
        for (int t = 0; t < 4; t++) picks[np++] = (int)(rnd() % ncp);
    }
    for (int t = 0; t < np; t++) {
        JPEGCHECKPOINT *cp = &s_cp[picks[t]];
        for (int fresh = 0; fresh < 2; fresh++) {
            sess_t *s = &s_rows;
            JPEGRESUME r2 = res; // same session: keeps bQuantFixed
            if (fresh) {
                s = &s_fresh;
                if (!open_stream(s, &s_wr2, data, size, 1 + (int)(rnd() % 32768))) { FAIL("fresh open failed"); continue; }
                memset(&r2, 0, sizeof r2);
            }
            if (!JPEG_restoreCheckpoint(&s->img, &r2, cp)) { FAIL("restore refused"); continue; }
            frame_clear(fc);
            g_fr = fc;
            int st2;
            int step = 1 + (int)(rnd() % 4);
            int stop = cp->y;
            do { stop += step; st2 = JPEG_decodeRows(&s->img, &r2, 0, 0, opt, stop); } while (st2 == JPEG_RES_PAUSED);
            n_restores++;
            if ((st2 == JPEG_RES_DONE) != rp.ok) FAIL("restore %s row %d: state %d vs prod ok %d", fresh ? "fresh" : "same", cp->y, st2, rp.ok);
            if (!cmp_from(fb, fc, W, H, cp->y * mh, &bad))
                FAIL("restore %s row %d: %ld px differ", fresh ? "fresh" : "same", cp->y, bad);
        }
    }

    // scrolling sequence: random restores, a few rows each, same session
    if (ncp > 1) {
        for (int t = 0; t < 6; t++) {
            int c = (int)(rnd() % ncp);
            JPEGRESUME r3 = res;
            if (!JPEG_restoreCheckpoint(&s_rows.img, &r3, &s_cp[c])) { FAIL("seq restore refused"); break; }
            int n = 1 + (int)(rnd() % 6);
            frame_clear(fc);
            g_fr = fc;
            int st3 = JPEG_decodeRows(&s_rows.img, &r3, 0, 0, opt, s_cp[c].y + n);
            n_restores++;
            int yend = (st3 == JPEG_RES_PAUSED ? r3.y : 1 << 20) * mh;
            // rows [cp.y, yend) must match prod; nothing drawn outside
            long b2 = 0;
            for (int y = 0; y < H; y++)
                for (int x = 0; x < W; x++) {
                    size_t i = (size_t)y * MAXW + x;
                    int inside = y >= s_cp[c].y * mh && y < yend;
                    if (!inside) { if (fc->drawn[i]) b2++; continue; }
                    if (fb->drawn[i] != fc->drawn[i] || (fb->drawn[i] && fb->px[i] != fc->px[i])) b2++;
                }
            if (b2) FAIL("seq restore row %d +%d: %ld px differ", s_cp[c].y, n, b2);
            // the checkpoint taken after this stretch must equal the stored one
            if (st3 == JPEG_RES_PAUSED && r3.y - 1 < ncp) {
                static JPEGCHECKPOINT tmp;
                JPEG_saveCheckpoint(&s_rows.img, &r3, &tmp);
                if (memcmp(&tmp, &s_cp[r3.y - 1], sizeof tmp)) FAIL("checkpoint after seq row %d differs", r3.y);
            }
        }
    }
}

int main(int argc, char **argv) {
    static const int opts[] = { 0, JPEG_SCALE_HALF };
    frame_t f[3];
    for (int i = 0; i < 3; i++) { f[i].px = malloc((size_t)MAXW * MAXH * 2); f[i].drawn = malloc((size_t)MAXW * MAXH); }
    s_ncp_max = 4096;
    s_cp = malloc(sizeof(JPEGCHECKPOINT) * (size_t)s_ncp_max);
    for (int a = 1; a < argc; a++) {
        FILE *fp = fopen(argv[a], "rb");
        if (!fp) continue;
        fseek(fp, 0, SEEK_END);
        long n = ftell(fp);
        fseek(fp, 0, SEEK_SET);
        uint8_t *buf = getenv("ASAN") ? malloc(n) : calloc(1, n + 4096);
        fread(buf, 1, n, fp);
        fclose(fp);
        n_files++;
        g_name = argv[a];
        for (unsigned o = 0; o < sizeof opts / sizeof opts[0]; o++) {
            g_opt = opts[o];
            test_file(buf, (int)n, opts[o], &f[0], &f[1], &f[2]);
        }
        free(buf);
    }
    printf("files %ld: decodes %ld, valid (prod ok) %ld, EOF-guard stops %ld, checkpoints %ld (%zu B each), restores %ld, FAILURES %ld\n",
           n_files, n_runs, n_valid, n_guard, n_cp, sizeof(JPEGCHECKPOINT), n_restores, n_fail);
    return n_fail != 0;
}
