// Host verification for src/jpeg_stream.c (streamed, seekable decoding
// through an input window with checkpoints) on top of the production
// decoder options (fused AC lookup, STRD zero-fill, word filter, resumable
// decoding, EOF guard -- as jpeg_decode.c builds them, minus the ARM SIMD
// colour/IDCT kernels, which tools/jpeg_color_test.c covers).
//
// Reference: the existing single-pass decoder from RAM (JPEG_openRAM() +
// JPEG_decode()), which tools/jpeg_resume_test.c showed equal to the
// original JPEGDEC code paths. For every file:
//   - the reference frame, which rows it drew, and the first MCU row that
//     fails (row-by-row from RAM; = number of rows for valid files), plus a
//     reference checkpoint at every row boundary
//   - several sessions with random configurations: window size 1..32768
//     (always including the device's 32 KB / 512-byte alignment / every 8
//     rows), refill alignment, checkpoint interval 1..64, checkpoint
//     capacity (0 = none, small = exhausted early, large), optional read
//     faults
//   - in each session a random sequence of bands (forward/backward jumps,
//     small scroll steps, the whole image, bands hanging off either end)
// Checks per band:
//   - result is OK iff every MCU row of the band precedes the reference's
//     failing row; otherwise E_DECODE (or E_IO when a fault was injected)
//   - every pixel delivered lies inside the band, is delivered once, and
//     equals the reference pixel the reference also drew; on OK the band is
//     complete, on E_DECODE complete up to the failing row
//   - the seek starts where the policy says (continue / nearest checkpoint /
//     reopen), i.e. the number of discarded rows is exactly row - start
//   - after an injected read fault, retrying the band (faults off) succeeds
//     and matches
// At the end of each session every stored checkpoint must be byte-identical
// to the reference checkpoint for its row (the window must not leak into
// the decoder state).
//
//   cc -arch x86_64 -O2 -w -o /tmp/jst tools/jpeg_stream_test.c && /tmp/jst corpus/*.jpg
//   (-DASAN with -fsanitize=address: no padding behind JPEGIMAGE)
#define __LINUX__
#define NO_SIMD
#define JPEG_FORCE_32BIT
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/jpegdec/JPEGDEC.h"

// production options, as jpeg_decode.c
#define JPEG_MCU_FUSED    1
#define JPEG_MCU_STRDZERO 1
#define JPEG_INPUT_KIND   2
#define JPEG_RESUMABLE    1
#define JPEG_EOF_GUARD    1
#include "../src/jpegdec/jpeg.inl"

#define JSTREAM_NOW() 0u
#include "../src/jpeg_stream.c"

#ifdef ASAN
typedef struct { JPEGIMAGE img; } sess_t;
#else
typedef struct { JPEGIMAGE img; uint8_t pad[1 << 16]; } sess_t;
#endif

static uint32_t rng = 0x2545F491;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }

static long n_fail, n_files, n_sessions, n_bands, n_ok, n_decode_err, n_io_err, n_cp, n_restores, n_reopens,
    n_unsupported, n_discarded;
static const char *g_name;
#define FAIL(...) do { n_fail++; if (n_fail < 200) { printf("FAIL %s: ", g_name); printf(__VA_ARGS__); printf("\n"); } } while (0)

// ------------------------------------------------------------- reference
static int W, H, MH, ROWS;
static uint16_t *ref_px;
static uint8_t *ref_drawn;
static int ref_bad_row; // first MCU row that fails, ROWS if none
static JPEGCHECKPOINT *ref_cp; // ref_cp[r-1] = state paused before row r
static int ref_ncp;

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

static sess_t s_ref, s_dec;

// ------------------------------------------------------------ source/sink
typedef struct {
    const uint8_t *data;
    uint32_t size;
    uint32_t fault_permille; // chance a read_at fails
    long faults;
} msrc_t;

static int m_read_at(void *ctx, uint32_t off, uint8_t *dst, uint32_t len, uint32_t *got) {
    msrc_t *m = ctx;
    if (m->fault_permille && rnd() % 1000 < m->fault_permille) {
        m->faults++;
        *got = 0;
        if (rnd() & 1) { // failed with a partial read
            uint32_t n = len ? rnd() % len : 0;
            if (off + n > m->size) n = m->size - off;
            memcpy(dst, m->data + off, n);
            *got = n;
        }
        return -1;
    }
    if (off >= m->size) { *got = 0; return 0; }
    uint32_t n = m->size - off < len ? m->size - off : len;
    memcpy(dst, m->data + off, n);
    *got = n;
    return 0;
}

typedef struct {
    int top, rows, w, begun, finished;
    uint16_t *px;
    uint8_t *cnt;
    long out_of_band;
} msink_t;

static void k_begin(void *ctx, int w, int rows) {
    msink_t *k = ctx;
    k->begun++;
    k->w = w;
    if (rows != k->rows) k->out_of_band += 1000000; // band size mismatch
    memset(k->cnt, 0, (size_t)W * (size_t)k->rows);
}
static void k_put(void *ctx, const uint16_t *src, int pitch, int x, int y, int w, int h) {
    msink_t *k = ctx;
    if (y < 0 || y + h > k->rows || x < 0 || x + w > W || h <= 0 || w <= 0) { k->out_of_band++; return; }
    for (int r = 0; r < h; r++)
        for (int c = 0; c < w; c++) {
            size_t i = (size_t)(y + r) * W + x + c;
            k->px[i] = src[r * pitch + c];
            k->cnt[i]++;
        }
}
static void k_finish(void *ctx) { ((msink_t *)ctx)->finished++; }

// ------------------------------------------------------------------ test
static uint8_t s_win[32768];
static JPEGCHECKPOINT *s_store;
#define STORE_MAX 8192

static void check_band(jstream_t *s, msink_t *k, msrc_t *m, int top, int rows, int fault_mode) {
    // expected clipping
    int t = top, n = rows;
    if (t < 0) { n += t; t = 0; }
    if (t + n > H) n = H - t;
    if (n <= 0) {
        k->rows = 0;
        int r = jstream_render(s, top, rows, &(jstream_sink_t){ k_begin, k_put, k_finish, k });
        if (r != JSTREAM_OK) FAIL("empty band %d+%d: %d", top, rows, r);
        return;
    }
    k->rows = n;
    k->begun = k->finished = 0;
    k->out_of_band = 0;
    int r0 = t / MH, r1 = (t + n - 1) / MH;

    // seek policy prediction (only meaningful when the band is reachable)
    int I = s->cfg.cp_interval;
    int cur = (s->pos >= 0 && s->pos <= r0) ? s->pos : -1;
    int kk = r0 / I;
    if (kk > s->cp_count) kk = s->cp_count;
    int start = cur >= kk * I ? cur : kk * I;
    uint32_t disc0 = s->st.rows_discarded, rest0 = s->st.cp_restored, reop0 = s->st.reopens;
    long faults0 = m->faults;

    jstream_sink_t sink = { k_begin, k_put, k_finish, k };
    int r = jstream_render(s, top, rows, &sink);
    n_bands++;
    long faulted = m->faults - faults0;
    n_restores += s->st.cp_restored - rest0;
    n_reopens += s->st.reopens - reop0;
    n_discarded += s->st.rows_discarded - disc0;

    if (k->begun != 1 || k->finished != 1) FAIL("band %d+%d: begin %d finish %d", t, n, k->begun, k->finished);
    if (k->out_of_band) FAIL("band %d+%d: %ld writes outside the band", t, n, k->out_of_band);

    if (r == JSTREAM_E_IO) {
        if (!faulted) FAIL("band %d+%d: E_IO without an injected fault", t, n);
        n_io_err++;
        // retry without faults: must succeed (or fail exactly as the data says)
        uint32_t saved = m->fault_permille;
        m->fault_permille = 0;
        check_band(s, k, m, top, rows, fault_mode);
        m->fault_permille = saved;
        return;
    }
    int expect_ok = r1 < ref_bad_row;
    if (expect_ok && r != JSTREAM_OK) { FAIL("band %d+%d (rows %d-%d): %d, ref fails at row %d", t, n, r0, r1, r, ref_bad_row); return; }
    if (!expect_ok && r != JSTREAM_E_DECODE) { FAIL("band %d+%d (rows %d-%d): %d, expected E_DECODE (ref bad row %d)", t, n, r0, r1, r, ref_bad_row); return; }
    if (r == JSTREAM_OK) n_ok++; else n_decode_err++;

    // pixels: delivered once, equal to ref; complete up to the bad row
    int complete_end = expect_ok ? t + n : (ref_bad_row * MH > t ? ref_bad_row * MH : t);
    if (complete_end > t + n) complete_end = t + n;
    long bad = 0, missing = 0, dup = 0;
    for (int y = 0; y < n; y++)
        for (int x = 0; x < W; x++) {
            size_t bi = (size_t)y * W + x, ri = (size_t)(t + y) * W + x;
            int c = k->cnt[bi];
            if (c > 1) dup++;
            if (c) {
                if (!ref_drawn[ri] || k->px[bi] != ref_px[ri]) bad++;
            } else if (t + y < complete_end && ref_drawn[ri]) missing++;
            else if (t + y < complete_end && !ref_drawn[ri]) missing += 0; // ref didn't draw it either
        }
    if (bad || missing || dup) FAIL("band %d+%d: %ld px differ, %ld missing, %ld duplicated (I %d, win %u)", t, n, bad, missing, dup, I, s->cfg.win_size);

    // seek policy: discarded rows == r0 - start (no faults during this band)
    if (!faulted && r0 < ref_bad_row) {
        uint32_t disc = s->st.rows_discarded - disc0;
        if (disc != (uint32_t)(r0 - start))
            FAIL("band %d+%d: discarded %u rows, policy says %d (pos %d, cp %d, I %d)", t, n, disc, r0 - start, cur, s->cp_count, I);
    }
}

static void run_session(uint8_t *data, int size, int cfg_kind) {
    jstream_cfg_t cfg = { 0 };
    cfg.win = s_win;
    if (cfg_kind == 0) { // device configuration
        cfg.win_size = 32768; cfg.win_align = 512; cfg.cp_interval = 8; cfg.cp_capacity = STORE_MAX;
    } else {
        static const uint32_t sizes[] = { 1, 2, 3, 7, 64, 511, 512, 513, 1000, 2047, 2048, 4096, 5000, 16384, 32768 };
        cfg.win_size = (rnd() & 1) ? sizes[rnd() % (sizeof sizes / sizeof sizes[0])] : 1 + rnd() % 32768;
        uint32_t a = 1u << (rnd() % 10);
        while (a > cfg.win_size) a >>= 1;
        cfg.win_align = a;
        static const int ivals[] = { 1, 1, 2, 3, 4, 5, 8, 8, 16, 64 };
        cfg.cp_interval = ivals[rnd() % 10];
        static const int caps[] = { 0, 1, 2, 5, STORE_MAX, STORE_MAX };
        cfg.cp_capacity = caps[rnd() % 6];
    }
    cfg.cp_store = s_store;

    msrc_t m = { data, (uint32_t)size, 0, 0 };
    int fault_mode = cfg_kind >= 2 && (rnd() % 3 == 0);
    jstream_src_t src = { m_read_at, &m, (uint32_t)size };
    jstream_t s;
    memset(&s_dec, 0, sizeof s_dec);
    int r = jstream_open(&s, &s_dec.img, &src, &cfg);
    n_sessions++;
    if (r == JSTREAM_E_UNSUPPORTED) { n_unsupported++; return; }
    if (r != JSTREAM_OK) { FAIL("open %d (ref opened)", r); return; }
    if (s.w != W || s.h != H || s.mh != MH || s.rows != ROWS) { FAIL("geometry %dx%d/%d vs %dx%d/%d", s.w, s.h, s.mh, W, H, MH); return; }
    m.fault_permille = fault_mode ? 20 + rnd() % 200 : 0;

    msink_t k = { 0 };
    k.px = malloc((size_t)W * H * 2);
    k.cnt = malloc((size_t)W * H);
    int nops = 10 + rnd() % 10;
    int top = 0;
    for (int op = 0; op < nops; op++) {
        int rows, kind = rnd() % 8;
        switch (kind) {
        case 0: top = 0; rows = H; break;                                       // whole image
        case 1: top = (int)(rnd() % (H + 1)); rows = 1 + rnd() % (3 * MH); break; // random small band
        case 2: top += (int)(rnd() % (2 * MH)) - MH / 2; rows = 1 + rnd() % (H / 2 + 1); break; // scroll step
        case 3: top = H - 1 - (int)(rnd() % (2 * MH)); rows = 1 + rnd() % (4 * MH); break; // near/over the bottom
        case 4: top = -(int)(rnd() % (2 * MH)); rows = 1 + rnd() % (4 * MH); break;      // over the top
        case 5: top = (int)(rnd() % (H + 1)); rows = 800; break;                  // screenful anywhere
        case 6: top -= (int)(rnd() % (H / 2 + 1)); rows = 1 + rnd() % (H + 1); break; // backward jump
        default: top += (int)(rnd() % (H / 2 + 1)); rows = 1 + rnd() % (H + 1); break; // forward jump
        }
        if (op == 0 && cfg_kind == 0) { top = 0; rows = 800; } // first screen
        check_band(&s, &k, &m, top, rows, fault_mode);
    }
    // checkpoints: byte-identical to the reference ones
    for (int i = 0; i < s.cp_count; i++) {
        int row = (i + 1) * s.cfg.cp_interval;
        if (row - 1 >= ref_ncp) { FAIL("checkpoint %d at row %d beyond ref (%d)", i, row, ref_ncp); break; }
        if (memcmp(&s_store[i], &ref_cp[row - 1], sizeof(JPEGCHECKPOINT))) { FAIL("checkpoint %d (row %d) differs from ref", i, row); break; }
    }
    n_cp += s.cp_count;
    if (s.cp_count > s.cfg.cp_capacity) FAIL("cp_count %d > capacity %d", s.cp_count, s.cfg.cp_capacity);
    jstream_close(&s);
    free(k.px);
    free(k.cnt);
}

static void test_file(uint8_t *data, int size) {
    memset(&s_ref, 0, sizeof s_ref);
    if (!JPEG_openRAM(&s_ref.img, data, size, ref_draw)) return; // stream open must fail too
    W = s_ref.img.iWidth; H = s_ref.img.iHeight;
    int prog = s_ref.img.ucMode == 0xc2;
    if (W <= 0 || H <= 0 || W > 8192 || H > 16384) return;
    MH = JPEG_getMCUHeight(&s_ref.img, 0);
    ROWS = (H + MH - 1) / MH;
    ref_px = malloc((size_t)W * H * 2);
    ref_drawn = calloc((size_t)W * H, 1);
    int ok = JPEG_decode(&s_ref.img, 0, 0, 0);
    JPEG_close(&s_ref.img);

    // failing row + reference checkpoints, row by row from RAM
    memset(&s_ref, 0, sizeof s_ref);
    JPEG_openRAM(&s_ref.img, data, size, null_draw);
    JPEGRESUME res = { 0 };
    ref_ncp = 0;
    int st, row = 0;
    do {
        st = JPEG_decodeRows(&s_ref.img, &res, 0, 0, 0, ++row);
        if (st == JPEG_RES_PAUSED && ref_ncp < ROWS) JPEG_saveCheckpoint(&s_ref.img, &res, &ref_cp[ref_ncp++]);
    } while (st == JPEG_RES_PAUSED);
    // on error DecodeJPEG()'s row loop still does y++: res.y = failing row + 1
    ref_bad_row = st == JPEG_RES_DONE ? ROWS : res.y - 1;
    if ((st == JPEG_RES_DONE) != (ok != 0)) FAIL("ref row-by-row %d vs single pass %d", st, ok);
    JPEG_close(&s_ref.img);
    n_files++;

    if (prog) {
        jstream_cfg_t cfg = { s_win, 32768, 512, 8, s_store, STORE_MAX };
        msrc_t m = { data, (uint32_t)size, 0, 0 };
        jstream_src_t src = { m_read_at, &m, (uint32_t)size };
        jstream_t s;
        if (jstream_open(&s, &s_dec.img, &src, &cfg) != JSTREAM_E_UNSUPPORTED) FAIL("progressive not refused");
        n_unsupported++;
    } else {
        int ns = 2 + rnd() % 3;
        for (int i = 0; i < ns; i++) run_session(data, size, i);
    }
    free(ref_px);
    free(ref_drawn);
}

int main(int argc, char **argv) {
    s_store = malloc(sizeof(JPEGCHECKPOINT) * STORE_MAX);
    ref_cp = malloc(sizeof(JPEGCHECKPOINT) * 8192);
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
    printf("files %ld: sessions %ld (progressive refused %ld), bands %ld: ok %ld, E_DECODE %ld, E_IO (injected, retried) %ld; "
           "checkpoints %ld, restores %ld, reopens %ld, rows discarded %ld; FAILURES %ld\n",
           n_files, n_sessions, n_unsupported, n_bands, n_ok, n_decode_err, n_io_err, n_cp, n_restores, n_reopens,
           n_discarded, n_fail);
    return n_fail != 0;
}
