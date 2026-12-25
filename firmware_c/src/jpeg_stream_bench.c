// jpeg_stream_bench.c -- boot-time benchmark of the streamed decoder
// (jpeg_stream.c through jpeg_stream_fatfs.c) against the existing
// whole-file path (f_read() the file into PSRAM, then JPEG_openRAM() +
// JPEG_decode(), as show_jpeg_viewer() / jpeg_decode_to_rgb565() do), which
// also serves as the pixel reference. Diagnostic only: called from main.c
// when RUN_JPEG_PROFILE is set, otherwise dropped by the linker.
//
// Per image (lines prefixed "jstr"):
//   ref      whole file read + full-height decode from RAM -> reference frame
//   first    time to first screen (800 rows), whole-file vs streamed, 3 reps
//            alternating; bytes requested from FatFs and sectors the card
//            actually transferred; streamed open/header vs render split
//   refill   latency of each 32 KB window refill (min/median/p90/max), and
//            the slowest single MCU row vs the mean (worst-case stall a
//            time-budgeted scheduler has to absorb)
//   linear   whole image in 800-row bands, one session, checkpoints every 8
//   seek     scripted backward/forward jumps and incremental scroll steps on
//            that session, then a forward jump to the bottom from a fresh
//            session (no checkpoints yet)
//   interval checkpoint spacing sweep: linear cost, PSRAM, 1-row and
//            screenful seek cost at random positions
// Every rendered band is compared with the reference frame.
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/structs/m33.h"
#include "hardware/regs/addressmap.h"

#include "PSRAM.h"
#include "SDIO.h"
#include "jpeg_stream_fatfs.h"
#include "jpeg_strip_dma.h"

// PSRAM layout (cached alias), 8 MB part. Leviathen (480x4667) needs a 4.48
// MB reference frame; taller images are compared over the rows that fit.
#define B_SRC_OFF  0u                   // whole compressed file (reference path)
#define B_SRC_MAX  (1024u * 1024u)
#define B_REF_OFF  (1024u * 1024u)      // reference frame
#define B_REF_MAX  (4608u * 1024u)
#define B_BAND_OFF (5632u * 1024u)      // band buffer, 800 rows
#define B_BAND_ROWS 800
#define B_CP_OFF   (6400u * 1024u)      // checkpoint store, to the end of PSRAM
#define B_CP_BYTES (8192u * 1024u - B_CP_OFF)

#define CYC() (m33_hw->dwt_cyccnt)

static double s_mhz;
static uint8_t *const s_src = (uint8_t *)(PSRAM_BASE + B_SRC_OFF);
static uint16_t *const s_ref = (uint16_t *)(PSRAM_BASE + B_REF_OFF);
static uint16_t *const s_band = (uint16_t *)(PSRAM_BASE + B_BAND_OFF);
static JPEGCHECKPOINT *const s_cp = (JPEGCHECKPOINT *)(PSRAM_BASE + B_CP_OFF);
#define CP_CAP ((int)(B_CP_BYTES / sizeof(JPEGCHECKPOINT)))

static int s_w, s_h, s_ref_rows, s_mh;
static jsf_t s_v;
static jstream_stats_t s_s0; // snapshot (too big for the 4 KB stack)

static int strip_draw(JPEGDRAW *d) {
    return strip_out_put(d->pPixels, d->iWidth, d->x, d->y, d->iWidthUsed, d->iHeight);
}

static uint32_t card_blocks(void) {
    sdio_sdcard_stats_t st;
    sdio_sdcard_get_stats(&st);
    return st.read_blocks;
}

// whole-file read into PSRAM
static int read_whole(FATFS *fs, const char *path, uint32_t *size, uint64_t *us) {
    FIL f;
    uint64_t t0 = time_us_64();
    if (f_open(fs, &f, path, FA_READ) != FR_OK) return 0;
    UINT n = (UINT)f_size(&f), got = 0;
    FRESULT r = n <= B_SRC_MAX ? f_read(&f, s_src, n, &got) : FR_INVALID_PARAMETER;
    f_close(&f);
    *us = time_us_64() - t0;
    *size = n;
    return r == FR_OK && got == n;
}

// production whole-file decode of rows [0, clip) into frame; returns us
static uint64_t decode_ram(uint32_t size, uint16_t *frame, int clip, int *ok) {
    JPEGIMAGE *img = jpeg_decode_shared_image();
    strip_out_stats_t st;
    uint64_t t0 = time_us_64();
    *ok = 0;
    if (!JPEG_openRAM(img, s_src, (int)size, strip_draw)) return 0;
    strip_out_begin(frame, img->iWidth, clip);
    *ok = JPEG_decode(img, 0, 0, 0);
    strip_out_finish(&st);
    JPEG_close(img);
    return time_us_64() - t0;
}

// band (rows px rows from image row top) vs reference; -1 if not comparable
static long cmp_band(int top, int rows) {
    if (top + rows > s_ref_rows) return -1;
    const uint16_t *a = s_band, *b = s_ref + (size_t)top * s_w;
    size_t n = (size_t)rows * s_w;
    if (memcmp(a, b, n * 2) == 0) return 0;
    long bad = 0;
    for (size_t i = 0; i < n; i++) bad += a[i] != b[i];
    return bad;
}
static const char *cmp_str(long c) { return c == 0 ? "pixel-identical" : c < 0 ? "not compared" : "MISMATCH"; }

static void lat_summary(const jstream_stats_t *a, const jstream_stats_t *b, char *out, size_t cap) {
    static uint32_t v[JSTREAM_LAT_LOG];
    uint32_t n = 0;
    for (uint32_t i = a->lat_n; i < b->lat_n; i++) {
        uint32_t x = b->lat[i], j = n++;
        while (j > 0 && v[j - 1] > x) { v[j] = v[j - 1]; j--; } // insertion sort, n <= 256
        v[j] = x;
    }
    if (!n) { snprintf(out, cap, "no refills"); return; }
    snprintf(out, cap, "%lu refills: min %.0f / median %.0f / p90 %.0f / max %.0f us",
             (unsigned long)n, v[0] / s_mhz, v[n / 2] / s_mhz, v[(n * 9) / 10 < n ? (n * 9) / 10 : n - 1] / s_mhz,
             v[n - 1] / s_mhz);
}

static void snap(void) { s_s0 = s_v.js.st; }

static uint32_t max_lat(const jstream_stats_t *a, const jstream_stats_t *b) {
    uint32_t m = 0;
    for (uint32_t i = a->lat_n; i < b->lat_n; i++) if (b->lat[i] > m) m = b->lat[i];
    return m;
}

// one render on the open session, timed and checked
static int bench_render(const char *name, const char *what, int top, int rows) {
    snap();
    uint32_t cb0 = card_blocks();
    uint64_t t0 = time_us_64();
    int r = jsf_render(&s_v, top, rows, s_band);
    uint64_t us = time_us_64() - t0;
    uint32_t cb = card_blocks() - cb0;
    const jstream_stats_t *a = &s_s0, *b = &s_v.js.st;
    int t = top < 0 ? 0 : top, n = rows;
    if (top < 0) n += top;
    if (t + n > s_h) n = s_h - t;
    long c = r == JSTREAM_OK ? cmp_band(t, n) : -1;
    printf("jstr %s: %-22s rows %4d-%4d: %7.2f ms, %3lu MCU rows (%3lu discarded), restores %lu reopens %lu, "
           "read %3lu KB in %2lu refills (card %3lu KB), worst refill %.0f us -> %s%s\n",
           name, what, t, t + n - 1, us / 1000.0, (unsigned long)(b->rows_decoded - a->rows_decoded),
           (unsigned long)(b->rows_discarded - a->rows_discarded), (unsigned long)(b->cp_restored - a->cp_restored),
           (unsigned long)(b->reopens - a->reopens), (unsigned long)((b->bytes_read - a->bytes_read) / 1024),
           (unsigned long)(b->refills - a->refills), (unsigned long)(cb / 2),
           max_lat(a, b) / s_mhz, cmp_str(c), r ? " (render FAILED)" : "");
    return r;
}

static int open_session(FATFS *fs, const char *path, int interval, int cap) {
    int r = jsf_open(&s_v, fs, path, s_cp, cap, interval);
    if (r) printf("jstr %s: stream open failed (%d)\n", path, r);
    return r;
}

static uint32_t s_lcg;
static uint32_t lcg(void) { s_lcg = s_lcg * 1664525u + 1013904223u; return s_lcg >> 8; }

void jpeg_stream_bench(FATFS *fs, const char *name) {
    s_mhz = clock_get_hz(clk_sys) / 1e6;
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;

    // ---- reference
    uint32_t size;
    uint64_t read_us;
    if (!read_whole(fs, name, &size, &read_us)) { printf("jstr %s: whole-file read failed\n", name); return; }
    JPEGIMAGE *img = jpeg_decode_shared_image();
    if (!JPEG_openRAM(img, s_src, (int)size, strip_draw)) { printf("jstr %s: openRAM failed\n", name); return; }
    s_w = img->iWidth;
    s_h = img->iHeight;
    s_mh = JPEG_getMCUHeight(img, 0);
    int prog = img->ucMode == 0xc2;
    JPEG_close(img);
    if (prog || s_w > STRIP_OUT_MAX_W) { printf("jstr %s: progressive or too wide, skipped\n", name); return; }
    s_ref_rows = (int)(B_REF_MAX / ((uint32_t)s_w * 2));
    if (s_ref_rows > s_h) s_ref_rows = s_h;
    int ok;
    uint64_t full_us = decode_ram(size, s_ref, s_ref_rows, &ok);
    int first = s_h < B_BAND_ROWS ? s_h : B_BAND_ROWS;
    printf("\njstr %s: %dx%d, MCU rows of %d px (%d rows), file %lu B (%.0f B/MCU row); reference: whole-file read "
           "%.2f ms (%.2f MB/s), decode %d rows from RAM %.2f ms%s\n",
           name, s_w, s_h, s_mh, (s_h + s_mh - 1) / s_mh, (unsigned long)size,
           (double)size / ((s_h + s_mh - 1) / s_mh), read_us / 1000.0, (double)size / read_us, s_ref_rows,
           full_us / 1000.0, ok ? "" : " (decode FAILED)");
    if (!ok) return;

    // ---- time to first screen
    for (int rep = 0; rep < 3; rep++) {
        uint32_t cb0 = card_blocks();
        uint64_t t0 = time_us_64();
        uint32_t sz;
        uint64_t rus;
        int rok = read_whole(fs, name, &sz, &rus);
        uint64_t dus = decode_ram(sz, s_band, first, &ok);
        uint64_t whole_us = time_us_64() - t0;
        uint32_t whole_cb = card_blocks() - cb0;
        long c_whole = (rok && ok) ? cmp_band(0, first) : -1;

        cb0 = card_blocks();
        t0 = time_us_64();
        if (open_session(fs, name, JSTREAM_CP_INTERVAL_DEFAULT, CP_CAP)) return;
        uint64_t open_us = time_us_64() - t0;
        uint32_t open_bytes = s_v.js.st.bytes_read;
        int r = jsf_render(&s_v, 0, first, s_band);
        uint64_t str_us = time_us_64() - t0;
        uint32_t str_cb = card_blocks() - cb0;
        long c_str = r == JSTREAM_OK ? cmp_band(0, first) : -1;
        const jstream_stats_t *st = &s_v.js.st;
        printf("jstr %s: first screen rep %d: whole-file %.2f ms (read %.2f + decode %.2f; %lu KB read, card %lu KB) %s | "
               "streamed %.2f ms (f_open+header %.2f, render %.2f; %lu KB read in %lu refills, %lu KB of it at open, "
               "card %lu KB) %s -> %+.1f%%\n",
               name, rep, whole_us / 1000.0, rus / 1000.0, dus / 1000.0, (unsigned long)(sz / 1024),
               (unsigned long)(whole_cb / 2), cmp_str(c_whole), str_us / 1000.0, open_us / 1000.0,
               (str_us - open_us) / 1000.0, (unsigned long)(st->bytes_read / 1024), (unsigned long)st->refills,
               (unsigned long)(open_bytes / 1024), (unsigned long)(str_cb / 2), cmp_str(c_str),
               100.0 * ((double)str_us - whole_us) / whole_us);
        if (rep == 2) {
            char lat[160];
            static jstream_stats_t zero;
            lat_summary(&zero, st, lat, sizeof lat);
            printf("jstr %s: first screen refills: %s; mean %.0f B/refill; MCU rows: mean %.0f us, slowest %.0f us "
                   "(%lu refill(s) in it) -> worst stall %.0f us over the mean\n",
                   name, lat, st->refills ? (double)st->bytes_read / st->refills : 0.0,
                   st->rows_decoded ? (str_us - open_us) / (double)st->rows_decoded : 0.0, st->row_cyc_max / s_mhz,
                   (unsigned long)st->row_max_refills,
                   st->row_cyc_max / s_mhz - (st->rows_decoded ? (str_us - open_us) / (double)st->rows_decoded : 0.0));
        }
        jsf_close(&s_v);
    }

    // ---- linear: whole image in screen bands, checkpoints every 8 rows
    if (open_session(fs, name, JSTREAM_CP_INTERVAL_DEFAULT, CP_CAP)) return;
    {
        snap();
        uint32_t cb0 = card_blocks();
        uint64_t t0 = time_us_64();
        long bad = 0;
        int bands = 0, fails = 0;
        uint64_t cmp_us = 0;
        for (int top = 0; top < s_h; top += B_BAND_ROWS) {
            if (jsf_render(&s_v, top, B_BAND_ROWS, s_band)) fails++;
            int n = s_h - top < B_BAND_ROWS ? s_h - top : B_BAND_ROWS;
            uint64_t c0 = time_us_64();
            long c = cmp_band(top, n);
            cmp_us += time_us_64() - c0;
            if (c > 0) bad += c;
            bands++;
        }
        uint64_t us = time_us_64() - t0 - cmp_us;
        const jstream_stats_t *a = &s_s0, *b = &s_v.js.st;
        char lat[160];
        lat_summary(a, b, lat, sizeof lat);
        printf("jstr %s: linear %d bands: %.2f ms (vs whole-file read + RAM decode %.2f ms), %lu MCU rows, %lu checkpoints saved (%.1f us each, "
               "%lu KB PSRAM), read %lu KB of %lu (card %lu KB); %s; worst MCU row %.0f us -> %s\n",
               name, bands, us / 1000.0, (read_us + full_us) / 1000.0, (unsigned long)(b->rows_decoded - a->rows_decoded),
               (unsigned long)(b->cp_saved - a->cp_saved),
               b->cp_saved > a->cp_saved ? (b->cp_save_cyc - a->cp_save_cyc) / s_mhz / (b->cp_saved - a->cp_saved) : 0.0,
               (unsigned long)((b->cp_saved * sizeof(JPEGCHECKPOINT)) / 1024),
               (unsigned long)((b->bytes_read - a->bytes_read) / 1024), (unsigned long)(size / 1024),
               (unsigned long)((card_blocks() - cb0) / 2), lat, b->row_cyc_max / s_mhz,
               fails ? "render FAILED" : bad ? "MISMATCH" : s_ref_rows < s_h ? "pixel-identical (compared rows)" : "pixel-identical");
    }

    // ---- seeks on the same session (all checkpoints exist now)
    {
        int H = s_h, S = first;
        int last = H - S;
        bench_render(name, "seek back to middle", (last / 2), S);
        bench_render(name, "seek back to top", 0, S);
        bench_render(name, "seek fwd to 3/4", (last * 3) / 4, S);
        bench_render(name, "seek back 300 px", (last * 3) / 4 - 300, S);
        bench_render(name, "seek fwd 300 px", (last * 3) / 4, S);
        int end = (last * 3) / 4 + S;
        for (int k = 0; k < 3 && end < H; k++) {
            bench_render(name, "scroll: next 128 px", end, 128);
            end += 128;
        }
        bench_render(name, "seek to bottom", last, S);
        s_lcg = 12345;
        for (int k = 0; k < 4; k++) bench_render(name, "random screen", (int)(lcg() % (uint32_t)(last + 1)), S);
    }
    jsf_close(&s_v);
    if (open_session(fs, name, JSTREAM_CP_INTERVAL_DEFAULT, CP_CAP)) return;
    bench_render(name, "fresh: jump to bottom", s_h - first, first);
    bench_render(name, "fresh: then to top", 0, first);
    jsf_close(&s_v);

    // ---- checkpoint interval sweep
    static const int ivals[] = { 0, 1, 2, 4, 8, 16, 32 }; // 0: no checkpoints
    uint64_t base_lin = 0;
    for (unsigned i = 0; i < sizeof ivals / sizeof ivals[0]; i++) {
        int I = ivals[i] ? ivals[i] : 8;
        if (open_session(fs, name, I, ivals[i] ? CP_CAP : 0)) return;
        uint64_t t0 = time_us_64();
        for (int top = 0; top < s_h; top += B_BAND_ROWS) jsf_render(&s_v, top, B_BAND_ROWS, s_band);
        uint64_t lin = time_us_64() - t0;
        if (i == 0) base_lin = lin;
        uint32_t cps = s_v.js.st.cp_saved;
        uint32_t cp_cyc = s_v.js.st.cp_save_cyc;
        // seeks: 1 MCU row and a screenful at the same random positions
        uint64_t row_sum = 0, row_max = 0, scr_sum = 0, scr_max = 0;
        uint32_t disc0 = s_v.js.st.rows_discarded;
        long bad = 0;
        const int NS = 8;
        s_lcg = 777;
        for (int k = 0; k < NS; k++) {
            int top = (int)(lcg() % (uint32_t)(s_h - first + 1));
            top -= top % s_mh;
            t0 = time_us_64();
            jsf_render(&s_v, top + s_mh, s_mh, s_band); // 1 MCU row (going back: after the screen below)
            uint64_t a = time_us_64() - t0;
            t0 = time_us_64();
            jsf_render(&s_v, top, first, s_band);
            uint64_t b = time_us_64() - t0;
            long c = cmp_band(top, first);
            if (c > 0) bad += c;
            row_sum += a; scr_sum += b;
            if (a > row_max) row_max = a;
            if (b > scr_max) scr_max = b;
        }
        char lbl[8];
        if (ivals[i]) snprintf(lbl, sizeof lbl, "%d", I); else snprintf(lbl, sizeof lbl, "none");
        printf("jstr %s: interval %-4s %3lu checkpoints %4lu KB, save %.1f us each; linear %.2f ms (%+.2f%% vs none); "
               "seek 1 MCU row avg %.2f / max %.2f ms, screen avg %.2f / max %.2f ms, %.1f rows discarded per seek -> %s\n",
               name, lbl,
               (unsigned long)cps, (unsigned long)(cps * sizeof(JPEGCHECKPOINT) / 1024),
               cps ? cp_cyc / s_mhz / cps : 0.0, lin / 1000.0, 100.0 * ((double)lin - base_lin) / base_lin,
               row_sum / 1000.0 / NS, row_max / 1000.0, scr_sum / 1000.0 / NS, scr_max / 1000.0,
               (double)(s_v.js.st.rows_discarded - disc0) / (2 * NS), bad ? "MISMATCH" : "pixel-identical");
        jsf_close(&s_v);
    }
}
