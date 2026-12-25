// jpeg_profile.c -- JPEG decode profiling driver (diagnostic only; called
// from main.c when RUN_JPEG_PROFILE is set, otherwise dropped by the linker).
//
// For one image already loaded into memory, decodes it in three output modes
// (strip rows copied into the PSRAM frame as the viewer does, discarded, or
// copied into an SRAM strip buffer), each with the uninstrumented production
// decoder (baseline) and the instrumented JPEGP_* copy, and prints per-stage
// cycle counts, cycles/pixel, MCU/block counts, probe overhead, and a check
// that decoding stopped at the clipping boundary with full coverage above it.
//
// Variant sweep (JPROF_VARIANTS): baseline + instrumented timing of each
// alternative 4:2:0 colour converter and the SIMD IDCT output stage
// (jpeg_variant.h, jpeg_color_m33.h), then the fastest combination, all
// through the production DMA strip output; each is compared per channel
// against the original JPEGDEC code (variant copy, JV_C_REF/JV_I_REF), as
// is the production decoder (jpeg_decode.c, JPEG_FAST_PATH).
//
// Timing uses the Cortex-M33 DWT cycle counter (1 cycle resolution, a single
// load per read) rather than time_us_64(), which is too coarse for per-block
// stages lasting well under a microsecond.
#define __LINUX__

#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/structs/m33.h"
#include "hardware/regs/addressmap.h"

#include "jpegdec/JPEGDEC.h"
#include "jpeg_prof.h"
#include "jpeg_strip_dma.h"
#include "jpeg_variant.h"
#include "jpeg_det.h"

// 1: also sweep output modes (PSRAM CPU copy / DMA / discarded / SRAM) with
// the reference decoder, as in the DMA strip evaluation. Off to keep boot short.
#define JPROF_OUTPUT_MODES 0
// 1: colour/IDCT variant sweep.
#define JPROF_VARIANTS 0
// 1: entropy decoder / IDCT / input refill detail profile (jpeg_det.h).
#define JPROF_DETAIL 0
// 1: entropy-decoder / input option sweep (fused AC lookup, word filter,
// STRD zero-fill, SRAM zigzag), uninstrumented, against production.
#define JPROF_ENTROPY 1
// 1: resumable decoding on the production decoder: one MCU row per call,
// checkpoints at every row boundary, restores, all compared with the
// single-pass frame.
#define JPROF_RESUME 1

jv_sel_t g_jv;  // variant selection read by the JPEGP_* and JPEGV_* copies

// The instrumented copy's renamed API (jpeg_prof_decoder.c).
int  JPEGP_openRAM(JPEGIMAGE *pJPEG, uint8_t *pData, int iDataSize, JPEG_DRAW_CALLBACK *pfnDraw);
int  JPEGP_decode(JPEGIMAGE *pJPEG, int x, int y, int iOptions);
void JPEGP_close(JPEGIMAGE *pJPEG);
uint32_t jpegp_bench_pixel2le(uint16_t *dst, int pairs);
// The uninstrumented variant copy (jpeg_var_decoder.c).
int  JPEGV_openRAM(JPEGIMAGE *pJPEG, uint8_t *pData, int iDataSize, JPEG_DRAW_CALLBACK *pfnDraw);
int  JPEGV_decode(JPEGIMAGE *pJPEG, int x, int y, int iOptions);
void JPEGV_close(JPEGIMAGE *pJPEG);

#define CYC() (m33_hw->dwt_cyccnt)
#define REPS 3

enum { OUT_PSRAM, OUT_DMA, OUT_DISCARD, OUT_SRAM, OUT_NMODES };
static const char *const k_mode_name[OUT_NMODES] = {
    "PSRAM CPU copy", "PSRAM DMA strips", "discarded", "SRAM strip"
};

static JPEGIMAGE s_img;
static uint16_t s_strip[16 * 480] __attribute__((aligned(8)));  // one 16-row MCU strip, 480 wide max; benchmark scratch

static struct {
    int mode;
    bool probe;           // time the copy inside the callback (instrumented runs only)
    uint16_t *frame;
    int frame_w, clip_h, img_w;
    // clipping/coverage check
    int calls, calls_past_clip, max_bottom;
    uint32_t px_delivered;
} s_cb;

static int prof_draw_cb(JPEGDRAW *d) {
    s_cb.calls++;
    if (d->y >= s_cb.clip_h) s_cb.calls_past_clip++;
    int rows = d->iHeight;
    if (d->y + rows > s_cb.clip_h) rows = s_cb.clip_h - d->y;
    if (rows < 0) rows = 0;
    if (d->y + d->iHeight > s_cb.max_bottom) s_cb.max_bottom = d->y + d->iHeight;
    s_cb.px_delivered += (uint32_t)rows * (uint32_t)d->iWidthUsed;

    if (s_cb.mode == OUT_DMA)
        return strip_out_put(d->pPixels, d->iWidth, d->x, d->y, d->iWidthUsed, d->iHeight);

    // OUT_PSRAM is the corrected original callback: CPU copy through the
    // cached alias, packed at the image width like the DMA path.
    if (s_cb.mode != OUT_DISCARD) {
        uint32_t t0 = s_cb.probe ? CYC() : 0;
        for (int r = 0; r < rows; r++) {
            uint16_t *dst = (s_cb.mode == OUT_PSRAM)
                ? &s_cb.frame[(d->y + r) * s_cb.img_w + d->x]
                : &s_strip[r * s_cb.img_w + d->x];
            memcpy(dst, &d->pPixels[r * d->iWidth], d->iWidthUsed * sizeof(uint16_t));
        }
        if (s_cb.probe) {
            int slot = (s_cb.mode == OUT_PSRAM) ? JP_PSRAMW : JP_SRAMW;
            g_jprof.cyc[slot] += CYC() - t0;
            g_jprof.n[slot]++;
        }
    }
    // same stop rule as draw_cb_to_buf: only after the strip ending the clip row
    bool row_done = d->x + d->iWidthUsed >= s_cb.img_w;
    return !(row_done && d->y + d->iHeight >= s_cb.clip_h);
}

static strip_out_stats_t s_dma_st;

static void cb_reset(int mode, bool probe) {
    int frame_w = s_cb.frame_w, clip_h = s_cb.clip_h, img_w = s_cb.img_w;
    uint16_t *frame = s_cb.frame;
    memset(&s_cb, 0, sizeof s_cb);
    s_cb.mode = mode;
    s_cb.probe = probe;
    s_cb.frame = frame;
    s_cb.frame_w = frame_w;
    s_cb.clip_h = clip_h;
    s_cb.img_w = img_w;
}

static uint32_t decode_baseline(const uint8_t *data, int size, int mode) {
    cb_reset(mode, false);
    if (!JPEG_openRAM(&s_img, (uint8_t *)data, size, prof_draw_cb)) return 0;
    uint32_t t0 = CYC();
    if (mode == OUT_DMA) strip_out_begin(s_cb.frame, s_cb.img_w, s_cb.clip_h);
    int ok = JPEG_decode(&s_img, 0, 0, 0);
    if (mode == OUT_DMA) strip_out_finish(&s_dma_st);
    uint32_t cyc = CYC() - t0;
    JPEG_close(&s_img);
    return ok ? cyc : 0;
}

static uint32_t decode_instrumented(const uint8_t *data, int size, int mode) {
    cb_reset(mode, true);
    memset(&g_jprof, 0, sizeof g_jprof);
    if (!JPEGP_openRAM(&s_img, (uint8_t *)data, size, prof_draw_cb)) return 0;
    uint32_t t0 = CYC();
    if (mode == OUT_DMA) strip_out_begin(s_cb.frame, s_cb.img_w, s_cb.clip_h);
    int ok = JPEGP_decode(&s_img, 0, 0, 0);
    if (mode == OUT_DMA) strip_out_finish(&s_dma_st);
    uint32_t cyc = CYC() - t0;
    JPEGP_close(&s_img);
    return ok ? cyc : 0;
}

// DMA-strip decode with the variant copy, uninstrumented (prof=false) or
// instrumented (prof=true, fills g_jprof). Variant chosen by g_jv.
static uint32_t decode_variant(const uint8_t *data, int size, bool prof) {
    cb_reset(OUT_DMA, false);
    if (prof) memset(&g_jprof, 0, sizeof g_jprof);
    int (*open_fn)(JPEGIMAGE *, uint8_t *, int, JPEG_DRAW_CALLBACK *) = prof ? JPEGP_openRAM : JPEGV_openRAM;
    int (*dec_fn)(JPEGIMAGE *, int, int, int) = prof ? JPEGP_decode : JPEGV_decode;
    void (*close_fn)(JPEGIMAGE *) = prof ? JPEGP_close : JPEGV_close;
    if (!open_fn(&s_img, (uint8_t *)data, size, prof_draw_cb)) return 0;
    uint32_t t0 = CYC();
    strip_out_begin(s_cb.frame, s_cb.img_w, s_cb.clip_h);
    int ok = dec_fn(&s_img, 0, 0, 0);
    strip_out_finish(&s_dma_st);
    uint32_t cyc = CYC() - t0;
    close_fn(&s_img);
    return ok ? cyc : 0;
}

// Cost of one probe as placed in the decoder: two counter reads plus the
// 64-bit accumulate and count increment, measured against an identical loop
// without the probe.
static jprof_t s_calib_sink;
static uint32_t __noinline __not_in_flash("jpeg") calib_probe_cycles(void) {
    const int n = 4096;
    volatile int k = 0;
    uint32_t t0 = CYC();
    for (int i = 0; i < n; i++) k++;
    uint32_t empty = CYC() - t0;
    t0 = CYC();
    for (int i = 0; i < n; i++) {
        uint32_t a = CYC();
        k++;
        s_calib_sink.cyc[0] += CYC() - a;
        s_calib_sink.n[0]++;
    }
    uint32_t probed = CYC() - t0;
    return (probed - empty + n / 2) / n;
}

extern char end, __HeapLimit;

static void print_sram(void) {
    printf("jprof: SRAM main bank %lu KB, static .data/.bss %lu KB (includes SRAM-resident code), free above .bss %lu KB\n",
           (unsigned long)(((uint32_t)&__HeapLimit - SRAM_BASE) / 1024),
           (unsigned long)(((uint32_t)&end - SRAM_BASE) / 1024),
           (unsigned long)(((uint32_t)&__HeapLimit - (uint32_t)&end) / 1024));
}

// Decodes once with the CPU-copy reference into frame A and once with the
// DMA strips into frame B (1 MB further on), after dirtying B through the
// cached alias so that any missing cache maintenance shows up as stale or
// overwritten pixels. B is compared against A both through the cached alias
// (what LVGL reads) and through the uncached alias (what PSRAM holds).
#define VERIFY_B_OFFSET (1024 * 1024)

static void compare_frames(const char *name, const char *what, const uint16_t *a,
                           const volatile uint16_t *b, int w, int clip_h) {
    uint32_t n = (uint32_t)w * (uint32_t)clip_h, bad = 0, first = 0;
    for (uint32_t i = 0; i < n; i++) {
        if (a[i] != b[i]) {
            if (!bad) first = i;
            bad++;
        }
    }
    if (!bad) {
        printf("jprof %s: verify %s: pixel-identical (%lu px)\n", name, what, (unsigned long)n);
    } else {
        printf("jprof %s: verify %s: %lu of %lu px DIFFER, first at (%lu,%lu): ref 0x%04x got 0x%04x\n",
               name, what, (unsigned long)bad, (unsigned long)n, (unsigned long)(first % w),
               (unsigned long)(first / w), a[first], b[first]);
    }
}

static void verify_dma_identical(const char *name, const uint8_t *data, int size,
                                 uint16_t *frame_a, int w, int clip_h) {
    uint16_t *frame_b = (uint16_t *)((uint8_t *)frame_a + VERIFY_B_OFFSET);
    size_t bytes = (size_t)w * (size_t)clip_h * 2;

    s_cb.frame = frame_a;
    if (!decode_baseline(data, size, OUT_PSRAM)) { printf("jprof %s: verify: reference decode failed\n", name); return; }
    memset(frame_b, 0xA5, bytes);
    s_cb.frame = frame_b;
    uint32_t ok = decode_baseline(data, size, OUT_DMA);
    s_cb.frame = frame_a;
    if (!ok) { printf("jprof %s: verify: DMA decode failed\n", name); return; }

    const volatile uint16_t *b_uncached =
        (const volatile uint16_t *)((uintptr_t)frame_b - XIP_BASE + XIP_NOCACHE_NOALLOC_BASE);
    compare_frames(name, "DMA vs CPU copy (cached read)", frame_a, frame_b, w, clip_h);
    compare_frames(name, "DMA vs CPU copy (uncached read)", frame_a, b_uncached, w, clip_h);
}

#if JPROF_VARIANTS
// Per-channel difference of two RGB565 frames (R/B in 5-bit, G in 6-bit units).
typedef struct { uint32_t npx, max[3]; uint64_t sum[3]; } chdiff_t;

static void diff565(const uint16_t *a, const uint16_t *b, uint32_t n, chdiff_t *d) {
    memset(d, 0, sizeof *d);
    for (uint32_t i = 0; i < n; i++) {
        uint32_t x = a[i], y = b[i];
        if (x == y) continue;
        d->npx++;
        int dc[3] = { (int)(x >> 11) - (int)(y >> 11),
                      (int)((x >> 5) & 63) - (int)((y >> 5) & 63),
                      (int)(x & 31) - (int)(y & 31) };
        for (int c = 0; c < 3; c++) {
            uint32_t v = (uint32_t)(dc[c] < 0 ? -dc[c] : dc[c]);
            d->sum[c] += v;
            if (v > d->max[c]) d->max[c] = v;
        }
    }
}

static const struct { uint8_t c, i; const char *label; } k_cfg[] = {
    { JV_C_REF,           JV_I_REF,  "reference (via dispatch)  " },
    { JV_C_INLINE,        JV_I_REF,  "forced-inline Pixel2LE    " },
    { JV_C_SIMD_PAIR,     JV_I_REF,  "SIMD pair, called         " },
    { JV_C_SIMD_PAIR_INL, JV_I_REF,  "SIMD pair, inlined        " },
    { JV_C_2X2_TBL,       JV_I_REF,  "2x2 chroma reuse, tables  " },
    { JV_C_2X2_SIMD,      JV_I_REF,  "2x2 chroma reuse, SIMD    " },
    { JV_C_REF,           JV_I_SIMD, "SIMD IDCT output stage    " },
};
#define CFG_REF       0
#define CFG_IDCT_SIMD 6
#define CFG_NCOLOUR   6

typedef struct {
    uint32_t base, inst;
    uint64_t cyc[JP_NSLOTS];
    strip_out_stats_t dma;
    chdiff_t d;
    bool ok, covered;
} vres_t;

// Times one configuration (REPS baseline + REPS instrumented, minimum kept),
// decoding into frame_b, then decodes once more into a dirtied frame_b and
// compares it against the reference frame_a.
static void run_cfg(vres_t *r, const uint8_t *data, int size, uint16_t *frame_a,
                    uint16_t *frame_b, int w, int clip_h, uint8_t c, uint8_t i) {
    uint32_t px = (uint32_t)w * (uint32_t)clip_h;
    memset(r, 0, sizeof *r);
    g_jv.color = c;
    g_jv.idct = i;
    r->base = r->inst = UINT32_MAX;
    s_cb.frame = frame_b;
    for (int k = 0; k < REPS; k++) {
        uint32_t cy = decode_variant(data, size, false);
        if (cy && cy < r->base) { r->base = cy; r->dma = s_dma_st; }
        cy = decode_variant(data, size, true);
        if (cy && cy < r->inst) { r->inst = cy; memcpy(r->cyc, g_jprof.cyc, sizeof r->cyc); }
    }
    memset(frame_b, 0xA5, (size_t)px * 2);
    uint32_t ok = decode_variant(data, size, false);
    s_cb.frame = frame_a;
    r->ok = ok && r->base != UINT32_MAX && r->inst != UINT32_MAX;
    r->covered = s_dma_st.px_written == px && s_dma_st.max_bottom == clip_h;
    if (r->ok) diff565(frame_a, frame_b, px, &r->d);
    g_jv.color = JV_C_REF;
    g_jv.idct = JV_I_REF;
}

static void print_cfg(const char *name, const char *label, const vres_t *r, uint32_t ref_base,
                      uint32_t px, double mhz) {
    if (!r->ok) { printf("jvar %s | %s | decode FAILED\n", name, label); return; }
    printf("jvar %s | %s | %6.0f us %6.1f cyc/px %+5.1f%% | colour %5.2f  IDCT %5.2f  huff %5.2f  refill %4.2f  cb %4.2f cyc/px | ",
           name, label, r->base / mhz, (double)r->base / px, 100.0 * ((double)r->base - ref_base) / ref_base,
           (double)r->cyc[JP_COLOR] / px, (double)r->cyc[JP_IDCT] / px, (double)r->cyc[JP_HUFF] / px,
           (double)r->cyc[JP_INPUT] / px, (double)r->cyc[JP_DRAW] / px);
    if (!r->covered) printf("coverage INCOMPLETE | ");
    if (r->d.npx == 0) {
        printf("pixel-identical\n");
    } else {
        printf("%lu px differ (%.3f%%), max |d| R/G/B %lu/%lu/%lu, avg |d| per px %.4f/%.4f/%.4f\n",
               (unsigned long)r->d.npx, 100.0 * r->d.npx / px,
               (unsigned long)r->d.max[0], (unsigned long)r->d.max[1], (unsigned long)r->d.max[2],
               (double)r->d.sum[0] / px, (double)r->d.sum[1] / px, (double)r->d.sum[2] / px);
    }
}

static void run_variants(const char *name, const uint8_t *data, int size, uint16_t *frame_a,
                         int w, int clip_h, double mhz) {
    uint32_t px = (uint32_t)w * (uint32_t)clip_h;
    uint16_t *frame_b = (uint16_t *)((uint8_t *)frame_a + VERIFY_B_OFFSET);
    static vres_t res[count_of(k_cfg)], comb;

    // Reference frame: the variant copy running the original code paths
    // (JV_C_REF/JV_I_REF), DMA strips into frame_a.
    s_cb.frame = frame_a;
    g_jv.color = JV_C_REF;
    g_jv.idct = JV_I_REF;
    if (!decode_variant(data, size, false)) { printf("jvar %s: reference decode FAILED\n", name); return; }

    // The production decoder (jpeg_decode.c's copy, JPEG_FAST_PATH), timed
    // into frame_b, then checked against the reference.
    uint32_t prod = UINT32_MAX;
    s_cb.frame = frame_b;
    for (int k = 0; k < REPS; k++) {
        uint32_t cy = decode_baseline(data, size, OUT_DMA);
        if (cy && cy < prod) prod = cy;
    }
    memset(frame_b, 0xA5, (size_t)px * 2);
    uint32_t pok = decode_baseline(data, size, OUT_DMA);
    s_cb.frame = frame_a;
    if (prod == UINT32_MAX || !pok) { printf("jvar %s: production decode FAILED\n", name); return; }
    chdiff_t pd;
    diff565(frame_a, frame_b, px, &pd);
    printf("jvar %s | production decoder         | %6.0f us %6.1f cyc/px | %s\n",
           name, prod / mhz, (double)prod / px,
           pd.npx == 0 ? "pixel-identical to original code" : "DIFFERS from original code");
    if (pd.npx)
        printf("jvar %s: production: %lu px differ, max |d| R/G/B %lu/%lu/%lu\n", name, (unsigned long)pd.npx,
               (unsigned long)pd.max[0], (unsigned long)pd.max[1], (unsigned long)pd.max[2]);

    for (size_t k = 0; k < count_of(k_cfg); k++) {
        run_cfg(&res[k], data, size, frame_a, frame_b, w, clip_h, k_cfg[k].c, k_cfg[k].i);
        print_cfg(name, k_cfg[k].label, &res[k], res[CFG_REF].base, px, mhz);
    }

    // Fastest pixel-identical colour converter, plus the SIMD IDCT if it
    // was faster and pixel-identical on its own.
    int best = CFG_REF;
    for (int k = 1; k < CFG_NCOLOUR; k++)
        if (res[k].ok && res[k].d.npx == 0 && res[k].base < res[best].base) best = k;
    const vres_t *is = &res[CFG_IDCT_SIMD];
    bool idct = is->ok && is->d.npx == 0 && is->base < res[CFG_REF].base;
    char label[64];
    snprintf(label, sizeof label, "COMBINED: %.*s%s", 12, k_cfg[best].label, idct ? " + SIMD IDCT" : "");
    while (strlen(label) < 26) strcat(label, " ");
    run_cfg(&comb, data, size, frame_a, frame_b, w, clip_h, k_cfg[best].c, idct ? JV_I_SIMD : JV_I_REF);
    print_cfg(name, label, &comb, res[CFG_REF].base, px, mhz);

    const vres_t *r0 = &res[CFG_REF];
    printf("jvar %s: colour stage %.2f -> %.2f cyc/px (target < 20: %s); original %.0f us (%.1f cyc/px) -> "
           "combined %.0f us (%.1f cyc/px, %.1f%% faster); production build %.0f us (%.1f cyc/px, %+.2f cyc/px vs combined)\n",
           name, (double)r0->cyc[JP_COLOR] / px, (double)comb.cyc[JP_COLOR] / px,
           (double)comb.cyc[JP_COLOR] / px < 20.0 ? "met" : "NOT met",
           r0->base / mhz, (double)r0->base / px, comb.base / mhz, (double)comb.base / px,
           100.0 * ((double)r0->base - comb.base) / r0->base,
           prod / mhz, (double)prod / px, ((double)prod - comb.base) / px);
}
#endif // JPROF_VARIANTS

#if JPROF_DETAIL
// ---------------------------------------------------------------------------
// Detail profile of entropy decoding, IDCT and input refill (jpeg_det.h).
int  JPEGC_openRAM(JPEGIMAGE *pJPEG, uint8_t *pData, int iDataSize, JPEG_DRAW_CALLBACK *pfnDraw);
int  JPEGC_decode(JPEGIMAGE *pJPEG, int x, int y, int iOptions);
void JPEGC_close(JPEGIMAGE *pJPEG);
uint32_t jpegv_replay_idct(JPEGIMAGE *p, jdet_blk_t *blk, int n, int kind);
int jpegp_filter(uint8_t *src, uint8_t *dst, int len, uint8_t *bFF);
int jpegv_filter_sram(uint8_t *src, uint8_t *dst, int len, uint8_t *bFF);
int jpegv_filter_fast(uint8_t *src, uint8_t *dst, int len, uint8_t *bFF);

#define JD_REPLAY_BATCH 64   // 64 x 132 B = 8.4 KB of s_strip

// 128-byte zero fill: newlib memset (flash, reached through a veneer, as
// JPEGDecodeMCU calls it) vs 16 STRDs inline, both called from SRAM code.
static void __not_in_flash("jpeg") __noinline zero128_strd(void *p) {
    __asm__ volatile(
        "movs r2, #0\n\tmovs r3, #0\n\t"
        "strd r2, r3, [%0, #0]\n\tstrd r2, r3, [%0, #8]\n\tstrd r2, r3, [%0, #16]\n\tstrd r2, r3, [%0, #24]\n\t"
        "strd r2, r3, [%0, #32]\n\tstrd r2, r3, [%0, #40]\n\tstrd r2, r3, [%0, #48]\n\tstrd r2, r3, [%0, #56]\n\t"
        "strd r2, r3, [%0, #64]\n\tstrd r2, r3, [%0, #72]\n\tstrd r2, r3, [%0, #80]\n\tstrd r2, r3, [%0, #88]\n\t"
        "strd r2, r3, [%0, #96]\n\tstrd r2, r3, [%0, #104]\n\tstrd r2, r3, [%0, #112]\n\tstrd r2, r3, [%0, #120]"
        :: "r"(p) : "r2", "r3", "memory");
}

static void __not_in_flash("jpeg") __noinline bench_zero(void *blk, int n, uint32_t *t_memset, uint32_t *t_strd) {
    uint32_t t0 = CYC();
    for (int i = 0; i < n; i++) { memset(blk, 0, 128); __asm__ volatile("" ::: "memory"); }
    *t_memset = CYC() - t0;
    t0 = CYC();
    for (int i = 0; i < n; i++) { zero128_strd(blk); __asm__ volatile("" ::: "memory"); }
    *t_strd = CYC() - t0;
}

static double pct(uint32_t a, uint32_t b) { return b ? 100.0 * a / b : 0.0; }

static void run_detail(const char *name, const uint8_t *data, int size, uint16_t *frame_a,
                       int w, int clip_h, double mhz) {
    uint32_t px = (uint32_t)w * (uint32_t)clip_h;
    uint8_t *frame_b = (uint8_t *)frame_a + VERIFY_B_OFFSET;

    // Production configuration in the instrumented copies.
    g_jv.color = JV_C_2X2_SIMD;
    g_jv.idct = JV_I_SIMD;

    // 1. Production baseline (uninstrumented), DMA strips.
    s_cb.frame = frame_a;
    uint32_t prod = UINT32_MAX;
    for (int k = 0; k < REPS; k++) {
        uint32_t cy = decode_baseline(data, size, OUT_DMA);
        if (cy && cy < prod) prod = cy;
    }

    // 2. Lap timing (JPEGP_*), DMA strips, best of REPS.
    uint32_t lapped = UINT32_MAX;
    jdet_lap_t laps = { 0 };
    jprof_t stages = { 0 };
    for (int k = 0; k < REPS; k++) {
        memset(&g_jdl, 0, sizeof g_jdl);
        uint32_t cy = decode_variant(data, size, true);
        if (cy && cy < lapped) { lapped = cy; laps = g_jdl; stages = g_jprof; }
    }

    // 3. Event counts + IDCT input capture (JPEGC_*), output discarded; the
    //    capture goes to the second PSRAM frame area.
    memset(&g_jdc, 0, sizeof g_jdc);
    g_jdc.cap = (jdet_blk_t *)frame_b;
    g_jdc.cap_max = VERIFY_B_OFFSET / sizeof(jdet_blk_t);
    cb_reset(OUT_DISCARD, false);
    int cok = JPEGC_openRAM(&s_img, (uint8_t *)data, size, prof_draw_cb) && JPEGC_decode(&s_img, 0, 0, 0);
    JPEGC_close(&s_img);  // keeps sQuantTable for the replay
    jdet_cnt_t cnt = g_jdc;
    g_jdc.cap = NULL;
    s_cb.frame = frame_a;
    if (prod == UINT32_MAX || lapped == UINT32_MAX || !cok) {
        printf("jdet %s: decode FAILED (prod %d lapped %d count %d)\n", name,
               prod != UINT32_MAX, lapped != UINT32_MAX, cok);
        g_jv.color = JV_C_REF; g_jv.idct = JV_I_REF;
        return;
    }

    // 4. IDCT replay over every captured block, from SRAM.
    uint64_t rt[JR_N] = { 0 };
    jdet_blk_t *batch = (jdet_blk_t *)s_strip;
    uint32_t nrep = cnt.cap_n;
    for (uint32_t b = 0; b < nrep; b += JD_REPLAY_BATCH) {
        int n = (int)(nrep - b < JD_REPLAY_BATCH ? nrep - b : JD_REPLAY_BATCH);
        size_t bytes = (size_t)n * sizeof(jdet_blk_t);
        const jdet_blk_t *src = &cnt.cap[b];
        memcpy(batch, src, bytes); rt[JR_FULL] += jpegv_replay_idct(&s_img, batch, n, JR_FULL);
        memcpy(batch, src, bytes); rt[JR_P1] += jpegv_replay_idct(&s_img, batch, n, JR_P1);
                                   rt[JR_P2] += jpegv_replay_idct(&s_img, batch, n, JR_P2);
        memcpy(batch, src, bytes); rt[JR_P1_NODQ] += jpegv_replay_idct(&s_img, batch, n, JR_P1_NODQ);
                                   rt[JR_EMPTY] += jpegv_replay_idct(&s_img, batch, n, JR_EMPTY);
    }

    // 5. JPEGFilter: original from flash (production), original from SRAM,
    //    word-at-a-time UADD8/SEL from SRAM; whole file, decoder-sized chunks,
    //    in place, outputs compared chunk by chunk.
    uint8_t *fb[3] = { (uint8_t *)s_strip, (uint8_t *)s_strip + 2048, (uint8_t *)s_strip + 4096 };
    int (*const ff[3])(uint8_t *, uint8_t *, int, uint8_t *) = { jpegp_filter, jpegv_filter_sram, jpegv_filter_fast };
    uint8_t bff[3] = { 0 };
    uint64_t ft[3] = { 0 };
    uint32_t fout = 0, fmismatch = 0;
    for (int off = 0; off < size; off += 1536) {
        int len = size - off < 1536 ? size - off : 1536;
        int outl[3];
        for (int k = 0; k < 3; k++) {
            memcpy(fb[k], data + off, (size_t)len);
            uint32_t t0 = CYC();
            outl[k] = ff[k](fb[k], fb[k], len, &bff[k]);
            ft[k] += CYC() - t0;
        }
        fout += (uint32_t)outl[0];
        for (int k = 1; k < 3; k++)
            if (outl[k] != outl[0] || bff[k] != bff[0] || memcmp(fb[k], fb[0], (size_t)outl[0])) fmismatch++;
    }

    // 6. Zero fill.
    uint32_t tz_memset, tz_strd;
    bench_zero(s_strip, 1024, &tz_memset, &tz_strd);

    g_jv.color = JV_C_REF;
    g_jv.idct = JV_I_REF;

    // ---- report ----
    const uint32_t *c = cnt.c;
    uint32_t blocks = c[JD_BLOCKS], syms = c[JD_AC_SYMS], coefs_sym = syms - c[JD_AC_EOB] - c[JD_AC_ZRL];
    uint32_t idctb = c[JD_IDCT_BLOCKS];
    uint32_t reloads = c[JD_RELOAD_ENTRY] + c[JD_RELOAD_DC] + c[JD_RELOAD_AC_TOP] + c[JD_RELOAD_AC_BOT];
    uint64_t huff_lap = (uint64_t)laps.cyc[JD_T_SETUP] + laps.cyc[JD_T_DC] + laps.cyc[JD_T_AC];
    uint64_t idct_lap = (uint64_t)laps.cyc[JD_T_IDCT1] + laps.cyc[JD_T_IDCT2];

    printf("\njdet %s: production %.0f us = %.1f cyc/px; lap-instrumented copy %.0f us (%+.1f%%); "
           "stages (lapped run) huffman %.2f, IDCT %.2f, colour %.2f, refill %.2f cyc/px\n",
           name, prod / mhz, (double)prod / px, lapped / mhz, 100.0 * ((double)lapped - prod) / prod,
           (double)stages.cyc[JP_HUFF] / px, (double)stages.cyc[JP_IDCT] / px,
           (double)stages.cyc[JP_COLOR] / px, (double)stages.cyc[JP_INPUT] / px);

    printf("jdet %s: entropy data %.1f KB = %.2f bits/px, %.1f bits/block; %lu blocks (%lu IDCT, %lu DC-only = %.1f%%)\n",
           name, cnt.bits / 8192.0, (double)cnt.bits / px, (double)cnt.bits / blocks, (unsigned long)blocks,
           (unsigned long)idctb, (unsigned long)c[JD_BLK_ZEROAC], pct(c[JD_BLK_ZEROAC], blocks));

    printf("jdet %s: huffman time: setup+zero-fill %.2f, DC %.2f, AC %.2f cyc/px | per block %.0f / %.0f / %.0f cyc | "
           "%.1f cyc per AC symbol, %.1f per stored coefficient (lap sum %.2f of %.2f cyc/px stage)\n",
           name, (double)laps.cyc[JD_T_SETUP] / px, (double)laps.cyc[JD_T_DC] / px, (double)laps.cyc[JD_T_AC] / px,
           (double)laps.cyc[JD_T_SETUP] / blocks, (double)laps.cyc[JD_T_DC] / blocks, (double)laps.cyc[JD_T_AC] / blocks,
           (double)laps.cyc[JD_T_AC] / syms, (double)laps.cyc[JD_T_AC] / (c[JD_AC_COEF] ? c[JD_AC_COEF] : 1),
           (double)huff_lap / px, (double)stages.cyc[JP_HUFF] / px);

    printf("jdet %s: DC lookups: short (6-bit) table %.1f%%, long %.1f%%; non-zero diff %.1f%% of blocks, of which "
           "magnitude precomputed in table %.1f%%, extra-bits path %.1f%%\n",
           name, 100.0 - pct(c[JD_DC_LONG], blocks), pct(c[JD_DC_LONG], blocks), pct(c[JD_DC_NONZERO], blocks),
           pct(c[JD_DC_PRECOMP], c[JD_DC_NONZERO]), pct(c[JD_DC_EXTRA], c[JD_DC_NONZERO]));

    printf("jdet %s: AC symbols %lu (%.1f/block): short (10-bit) table hit %.2f%%, long %.2f%%; EOB %lu (%lu blocks ran to "
           "coef 63), ZRL %lu; coefficients stored %lu (%.1f/block)%s\n",
           name, (unsigned long)syms, (double)syms / blocks, 100.0 - pct(c[JD_AC_LONG], syms), pct(c[JD_AC_LONG], syms),
           (unsigned long)c[JD_AC_EOB], (unsigned long)(blocks - c[JD_AC_EOB]), (unsigned long)c[JD_AC_ZRL],
           (unsigned long)c[JD_AC_COEF], (double)c[JD_AC_COEF] / blocks, c[JD_AC_11BIT] ? " [11-bit tables USED]" : "");

    printf("jdet %s: AC code length+magnitude fits <=10/12/14/16 bits: %.1f/%.1f/%.1f/%.1f%% of coefficient symbols "
           "(single-lookup decode candidates)\n", name,
           pct(cnt.fit[0], coefs_sym), pct(cnt.fit[1], coefs_sym), pct(cnt.fit[2], coefs_sym), pct(cnt.fit[3], coefs_sym));

    printf("jdet %s: AC code length %%:", name);
    for (int i = 2; i <= 16; i++) if (cnt.codelen[i]) printf(" %d:%.1f", i, pct(cnt.codelen[i], syms));
    printf(" | SSSS %%:");
    for (int i = 1; i <= 10; i++) printf(" %d:%.1f", i, pct(cnt.ssss[i], coefs_sym));
    printf("\n");

    static const char *const nzl[7] = { "0", "1-2", "3-5", "6-10", "11-20", "21-40", "41+" };
    printf("jdet %s: AC coefficients per block %%:", name);
    for (int i = 0; i < 7; i++) printf(" %s:%.1f", nzl[i], pct(cnt.nz_hist[i], blocks));
    printf(" | occupied columns (blocks with AC) %%:");
    for (int i = 1; i <= 8; i++) printf(" %d:%.1f", i, pct(cnt.cols_hist[i], blocks - c[JD_BLK_ZEROAC]));
    printf("\n");

    printf("jdet %s: bit reservoir reloads %lu = %.2f per AC symbol (entry %lu, DC %lu, AC loop top %lu, bottom %lu); "
           "est. %.2f cyc/px at ~5 cyc each\n",
           name, (unsigned long)reloads, (double)reloads / syms, (unsigned long)c[JD_RELOAD_ENTRY],
           (unsigned long)c[JD_RELOAD_DC], (unsigned long)c[JD_RELOAD_AC_TOP], (unsigned long)c[JD_RELOAD_AC_BOT],
           5.0 * reloads / px);

    uint32_t in_bytes = c[JD_IN_BYTES] ? c[JD_IN_BYTES] : 1;
    printf("jdet %s: input refill %lu calls, %lu bytes: move %.2f, PSRAM read %.2f (%.2f cyc/B), filter %.2f (%.2f cyc/B) cyc/px; "
           "0xFF bytes %lu (stuffed 0xFF00 %lu, markers %lu)\n",
           name, (unsigned long)c[JD_IN_CALLS], (unsigned long)c[JD_IN_BYTES],
           (double)laps.cyc[JD_T_IN_MOVE] / px, (double)laps.cyc[JD_T_IN_READ] / px,
           (double)laps.cyc[JD_T_IN_READ] / in_bytes, (double)laps.cyc[JD_T_IN_FILTER] / px,
           (double)laps.cyc[JD_T_IN_FILTER] / in_bytes, (unsigned long)c[JD_FF_TOTAL],
           (unsigned long)(c[JD_FF_TOTAL] - c[JD_FF_MARKER]), (unsigned long)c[JD_FF_MARKER]);

    printf("jdet %s: filter on whole file (%d B -> %lu B): original/flash %.2f, original/SRAM %.2f, UADD8+SEL word/SRAM %.2f cyc/B; %s\n",
           name, size, (unsigned long)fout, (double)ft[0] / size, (double)ft[1] / size, (double)ft[2] / size,
           fmismatch ? "OUTPUT MISMATCH" : "outputs identical");

    printf("jdet %s: zero fill 128 B: memset via veneer %.1f cyc, 16x STRD inline %.1f cyc (isolated, warm cache); "
           "x %lu blocks = %.2f vs %.2f cyc/px\n",
           name, tz_memset / 1024.0, tz_strd / 1024.0, (unsigned long)blocks,
           tz_memset / 1024.0 * blocks / px, tz_strd / 1024.0 * blocks / px);

    printf("jdet %s: IDCT %lu blocks: pass 1 columns %lu (%.2f/block): half-height %.1f%% (with 2nd odd row %.1f%%), "
           "full %.1f%% [rows 4/6/5/7 non-zero in full: %.1f/%.1f/%.1f/%.1f%%]\n",
           name, (unsigned long)idctb, (unsigned long)c[JD_P1_COLS], (double)c[JD_P1_COLS] / idctb,
           pct(c[JD_P1_HALF], c[JD_P1_COLS]), pct(c[JD_P1_HALF_ODD2], c[JD_P1_COLS]), pct(c[JD_P1_FULL], c[JD_P1_COLS]),
           pct(c[JD_P1_R4], c[JD_P1_FULL]), pct(c[JD_P1_R6], c[JD_P1_FULL]),
           pct(c[JD_P1_R5], c[JD_P1_FULL]), pct(c[JD_P1_R7], c[JD_P1_FULL]));

    uint32_t rows = c[JD_P2_R2] + c[JD_P2_R4] + c[JD_P2_FULL];
    printf("jdet %s: IDCT pass 2 rows %lu: cols 0-1 only %.1f%%, cols 0-3 %.1f%%, full %.1f%%\n",
           name, (unsigned long)rows, pct(c[JD_P2_R2], rows), pct(c[JD_P2_R4], rows), pct(c[JD_P2_FULL], rows));

    double e = (double)rt[JR_EMPTY];
    printf("jdet %s: IDCT in decode (laps): pass 1 %.0f, pass 2 %.0f cyc/block = %.2f + %.2f cyc/px | replay from SRAM "
           "(%lu blocks, call overhead %.0f cyc/block removed): full %.0f, pass 1 %.0f (dequant %.0f), pass 2 %.0f cyc/block\n",
           name, (double)laps.cyc[JD_T_IDCT1] / idctb, (double)laps.cyc[JD_T_IDCT2] / idctb,
           (double)laps.cyc[JD_T_IDCT1] / px, (double)laps.cyc[JD_T_IDCT2] / px,
           (unsigned long)nrep, e / nrep, (rt[JR_FULL] - e) / nrep, (rt[JR_P1] - e) / nrep,
           ((double)rt[JR_P1] - rt[JR_P1_NODQ]) / nrep, (rt[JR_P2] - e) / nrep);
    (void)idct_lap;
}
#endif // JPROF_DETAIL

#if JPROF_ENTROPY
// ---------------------------------------------------------------------------
// Entropy-decoder / input options, each alone and combined, in the
// uninstrumented JPEGV_* copy (production colour + IDCT), DMA strips, best of
// ENT_REPS. Every configuration's frame is compared pixel by pixel against
// the production decoder's frame.
void jpegv_set_entropy(int fused, int strd_zero, int zz_sram, int word_filter);
uint32_t jpegv_time_fused_build(JPEGIMAGE *p, int *n_tables);
#define ENT_REPS 5

static uint32_t count_diff(const uint16_t *a, const uint16_t *b, uint32_t n, uint32_t *first) {
    uint32_t bad = 0;
    for (uint32_t i = 0; i < n; i++)
        if (a[i] != b[i]) { if (!bad) *first = i; bad++; }
    return bad;
}

static void run_entropy(const char *name, const uint8_t *data, int size, uint16_t *frame_a,
                        int w, int clip_h, double mhz) {
    static const struct { const char *label; uint8_t f, s, z, wd; } cfg[] = {
        { "base (options off)",          0, 0, 0, 0 },
        { "1 fused 10-bit AC lookup",     1, 0, 0, 0 },
        { "3 word filter UADD8/SEL",      0, 0, 0, 1 },
        { "4 STRD zero-fill",             0, 1, 0, 0 },
        { "5 zigzag in SRAM",             0, 0, 1, 0 },
        { "1+4",                          1, 1, 0, 0 },
        { "all (1+3+4+5)",                1, 1, 1, 1 },
    };
    const int ncfg = sizeof cfg / sizeof cfg[0];
    uint32_t px = (uint32_t)w * (uint32_t)clip_h;
    uint16_t *frame_b = (uint16_t *)((uint8_t *)frame_a + VERIFY_B_OFFSET);
    g_jv.color = JV_C_2X2_SIMD;
    g_jv.idct = JV_I_SIMD;

    // Production decoder: timing + reference frame (A).
    s_cb.frame = frame_a;
    uint32_t prod = UINT32_MAX;
    for (int k = 0; k < ENT_REPS; k++) {
        uint32_t cy = decode_baseline(data, size, OUT_DMA);
        if (cy && cy < prod) prod = cy;
    }
    if (prod == UINT32_MAX) { printf("jent %s: production decode FAILED\n", name); return; }
    printf("jent %s: production %.2f ms = %.2f cyc/px (best of %d, DMA strips)\n",
           name, prod / mhz / 1000.0, (double)prod / px, ENT_REPS);

    uint32_t base = 0;
    for (int c = 0; c < ncfg; c++) {
        jpegv_set_entropy(cfg[c].f, cfg[c].s, cfg[c].z, cfg[c].wd);
        uint32_t best = UINT32_MAX;
        for (int k = 0; k < ENT_REPS; k++) {
            if (k == ENT_REPS - 1) memset(frame_b, 0xA5, (size_t)px * 2);
            s_cb.frame = frame_b;
            uint32_t cy = decode_variant(data, size, false);
            if (cy && cy < best) best = cy;
        }
        s_cb.frame = frame_a;
        if (best == UINT32_MAX) { printf("jent %s: %-26s decode FAILED\n", name, cfg[c].label); continue; }
        if (c == 0) base = best;
        uint32_t first = 0, bad = count_diff(frame_a, frame_b, px, &first);
        printf("jent %s: %-26s %8.2f ms %7.2f cyc/px  vs base %+6.2f cyc/px (%+5.1f%%)  vs prod %+6.2f cyc/px (%+5.1f%%)  ",
               name, cfg[c].label, best / mhz / 1000.0, (double)best / px,
               ((double)best - base) / px, 100.0 * ((double)best - base) / base,
               ((double)best - prod) / px, 100.0 * ((double)best - prod) / prod);
        if (!bad) printf("pixel-identical\n");
        else printf("%lu px DIFFER, first (%lu,%lu) prod 0x%04x got 0x%04x\n", (unsigned long)bad,
                    (unsigned long)(first % w), (unsigned long)(first / w), frame_a[first], frame_b[first]);
    }
    jpegv_set_entropy(0, 0, 0, 0);

    // Table initialisation (open time): whole JPEGV_openRAM (header parse,
    // Huffman tables, fused tables, first input fill) and the fused build alone.
    uint32_t best_o = UINT32_MAX, best_f = UINT32_MAX;
    int nt = 0;
    for (int k = 0; k < ENT_REPS; k++) {
        cb_reset(OUT_DISCARD, false);
        uint32_t t0 = CYC();
        int ok = JPEGV_openRAM(&s_img, (uint8_t *)data, size, prof_draw_cb);
        uint32_t o = CYC() - t0;
        if (!ok) break;
        uint32_t f = jpegv_time_fused_build(&s_img, &nt);
        JPEGV_close(&s_img);
        if (o < best_o) best_o = o;
        if (f < best_f) best_f = f;
    }
    if (best_f != UINT32_MAX)
        printf("jent %s: table init: fused AC build %lu cyc = %.1f us (%d table(s), 4096 B) of JPEGV_openRAM %lu cyc = %.1f us; "
               "%.3f cyc/px of this image\n", name, (unsigned long)best_f, best_f / mhz, nt,
               (unsigned long)best_o, best_o / mhz, (double)best_f / px);
    s_cb.frame = frame_a;
}
#endif // JPROF_ENTROPY

#if JPROF_RESUME
// ---------------------------------------------------------------------------
// Resumable decoding (production decoder, DMA strips). Frame A: single pass.
// Frame B: one MCU row per JPEG_decodeRows() call, without and with a
// checkpoint saved (to PSRAM) at every row boundary; then restores of a few
// checkpoints into a freshly opened session, decoded to the end. Rows above
// a restore point must stay untouched (0xA5A5).
#define RES_CP_OFFSET (2 * 1024 * 1024) // after frames A and B
#define RES_REPS 3

static void cmp_rows(const char *name, const char *what, const uint16_t *a, const uint16_t *b,
                     int w, int clip_h, int y0) {
    uint32_t bad = 0, bad_above = 0, first = 0;
    for (int y = 0; y < clip_h; y++)
        for (int x = 0; x < w; x++) {
            uint32_t i = (uint32_t)y * w + x;
            if (y < y0) { if (b[i] != 0xA5A5) bad_above++; continue; }
            if (a[i] != b[i]) { if (!bad) first = i; bad++; }
        }
    if (!bad && !bad_above)
        printf("jres %s: %s: pixel-identical (rows %d-%d), rows above untouched\n", name, what, y0, clip_h - 1);
    else
        printf("jres %s: %s: %lu px DIFFER (first %lu,%lu), %lu px above row %d overwritten\n", name, what,
               (unsigned long)bad, (unsigned long)(first % w), (unsigned long)(first / w),
               (unsigned long)bad_above, y0);
}

static void run_resume(const char *name, const uint8_t *data, int size, uint16_t *frame_a,
                       int w, int clip_h, double mhz) {
    uint32_t px = (uint32_t)w * (uint32_t)clip_h;
    uint16_t *frame_b = (uint16_t *)((uint8_t *)frame_a + VERIFY_B_OFFSET);
    JPEGCHECKPOINT *cps = (JPEGCHECKPOINT *)((uint8_t *)frame_a + RES_CP_OFFSET);
    const int max_cp = (3 * 1024 * 1024) / (int)sizeof(JPEGCHECKPOINT);

    s_cb.frame = frame_a;
    uint32_t prod = UINT32_MAX;
    for (int k = 0; k < RES_REPS; k++) {
        uint32_t cy = decode_baseline(data, size, OUT_DMA);
        if (cy && cy < prod) prod = cy;
    }
    if (prod == UINT32_MAX) { printf("jres %s: single-pass decode FAILED\n", name); return; }

    // one MCU row per call; save = 0: no checkpoints, 1: checkpoint every row
    uint32_t best[2] = { UINT32_MAX, UINT32_MAX }, cp_cyc_best = UINT32_MAX;
    int ncp = 0, calls = 0, mh = 16, last_state = 0;
    for (int save = 0; save < 2; save++) {
        for (int k = 0; k < RES_REPS; k++) {
            if (k == RES_REPS - 1) memset(frame_b, 0xA5, (size_t)px * 2);
            cb_reset(OUT_DMA, false);
            s_cb.frame = frame_b;
            if (!JPEG_openRAM(&s_img, (uint8_t *)data, size, prof_draw_cb)) break;
            mh = JPEG_getMCUHeight(&s_img, 0);
            JPEGRESUME r;
            memset(&r, 0, sizeof r);
            int n = 0, row = 0, st;
            uint32_t cp_cyc = 0;
            uint32_t t0 = CYC();
            strip_out_begin(frame_b, w, clip_h);
            calls = 0;
            do {
                st = JPEG_decodeRows(&s_img, &r, 0, 0, 0, ++row);
                calls++;
                if (save && st == JPEG_RES_PAUSED && n < max_cp) {
                    uint32_t c0 = CYC();
                    JPEG_saveCheckpoint(&s_img, &r, &cps[n++]);
                    cp_cyc += CYC() - c0;
                }
            } while (st == JPEG_RES_PAUSED);
            strip_out_finish(&s_dma_st);
            uint32_t cy = CYC() - t0;
            JPEG_close(&s_img);
            last_state = st;
            if (cy < best[save]) best[save] = cy;
            if (save) { ncp = n; if (cp_cyc < cp_cyc_best) cp_cyc_best = cp_cyc; }
        }
        s_cb.frame = frame_a;
        if (best[save] == UINT32_MAX) { printf("jres %s: row decode FAILED\n", name); return; }
        cmp_rows(name, save ? "row-by-row + checkpoints vs single pass" : "row-by-row vs single pass",
                 frame_a, frame_b, w, clip_h, 0);
    }
    printf("jres %s: single pass %.2f ms | row-by-row (%d calls, end state %d) %.2f ms (%+.2f%%) | "
           "+ %d checkpoints %.2f ms (%+.2f%%): save %.1f us each, %u B each\n",
           name, prod / mhz / 1000.0, calls, last_state, best[0] / mhz / 1000.0,
           100.0 * ((double)best[0] - prod) / prod, ncp, best[1] / mhz / 1000.0,
           100.0 * ((double)best[1] - prod) / prod, ncp ? cp_cyc_best / mhz / ncp : 0.0,
           (unsigned)sizeof(JPEGCHECKPOINT));

    // restores into a fresh session: first, middle and last checkpoint
    int picks[3] = { 0, ncp / 2, ncp - 1 };
    for (int t = 0; t < 3 && ncp > 0; t++) {
        const JPEGCHECKPOINT *cp = &cps[picks[t]];
        memset(frame_b, 0xA5, (size_t)px * 2);
        cb_reset(OUT_DMA, false);
        s_cb.frame = frame_b;
        if (!JPEG_openRAM(&s_img, (uint8_t *)data, size, prof_draw_cb)) break;
        JPEGRESUME r;
        memset(&r, 0, sizeof r);
        uint32_t t0 = CYC();
        int ok = JPEG_restoreCheckpoint(&s_img, &r, cp);
        uint32_t t_restore = CYC() - t0;
        int st, rows = 0;
        t0 = CYC();
        strip_out_begin(frame_b, w, clip_h);
        do { st = JPEG_decodeRows(&s_img, &r, 0, 0, 0, r.y + 4); rows++; } while (st == JPEG_RES_PAUSED);
        strip_out_finish(&s_dma_st);
        uint32_t t_dec = CYC() - t0;
        JPEG_close(&s_img);
        s_cb.frame = frame_a;
        char what[96];
        snprintf(what, sizeof what, "restore row %d (fresh session, restore %.1f us, rest %.2f ms)",
                 (int)cp->y, t_restore / mhz, t_dec / mhz / 1000.0);
        if (!ok) { printf("jres %s: %s REFUSED\n", name, what); continue; }
        int y0 = cp->y * mh;
        cmp_rows(name, what, frame_a, frame_b, w, clip_h, y0 < clip_h ? y0 : clip_h);
    }
}
#endif // JPROF_RESUME

static const char *subsample_name(int ss) {
    switch (ss) {
        case 0x00: return "grayscale";
        case 0x11: return "4:4:4";
        case 0x12: return "4:4:0 (1x2)";
        case 0x21: return "4:2:2 (2x1)";
        case 0x22: return "4:2:0 (2x2)";
        default:   return "other";
    }
}

void jpeg_profile_run(const char *name, const uint8_t *data, int size,
                      uint16_t *psram_frame, int frame_w, int frame_h) {
    static bool dwt_on;
    if (!dwt_on) {
        m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
        m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
        dwt_on = true;
        print_sram();
    }
    const double mhz = clock_get_hz(clk_sys) / 1e6;

    if (!JPEG_openRAM(&s_img, (uint8_t *)data, size, prof_draw_cb)) {
        printf("jprof %s: openRAM failed, err=%d\n", name, JPEG_getLastError(&s_img));
        return;
    }
    int w = s_img.iWidth, h = s_img.iHeight, ss = s_img.ucSubSample;
    int mode_c2 = s_img.ucMode == 0xc2;
    JPEG_close(&s_img);
    if (w > frame_w || w > 480) {
        printf("jprof %s: %d wide exceeds %d-wide frame, skipped\n", name, w, frame_w);
        return;
    }

    int mcu_w = (ss == 0x21 || ss == 0x22) ? 16 : 8;
    int mcu_h = (ss == 0x12 || ss == 0x22) ? 16 : 8;
    int cx = (w + mcu_w - 1) / mcu_w, cy = (h + mcu_h - 1) / mcu_h;
    int clip_h = h < frame_h ? h : frame_h;
    int rows_needed = (clip_h + mcu_h - 1) / mcu_h;
    uint32_t px = (uint32_t)w * (uint32_t)clip_h;

    printf("\njprof %s: %dx%d, %s, %s, MCU %dx%d px, grid %dx%d MCUs (%d total); "
           "clip to %d rows -> %d MCU rows / %d MCUs needed, %lu output px\n",
           name, w, h, subsample_name(ss), mode_c2 ? "progressive" : "baseline",
           mcu_w, mcu_h, cx, cy, cx * cy, clip_h, rows_needed, cx * rows_needed,
           (unsigned long)px);

    s_cb.frame = psram_frame;
    s_cb.frame_w = frame_w;
    s_cb.clip_h = clip_h;
    s_cb.img_w = w;

    decode_baseline(data, size, OUT_PSRAM); // warm-up: XIP cache, branch state

    uint32_t probe_cost = calib_probe_cycles();
    (void)probe_cost;

#if JPROF_OUTPUT_MODES
    uint32_t base_by_mode[OUT_NMODES] = { 0 };
    for (int m = 0; m < OUT_NMODES; m++) {
        uint32_t base = UINT32_MAX, inst = UINT32_MAX;
        strip_out_stats_t dma = { 0 };
        jprof_t best;
        int calls = 0, past = 0, bottom = 0;
        uint32_t delivered = 0;
        for (int r = 0; r < REPS; r++) {
            uint32_t c = decode_baseline(data, size, m);
            if (c && c < base) { base = c; dma = s_dma_st; }
            c = decode_instrumented(data, size, m);
            if (c && c < inst) {
                inst = c;
                best = g_jprof;
                calls = s_cb.calls; past = s_cb.calls_past_clip;
                bottom = s_cb.max_bottom; delivered = s_cb.px_delivered;
            }
        }
        if (base == UINT32_MAX || inst == UINT32_MAX) {
            printf("jprof %s [%s]: decode FAILED\n", name, k_mode_name[m]);
            continue;
        }
        base_by_mode[m] = base;

        uint64_t staged = best.cyc[JP_HUFF] + best.cyc[JP_IDCT] + best.cyc[JP_COLOR]
                        + best.cyc[JP_DRAW] + best.cyc[JP_INPUT];
        uint32_t probes = best.n[JP_HUFF] + best.n[JP_IDCT] + best.n[JP_COLOR]
                        + best.n[JP_DRAW] + best.n[JP_INPUT]
                        + best.n[JP_PSRAMW] + best.n[JP_SRAMW];
        int64_t other = (int64_t)inst - (int64_t)staged;

        printf("jprof %s [%s]: baseline %lu cyc = %.0f us = %.1f cyc/px | instrumented %lu cyc "
               "(+%.1f%%, est. probe cost %lu cyc = %lu probes x %lu)\n",
               name, k_mode_name[m], (unsigned long)base, base / mhz, (double)base / px,
               (unsigned long)inst, 100.0 * ((double)inst - base) / base,
               (unsigned long)(probes * probe_cost), (unsigned long)probes, (unsigned long)probe_cost);
        if (m == OUT_DMA) {
            printf("  DMA (baseline run): wait %.0f us = %.2f cyc/px (final row %.0f us), cache clean+invalidate %.0f us, "
                   "%lu transfers / %lu bytes; strips %lu/%lu px, max bottom %d/%d -> %s\n",
                   dma.wait_cyc / mhz, (double)dma.wait_cyc / px, dma.final_wait_cyc / mhz,
                   dma.cache_cyc / mhz, (unsigned long)dma.transfers, (unsigned long)dma.bytes,
                   (unsigned long)dma.px_written, (unsigned long)px, dma.max_bottom, clip_h,
                   (dma.px_written == px && dma.bytes == px * 2 && dma.max_bottom == clip_h)
                       ? "coverage complete" : "coverage INCOMPLETE");
        }

        static const struct { int slot; const char *label; } rows[] = {
            { JP_HUFF,   "huffman/entropy     " },
            { JP_IDCT,   "dequant+IDCT        " },
            { JP_COLOR,  "upsample+YCbCr->565 " },
            { JP_DRAW,   "output callback     " },
            { JP_PSRAMW, "  of which PSRAM wr " },
            { JP_SRAMW,  "  of which SRAM wr  " },
            { JP_INPUT,  "input refill        " },
        };
        for (size_t i = 0; i < count_of(rows); i++) {
            int s = rows[i].slot;
            if (best.n[s] == 0) continue;
            printf("  %s %9llu cyc %5.1f%% %6.2f cyc/px  %6lu calls %7.1f cyc/call\n",
                   rows[i].label, best.cyc[s], 100.0 * best.cyc[s] / inst,
                   (double)best.cyc[s] / px, (unsigned long)best.n[s],
                   (double)best.cyc[s] / best.n[s]);
        }
        printf("  %s %9lld cyc %5.1f%% %6.2f cyc/px  (loop bookkeeping + probe overhead)\n",
               "other               ", (long long)other, 100.0 * other / inst, (double)other / px);
        printf("  counts: MCUs entropy-decoded %lu, colour-converted %lu; blocks entropy-decoded %lu, "
               "IDCT %lu, DC-only %lu\n",
               (unsigned long)best.n[JP_MCU_ALL], (unsigned long)best.n[JP_MCU_OUT],
               (unsigned long)best.n[JP_HUFF], (unsigned long)best.n[JP_IDCT],
               (unsigned long)best.n[JP_DCONLY]);

        int32_t expected = cx * rows_needed;
        int32_t diff = (int32_t)best.n[JP_MCU_ALL] - expected;
        printf("  clip: %d callbacks, %d past clip row, max bottom %d/%d; MCUs decoded %lu = %lu rows + %lu "
               "(needed %ld = %d rows, full image %d rows) -> %s %ld MCUs; coverage %lu/%lu px -> %s\n",
               calls, past, bottom, clip_h, (unsigned long)best.n[JP_MCU_ALL],
               (unsigned long)(best.n[JP_MCU_ALL] / cx), (unsigned long)(best.n[JP_MCU_ALL] % cx),
               (long)expected, rows_needed, cy,
               diff == 0 ? "stopped exactly at boundary," : diff < 0 ? "stopped EARLY by" : "ran PAST boundary by",
               (long)(diff < 0 ? -diff : diff),
               (unsigned long)delivered, (unsigned long)px,
               delivered == px ? "complete" : "INCOMPLETE");

        if (m == OUT_PSRAM) {
            // Split the fused stages with isolated micro-benchmarks.
            uint32_t pairs = best.n[JP_MCU_OUT] * (uint32_t)(mcu_w * mcu_h) / 2;
            uint32_t pc = jpegp_bench_pixel2le(s_strip, 4096);
            double conv = (double)pc / 4096 * pairs;
            if (ss == 0x22) {
                printf("  split (est.): YCbCr->565 %.0f cyc (%.1f cyc/pair x %lu pairs), "
                       "upsample/Y-fetch/loop %.0f cyc of the %llu colour stage\n",
                       conv, (double)pc / 4096, (unsigned long)pairs,
                       (double)best.cyc[JP_COLOR] - conv, best.cyc[JP_COLOR]);
            }
        }
    }

    if (base_by_mode[OUT_PSRAM] && base_by_mode[OUT_DMA] && base_by_mode[OUT_DISCARD]) {
        double cpu = base_by_mode[OUT_PSRAM], dma = base_by_mode[OUT_DMA], disc = base_by_mode[OUT_DISCARD];
        printf("jprof %s: DMA strips %.0f us vs CPU copy %.0f us -> %.0f us saved (%.1f%%); "
               "remaining output cost over discarded %.0f us (%.2f cyc/px)\n",
               name, dma / mhz, cpu / mhz, (cpu - dma) / mhz, 100.0 * (cpu - dma) / cpu,
               (dma - disc) / mhz, (dma - disc) / px);
    }
    verify_dma_identical(name, data, size, psram_frame, w, clip_h);
#endif // JPROF_OUTPUT_MODES

#if JPROF_VARIANTS
    if (ss != 0x22)
        printf("jvar %s: not 4:2:0 -- colour variants fall back to the original converter; only the IDCT one applies\n", name);
    run_variants(name, data, size, psram_frame, w, clip_h, mhz);
#endif
#if JPROF_ENTROPY
    run_entropy(name, data, size, psram_frame, w, clip_h, mhz);
#endif
#if JPROF_RESUME
    run_resume(name, data, size, psram_frame, w, clip_h, mhz);
#endif
#if JPROF_DETAIL
    run_detail(name, data, size, psram_frame, w, clip_h, mhz);
#endif
}
