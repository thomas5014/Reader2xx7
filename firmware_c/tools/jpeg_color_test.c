// jpeg_color_test.c -- host-side exactness test of src/jpeg_color_m33.h and of
// the SIMD IDCT output stage against the original vendored JPEGDEC code.
//   cc -O2 -o /tmp/jct tools/jpeg_color_test.c && /tmp/jct
// The Armv8-M DSP intrinsics are emulated by jpeg_color_m33.h on the host.
#define __LINUX__
#define NO_SIMD           // keep jpeg.inl on its portable C paths (no NEON/SSE)
#define JV_HOT
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/jpegdec/JPEGDEC.h"
#include "../src/jpegdec/jpeg.inl"
#include "../src/jpeg_color_m33.h"

static uint32_t ref_pair(int y1, int y2, int cb, int cr) {
    uint16_t d[2];
    JPEGPixel2LE(d, y1 << 12, y2 << 12, cb, cr);
    return d[0] | ((uint32_t)d[1] << 16);
}

static uint32_t rng = 12345;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }

int main(void) {
    long bad = 0;

    // 1. Pair converters, all (Y, Cb, Cr) for pixel 1, three Y2 patterns.
    for (int pass = 0; pass < 3; pass++)
        for (int cb = 0; cb < 256; cb++)
            for (int cr = 0; cr < 256; cr++)
                for (int y = 0; y < 256; y++) {
                    int y2 = pass == 0 ? 255 - y : pass == 1 ? (y * 37 + 11) & 255 : y;
                    uint32_t ref = ref_pair(y, y2, cb, cr);
                    if (jv_pair_tbl(y << 12, y2 << 12, cb, cr) != ref) bad++;
                    if (jv_pair_simd(y << 12, y2 << 12, cb, cr) != ref) {
                        if (bad < 5) printf("simd pair mismatch y=%d y2=%d cb=%d cr=%d ref=%08x got=%08x\n",
                                            y, y2, cb, cr, ref, jv_pair_simd(y << 12, y2 << 12, cb, cr));
                        bad++;
                    }
                }
    printf("pair converters: %ld mismatches over 3 x 16.7M\n", bad);

    // 2. 2x2 lane kernel: every (Y, Cb, Cr) in each of the 4 lane positions.
    long bad2 = 0;
    for (int cb = 0; cb < 256; cb++)
        for (int cr = 0; cr < 256; cr++)
            for (int y = 0; y < 256; y++) {
                int j = (y + cb + cr) & 3;           // position of the tested pixel
                uint8_t ys[4]; for (int i = 0; i < 4; i++) ys[i] = rnd();
                ys[j] = y;
                int cbs[2] = { (int)(rnd() & 255), (int)(rnd() & 255) }, crs[2] = { (int)(rnd() & 255), (int)(rnd() & 255) };
                cbs[j >> 1] = cb; crs[j >> 1] = cr;
                uint32_t TB, TG, TR, out[2];
                jv_terms2(cbs[0], crs[0], cbs[1], crs[1], &TB, &TG, &TR);
                uint32_t yw = ys[0] | ys[1] << 8 | ys[2] << 16 | (uint32_t)ys[3] << 24;
                jv_quad4(yw, TB, TG, TR, (jv_u32a *)out);
                if (out[0] != ref_pair(ys[0], ys[1], cbs[0], crs[0]) ||
                    out[1] != ref_pair(ys[2], ys[3], cbs[1], crs[1])) {
                    if (bad2 < 5) printf("quad4 mismatch y=%d cb=%d cr=%d j=%d\n", y, cb, cr, j);
                    bad2++;
                }
            }
    printf("2x2 lane kernel: %ld mismatches over 16.7M\n", bad2);

    // 3. Whole MCUs: random + extreme content, every MCU position in a 128-wide strip.
    static int16_t mcus_raw[6 * 64 + 16];
    static uint16_t ref[2048 + 16], got[2048 + 16];
    JPEGIMAGE img; memset(&img, 0, sizeof img);
    img.sMCUs = (int16_t *)(((uintptr_t)mcus_raw + 15) & ~(uintptr_t)15);
    img.ucPixelType = RGB565_LITTLE_ENDIAN;
    const int pitch = 128;
    void (*fns[])(JPEGIMAGE *, int, int) = { jv_put22_inline, jv_put22_simd_pair, jv_put22_simd_inl,
                                             jv_put22_2x2_tbl, jv_put22_2x2_simd };
    const char *names[] = { "inline", "simd pair", "simd pair inl", "2x2 tbl", "2x2 simd" };
    long bad3[5] = { 0 };
    for (int it = 0; it < 200000; it++) {
        uint8_t *b = (uint8_t *)img.sMCUs;
        int kind = it % 4;
        for (int i = 0; i < 768; i++)
            b[i] = kind == 0 ? rnd() : kind == 1 ? ((rnd() & 1) ? 255 : 0) : kind == 2 ? (rnd() & 7) : 248 + (rnd() & 7);
        int x = 16 * (it % 8);
        img.usPixels = (uint16_t *)(((uintptr_t)ref + 15) & ~(uintptr_t)15);
        memset(img.usPixels, 0x5a, 4096);
        JPEGPutMCU22(&img, x, pitch);
        for (int f = 0; f < 5; f++) {
            img.usPixels = (uint16_t *)(((uintptr_t)got + 15) & ~(uintptr_t)15);
            memset(img.usPixels, 0x5a, 4096);
            if (!jv_fast_ok(&img, x, pitch)) { printf("fast path refused?\n"); return 1; }
            fns[f](&img, x, pitch);
            if (memcmp(img.usPixels, (uint16_t *)(((uintptr_t)ref + 15) & ~(uintptr_t)15), 4096)) bad3[f]++;
        }
    }
    for (int f = 0; f < 5; f++) printf("MCU %-14s: %ld of 200000 MCUs differ\n", names[f], bad3[f]);

    // 4. IDCT output stage: SSAT16 #8 + 0x80 vs ucRangeTable[(v>>5) & 0x3ff].
    long same = 0, diff = 0; int lo_ok = 0, hi_ok = 0, first_bad_pos = 0, first_bad_neg = 0;
    for (int v = -70000; v <= 70000; v++) {
        int t = ucRangeTable[(v >> 5) & 0x3ff];
        int s = (int16_t)__sadd16(__ssat16(jv_pk(v >> 5, 0), 8), 0x00800080) & 0xff;
        if (t == s) same++; else { diff++; if (v > 0 && !first_bad_pos) first_bad_pos = v; if (v < 0) first_bad_neg = v; }
    }
    printf("IDCT output stage: %ld equal, %ld differ; first differing v>0: %d (v>>5=%d), last differing v<0: %d (v>>5=%d)\n",
           same, diff, first_bad_pos, first_bad_pos >> 5, first_bad_neg, first_bad_neg >> 5);
    (void)lo_ok; (void)hi_ok;
    return (bad || bad2) ? 1 : 0;
}
