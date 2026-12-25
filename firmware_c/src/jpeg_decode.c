// jpeg_decode.c -- bare-metal C wrapper around the vendored JPEGDEC decoder
// (src/jpegdec/, bitbank2/JPEGDEC, Apache-2.0, see src/jpegdec/LICENSE).
//
// JPEGDEC.h splits into a C++ class (JPEGDEC) and, when __cplusplus isn't
// defined, a plain C function API (JPEG_openRAM()/JPEG_decode()/etc. taking
// a JPEGIMAGE* directly) -- both are thin wrappers around jpeg.inl, which
// upstream's own JPEGDEC.cpp #includes directly rather than compiling
// separately. We do the same thing here, but from a .c file instead of a
// .cpp, which puts us on the plain-C branch and needs no C++ at all (unlike
// SDIO.c's reused sdio_rp2350.cpp, this isn't a second C++ translation
// unit in the build).
//
// JPEGDEC.h includes <Arduino.h> unless one of a few platform macros is
// defined; __LINUX__ is the one that just pulls in stdlib/string/stdint/
// stdio instead, with no other effect on this bare-metal build.
#define __LINUX__

#include "pico/time.h"
#include "hardware/clocks.h"
#include <stdio.h>

#include "jpeg_decode.h"
#include "jpeg_strip_dma.h"
#include "jpegdec/JPEGDEC.h"
#include "jpeg_hotpath.h"

// 1: 4:2:0 colour conversion by the 2x2 chroma-reuse lane-SIMD kernel
// (jpeg_color_m33.h) and the Armv8-M DSP IDCT output stage (jpeg.inl local
// patch). Both are bit-identical to the original (exhaustively tested on the
// host by tools/jpeg_color_test.c, compared on hardware by jpeg_profile.c);
// colour conversion 37.5 -> 14.3 cycles/px, decode 22-30% faster.
// 0: the original JPEGDEC code paths (the reference).
#define JPEG_FAST_PATH 1

#if JPEG_FAST_PATH
static void jv_put22_fast(JPEGIMAGE *pJPEG, int x, int iPitch) __not_in_flash("jpeg");
static void JPEGPutMCU22(JPEGIMAGE *pJPEG, int x, int iPitch) __attribute__((noinline));
#define JPEG_PUTMCU22 jv_put22_fast
#define JPEG_IDCT     JPEGIDCT_SIMD
#endif

// 1: entropy decoder / input options (jpeg.inl local patch), each
// pixel-identical to the original (host corpus tools/jpeg_entropy_test.c,
// hardware jent comparison in jpeg_profile.c); together decode -9.5..-11%:
//   JPEG_MCU_FUSED     10-bit fused AC lookup (code + run + value in one
//                      read), original decode as fallback; +4 KB SRAM tables
//                      built at open (~0.3 ms)
//   JPEG_MCU_STRDZERO  16 inline STRDs instead of memset() per block
//   JPEG_INPUT_KIND 2  JPEGFilter copies 4 bytes per step (UADD8/SEL test)
// JPEG_MCU_ZZSRAM (zigzag table in SRAM) measured no gain and stays off.
// 0: the original JPEGDEC entropy decoder and filter.
#define JPEG_ENTROPY_FAST 1

// Decode-loop options (jpeg.inl local patch, host-verified by
// tools/jpeg_resume_test.c): JPEG_decodeRows() pauses/continues at MCU-row
// boundaries with checkpoints; the EOF guard stops a decode that runs past
// the end of the data (truncated/corrupt files) instead of reading on past
// the end of JPEGIMAGE. Valid files decode exactly as before.
#define JPEG_RESUMABLE 1
#define JPEG_EOF_GUARD 1

#if JPEG_ENTROPY_FAST
#define JPEG_MCU_FUSED    1
#define JPEG_MCU_STRDZERO 1
#define JPEG_INPUT_KIND   2
// The word loop makes GCC stop inlining JPEGFilter into DecodeJPEG (SRAM);
// keep it in SRAM as measured, rather than in flash behind a veneer.
static int JPEGFilter(uint8_t *pBuf, uint8_t *d, int iLen, uint8_t *bFF) __not_in_flash("jpeg");
#endif

#include "jpegdec/jpeg.inl"

#if JPEG_FAST_PATH
#include "jpeg_color_m33.h"
#endif

// JPEGIMAGE is ~18-22KB (Huffman/quant tables, file buffer, pixel scratch --
// see JPEGDEC.h's struct). Static BSS in SRAM, not the stack, not PSRAM.
static JPEGIMAGE s_jpeg;

// Shared with the streamed path (jpeg_stream_fatfs.c); one user at a time.
JPEGIMAGE *jpeg_decode_shared_image(void) { return &s_jpeg; }

// Used instead of JPEG_setFramebuffer()'s direct-write path because that
// path runs the whole image unconditionally -- there's no hook to stop it
// partway through. The draw callback's return value *is* that hook (0 =
// stop, checked as `bContinue` around DecodeJPEG()'s row loop), so clipping
// a too-tall image goes through the callback. Each call is one strip of an
// MCU row (iWidthUsed up to MAX_BUFFERED_PIXELS' worth of MCUs, e.g. 128 px
// for 16x16 MCUs); strip_out_put() assembles them into full rows and DMAs
// each finished row into the frame (see jpeg_strip_dma.c).
static int draw_cb_strip(JPEGDRAW *pDraw) {
    return strip_out_put(pDraw->pPixels, pDraw->iWidth, pDraw->x, pDraw->y,
                         pDraw->iWidthUsed, pDraw->iHeight);
}

bool jpeg_decode_to_rgb565(const uint8_t *data, int size, uint16_t *out_buf,
                           int buf_w, int buf_h, int *out_w, int *out_h) {
    if (!JPEG_openRAM(&s_jpeg, (uint8_t *)data, size, draw_cb_strip)) {
        printf("jpeg_decode_to_rgb565: openRAM failed, err=%d\n", JPEG_getLastError(&s_jpeg));
        return false;
    }

    int w = JPEG_getWidth(&s_jpeg);
    int h = JPEG_getHeight(&s_jpeg);
    if (out_w) *out_w = w;

    if (w > buf_w || w > STRIP_OUT_MAX_W) {
        printf("jpeg_decode_to_rgb565: %d wide exceeds %d-wide buffer, skipping\n", w,
               buf_w < STRIP_OUT_MAX_W ? buf_w : STRIP_OUT_MAX_W);
        if (out_h) *out_h = h;
        JPEG_close(&s_jpeg);
        return false;
    }

    int clipped_h = h > buf_h ? buf_h : h;
    if (h > buf_h) {
        printf("jpeg_decode_to_rgb565: %dx%d taller than %dx%d buffer, clipping to %d rows\n",
               w, h, buf_w, buf_h, clipped_h);
    }
    if (out_h) *out_h = clipped_h;

    strip_out_stats_t st;
    uint64_t t0 = time_us_64();
    strip_out_begin(out_buf, w, clipped_h);
    int ok = JPEG_decode(&s_jpeg, 0, 0, 0);
    strip_out_finish(&st);
    uint64_t total_us = time_us_64() - t0;
    JPEG_close(&s_jpeg);
    double mhz = clock_get_hz(clk_sys) / 1e6;
    printf("jpeg_decode_to_rgb565: %dx%d (decoded %dx%d), %s, total=%llu us "
           "(dma wait %.0f us incl. final %.0f us, cache maint %.0f us, %lu rows, coverage %lu/%lu px)\n",
           w, h, w, clipped_h, ok ? "ok" : "FAILED", total_us,
           st.wait_cyc / mhz, st.final_wait_cyc / mhz, st.cache_cyc / mhz,
           (unsigned long)st.transfers, (unsigned long)st.px_written,
           (unsigned long)w * (unsigned long)clipped_h);
    return ok != 0;
}
