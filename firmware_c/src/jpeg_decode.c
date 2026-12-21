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
#define JPEGDEC_PROFILE_IDCT

#include "pico/time.h"
#include <stdio.h>

#include "jpeg_decode.h"
#include "jpegdec/JPEGDEC.h"

// Referenced by the patched JPEGIDCT_TIMED() call sites in jpeg.inl (see
// that file's "LOCAL PATCH" comment).
unsigned long long g_jpeg_idct_us = 0;

// Hot-path placement: run the per-block/per-pixel decoder code and its
// lookup tables from SRAM instead of flash, so they stop competing with
// the PSRAM source/output data for the shared 16 KB XIP cache (decode time
// was measurably sensitive to unrelated code shifting the flash layout).
// GCC applies a section attribute from an earlier declaration to the later
// definition, so jpeg.inl itself stays unmodified. Verify with nm: these
// should sit at 0x200xxxxx, not 0x1000xxxx.
#include "pico/platform.h"

static int  DecodeJPEG(JPEGIMAGE *pJPEG) __not_in_flash("jpeg");
static int  JPEGDecodeMCU(JPEGIMAGE *pJPEG, int iMCU, int *iDCPredictor) __not_in_flash("jpeg");
static void JPEGIDCT(JPEGIMAGE *pJPEG, int iMCUOffset, int iQuantTable) __not_in_flash("jpeg");
static void JPEGPutMCU22(JPEGIMAGE *pJPEG, int x, int iPitch) __not_in_flash("jpeg");
static void JPEGPixelLE(uint16_t *pDest, int iY, int iCb, int iCr) __not_in_flash("jpeg");
static void JPEGPixel2LE(uint16_t *pDest, int iY1, int iY2, int iCb, int iCr) __not_in_flash("jpeg");

static const uint8_t  ucRangeTable[1024]  __attribute__((section(".data.jpeg_ucRange")));
static const uint16_t usRangeTableR[1024] __attribute__((section(".data.jpeg_usRangeR")));
static const uint16_t usRangeTableG[1024] __attribute__((section(".data.jpeg_usRangeG")));
static const uint16_t usRangeTableB[1024] __attribute__((section(".data.jpeg_usRangeB")));

#include "jpegdec/jpeg.inl"

// JPEGIMAGE is ~18-22KB (Huffman/quant tables, file buffer, pixel scratch --
// see JPEGDEC.h's struct). Static BSS in SRAM, not the stack, not PSRAM.
static JPEGIMAGE s_jpeg;

static int s_draw_calls;
static unsigned long long s_draw_us;

static int draw_cb(JPEGDRAW *pDraw) {
    uint64_t t0 = time_us_64();
    // TODO: forward pDraw->pPixels (iWidth x iHeight tile at x,y, RGB565 by
    // default) into the real display path once the image-viewer pipeline
    // exists. For now this only counts callback overhead, so the decode-
    // only profiling below isn't polluted by a blit path that doesn't
    // exist yet (priority #1 is proving/timing the decoder itself).
    (void)pDraw;
    s_draw_calls++;
    s_draw_us += time_us_64() - t0;
    return 1; // 1 = keep decoding
}

// Used instead of JPEG_setFramebuffer()'s direct-write path (see the
// removed draw_cb_unused() this replaced) because that path runs the whole
// image unconditionally -- there's no hook to stop it partway through. The
// draw callback's return value *is* that hook (0 = stop, checked as
// `bContinue` around DecodeJPEG()'s row loop, see jpeg.inl), so clipping a
// too-tall image to s_out_buf_h and bailing once a tile's bottom edge
// reaches it goes back through the callback instead. Each call here is one
// MCU block-row (iHeight = mcuCY, 8 or 16px depending on subsampling), the
// same "block row" a too-tall image gets clipped by.
static uint16_t *s_out_buf;
static int s_out_buf_w, s_out_buf_h;

static int draw_cb_to_buf(JPEGDRAW *pDraw) {
    int rows = pDraw->iHeight;
    if (pDraw->y + rows > s_out_buf_h) rows = s_out_buf_h - pDraw->y;
    for (int row = 0; row < rows; row++) {
        memcpy(&s_out_buf[(pDraw->y + row) * s_out_buf_w + pDraw->x],
               &pDraw->pPixels[row * pDraw->iWidth],
               pDraw->iWidthUsed * sizeof(uint16_t));
    }
    return (pDraw->y + pDraw->iHeight < s_out_buf_h); // 0 once clipped to the buffer's height
}

bool jpeg_decode_to_rgb565(const uint8_t *data, int size, uint16_t *out_buf,
                           int buf_w, int buf_h, int *out_w, int *out_h) {
    if (!JPEG_openRAM(&s_jpeg, (uint8_t *)data, size, draw_cb_to_buf)) {
        printf("jpeg_decode_to_rgb565: openRAM failed, err=%d\n", JPEG_getLastError(&s_jpeg));
        return false;
    }

    int w = JPEG_getWidth(&s_jpeg);
    int h = JPEG_getHeight(&s_jpeg);
    if (out_w) *out_w = w;

    if (w > buf_w) {
        printf("jpeg_decode_to_rgb565: %d wide exceeds %d-wide buffer, skipping\n", w, buf_w);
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

    s_out_buf = out_buf;
    s_out_buf_w = buf_w;
    s_out_buf_h = clipped_h;
    uint64_t t0 = time_us_64();
    int ok = JPEG_decode(&s_jpeg, 0, 0, 0);
    uint64_t total_us = time_us_64() - t0;
    JPEG_close(&s_jpeg);
    printf("jpeg_decode_to_rgb565: %dx%d (decoded %dx%d), %s, total=%llu us\n",
           w, h, w, clipped_h, ok ? "ok" : "FAILED", total_us);
    return ok != 0;
}

bool jpeg_decode_profile(const uint8_t *data, int size) {
    s_draw_calls = 0;
    s_draw_us = 0;
    g_jpeg_idct_us = 0;

    if (!JPEG_openRAM(&s_jpeg, (uint8_t *)data, size, draw_cb)) {
        printf("jpeg_decode: openRAM failed, err=%d\n", JPEG_getLastError(&s_jpeg));
        return false;
    }

    printf("jpeg_decode: %dx%d, %d bpp, subsample=%d\n",
        JPEG_getWidth(&s_jpeg), JPEG_getHeight(&s_jpeg),
        JPEG_getBpp(&s_jpeg), JPEG_getSubSample(&s_jpeg));

    uint64_t t0 = time_us_64();
    int ok = JPEG_decode(&s_jpeg, 0, 0, 0);
    uint64_t total_us = time_us_64() - t0;
    JPEG_close(&s_jpeg);

    uint64_t idct_us = g_jpeg_idct_us;
    uint64_t draw_us = s_draw_us;
    uint64_t other_us = total_us - idct_us - draw_us;

    printf("jpeg_decode: %s, total=%llu us (idct=%llu us, draw_cb=%llu us "
           "x%d calls, huffman+colorconv+other=%llu us)\n",
        ok ? "ok" : "FAILED", total_us, idct_us, draw_us, s_draw_calls, other_us);

    return ok != 0;
}
