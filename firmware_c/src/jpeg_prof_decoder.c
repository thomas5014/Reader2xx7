// jpeg_prof_decoder.c -- instrumented copy of the vendored JPEGDEC decoder,
// for jpeg_profile.c only. Its public JPEG_* API is renamed to JPEGP_* so it
// links alongside the production copy (jpeg_decode.c). Uses the same SRAM
// hot-path placement, so baseline and instrumented runs are like-for-like.
// Colour conversion and IDCT go through the g_jv variant selection
// (jpeg_variant.h); JV_C_REF / JV_I_REF is the original code.
#define __LINUX__

#include "hardware/structs/m33.h"
#include "jpeg_prof.h"

#define JPEG_openRAM          JPEGP_openRAM
#define JPEG_openFile         JPEGP_openFile
#define JPEG_getLastError     JPEGP_getLastError
#define JPEG_getWidth         JPEGP_getWidth
#define JPEG_getHeight        JPEGP_getHeight
#define JPEG_getOrientation   JPEGP_getOrientation
#define JPEG_getBpp           JPEGP_getBpp
#define JPEG_getSubSample     JPEGP_getSubSample
#define JPEG_hasThumb         JPEGP_hasThumb
#define JPEG_getThumbWidth    JPEGP_getThumbWidth
#define JPEG_getThumbHeight   JPEGP_getThumbHeight
#define JPEG_setPixelType     JPEGP_setPixelType
#define JPEG_setMaxOutputSize JPEGP_setMaxOutputSize
#define JPEG_decode           JPEGP_decode
#define JPEG_decodeDither     JPEGP_decodeDither
#define JPEG_close            JPEGP_close
#define JPEG_setCropArea      JPEGP_setCropArea
#define JPEG_getCropArea      JPEGP_getCropArea
#define JPEG_setFramebuffer   JPEGP_setFramebuffer
#define iBitMasks             iBitMasksP

jprof_t g_jprof;

#define JPROF_CYC() (m33_hw->dwt_cyccnt)
#define JPEG_PROF_V(slot, expr) do { \
        uint32_t _jp_t0 = JPROF_CYC(); \
        expr; \
        g_jprof.cyc[slot] += JPROF_CYC() - _jp_t0; \
        g_jprof.n[slot]++; \
    } while (0)
#define JPEG_PROF_I(slot, expr) ({ \
        uint32_t _jp_t0 = JPROF_CYC(); \
        int _jp_r = (expr); \
        g_jprof.cyc[slot] += JPROF_CYC() - _jp_t0; \
        g_jprof.n[slot]++; \
        _jp_r; \
    })
#define JPEG_PROF_COUNT(slot) (g_jprof.n[slot]++)

// Detail laps (jpeg_det.h): one counter read + accumulate per lap, at block /
// IDCT / refill-call granularity only. Counters stay empty in this copy.
#include "jpeg_det.h"
jdet_lap_t g_jdl;
#define JPEG_DET_LAP_START() uint32_t _jd_t = JPROF_CYC()
#define JPEG_DET_LAP(slot) do { \
        uint32_t _jd_n = JPROF_CYC(); \
        g_jdl.cyc[slot] += _jd_n - _jd_t; \
        _jd_t = _jd_n; \
    } while (0)

#include "jpegdec/JPEGDEC.h"
#include "jpeg_hotpath.h"
#include "jpeg_variant_hooks.h"
#include "jpegdec/jpeg.inl"
#define JV_WANT_DISPATCH
#include "jpeg_color_m33.h"

// Micro-benchmark of the per-pixel-pair converter used by the generic 4:2:0
// path (two calls per 2x2 group), called through a volatile pointer so it's
// a real call as in JPEGPutMCU22. Returns cycles for `pairs` calls.
uint32_t __not_in_flash("jpeg") jpegp_bench_pixel2le(uint16_t *dst, int pairs) {
    void (*volatile fn)(uint16_t *, int, int, int, int) = JPEGPixel2LE;
    uint32_t t0 = JPROF_CYC();
    for (int i = 0; i < pairs; i++) {
        int y = (i * 37) & 0xff;
        fn(&dst[(i & 63) * 2], y << 12, (y ^ 0x55) << 12, (i * 13) & 0xff, (i * 29) & 0xff);
    }
    return JPROF_CYC() - t0;
}

// The original JPEGFilter as production runs it (from flash; it isn't in the
// SRAM hot-path list), for the filter comparison in jpeg_profile.c.
int jpegp_filter(uint8_t *src, uint8_t *dst, int len, uint8_t *bFF) {
    return JPEGFilter(src, dst, len, bFF);
}
