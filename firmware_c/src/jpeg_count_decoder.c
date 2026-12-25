// jpeg_count_decoder.c -- event-counting copy of the vendored JPEGDEC decoder
// for jpeg_profile.c (diagnostic only). Public API renamed JPEG_* -> JPEGC_*.
// Fills g_jdc (jpeg_det.h): Huffman table hit rates, AC symbol statistics,
// bit-reservoir reloads, zero handling, IDCT path counts, byte stuffing, and
// optionally captures every IDCT input block for the replay benchmark.
// Counting costs several cycles per Huffman symbol, so this copy is never
// timed; timing comes from the JPEGP_* copy's laps.
#define __LINUX__

#include <string.h>

#define JPEG_openRAM          JPEGC_openRAM
#define JPEG_openFile         JPEGC_openFile
#define JPEG_getLastError     JPEGC_getLastError
#define JPEG_getWidth         JPEGC_getWidth
#define JPEG_getHeight        JPEGC_getHeight
#define JPEG_getOrientation   JPEGC_getOrientation
#define JPEG_getBpp           JPEGC_getBpp
#define JPEG_getSubSample     JPEGC_getSubSample
#define JPEG_hasThumb         JPEGC_hasThumb
#define JPEG_getThumbWidth    JPEGC_getThumbWidth
#define JPEG_getThumbHeight   JPEGC_getThumbHeight
#define JPEG_setPixelType     JPEGC_setPixelType
#define JPEG_setMaxOutputSize JPEGC_setMaxOutputSize
#define JPEG_decode           JPEGC_decode
#define JPEG_decodeDither     JPEGC_decodeDither
#define JPEG_close            JPEGC_close
#define JPEG_setCropArea      JPEGC_setCropArea
#define JPEG_getCropArea      JPEGC_getCropArea
#define JPEG_setFramebuffer   JPEGC_setFramebuffer
#define iBitMasks             iBitMasksC

#include "jpegdec/JPEGDEC.h"
#include "jpeg_det.h"

jdet_cnt_t g_jdc;
static const uint8_t *s_blk_p;
static uint32_t s_blk_off;

static inline void jdc_acsym(uint32_t us) {
    uint32_t len = us >> 8, rs = us & 0xff, ssss = rs & 15;
    g_jdc.c[JD_AC_SYMS]++;
    g_jdc.codelen[len > 16 ? 16 : len]++;
    if (rs == 0) return;               // EOB, counted at its own site
    if (rs == 0xf0) { g_jdc.c[JD_AC_ZRL]++; return; }
    g_jdc.ssss[ssss]++;
    uint32_t tot = len + ssss;
    if (tot <= 10) g_jdc.fit[0]++;
    if (tot <= 12) g_jdc.fit[1]++;
    if (tot <= 14) g_jdc.fit[2]++;
    if (tot <= 16) g_jdc.fit[3]++;
}

static inline void jdc_block_end(const uint8_t *pb, uint32_t off, uint32_t flags) {
    g_jdc.bits += (uint64_t)((pb - s_blk_p) * 8) + off - s_blk_off;
    g_jdc.c[JD_BLOCKS]++;
    uint32_t nz = g_jdc.blk_nz;
    int h = nz == 0 ? 0 : nz <= 2 ? 1 : nz <= 5 ? 2 : nz <= 10 ? 3 : nz <= 20 ? 4 : nz <= 40 ? 5 : 6;
    g_jdc.nz_hist[h]++;
    if (flags == 0) {
        g_jdc.c[JD_BLK_ZEROAC]++;
    } else {
        g_jdc.cols_hist[__builtin_popcount(flags & 0xff)]++;
    }
}

static inline void jdc_capture(JPEGIMAGE *p, const int16_t *src, int qt) {
    g_jdc.c[JD_IDCT_BLOCKS]++;
    if (g_jdc.cap && g_jdc.cap_n < g_jdc.cap_max) {
        jdet_blk_t *b = &g_jdc.cap[g_jdc.cap_n++];
        memcpy(b->c, src, sizeof b->c);
        b->flags = p->u16MCUFlags;
        b->qt = (uint8_t)qt;
    }
}

#define JPEG_DET_COUNT(k)               (g_jdc.c[k]++)
#define JPEG_DET_ADD(k, v)              (g_jdc.c[k] += (uint32_t)(v))
#define JPEG_DET_ACSYM(us)              jdc_acsym(us)
#define JPEG_DET_COEF(zpos)             (g_jdc.c[JD_AC_COEF]++, g_jdc.blk_nz++)
#define JPEG_DET_BLOCK_BEGIN(pb, off)   (s_blk_p = (pb), s_blk_off = (off), g_jdc.blk_nz = 0)
#define JPEG_DET_BLOCK_END(pb, off, fl) jdc_block_end((pb), (off), (fl))
#define JPEG_DET_IDCT_IN(p, src, q)     jdc_capture((p), (src), (q))

#include "jpeg_hotpath.h"
#include "jpeg_variant_hooks.h"
#include "jpegdec/jpeg.inl"
#define JV_WANT_DISPATCH
#include "jpeg_color_m33.h"
