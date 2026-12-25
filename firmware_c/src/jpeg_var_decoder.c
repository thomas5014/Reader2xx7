// jpeg_var_decoder.c -- uninstrumented copy of the vendored JPEGDEC decoder
// with the 4:2:0 colour conversion and IDCT routed through the g_jv variant
// selection (jpeg_variant.h), for baseline timing of each variant in
// jpeg_profile.c. Public API renamed JPEG_* -> JPEGV_*. Same SRAM hot-path
// placement as the production copy (jpeg_decode.c). JV_C_REF/JV_I_REF
// runs the original JPEGDEC code paths and serves as the reference.
#define __LINUX__

#define JPEG_openRAM          JPEGV_openRAM
#define JPEG_openFile         JPEGV_openFile
#define JPEG_getLastError     JPEGV_getLastError
#define JPEG_getWidth         JPEGV_getWidth
#define JPEG_getHeight        JPEGV_getHeight
#define JPEG_getOrientation   JPEGV_getOrientation
#define JPEG_getBpp           JPEGV_getBpp
#define JPEG_getSubSample     JPEGV_getSubSample
#define JPEG_hasThumb         JPEGV_hasThumb
#define JPEG_getThumbWidth    JPEGV_getThumbWidth
#define JPEG_getThumbHeight   JPEGV_getThumbHeight
#define JPEG_setPixelType     JPEGV_setPixelType
#define JPEG_setMaxOutputSize JPEGV_setMaxOutputSize
#define JPEG_decode           JPEGV_decode
#define JPEG_decodeDither     JPEGV_decodeDither
#define JPEG_close            JPEGV_close
#define JPEG_setCropArea      JPEGV_setCropArea
#define JPEG_getCropArea      JPEGV_getCropArea
#define JPEG_setFramebuffer   JPEGV_setFramebuffer
#define iBitMasks             iBitMasksV

#include "jpegdec/JPEGDEC.h"
#include "jpeg_hotpath.h"
#include "jpeg_variant_hooks.h"
// This copy only: JPEGFilter in SRAM, for jpegv_filter_sram below.
static int JPEGFilter(uint8_t *pBuf, uint8_t *d, int iLen, uint8_t *bFF) __not_in_flash("jpeg");

// Entropy-decoder / input variants (items 1, 3, 4, 5), selected at run time
// through two function pointers called per block / per input refill:
//   JPEGDecodeMCU_body(.., bFused, bStrdZero, bZzSram) -> 8 SRAM instances
//   JPEGGetMoreData_body(.., bWord)                     -> 2 SRAM instances
// The production copy inlines JPEGGetMoreData into DecodeJPEG (SRAM) and calls
// JPEGDecodeMCU directly; the pointer calls here cost the same in every
// configuration, so they compare against each other (and the jent "base" row
// shows their overhead against production).
#define JPEG_MCU_BODIES
#define JPEG_INPUT_BODIES
#define JPEG_WANT_FUSED 1
typedef int (*jv_mcu_fn_t)(JPEGIMAGE *, int, int *);
typedef void (*jv_gmd_fn_t)(JPEGIMAGE *);
#define JV_MCU_DECL(n) static int jv_mcu_##n(JPEGIMAGE *, int, int *) __not_in_flash("jpeg") __attribute__((noinline));
JV_MCU_DECL(0) JV_MCU_DECL(1) JV_MCU_DECL(2) JV_MCU_DECL(3)
JV_MCU_DECL(4) JV_MCU_DECL(5) JV_MCU_DECL(6) JV_MCU_DECL(7)
static void jv_gmd_0(JPEGIMAGE *) __not_in_flash("jpeg") __attribute__((noinline));
static void jv_gmd_1(JPEGIMAGE *) __not_in_flash("jpeg") __attribute__((noinline));
static jv_mcu_fn_t s_jv_mcu = jv_mcu_0;
static jv_gmd_fn_t s_jv_gmd = jv_gmd_0;
static int JPEGDecodeMCU(JPEGIMAGE *, int, int *) __attribute__((unused));
#define JPEG_DECODEMCU s_jv_mcu
#define JPEG_GETMOREDATA s_jv_gmd
#include "jpegdec/jpeg.inl"

// index = bFused << 2 | bStrdZero << 1 | bZzSram
#define JV_MCU_DEF(n) \
    static int jv_mcu_##n(JPEGIMAGE *p, int iMCU, int *pred) { \
        return JPEGDecodeMCU_body(p, iMCU, pred, ((n) >> 2) & 1, ((n) >> 1) & 1, (n) & 1); }
JV_MCU_DEF(0) JV_MCU_DEF(1) JV_MCU_DEF(2) JV_MCU_DEF(3)
JV_MCU_DEF(4) JV_MCU_DEF(5) JV_MCU_DEF(6) JV_MCU_DEF(7)
static void jv_gmd_0(JPEGIMAGE *p) { JPEGGetMoreData_body(p, 0); }
static void jv_gmd_1(JPEGIMAGE *p) { JPEGGetMoreData_body(p, 1); }
static const jv_mcu_fn_t k_jv_mcu[8] = { jv_mcu_0, jv_mcu_1, jv_mcu_2, jv_mcu_3,
                                          jv_mcu_4, jv_mcu_5, jv_mcu_6, jv_mcu_7 };

void jpegv_set_entropy(int fused, int strd_zero, int zz_sram, int word_filter) {
    s_jv_mcu = k_jv_mcu[(fused ? 4 : 0) | (strd_zero ? 2 : 0) | (zz_sram ? 1 : 0)];
    s_jv_gmd = word_filter ? jv_gmd_1 : jv_gmd_0;
}
#define JV_WANT_DISPATCH
#include "jpeg_color_m33.h"

// ---------------------------------------------------------------------------
// Benchmarks for jpeg_profile.c's detail profile (not used by decoding).
#include "hardware/structs/m33.h"
#include "jpeg_det.h"

// Replays captured IDCT input blocks through compile-time variants of the
// production IDCT (SIMD output stage): full, pass 1 only, pass 2 only (run
// on pass-1 output), pass 1 without the dequantisation multiplies, and an
// empty call (per-call/loop overhead, subtracted by the caller). Blocks are
// in SRAM, so this is the IDCT without PSRAM/DMA contention.
uint32_t __not_in_flash("jpeg") __attribute__((noinline))
jpegv_replay_idct(JPEGIMAGE *p, jdet_blk_t *blk, int n, int kind) {
    int16_t *save = p->sMCUs;
    uint32_t t0 = m33_hw->dwt_cyccnt;
#define JR_LOOP(passes, nodq)                                          \
    for (int i = 0; i < n; i++) {                                      \
        p->sMCUs = blk[i].c;                                           \
        p->u16MCUFlags = blk[i].flags;                                 \
        JPEGIDCT_body(p, 0, blk[i].qt, 1, (passes), (nodq));           \
    }
    switch (kind) {
        case JR_EMPTY:   JR_LOOP(0, 0); break;
        case JR_FULL:    JR_LOOP(3, 0); break;
        case JR_P1:      JR_LOOP(1, 0); break;
        case JR_P2:      JR_LOOP(2, 0); break;
        case JR_P1_NODQ: JR_LOOP(1, 1); break;
        default: break;
    }
#undef JR_LOOP
    uint32_t t = m33_hw->dwt_cyccnt - t0;
    p->sMCUs = save;
    return t;
}

// The original JPEGFilter, compiled into SRAM (this copy's declaration
// below jpeg.inl's includes adds the section), for the filter comparison.
int __not_in_flash("jpeg") __attribute__((noinline))
jpegv_filter_sram(uint8_t *src, uint8_t *dst, int len, uint8_t *bFF) {
    return JPEGFilter(src, dst, len, bFF);
}

// The word-at-a-time JPEGFilter as built into jpeg.inl (JPEGFilter_body with
// bWord = 1, using JPEGFFBytes = UADD8 + SEL), in SRAM.
int __not_in_flash("jpeg") __attribute__((noinline))
jpegv_filter_fast(uint8_t *pBuf, uint8_t *d, int iLen, uint8_t *bFF) {
    return JPEGFilter_body(pBuf, d, iLen, bFF, 1);
}

// Fused-table build cost for the image open in p (built at open time anyway;
// this rebuilds them from the 10-bit tables and times it). *n_tables = fused
// tables built.
uint32_t jpegv_time_fused_build(JPEGIMAGE *p, int *n_tables) {
    uint32_t t0 = m33_hw->dwt_cyccnt;
    JPEGMakeFusedAC(p);
    uint32_t t = m33_hw->dwt_cyccnt - t0;
    int n = 0;
    for (int i = 0; i < 4; i++) n += cFusedSlot[i] >= 0;
    if (n_tables) *n_tables = n;
    return t;
}
