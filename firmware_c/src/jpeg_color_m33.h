// jpeg_color_m33.h -- alternative 4:2:0 (2x2) YCbCr -> RGB565 little-endian
// converters for the vendored JPEGDEC. Include after jpegdec/jpeg.inl (uses
// JPEGIMAGE, usRangeTable*, JPEGPutMCU22). Also builds on a host compiler
// (intrinsics emulated below) so tools/jpeg_color_test.c can check it
// exhaustively against the original JPEGPixel2LE.
//
// Exactness. The original computes, per channel, with Y pre-scaled by 4096:
//     idx = ((Y << 12) + t) >> 12          (t = 7258*Cb', -1409*Cb'-2925*Cr' or 5742*Cr')
//         = Y + (t >> 12)                  (Y << 12 has no fraction bits)
//     out = range_table[idx & 0x3ff]       = clamp(idx, 0, 255) >> 3 (or >> 2 for green)
// idx always lies in [-227, 480], so the 10-bit wrap never aliases. Every
// variant below computes clamp(Y + (t >> 12), 0, 255) exactly, so all of them
// are bit-identical to the original.
//
// Only full-width MCUs (x + 16 <= pitch) with an even pitch, a 4-byte-aligned
// destination, RGB565 LE output and no scaling take the new paths; anything
// else goes to the original JPEGPutMCU22, which handles the right-edge clip.
#pragma once

#include <stdint.h>

#ifndef JV_HOT
#define JV_HOT __not_in_flash("jpeg")
#endif
#define JV_INLINE static inline __attribute__((always_inline))

typedef uint32_t jv_u32a __attribute__((may_alias, aligned(4)));

#if defined(__ARM_FEATURE_SIMD32)
#include <arm_acle.h>
#else
// Host emulation of the Armv8-M DSP instructions used (same semantics).
static inline int32_t jv_sat(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }
static inline uint32_t jv_lanes(int32_t lo, int32_t hi) { return ((uint32_t)lo & 0xffff) | ((uint32_t)hi << 16); }
static inline uint32_t __sadd16(uint32_t a, uint32_t b) {
    return jv_lanes((int16_t)a + (int16_t)b, (int16_t)(a >> 16) + (int16_t)(b >> 16));
}
#define __usat16(a, n) jv_lanes(jv_sat((int16_t)(a), 0, (1 << (n)) - 1), jv_sat((int16_t)((a) >> 16), 0, (1 << (n)) - 1))
#define __ssat16(a, n) jv_lanes(jv_sat((int16_t)(a), -(1 << ((n) - 1)), (1 << ((n) - 1)) - 1), \
                                jv_sat((int16_t)((a) >> 16), -(1 << ((n) - 1)), (1 << ((n) - 1)) - 1))
static inline uint32_t __uxtb16(uint32_t a) { return a & 0x00ff00ffu; }
static inline uint32_t __ror(uint32_t a, uint32_t n) { return (a >> n) | (a << (32 - n)); }
static inline int32_t __smlad(uint32_t a, uint32_t b, int32_t acc) {
    return acc + (int16_t)a * (int16_t)b + (int16_t)(a >> 16) * (int16_t)(b >> 16);
}
#endif

// Pack the low halves of two values into one register (compiles to PKHBT).
JV_INLINE uint32_t jv_pk(int32_t lo, int32_t hi) {
    return ((uint32_t)lo & 0xffffu) | ((uint32_t)hi << 16);
}

// --- per-pair converters (2 horizontally adjacent px sharing Cb/Cr) --------
// Same arguments as JPEGPixel2LE: Y values pre-shifted << 12, raw Cb/Cr.

// Original table maths (copy of JPEGPixel2LE), for forced inlining.
JV_INLINE uint32_t jv_pair_tbl(int iY1, int iY2, int iCb, int iCr) {
    int iCBB = 7258 * (iCb - 0x80);
    int iCBG = -1409 * (iCb - 0x80);
    int iCRG = -2925 * (iCr - 0x80);
    int iCRR = 5742 * (iCr - 0x80);
    uint32_t p1 = usRangeTableB[((iCBB + iY1) >> 12) & 0x3ff]
                | usRangeTableG[((iCBG + iCRG + iY1) >> 12) & 0x3ff]
                | usRangeTableR[((iCRR + iY1) >> 12) & 0x3ff];
    uint32_t p2 = usRangeTableB[((iCBB + iY2) >> 12) & 0x3ff]
                | usRangeTableG[((iCBG + iCRG + iY2) >> 12) & 0x3ff]
                | usRangeTableR[((iCRR + iY2) >> 12) & 0x3ff];
    return p1 | (p2 << 16);
}

// Upstream's HAS_SIMD JPEGPixel2LE with its two bugs fixed:
//  1. Cb' | (Cr' << 16) let a negative Cb' sign-extend over the Cr' lane
//     (wrong green whenever Cb < 128) -> pack with jv_pk.
//  2. The >> 14 / >> 15 were logical shifts of uint32_t, so a negative
//     channel left high bits that were then ORed into the other pixel's lane
//     -> arithmetic shifts, then pack.
// (Y << 12 + t) >> 14 == (Y + (t >> 12)) >> 2, so this matches the tables.
JV_INLINE uint32_t jv_pair_simd(int iY1, int iY2, int iCb, int iCr) {
    iCb -= 0x80;
    iCr -= 0x80;
    const uint32_t kG = 0xf493fa7fu;  // lanes (-1409, -2925)
    uint32_t cbcr = jv_pk(iCb, iCr);
    int32_t g1 = __smlad(cbcr, kG, iY1) >> 14;
    int32_t g2 = __smlad(cbcr, kG, iY2) >> 14;
    int32_t b1 = (iY1 + 7258 * iCb) >> 15;
    int32_t b2 = (iY2 + 7258 * iCb) >> 15;
    int32_t r1 = (iY1 + 5742 * iCr) >> 15;
    int32_t r2 = (iY2 + 5742 * iCr) >> 15;
    uint32_t g = (uint32_t)__usat16(jv_pk(g1, g2), 6) << 5;
    uint32_t b = (uint32_t)__usat16(jv_pk(b1, b2), 5);
    uint32_t r = (uint32_t)__usat16(jv_pk(r1, r2), 5) << 11;
    return r | g | b;
}

static void JV_HOT __attribute__((noinline, unused))
jv_pair_simd_call(uint16_t *d, int iY1, int iY2, int iCb, int iCr) {
    *(jv_u32a *)d = jv_pair_simd(iY1, iY2, iCb, iCr);
}

enum { JV_PAIR_TBL_INL, JV_PAIR_SIMD_CALL, JV_PAIR_SIMD_INL };

JV_INLINE void jv_pair_put(uint16_t *d, int y1, int y2, int cb, int cr, const int kind) {
    if (kind == JV_PAIR_TBL_INL)        *(jv_u32a *)d = jv_pair_tbl(y1, y2, cb, cr);
    else if (kind == JV_PAIR_SIMD_CALL) jv_pair_simd_call(d, y1, y2, cb, cr);
    else                                *(jv_u32a *)d = jv_pair_simd(y1, y2, cb, cr);
}

// MCU layout in pJPEG->sMCUs (bytes, IDCT output): Y blocks TL/TR/BL/BR at
// 0/128/256/384, 8 bytes per row; Cb at 512, Cr at 640, 8x8 each. Quadrant
// (qx, qy) of the 16x16 MCU uses chroma columns 4qx..4qx+3, rows 4qy..4qy+3.
JV_INLINE void jv_pairs_quadrant(uint16_t *out, int pitch, const uint8_t *pY,
                                 const uint8_t *pCb, const uint8_t *pCr, const int kind) {
    for (int r = 0; r < 4; r++) {  // chroma row r -> luma rows 2r, 2r+1
        for (int c = 0; c < 4; c++) {
            int cb = pCb[c], cr = pCr[c];
            jv_pair_put(out + 2 * c, pY[2 * c] << 12, pY[2 * c + 1] << 12, cb, cr, kind);
            jv_pair_put(out + pitch + 2 * c, pY[2 * c + 8] << 12, pY[2 * c + 9] << 12, cb, cr, kind);
        }
        pY += 16; pCb += 8; pCr += 8; out += 2 * pitch;
    }
}

JV_INLINE void jv_pairs_mcu(JPEGIMAGE *pJPEG, int x, int pitch, const int kind) {
    uint16_t *out = &pJPEG->usPixels[x];
    const uint8_t *pY = (const uint8_t *)pJPEG->sMCUs;
    const uint8_t *pCb = pY + 512, *pCr = pY + 640;
    jv_pairs_quadrant(out,                 pitch, pY,       pCb,      pCr,      kind);
    jv_pairs_quadrant(out + 8,             pitch, pY + 128, pCb + 4,  pCr + 4,  kind);
    jv_pairs_quadrant(out + 8 * pitch,     pitch, pY + 256, pCb + 32, pCr + 32, kind);
    jv_pairs_quadrant(out + 8 * pitch + 8, pitch, pY + 384, pCb + 36, pCr + 36, kind);
}

// --- 2x2 group converters: chroma terms computed once per 4 pixels ----------

// Table lookups, terms shared by the 2x2 group, two 32-bit paired stores.
JV_INLINE uint32_t jv_px_tbl(int y, int tb, int tg, int tr) {
    y <<= 12;
    return usRangeTableB[((tb + y) >> 12) & 0x3ff]
         | usRangeTableG[((tg + y) >> 12) & 0x3ff]
         | usRangeTableR[((tr + y) >> 12) & 0x3ff];
}

JV_INLINE void jv_tbl_quadrant(uint16_t *out, int pitch, const uint8_t *pY,
                               const uint8_t *pCb, const uint8_t *pCr) {
    for (int r = 0; r < 4; r++) {
        for (int c = 0; c < 4; c++) {
            int cb = pCb[c] - 0x80, cr = pCr[c] - 0x80;
            int tb = 7258 * cb, tg = -1409 * cb - 2925 * cr, tr = 5742 * cr;
            *(jv_u32a *)(out + 2 * c) =
                jv_px_tbl(pY[2 * c], tb, tg, tr) | (jv_px_tbl(pY[2 * c + 1], tb, tg, tr) << 16);
            *(jv_u32a *)(out + pitch + 2 * c) =
                jv_px_tbl(pY[2 * c + 8], tb, tg, tr) | (jv_px_tbl(pY[2 * c + 9], tb, tg, tr) << 16);
        }
        pY += 16; pCb += 8; pCr += 8; out += 2 * pitch;
    }
}

// Lane SIMD. Per chroma sample k the three terms are reduced once to
// T = t >> 12 (in [-227, 225]); then for two pixels at a time, in 16-bit lanes:
//     v = USAT16(SADD16(Y, T), 8) = clamp(Y + T, 0, 255)   (per channel)
// and the RGB565 fields are (vB >> 3), (vG >> 2) << 5, (vR >> 3) << 11, taken
// with one shifted AND each. Lanes hold pixels (0,2) and (1,3) of a 4-pixel
// run (UXTB16 / UXTB16 ROR 8 of one 32-bit Y load), whose chroma samples are
// (k, k+1) in both cases; PKHBT/PKHTB re-pair them as (0,1),(2,3) for the
// stores.
JV_INLINE void jv_terms2(int cb0, int cr0, int cb1, int cr1,
                         uint32_t *TB, uint32_t *TG, uint32_t *TR) {
    cb0 -= 0x80; cr0 -= 0x80; cb1 -= 0x80; cr1 -= 0x80;
    *TB = jv_pk((7258 * cb0) >> 12, (7258 * cb1) >> 12);
    *TG = jv_pk((-1409 * cb0 - 2925 * cr0) >> 12, (-1409 * cb1 - 2925 * cr1) >> 12);
    *TR = jv_pk((5742 * cr0) >> 12, (5742 * cr1) >> 12);
}

JV_INLINE uint32_t jv_565_lanes(uint32_t y2, uint32_t TB, uint32_t TG, uint32_t TR) {
    uint32_t b = __usat16(__sadd16(y2, TB), 8);
    uint32_t g = __usat16(__sadd16(y2, TG), 8);
    uint32_t r = __usat16(__sadd16(y2, TR), 8);
    return ((b >> 3) & 0x001f001fu) | ((g << 3) & 0x07e007e0u) | ((r << 8) & 0xf800f800u);
}

JV_INLINE void jv_quad4(uint32_t yw, uint32_t TB, uint32_t TG, uint32_t TR, jv_u32a *dst) {
    uint32_t pa = jv_565_lanes(__uxtb16(yw), TB, TG, TR);              // px 0, 2
    uint32_t pb = jv_565_lanes(__uxtb16(__ror(yw, 8)), TB, TG, TR);    // px 1, 3
    dst[0] = (pa & 0xffffu) | (pb << 16);                               // px 0, 1
    dst[1] = (pb & 0xffff0000u) | (pa >> 16);                           // px 2, 3
}

JV_INLINE void jv_simd_quadrant(uint16_t *out, int pitch, const uint8_t *pY,
                                const uint8_t *pCb, const uint8_t *pCr) {
    for (int r = 0; r < 4; r++) {
        uint32_t TB, TG, TR;
        jv_terms2(pCb[0], pCr[0], pCb[1], pCr[1], &TB, &TG, &TR);
        jv_quad4(*(const jv_u32a *)(pY + 0), TB, TG, TR, (jv_u32a *)(out + 0));
        jv_quad4(*(const jv_u32a *)(pY + 8), TB, TG, TR, (jv_u32a *)(out + pitch + 0));
        jv_terms2(pCb[2], pCr[2], pCb[3], pCr[3], &TB, &TG, &TR);
        jv_quad4(*(const jv_u32a *)(pY + 4), TB, TG, TR, (jv_u32a *)(out + 4));
        jv_quad4(*(const jv_u32a *)(pY + 12), TB, TG, TR, (jv_u32a *)(out + pitch + 4));
        pY += 16; pCb += 8; pCr += 8; out += 2 * pitch;
    }
}

#define JV_QUADRANTS(fn, pJPEG, x, pitch) do { \
        uint16_t *out_ = &(pJPEG)->usPixels[x]; \
        const uint8_t *pY_ = (const uint8_t *)(pJPEG)->sMCUs; \
        const uint8_t *pCb_ = pY_ + 512, *pCr_ = pY_ + 640; \
        fn(out_,                     (pitch), pY_,       pCb_,      pCr_); \
        fn(out_ + 8,                 (pitch), pY_ + 128, pCb_ + 4,  pCr_ + 4); \
        fn(out_ + 8 * (pitch),       (pitch), pY_ + 256, pCb_ + 32, pCr_ + 32); \
        fn(out_ + 8 * (pitch) + 8,   (pitch), pY_ + 384, pCb_ + 36, pCr_ + 36); \
    } while (0)

// --- MCU-level entry points ---------------------------------------------------
// Out of line, like the original JPEGPutMCU22, so the variants don't change
// register allocation in DecodeJPEG and the comparison isolates the converter.
#define JV_NOINL __attribute__((noinline, unused))  // unused: each TU uses a subset

static void JV_HOT JV_NOINL jv_put22_inline(JPEGIMAGE *p, int x, int pitch)    { jv_pairs_mcu(p, x, pitch, JV_PAIR_TBL_INL); }
static void JV_HOT JV_NOINL jv_put22_simd_pair(JPEGIMAGE *p, int x, int pitch) { jv_pairs_mcu(p, x, pitch, JV_PAIR_SIMD_CALL); }
static void JV_HOT JV_NOINL jv_put22_simd_inl(JPEGIMAGE *p, int x, int pitch)  { jv_pairs_mcu(p, x, pitch, JV_PAIR_SIMD_INL); }
static void JV_HOT JV_NOINL jv_put22_2x2_tbl(JPEGIMAGE *p, int x, int pitch)   { JV_QUADRANTS(jv_tbl_quadrant, p, x, pitch); }
static void JV_HOT JV_NOINL jv_put22_2x2_simd(JPEGIMAGE *p, int x, int pitch)  { JV_QUADRANTS(jv_simd_quadrant, p, x, pitch); }

JV_INLINE int jv_fast_ok(JPEGIMAGE *p, int x, int pitch) {
    return p->ucPixelType == RGB565_LITTLE_ENDIAN
        && (p->iOptions & (JPEG_SCALE_HALF | JPEG_SCALE_QUARTER | JPEG_SCALE_EIGHTH)) == 0
        && x + 16 <= pitch && (pitch & 1) == 0
        && ((uintptr_t)&p->usPixels[x] & 3) == 0;
}

// Production entry (jpeg_decode.c, JPEG_FAST_PATH): the fastest measured
// pixel-identical converter for full MCUs, the original for edge MCUs.
static void JV_HOT JV_NOINL jv_put22_fast(JPEGIMAGE *p, int x, int pitch) {
    if (jv_fast_ok(p, x, pitch))
        jv_put22_2x2_simd(p, x, pitch);
    else
        JPEGPutMCU22(p, x, pitch);
}

#ifdef JV_WANT_DISPATCH
// Runtime-selected (benchmarking): see jpeg_variant_hooks.h.
static void JV_HOT JV_NOINL jv_putmcu22(JPEGIMAGE *p, int x, int pitch) {
    unsigned v = g_jv.color;
    if (v == JV_C_REF || !jv_fast_ok(p, x, pitch)) {
        JPEGPutMCU22(p, x, pitch);
        return;
    }
    switch (v) {
        case JV_C_INLINE:        jv_put22_inline(p, x, pitch);    break;
        case JV_C_SIMD_PAIR:     jv_put22_simd_pair(p, x, pitch); break;
        case JV_C_SIMD_PAIR_INL: jv_put22_simd_inl(p, x, pitch);  break;
        case JV_C_2X2_TBL:       jv_put22_2x2_tbl(p, x, pitch);   break;
        default:                 jv_put22_2x2_simd(p, x, pitch);  break;
    }
}
#endif
