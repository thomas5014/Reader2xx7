// jpeg_variant.h -- runtime selection of alternative 4:2:0 colour-conversion
// and IDCT output-stage implementations, for benchmarking (jpeg_profile.c).
// Only the decoder copies built with jpeg_variant_hooks.h consult this. The
// production decoder (jpeg_decode.c) selects its path at compile time
// (JPEG_FAST_PATH); JV_C_REF/JV_I_REF here is the original code reference.
#pragma once

#include <stdint.h>

enum {
    JV_C_REF = 0,        // original JPEGPutMCU22 + out-of-line table JPEGPixel2LE
    JV_C_INLINE,         // same table maths, JPEGPixel2LE forced inline
    JV_C_SIMD_PAIR,      // fixed upstream HAS_SIMD JPEGPixel2LE (SMLAD/USAT16), called
    JV_C_SIMD_PAIR_INL,  // same, forced inline
    JV_C_2X2_TBL,        // chroma terms once per 2x2 group, table lookups
    JV_C_2X2_SIMD,       // chroma terms once per 2x2 group, 2 px per lane op, no tables
    JV_C_N
};

enum { JV_I_REF = 0, JV_I_SIMD, JV_I_N };

typedef struct {
    uint8_t color;  // JV_C_*
    uint8_t idct;   // JV_I_*
} jv_sel_t;

extern jv_sel_t g_jv;
