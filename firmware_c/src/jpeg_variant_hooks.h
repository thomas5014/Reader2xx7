// jpeg_variant_hooks.h -- include after jpegdec/JPEGDEC.h and jpeg_hotpath.h,
// immediately before jpegdec/jpeg.inl, then include jpeg_color_m33.h after
// it. Routes the 4:2:0 colour conversion and the IDCT through g_jv. The
// dispatch costs one load and branch per MCU / per block (~0.05 cycles/px).
#pragma once

#include "jpeg_variant.h"

static void jv_putmcu22(JPEGIMAGE *pJPEG, int x, int iPitch) __not_in_flash("jpeg");
// Keep the original converter out of line (as in the production copy, where
// DecodeJPEG is its only caller and it isn't inlined either), so "reference
// via dispatch" runs the same code as production.
static void JPEGPutMCU22(JPEGIMAGE *pJPEG, int x, int iPitch) __attribute__((noinline));

#define JPEG_PUTMCU22 jv_putmcu22
#define JPEG_IDCT(p, off, q) do { \
        if (g_jv.idct) JPEGIDCT_SIMD(p, off, q); else JPEGIDCT(p, off, q); \
    } while (0)
