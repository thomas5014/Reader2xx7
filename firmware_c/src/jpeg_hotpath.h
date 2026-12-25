// jpeg_hotpath.h -- include after jpegdec/JPEGDEC.h and immediately before
// jpegdec/jpeg.inl, in every translation unit that compiles the decoder.
//
// Runs the per-block/per-pixel decoder code and its lookup tables from SRAM
// instead of flash, so they stop competing with the PSRAM source/output data
// for the shared 16 KB XIP cache (decode time was measurably sensitive to
// unrelated code shifting the flash layout). GCC applies a section attribute
// from an earlier declaration to the later definition, so jpeg.inl itself
// stays unmodified by this. Verify with nm: these should sit at 0x200xxxxx.
#pragma once

#include "pico.h"

static int  DecodeJPEG(JPEGIMAGE *pJPEG) __not_in_flash("jpeg");
static int  JPEGDecodeMCU(JPEGIMAGE *pJPEG, int iMCU, int *iDCPredictor) __not_in_flash("jpeg");
static void JPEGIDCT(JPEGIMAGE *pJPEG, int iMCUOffset, int iQuantTable) __not_in_flash("jpeg") __attribute__((unused));
static void JPEGIDCT_SIMD(JPEGIMAGE *pJPEG, int iMCUOffset, int iQuantTable) __not_in_flash("jpeg");
static void JPEGPutMCU22(JPEGIMAGE *pJPEG, int x, int iPitch) __not_in_flash("jpeg");
static void JPEGPixelLE(uint16_t *pDest, int iY, int iCb, int iCr) __not_in_flash("jpeg");
static void JPEGPixel2LE(uint16_t *pDest, int iY1, int iY2, int iCb, int iCr) __not_in_flash("jpeg");

static const uint8_t  ucRangeTable[1024]  __attribute__((section(".data.jpeg_ucRange")));
static const uint16_t usRangeTableR[1024] __attribute__((section(".data.jpeg_usRangeR")));
static const uint16_t usRangeTableG[1024] __attribute__((section(".data.jpeg_usRangeG")));
static const uint16_t usRangeTableB[1024] __attribute__((section(".data.jpeg_usRangeB")));
