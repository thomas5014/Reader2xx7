// jpeg_prof.h -- JPEG decode profiling (diagnostic only). See jpeg_profile.c.
//
// jpeg_prof_decoder.c compiles a second, renamed (JPEGP_*) copy of the
// vendored decoder with cycle-counter probes around each DecodeJPEG() stage;
// the production copy in jpeg_decode.c stays uninstrumented and serves as the
// baseline. Nothing here is linked unless jpeg_profile_run() is called.
#pragma once

#include <stdint.h>

enum {
    // timed (DWT cycles) and counted
    JP_HUFF,     // JPEGDecodeMCU: Huffman/entropy decode, per 8x8 block
    JP_IDCT,     // JPEGIDCT: dequantization fused into IDCT pass 1, per block
    JP_COLOR,    // JPEGPutMCUxx: chroma upsampling + YCbCr->RGB565, per MCU
    JP_DRAW,     // draw callback, includes JP_PSRAMW/JP_SRAMW below
    JP_INPUT,    // JPEGGetMoreData: refill + 0xFF00 unstuffing of source data
    JP_PSRAMW,   // inside callback: copying strip rows into the PSRAM frame
    JP_SRAMW,    // inside callback: copying strip rows into SRAM scratch
    JP_NTIMED,
    // counted only
    JP_DCONLY = JP_NTIMED, // blocks with no AC coefficients (IDCT skipped)
    JP_MCU_ALL,  // MCUs entropy-decoded (incl. crop-skipped)
    JP_MCU_OUT,  // MCUs colour-converted into the strip buffer
    JP_NSLOTS
};

typedef struct {
    uint64_t cyc[JP_NSLOTS];
    uint32_t n[JP_NSLOTS];
} jprof_t;

extern jprof_t g_jprof;

void jpeg_profile_run(const char *name, const uint8_t *data, int size,
                      uint16_t *psram_frame, int frame_w, int frame_h);
