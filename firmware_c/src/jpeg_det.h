// jpeg_det.h -- detail profiling of the entropy decoder, IDCT and input
// refill (jpeg_profile.c). Two decoder copies fill these:
//   JPEGP_* (jpeg_prof_decoder.c): cycle laps at block/call granularity only,
//            so timing is barely disturbed (a few DWT reads per ~1000-cycle block);
//   JPEGC_* (jpeg_count_decoder.c): event counters/histograms and a capture of
//            every IDCT input block; never timed (per-symbol counting would
//            distort a ~20-cycle Huffman symbol).
// The probe sites are macros in jpegdec/jpeg.inl that are empty elsewhere.
#pragma once

#include <stdint.h>

enum {
    JD_T_SETUP,      // JPEGDecodeMCU entry: state load, reservoir reload, 128-byte zero fill
    JD_T_DC,         // DC Huffman + magnitude + prediction
    JD_T_AC,         // AC loop to EOB / coefficient 63, state write-back
    JD_T_IDCT1,      // IDCT setup + pass 1 (columns, dequantisation fused)
    JD_T_IDCT2,      // IDCT pass 2 (rows) + output range-limit/store
    JD_T_IN_MOVE,    // JPEGGetMoreData: move unread VLC bytes to buffer start
    JD_T_IN_READ,    // pfnRead: memcpy of compressed data from PSRAM
    JD_T_IN_FILTER,  // JPEGFilter: drop 0xFF00 stuffing / markers
    JD_NLAP
};

typedef struct {
    uint32_t cyc[JD_NLAP];
} jdet_lap_t;

extern jdet_lap_t g_jdl;

enum {
    JD_BLOCKS, JD_BLK_ZEROAC,
    JD_RELOAD_ENTRY, JD_RELOAD_DC, JD_RELOAD_AC_TOP, JD_RELOAD_AC_BOT,
    JD_DC_LONG, JD_DC_NONZERO, JD_DC_PRECOMP, JD_DC_EXTRA,
    JD_AC_11BIT, JD_AC_SYMS, JD_AC_LONG, JD_AC_EOB, JD_AC_ZRL, JD_AC_COEF,
    JD_IDCT_BLOCKS,
    JD_P1_COLS, JD_P1_HALF, JD_P1_HALF_ODD2, JD_P1_FULL, JD_P1_R4, JD_P1_R6, JD_P1_R5, JD_P1_R7,
    JD_P2_R2, JD_P2_R4, JD_P2_FULL,
    JD_IN_CALLS, JD_IN_BYTES, JD_FF_TOTAL, JD_FF_MARKER,
    JD_NCOUNT
};

// One captured IDCT input block (132 bytes; c[] 4-byte aligned).
typedef struct {
    int16_t c[64];   // dequantisation-ready coefficients, natural order
    uint16_t flags;  // u16MCUFlags (occupied columns, highest coefficient index << 8)
    uint8_t qt;      // quantisation table number
    uint8_t pad;
} jdet_blk_t;

typedef struct {
    uint32_t c[JD_NCOUNT];
    uint32_t codelen[17];  // AC Huffman code length (bits), all symbols incl. EOB/ZRL
    uint32_t ssss[16];     // AC magnitude category of coefficient symbols (excl. EOB/ZRL)
    uint32_t fit[4];       // coefficient symbols with code length + SSSS <= 10 / 12 / 14 / 16 bits
    uint32_t nz_hist[7];   // stored AC coefficients per block: 0, 1-2, 3-5, 6-10, 11-20, 21-40, 41+
    uint32_t cols_hist[9]; // occupied columns per block with AC data (1..8)
    uint64_t bits;         // entropy-coded bits consumed by JPEGDecodeMCU
    uint32_t blk_nz;       // per-block scratch
    jdet_blk_t *cap;       // IDCT input capture (PSRAM), or NULL
    uint32_t cap_max, cap_n;
} jdet_cnt_t;

extern jdet_cnt_t g_jdc;

// IDCT replay kinds (jpegv_replay_idct, jpeg_var_decoder.c).
enum { JR_EMPTY, JR_FULL, JR_P1, JR_P2, JR_P1_NODQ, JR_N };
