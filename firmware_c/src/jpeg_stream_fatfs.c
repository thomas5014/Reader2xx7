// jpeg_stream_fatfs.c -- see jpeg_stream_fatfs.h.
//
// Reads go f_read() -> disk_read() -> diskio.c's 32 KB SRAM staging buffer
// -> memcpy into the window. A 32 KB refill at a 512-aligned offset is one
// or two contiguous runs of sectors (two when it straddles a cluster
// boundary), so one or two CMD18 multi-block reads. Sequential decoding
// always refills at the next 32 KB boundary, i.e. exactly one cluster.
// Backward f_lseek() walks the cluster chain from the start of the file
// (FF_USE_FASTSEEK 0); with 32 KB clusters that's one FAT entry per 32 KB,
// all in FatFs's cached FAT sector for files up to ~4 MB.
#include "jpeg_stream_fatfs.h"

#include <string.h>

#include "hardware/structs/m33.h"

static uint8_t s_win[JSF_WIN_SIZE] __attribute__((aligned(4)));

static int fat_read_at(void *ctx, uint32_t off, uint8_t *dst, uint32_t len, uint32_t *got) {
    FIL *f = (FIL *)ctx;
    UINT br = 0;
    *got = 0;
    if (f_tell(f) != off && f_lseek(f, off) != FR_OK) return -1;
    if (f_read(f, dst, len, &br) != FR_OK) return -1;
    *got = br;
    return 0;
}

static void sink_begin(void *ctx, int w, int rows) {
    jsf_t *v = (jsf_t *)ctx;
    strip_out_begin(v->band, w, rows);
}
static void sink_put(void *ctx, const uint16_t *src, int pitch, int x, int y, int w, int h) {
    (void)ctx;
    (void)strip_out_put(src, pitch, x, y, w, h); // its stop flag is the band end; jstream stops itself
}
static void sink_finish(void *ctx) {
    jsf_t *v = (jsf_t *)ctx;
    strip_out_finish(&v->dma);
}

int jsf_open(jsf_t *v, FATFS *fs, const char *path, JPEGCHECKPOINT *cp_store, int cp_capacity,
             int cp_interval) {
    memset(v, 0, sizeof *v);
    // jstream's cycle counts use the DWT counter
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
    if (f_open(fs, &v->f, path, FA_READ) != FR_OK) return JSTREAM_E_IO;
    v->f_open = true;
    jstream_src_t src = { fat_read_at, &v->f, (uint32_t)f_size(&v->f) };
    jstream_cfg_t cfg = { s_win, JSF_WIN_SIZE, JSF_WIN_ALIGN, cp_interval, cp_store, cp_capacity };
    int r = jstream_open(&v->js, jpeg_decode_shared_image(), &src, &cfg);
    if (r == JSTREAM_OK && v->js.w > STRIP_OUT_MAX_W) r = JSTREAM_E_UNSUPPORTED;
    if (r != JSTREAM_OK) jsf_close(v);
    return r;
}

int jsf_render(jsf_t *v, int top, int rows, uint16_t *band) {
    v->band = band;
    jstream_sink_t sink = { sink_begin, sink_put, sink_finish, v, NULL };
    return jstream_render(&v->js, top, rows, &sink);
}

void jsf_close(jsf_t *v) {
    if (v->js.img) jstream_close(&v->js);
    if (v->f_open) f_close(&v->f);
    v->f_open = false;
}
