// jpeg_strip_dma.c -- see jpeg_strip_dma.h.
//
// Why: writing decoded rows into PSRAM through the cached XIP alias cost
// ~30 cycles/px (~25% of decode time, profiled), mostly the write-allocate /
// eviction traffic of the 16 KB XIP cache, which also evicts the compressed
// source the decoder is reading. Copying into SRAM costs ~1.5 cycles/px, and
// DMA to the uncached alias runs ~55-58 MB/s without touching the cache.
//
// Buffer ownership: strip s_cur is owned by the CPU (being filled); the other
// strip may be owned by the DMA (in flight). There is a single channel, and a
// new transfer only starts after the previous one completes, so by the time
// the CPU switches to the other strip its transfer has finished -- the CPU
// never writes into a strip the DMA is still reading.
//
// Cache coherency: the DMA writes PSRAM through the uncached alias, bypassing
// the XIP cache. Any line of the frame left in the cache from earlier would
// either be stale (a clean line: later cached reads, e.g. LVGL drawing the
// image, would see old pixels) or dirty (its eventual write-back would
// overwrite the DMA'd pixels). strip_out_begin() therefore cleans then
// invalidates the cache before the first transfer; nothing touches the frame
// through the cached alias again until decoding finishes. Whole-cache
// maintenance is ~4K line operations vs ~98K for a by-address pass over a
// 768 KB frame.
#include "jpeg_strip_dma.h"

#include <limits.h>
#include <string.h>

#include "hardware/dma.h"
#include "hardware/sync.h"
#include "hardware/xip_cache.h"
#include "hardware/regs/addressmap.h"
#include "hardware/structs/m33.h"

static uint16_t s_strip[2][STRIP_OUT_MAX_W * STRIP_OUT_MAX_H] __attribute__((aligned(4)));
static int s_ch = -1;
static int s_cur;
static uint8_t *s_dst;
static int s_w, s_clip_h;
static int s_ring_h;        // ring mode: rows in the ring (0: plain frame)
static strip_out_stats_t s_st;

static inline uint32_t cyc(void) { return m33_hw->dwt_cyccnt; }

static uint32_t wait_dma(void) {
    if (!dma_channel_is_busy(s_ch)) return 0;
    uint32_t t0 = cyc();
    dma_channel_wait_for_finish_blocking(s_ch);
    uint32_t c = cyc() - t0;
    s_st.wait_cyc += c;
    return c;
}

void strip_out_begin(uint16_t *frame, int img_w, int clip_h) {
    if (s_ch < 0) {
        s_ch = dma_claim_unused_channel(true);
        m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
        m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
    }
    dma_channel_wait_for_finish_blocking(s_ch);
    memset(&s_st, 0, sizeof s_st);
    s_w = img_w;
    s_clip_h = clip_h;
    s_ring_h = 0;
    s_cur = 0;

    uintptr_t a = (uintptr_t)frame;
    if (a >= XIP_BASE && a < XIP_NOCACHE_NOALLOC_BASE) {
        s_dst = (uint8_t *)(a - XIP_BASE + XIP_NOCACHE_NOALLOC_BASE);
        uint32_t t0 = cyc();
        xip_cache_clean_all();
        xip_cache_invalidate_all();
        s_st.cache_cyc = cyc() - t0;
    } else {
        s_dst = (uint8_t *)frame;
    }
}

void strip_out_begin_ring(uint16_t *frame, int img_w, int ring_rows) {
    strip_out_begin(frame, img_w, INT_MAX);
    s_ring_h = ring_rows;
}

static void start_dma(const void *src, void *dst, uint32_t bytes) {
    bool w32 = (((uintptr_t)dst | bytes) & 3) == 0; // odd image widths fall back to 16-bit
    dma_channel_config c = dma_channel_get_default_config(s_ch);
    channel_config_set_transfer_data_size(&c, w32 ? DMA_SIZE_32 : DMA_SIZE_16);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, true);
    __dmb(); // strip contents written by the CPU are visible before the DMA reads them
    dma_channel_configure(s_ch, &c, dst, src, w32 ? bytes / 4 : bytes / 2, true);
}

bool strip_out_put(const uint16_t *src, int src_pitch, int x, int y, int w_used, int h) {
    int rows = h;
    if (y + rows > s_clip_h) rows = s_clip_h - y;
    if (rows < 0) rows = 0;

    uint16_t *buf = s_strip[s_cur];
    for (int r = 0; r < rows; r++)
        memcpy(&buf[r * s_w + x], &src[r * src_pitch], (size_t)w_used * sizeof(uint16_t));
    s_st.px_written += (uint32_t)rows * (uint32_t)w_used;

    bool row_done = x + w_used >= s_w;
    if (row_done && rows > 0) {
        uint32_t bytes = (uint32_t)rows * (uint32_t)s_w * 2;
        wait_dma(); // previous row's transfer, from the other strip
        if (s_ring_h && y + rows > s_ring_h) { // ring wrap inside this MCU row
            int n1 = s_ring_h - y;
            start_dma(buf, s_dst + (size_t)y * s_w * 2, (uint32_t)n1 * (uint32_t)s_w * 2);
            wait_dma();
            start_dma(buf + (size_t)n1 * s_w, s_dst, bytes - (uint32_t)n1 * (uint32_t)s_w * 2);
        } else {
            start_dma(buf, s_dst + (size_t)y * s_w * 2, bytes);
        }
        s_st.transfers++;
        s_st.bytes += bytes;
        if (y + rows > s_st.max_bottom) s_st.max_bottom = y + rows;
        s_cur ^= 1;
    }
    return !(row_done && y + h >= s_clip_h);
}

void strip_out_finish(strip_out_stats_t *stats) {
    s_st.final_wait_cyc = wait_dma();
    __dmb();
    *stats = s_st;
}
