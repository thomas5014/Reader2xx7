// nt35510.h -- C port of micropython_easychecks/display_check1.py's NT35510
// driver core (bit-banged bus path only -- PIO/DMA fast path is a separate,
// later addition once this is verified working on real hardware).
//
// Pin mapping (matches the Python driver exactly, do not change without
// updating the physical wiring): DB0-DB15 = GPIO15..GPIO0 (reversed), so
// every command/data value written to the bus goes through nt35510_rev16()
// before being placed on GPIO0-15. WR=GPIO17, DC=GPIO18, CS=GPIO19,
// RST=GPIO16.
#pragma once

#include <stdint.h>
#include <stdbool.h>

void nt35510_init(void);
void nt35510_fill_rect(int x, int y, int width, int height, uint16_t color);
void nt35510_fill(uint16_t color);
// buf: width*height RGB565 pixels, native (little-endian) order -- same
// buffer format as MyFrameBuffer/framebuf.RGB565 in the Python driver.
void nt35510_draw_buf(int x, int y, int width, int height, const uint16_t *buf);

// Same as draw_buf but via PIO + DMA (blocking): CPU-free during the burst,
// ~17 ms for a full screen in the Python driver. Needs no alignment.
void nt35510_draw_buf_dma(int x, int y, int width, int height, const uint16_t *buf);

// Checks if nt35510_draw_buf_dma has finished polling and end sequence if true
bool nt35510_draw_buf_dma_poll(void);

// One window filled from two buffers back to back (b1: n1 px, then b2: n2
// px) by chained DMA -- a viewport wrapping around a ring buffer. Non-
// blocking like nt35510_draw_buf_dma(); finish with nt35510_draw_buf_dma_poll().
void nt35510_draw_buf2_dma(int x, int y, int width, int height,
                           const uint16_t *b1, uint32_t n1, const uint16_t *b2, uint32_t n2);

// A draw_buf_dma/draw_buf2_dma transfer is in flight (poll hasn't completed it).
bool nt35510_draw_buf_dma_busy(void);
// Pause/resume an in-flight panel DMA (no-op if none). Wrap SD reads with
// these: panel reads from PSRAM otherwise starve the SDIO RX DMA.
void nt35510_dma_pause(void);
void nt35510_dma_resume(void);
void nt35510_dma_pause_stats(uint32_t *count, uint64_t *us);
// External feed (see nt35510.c): window + PIO started, caller DMAs w*h/2
// words into *fifo paced by *dreq, then calls nt35510_feed_end().
bool nt35510_feed_begin(int x, int y, int width, int height, volatile uint32_t **fifo, unsigned *dreq);
void nt35510_feed_end(void);
bool nt35510_feed_txstall_take(void);

// PIO bus timing for the DMA paths (see nt35510.c): NT35510_BUS_SPEC meets
// the NT35510 write-cycle minimums; NT35510_BUS_LEGACY is the original
// 110 MHz program (fractional divider, below spec), for comparison only.
// Takes effect at the next transfer; ignored while one is in flight.
enum { NT35510_BUS_SPEC = 0, NT35510_BUS_LEGACY = 1 };
void nt35510_set_bus_timing(int mode);
int nt35510_bus_timing(unsigned *wr_low_cycles, unsigned *wr_high_cycles);
// Completed draw_buf_dma/draw_buf2_dma transfers: count, total and max time
// from DMA start to the last word leaving the DMA (IRQ-timestamped; includes
// SD pauses).
void nt35510_xfer_stats(uint32_t *n, uint64_t *us_sum, uint32_t *us_max);

// Bit-banged single-pixel/command primitives, exposed for reuse by a future
// PIO/DMA fast path and for direct testing.
void nt35510_cmd(uint16_t value);
void nt35510_data(uint16_t value);
void nt35510_set_window(int x0, int y0, int x1, int y1);

#define NT35510_WIDTH  480
#define NT35510_HEIGHT 800