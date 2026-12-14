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

// Bit-banged single-pixel/command primitives, exposed for reuse by a future
// PIO/DMA fast path and for direct testing.
void nt35510_cmd(uint16_t value);
void nt35510_data(uint16_t value);
void nt35510_set_window(int x0, int y0, int x1, int y1);

#define NT35510_WIDTH  480
#define NT35510_HEIGHT 800