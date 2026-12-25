// psram_feed: PSRAM -> peripheral FIFO transfers (the panel PIO TX FIFO),
// one or two linear segments per frame, in one of two modes:
//
//  PF_DIRECT  one DMA channel reads PSRAM through the uncached alias and
//             writes the FIFO (paced by the FIFO's DREQ). Every word is a
//             separate ~80 ns QMI read (49 MB/s) with the DMA read master
//             stalled for its duration -- the reference path; SD reads at
//             43 MHz see CRC errors while it runs unless they pause it.
//
//  PF_STREAM  the XIP streaming engine reads PSRAM in the background into
//             its FIFO; channel X (paced by DREQ_XIP_STREAM) drains it via
//             the fast XIP_AUX port into one of two SRAM chunk buffers,
//             channel P (paced by the FIFO's DREQ) sends filled chunks to the
//             FIFO. A DMA_IRQ_0 handler sequences the chunks: X may fill a
//             buffer only once P has finished sending it, P may send a chunk
//             only once X has filled it. Neither channel ever waits on slow
//             memory, so the DMA engine stays available to the SDIO channels.
//
// Data integrity: the DMA sniffer computes a CRC32 over every word P (or the
// direct channel) delivers; pf_set_expect() makes the IRQ compare it at the
// end of every frame.
//
// Addresses are PSRAM addresses in the cached XIP window (0x11xxxxxx); the
// modes derive the uncached alias / stream address themselves.
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum { PF_DIRECT = 0, PF_STREAM = 1 } pf_mode_t;

typedef struct {
    uint32_t frames;          // completed frames
    uint64_t frame_us_sum;    // DMA start -> last word handed to the FIFO
    uint32_t frame_us_max, frame_us_min;
    uint32_t chunks;          // chunks sent by P (stream) / segments (direct)
    uint32_t starve_events;   // P idle with the next chunk not filled yet
    uint64_t starve_cyc;      // ... total cycles P spent waiting
    uint32_t xwait_events;    // X idle with no free buffer (backpressure; normal)
    uint32_t txstall_chunks;  // chunks during which the FIFO ran empty (consumer starved mid-chunk)
    uint32_t crc_checked, crc_errors;
    uint32_t pauses;
    uint64_t paused_us;
} pf_stats_t;

extern pf_stats_t pf_stats;

// Stage: 2 * chunk_bytes of word-aligned SRAM (stream mode only).
void pf_init(uint32_t *stage, uint32_t stage_bytes);

// Starts a frame: w1 words from a1, then w2 words from a2 (w2 may be 0).
// fifo/dreq: destination FIFO and its DREQ. fdebug/stall_mask: the PIO's
// FDEBUG register and the SM's TXSTALL bit, sampled per chunk (may be NULL).
// chunk_bytes: stream mode chunk size (<= stage_bytes / 2, multiple of 4).
bool pf_start(pf_mode_t mode, uint32_t chunk_bytes, volatile uint32_t *fifo, unsigned dreq,
              volatile uint32_t *fdebug, uint32_t stall_mask,
              uintptr_t a1, uint32_t w1, uintptr_t a2, uint32_t w2);
bool pf_busy(void);

// Expected CRC32 (sniffer, seed 0xffffffff) per frame; checked by the IRQ.
// Two values: frames alternate between them when pf_set_repeat() swaps the
// segment order (see below). expect_on=false disables checking.
void pf_set_expect(bool expect_on, uint32_t crc_a, uint32_t crc_b);

// Stress mode: when a frame completes, the IRQ immediately starts the next
// one, alternating between (a1,w1;a2,w2) [crc_a] and (a2,w2;a1,w1) [crc_b]
// -- the panel keeps receiving pixels, with no new window command.
void pf_set_repeat(bool on);

// Pause/resume an in-flight frame (clears/sets both channels' EN; the IRQ
// starts nothing while paused). Safe to call when idle.
void pf_pause(void);
void pf_resume(void);
// Whether the SD quiesce hook (main.c) should pause pf transfers.
extern volatile bool pf_sd_quiesce;

// Last frame's sniffer CRC.
uint32_t pf_last_crc(void);

// Reference CRC of n words read by a plain DMA from addr's uncached alias
// (seeded with *crc, updated in place) -- for computing expectations.
void pf_reference_crc(uintptr_t addr, uint32_t words, uint32_t *crc);

// XIP stream address bias: stream_addr = psram_addr + pf_stream_bias.
// Default: the uncached, non-allocating alias. Streaming through the cached
// (allocating) window would evict the XIP cache (shared with flash code) and
// can return stale lines for PSRAM that DMA rewrote through the uncached
// alias (the viewer's ring).
extern uint32_t pf_stream_bias;

// Streams `words` words from psram_addr through the stream path into scratch
// and compares with uncached CPU reads; pf must be initialised and idle.
bool pf_stream_selftest(uintptr_t psram_addr, uint32_t words, uint32_t *scratch);
