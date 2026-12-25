// psram_feed_bench.c -- boot benchmark for PSRAM -> panel transfer paths
// (see psram_feed.h). Prints "pfb ..." lines.
//
//  1. PSRAM -> SRAM: direct uncached DMA, XIP stream via XIP_AUX through the
//     cached and the uncached alias, cached-alias DMA, CPU copy; every word
//     verified. Coherency: does a cached-alias stream return stale data for
//     PSRAM rewritten through the uncached alias?
//  2. Panel bus timing, legacy (110 MHz fractional divider) vs spec program:
//     SRAM -> panel floor, and an on-chip logic capture (a PIO SM sampling
//     DB0/RST/WR every system clock) of a DMA transfer and of the bit-banged
//     window commands + fill loop: WR low/high, cycle, data setup/hold.
//  3. PSRAM -> panel, unloaded: direct vs stream with 4/8/16 KB chunks, one-
//     and two-segment frames, sniffer CRC per frame (spec timing).
//  4. SD isolation: 64-block SD reads for 3 s under one load at a time (none;
//     an RXSTALL positive control that holds the SDIO RX DMA off; DMA-only
//     PSRAM reads, direct and stream; panel fed from SRAM; panel from PSRAM,
//     direct and stream; core1 CPU uncached PSRAM reads) -- which traffic
//     correlates with SD CRC errors, and whether RXSTALL does.
//  5. Stress: the panel transfer repeats back to back (alternating segment
//     order, CRC-checked every frame) while the CPU decodes a JPEG from SD
//     (FatFs + 32 KB window, checkpoints in PSRAM): direct with pausing
//     (reference), stream without pausing, direct without pausing (known-bad
//     control), then an extended stream run without pausing.
// SD reads never step down the bus speed here; failures are counted instead.
// SD error logging is off during sections 4-5 (counted, not printed).
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/pio.h"
#include "hardware/xip_cache.h"
#include "hardware/regs/addressmap.h"
#include "hardware/regs/xip.h"
#include "hardware/structs/xip.h"
#include "hardware/structs/xip_aux.h"
#include "hardware/structs/m33.h"

#include "PSRAM.h"
#include "SDIO.h"
#include "sdio_rp2350.h"     // SDIO_DMACH_A (RXSTALL positive control)
#include "ff.h"
#include "jpeg_stream_fatfs.h"
#include "nt35510_c/nt35510.h"
#include "psram_feed.h"

#define PAT_OFF    (1024u * 1024u)        // the viewer ring's region (unused at boot)
#define PAT_WORDS  (480u * 800u / 2u)     // one full screen of RGB565
#define HALF_WORDS (PAT_WORDS / 2u)
#define BAND_OFF   (3u * 1024u * 1024u)   // stress decoder output (16-row bands)
#define CP_OFF     (4608u * 1024u)
#define CP_CAP     ((1024 * 1024) / (int)sizeof(JPEGCHECKPOINT))
#define NC_DELTA   ((XIP_NOCACHE_NOALLOC_BASE + (PSRAM_BASE - XIP_BASE)) - PSRAM_BASE)
#define STRESS_MS  6000u
#define EXT_STRESS_MS 120000u
#define CHUNK      8192u

// stage layout (the lent 76.8 KB SRAM buffer, in words)
#define ST_PF_WORDS   (2u * CHUNK / 4u)         // [0, 16 KB): pf chunks / test source
#define ST_CAP_OFF    (24u * 1024u / 4u)        // [24, 40 KB): logic capture
#define ST_CAP_WORDS  (16u * 1024u / 4u)
#define ST_SD_OFF     (40u * 1024u / 4u)        // [40, 72 KB): SD read buffer
#define SD_BLOCKS     64u
#define SD_SECTOR0    100000u                   // scratch range (read-only)

static uint32_t *s_stage;
static uint32_t s_stage_words;
static double s_mhz;
static uint32_t s_sink;                         // unpaced DMA destination

static inline uint32_t cyc(void) { return m33_hw->dwt_cyccnt; }

static inline uint32_t pat(uint32_t i) {
    uint32_t x = i * 0x9E3779B1u + 0x7f4a7c15u;
    x ^= x >> 15; x *= 0x85EBCA77u; x ^= x >> 13;
    return x;
}

static void stream_halt_drain(void) {
    xip_ctrl_hw->stream_ctr = 0;
    while (!(xip_ctrl_hw->stat & XIP_STAT_FIFO_EMPTY_BITS)) (void)xip_aux_hw->stream;
}

// ---------------------------------------------------------------- 1. SRAM
enum { K_DIRECT, K_STREAM_C, K_STREAM_NC, K_CACHED, K_CPU };

static void stream_to(uint32_t *dst, uintptr_t addr, uint32_t words, int ch) {
    stream_halt_drain();
    xip_ctrl_hw->stream_addr = (uint32_t)addr;
    xip_ctrl_hw->stream_ctr = words;
    dma_channel_config c = dma_channel_get_default_config((uint)ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, DREQ_XIP_STREAM);
    dma_channel_configure((uint)ch, &c, dst, &xip_aux_hw->stream, words, true);
    dma_channel_wait_for_finish_blocking((uint)ch);
}

// Returns mismatching words; *mbps = sustained MB/s over the transfer time only.
static uint32_t sram_pass(int kind, double *mbps, uint32_t *first_bad) {
    int ch = dma_claim_unused_channel(true);
    uint32_t bad = 0, dt = 0;
    *first_bad = UINT32_MAX;
    bool stream = kind == K_STREAM_C || kind == K_STREAM_NC;
    uint32_t bias = kind == K_STREAM_NC ? NC_DELTA : 0;
    if (stream) {
        stream_halt_drain();
        xip_ctrl_hw->stream_addr = PSRAM_BASE + PAT_OFF + bias;
        xip_ctrl_hw->stream_ctr = PAT_WORDS;
    }
    if (kind == K_CACHED || kind == K_STREAM_C) { xip_cache_clean_all(); xip_cache_invalidate_all(); }
    for (uint32_t off = 0; off < PAT_WORDS; ) {
        uint32_t n = PAT_WORDS - off < s_stage_words ? PAT_WORDS - off : s_stage_words;
        memset(s_stage, 0, n * 4u);
        uint32_t t0 = cyc();
        if (kind == K_CPU) {
            const volatile uint32_t *src = (const volatile uint32_t *)(PSRAM_BASE + NC_DELTA + PAT_OFF + off * 4u);
            for (uint32_t j = 0; j < n; j++) s_stage[j] = src[j];
        } else {
            dma_channel_config c = dma_channel_get_default_config((uint)ch);
            channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
            channel_config_set_write_increment(&c, true);
            const void *src;
            if (stream) {
                channel_config_set_read_increment(&c, false);
                channel_config_set_dreq(&c, DREQ_XIP_STREAM);
                src = (const void *)&xip_aux_hw->stream;
            } else {
                channel_config_set_read_increment(&c, true);
                src = (const void *)(PSRAM_BASE + PAT_OFF + off * 4u + (kind == K_DIRECT ? NC_DELTA : 0));
            }
            dma_channel_configure((uint)ch, &c, s_stage, src, n, true);
            dma_channel_wait_for_finish_blocking((uint)ch);
        }
        dt += cyc() - t0;
        for (uint32_t j = 0; j < n; j++) {
            if (s_stage[j] != pat(off + j)) {
                if (*first_bad == UINT32_MAX) *first_bad = off + j;
                bad++;
            }
        }
        off += n;
    }
    if (stream) stream_halt_drain();
    dma_channel_unclaim((uint)ch);
    *mbps = PAT_WORDS * 4.0 / (dt / s_mhz);
    return bad;
}

// Cached-alias stream vs PSRAM rewritten through the uncached alias (what the
// viewer's strip DMA does to the ring): stale words returned by each alias.
static void coherency_test(void) {
    const uint32_t n = 4096;
    int ch = dma_claim_unused_channel(true);
    volatile uint32_t *nc = (volatile uint32_t *)(PSRAM_BASE + NC_DELTA + PAT_OFF);
    xip_cache_clean_all();
    xip_cache_invalidate_all();
    stream_to(s_stage, PSRAM_BASE + PAT_OFF, n, ch);           // 1st pass through the cached alias
    for (uint32_t i = 0; i < n; i++) nc[i] = ~pat(i);           // rewrite behind the cache
    uint32_t stale_c = 0, stale_nc = 0, wrong_c = 0, wrong_nc = 0;
    stream_to(s_stage, PSRAM_BASE + PAT_OFF, n, ch);
    for (uint32_t i = 0; i < n; i++) {
        if (s_stage[i] == pat(i)) stale_c++;
        else if (s_stage[i] != ~pat(i)) wrong_c++;
    }
    stream_to(s_stage, PSRAM_BASE + NC_DELTA + PAT_OFF, n, ch);
    for (uint32_t i = 0; i < n; i++) {
        if (s_stage[i] == pat(i)) stale_nc++;
        else if (s_stage[i] != ~pat(i)) wrong_nc++;
    }
    for (uint32_t i = 0; i < n; i++) nc[i] = pat(i);
    xip_cache_invalidate_all();
    stream_halt_drain();
    dma_channel_unclaim((uint)ch);
    printf("pfb coherency: %lu words streamed via the cached alias, rewritten via the uncached alias, streamed again: "
           "cached alias returned %lu stale (%lu other wrong), uncached alias %lu stale (%lu other wrong)%s\n",
           (unsigned long)n, (unsigned long)stale_c, (unsigned long)wrong_c, (unsigned long)stale_nc,
           (unsigned long)wrong_nc, stale_nc || wrong_nc ? " FAIL" : "");
}

static void sram_tests(void) {
    static const char *names[] = { "direct uncached DMA", "XIP stream, cached alias", "XIP stream, uncached alias",
                                   "cached-alias DMA", "CPU copy (uncached)" };
    for (int k = 0; k < 5; k++) {
        uint32_t fb;
        double mbps;
        uint32_t bad = sram_pass(k, &mbps, &fb);
        printf("pfb sram: %-27s %6.1f MB/s -> %5.2f ms per 480x800 frame; %lu/%lu words wrong%s\n",
               names[k], mbps, PAT_WORDS * 4.0 / mbps / 1000.0, (unsigned long)bad, (unsigned long)PAT_WORDS,
               bad ? " FAIL" : " (verified)");
        if (k == K_STREAM_NC && bad) {
            printf("pfb sram: uncached-alias stream failed -- falling back to the cached alias for the stream tests\n");
            pf_stream_bias = 0;
        }
    }
    coherency_test();
}

// ------------------------------------------------------- pf helpers
static uint32_t s_crc_full, s_crc_split;   // [lo,hi] and [hi,lo] segment orders
static volatile uint32_t *s_fifo;
static unsigned s_dreq;

static void print_pf(const char *what, double floor_us) {
    const pf_stats_t *s = &pf_stats;
    double avg = s->frames ? (double)s->frame_us_sum / s->frames : 0.0;
    printf("pfb %s: %lu frames, transfer avg %.2f / min %.2f / max %.2f ms (floor %.2f -> panel starved %.2f ms/frame); "
           "P waited for X %lu times (%.3f ms/frame), X waited for a buffer %lu times; CRC %lu/%lu ok; "
           "paused %lu times (%.2f ms)\n",
           what, (unsigned long)s->frames, avg / 1000.0, s->frame_us_min == UINT32_MAX ? 0.0 : s->frame_us_min / 1000.0,
           s->frame_us_max / 1000.0, floor_us / 1000.0, avg > floor_us ? (avg - floor_us) / 1000.0 : 0.0,
           (unsigned long)s->starve_events, s->frames ? s->starve_cyc / s_mhz / 1000.0 / s->frames : 0.0,
           (unsigned long)s->xwait_events, (unsigned long)(s->crc_checked - s->crc_errors), (unsigned long)s->crc_checked,
           (unsigned long)s->pauses, s->paused_us / 1000.0);
}

static void stop_repeat(bool panel) {
    pf_set_repeat(false);
    uint64_t tw = time_us_64();
    while (pf_busy() && time_us_64() - tw < 200000) tight_loop_contents();
    if (panel) nt35510_feed_end();
}

// ---------------------------------------------------------------- 2. bus timing
// SRAM -> panel: the PIO/bus limit with a source that never stalls. The
// pf region is smaller than a frame, so time several passes and scale.
static double panel_floor_us(void) {
    pf_init(s_stage, ST_PF_WORDS * 4u);
    for (uint32_t i = 0; i < ST_PF_WORDS; i++) s_stage[i] = 0;
    pf_set_expect(false, 0, 0);
    uint64_t us = 0;
    for (int r = 0; r < 4; r++) {
        if (!nt35510_feed_begin(0, 0, 480, 800, &s_fifo, &s_dreq)) return 0;
        uint64_t t0 = time_us_64();
        pf_start(PF_DIRECT, 0, s_fifo, s_dreq, NULL, 0, (uintptr_t)s_stage, ST_PF_WORDS, 0, 0);
        while (pf_busy()) tight_loop_contents();
        us += time_us_64() - t0;
        nt35510_feed_end();
    }
    return (double)us / 4.0 * PAT_WORDS / ST_PF_WORDS;
}

// Logic capture: `in pins, 3` every system clock from GPIO15 (DB0), 16 (RST),
// 17 (WR); 10 samples per word (autopush at 30, shift left: oldest first).
static PIO s_cap_pio;
static int s_cap_sm = -1;
static uint s_cap_off;
static uint16_t s_cap_instr[1];
static pio_program_t s_cap_prog = { .instructions = s_cap_instr, .length = 1, .origin = -1 };

static bool cap_init(void) {
    if (s_cap_sm >= 0) return true;
    s_cap_instr[0] = pio_encode_in(pio_pins, 3);
    PIO cands[2] = { pio2, pio1 };
    for (int i = 0; i < 2; i++) {
        PIO p = cands[i];
        if (pio_get_gpio_base(p) != 0 || !pio_can_add_program(p, &s_cap_prog)) continue;
        int sm = pio_claim_unused_sm(p, false);
        if (sm < 0) continue;
        s_cap_pio = p;
        s_cap_sm = sm;
        s_cap_off = pio_add_program(p, &s_cap_prog);
        return true;
    }
    return false;
}

static int cap_start(uint32_t *buf, uint32_t words) {
    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_wrap(&c, s_cap_off, s_cap_off);
    sm_config_set_in_pins(&c, 15);
    sm_config_set_in_shift(&c, false, true, 30);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv_int_frac(&c, 1, 0);
    pio_sm_init(s_cap_pio, (uint)s_cap_sm, s_cap_off, &c);
    int ch = dma_claim_unused_channel(true);
    dma_channel_config d = dma_channel_get_default_config((uint)ch);
    channel_config_set_transfer_data_size(&d, DMA_SIZE_32);
    channel_config_set_read_increment(&d, false);
    channel_config_set_write_increment(&d, true);
    channel_config_set_dreq(&d, pio_get_dreq(s_cap_pio, (uint)s_cap_sm, false));
    channel_config_set_high_priority(&d, true);
    dma_channel_configure((uint)ch, &d, buf, &s_cap_pio->rxf[s_cap_sm], words, true);
    pio_sm_set_enabled(s_cap_pio, (uint)s_cap_sm, true);
    return ch;
}

static void cap_wait(int ch) {
    dma_channel_wait_for_finish_blocking((uint)ch);
    pio_sm_set_enabled(s_cap_pio, (uint)s_cap_sm, false);
    dma_channel_unclaim((uint)ch);
}

typedef struct { uint32_t n, mn, mx; } rng_t;
static void rng_add(rng_t *r, uint32_t v) {
    if (!r->n || v < r->mn) r->mn = v;
    if (!r->n || v > r->mx) r->mx = v;
    r->n++;
}

#define CAP_IDLE 64   // WR-high runs longer than this are gaps (stalls, setup), not bus cycles

static void cap_analyse(const char *what, const uint32_t *buf, uint32_t words) {
    rng_t lo = { 0 }, hi = { 0 }, cy = { 0 }, su = { 0 }, ho = { 0 };
    uint32_t total = words * 10u, gaps = 0;
    int prev_wr = -1, prev_db = -1;
    int64_t run_start = -1, last_fall = -1, last_rise = -1, last_db_change = -1;
    bool hold_pending = false;
    for (uint32_t i = 0; i < total; i++) {
        uint32_t w = buf[i / 10u];
        uint32_t s = (w >> (27u - 3u * (i % 10u))) & 7u;
        int wr = (int)((s >> 2) & 1u), db = (int)(s & 1u);
        if (prev_db >= 0 && db != prev_db) {
            if (hold_pending && last_rise >= 0) { rng_add(&ho, (uint32_t)(i - last_rise)); hold_pending = false; }
            last_db_change = i;
        }
        if (prev_wr >= 0 && wr != prev_wr) {
            if (run_start >= 0) {
                uint32_t len = (uint32_t)(i - run_start);
                if (prev_wr == 0) rng_add(&lo, len);
                else if (len <= CAP_IDLE) rng_add(&hi, len);
                else gaps++;
            }
            if (wr == 0) {               // falling edge
                if (last_fall >= 0 && i - last_fall <= 2 * CAP_IDLE) rng_add(&cy, (uint32_t)(i - last_fall));
                last_fall = i;
            } else {                     // rising edge: data latched
                if (last_db_change > last_rise && last_rise >= 0) rng_add(&su, (uint32_t)(i - last_db_change));
                last_rise = i;
                hold_pending = true;     // the next data change measures hold
            }
            run_start = i;
        }
        prev_wr = wr;
        prev_db = db;
    }
    double ns = 1000.0 / s_mhz;
#define R(r) (unsigned long)(r).mn, (unsigned long)(r).mx, (r).mn * ns, (r).mx * ns
    printf("pfb wr %s: %lu strobes in %.1f us captured; WR low %lu-%lu clk (%.1f-%.1f ns), WR high %lu-%lu clk "
           "(%.1f-%.1f ns), cycle %lu-%lu clk (%.1f-%.1f ns), DB0 setup to WR rise %lu-%lu clk (%.1f-%.1f ns, %lu "
           "edges), hold %lu-%lu clk (%.1f-%.1f ns); %lu idle gaps; spec: cycle >= 33, low/high >= 15, setup >= 15 ns%s\n",
           what, (unsigned long)lo.n, total * ns / 1000.0, R(lo), R(hi), R(cy), (unsigned long)su.mn,
           (unsigned long)su.mx, su.mn * ns, su.mx * ns, (unsigned long)su.n, R(ho), (unsigned long)gaps,
           (lo.n && (cy.mn * ns < 33.0 || lo.mn * ns < 15.0 || hi.mn * ns < 15.0 || (su.n && su.mn * ns < 15.0)))
               ? " -> VIOLATED" : " -> met");
#undef R
}

// DMA path, worst-case pattern: 0x0000 / 0xFFFF alternating (all 16 lines
// toggle every pixel), captured in the current bus timing mode
static void dma_capture(const char *mn) {
    uint32_t *capbuf = s_stage + ST_CAP_OFF;
    for (uint32_t i = 0; i < ST_PF_WORDS; i++) s_stage[i] = 0xFFFF0000u;
    pf_init(s_stage, ST_PF_WORDS * 4u);
    pf_set_expect(false, 0, 0);
    if (!nt35510_feed_begin(0, 0, 480, 800, &s_fifo, &s_dreq)) return;
    int ch = cap_start(capbuf, ST_CAP_WORDS);
    busy_wait_us_32(2);
    pf_start(PF_DIRECT, 0, s_fifo, s_dreq, NULL, 0, (uintptr_t)s_stage, ST_PF_WORDS, 0, 0);
    cap_wait(ch);
    while (pf_busy()) tight_loop_contents();
    nt35510_feed_end();
    char w[40];
    snprintf(w, sizeof w, "%s DMA", mn);
    cap_analyse(w, capbuf, ST_CAP_WORDS);
}

// Bit-banged paths (timing-mode independent): window commands + the fill
// strobe loop, then nt35510_draw_buf() with alternating 0x0000/0xFFFF pixels
// (per-pixel rev16 between strobes). Draws over the top 12 rows.
static void bitbang_capture(void) {
    uint32_t *capbuf = s_stage + ST_CAP_OFF;
    int ch = cap_start(capbuf, ST_CAP_WORDS);
    nt35510_fill_rect(0, 0, 480, 12, 0xFFFF);
    cap_wait(ch);
    cap_analyse("bit-banged cmds + fill", capbuf, ST_CAP_WORDS);
    uint16_t *px = (uint16_t *)s_stage;   // 480 x 12 x 2 = 11.25 KB, inside [0, 16 KB)
    for (uint32_t i = 0; i < 480u * 12u; i++) px[i] = (i & 1u) ? 0xFFFF : 0x0000;
    ch = cap_start(capbuf, ST_CAP_WORDS);
    nt35510_draw_buf(0, 0, 480, 12, px);
    cap_wait(ch);
    cap_analyse("bit-banged cmds + draw_buf", capbuf, ST_CAP_WORDS);
}

static void bus_timing_tests(double *floor_spec) {
    bool cap = cap_init();
    static const int modes[2] = { NT35510_BUS_LEGACY, NT35510_BUS_SPEC };
    for (int m = 0; m < 2; m++) {
        nt35510_set_bus_timing(modes[m]);
        const char *mn = modes[m] == NT35510_BUS_LEGACY ? "legacy 110 MHz" : "spec";
        double fl = panel_floor_us();
        unsigned l = 0, h = 0;
        nt35510_bus_timing(&l, &h);
        if (modes[m] == NT35510_BUS_SPEC)
            printf("pfb bus %s (PIO at %.0f MHz, WR low %u + high %u clk): floor (SRAM -> PIO) %.2f ms per 480x800 frame\n",
                   mn, s_mhz, l, h, fl / 1000.0);
        else
            printf("pfb bus %s (PIO divider %.3f, 7 PIO cycles per 2 px): floor (SRAM -> PIO) %.2f ms per 480x800 frame\n",
                   mn, s_mhz / 110.0, fl / 1000.0);
        if (modes[m] == NT35510_BUS_SPEC) *floor_spec = fl;
        if (cap) dma_capture(mn);
    }
    if (cap) bitbang_capture();
    else printf("pfb wr: no free PIO SM for the logic capture\n");
    nt35510_set_bus_timing(NT35510_BUS_SPEC);
}

// Standalone WR timing check (~2 ms): spec DMA path + both bit-banged paths.
// Needs >= 40 KB of SRAM stage (pf chunks [0,16K), capture [24K,40K)).
void psram_feed_wr_check(uint32_t *stage, uint32_t stage_bytes) {
    s_stage = stage;
    s_stage_words = stage_bytes / 4u;
    s_mhz = clock_get_hz(clk_sys) / 1e6;
    if (s_stage_words < ST_CAP_OFF + ST_CAP_WORDS) {
        printf("pfb wr: stage too small (%lu bytes)\n", (unsigned long)stage_bytes);
        return;
    }
    if (!cap_init()) {
        printf("pfb wr: no free PIO SM for the logic capture\n");
        return;
    }
    nt35510_set_bus_timing(NT35510_BUS_SPEC);
    dma_capture("spec");
    bitbang_capture();
}

// ---------------------------------------------------------------- 3. panel
static bool panel_frame(pf_mode_t mode, uint32_t chunk, bool split) {
    if (!nt35510_feed_begin(0, 0, 480, 800, &s_fifo, &s_dreq)) return false;
    uintptr_t lo = PSRAM_BASE + PAT_OFF, hi = lo + HALF_WORDS * 4u;
    pf_set_expect(true, split ? s_crc_split : s_crc_full, 0);
    bool ok = split ? pf_start(mode, chunk, s_fifo, s_dreq, NULL, 0, hi, HALF_WORDS, lo, HALF_WORDS)
                    : pf_start(mode, chunk, s_fifo, s_dreq, NULL, 0, lo, PAT_WORDS, 0, 0);
    if (ok) while (pf_busy()) tight_loop_contents();
    nt35510_feed_end();
    return ok;
}

static const struct { pf_mode_t mode; uint32_t chunk; const char *name; } k_cfg[] = {
    { PF_DIRECT, 0, "direct" },
    { PF_STREAM, 4096, "stream 4K" },
    { PF_STREAM, 8192, "stream 8K" },
    { PF_STREAM, 16384, "stream 16K" },
};

static void panel_tests(double floor_us) {
    for (unsigned c = 0; c < sizeof k_cfg / sizeof k_cfg[0]; c++) {
        if (k_cfg[c].chunk * 2u > ST_SD_OFF * 4u) continue;
        pf_init(s_stage, ST_SD_OFF * 4u);
        bool ok = true;
        for (int f = 0; f < 8 && ok; f++) ok = panel_frame(k_cfg[c].mode, k_cfg[c].chunk, f & 1);
        char what[48];
        snprintf(what, sizeof what, "panel %s%s", k_cfg[c].name, ok ? "" : " (start failed)");
        print_pf(what, floor_us);
    }
}

// ---------------------------------------------------------------- 4. SD isolation
enum { L_NONE, L_HOLDOFF, L_DMA_DIRECT, L_DMA_STREAM, L_PANEL_SRAM, L_PANEL_DIRECT, L_PANEL_STREAM, L_CORE1, L_COUNT };
static const char *k_load_name[L_COUNT] = {
    "no load",
    "RXSTALL positive control: SDIO RX DMA held off 4 us every 40 us",
    "DMA PSRAM->SRAM direct uncached, unpaced (no panel)",
    "DMA PSRAM->SRAM XIP stream 8K, unpaced (no panel)",
    "panel from SRAM, 0000/FFFF pattern (no PSRAM)",
    "panel from PSRAM, direct",
    "panel from PSRAM, stream 8K",
    "core1 CPU uncached PSRAM reads (no DMA)",
};

static volatile bool s_core1_run;
static volatile uint32_t s_core1_reads;
static void core1_hammer(void) {
    const volatile uint32_t *p = (const volatile uint32_t *)(PSRAM_BASE + NC_DELTA + PAT_OFF);
    uint32_t n = 0, acc = 0;
    while (s_core1_run) {
        for (uint32_t i = 0; i < 1024; i++) acc += p[(n + i) % PAT_WORDS];
        n += 1024;
    }
    s_core1_reads = n + (acc & 0);
    s_core1_run = true;   // done
}

static uint32_t s_holdoffs;
static bool holdoff_cb(repeating_timer_t *rt) {
    (void)rt;
    if (dma_channel_is_busy(SDIO_DMACH_A)) {
        hw_clear_bits(&dma_hw->ch[SDIO_DMACH_A].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
        busy_wait_us_32(4);
        hw_set_bits(&dma_hw->ch[SDIO_DMACH_A].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
        s_holdoffs++;
    }
    return true;
}

static void sd_isolation(void) {
    uint8_t *sdbuf = (uint8_t *)(s_stage + ST_SD_OFF);
    uintptr_t lo = PSRAM_BASE + PAT_OFF, hi = lo + HALF_WORDS * 4u;
    sdio_sdcard_set_no_downshift(true);
    pf_sd_quiesce = false;
    for (int L = 0; L < L_COUNT; L++) {
        bool panel = L == L_PANEL_SRAM || L == L_PANEL_DIRECT || L == L_PANEL_STREAM;
        repeating_timer_t rt;
        pf_init(s_stage, ST_PF_WORDS * 4u);
        s_holdoffs = 0;
        if (panel && !nt35510_feed_begin(0, 0, 480, 800, &s_fifo, &s_dreq)) { printf("pfb sdiso: panel busy\n"); continue; }
        switch (L) {
        case L_HOLDOFF: add_repeating_timer_us(-40, holdoff_cb, NULL, &rt); break;
        case L_DMA_DIRECT:
        case L_DMA_STREAM:
            pf_set_expect(true, s_crc_full, s_crc_full);
            pf_set_repeat(true);
            pf_start(L == L_DMA_DIRECT ? PF_DIRECT : PF_STREAM, CHUNK, &s_sink, DREQ_FORCE, NULL, 0, lo, PAT_WORDS, 0, 0);
            break;
        case L_PANEL_SRAM:
            for (uint32_t i = 0; i < ST_PF_WORDS; i++) s_stage[i] = 0xFFFF0000u;
            pf_set_expect(false, 0, 0);
            pf_set_repeat(true);
            pf_start(PF_DIRECT, 0, s_fifo, s_dreq, NULL, 0, (uintptr_t)s_stage, ST_PF_WORDS, 0, 0);
            break;
        case L_PANEL_DIRECT:
        case L_PANEL_STREAM:
            pf_set_expect(true, s_crc_split, s_crc_full);
            pf_set_repeat(true);
            pf_start(L == L_PANEL_DIRECT ? PF_DIRECT : PF_STREAM, CHUNK, s_fifo, s_dreq, NULL, 0, hi, HALF_WORDS, lo, HALF_WORDS);
            break;
        case L_CORE1:
            s_core1_run = true;
            multicore_reset_core1();
            multicore_launch_core1(core1_hammer);
            break;
        default: break;
        }
        sdio_sdcard_stats_t sd0, sd1;
        sdio_sdcard_get_stats(&sd0);
        uint64_t t0 = time_us_64(), t_end = t0 + 3000000u;
        uint32_t i = 0;
        while (time_us_64() < t_end) {
            (void)sdio_sdcard_read_blocks(SD_SECTOR0 + (i * SD_BLOCKS) % 8192u, sdbuf, SD_BLOCKS);
            i++;
        }
        double secs = (time_us_64() - t0) / 1e6;
        sdio_sdcard_get_stats(&sd1);
        char load[96] = "";
        switch (L) {
        case L_HOLDOFF: cancel_repeating_timer(&rt); snprintf(load, sizeof load, "; %lu hold-offs", (unsigned long)s_holdoffs); break;
        case L_DMA_DIRECT: case L_DMA_STREAM: case L_PANEL_SRAM: case L_PANEL_DIRECT: case L_PANEL_STREAM:
            stop_repeat(panel);
            snprintf(load, sizeof load, "; load: %lu frames (%.1f MB/s), CRC %lu/%lu ok", (unsigned long)pf_stats.frames,
                     pf_stats.frame_us_sum ? (double)pf_stats.frames * (L == L_PANEL_SRAM ? ST_PF_WORDS : PAT_WORDS) * 4.0
                                                 / (double)pf_stats.frame_us_sum : 0.0,
                     (unsigned long)(pf_stats.crc_checked - pf_stats.crc_errors), (unsigned long)pf_stats.crc_checked);
            break;
        case L_CORE1: {
            s_core1_run = false;
            uint64_t tw = time_us_64();
            while (!s_core1_run && time_us_64() - tw < 100000) tight_loop_contents();
            multicore_reset_core1();
            snprintf(load, sizeof load, "; core1 %.1f M uncached reads/s", s_core1_reads / secs / 1e6);
            break;
        }
        default: break;
        }
        printf("pfb sdiso %d %s: %lu reads (%lu blocks, %.1f MB/s), %lu CRC errors, %lu timeouts, %lu retries, %lu failed; "
               "RXSTALL in %lu attempts (%lu of them failed)%s\n",
               L, k_load_name[L], (unsigned long)(sd1.reads - sd0.reads), (unsigned long)(sd1.read_blocks - sd0.read_blocks),
               (sd1.read_blocks - sd0.read_blocks) * 512.0 / secs / 1e6, (unsigned long)(sd1.crc_errors - sd0.crc_errors),
               (unsigned long)(sd1.data_timeouts - sd0.data_timeouts), (unsigned long)(sd1.read_retries - sd0.read_retries),
               (unsigned long)(sd1.read_fails - sd0.read_fails), (unsigned long)(sd1.rx_stall_xfers - sd0.rx_stall_xfers),
               (unsigned long)(sd1.rx_stall_failed - sd0.rx_stall_failed), load);
    }
    pf_sd_quiesce = true;
    sdio_sdcard_set_no_downshift(false);
}

// ---------------------------------------------------------------- 5. stress
static jsf_t s_jv;

static void stress(FATFS *fs, const char *path, pf_mode_t mode, uint32_t chunk, bool pause, const char *name,
                   double floor_us, uint32_t ms, uint32_t report_ms) {
    JPEGCHECKPOINT *cps = (JPEGCHECKPOINT *)(PSRAM_BASE + CP_OFF);
    uint16_t *band = (uint16_t *)(PSRAM_BASE + NC_DELTA + BAND_OFF);
    int r = jsf_open(&s_jv, fs, path, cps, CP_CAP, 8);
    if (r < 0) { printf("pfb stress %s: open failed %d\n", name, r); return; }
    int h = s_jv.js.h;

    pf_init(s_stage, ST_PF_WORDS * 4u);
    pf_sd_quiesce = pause;
    sdio_sdcard_set_no_downshift(true);
    sdio_sdcard_stats_t sd0, sd1, sdp;
    sdio_sdcard_get_stats(&sd0);
    sdp = sd0;
    jstream_stats_t js0 = s_jv.js.st;

    if (!nt35510_feed_begin(0, 0, 480, 800, &s_fifo, &s_dreq)) { printf("pfb stress: panel busy\n"); jsf_close(&s_jv); return; }
    uintptr_t lo = PSRAM_BASE + PAT_OFF, hi = lo + HALF_WORDS * 4u;
    pf_set_expect(true, s_crc_split, s_crc_full);  // phase 0 = [hi,lo], phase 1 = [lo,hi]
    pf_set_repeat(true);
    pf_start(mode, chunk, s_fifo, s_dreq, NULL, 0, hi, HALF_WORDS, lo, HALF_WORDS);

    char what[64];
    snprintf(what, sizeof what, "stress %s, SD pause %s", name, pause ? "on" : "off");
    uint32_t rows = 0, errs = 0;
    uint64_t dec_us = 0, t_start = time_us_64(), t_end = t_start + (uint64_t)ms * 1000u;
    uint64_t t_rep = report_ms ? t_start + (uint64_t)report_ms * 1000u : UINT64_MAX;
    pf_stats_t pfp = pf_stats;
    int top = 0;
    while (time_us_64() < t_end) {
        uint64_t t0 = time_us_64();
        r = jsf_render(&s_jv, top, 16, band);
        dec_us += time_us_64() - t0;
        if (r < 0) {
            errs++;
            jsf_close(&s_jv);
            if (jsf_open(&s_jv, fs, path, cps, CP_CAP, 8) < 0) break;
            top = 0;
            continue;
        }
        rows++;
        top += 16;
        if (top >= h) top = 0;
        if (time_us_64() >= t_rep) {   // progress: this interval only
            sdio_sdcard_stats_t sdn;
            sdio_sdcard_get_stats(&sdn);
            pf_stats_t pfn = pf_stats;
            uint32_t fr = pfn.frames - pfp.frames;
            printf("pfb %s: t=%.0f s: %lu frames avg %.2f ms, CRC errors %lu; SD %lu reads, %lu CRC errors, %lu retries, "
                   "%lu failed, RXSTALL %lu\n",
                   what, (time_us_64() - t_start) / 1e6, (unsigned long)fr,
                   fr ? (double)(pfn.frame_us_sum - pfp.frame_us_sum) / fr / 1000.0 : 0.0,
                   (unsigned long)(pfn.crc_errors - pfp.crc_errors), (unsigned long)(sdn.reads - sdp.reads),
                   (unsigned long)(sdn.crc_errors - sdp.crc_errors), (unsigned long)(sdn.read_retries - sdp.read_retries),
                   (unsigned long)(sdn.read_fails - sdp.read_fails), (unsigned long)(sdn.rx_stall_xfers - sdp.rx_stall_xfers));
            sdp = sdn;
            pfp = pfn;
            t_rep += (uint64_t)report_ms * 1000u;
        }
    }
    stop_repeat(true);

    sdio_sdcard_get_stats(&sd1);
    const jstream_stats_t *js = &s_jv.js.st;
    uint32_t refills = js->refills - js0.refills;
    print_pf(what, floor_us);
    printf("pfb %s: %.0f s, decode %lu MCU rows, %.0f us/row (incl. refills), %lu refills avg %.0f us; "
           "decode errors %lu; SD %lu reads (%lu blocks), %lu CRC errors, %lu timeouts, %lu retries, %lu failed reads, "
           "RXSTALL in %lu attempts (%lu of them failed)\n",
           what, ms / 1000.0, (unsigned long)rows, rows ? (double)dec_us / rows : 0.0, (unsigned long)refills,
           refills ? (js->refill_cyc_sum - js0.refill_cyc_sum) / s_mhz / refills : 0.0, (unsigned long)errs,
           (unsigned long)(sd1.reads - sd0.reads), (unsigned long)(sd1.read_blocks - sd0.read_blocks),
           (unsigned long)(sd1.crc_errors - sd0.crc_errors), (unsigned long)(sd1.data_timeouts - sd0.data_timeouts),
           (unsigned long)(sd1.read_retries - sd0.read_retries), (unsigned long)(sd1.read_fails - sd0.read_fails),
           (unsigned long)(sd1.rx_stall_xfers - sd0.rx_stall_xfers), (unsigned long)(sd1.rx_stall_failed - sd0.rx_stall_failed));
    sdio_sdcard_set_no_downshift(false);
    pf_sd_quiesce = true;
    jsf_close(&s_jv);
}

void psram_feed_bench(FATFS *fs, const char *path, uint32_t *stage, uint32_t stage_bytes) {
    s_stage = stage;
    s_stage_words = stage_bytes / 4u;
    s_mhz = clock_get_hz(clk_sys) / 1e6;
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    m33_hw->dwt_ctrl |= M33_DWT_CTRL_CYCCNTENA_BITS;
    if (s_stage_words < ST_SD_OFF + SD_BLOCKS * 128u) {
        printf("pfb: stage too small (%lu bytes)\n", (unsigned long)stage_bytes);
        return;
    }

    volatile uint32_t *p = (volatile uint32_t *)(PSRAM_BASE + NC_DELTA + PAT_OFF);
    for (uint32_t i = 0; i < PAT_WORDS; i++) p[i] = pat(i);
    printf("pfb: pattern %lu words at PSRAM+%lu KB; staging %lu KB SRAM; sys %.0f MHz\n", (unsigned long)PAT_WORDS,
           (unsigned long)(PAT_OFF / 1024u), (unsigned long)(stage_bytes / 1024u), s_mhz);

    sram_tests();

    s_crc_full = 0xffffffffu;
    pf_reference_crc(PSRAM_BASE + PAT_OFF, PAT_WORDS, &s_crc_full);
    s_crc_split = 0xffffffffu;
    pf_reference_crc(PSRAM_BASE + PAT_OFF + HALF_WORDS * 4u, HALF_WORDS, &s_crc_split);
    pf_reference_crc(PSRAM_BASE + PAT_OFF, HALF_WORDS, &s_crc_split);

    double floor_us = 0;
    bus_timing_tests(&floor_us);
    panel_tests(floor_us);

    bool verbose = sdio_sdcard_set_verbose(false);
    sd_isolation();

    // Reference first (pausing on), the known-bad no-pause direct path as a
    // control, then the extended no-pause stream run.
    stress(fs, path, PF_DIRECT, 0, true, "direct", floor_us, STRESS_MS, 0);
    stress(fs, path, PF_STREAM, CHUNK, false, "stream 8K", floor_us, STRESS_MS, 0);
    stress(fs, path, PF_DIRECT, 0, false, "direct", floor_us, STRESS_MS, 0);
    stress(fs, path, PF_STREAM, CHUNK, false, "stream 8K extended", floor_us, EXT_STRESS_MS, 30000);
    sdio_sdcard_set_verbose(verbose);
    printf("pfb: done\n");
}
