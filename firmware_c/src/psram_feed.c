// psram_feed.c -- see psram_feed.h.
#include "psram_feed.h"

#include <string.h>

#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "hardware/regs/addressmap.h"
#include "hardware/regs/xip.h"
#include "hardware/structs/xip.h"
#include "hardware/structs/xip_aux.h"
#include "hardware/structs/m33.h"
#include "PSRAM.h"

#define PSRAM_NC_DELTA ((XIP_NOCACHE_NOALLOC_BASE + (PSRAM_BASE - XIP_BASE)) - PSRAM_BASE)
#define MAX_CHUNKS 320

pf_stats_t pf_stats;
volatile bool pf_sd_quiesce = true;
uint32_t pf_stream_bias = PSRAM_NC_DELTA;

static int s_x = -1, s_p = -1;
static uint32_t *s_stage;
static uint32_t s_stage_words;

static struct { uint32_t addr, n; bool seg2_first; } s_tbl[MAX_CHUNKS];
static volatile int s_n, s_xf, s_ps;   // chunks: total, filled by X, sent by P
static volatile bool s_active, s_xbusy, s_pbusy, s_paused, s_starving, s_xwaiting, s_repeat, s_expect;
static pf_mode_t s_mode;
static uint32_t s_cw;                  // chunk words
static volatile uint32_t *s_fifo;
static unsigned s_dreq;
static uintptr_t s_a[2];
static uint32_t s_w[2];
static uint32_t s_crc_exp[2], s_last_crc;
static int s_phase;                    // which segment order / expected CRC is current
static uint32_t s_t0, s_starve_t0;
static uint64_t s_pause_t0;

static inline uint32_t cyc(void) { return m33_hw->dwt_cyccnt; }

static inline uintptr_t nc(uintptr_t a) {
    return (a >= PSRAM_BASE && a < PSRAM_BASE + 0x01000000u) ? a + PSRAM_NC_DELTA : a;
}

static void stream_halt_drain(void) {
    xip_ctrl_hw->stream_ctr = 0;
    while (!(xip_ctrl_hw->stat & XIP_STAT_FIFO_EMPTY_BITS)) (void)xip_aux_hw->stream;
}

static void build_table(void) {
    int k = 0;
    for (int s = 0; s < 2; s++) {
        uint32_t cw = s_mode == PF_STREAM ? s_cw : s_w[s];
        for (uint32_t off = 0; off < s_w[s] && k < MAX_CHUNKS; ) {
            uint32_t n = s_w[s] - off < cw ? s_w[s] - off : cw;
            s_tbl[k].addr = (uint32_t)(s_a[s] + off * 4u);
            s_tbl[k].n = n;
            s_tbl[k].seg2_first = (s == 1 && off == 0);
            k++;
            off += n;
        }
    }
    s_n = k;
}

static void start_x(int i) {
    if (s_tbl[i].seg2_first) {           // segment 1 fully consumed: stream ctr is 0, FIFO empty
        xip_ctrl_hw->stream_addr = s_tbl[i].addr + pf_stream_bias;
        xip_ctrl_hw->stream_ctr = s_w[1];
    }
    dma_channel_config c = dma_channel_get_default_config((uint)s_x);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, DREQ_XIP_STREAM);
    s_xbusy = true;
    dma_channel_configure((uint)s_x, &c, s_stage + (uint32_t)(i & 1) * s_cw, &xip_aux_hw->stream, s_tbl[i].n, true);
}

static void start_p(int i) {
    if (s_starving) {
        pf_stats.starve_cyc += cyc() - s_starve_t0;
        s_starving = false;
    }
    const void *src = s_mode == PF_STREAM ? (const void *)(s_stage + (uint32_t)(i & 1) * s_cw)
                                          : (const void *)nc(s_tbl[i].addr);
    dma_channel_config c = dma_channel_get_default_config((uint)s_p);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_dreq(&c, s_dreq);
    channel_config_set_sniff_enable(&c, true);
    s_pbusy = true;
    dma_channel_configure((uint)s_p, &c, (void *)s_fifo, src, s_tbl[i].n, true);
}

static void kick(void) {
    if (s_paused || !s_active) return;
    if (s_mode == PF_STREAM && !s_xbusy && s_xf < s_n) {
        if (s_xf < s_ps + 2) {
            s_xwaiting = false;
            start_x(s_xf);
        } else if (!s_xwaiting) {
            s_xwaiting = true;
            pf_stats.xwait_events++;
        }
    }
    if (!s_pbusy && s_ps < s_n) {
        if (s_mode == PF_DIRECT || s_ps < s_xf) {
            start_p(s_ps);
        } else if (!s_starving) {
            s_starving = true;
            s_starve_t0 = cyc();
            pf_stats.starve_events++;
        }
    }
}

static void frame_begin(void) {
    build_table();
    s_xf = s_ps = 0;
    s_xbusy = s_pbusy = s_starving = s_xwaiting = false;
    dma_sniffer_enable((uint)s_p, DMA_SNIFF_CTRL_CALC_VALUE_CRC32, false);
    dma_sniffer_set_data_accumulator(0xffffffffu);
    if (s_mode == PF_STREAM) {
        stream_halt_drain();
        xip_ctrl_hw->stream_addr = (uint32_t)s_a[0] + pf_stream_bias;
        xip_ctrl_hw->stream_ctr = s_w[0];
    }
    s_active = true;
    s_t0 = time_us_32();
    kick();
}

static void frame_end(void) {
    uint32_t dt = time_us_32() - s_t0;
    s_last_crc = dma_hw->sniff_data;
    pf_stats.frames++;
    pf_stats.frame_us_sum += dt;
    if (dt > pf_stats.frame_us_max) pf_stats.frame_us_max = dt;
    if (dt < pf_stats.frame_us_min) pf_stats.frame_us_min = dt;
    if (s_expect) {
        pf_stats.crc_checked++;
        if (s_last_crc != s_crc_exp[s_phase]) pf_stats.crc_errors++;
    }
    s_active = false;
    if (s_repeat && s_w[1]) {            // swap segment order for the next frame
        uintptr_t a = s_a[0]; s_a[0] = s_a[1]; s_a[1] = a;
        uint32_t w = s_w[0]; s_w[0] = s_w[1]; s_w[1] = w;
        s_phase ^= 1;
    }
    if (s_repeat) frame_begin();
}

static void pf_irq(void) {
    uint32_t mask = (1u << s_x) | (1u << s_p);
    uint32_t st = dma_hw->ints0 & mask;
    if (!st) return;
    dma_hw->ints0 = st;
    if (st & (1u << s_x)) {
        s_xbusy = false;
        s_xf++;
    }
    if (st & (1u << s_p)) {
        s_pbusy = false;
        s_ps++;
        pf_stats.chunks++;
        if (s_ps >= s_n) {
            frame_end();
            return;
        }
    }
    kick();
}

void pf_init(uint32_t *stage, uint32_t stage_bytes) {
    s_stage = stage;
    s_stage_words = stage_bytes / 4u;
    if (s_x < 0) {
        s_x = dma_claim_unused_channel(true);
        s_p = dma_claim_unused_channel(true);
        irq_add_shared_handler(DMA_IRQ_0, pf_irq, PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY);
        dma_irqn_set_channel_enabled(0, (uint)s_x, true);
        dma_irqn_set_channel_enabled(0, (uint)s_p, true);
        irq_set_enabled(DMA_IRQ_0, true);
    }
    memset(&pf_stats, 0, sizeof pf_stats);
    pf_stats.frame_us_min = UINT32_MAX;
}

bool pf_start(pf_mode_t mode, uint32_t chunk_bytes, volatile uint32_t *fifo, unsigned dreq,
              volatile uint32_t *fdebug, uint32_t stall_mask,
              uintptr_t a1, uint32_t w1, uintptr_t a2, uint32_t w2) {
    (void)fdebug; (void)stall_mask;
    if (s_active || s_x < 0) return false;
    if (mode == PF_STREAM && (chunk_bytes < 64 || chunk_bytes % 4 || chunk_bytes / 4u * 2u > s_stage_words)) return false;
    uint32_t cw = mode == PF_STREAM ? chunk_bytes / 4u : 0x7fffffffu;
    uint32_t need = mode == PF_STREAM ? (w1 + cw - 1) / cw + (w2 + cw - 1) / cw : 2;
    if (need > MAX_CHUNKS || w1 == 0) return false;
    uint32_t irq = save_and_disable_interrupts();
    s_mode = mode;
    s_cw = cw;
    s_fifo = fifo;
    s_dreq = dreq;
    s_a[0] = a1; s_w[0] = w1;
    s_a[1] = a2; s_w[1] = w2;
    s_phase = 0;
    s_paused = false;
    frame_begin();
    restore_interrupts(irq);
    return true;
}

bool pf_busy(void) { return s_active; }

void pf_set_expect(bool on, uint32_t crc_a, uint32_t crc_b) {
    s_crc_exp[0] = crc_a;
    s_crc_exp[1] = crc_b;
    s_expect = on;
}

void pf_set_repeat(bool on) { s_repeat = on; }

uint32_t pf_last_crc(void) { return s_last_crc; }

void pf_pause(void) {
    uint32_t irq = save_and_disable_interrupts();
    if (s_active && !s_paused) {
        s_paused = true;
        hw_clear_bits(&dma_hw->ch[s_p].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
        hw_clear_bits(&dma_hw->ch[s_x].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
        pf_stats.pauses++;
        s_pause_t0 = time_us_64();
    }
    restore_interrupts(irq);
}

void pf_resume(void) {
    uint32_t irq = save_and_disable_interrupts();
    if (s_paused) {
        hw_set_bits(&dma_hw->ch[s_x].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
        hw_set_bits(&dma_hw->ch[s_p].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
        s_paused = false;
        pf_stats.paused_us += time_us_64() - s_pause_t0;
        kick();
    }
    restore_interrupts(irq);
}

void pf_reference_crc(uintptr_t addr, uint32_t words, uint32_t *crc) {
    static uint32_t sink;
    int ch = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config((uint)ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_sniff_enable(&c, true);
    dma_sniffer_enable((uint)ch, DMA_SNIFF_CTRL_CALC_VALUE_CRC32, false);
    dma_sniffer_set_data_accumulator(*crc);
    dma_channel_configure((uint)ch, &c, &sink, (const void *)nc(addr), words, true);
    dma_channel_wait_for_finish_blocking((uint)ch);
    *crc = dma_hw->sniff_data;
    dma_channel_unclaim((uint)ch);
}

// Streams `words` words from psram_addr (cached-window address; the stream
// reads it through pf_stream_bias) into scratch via XIP_AUX and compares them
// with CPU reads through the uncached alias. Uses channel X; pf must be idle.
bool pf_stream_selftest(uintptr_t psram_addr, uint32_t words, uint32_t *scratch) {
    if (s_x < 0 || s_active || words == 0) return false;
    stream_halt_drain();
    xip_ctrl_hw->stream_addr = (uint32_t)psram_addr + pf_stream_bias;
    xip_ctrl_hw->stream_ctr = words;
    dma_channel_config c = dma_channel_get_default_config((uint)s_x);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, DREQ_XIP_STREAM);
    dma_irqn_set_channel_enabled(0, (uint)s_x, false);
    dma_channel_configure((uint)s_x, &c, scratch, &xip_aux_hw->stream, words, true);
    uint32_t t0 = time_us_32();
    bool done = true;
    while (dma_channel_is_busy((uint)s_x))
        if (time_us_32() - t0 > 10000) { dma_channel_abort((uint)s_x); done = false; break; }
    dma_hw->ints0 = 1u << s_x;
    dma_irqn_set_channel_enabled(0, (uint)s_x, true);
    stream_halt_drain();
    if (!done) return false;
    const volatile uint32_t *ref = (const volatile uint32_t *)nc(psram_addr);
    for (uint32_t i = 0; i < words; i++)
        if (scratch[i] != ref[i]) return false;
    return true;
}
