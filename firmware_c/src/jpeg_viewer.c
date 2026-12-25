// jpeg_viewer.c -- see jpeg_viewer.h.
//
// Data path. Files stream through jpeg_stream_fatfs.c's 32 KB SRAM window
// into the decoder; decoded MCU rows go by the DMA strips (jpeg_strip_dma.c,
// ring mode) into a PSRAM ring of document rows (jpeg_doc.c: consecutive
// files stacked with no gap, one jstream session per file, up to 4 kept and
// parked/unparked on the shared decoder state, the next file probed as the
// viewport approaches the end of the known document); the viewport goes
// from the ring to the panel (one window, two segments when the viewport
// wraps; whatever files it spans) by one of two paths:
//   stream (default when the caller lends a stage buffer): psram_feed.c's
//     PF_STREAM -- the XIP stream engine reads the ring through the uncached
//     alias, one DMA channel drains it into two 8 KB SRAM chunks, another
//     feeds the panel PIO from them. Not paused during SD reads. Verified by
//     a stream-vs-CPU self-test at open; on failure the viewer uses direct.
//   direct (fallback/reference): nt35510_draw_buf2_dma() from the uncached
//     alias, paused during every SD transfer (main.c's sdio_bus_quiesce).
// All DMA paths use the uncached PSRAM alias and the CPU never touches the
// ring, so the only cache maintenance is one clean + invalidate when the
// viewer opens (no stale or dirty line of the ring region may survive from
// earlier users of that PSRAM); per frame there is none. LVGL is not involved while the viewer
// runs (the caller hands over the panel and repaints afterwards).
//
// Frame loop, at a fixed period (33.3 ms for 30 FPS):
//   1. read the touch panel; update drag / inertia (exponential decay)
//   2. place the ring's write window around the new viewport, biased
//      towards the scroll direction
//   3. demand: decode the viewport's missing MCU rows (whichever files they
//      belong to), within the frame's
//      time budget (the first frame: all of them); if the budget runs out,
//      show the nearest position whose rows are all there (counted as lag)
//   4. start the display DMA if the viewport moved (the previous transfer
//      is finished first; that wait is counted)
//   5. prefetch while the display DMA runs, within the frame's deadline:
//      header probes (the next file once the known document ends within
//      the look-ahead: the decode margin, clipped to the ring window, plus
//      max(256 px, 250 ms at the current speed); several short files in a
//      row if need be; over budget only when the document ends within a
//      screen, so a fling doesn't stop at a file boundary), runs of rows
//      ahead in the scroll direction (256 px + 0.5 s at the current
//      speed), then a little behind -- demand-driven, nothing when the
//      margins are full. Deadline-aware: decode runs stop between MCU rows
//      when another row (plus a possible window refill) would not fit; a
//      probe, a session switch (unpark) or a reopen starts only when its
//      running cost estimate fits what is left of the frame.
//   6. sleep until the next frame (idle: no touch, no motion, nothing to
//      prefetch -> the CPU sleeps, polling touch at 30 Hz; after 2 s idle,
//      at 20 Hz)
// Profiled separately, per gesture and per session: touch read, decode
// (demand / prefetch, rows, refills, restores, discards, checkpoint saves),
// display start, display DMA wait, strip DMA wait, cache maintenance, sleep,
// and the actual intervals between frames and between display updates.
// Every frame is also classified by what it contained (header probe, urgent
// probe, session switch, reopen, SD refill, decode yield) to correlate
// overruns with it, and each overrun frame is logged with its breakdown.
#include "jpeg_viewer.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/xip_cache.h"
#include "hardware/regs/addressmap.h"

#include "PSRAM.h"
#include "SDIO.h"
#include "cst3240_c/cst3240.h"
#include "jpeg_doc.h"
#include "jpeg_stream_fatfs.h"
#include "jpeg_strip_dma.h"
#include "nt35510_c/nt35510.h"
#include "psram_feed.h"

// PSRAM: ring [1 MB, 4.5 MB) (3822 rows at 480 px), checkpoints
// [4.5 MB, 6.5 MB) (an eighth per session slot: 124 each, i.e. every 128 px
// down to 15.9k px), parked decoder sessions [6.5 MB, 6.5 MB + 8 x 24 KB).
// The whole-file fallback viewer uses [0, 1 MB) and [1 MB, 1.75 MB) at
// other times.
#define JV_RING_OFF   (1024u * 1024u)
#define JV_RING_BYTES (3584u * 1024u)
#define JV_CP_OFF     (4608u * 1024u)
#define JV_CP_BYTES   (2048u * 1024u)
#define JV_PARK_OFF   (6656u * 1024u)
#define JV_PARK_BYTES (24u * 1024u)     // per slot, >= JPEG_sessionSize()
#define JV_LEGACY_SLOTS 4               // sched_legacy: the previous session count
#define PSRAM_NC_BASE (XIP_NOCACHE_NOALLOC_BASE + (PSRAM_BASE - XIP_BASE))

#define PANEL_W 480
#define PANEL_H 800

#define TAP_MOVE_PX   12
#define TAP_MAX_US    400000
#define FLING_TAU_S   0.35f   // velocity decays by e every 0.35 s
#define FLING_MIN_V   60.0f   // px/s: slower releases don't fling
#define FLING_STOP_V  15.0f
#define FLING_MAX_V   8000.0f
#define LOOKAHEAD_S   0.5f
#define AHEAD_MIN_PX  256
#define BEHIND_PX     128
#define HDR_LEAD_S    0.25f   // header look-ahead past the decode margin: 250 ms at the current speed,
#define HDR_LEAD_MIN_PX 256   // at least this much (also the lead against the scroll direction)
#define REFILL_MARGIN_US 2500 // a window refill adds ~2-2.4 ms to a row (step-2 jstr)
#define ROW_SLACK_US  500     // on top of the row estimate + refill margin, before another row
#define OVR_LOG       48      // overrun frames logged between prints

static jsf_t s_jsf[JDOC_SLOTS];   // one stream session per document slot
static jdoc_t s_doc;
#define JV_TAG_CAP 4096              // ring rows (tags: 16 KB SRAM)
static int32_t s_tags[JV_TAG_CAP];
static uint16_t *s_ring_nc;
static uint64_t s_strip_wait_cyc, s_strip_cache_cyc;
// document file access (jdoc ops)
static FATFS *s_fs;
static const char *s_path0;
static bool (*s_chain_fn)(void *ctx, int i, char *buf, unsigned len);
static void *s_chain_ctx;
static int s_cp_cap, s_cp_interval;

static uint64_t now_us(void) { return time_us_64(); }

// ---------------------------------------------------------- ring output

static void ro_begin(void *ctx) {
    (void)ctx;
    strip_out_begin_ring(s_ring_nc, s_doc.w, s_doc.RP); // uncached alias: no cache maintenance
}
static void ro_put(void *ctx, const uint16_t *src, int pitch, int x, int y, int w, int h) {
    (void)ctx;
    (void)strip_out_put(src, pitch, x, y, w, h);
}
static void ro_finish(void *ctx) {
    (void)ctx;
    strip_out_stats_t st;
    strip_out_finish(&st);
    s_strip_wait_cyc += st.wait_cyc;
    s_strip_cache_cyc += st.cache_cyc;
}
// rows a corrupt file can't decode: black (CPU, uncached alias; rare)
static void ro_clear(void *ctx, int y, int h) {
    (void)ctx;
    memset(s_ring_nc + (size_t)y * s_doc.w, 0, (size_t)h * s_doc.w * 2u);
}

static bool file_path(int file, char *buf, unsigned len) {
    if (!s_chain_fn) {
        snprintf(buf, len, "%s", s_path0);
        return true;
    }
    return s_chain_fn(s_chain_ctx, file, buf, len);
}
static int df_open(void *ctx, int file, int slot, jstream_t **js) {
    (void)ctx;
    char path[320];
    *js = &s_jsf[slot].js;
    if (!file_path(file, path, sizeof path)) return JSTREAM_E_IO;
    JPEGCHECKPOINT *cps = (JPEGCHECKPOINT *)(PSRAM_BASE + JV_CP_OFF) + (size_t)slot * (size_t)s_cp_cap;
    int r = jsf_open(&s_jsf[slot], s_fs, path, cps, s_cp_cap, s_cp_interval);
    if (r == JSTREAM_OK && (s_jsf[slot].js.w & 1)) r = JSTREAM_E_UNSUPPORTED; // panel DMA needs whole words per row
    return r;
}
static void df_close(void *ctx, int slot) {
    (void)ctx;
    jsf_close(&s_jsf[slot]);
}

// ---------------------------------------------------------------- panel

static int s_x0, s_y0, s_vis;
static bool s_stream;          // display path: stream (else direct)
static bool s_feed_active;     // a PF_STREAM transfer (and the panel feed) is in flight
static uint32_t s_chunk;
static const char *s_tag = "";
// completed transfers (both paths), for the profile
static uint32_t s_xfer_n, s_xfer_max;
static uint64_t s_xfer_sum;
static uint64_t s_pf_sum_seen, s_nt_sum_seen;
static uint32_t s_nt_n_seen;

static void xfer_note(uint32_t us) {
    s_xfer_n++;
    s_xfer_sum += us;
    if (us > s_xfer_max) s_xfer_max = us;
}

// Finishes the in-flight transfer (if any); returns how long that waited.
static uint32_t disp_finish(void) {
    if (s_feed_active) {
        uint64_t t = now_us();
        while (pf_busy()) tight_loop_contents();
        nt35510_feed_end();
        s_feed_active = false;
        xfer_note((uint32_t)(pf_stats.frame_us_sum - s_pf_sum_seen));
        s_pf_sum_seen = pf_stats.frame_us_sum;
        return (uint32_t)(now_us() - t);
    }
    if (!nt35510_draw_buf_dma_busy()) return 0;
    uint64_t t = now_us();
    while (!nt35510_draw_buf_dma_poll()) tight_loop_contents();
    uint32_t n; uint64_t sum;
    nt35510_xfer_stats(&n, &sum, NULL);
    if (n == s_nt_n_seen + 1) xfer_note((uint32_t)(sum - s_nt_sum_seen));
    s_nt_n_seen = n;
    s_nt_sum_seen = sum;
    return (uint32_t)(now_us() - t);
}

static void disp_show(int top) {
    int r1, n1, n2, w = s_doc.w;
    jdoc_view(&s_doc, top, &r1, &n1, &n2);
    const uint16_t *b1 = s_ring_nc + (size_t)r1 * w;
    if (s_stream) {
        volatile uint32_t *fifo;
        unsigned dreq;
        if (nt35510_feed_begin(s_x0, s_y0, w, s_vis, &fifo, &dreq)) {
            uintptr_t ring = PSRAM_BASE + JV_RING_OFF;   // pf derives the stream alias
            uintptr_t a1 = ring + (uintptr_t)r1 * w * 2u;
            uint32_t w1 = (uint32_t)n1 * w / 2u, w2 = (uint32_t)n2 * w / 2u;
            bool ok = w1 ? pf_start(PF_STREAM, s_chunk, fifo, dreq, NULL, 0, a1, w1, ring, w2)
                         : pf_start(PF_STREAM, s_chunk, fifo, dreq, NULL, 0, ring, w2, 0, 0);
            if (ok) {
                s_feed_active = true;
                return;
            }
            nt35510_feed_end();
        }
        printf("jview%s: stream start failed, using direct DMA\n", s_tag);
        s_stream = false;
        pf_sd_quiesce = true;
    }
    nt35510_draw_buf2_dma(s_x0, s_y0, w, s_vis, b1, (uint32_t)n1 * w, s_ring_nc, (uint32_t)n2 * w);
}

// ------------------------------------------------------------- profiling

// What a frame contained, for correlating overruns (a frame can count under
// several; "none" = only plain decoding, display and touch).
enum { FX_PROBE, FX_URGENT, FX_SWITCH, FX_OPEN, FX_REFILL, FX_YIELD, FX_NONE, FX_N };
static const char *const k_fx_name[FX_N] = { "header probe", "urgent probe", "session switch", "reopen",
                                             "SD refill", "decode yield", "none of these" };

// one frame's breakdown (us), kept for overrun frames
typedef struct {
    uint32_t t_ms, work, touch, dem_us, pre_us, probe_us, sw_us, open_us, refill_us, dwait;
    uint16_t dem_rows, pre_rows, speed;
    uint8_t gesture, probes, urgent, switches, opens, refills, restores, yields, runs;
} frec_t;

static frec_t s_ovr[OVR_LOG];
static int s_ovr_n;
static uint32_t s_ovr_dropped;

typedef struct {
    uint64_t t0;
    uint32_t frames, updates, overruns, lag_frames;
    uint64_t prev_frame, prev_update;
    uint32_t fi_min, fi_max, ui_min, ui_max, ui_n;
    uint64_t fi_sum, ui_sum;
    uint64_t touch_us, demand_us, prefetch_us, dstart_us, dwait_us, sleep_us, work_us;
    uint32_t touch_max, decode_max, dwait_max, work_max;
    uint32_t demand_rows, prefetch_rows;
    float speed_max;
    bool session;   // maxima span all gestures (the decoder's are reset per gesture)
    // session counters at the start
    uint32_t refills, refill_cyc, restores, reopens, discarded, cp_saved, cp_cyc, decoded;
    uint64_t strip_wait, strip_cache;
    uint32_t xfer_n;              // display transfers at the start
    uint64_t xfer_sum;
    uint32_t xfer_max;
    uint32_t pf_starve, pf_pauses;
    uint64_t pf_starve_cyc;
    uint32_t nt_pauses;
    uint64_t nt_pause_us;
    uint32_t probes, switches;    // document: files probed, decoder session switches (at the start)
    uint64_t probe_us;            // time in probes (this period)
    uint32_t urgent, opens, yields, kept_ev, sw_us, open_us;  // document counters at the start
    // frames by content, and overruns among them
    uint32_t fx_frames[FX_N], fx_ovr[FX_N], fx_max[FX_N];
    uint64_t ovr_excess;          // sum of (work - period) over overruns
    uint32_t ovr_excess_max;
    // power (100 ms samples of the INA226's ~75 ms running mean)
    double pw_sum, pw_idle_sum, pw_act_sum;
    uint32_t pw_n, pw_idle_n, pw_act_n;
    float pw_max;
} prof_t;

static uint32_t s_refill_max_all, s_row_max_all;

static void prof_begin(prof_t *p, uint64_t t) {
    memset(p, 0, sizeof *p);
    p->t0 = t;
    p->fi_min = p->ui_min = UINT32_MAX;
    const jstream_stats_t *s = &s_doc.st.dec;
    p->refills = s->refills;
    p->refill_cyc = s->refill_cyc_sum;
    p->restores = s->cp_restored;
    p->reopens = s->reopens;
    p->discarded = s->rows_discarded;
    p->cp_saved = s->cp_saved;
    p->cp_cyc = s->cp_save_cyc;
    p->decoded = s->rows_decoded;
    p->strip_wait = s_strip_wait_cyc;
    p->strip_cache = s_strip_cache_cyc;
    p->xfer_n = s_xfer_n;
    p->xfer_sum = s_xfer_sum;
    p->pf_starve = pf_stats.starve_events;
    p->pf_starve_cyc = pf_stats.starve_cyc;
    p->pf_pauses = pf_stats.pauses;
    nt35510_dma_pause_stats(&p->nt_pauses, &p->nt_pause_us);
    // Fold the decoder's per-gesture maxima into the session maxima before
    // resetting them for the next gesture.
    if (s_doc.st.dec.refill_cyc_max > s_refill_max_all) s_refill_max_all = s_doc.st.dec.refill_cyc_max;
    if (s_doc.st.dec.row_cyc_max > s_row_max_all) s_row_max_all = s_doc.st.dec.row_cyc_max;
    s_doc.st.dec.refill_cyc_max = 0;
    s_doc.st.dec.row_cyc_max = 0;
    p->probes = s_doc.st.probes;
    p->switches = s_doc.st.switches;
    p->probe_us = 0;
    p->urgent = s_doc.st.urgent_probes;
    p->opens = s_doc.st.opens;
    p->yields = s_doc.st.yields;
    p->kept_ev = s_doc.st.kept_evictions;
    p->sw_us = s_doc.st.switch_us;
    p->open_us = s_doc.st.open_us;
}

static void ovr_note(const frec_t *f) {
    if (s_ovr_n < OVR_LOG) s_ovr[s_ovr_n++] = *f;
    else s_ovr_dropped++;
}

// prints and empties the overrun log
static void ovr_flush(const char *what, uint32_t period) {
    for (int i = 0; i < s_ovr_n; i++) {
        const frec_t *f = &s_ovr[i];
        uint32_t known = f->touch + f->dem_us + f->pre_us + f->probe_us + f->dwait;
        printf("jview%s %s: overrun t=%.2f s (gesture %u, %u px/s): work %.2f ms (+%.2f) = touch %.2f + demand %.2f "
               "(%u rows) + prefetch %.2f (%u rows, %u runs, %u yields) + probes %.2f (%u%s) + display wait %.2f + "
               "other %.2f; within decode: switches %.2f (%u), reopens %.2f (%u), SD refills %.2f (%u), %u restores\n",
               s_tag, what, f->t_ms / 1000.0, f->gesture, f->speed, f->work / 1000.0, (f->work - period) / 1000.0,
               f->touch / 1000.0, f->dem_us / 1000.0, f->dem_rows, f->pre_us / 1000.0, f->pre_rows, f->runs, f->yields,
               f->probe_us / 1000.0, f->probes, f->urgent ? ", urgent" : "", f->dwait / 1000.0,
               (f->work > known ? f->work - known : 0) / 1000.0, f->sw_us / 1000.0, f->switches, f->open_us / 1000.0,
               f->opens, f->refill_us / 1000.0, f->refills, f->restores);
    }
    if (s_ovr_dropped) printf("jview%s %s: %lu more overruns not logged\n", s_tag, what, (unsigned long)s_ovr_dropped);
    s_ovr_n = 0;
    s_ovr_dropped = 0;
}

static void prof_print(const char *what, const prof_t *p, uint64_t t_end, uint32_t period) {
    double mhz = clock_get_hz(clk_sys) / 1e6;
    const jstream_stats_t *s = &s_doc.st.dec;
    double f = p->frames ? (double)p->frames : 1.0;
    double ms = (t_end - p->t0) / 1000.0;
    printf("jview%s %s: %lu frames in %.0f ms, %lu display updates; frame interval avg %.1f / min %.1f / max %.1f ms, "
           "%lu overruns (> %.1f ms); update interval avg %.1f / min %.1f / max %.1f ms (%.1f fps); "
           "%lu lag frames; top speed %.0f px/s\n",
           s_tag, what, (unsigned long)p->frames, ms, (unsigned long)p->updates,
           p->frames > 1 ? p->fi_sum / 1000.0 / (p->frames - 1) : 0.0, p->fi_min == UINT32_MAX ? 0.0 : p->fi_min / 1000.0,
           p->fi_max / 1000.0, (unsigned long)p->overruns, period / 1000.0,
           p->ui_n ? p->ui_sum / 1000.0 / p->ui_n : 0.0, p->ui_min == UINT32_MAX ? 0.0 : p->ui_min / 1000.0,
           p->ui_max / 1000.0, p->ui_n ? 1e6 * p->ui_n / (double)p->ui_sum : 0.0, (unsigned long)p->lag_frames,
           (double)p->speed_max);
    uint32_t refill_max = s->refill_cyc_max, row_max = s->row_cyc_max;
    if (p->session) {
        if (s_refill_max_all > refill_max) refill_max = s_refill_max_all;
        if (s_row_max_all > row_max) row_max = s_row_max_all;
    }
    uint32_t rows = s->rows_decoded - p->decoded, cps = s->cp_saved - p->cp_saved, refills = s->refills - p->refills;
    printf("jview%s %s: per frame avg/max ms: work %.2f/%.2f, touch %.2f/%.2f, decode %.2f/%.2f (demand %.2f, prefetch %.2f), "
           "display start %.3f, display DMA wait %.2f/%.2f, strip DMA wait %.3f, cache maint %.3f, sleep %.2f (%.0f%%)\n",
           s_tag, what, p->work_us / 1000.0 / f, p->work_max / 1000.0, p->touch_us / 1000.0 / f, p->touch_max / 1000.0,
           (p->demand_us + p->prefetch_us) / 1000.0 / f, p->decode_max / 1000.0, p->demand_us / 1000.0 / f,
           p->prefetch_us / 1000.0 / f, p->dstart_us / 1000.0 / f, p->dwait_us / 1000.0 / f, p->dwait_max / 1000.0,
           (s_strip_wait_cyc - p->strip_wait) / mhz / 1000.0 / f, (s_strip_cache_cyc - p->strip_cache) / mhz / 1000.0 / f,
           p->sleep_us / 1000.0 / f, ms > 0 ? 100.0 * p->sleep_us / 1000.0 / ms : 0.0);
    printf("jview%s %s: decoder: %lu MCU rows (%lu demand, %lu prefetch; %.0f us/row incl. refills), %lu refills "
           "(avg %.0f / max %.0f us), slowest row %.0f us, %lu restores, %lu reopens, %lu rows discarded, "
           "%lu checkpoints (%.0f us each)\n",
           s_tag, what, (unsigned long)rows, (unsigned long)p->demand_rows, (unsigned long)p->prefetch_rows,
           rows ? (p->demand_us + p->prefetch_us) / (double)rows : 0.0, (unsigned long)refills,
           refills ? (s->refill_cyc_sum - p->refill_cyc) / mhz / refills : 0.0, refill_max / mhz,
           row_max / mhz, (unsigned long)(s->cp_restored - p->restores), (unsigned long)(s->reopens - p->reopens),
           (unsigned long)(s->rows_discarded - p->discarded), (unsigned long)cps,
           cps ? (s->cp_save_cyc - p->cp_cyc) / mhz / cps : 0.0);
    uint32_t np = s_doc.st.probes - p->probes, nsw = s_doc.st.switches - p->switches;
    uint32_t nop = s_doc.st.opens - p->opens, nun = nsw - nop;
    if (np || nsw)
        printf("jview%s %s: document: %lu files probed (%.2f ms each, %lu urgent), %lu decoder session switches (%lu "
               "unparks, %.2f ms avg, max %.2f; %lu reopens after eviction, %.2f ms avg; %lu evictions inside the "
               "look-ahead), %lu decode yields\n",
               s_tag, what, (unsigned long)np, np ? p->probe_us / 1000.0 / np : 0.0,
               (unsigned long)(s_doc.st.urgent_probes - p->urgent), (unsigned long)nsw, (unsigned long)nun,
               nun ? (s_doc.st.switch_us - p->sw_us) / 1000.0 / nun : 0.0, s_doc.st.switch_us_max / 1000.0,
               (unsigned long)nop, nop ? (s_doc.st.open_us - p->open_us) / 1000.0 / nop : 0.0,
               (unsigned long)(s_doc.st.kept_evictions - p->kept_ev), (unsigned long)(s_doc.st.yields - p->yields));
    printf("jview%s %s: overruns by frame content (frames / overruns / max work ms):", s_tag, what);
    for (int i = 0; i < FX_N; i++)
        printf(" %s %lu/%lu/%.1f%s", k_fx_name[i], (unsigned long)p->fx_frames[i], (unsigned long)p->fx_ovr[i],
               p->fx_max[i] / 1000.0, i + 1 < FX_N ? ";" : "");
    printf("; excess over %.1f ms avg %.2f / max %.2f ms\n", period / 1000.0,
           p->overruns ? p->ovr_excess / 1000.0 / p->overruns : 0.0, p->ovr_excess_max / 1000.0);
    uint32_t xn = s_xfer_n - p->xfer_n, ntp; uint64_t ntus;
    nt35510_dma_pause_stats(&ntp, &ntus);
    if (s_stream) {
        uint32_t se = pf_stats.starve_events - p->pf_starve;
        printf("jview%s %s: display: stream %lu KB chunks, %lu transfers avg %.2f / max %.2f ms; P waited for X %lu "
               "times (%.3f ms/transfer); paused for SD %lu times\n",
               s_tag, what, (unsigned long)(s_chunk / 1024u), (unsigned long)xn,
               xn ? (s_xfer_sum - p->xfer_sum) / 1000.0 / xn : 0.0, p->xfer_max / 1000.0, (unsigned long)se,
               xn ? (pf_stats.starve_cyc - p->pf_starve_cyc) / mhz / 1000.0 / xn : 0.0,
               (unsigned long)(pf_stats.pauses - p->pf_pauses));
    } else {
        printf("jview%s %s: display: direct DMA + SD pause, %lu transfers avg %.2f / max %.2f ms (incl. pauses); "
               "paused %lu times, %.2f ms\n",
               s_tag, what, (unsigned long)xn, xn ? (s_xfer_sum - p->xfer_sum) / 1000.0 / xn : 0.0,
               p->xfer_max / 1000.0, (unsigned long)(ntp - p->nt_pauses), (ntus - p->nt_pause_us) / 1000.0);
    }
    if (p->pw_n)
        printf("jview%s %s: power: avg %.0f mW (%lu samples, max %.0f); active windows %.0f mW (%lu), idle windows "
               "%.0f mW (%lu)\n",
               s_tag, what, p->pw_sum / p->pw_n, (unsigned long)p->pw_n, (double)p->pw_max,
               p->pw_act_n ? p->pw_act_sum / p->pw_act_n : 0.0, (unsigned long)p->pw_act_n,
               p->pw_idle_n ? p->pw_idle_sum / p->pw_idle_n : 0.0, (unsigned long)p->pw_idle_n);
}

static void prof_power(prof_t *p, float mw, bool idle) {
    double d = (double)mw;
    p->pw_sum += d;
    p->pw_n++;
    if (mw > p->pw_max) p->pw_max = mw;
    if (idle) { p->pw_idle_sum += d; p->pw_idle_n++; }
    else { p->pw_act_sum += d; p->pw_act_n++; }
}

// ------------------------------------------------------------ touch input

static bool touch_input(void *ctx, uint32_t t_us, int *x, int *y) {
    (void)ctx;
    (void)t_us;
    return cst3240_read(x, y);
}

// ----------------------------------------------------------------- viewer

// running cost estimates (us)
static float s_row_us = 1900.0f;    // one MCU row, refills included
static float s_probe_us = 8000.0f;  // a header probe / a reopen (f_open + header + parking the active session)
static float s_switch_us = 1500.0f; // a session switch (park + unpark; the window refill is in the row)

// deadline-aware decoding: a run goes on with another MCU row only while one
// more row + a refill margin fits before s_yield_at
static bool s_yield_on;
static uint64_t s_yield_at;
static int vw_more(void *ctx) {
    (void)ctx;
    if (!s_yield_on) return 1;
    return (int64_t)s_yield_at - (int64_t)now_us() > (int64_t)(s_row_us + REFILL_MARGIN_US + ROW_SLACK_US);
}
static uint32_t vw_now(void *ctx) {
    (void)ctx;
    return (uint32_t)now_us();
}
static inline float ewma(float e, float x) { return 0.75f * e + 0.25f * x; }

static int decode_run(const jdoc_run_t *run, uint64_t *us, uint32_t *rows) {
    uint32_t d0 = s_doc.st.dec.rows_decoded, sw0 = s_doc.st.switches, op0 = s_doc.st.opens;
    uint32_t swu0 = s_doc.st.switch_us, opu0 = s_doc.st.open_us;
    uint64_t t = now_us();
    int r = jdoc_exec(&s_doc, run);
    uint64_t dt = now_us() - t;
    uint32_t n = s_doc.st.dec.rows_decoded - d0;
    *us += dt;
    *rows += n;
    if (s_doc.st.opens != op0) s_probe_us = ewma(s_probe_us, (float)(s_doc.st.open_us - opu0));
    else if (s_doc.st.switches != sw0) s_switch_us = ewma(s_switch_us, (float)(s_doc.st.switch_us - swu0));
    else if (n) s_row_us = ewma(s_row_us, (float)dt / (float)n); // a switch's cost would skew the per-row estimate
    return r;
}

int jpeg_viewer_run(FATFS *fs, const char *path, const jv_cfg_t *cfg_in) {
    jv_cfg_t cfg = *cfg_in;
    if (!cfg.fps) cfg.fps = JV_FPS_DEFAULT;
    if (!cfg.cp_interval) cfg.cp_interval = JSTREAM_CP_INTERVAL_DEFAULT;
    if (!cfg.input) cfg.input = touch_input;
    if (!cfg.chunk_bytes) cfg.chunk_bytes = 8192;
    const uint32_t period = 1000000u / (uint32_t)cfg.fps;
    s_tag = "";
    static char tagbuf[24];
    if (cfg.tag && cfg.tag[0]) { snprintf(tagbuf, sizeof tagbuf, "[%s]", cfg.tag); s_tag = tagbuf; }
    bool can_stream = cfg.stage && cfg.stage_bytes >= 2u * cfg.chunk_bytes && !((uintptr_t)cfg.stage & 3u);
    s_stream = cfg.disp == JV_DISP_STREAM || (cfg.disp == JV_DISP_AUTO && can_stream);
    if (s_stream && !can_stream) {
        printf("jview%s: stream path needs a %lu-byte stage, using direct DMA\n", s_tag, (unsigned long)(2u * cfg.chunk_bytes));
        s_stream = false;
    }
    s_chunk = cfg.chunk_bytes;
    s_feed_active = false;

    uint64_t t_open = now_us();
    s_fs = fs;
    s_path0 = path;
    s_chain_fn = cfg.chain_n > 0 ? cfg.chain_path : NULL;
    s_chain_ctx = cfg.chain_ctx;
    int chain_n = s_chain_fn ? cfg.chain_n : 1, chain_start = s_chain_fn ? cfg.chain_start : 0;
    if (chain_n > JDOC_MAX_FILES) chain_n = JDOC_MAX_FILES;
    if (chain_start < 0 || chain_start >= chain_n) { chain_start = 0; s_chain_fn = NULL; chain_n = 1; }
    s_cp_interval = cfg.cp_interval;
    s_cp_cap = (int)(JV_CP_BYTES / JDOC_SLOTS / sizeof(JPEGCHECKPOINT));
    const bool legacy = cfg.sched_legacy;
    s_yield_on = false;   // first screen: all of it
    if ((uint32_t)JPEG_sessionSize() > JV_PARK_BYTES) {
        printf("jview%s: decoder session (%d B) exceeds the park slot\n", s_tag, JPEG_sessionSize());
        return JV_E_OPEN;
    }
    void *park[JDOC_SLOTS];
    for (int i = 0; i < JDOC_SLOTS; i++) park[i] = (void *)(PSRAM_BASE + JV_PARK_OFF + (uint32_t)i * JV_PARK_BYTES);
    s_ring_nc = (uint16_t *)(PSRAM_NC_BASE + JV_RING_OFF);
    jdoc_ops_t ops = { df_open, df_close, ro_begin, ro_put, ro_finish, ro_clear, NULL, vw_more, vw_now };
    int tag_cap = cfg.ring_rows > 0 && cfg.ring_rows < JV_TAG_CAP ? cfg.ring_rows : JV_TAG_CAP;
    int r = jdoc_open(&s_doc, &ops, chain_n, chain_start, park, legacy ? JV_LEGACY_SLOTS : JDOC_SLOTS, s_tags, tag_cap,
                      JV_RING_BYTES, PANEL_H, cfg.cp_interval);
    if (r == JSTREAM_E_UNSUPPORTED) return JV_E_UNSUPPORTED;
    if (r == JSTREAM_E_ARG) return JV_E_UNSUPPORTED;
    if (r) return r == JSTREAM_E_IO ? JV_E_IO : JV_E_OPEN;
    int w = s_doc.w, mh = s_doc.f[chain_start].mh;
    s_vis = s_doc.vis;
    uint64_t open_us = now_us() - t_open;

    uint64_t t = now_us();
    xip_cache_clean_all();
    xip_cache_invalidate_all();
    uint32_t cache_us = (uint32_t)(now_us() - t);

    s_x0 = (PANEL_W - w) / 2;
    s_y0 = (PANEL_H - s_vis) / 2;
    int top0 = 0;   // the opened file's top, unless the document below it is shorter than the screen
    if (top0 > jdoc_max_top(&s_doc)) top0 = jdoc_max_top(&s_doc);
    if (top0 < jdoc_top(&s_doc)) top0 = jdoc_top(&s_doc);
    disp_finish();
    if (s_stream) {
        pf_init(cfg.stage, cfg.stage_bytes);
        pf_set_expect(false, 0, 0);
        pf_set_repeat(false);
        pf_sd_quiesce = false;    // the stream path is not paused for SD
        s_pf_sum_seen = 0;
    }
    nt35510_xfer_stats(&s_nt_n_seen, &s_nt_sum_seen, NULL);
    s_xfer_n = s_xfer_max = 0;
    s_xfer_sum = 0;
    t = now_us();
    if (w < PANEL_W || s_vis < PANEL_H) nt35510_fill(0x0000);
    uint32_t fill_us = (uint32_t)(now_us() - t);

    // first screen: all of it, then one uncontended transfer, timed
    s_strip_wait_cyc = s_strip_cache_cyc = 0;
    uint64_t first_us = 0;
    uint32_t first_rows = 0;
    int k;
    jdoc_run_t run;
    jdoc_set_window(&s_doc, top0, 1);
    int first_io = 0;
    jdoc_look_t look0 = { 0, 0, 0, 0, 1 << 20, 0, legacy };
    while ((k = jdoc_plan(&s_doc, top0, 1, &look0, &run)) == JDOC_PLAN_DEMAND) {
        r = decode_run(&run, &first_us, &first_rows);
        if (r && ++first_io > 20) { jdoc_close(&s_doc); return JV_E_IO; }
    }
    bool selftest_ok = true;
    if (s_stream) {   // the stream path against CPU reads of the decoded ring, before trusting it
        uint32_t words = (uint32_t)s_vis * (uint32_t)w / 2u;
        if (words > 1024) words = 1024;
        selftest_ok = pf_stream_selftest(PSRAM_BASE + JV_RING_OFF, words, cfg.stage);
        if (!selftest_ok) {
            printf("jview%s: XIP stream self-test FAILED, using direct DMA\n", s_tag);
            s_stream = false;
            pf_sd_quiesce = true;
        }
    }
    t = now_us();
    disp_show(top0);
    uint32_t xfer_wait = disp_finish();
    uint32_t xfer_total = (uint32_t)(now_us() - t);  // window commands + DMA + drain
    double ttfs = (now_us() - t_open) / 1000.0;
    printf("jview%s open %s: %dx%d, MCU %d px; document: file %d of %d, files [%d, %d] probed so far (rows %d to %d), "
           "viewport %d rows; %s scheduling, %d decoder sessions; ring %d rows (%lu KB PSRAM), checkpoints every %d "
           "MCU rows (%d per file); "
           "open+header %.2f ms, cache clean+invalidate %lu us (once), panel fill %lu us; first screen %lu rows "
           "decoded in %.2f ms; panel transfer %lu us DMA, %lu us total incl. setup and drain (%dx%d, uncontended, %s) "
           "-> on screen %.2f ms after open\n",
           s_tag, path, w, s_doc.f[chain_start].h, mh, chain_start, chain_n, s_doc.lo, s_doc.hi, jdoc_top(&s_doc),
           jdoc_bottom(&s_doc), s_vis, legacy ? "legacy" : "deadline-aware", s_doc.slots, s_doc.RP, (unsigned long)((uint32_t)s_doc.RP * w * 2 / 1024), cfg.cp_interval, s_cp_cap,
           open_us / 1000.0, (unsigned long)cache_us, (unsigned long)fill_us, (unsigned long)first_rows,
           first_us / 1000.0, (unsigned long)s_xfer_max, (unsigned long)xfer_total, w, s_vis,
           s_stream ? "stream" : (selftest_ok ? "direct" : "direct after failed stream self-test"), ttfs);
    (void)xfer_wait;

    // ---- frame loop
    float pos = (float)top0, vel = 0, press_pos = 0;
    int shown = top0, dir_bias = 1, press_y = 0;
    int cur_file = jdoc_file_at(&s_doc, top0 + s_vis / 2);
    bool was_pressed = false, caught = false, moved = false, moving = false;
    uint64_t press_t = 0, t_start = now_us(), last_t = t_start, idle_since = t_start;
    struct { uint64_t t; float pos; } smp[8];
    int nsmp = 0;
    prof_t ges, ses;
    sdio_sdcard_stats_t sd0;
    sdio_sdcard_get_stats(&sd0);
    uint32_t pause_n0; uint64_t pause_us0;
    nt35510_dma_pause_stats(&pause_n0, &pause_us0);
    s_refill_max_all = s_row_max_all = 0;
    prof_begin(&ses, t_start);
    ses.session = true;
    prof_begin(&ges, t_start);
    int result = JV_EXIT_SCRIPT, gesture_no = 0, io_retries = 0;
    uint64_t pw_next = t_start + 100000;
    bool pw_busy = false, pw_first = true;

    for (;;) {
        uint64_t tf = now_us();
        uint32_t tnow = (uint32_t)(tf - t_start);
        if (cfg.max_ms && tnow >= cfg.max_ms * 1000u) { result = JV_EXIT_SCRIPT; break; }

        // 1. input + physics (the document grows as files are probed)
        int min_top = jdoc_top(&s_doc), max_top = jdoc_max_top(&s_doc);
        int x = 0, y = 0;
        uint64_t t0 = now_us();
        bool p = cfg.input(cfg.input_ctx, tnow, &x, &y);
        uint32_t touch_us = (uint32_t)(now_us() - t0);
        float dt = (float)(tf - last_t) / 1e6f;
        last_t = tf;
        bool tap = false;
        if (p && !was_pressed) {
            press_y = y;
            press_pos = pos;
            press_t = tf;
            caught = fabsf(vel) > FLING_MIN_V;
            vel = 0;
            moved = false;
            nsmp = 0;
        }
        if (p) {
            if (abs(press_y - y) > TAP_MOVE_PX) moved = true;
            pos = press_pos + (float)(press_y - y);
            if (pos < min_top) pos = (float)min_top;
            if (pos > max_top) pos = (float)max_top;
            if (nsmp == 8) { memmove(smp, smp + 1, 7 * sizeof smp[0]); nsmp = 7; }
            smp[nsmp].t = tf;
            smp[nsmp].pos = pos;
            nsmp++;
        } else if (was_pressed) {
            if (!moved && !caught && tf - press_t < TAP_MAX_US) tap = true;
            vel = 0;
            for (int i = 0; i < nsmp - 1; i++) // oldest sample within the last 100 ms
                if (tf - smp[i].t <= 100000) {
                    float span = (float)(smp[nsmp - 1].t - smp[i].t) / 1e6f;
                    if (span > 0.01f) vel = (smp[nsmp - 1].pos - smp[i].pos) / span;
                    break;
                }
            if (vel > FLING_MAX_V) vel = FLING_MAX_V;
            if (vel < -FLING_MAX_V) vel = -FLING_MAX_V;
            if (fabsf(vel) < FLING_MIN_V) vel = 0;
        } else if (vel != 0) {
            float e = expf(-dt / FLING_TAU_S);
            pos += vel * FLING_TAU_S * (1.0f - e);
            vel *= e;
            if (fabsf(vel) < FLING_STOP_V) vel = 0;
            if (pos <= min_top) { pos = (float)min_top; vel = 0; }
            if (pos >= max_top) { pos = (float)max_top; vel = 0; }
        }
        was_pressed = p;
        int target = (int)floorf(pos);
        float speed = fabsf(vel);
        if (p && nsmp >= 2) {
            float span = (float)(smp[nsmp - 1].t - smp[0].t) / 1e6f;
            if (span > 0) speed = fabsf(smp[nsmp - 1].pos - smp[0].pos) / span;
        }
        if (target > shown) dir_bias = 1;
        else if (target < shown) dir_bias = -1;
        bool now_moving = p || vel != 0 || target != shown;
        if (now_moving && !moving) { // gesture starts
            prof_begin(&ges, tf);
            gesture_no++;
        }

        // frame record: counters at the start
        frec_t fr;
        memset(&fr, 0, sizeof fr);
        const jdoc_stats_t *ds = &s_doc.st;
        uint32_t c_sw = ds->switches, c_op = ds->opens, c_swu = ds->switch_us, c_opu = ds->open_us;
        uint32_t c_rf = ds->dec.refills, c_rfc = ds->dec.refill_cyc_sum, c_rs = ds->dec.cp_restored;
        uint32_t c_y = ds->yields, c_runs = ds->runs, c_pr = ds->probes, c_ur = ds->urgent_probes;
        uint32_t probe_rf = 0, probe_rfc = 0;   // header reads inside probes (not decode refills)

        // 2.-3. window + demand within the budget
        uint64_t deadline = tf + period - 1000;
        s_yield_at = deadline;
        s_yield_on = !legacy;
        const int want = target;   // planning is for the wanted viewport, even when lagging
        jdoc_set_window(&s_doc, want, dir_bias);
        jdoc_look_t look = { 0 };
        look.ahead = AHEAD_MIN_PX + (int)(speed * LOOKAHEAD_S);
        look.behind = BEHIND_PX;
        look.lead = HDR_LEAD_MIN_PX > (int)(speed * HDR_LEAD_S) ? HDR_LEAD_MIN_PX : (int)(speed * HDR_LEAD_S);
        look.lead_back = HDR_LEAD_MIN_PX;
        look.legacy = legacy;
        uint64_t dem_us = 0, pre_us = 0;
        uint32_t dem_rows = 0, pre_rows = 0;
        for (;;) {
            int64_t left = (int64_t)deadline - (int64_t)now_us() - REFILL_MARGIN_US;
            int maxr = left > 0 ? (int)(left / s_row_us) : 0;
            look.max_rows = maxr < 1 ? 1 : maxr; // always make progress towards the viewport
            look.probe_ok = 0;
            k = jdoc_plan(&s_doc, want, dir_bias, &look, &run);
            if (k != JDOC_PLAN_DEMAND) break;
            r = decode_run(&run, &dem_us, &dem_rows);
            if (r == JSTREAM_E_IO && ++io_retries > 20) { result = JV_E_IO; goto done; }
            if (r == JSTREAM_YIELD || now_us() >= deadline) break;
        }
        // viewport not complete within budget: nearest complete position towards it
        int r1, n1, n2;
        bool lag = false;
        while (target != shown && !jdoc_view(&s_doc, target, &r1, &n1, &n2)) {
            lag = true;
            int step = target > shown ? -16 : 16;
            if (abs(target - shown) <= 16) target = shown;
            else target += step;
        }

        // 4. display
        uint32_t dwait = 0, dstart = 0, xfer_done_us = 0;
        bool update = target != shown && jdoc_view(&s_doc, target, &r1, &n1, &n2);
        if (update) {
            uint32_t n_before = s_xfer_n;
            uint64_t sum_before = s_xfer_sum;
            dwait = disp_finish();
            if (s_xfer_n == n_before + 1) xfer_done_us = (uint32_t)(s_xfer_sum - sum_before);
            t0 = now_us();
            disp_show(target);
            dstart = (uint32_t)(now_us() - t0);
            shown = target;
        }

        // 5. probes + prefetch while the panel DMA runs
        uint64_t probe_us = 0;
        for (;;) {
            int64_t left = (int64_t)deadline - (int64_t)now_us();
            int64_t lr = left - REFILL_MARGIN_US;
            int maxr = lr > 0 ? (int)(lr / s_row_us) : 0;
            look.max_rows = maxr > 0 ? maxr : 1;
            int64_t row_need = (int64_t)(s_row_us + REFILL_MARGIN_US + ROW_SLACK_US);
            int64_t open_need = (int64_t)(1.25f * s_probe_us) + ROW_SLACK_US;
            look.probe_ok = legacy || left > open_need;
            k = jdoc_plan(&s_doc, want, dir_bias, &look, &run);
            if (k == JDOC_PLAN_NONE || k == JDOC_PLAN_DEMAND) break; // demand left: next frame
            if (k == JDOC_PLAN_PROBE) {
                if (legacy) {
                    // over budget too when the document ends within two screens:
                    // the scroll range must grow before a fling reaches the end
                    bool urgent = want + 2 * s_vis >= jdoc_bottom(&s_doc) || want - s_vis < jdoc_top(&s_doc);
                    if (maxr < 1 && !urgent) break;
                }
                uint32_t p0 = s_doc.st.probes, rf0 = ds->dec.refills, rfc0 = ds->dec.refill_cyc_sum;
                t0 = now_us();
                jdoc_exec(&s_doc, &run);
                uint32_t pdt = (uint32_t)(now_us() - t0);
                probe_us += pdt;
                probe_rf += ds->dec.refills - rf0;
                probe_rfc += ds->dec.refill_cyc_sum - rfc0;
                if (s_doc.st.probes != p0) s_probe_us = ewma(s_probe_us, (float)pdt);
                continue;
            }
            if (legacy) {
                if (maxr < 1) break;
            } else {
                // the run's session work (unpark / reopen) comes before its first row
                int cost = jdoc_run_cost(&s_doc, &run);
                int64_t need = row_need + (cost == 1 ? (int64_t)s_switch_us : cost == 2 ? open_need : 0);
                if (left < need) break;
            }
            r = decode_run(&run, &pre_us, &pre_rows);
            if (r == JSTREAM_E_IO && ++io_retries > 20) { result = JV_E_IO; goto done; }
            if (r) break; // read error (retried next frame) or yield (deadline)
        }

        // profile this frame
        uint64_t t_end = now_us();
        uint32_t work = (uint32_t)(t_end - tf);
        double mhz_f = clock_get_hz(clk_sys) / 1e6;
        fr.t_ms = (uint32_t)((tf - t_start) / 1000u);
        fr.work = work;
        fr.touch = touch_us;
        fr.dem_us = (uint32_t)dem_us;
        fr.pre_us = (uint32_t)pre_us;
        fr.probe_us = (uint32_t)probe_us;
        fr.dwait = dwait;
        fr.dem_rows = (uint16_t)dem_rows;
        fr.pre_rows = (uint16_t)pre_rows;
        fr.speed = (uint16_t)(speed < 65535.0f ? speed : 65535.0f);
        fr.gesture = (uint8_t)gesture_no;
        fr.probes = (uint8_t)(ds->probes - c_pr);
        fr.urgent = (uint8_t)(ds->urgent_probes - c_ur);
        fr.opens = (uint8_t)(ds->opens - c_op);
        fr.switches = (uint8_t)(ds->switches - c_sw - fr.opens);   // unparks
        fr.sw_us = ds->switch_us - c_swu;
        fr.open_us = ds->open_us - c_opu;
        fr.refills = (uint8_t)(ds->dec.refills - c_rf - probe_rf);
        fr.refill_us = (uint32_t)((ds->dec.refill_cyc_sum - c_rfc - probe_rfc) / mhz_f);
        fr.restores = (uint8_t)(ds->dec.cp_restored - c_rs);
        fr.yields = (uint8_t)(ds->yields - c_y);
        fr.runs = (uint8_t)(ds->runs - c_runs);
        bool fx[FX_N] = { fr.probes > 0, fr.urgent > 0, fr.switches > 0, fr.opens > 0, fr.refills > 0, fr.yields > 0, false };
        fx[FX_NONE] = !(fx[FX_PROBE] || fx[FX_SWITCH] || fx[FX_OPEN] || fx[FX_REFILL] || fx[FX_YIELD]);
        bool overrun = work > period;
        if (overrun) ovr_note(&fr);
        prof_t *ps[2] = { &ges, &ses };
        for (int i = 0; i < 2; i++) {
            prof_t *q = ps[i];
            if (q->frames) {
                uint32_t fi = (uint32_t)(tf - q->prev_frame);
                q->fi_sum += fi;
                if (fi < q->fi_min) q->fi_min = fi;
                if (fi > q->fi_max) q->fi_max = fi;
            }
            q->prev_frame = tf;
            q->frames++;
            if (update) {
                if (q->updates) {
                    uint32_t ui = (uint32_t)(tf - q->prev_update);
                    q->ui_sum += ui;
                    q->ui_n++;
                    if (ui < q->ui_min) q->ui_min = ui;
                    if (ui > q->ui_max) q->ui_max = ui;
                }
                q->prev_update = tf;
                q->updates++;
            }
            if (lag) q->lag_frames++;
            if (overrun) {
                q->overruns++;
                q->ovr_excess += work - period;
                if (work - period > q->ovr_excess_max) q->ovr_excess_max = work - period;
            }
            for (int j = 0; j < FX_N; j++)
                if (fx[j]) {
                    q->fx_frames[j]++;
                    if (overrun) q->fx_ovr[j]++;
                    if (work > q->fx_max[j]) q->fx_max[j] = work;
                }
            q->touch_us += touch_us;
            if (touch_us > q->touch_max) q->touch_max = touch_us;
            q->demand_us += dem_us;
            q->prefetch_us += pre_us;
            q->probe_us += probe_us;
            q->demand_rows += dem_rows;
            q->prefetch_rows += pre_rows;
            if (dem_us + pre_us > q->decode_max) q->decode_max = (uint32_t)(dem_us + pre_us);
            if (xfer_done_us > q->xfer_max) q->xfer_max = xfer_done_us;
            q->dstart_us += dstart;
            q->dwait_us += dwait;
            if (dwait > q->dwait_max) q->dwait_max = dwait;
            q->work_us += work;
            if (work > q->work_max) q->work_max = work;
            if (speed > q->speed_max) q->speed_max = speed;
        }

        // file transitions (by the viewport's middle row)
        int fnow = jdoc_file_at(&s_doc, shown + s_vis / 2);
        if (fnow != cur_file && fnow >= 0) {
            if (cfg.verbose) {
                char fp[320];
                if (!file_path(fnow, fp, sizeof fp)) fp[0] = 0;
                printf("jview%s: t=%.2f s now in file %d of %d (%s), document row %d\n", s_tag, (t_end - t_start) / 1e6,
                       fnow, s_doc.n, fp, shown);
            }
            cur_file = fnow;
        }

        // gesture end: motion stopped, nothing left to show
        bool busy = now_moving || dem_rows || pre_rows || probe_us;
        if (moving && !now_moving && cfg.verbose) {
            char what[24];
            snprintf(what, sizeof what, "gesture %d", gesture_no);
            prof_print(what, &ges, t_end, period);
            ovr_flush(what, period);
        }
        moving = now_moving;
        if (tap) { result = JV_EXIT_TAP; break; }

        // power: one INA226 reading per 100 ms; the window counts as idle if no
        // frame in it moved, decoded or prefetched
        pw_busy |= busy;
        if (cfg.power && t_end >= pw_next) {
            float mw = cfg.power(cfg.power_ctx);
            if (!pw_first) { prof_power(&ges, mw, !pw_busy); prof_power(&ses, mw, !pw_busy); }
            pw_first = false;
            pw_busy = false;
            pw_next = t_end + 100000;
        }

        // 6. sleep until the next frame (20 Hz touch polling after 2 s idle)
        if (busy) idle_since = t_end;
        uint64_t next = tf + period;
        if (!busy && t_end - idle_since > 2000000) next = tf + 50000;
        uint64_t tn = now_us();
        if (tn < next) {
            uint64_t sl = next - tn;
            ges.sleep_us += sl;
            ses.sleep_us += sl;
            sleep_until(from_us_since_boot(next));
        }
    }
done:
    disp_finish();
    s_yield_on = false;
    ovr_flush("session", period);
    prof_print("session", &ses, now_us(), period);
    pf_sd_quiesce = true;
    printf("jview%s session: ring stats: %lu runs (%lu demand, %lu ahead, %lu behind), %lu rows stored, %lu io errors; "
           "document: files [%d, %d] of %d probed (%lu probes, %lu chain ends), %lu session switches, %lu reopens after "
           "eviction (%lu evictions), %lu decode errors, %lu rows cleared\n",
           s_tag, (unsigned long)s_doc.st.runs, (unsigned long)s_doc.st.demand_runs, (unsigned long)s_doc.st.ahead_runs,
           (unsigned long)s_doc.st.behind_runs, (unsigned long)s_doc.st.rows_stored, (unsigned long)s_doc.st.io_errors,
           s_doc.lo, s_doc.hi, s_doc.n, (unsigned long)s_doc.st.probes, (unsigned long)s_doc.st.chain_ends,
           (unsigned long)s_doc.st.switches, (unsigned long)s_doc.st.opens, (unsigned long)s_doc.st.evictions,
           (unsigned long)s_doc.st.decode_errors, (unsigned long)s_doc.st.cleared_rows);
    {
        sdio_sdcard_stats_t sd1;
        sdio_sdcard_get_stats(&sd1);
        uint32_t pn; uint64_t pus;
        nt35510_dma_pause_stats(&pn, &pus);
        printf("jview%s session: SD %lu reads (%lu blocks), %lu retries, %lu failures, %lu CRC errors, RXSTALL in %lu "
               "attempts; direct-path panel DMA paused %lu times for SD, %.2f ms total\n",
               s_tag, (unsigned long)(sd1.reads - sd0.reads), (unsigned long)(sd1.read_blocks - sd0.read_blocks),
               (unsigned long)(sd1.read_retries - sd0.read_retries), (unsigned long)(sd1.read_fails - sd0.read_fails),
               (unsigned long)(sd1.crc_errors - sd0.crc_errors), (unsigned long)(sd1.rx_stall_xfers - sd0.rx_stall_xfers),
               (unsigned long)(pn - pause_n0), (pus - pause_us0) / 1000.0);
    }
    jdoc_close(&s_doc);
    return result;
}

// --------------------------------------------------------------- benchmark

// scripted finger: strokes (press at y0, move linearly to y1 over dur, release)
typedef struct { uint32_t t0_ms, dur_ms; int y0, y1; const char *what; } stroke_t;
typedef struct { const stroke_t *k; unsigned n; uint32_t ms; const char *name; } script_t;
static const stroke_t k_script[] = {
    {   800, 1200, 700, 100, "slow drag up 500 px/s" },
    {  3500,  160, 650, 150, "flick up 3100 px/s" },
    {  6000,  160, 650, 150, "flick up 3100 px/s" },
    {  8500,  120, 700, 100, "flick up 5000 px/s" },
    { 11500,  160, 150, 650, "flick down 3100 px/s" },
    { 14000,  160, 150, 650, "flick down 3100 px/s" },
    { 16500, 2000, 100, 700, "steady drag down 300 px/s" },
    { 19500, 2000, 700, 100, "steady drag up 300 px/s" },
};
// A chapter of strips (multi-file document), forward through ~30 files and
// back across ~6: file boundaries at slow, medium and top fling speeds.
// Flings travel about v * 0.35 s (3100 px/s: ~1.1k px, 8000: ~2.8k px).
static const stroke_t k_script_doc[] = {
    {   800, 1200, 700, 100, "slow drag up 500 px/s" },
    {  2500,  160, 650, 150, "flick up 3100 px/s" },
    {  4100,  160, 650, 150, "flick up 3100 px/s" },
    {  5700,  160, 650, 150, "flick up 3100 px/s" },
    {  7300,  160, 650, 150, "flick up 3100 px/s" },
    {  8900,  160, 650, 150, "flick up 3100 px/s" },
    { 10500,  160, 650, 150, "flick up 3100 px/s" },
    { 12100,  120, 700, 100, "flick up 5000 px/s" },
    { 14000,  120, 700, 100, "flick up 5000 px/s" },
    { 15900,  120, 700, 100, "flick up 5000 px/s" },
    { 17800,   80, 750,  50, "fling up 8000 px/s" },
    { 20000,   80, 750,  50, "fling up 8000 px/s" },
    { 22200,   80, 750,  50, "fling up 8000 px/s" },
    { 24400,   80, 750,  50, "fling up 8000 px/s" },
    { 26600,   80, 750,  50, "fling up 8000 px/s" },
    { 28800,   80, 750,  50, "fling up 8000 px/s" },
    { 31000,   80,  50, 750, "fling down 8000 px/s" },
    { 33200,   80,  50, 750, "fling down 8000 px/s" },
    { 35400,  160, 150, 650, "flick down 3100 px/s" },
    { 37000, 3000, 700, 100, "steady drag up 200 px/s" },
    { 40500,  160, 650, 150, "flick up 3100 px/s" },
};
static const script_t k_scripts[] = {
    { k_script, sizeof k_script / sizeof k_script[0], 23000, "single image" },
    { k_script_doc, sizeof k_script_doc / sizeof k_script_doc[0], 44000, "chapter" },
};

static bool script_input(void *ctx, uint32_t t_us, int *x, int *y) {
    const script_t *sc = (const script_t *)ctx;
    uint32_t t = t_us / 1000;
    for (unsigned i = 0; i < sc->n; i++) {
        const stroke_t *s = &sc->k[i];
        if (t < s->t0_ms || t > s->t0_ms + s->dur_ms) continue;
        float f = (float)(t - s->t0_ms) / (float)s->dur_ms;
        *x = 240;
        *y = s->y0 + (int)((float)(s->y1 - s->y0) * f);
        return true;
    }
    return false;
}

int jpeg_viewer_bench(FATFS *fs, const char *path, const jv_cfg_t *base) {
    jv_cfg_t cfg = { 0 };
    if (base) cfg = *base;
    const char *tag = cfg.tag ? cfg.tag : "";
    const script_t *sc = &k_scripts[cfg.script == 1 ? 1 : 0];
    printf("\njview bench [%s] %s: %s script (%lu s), %s scheduling; scripted gestures:", tag, path, sc->name,
           (unsigned long)(sc->ms / 1000u), cfg.sched_legacy ? "legacy" : "deadline-aware");
    for (unsigned i = 0; i < sc->n; i++) printf(" %u:%s;", i + 1, sc->k[i].what);
    printf("\n");
    cfg.input = script_input;
    cfg.input_ctx = (void *)sc;
    cfg.max_ms = sc->ms;
    cfg.verbose = true;
    int r = jpeg_viewer_run(fs, path, &cfg);
    printf("jview bench [%s] %s: result %d\n", tag, path, r);
    return r;
}
