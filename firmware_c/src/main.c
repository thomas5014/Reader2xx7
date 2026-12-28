// main.c -- bare-metal (no MicroPython) firmware for RPR480: display +
// touch + LVGL, running the same C drivers proven in the MicroPython build
// (nt35510_c/, cst3240_c/) with no interpreter, VM, or REPL underneath.
//
// Architecture, compared to the MicroPython version (modlvport.c):
//   - There's no mp_obj_t wrapping, no qstr table, no GC heap. Every
//     function here is just a C function; main() is the actual entry
//     point (the chip's boot ROM calls it directly, via a small pico-sdk
//     runtime that sets up the stack and clocks first), not something
//     invoked from a Python bytecode loop.
//   - LVGL's single global state struct lives in .bss as an ordinary
//     static variable (see lv_conf.h: LV_ENABLE_GLOBAL_CUSTOM is left at
//     its default of 0), initialized once by lv_init() and never torn
//     down -- there's no soft reset here to tear it down *for*.
//   - stdio_init_all() wires libc's printf to USB CDC via TinyUSB. That's
//     the same underlying transport MicroPython's REPL used, and it has
//     the same fundamental limitation we hit repeatedly debugging the
//     MicroPython build: a printf that's still queued when the board
//     hard-faults may never reach the host. Removing MicroPython doesn't
//     fix that by itself -- the real fix, if this comes up again, is a
//     debug probe (SWD) or a polled (non-USB) UART for crash-path logging.
//   - There's no REPL at all. Every change here means edit -> rebuild ->
//     reflash -> observe, not "type one line and see what happens". That
//     trade (lose interactive testing, gain a much lighter, fully-C image
//     with none of the MicroPython-specific failure modes we spent a lot
//     of time on) is the whole point of this experiment.
//
// What's deliberately NOT here yet, to keep this first skeleton small:
//   - CYW43 / WiFi -- not linked in at all. --- scary shit
// All three are addable later the same way nt35510_c/cst3240_c were: pull
// the existing C code in, write whatever small amount of glue main() needs.

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <malloc.h>
#include <math.h>

#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "hardware/watchdog.h"
#include "hardware/dma.h"
#include "hardware/vreg.h"
#include "hardware/regs/addressmap.h"

#include "lvgl/lvgl.h"
#include "nt35510_c/nt35510.h"
#include "cst3240_c/cst3240.h"
#include "RV3028.h"
#include "INA226.h"
#include "BUSADC.h"
#include "WS2818.h"
#include "LIS2DW12.h"
#include "SDIO.h"
#include "DRV2605L.h"
#include "PSRAM.h"
#include "jpeg_decode.h"
#include "jpeg_stream_fatfs.h"
#include "jpeg_viewer.h"
#include "psram_feed.h"
#include "jpeg_prof.h"
#include "usb_drive.h"
#include "ff.h"
#include "diskio.h"

void psram_feed_bench(FATFS *fs, const char *path, uint32_t *stage, uint32_t stage_bytes); // psram_feed_bench.c
void psram_feed_wr_check(uint32_t *stage, uint32_t stage_bytes);                           // psram_feed_bench.c

// Pause any in-flight direct-path panel DMA (nt35510_draw_buf2_dma from
// uncached PSRAM) while the SD card transfers (see SDIO.c's
// sdio_bus_quiesce): SD reads at 43 MHz see CRC errors while it runs.
// pf_* transfers (psram_feed.c) are paused too unless pf_sd_quiesce is
// cleared -- the viewer's stream path and the benchmark's no-pause runs.
void sdio_bus_quiesce(bool on) {
    if (on) {
        nt35510_dma_pause();
        if (pf_sd_quiesce) pf_pause();
    } else {
        if (pf_sd_quiesce) pf_resume();
        nt35510_dma_resume();
    }
}

#define PSRAMSC_PIN 47
// >0: after a good PSRAM bring-up, keep resetting (alternating watchdog
// timeout / forced reboot) until this many boots since power-on, then go on
// and print a summary (psram_diag_reboot_test). Set with cmake -DPSRAM_REBOOT_TEST=n.
#ifndef PSRAM_REBOOT_TEST
#define PSRAM_REBOOT_TEST 0
#endif

// Scratch layout in PSRAM for the JPEG viewer: compressed source bytes read
// straight off the SD card at PSRAM_BASE, decoded RGB565 pixels starting
// 1MB in. Any realistic e-reader page JPEG is well under 1MB compressed,
// and a full LV_W x LV_H RGB565 frame is well under that too (480*800*2 =
// ~750KB) -- generous headroom on both sides of a hard split, no overlap.
#define JPEG_SRC_OFFSET 0
#define JPEG_RGB_OFFSET (1024 * 1024)
// 1: tapping a JPEG opens the scrolling viewer (jpeg_viewer.c: streamed
// through a 32 KB SRAM window into a 3200-row PSRAM ring, touch drag with
// inertia, 30 FPS); progressive / too-wide / odd-width files fall back to
// the whole-file LVGL viewer below. 0: whole-file viewer only.
#define VIEWER_SCROLL 1

// cumiliative system power in  mili watt hours
static float sys_power_total = 0;

// File system objects and save states
static char cur_path[256] = "/";
// Current folder's entries, sorted by name (folders first, then files; natural
// order, see natcmp). Names are packed into row_names rather than a full
// FF_LFN_BUF slot each, so a big folder costs ~its name bytes. A folder with
// more than FS_MAX_ENTRIES entries or FS_NAME_POOL bytes of names is cut off
// (row_truncated). LVGL gets FS_PAGE_ROWS buttons at a time: every list button
// is a few hundred bytes of LVGL heap, too much for a whole big folder.
#define FS_MAX_ENTRIES 1024
#define FS_NAME_POOL   (24 * 1024)
#define FS_PAGE_ROWS   100
typedef struct { uint16_t off; bool is_dir; } fs_row_t;   // off: into row_names
static fs_row_t row_info[FS_MAX_ENTRIES];
static char row_names[FS_NAME_POOL];
static int row_count;          // entries of row_info filled by read_dir()
static bool row_truncated;     // the folder had more than fit
static int list_page;          // page of the file list LVGL shows
#define ROW_NAME(i) (row_names + row_info[i].off)
static lv_obj_t *file_list;   // so the click callback can get back to the list widget

// Natural name order: digit runs compare by value ("2.jpg" before "10.jpg"),
// letters case-insensitively.
static int natcmp(const char *a, const char *b) {
    while (*a && *b) {
        if (*a >= '0' && *a <= '9' && *b >= '0' && *b <= '9') {
            while (*a == '0') a++;
            while (*b == '0') b++;
            const char *ea = a, *eb = b;
            while (*ea >= '0' && *ea <= '9') ea++;
            while (*eb >= '0' && *eb <= '9') eb++;
            if (ea - a != eb - b) return (int)((ea - a) - (eb - b)); // more digits = larger
            for (; a < ea; a++, b++)
                if (*a != *b) return *a - *b;
            continue;
        }
        int ca = (*a >= 'A' && *a <= 'Z') ? *a + 32 : *a, cb = (*b >= 'A' && *b <= 'Z') ? *b + 32 : *b;
        if (ca != cb) return ca - cb;
        a++;
        b++;
    }
    return (unsigned char)*a - (unsigned char)*b;
}

static FATFS fs;
static bool s_fs_mounted;   // FatFs mounted on the device (not while the card is a USB drive)

// Set to 1 to run the boot-time SDIO/copy/FatFs benchmarks below. Off by
// default: compiling them out also tests whether their presence shifted
// JPEGDEC's flash layout enough to change its XIP-cache behaviour.
#define RUN_BOOT_BENCHMARKS 0

// Set to 1 to run the boot-time JPEG decode profiler (jpeg_profile.c) on the
// test images below. Off: the profiler and its instrumented decoder copy are
// dropped by the linker.
#define RUN_JPEG_PROFILE 0

// Set to 1 to run the boot-time streamed-decode benchmark
// (jpeg_stream_bench.c): time to first screen, bytes read, refill latency,
// seeks, checkpoint spacing, all pixel-compared with the whole-file decoder.
#define RUN_JPEG_STREAM_BENCH 0
void jpeg_stream_bench(FATFS *fs, const char *name);

// Set to 1 to run the boot-time scrolling-viewer benchmark (jpeg_viewer.c):
// scripted drags and flings on Leviathen, profiled per gesture (~23 s, drawn
// on the panel before LVGL starts).
#define RUN_PSRAM_FEED_BENCH 0   // PSRAM -> panel transfer paths + SD stress (psram_feed_bench.c, ~5 min)
#define RUN_JPEG_VIEWER_BENCH 0  // viewer prev/new/fallback comparison with INA226 power (~2 min)
#define RUN_CHAPTER_BENCH 0      // multi-file viewer, legacy vs deadline-aware scheduling, scripted (~3 min)
#define CHAPTER_BENCH_DIR "/tbate/c001"

// Verification-only checks, off in production:
// RUN_PANEL_TIMING_CHECK: logic capture of the panel WR strobe (spec DMA path
//   and the bit-banged command/fill/draw_buf paths) against the NT35510
//   write timing limits, ~2 ms, before LVGL starts. Prints "pfb wr ..." lines.
// RUN_POWER_BASELINE: INA226 power breakdown (panel content, LED, CPU spin,
//   backlight 50/25/0 %, display off, panel sleep), ~15 s before LVGL starts.
//   Prints "pwr ..." lines.
#define RUN_PANEL_TIMING_CHECK 0
#define RUN_POWER_BASELINE 0

#if RUN_BOOT_BENCHMARKS
// ── Temporary diagnostics: SRAM budget, SRAM->PSRAM copy cost, FatFs read
// throughput per diskio staging size. Called once at boot after mount.
// PSRAM scratch for the copy test sits well clear of the JPEG regions; the
// cached and uncached runs use separate offsets so dirty XIP-cache lines from
// one can't later be written back over the other's data.
#define BENCH_PSRAM_CACHED_OFFSET   (4 * 1024 * 1024)
#define BENCH_PSRAM_UNCACHED_OFFSET (5 * 1024 * 1024)
#define PSRAM_UNCACHED_BASE (XIP_NOCACHE_NOALLOC_BASE + (PSRAM_BASE - XIP_BASE))

extern char end, __HeapLimit;

static void report_sram(void) {
    uint32_t used = (uint32_t)&end - SRAM_BASE;
    uint32_t avail = (uint32_t)&__HeapLimit - (uint32_t)&end;
    printf("SRAM: main bank %lu KB, static .data/.bss %lu KB, free above .bss %lu KB "
           "(heap/malloc draws from this; stacks live in separate 2x4 KB scratch)\n",
           (unsigned long)(((uint32_t)&__HeapLimit - SRAM_BASE) / 1024),
           (unsigned long)(used / 1024), (unsigned long)(avail / 1024));
}

static uint32_t s_copy_src[32 * 1024 / 4];

static uint64_t dma_copy_us(int ch, void *dst, const void *src, size_t bytes) {
    dma_channel_config c = dma_channel_get_default_config(ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, true);
    uint64_t t0 = time_us_64();
    dma_channel_configure(ch, &c, dst, src, bytes / 4, true);
    dma_channel_wait_for_finish_blocking(ch);
    return time_us_64() - t0;
}

static void benchmark_sram_to_psram_copy(void) {
    for (size_t i = 0; i < count_of(s_copy_src); i++) s_copy_src[i] = i * 2654435761u;

    int ch = dma_claim_unused_channel(false);
    if (ch < 0) printf("copy bench: no free DMA channel, DMA column skipped\n");

    static const struct { const char *name; uintptr_t base; } dsts[] = {
        { "cached  ", PSRAM_BASE + BENCH_PSRAM_CACHED_OFFSET },
        { "uncached", PSRAM_UNCACHED_BASE + BENCH_PSRAM_UNCACHED_OFFSET },
    };
    static const uint32_t kbs[] = { 4, 8, 16, 32 };
    for (size_t d = 0; d < count_of(dsts); d++) {
        uint8_t *dst = (uint8_t *)dsts[d].base;
        for (size_t k = 0; k < count_of(kbs); k++) {
            size_t bytes = kbs[k] * 1024;

            uint64_t t0 = time_us_64();
            memcpy(dst, s_copy_src, bytes);
            uint64_t memcpy_us = time_us_64() - t0;

            uint64_t dma_us = 0;
            bool dma_ok = false;
            if (ch >= 0) {
                memset(dst, 0, bytes);
                dma_us = dma_copy_us(ch, dst, s_copy_src, bytes);
                dma_ok = memcmp(dst, s_copy_src, bytes) == 0;
            }

            printf("copy bench: %s %2lu KB  memcpy %5llu us %6.2f MB/s | DMA %5llu us %6.2f MB/s %s\n",
                   dsts[d].name, (unsigned long)kbs[k],
                   (unsigned long long)memcpy_us, memcpy_us ? (double)bytes / memcpy_us : 0.0,
                   (unsigned long long)dma_us, dma_us ? (double)bytes / dma_us : 0.0,
                   ch < 0 ? "n/a" : (dma_ok ? "verify ok" : "VERIFY FAIL"));
        }
    }

    if (ch >= 0) dma_channel_unclaim(ch);
}

static void benchmark_fatfs_read_per_stage(const char *path) {
    FIL f;
    if (f_open(&fs, &f, path, FA_READ) != FR_OK) {
        printf("fatfs bench: can't open %s, skipped\n", path);
        return;
    }
    UINT size = (UINT)f_size(&f);
    if (size > JPEG_RGB_OFFSET - JPEG_SRC_OFFSET) size = JPEG_RGB_OFFSET - JPEG_SRC_OFFSET;
    uint8_t *dst = (uint8_t *)(PSRAM_BASE + JPEG_SRC_OFFSET);

    // Untimed warm-up pass so the first timed stage size doesn't pay any
    // cold-start cost (card-side caching, FAT chain first walk) the rest don't.
    UINT br;
    f_read(&f, dst, size, &br);

    UINT saved = diskio_get_stage_sectors();
    static const UINT stages[] = { 8, 16, 32, 64 };
    for (size_t i = 0; i < count_of(stages); i++) {
        diskio_set_stage_sectors(stages[i]);
        f_lseek(&f, 0);

        sdio_sdcard_stats_t before, after;
        sdio_sdcard_get_stats(&before);
        uint64_t t0 = time_us_64();
        FRESULT r = f_read(&f, dst, size, &br);
        uint64_t us = time_us_64() - t0;
        sdio_sdcard_get_stats(&after);

        printf("fatfs bench: stage %2u KB  %lu bytes %6llu us %5.2f MB/s  crc=%lu retries=%lu fails=%lu %s\n",
               stages[i] / 2, (unsigned long)br, (unsigned long long)us,
               us ? (double)br / us : 0.0,
               (unsigned long)(after.crc_errors - before.crc_errors),
               (unsigned long)(after.read_retries - before.read_retries),
               (unsigned long)(after.read_fails - before.read_fails),
               (r == FR_OK && br == size) ? "ok" : "FAIL");
    }
    diskio_set_stage_sectors(saved);
    f_close(&f);
}
#endif


#define BACKLIGHT_PIN 20
#define SYSPWROFF_PIN 40

#define LV_W 480
#define LV_H 800

// One partial-render buffer, 80 lines (76.8 KB) -- same size/strategy as
// modlvport.c: render a horizontal strip, blocking-DMA it out, repeat.
// Double-buffering (render the next strip while the DMA for the last one
// is still running) is the natural next speed step once this works, but
// adds real complexity (the flush callback can no longer just block until
// the DMA finishes) -- deliberately left for later.
#define LV_BUF_LINES 80

static uint8_t draw_buf0[LV_W * LV_BUF_LINES * 2] __attribute__((aligned(64)));
static uint8_t draw_buf1[LV_W * LV_BUF_LINES * 2] __attribute__((aligned(64)));

// --- LVGL <-> hardware glue -------------------------------------------

// LVGL calls this to find out "how much time has passed" -- it has no
// notion of real time on its own. pico-sdk's to_ms_since_boot/get_absolute_time
// is the bare-metal equivalent of MicroPython's mp_hal_ticks_ms() (which
// modlvport.c's tick_cb used).
static uint32_t tick_cb(void) {
    return to_ms_since_boot(get_absolute_time());
}

// Called by LVGL whenever a rendered area needs to reach the physical
// screen. Identical in spirit to modlvport.c's flush_cb: hand the pixels to
// the PIO/DMA driver, return immeadately to leave time for other processes on core0
static void flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map) {
    nt35510_draw_buf_dma(area->x1, area->y1,
                         lv_area_get_width(area), lv_area_get_height(area),
                         (const uint16_t *)px_map);
}

// checks in on dma rbg writing status
// if true signals lvgl for flush vacancy
// may not be used - flaush_wait_cb main func for double buffering
static void check_flush_state(lv_display_t *disp) {
    if (!nt35510_draw_buf_dma_poll()) return;
    lv_display_flush_ready(disp);
}

// LVGL calls this *synchronously* from inside lv_timer_handler() whenever it
// needs to start flushing the other buffer before this one's DMA has been
// confirmed done (partial mode draws the screen in multiple buffer-sized
// strips per refresh, so this fires between strips, not just at idle).
// Without this, LVGL's own fallback is an unconditional `while(disp->flushing);`
// which can only be cleared by check_flush_state() above -- but that can't
// run while we're stuck inside this very call stack, so it deadlocks after
// exactly one strip. Spinning here on the real poll is safe: it's bounded by
// how long the DMA actually takes, and LVGL clears disp->flushing itself the
// moment this returns.
static void flush_wait_cb(lv_display_t *disp) {
    while (!nt35510_draw_buf_dma_poll()) {
        tight_loop_contents();
    }
}

// Sends kill interrupt to sys pwr switch
static void sys_power_off(lv_event_t *e) {
    lv_event_code_t code = lv_event_get_code(e);

    if (code == LV_EVENT_CLICKED) {
        // init system power kill pin, active low
        gpio_init( SYSPWROFF_PIN);
        gpio_set_dir( SYSPWROFF_PIN, GPIO_OUT);
        gpio_put(SYSPWROFF_PIN, 0);
    };
}

// Called by LVGL periodically to ask "is a finger down, and where". Same
// cst3240_read() the MicroPython build's touch_read_cb used.
static void touch_read_cb(lv_indev_t *indev, lv_indev_data_t *data) {
    (void)indev;
    int x, y;
    if (cst3240_read(&x, &y)) {
        data->point.x = x;
        data->point.y = y;
        data->state = LV_INDEV_STATE_PRESSED;
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}


static void backlight_init(void) {
    gpio_set_function(BACKLIGHT_PIN, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(BACKLIGHT_PIN);
    // 50 kHz, matching the PWM(Pin(20)); backlight.freq(50_000) used
    // throughout the Python/MicroPython testing this project -- picked
    // there to be well above audible/flicker range for the LED driver.
    // clk_sys is 125 MHz at the pico-sdk default boot clock (machine.freq()
    // was never called from C here) / (wrap+1) / (clkdiv) = PWM frequency;
    // wrap=1999, clkdiv=1.0 -> 125e6 / 2000 = 62.5 kHz, close enough.
    pwm_set_wrap(slice, 1999);
    pwm_set_clkdiv(slice, 1.0f);
    pwm_set_gpio_level(BACKLIGHT_PIN, 1999);  // full brightness
    pwm_set_enabled(slice, true);
}

// 0-100 % -> PWM level 0-1999. 0 % is clamped to 0.5 % (level 10) so the
// screen never goes fully dark (the old clamp assigned a shadowed local and
// had no effect: 0 % switched the backlight off).
static void backlight_set(uint8_t brightness) {
    if (brightness > 100) brightness = 100;
    uint16_t level = brightness ? (uint16_t)(brightness * 1999u / 100u) : 10u;
    pwm_set_gpio_level(BACKLIGHT_PIN, level);
}

// Brightness slider cb, 0-100%
static void backlight_slide_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    lv_obj_t *label = lv_event_get_user_data(e);
    uint8_t value = (uint8_t)lv_slider_get_value(slider);
    lv_label_set_text_fmt(label, "%d%%", value);
    backlight_set(value);
}

// --- Demo screen (same widgets as modlvport.c's lvport_demo) -----------

static void btn_event_cb(lv_event_t *e) {
    static int taps;
    lv_obj_t *label = lv_event_get_user_data(e);
    lv_label_set_text_fmt(label, "Tapped %d", ++taps);
    lis2dw12_data_t data;
    lis2dw12_get(&data);
    printf("x: %d, y: %d, z: %d \n", data.x, data.y, data.z);
    printf("INA226: bus-v: %F, shunt-v: %F\n",ina226_bus_voltage(),ina226_shunt_voltage());
    printf("rail voltages: sys rail: %f, bat rail: %f\n",read_rail_voltage(SYS_RAIL),read_rail_voltage(BAT_RAIL));
}

static void slider_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    lv_obj_t *label = lv_event_get_user_data(e);
    lv_label_set_text_fmt(label, "%d%%", (int)lv_slider_get_value(slider));
}

// Haptic label cb
static void buzz_slide_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    lv_obj_t *label = lv_event_get_user_data(e);
    lv_label_set_text_fmt(label, "%d", (int)lv_slider_get_value(slider));
}

// Haptic buzz cb
static void buzz_btn_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_user_data(e);
    drv2605l_raw((uint8_t)lv_slider_get_value(slider));
}

// Color sliders and swatch vars
static uint8_t s_red, s_green, s_blue;
static uint8_t sld_ids[3] = {0,1,2};
static lv_obj_t *s_swatch;

// Updates color swatch and ws2818 indicator led
static void color_slider_event_cb(lv_event_t *e) {
    lv_obj_t *slider = lv_event_get_target(e);
    uint8_t *channel = lv_event_get_user_data(e);
    uint8_t value = (uint8_t)lv_slider_get_value(slider);

    switch (*channel) {
        case 0: s_red   = value; break;
        case 1: s_green = value; break;
        case 2: s_blue  = value; break;
    }

    lv_obj_set_style_bg_color(s_swatch, lv_color_make(s_red, s_green, s_blue), 0);
    ws2818_set_color(s_red, s_green, s_blue);
}

// Color sliders for ws2818 led
// partitioned portion of demo screen
static void color_sliders(lv_obj_t *scr) {
    // this is making me itch to use structs
    uint8_t red   = 0;
    uint8_t green = 0;
    uint8_t blue  = 0;
    for (int i = 0; i < 3; i++) { // color sliders and their value labels
        uint16_t y = 420 + i * 40;

        lv_obj_t *slider = lv_slider_create(scr);
        lv_slider_set_range(slider, 0, 255);
        lv_obj_set_width(slider, 360);
        lv_obj_align(slider, LV_ALIGN_TOP_LEFT, 40, y);
        lv_obj_add_event_cb(slider, color_slider_event_cb, LV_EVENT_VALUE_CHANGED, &sld_ids[i]);

        lv_obj_t *val = lv_label_create(scr);
        lv_obj_set_style_text_color(val, lv_color_hex(0xE8ECF0), 0);
        lv_label_set_text(val, "0%"); // why tf am i using percents on non percent values?!
        lv_obj_align_to(val, slider, LV_ALIGN_OUT_RIGHT_MID, 20, 0);
        lv_obj_add_event_cb(slider, slider_event_cb, LV_EVENT_VALUE_CHANGED, val);
    }

    //Swatch
    s_swatch = lv_obj_create(scr);
    lv_obj_set_size(s_swatch, 80, 80);
    lv_obj_set_style_radius(s_swatch, 12, 0);   // rounded rect
    lv_obj_set_style_bg_color(s_swatch, lv_color_make(0, 0, 0), 0);
    lv_obj_align(s_swatch, LV_ALIGN_TOP_MID, 0, 300);  // wherever fits near the sliders
}

// pulls time data from rtc chip, sets text at bottom of ui -- this is an updating cb
static void clock_timer_cb(lv_timer_t * timer) {
    lv_obj_t *time_text = lv_timer_get_user_data(timer);
    rv3028_time_t t;
    if (rv3028_read_time(&t)) {
        lv_label_set_text_fmt(time_text, "Time: %04u-%02u-%02u %02u:%02u:%02u (weekday %u)\n",
            t.year, t.month, t.date, t.hour, t.minute, t.second, t.weekday);
    }
}

static lis2dw12_data_t max_accs;

// Updates accelerometer data text
static void accel_timer_cb(lv_timer_t *timer) {
    lv_obj_t *accel_text = lv_timer_get_user_data(timer);
    lis2dw12_data_t data;
    lis2dw12_get(&data);
    if (data.x > max_accs.x) max_accs.x = data.x;
    if (data.y > max_accs.y) max_accs.y = data.y;
    if (data.z > max_accs.z) max_accs.z = data.z;
    lv_label_set_text_fmt(accel_text, "x:%d y:%d z:%d \nmax: x:%d y:%d z:%d", data.x, data.y, data.z, max_accs.x, max_accs.y, max_accs.z);
}

static void vpower_timer_cb(lv_timer_t *power) {
    lv_obj_t *vpower_text = lv_timer_get_user_data(power);
    // V
    float bat = read_rail_voltage(BAT_RAIL);
    float sys = read_rail_voltage(SYS_RAIL);
    float sys_ina = ina226_bus_voltage();
    // mV
    float shunt = ina226_shunt_voltage();
    // mA
    float sys_cur = shunt / 0.04;
    // mW
    float sys_pow = sys_cur * sys_ina; // this should the higher of the two possible measurements: sys_ina + ~0.03 > sys
    sys_power_total += sys_pow / 3600; // 3600s in an hour
    lv_label_set_text_fmt(vpower_text, "Voltages: bat: %.2f, sys: %.2f, ina_sys: %.2f shunt: %.2f \nCurrent: sys: %.1f, Power: sys: %.1f, total: %.1f", bat, sys, sys_ina, shunt, sys_cur, sys_pow, sys_power_total);
}

static void build_file_list(lv_obj_t *lst);

// Viewer power sampling (INA226 running mean, see INA226.h).
static float viewer_power_mw(void *ctx) {
    (void)ctx;
    return ina226_power_mw();
}

#if RUN_POWER_BASELINE
// One step of the power breakdown: 400 ms settle (the INA226 AVG64 reading is
// a ~75 ms mean, fully refreshed well within that), then 10 readings 100 ms
// apart. CPU sleeps (WFE via sleep_ms) between readings unless `spin`.
typedef struct { float mw, mn, mx, v; } pw_res_t;
static void pw_wait_ms(uint32_t ms, bool spin) {
    if (spin) busy_wait_ms(ms);
    else sleep_ms(ms);
}
static pw_res_t pw_measure(bool spin) {
    pw_res_t r = { 0, 1e9f, 0, 0 };
    pw_wait_ms(400, spin);
    for (int i = 0; i < 10; i++) {
        pw_wait_ms(100, spin);
        float mw = ina226_power_mw();
        r.mw += mw;
        r.v += ina226_bus_voltage();
        if (mw < r.mn) r.mn = mw;
        if (mw > r.mx) r.mx = mw;
    }
    r.mw /= 10.0f;
    r.v /= 10.0f;
    return r;
}
static void pw_report(const char *name, pw_res_t r, float ref, float prev) {
    double mw = r.mw, v = r.v;
    printf("pwr %-46s %6.1f mW (%.1f-%.1f) %5.1f mA at %.3f V; vs prev %+6.1f, vs ref %+6.1f mW\n", name, mw,
           (double)r.mn, (double)r.mx, v > 0.1 ? mw / v : 0.0, v, mw - (double)prev, mw - (double)ref);
}

// Cumulative steps: each keeps the previous step's changes except the CPU
// spin. Ends by restoring everything and measuring the reference again
// (drift check). Uses the bit-banged panel path (LVGL not started yet).
static void power_baseline(void) {
    enum vreg_voltage vs = vreg_get_voltage();
    double vcore = (unsigned)vs <= 15u ? 0.55 + 0.05 * (unsigned)vs : 0.0;   // RP2350 VSEL 0..15 = 0.55..1.30 V
    printf("\npwr baseline: vreg VSEL %u (%.2f V core); clk_sys %lu, clk_peri %lu, clk_usb %lu, clk_adc %lu, "
           "clk_ref %lu, clk_hstx %lu Hz\n", (unsigned)vs, vcore, (unsigned long)clock_get_hz(clk_sys),
           (unsigned long)clock_get_hz(clk_peri), (unsigned long)clock_get_hz(clk_usb),
           (unsigned long)clock_get_hz(clk_adc), (unsigned long)clock_get_hz(clk_ref),
           (unsigned long)clock_get_hz(clk_hstx));
    ina226_set_config(INA226_CFG_AVG64);
    nt35510_fill(0xFFFF);
    pwm_set_gpio_level(BACKLIGHT_PIN, 1999);
    ws2818_set_color(0, 100, 100);
    pw_res_t r = pw_measure(false);
    float ref = r.mw, prev = r.mw;
    pw_report("1 ref: panel white, BL 100%, LED on, CPU WFE", r, ref, prev);
#define STEP(label, spin)                \
    do {                                 \
        r = pw_measure(spin);            \
        pw_report(label, r, ref, prev);  \
        prev = r.mw;                     \
    } while (0)
    nt35510_fill(0x0000);
    STEP("2 panel black", false);
    ws2818_set_color(0, 0, 0);
    STEP("3 LED off", false);
    STEP("4 CPU core0 busy spin (vs 3: CPU active cost)", true);
    pwm_set_gpio_level(BACKLIGHT_PIN, 1000);
    STEP("5 BL 50%", false);
    pwm_set_gpio_level(BACKLIGHT_PIN, 500);
    STEP("6 BL 25%", false);
    pwm_set_gpio_level(BACKLIGHT_PIN, 0);
    STEP("7 BL 0% (PWM level 0)", false);
    nt35510_cmd(0x2800);   // display off
    STEP("8 panel display off (0x2800)", false);
    nt35510_cmd(0x1000);   // sleep in
    sleep_ms(5);
    STEP("9 panel sleep in (0x1000)", false);
    // restore: sleep out needs >= 120 ms after sleep in (met) and 120 ms before further use
    nt35510_cmd(0x1100);
    sleep_ms(120);
    nt35510_cmd(0x2900);
    nt35510_fill(0xFFFF);
    pwm_set_gpio_level(BACKLIGHT_PIN, 1999);
    ws2818_set_color(0, 100, 100);
    STEP("10 restored (= step 1, drift check)", false);
#undef STEP
    printf("pwr baseline done (not measured separately: SD card idle, PSRAM standby, touch/accel/haptic, "
           "charger/regulator quiescent)\n");
}
#endif

// --- JPEG image viewer --------------------------------------------------

static lv_obj_t *demo_screen;    // set by build_demo_screen(); tap target to return to
static lv_obj_t *image_screen;   // lazily built on first viewed image
static lv_obj_t *image_obj;
static lv_image_dsc_t image_dsc;

static bool has_jpeg_ext(const char *name) {
    static const char *exts[] = {".jpg", ".jpeg", ".JPG", ".JPEG"};
    size_t len = strlen(name);
    for (unsigned i = 0; i < sizeof(exts) / sizeof(exts[0]); i++) {
        size_t elen = strlen(exts[i]);
        if (len >= elen && strcmp(name + len - elen, exts[i]) == 0) return true;
    }
    return false;
}

static void image_screen_tap_cb(lv_event_t *e) {
    if (lv_event_get_code(e) == LV_EVENT_CLICKED) {
        lv_screen_load(demo_screen);
    }
}

static void build_image_screen(void) {
    image_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(image_screen, lv_color_hex(0x000000), 0);
    lv_obj_set_style_pad_all(image_screen, 0, 0);
    lv_obj_add_flag(image_screen, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(image_screen, image_screen_tap_cb, LV_EVENT_CLICKED, NULL);

    image_obj = lv_image_create(image_screen);
    lv_obj_add_flag(image_obj, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(image_obj, image_screen_tap_cb, LV_EVENT_CLICKED, NULL);
}

// Reads a JPEG off the SD card at `path` into PSRAM, decodes it straight
// into a second PSRAM region as RGB565 (see JPEG_*_OFFSET above), wraps
// that buffer as an lv_image_dsc_t, and switches to the image screen to
// show it. Tap anywhere on the result to return to the file browser.
static void show_rgb565_image(const uint16_t *rgb, int w, int h) {
    image_dsc.header.magic = LV_IMAGE_HEADER_MAGIC;
    image_dsc.header.cf = LV_COLOR_FORMAT_RGB565;
    image_dsc.header.flags = 0;
    image_dsc.header.w = w;
    image_dsc.header.h = h;
    image_dsc.header.stride = w * 2;
    image_dsc.data_size = (uint32_t)w * (uint32_t)h * 2;
    image_dsc.data = (const uint8_t *)rgb;

    lv_image_set_src(image_obj, &image_dsc);
    lv_obj_center(image_obj);
    lv_screen_load(image_screen);
}

#if VIEWER_SCROLL
// Set by a tap in the file list (an LVGL event callback); the main loop runs
// the viewer once LVGL's last flush has finished, since the viewer drives the
// panel itself.
static char s_view_path[320];
static bool s_view_pending;

// Multi-file document for the viewer: the folder's JPEGs in reading order
// (row_info's natural sort; macOS "._" AppleDouble files skipped), as
// row_info indices, opened at the tapped one. The viewer takes at most
// JV_CHAIN_MAX files, so a longer folder gets a window around the tapped file,
// mostly ahead of it.
static uint16_t s_chain[FS_MAX_ENTRIES];
static int s_chain_n, s_chain_start;

static void build_chain(int tapped) {
    s_chain_n = 0;
    s_chain_start = -1;
    for (int i = 0; i < row_count; i++) {
        const char *n = ROW_NAME(i);
        if (row_info[i].is_dir || !has_jpeg_ext(n) || (n[0] == '.' && n[1] == '_')) continue;
        if (i == tapped) s_chain_start = s_chain_n;
        s_chain[s_chain_n++] = (uint16_t)i;
    }
    if (s_chain_start < 0) { // tapped a "._" file or similar: just that one
        s_chain[0] = (uint16_t)tapped;
        s_chain_n = 1;
        s_chain_start = 0;
    }
    if (s_chain_n > JV_CHAIN_MAX) {
        int lo = s_chain_start - JV_CHAIN_MAX / 4;
        if (lo > s_chain_n - JV_CHAIN_MAX) lo = s_chain_n - JV_CHAIN_MAX;
        if (lo < 0) lo = 0;
        memmove(s_chain, s_chain + lo, JV_CHAIN_MAX * sizeof s_chain[0]);
        s_chain_n = JV_CHAIN_MAX;
        s_chain_start -= lo;
    }
}

static bool chain_path(void *ctx, int i, char *buf, unsigned len) {
    (void)ctx;
    if (i < 0 || i >= s_chain_n) return false;
    const char *n = ROW_NAME(s_chain[i]);
    if (strcmp(cur_path, "/") == 0) snprintf(buf, len, "/%s", n);
    else snprintf(buf, len, "%s/%s", cur_path, n);
    return true;
}
#endif

#if VIEWER_SCROLL && RUN_CHAPTER_BENCH
// The chapter benchmark's document: CHAPTER_BENCH_DIR's JPEGs in the
// viewer's reading order (natcmp, "._" files skipped), first 64.
static char s_cb_names[64][96];
static int s_cb_n;

static bool cb_path(void *ctx, int i, char *buf, unsigned len) {
    (void)ctx;
    if (i < 0 || i >= s_cb_n) return false;
    snprintf(buf, len, "%s/%s", CHAPTER_BENCH_DIR, s_cb_names[i]);
    return true;
}

static void chapter_bench(FATFS *fs, uint32_t *stage, uint32_t stage_bytes) {
    FF_DIR dir;
    FILINFO fno;
    s_cb_n = 0;
    if (f_opendir(fs, &dir, CHAPTER_BENCH_DIR) != FR_OK) {
        printf("chapter bench: can't open %s\n", CHAPTER_BENCH_DIR);
        return;
    }
    while (s_cb_n < 64 && f_readdir(&dir, &fno) == FR_OK && fno.fname[0]) {
        const char *n = fno.fname;
        if ((fno.fattrib & AM_DIR) || !has_jpeg_ext(n) || (n[0] == '.' && n[1] == '_') ||
            strlen(n) >= sizeof s_cb_names[0])
            continue;
        int j = s_cb_n++;   // insertion sort
        while (j > 0 && natcmp(s_cb_names[j - 1], n) > 0) {
            memcpy(s_cb_names[j], s_cb_names[j - 1], sizeof s_cb_names[0]);
            j--;
        }
        snprintf(s_cb_names[j], sizeof s_cb_names[0], "%s", n);
    }
    f_closedir(&dir);
    if (!s_cb_n) {
        printf("chapter bench: no JPEGs in %s\n", CHAPTER_BENCH_DIR);
        return;
    }
    char first[160];
    cb_path(NULL, 0, first, sizeof first);
    ina226_init();
    ina226_set_config(INA226_CFG_AVG64);
    sleep_ms(100);
    printf("\nchapter bench: %s, %d files; legacy = previous scheduling (4 sessions, probes whenever a row's time "
           "is left, whole runs), new = deadline-aware (8 sessions, header look-ahead, yields between MCU rows); "
           "interleaved twice to expose drift\n", CHAPTER_BENCH_DIR, s_cb_n);
    static const struct { const char *tag; bool legacy; } runs[] = {
        { "legacy", true }, { "new", false }, { "legacy2", true }, { "new2", false },
    };
    for (unsigned i = 0; i < sizeof runs / sizeof runs[0]; i++) {
        jv_cfg_t vb = { 0 };
        vb.stage = stage;
        vb.stage_bytes = stage_bytes;
        vb.power = viewer_power_mw;
        vb.tag = runs[i].tag;
        vb.sched_legacy = runs[i].legacy;
        vb.script = 1;
        vb.chain_n = s_cb_n;
        vb.chain_start = 0;
        vb.chain_path = cb_path;
        jpeg_viewer_bench(fs, first, &vb);
    }
}
#endif

static void show_jpeg_whole(const char *path);

static void show_jpeg_viewer(const char *path) {
#if VIEWER_SCROLL
    snprintf(s_view_path, sizeof s_view_path, "%s", path);
    s_view_pending = true;
#else
    show_jpeg_whole(path);
#endif
}

static void show_jpeg_whole(const char *path) {
    if (!image_screen) build_image_screen();

    FIL jf;
    FRESULT jr = f_open(&fs, &jf, path, FA_READ);
    if (jr != FR_OK) {
        printf("show_jpeg_viewer: f_open(%s) failed, result=%d\n", path, jr);
        return;
    }
    UINT jsize = f_size(&jf);
    UINT jread = 0;
    uint64_t start = time_us_64();
    uint8_t *jbuf = (uint8_t *)(PSRAM_BASE + JPEG_SRC_OFFSET);
    jr = f_read(&jf, jbuf, jsize, &jread);

    uint64_t elapsed = time_us_64() - start;

    printf("SD read: %lu bytes, %llu us, %.2f MB/s\n",
        (unsigned long)jread,
        (unsigned long long)elapsed,
        (double)jread / elapsed);
    disk_read_print_count_hist();

    f_close(&jf);
    if (jr != FR_OK || jread != jsize) {
        printf("show_jpeg_viewer: read failed (result=%d, got %u/%u bytes)\n", jr, jread, jsize);
        return;
    }

    uint16_t *rgb = (uint16_t *)(PSRAM_BASE + JPEG_RGB_OFFSET);
    int w, h;
    if (!jpeg_decode_to_rgb565(jbuf, (int)jsize, rgb, LV_W, LV_H, &w, &h)) {
        printf("show_jpeg_viewer: decode failed\n");
        return;
    }

    show_rgb565_image(rgb, w, h);
}

static void path_asend() {
    printf("path_asend, current path: %s\n",cur_path);
    int i = (int)strlen(cur_path) - 1;
    // march backwards to the previous '/', truncating there. Never touch
    // index 0 -- if nothing is found above it, we're one level below root
    // (e.g. "/foo"), so collapse straight back to root instead.
    for (; i > 0; i--) {
        if (cur_path[i] == '/') {
            cur_path[i] = 0;
            printf("Pre diretory level path: %s\n",cur_path);
            return;
        }
    }
    cur_path[0] = '/';
    cur_path[1] = 0;
    printf("Pre diretory level path: %s\n",cur_path);
}

// file_row_cb user data for the rows that aren't folder entries
#define ROW_UP   ((uintptr_t)-1)   // "..": parent folder
#define ROW_PREV ((uintptr_t)-2)   // previous page of the list
#define ROW_NEXT ((uintptr_t)-3)   // next page

static void show_file_page(lv_obj_t *lst);

static void file_row_cb(lv_event_t *e) {
    // Recover selected file index 
    uintptr_t idx = (uintptr_t)lv_event_get_user_data(e);

    if (idx == ROW_UP) {
        path_asend();
        build_file_list(file_list);
    } else if (idx == ROW_PREV || idx == ROW_NEXT) {
        list_page += idx == ROW_NEXT ? 1 : -1;
        show_file_page(file_list);
    } else if (idx >= (uintptr_t)row_count) {
        return;
    } else if (row_info[idx].is_dir) {
        size_t len = strlen(cur_path);
        int n = snprintf(cur_path + len, sizeof cur_path - len, "%s%s", len > 1 ? "/" : "", ROW_NAME(idx));
        if (n < 0 || (size_t)n >= sizeof cur_path - len) {
            cur_path[len] = 0;
            printf("path too long, not entering %s\n", ROW_NAME(idx));
            return;
        }
        build_file_list(file_list);
    } else if (has_jpeg_ext(ROW_NAME(idx))) {
        char path[320];
        if (strcmp(cur_path, "/") == 0) {
            snprintf(path, sizeof(path), "/%s", ROW_NAME(idx));
        } else {
            snprintf(path, sizeof(path), "%s/%s", cur_path, ROW_NAME(idx));
        }
        printf("tapped file: %s, opening as jpeg viewer\n", path);
#if VIEWER_SCROLL
        build_chain((int)idx);
        printf("viewer document: file %d of %d in reading order\n", s_chain_start, s_chain_n);
#endif
        show_jpeg_viewer(path);
    } else {
        printf("tapped file: %s\n", ROW_NAME(idx));
    }
}

static int row_cmp(const void *pa, const void *pb) {
    const fs_row_t *a = pa, *b = pb;
    if (a->is_dir != b->is_dir) return a->is_dir ? -1 : 1;
    int c = natcmp(row_names + a->off, row_names + b->off);
    return c ? c : strcmp(row_names + a->off, row_names + b->off); // "1.jpg" / "01.jpg": fixed order
}

// Reads cur_path's entries into row_info / row_names and sorts them.
static void read_dir(void) {
    FILINFO fno; FF_DIR dir;
    row_count = 0;
    row_truncated = false;
    list_page = 0;
    if (!s_fs_mounted) {
        printf("file list: no filesystem mounted\n");
        return;
    }
    if (f_opendir(&fs, &dir, cur_path) != FR_OK) {
        printf("file list: can't open %s\n", cur_path);
        if (strcmp(cur_path, "/") == 0) return;
        strcpy(cur_path, "/");   // e.g. the folder was removed over USB
        if (f_opendir(&fs, &dir, cur_path) != FR_OK) return;
    }
    size_t used = 0;
    while (f_readdir(&dir, &fno) == FR_OK && fno.fname[0]) {
        size_t len = strlen(fno.fname) + 1;
        if (row_count == FS_MAX_ENTRIES || used + len > sizeof row_names) {
            row_truncated = true;
            break;
        }
        memcpy(row_names + used, fno.fname, len);
        row_info[row_count].off = (uint16_t)used;
        row_info[row_count].is_dir = fno.fattrib & AM_DIR;
        row_count++;
        used += len;
    }
    f_closedir(&dir);
    qsort(row_info, (size_t)row_count, sizeof row_info[0], row_cmp);
}

static void add_row(lv_obj_t *lst, const char *icon, const char *text, uintptr_t id) {
    lv_obj_t *btn = lv_list_add_button(lst, icon, text);
    lv_obj_add_event_cb(btn, file_row_cb, LV_EVENT_CLICKED, (void *)id);
}

// Fills the LVGL list with page list_page of row_info.
static void show_file_page(lv_obj_t *lst) {
    lv_obj_clean(lst);
    int pages = row_count > 0 ? (row_count + FS_PAGE_ROWS - 1) / FS_PAGE_ROWS : 1;
    if (list_page >= pages) list_page = pages - 1;
    if (list_page < 0) list_page = 0;
    int first = list_page * FS_PAGE_ROWS;
    int last = first + FS_PAGE_ROWS < row_count ? first + FS_PAGE_ROWS : row_count;

    char title[300];
    if (pages > 1 || row_truncated)
        snprintf(title, sizeof(title), "Fs: %s (%d-%d of %d%s)", cur_path, row_count ? first + 1 : 0, last, row_count,
                 row_truncated ? "+" : "");
    else
        snprintf(title, sizeof(title), "Fs: %s", cur_path);
    lv_list_add_text(lst, title);

    if (cur_path[1] != '\0') add_row(lst, LV_SYMBOL_DIRECTORY, "...", ROW_UP);  // not at "/"
    if (list_page > 0) add_row(lst, LV_SYMBOL_UP, "Previous page", ROW_PREV);
    for (int i = first; i < last; i++)
        add_row(lst, row_info[i].is_dir ? LV_SYMBOL_DIRECTORY : LV_SYMBOL_FILE, ROW_NAME(i), (uintptr_t)i);
    if (last < row_count) add_row(lst, LV_SYMBOL_DOWN, "Next page", ROW_NEXT);
    if (row_truncated && last == row_count) lv_list_add_text(lst, "Folder too large: rest not listed");
    lv_obj_scroll_to_y(lst, 0, LV_ANIM_OFF);

    struct mallinfo mi = mallinfo();
    printf("file list %s: %d entries%s, page %d of %d, heap in use %d KB\n", cur_path, row_count,
           row_truncated ? " (truncated)" : "", list_page + 1, pages, mi.uordblks / 1024);
}

// File view: Pull fatfs data over sdio from attached sd card
static void build_file_list(lv_obj_t *lst) {
    read_dir();
    show_file_page(lst);
}


// ── SD card as a USB drive (usb_drive.c) ──────────────────────────────
// The card belongs to either the device or the computer (see usb_drive.h).
// Tapping "USB drive" hands it to the computer: FatFs is unmounted, a screen
// replaces the browser, and the computer sees a removable disk. Ejecting it
// on the computer (or unplugging) brings it back: remount, browser rebuilt.
// USB_DRIVE_AUTO_SHARE 1 shares it as soon as a computer connects instead --
// off by default because the board is usually plugged in for its serial log,
// which would take the card away from the viewer at every boot.
#define USB_DRIVE_AUTO_SHARE 0
#define USB_GONE_MS 1500   // host unconfigured this long while shared = unplugged (not a bus reset)

static lv_obj_t *usb_screen, *usb_status, *usb_btn_label;
static usb_drive_stats_t s_usb_shown;

static void usb_status_show(bool force) {
    usb_drive_stats_t st;
    usb_drive_get_stats(&st);
    if (!force && !memcmp(&st, &s_usb_shown, sizeof st)) return;   // no redraw while nothing changed
    s_usb_shown = st;
    lv_label_set_text_fmt(usb_status,
                          "The SD card is shared with the computer.\n\n"
                          "Read %lu.%lu MB, written %lu.%lu MB%s\n\n"
                          "Eject the drive on the computer to use the card here again.",
                          (unsigned long)(st.read_bytes >> 20), (unsigned long)((st.read_bytes & 0xFFFFF) * 10 >> 20),
                          (unsigned long)(st.written_bytes >> 20),
                          (unsigned long)((st.written_bytes & 0xFFFFF) * 10 >> 20),
                          st.read_errors || st.write_errors ? " (SD errors!)" : "");
}

static void usb_status_timer_cb(lv_timer_t *t) {
    (void)t;
    if (usb_drive_shared()) usb_status_show(false);
}

static void usb_share_stop(const char *why);

static void usb_stop_btn_cb(lv_event_t *e) {
    (void)e;
    usb_share_stop("stopped on the device");
}

static void build_usb_screen(void) {
    usb_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(usb_screen, lv_color_hex(0x101418), 0);

    lv_obj_t *title = lv_label_create(usb_screen);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(0xE8ECF0), 0);
    lv_label_set_text(title, LV_SYMBOL_USB " USB drive");
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 60);

    usb_status = lv_label_create(usb_screen);
    lv_obj_set_style_text_font(usb_status, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(usb_status, lv_color_hex(0xE8ECF0), 0);
    lv_obj_set_width(usb_status, 420);
    lv_label_set_long_mode(usb_status, LV_LABEL_LONG_WRAP);
    lv_obj_align(usb_status, LV_ALIGN_TOP_MID, 0, 140);

    lv_obj_t *btn = lv_button_create(usb_screen);
    lv_obj_set_size(btn, 300, 80);
    lv_obj_align(btn, LV_ALIGN_BOTTOM_MID, 0, -120);
    lv_obj_t *lbl = lv_label_create(btn);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_24, 0);
    lv_label_set_text(lbl, "Stop sharing");
    lv_obj_center(lbl);
    lv_obj_add_event_cb(btn, usb_stop_btn_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *note = lv_label_create(usb_screen);
    lv_obj_set_style_text_color(note, lv_color_hex(0xA0A8B0), 0);
    lv_obj_set_width(note, 420);
    lv_label_set_long_mode(note, LV_LABEL_LONG_WRAP);
    lv_label_set_text(note, "Only after ejecting: stopping while the computer still has the drive open can lose "
                            "what it was writing.");
    lv_obj_align(note, LV_ALIGN_BOTTOM_MID, 0, -50);

    lv_timer_create(usb_status_timer_cb, 1000, NULL);
}

static void usb_share_start(void) {
    if (usb_drive_shared()) return;
    if (!usb_drive_host_connected()) {
        printf("usb drive: no computer connected\n");
        if (usb_btn_label) lv_label_set_text(usb_btn_label, "No computer");
        return;
    }
    if (sdio_sdcard_sector_count() == 0) {   // the card never came up
        printf("usb drive: no SD card\n");
        if (usb_btn_label) lv_label_set_text(usb_btn_label, "No SD card");
        return;
    }
    f_umount(&fs);   // nothing is open at the browser; the device stays off the card from here
    s_fs_mounted = false;
    usb_drive_share(true);
    if (!usb_screen) build_usb_screen();
    usb_status_show(true);
    lv_screen_load(usb_screen);
    if (usb_btn_label) lv_label_set_text(usb_btn_label, LV_SYMBOL_USB " USB drive");
    printf("usb drive: SD card shared with the computer (%lu sectors)\n", (unsigned long)sdio_sdcard_sector_count());
}

static void usb_share_stop(const char *why) {
    if (!usb_drive_shared()) return;
    usb_drive_share(false);   // from here the MSC callbacks report "no medium" and leave the card alone
    usb_drive_stats_t st;
    usb_drive_get_stats(&st);
    FRESULT r = f_mount(&fs);
    s_fs_mounted = r == FR_OK;
    printf("usb drive: card back on the device (%s): %lu KB read, %lu KB written, %lu read / %lu write errors; "
           "remount %d\n",
           why, (unsigned long)(st.read_bytes >> 10), (unsigned long)(st.written_bytes >> 10),
           (unsigned long)st.read_errors, (unsigned long)st.write_errors, (int)r);
    lv_screen_load(demo_screen);
    build_file_list(file_list);   // the computer may have changed the folder
}

static void usb_btn_cb(lv_event_t *e) {
    (void)e;
    usb_share_start();
}

// Main loop: gives the card back when the computer ejects it or goes away.
static void usb_drive_poll(void) {
#if USB_DRIVE_AUTO_SHARE
    static bool was_connected;
#endif
    static uint32_t gone_since;
    bool conn = usb_drive_host_connected();
    uint32_t now = to_ms_since_boot(get_absolute_time());
    if (usb_drive_shared()) {
        if (usb_drive_ejected()) {
            usb_share_stop("ejected by the computer");
        } else if (conn) {
            gone_since = 0;
        } else if (!gone_since) {
            gone_since = now | 1;
        } else if (now - gone_since >= USB_GONE_MS) {
            gone_since = 0;
            usb_share_stop("USB disconnected");
        }
    }
#if USB_DRIVE_AUTO_SHARE
    else if (conn && !was_connected && lv_screen_active() == demo_screen) {
        usb_share_start();
    }
    was_connected = conn;
#endif
}

static void build_demo_screen(void) {
    lv_obj_t *scr = lv_screen_active();
    demo_screen = scr;   // tap target for the image viewer's "back" handler
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x101418), 0);

    // A name. ex: hi my name is, Floccinaucinihilipilification
    lv_obj_t *title = lv_label_create(scr);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(0xE8ECF0), 0);
    lv_label_set_text(title, "Reader2xx7 (bare metal)");
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 30);

    // Test button, tap and tap some more
    lv_obj_t *btn = lv_button_create(scr);
    lv_obj_set_size(btn, 260, 90);
    lv_obj_align(btn, LV_ALIGN_TOP_MID, 0, 80);
    lv_obj_t *btn_label = lv_label_create(btn);
    lv_obj_set_style_text_font(btn_label, &lv_font_montserrat_24, 0);
    lv_label_set_text(btn_label, "Tap me");
    lv_obj_center(btn_label);
    
    // Displays current number of button taps - just the one button
    lv_obj_t *count = lv_label_create(scr);
    lv_obj_set_style_text_font(count, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(count, lv_color_hex(0xE8ECF0), 0);
    lv_label_set_text(count, "Tapped 0");
    lv_obj_align(count, LV_ALIGN_TOP_MID, 0, 200);
    lv_obj_add_event_cb(btn, btn_event_cb, LV_EVENT_CLICKED, count);

    // Color indicator sliders - control the rainbow!
    color_sliders(scr);

    // Test switch, no functionality
    lv_obj_t *sw = lv_switch_create(scr);
    lv_obj_align(sw, LV_ALIGN_TOP_MID, 0, 540);

    // Hands the SD card to a connected computer as a USB drive
    lv_obj_t *usb_btn = lv_button_create(scr);
    lv_obj_set_size(usb_btn, 170, 60);
    lv_obj_align(usb_btn, LV_ALIGN_TOP_LEFT, 20, 525);
    usb_btn_label = lv_label_create(usb_btn);
    lv_label_set_text(usb_btn_label, LV_SYMBOL_USB " USB drive");
    lv_obj_center(usb_btn_label);
    lv_obj_add_event_cb(usb_btn, usb_btn_cb, LV_EVENT_CLICKED, NULL);
    
    // Test list, no functionality
    lv_obj_t *lst = lv_list_create(scr);
    file_list = lst;
    lv_obj_set_align(lst, LV_ALIGN_BOTTOM_MID);
    lv_obj_set_size(lst, 400, 200);
    lv_obj_set_style_bg_color(lst, lv_color_hex(0x202020), 0);
    // list title
    lv_obj_t *list_title = lv_list_add_text(lst, "List Items:"); // justing going to be lazzy and will rebuild every fs update
    build_file_list(lst);
    // // list items -- ignored:
    // lv_list_add_button(lst, LV_SYMBOL_FILE, "New");
    // lv_list_add_button(lst, LV_SYMBOL_EDIT, "Edit");
    // lv_list_add_button(lst, LV_SYMBOL_BATTERY_1, "Battery");
    // lv_list_add_button(lst, LV_SYMBOL_BLUETOOTH, "Bluetooth");

    // test drop down, no functionality
    lv_obj_t *thing2 = lv_dropdown_create(scr);
    lv_obj_align(thing2,LV_ALIGN_TOP_LEFT, 10, 40);
    lv_obj_set_x(thing2, 20);
    lv_obj_set_width(thing2, 80);
    lv_dropdown_set_dir(thing2, LV_DIR_RIGHT);
    lv_dropdown_add_option(thing2,"thing1\nthing2\nthing3\nthing4",0);

    // It's a power button, click and you ded - wel temporaly
    lv_obj_t *powerbtn = lv_btn_create(scr);
    lv_obj_set_align(powerbtn, LV_ALIGN_TOP_RIGHT);
    lv_obj_set_size(powerbtn, 60, 60);
    lv_obj_set_style_radius(powerbtn, 25, 0);
    lv_obj_t *pwrlabel = lv_label_create(powerbtn);
    lv_obj_set_align(pwrlabel, LV_ALIGN_CENTER);
    lv_label_set_text(pwrlabel, LV_SYMBOL_POWER);
    lv_obj_add_event_cb(powerbtn, *sys_power_off, LV_EVENT_CLICKED, NULL);

    // Create a clock that updates every 1000 ms (1 second)
    lv_obj_t *time_text = lv_label_create(scr);
    lv_obj_set_style_text_font(time_text, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(time_text, lv_color_hex(0xE8ECF0), 0);
    lv_label_set_text(time_text, "'time goes here'");
    lv_obj_align(time_text, LV_ALIGN_BOTTOM_LEFT, 0, 190);

    lv_timer_t *timer = lv_timer_create(clock_timer_cb, 1000, time_text);

    // accelerometer readouts
    lv_obj_t *accel_text = lv_label_create(scr);
    lv_obj_set_style_text_font(accel_text, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(accel_text, lv_color_hex(0xE8ECF0), 0);
    lv_label_set_text(accel_text, "accel: ...");
    lv_obj_align(accel_text, LV_ALIGN_BOTTOM_LEFT, 0, 220);

    lv_timer_create(accel_timer_cb, 100, accel_text);  // e.g. 10Hz, faster than the 1Hz clock

    // Power and voltage readouts - copying functionality of the accelerometer
    lv_obj_t *vpower_text = lv_label_create(scr);
    lv_obj_set_style_text_font(vpower_text, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(vpower_text, lv_color_hex(0xE8ECF0), 0);
    lv_label_set_text(vpower_text, "voltage and power: ...");
    lv_obj_align(vpower_text, LV_ALIGN_BOTTOM_LEFT, 0, 270);

    lv_timer_create(vpower_timer_cb, 1000, vpower_text);  // e.g. 1Hz also tracks total session consumption

    // Backlight brightness slider, right under the power/voltage printout
    lv_obj_t *backlight_slide = lv_slider_create(scr);
    lv_slider_set_range(backlight_slide, 0, 100);
    lv_slider_set_value(backlight_slide, 100, LV_ANIM_OFF);
    lv_obj_set_width(backlight_slide, 400);
    lv_obj_align_to(backlight_slide, vpower_text, LV_ALIGN_OUT_BOTTOM_LEFT, 30, 10);

    lv_obj_t *backlight_label = lv_label_create(scr);
    lv_obj_set_style_text_color(backlight_label, lv_color_hex(0xE8ECF0), 0);
    lv_label_set_text(backlight_label, "100%");
    lv_obj_align_to(backlight_label, backlight_slide, LV_ALIGN_OUT_BOTTOM_MID, 0, 20);

    lv_obj_add_event_cb(backlight_slide, backlight_slide_cb, LV_EVENT_VALUE_CHANGED, backlight_label);

    // Haptic tone picker slider and label for tone number
    lv_obj_t *buzz_slide = lv_slider_create(scr);
    lv_slider_set_range(buzz_slide, 1, 123);
    lv_obj_set_width(buzz_slide, 340);
    lv_obj_align(buzz_slide, LV_ALIGN_BOTTOM_LEFT, 20, 90); 
    lv_obj_t *buzzbtn = lv_btn_create(scr);
    lv_obj_set_size(buzzbtn, 100, 30);
    lv_obj_align_to(buzzbtn,buzz_slide, LV_ALIGN_RIGHT_MID, 100, 0);
    lv_obj_t *buzzlabel = lv_label_create(buzzbtn);
    lv_obj_center(buzzlabel);
    lv_obj_set_style_text_font(buzzlabel, &lv_font_montserrat_24, 0);
    lv_label_set_text(buzzlabel,"0");
    lv_obj_add_event_cb(buzz_slide, buzz_slide_cb, LV_EVENT_VALUE_CHANGED, buzzlabel);
    lv_obj_add_event_cb(buzzbtn, buzz_btn_cb, LV_EVENT_CLICKED, buzz_slide);

}

#if RUN_JPEG_PROFILE
static void profile_jpeg_file(const char *path) {
    FIL f;
    if (f_open(&fs, &f, path, FA_READ) != FR_OK) {
        printf("jprof: can't open %s, skipped\n", path);
        return;
    }
    UINT size = (UINT)f_size(&f), got = 0;
    uint8_t *src = (uint8_t *)(PSRAM_BASE + JPEG_SRC_OFFSET);
    FRESULT r = (size <= JPEG_RGB_OFFSET - JPEG_SRC_OFFSET) ? f_read(&f, src, size, &got) : FR_INVALID_PARAMETER;
    f_close(&f);
    if (r != FR_OK || got != size) {
        printf("jprof: read of %s failed (result=%d, %u/%u bytes)\n", path, r, got, size);
        return;
    }
    jpeg_profile_run(path, src, (int)size, (uint16_t *)(PSRAM_BASE + JPEG_RGB_OFFSET), LV_W, LV_H);
}
#endif

// psram_boot()'s status indicator: red on the RGB LED (flashed after a failed
// boot, blinking in the SRAM-only diagnostic mode).
static void psram_alarm(bool on) {
    ws2818_set_color(on ? 200 : 0, 0, 0);
}

int main(void) {
    stdio_init_all();

    // A short pause so there's a chance of a host terminal already being
    // attached by the time the first printf runs -- with no REPL to
    // reconnect to later, there's no second chance to catch early output
    // the way re-running a script could in the MicroPython build.
    sleep_ms(1500);
    printf("rpr480 bare-metal: boot\n");
    const char* build_time = __DATE__ " " __TIME__;
    printf("%s\n",build_time);
    printf("start up system clock: %dmhz\n",clock_get_hz(clk_sys)/1000000);

    // Final system clock first, before PSRAM bring-up: PSRAM.c derives the
    // QMI M1 timing for the PSRAM from clk_sys (same order as MicroPython's
    // rp2 port: set_sys_clock_khz(), then psram_init()).
    set_sys_clock_khz(258000, true);
    printf("overclocked, system clock now: %dmhz\n", clock_get_hz(clk_sys)/1000000);

    // individual addressable rgb indicator led, controlled over pio on gpio 44
    // not core to system function
    if (ws2818_init()) {
        printf("ws2818_init done\nsetting color...\n");
        ws2818_set_color(0,100,100);
        printf("color set to green-blue\n");
    } else {
        printf("ws2818_init failed\n");
    }

    // External memory: APS6404 PSRAM on the QSPI bus shared with flash, CS1 on
    // GPIO47. After the clock switch above (its QMI timing derives from
    // clk_sys) and before anything else touches the QMI or PSRAM. psram_boot()
    // arms the watchdog around bring-up, keeps a cross-reset record in the
    // watchdog scratch registers, verifies an uncached readback, retries up
    // to PSRAM_MAX_FAILED_BOOTS failed boots and then stops in an SRAM-only
    // diagnostic mode (see PSRAM.c / PSRAM.h). Returns only once PSRAM is usable.
    psram_boot(PSRAMSC_PIN, psram_alarm);
#if PSRAM_REBOOT_TEST
    psram_diag_reboot_test(PSRAM_REBOOT_TEST);
#endif

    // Start 16bit parallel communication with display panel
    // DMA and PIO protocalls initialized for zero cpu overhead bit banging
    // backlight only turned on later, this is in part to avoid showing gram noise
    // overclock now happens above, before PSRAM bring-up -- see the
    // set_sys_clock_khz() call near the top of main() for why.
    nt35510_init();
    printf("nt35510_init done, system clock now: %dmhz\n", clock_get_hz(clk_sys) / 1000000);

    // Touch panel, first device on I2C1 - sets clock to 400khz, on gpio30-31
    // device adress: 0x5A, LVGL handlers pull state regularly to parse gestures, no additional parsers needed
    cst3240_init();
    printf("cst3240_init done\n");

    // Accelerometer, I2C1 - same a touch panel, addr = 0x18
    // returns x,y,z accelerations in type lis2dw12_data_t. 1g ~ 2^12
    // Has temperature reading too. not part of lis2dw12_data_t yet
    lis2dw12_init();
    printf("lis2dw12_init done\n");
    sleep_ms(50);
    lis2dw12_data_t data;
    lis2dw12_get(&data);
    max_accs = data;
    printf("x: %d, y: %d, z: %d \n", data.x, data.y, data.z);

    // PWM en to led driver for backlight, gpio20
    // set to full brightness at the moment
    backlight_init();

#if RUN_PANEL_TIMING_CHECK
    psram_feed_wr_check((uint32_t *)draw_buf0, sizeof draw_buf0);   // LVGL not started: draw_buf0 is free
#endif

    // Test for both the pio sdio protocall and fatfs mounting of said sdio attached drive
    // Presently very bare-bones: no physical card detection gpio 21, ..., and uhh other things too.
    // With the connecting of the card, it will be mounted then opened to the base dir and the contents will be printed out -- man someone cant think of a more inteligent way of stating that
    if (sdio_sdcard_init()) {
        printf("SDIO: card ready, %lu sectors\n", (unsigned long)sdio_sdcard_sector_count());

        // Creating/Mounting file system
        printf("Mounting sd card:\n");
        FRESULT result = f_mount(&fs);
        s_fs_mounted = result == FR_OK;
        printf("Mount result: %d - %d\n",result,result==FR_OK);
        printf("FatFs cluster size: %u sectors (%lu bytes)\n",
               (unsigned)fs.csize, (unsigned long)fs.csize * 512UL);
        FILINFO fno; FF_DIR dir;
        printf("Opening dir\n");
        f_opendir(&fs, &dir, "/");
        printf("Printing dir contents:\n");
        // printing all contents 
        while (true) {
            result = f_readdir(&dir, &fno);
            if (result != FR_OK || fno.fname[0] == 0) break;
            printf("  %s\n", fno.fname);
        }
        printf("Closing link to dir\n");
        f_closedir(&dir);

        // Temporary diagnostic, same pattern as the retired JPEG profiling
        // block: CMD17-vs-CMD18 multiblock benchmark + a histogram of how
        // many sectors FatFs's own disk_read() calls actually ask for, now
        // that every read goes through diskio.c's SRAM staging buffer (see
        // that file for why). Pick a sector range well past the start of
        // the card so this scratch read doesn't matter if it's ever wrong.
#if RUN_BOOT_BENCHMARKS
        report_sram();
        sdio_sdcard_benchmark_multiblock(100000);
        benchmark_sram_to_psram_copy();
        benchmark_fatfs_read_per_stage("/Leviathen_demo.jpg");
#endif
#if RUN_JPEG_PROFILE
        profile_jpeg_file("/Leviathen_demo.jpg");
        profile_jpeg_file("/testimage2-rpr.jpeg");
        profile_jpeg_file("/IMG_6754 Medium.jpeg");
#endif
#if RUN_JPEG_STREAM_BENCH
        jpeg_stream_bench(&fs, "/Leviathen_demo.jpg");
        jpeg_stream_bench(&fs, "/testimage2-rpr.jpeg");
        jpeg_stream_bench(&fs, "/IMG_6754 Medium.jpeg");
        jpeg_stream_bench(&fs, "/bigcat Small.jpeg");
#endif
#if RUN_PSRAM_FEED_BENCH
        psram_feed_bench(&fs, "/Leviathen_demo.jpg", (uint32_t *)draw_buf0, sizeof draw_buf0);
#endif
#if RUN_JPEG_VIEWER_BENCH
        {
            // Same 23 s script per run, INA226 power sampled every 100 ms:
            //  prev     = the previous implementation: direct DMA + SD pause, legacy 110 MHz bus program
            //  new      = stream 8K from draw_buf1 (idle LVGL buffer), no SD pause, spec bus program
            //  fallback = direct DMA + SD pause, spec bus program
            // prev and new run twice, interleaved, to expose drift (temperature, battery).
            ina226_init();
            ina226_set_config(INA226_CFG_AVG64);
            sleep_ms(100);
            printf("\njview compare: prev = direct DMA + SD pause, legacy bus timing; new = XIP stream 8K, no SD "
                   "pause, spec bus timing; fallback = direct DMA + SD pause, spec bus timing\n");
            static const struct { const char *tag; int disp; int bus; } runs[] = {
                { "prev", JV_DISP_DIRECT, NT35510_BUS_LEGACY },
                { "new", JV_DISP_STREAM, NT35510_BUS_SPEC },
                { "prev2", JV_DISP_DIRECT, NT35510_BUS_LEGACY },
                { "new2", JV_DISP_STREAM, NT35510_BUS_SPEC },
                { "fallback", JV_DISP_DIRECT, NT35510_BUS_SPEC },
            };
            for (unsigned i = 0; i < sizeof runs / sizeof runs[0]; i++) {
                jv_cfg_t vb = { 0 };
                vb.disp = (jv_disp_t)runs[i].disp;
                vb.stage = (uint32_t *)draw_buf1;
                vb.stage_bytes = sizeof draw_buf1;
                vb.power = viewer_power_mw;
                vb.tag = runs[i].tag;
                nt35510_set_bus_timing(runs[i].bus);
                jpeg_viewer_bench(&fs, "/Leviathen_demo.jpg", &vb);
            }
            nt35510_set_bus_timing(NT35510_BUS_SPEC);
        }
#endif
#if VIEWER_SCROLL && RUN_CHAPTER_BENCH
        chapter_bench(&fs, (uint32_t *)draw_buf1, sizeof draw_buf1);
#endif
        disk_read_print_count_hist();
    } else {
        printf("SDIO: init failed\n");
        ws2818_set_color(100,100,0); sleep_ms(200); // sdio problem - amber
    }

    // Haptic driver, I2C0 - gpio28-29, address is 0x5A(same as touch but this is a different bus so it's fine)
    // idk what else to say, it's all just feels dude
    drv2605l_init();
    printf("drv2605l_init done\n");
    // haptic_buzz(); // this is commented out right now because later the lvgl ui will have a section for testing this


    // First real test of the new driver, deliberately standalone: print
    // once and move on, before anything display/LVGL-related runs. Same
    // "verify in isolation before wiring it into the UI" approach used for
    // every driver so far -- if this printf never shows the right time
    // (or shows nothing), the problem is in RV3028.c/the I2C0 wiring, not
    // tangled up with display or LVGL behavior.
    //
    // rv3028_init() has to run before any other rv3028_* call -- it's what
    // actually configures I2C0 (clock, GPIO28/29 function select, pull-ups).
    // Forgetting it (as I did, first time through) means rv3028_read_time()
    // calls i2c_write_blocking/i2c_read_blocking against an unconfigured
    // peripheral; those are blocking calls that poll hardware status bits
    // waiting for a state that can't happen, so execution just stops dead
    // with no further output -- exactly "hangs right after cst3240_init
    // done" and nothing printed from the RTC path at all.
    rv3028_init();
    rv3028_time_t t;
    if (rv3028_read_time(&t)) {
        printf("RTC: %04u-%02u-%02u %02u:%02u:%02u (weekday %u)\n",
               t.year, t.month, t.date, t.hour, t.minute, t.second, t.weekday);
    } else {
        printf("RTC: read failed -- check I2C0 wiring (GPIO28 SDA/29 SCL) and address 0x52\n");
    }

    // System current sensor - I2C0 gpio28-29, device address = 0x40
    // placed between battery control chip and sys pwr switch. read voltage may be above true by ~0.1-0.2v
    ina226_init();
    ina226_set_config(INA226_CFG_AVG64);   // ~75 ms running mean (UI readout and viewer power profile)
    printf("INA226: bus-v: %F, shunt-v: %F\n",ina226_bus_voltage(),ina226_shunt_voltage());
#if RUN_POWER_BASELINE
    power_baseline();
#endif

    // ADC measurement of:
    // system voltage - after shunt resistor
    // or battery voltage - before ti management chip.
    rail_adc_init();
    printf("rail voltages: sys rail: %f, bat rail: %f\n",read_rail_voltage(SYS_RAIL),read_rail_voltage(BAT_RAIL));

    printf("system clock: %d\n",clock_get_hz(clk_sys));

    // lvgl system -- it does things, idk
    lv_init();
    lv_tick_set_cb(tick_cb);

    lv_display_t *disp = lv_display_create(LV_W, LV_H);
    lv_display_set_color_format(disp, LV_COLOR_FORMAT_RGB565);
    lv_display_set_buffers(disp, draw_buf0, draw_buf1, sizeof(draw_buf0),
                           LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(disp, flush_cb);
    lv_display_set_flush_wait_cb(disp, flush_wait_cb);

    lv_indev_t *indev = lv_indev_create();
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(indev, touch_read_cb);

    printf("lv_init + display + indev done\n");
    build_demo_screen();
    printf("demo screen built, entering main loop\n");
    ws2818_set_color(0,100,0); // system inits done - green

    // The superloop: no RTOS, no interrupts driving LVGL -- just ask it
    // "anything to do?" on a steady cadence, forever. lv_timer_handler()
    // returns how long (ms) until it next needs attention; sleeping that
    // long instead of a fixed delay is the standard LVGL integration
    // pattern (avoids busy-waiting when nothing's animating).
    while (true) {
        uint32_t next_ms = lv_timer_handler();
        check_flush_state(disp);
        usb_drive_poll();
#if VIEWER_SCROLL
        if (s_view_pending) {
            s_view_pending = false;
            while (nt35510_draw_buf_dma_busy()) check_flush_state(disp); // LVGL's last strip
            jv_cfg_t vcfg = { 0 };
            vcfg.verbose = true;
            vcfg.stage = (uint32_t *)draw_buf1;   // LVGL is idle while the viewer runs (last strip flushed above)
            vcfg.stage_bytes = sizeof draw_buf1;
            vcfg.power = viewer_power_mw;
            vcfg.chain_n = s_chain_n;          // consecutive files scroll as one document
            vcfg.chain_start = s_chain_start;
            vcfg.chain_path = chain_path;
            int vr = jpeg_viewer_run(&fs, s_view_path, &vcfg);
            printf("jpeg viewer %s: exit %d\n", s_view_path, vr);
            if (vr == JV_E_UNSUPPORTED) show_jpeg_whole(s_view_path);
            lv_obj_invalidate(lv_screen_active()); // the viewer drew over everything
            continue;
        }
#endif
        sleep_ms(next_ms ? next_ms : 5);
    }
}
