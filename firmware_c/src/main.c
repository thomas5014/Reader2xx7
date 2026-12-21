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
#include <math.h>

#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "hardware/watchdog.h"
#include "hardware/dma.h"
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
#include "ff.h"
#include "diskio.h"

#define PSRAMSC_PIN 47

// Scratch layout in PSRAM for the JPEG viewer: compressed source bytes read
// straight off the SD card at PSRAM_BASE, decoded RGB565 pixels starting
// 1MB in. Any realistic e-reader page JPEG is well under 1MB compressed,
// and a full LV_W x LV_H RGB565 frame is well under that too (480*800*2 =
// ~750KB) -- generous headroom on both sides of a hard split, no overlap.
#define JPEG_SRC_OFFSET 0
#define JPEG_RGB_OFFSET (1024 * 1024)

// cumiliative system power in  mili watt hours
static float sys_power_total = 0;

// File system objects and save states
static char cur_path[256] = "/";
static struct { char name[FF_LFN_BUF + 1]; bool is_dir; } row_info[64]; // max dir size of 46 *could cause issues later with the hundreds dirs
static lv_obj_t *file_list;   // so the click callback can get back to the list widget

static FATFS fs;

// Set to 1 to run the boot-time SDIO/copy/FatFs benchmarks below. Off by
// default: compiling them out also tests whether their presence shifted
// JPEGDEC's flash layout enough to change its XIP-cache behaviour.
#define RUN_BOOT_BENCHMARKS 0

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

// 0 to 1999
static void backlight_set(uint8_t brightness) {
    if (!brightness) { // don't want to get lost in the dark
        float brightness = 0.5f;
    }
    int level = round(19.99 * (float)brightness);
    pwm_set_gpio_level(BACKLIGHT_PIN,level);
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
static void show_jpeg_viewer(const char *path) {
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

static void file_row_cb(lv_event_t *e) {
    // Recover selected file index 
    uintptr_t idx = (uintptr_t)lv_event_get_user_data(e);

    if (idx == 100) { // lazy hardcoded check -- must come before row_info[idx] is touched, idx 100 is out of its bounds
        path_asend();
            // Reasigning list info
        build_file_list(file_list);
    } else if (row_info[idx].is_dir) {
        // Possible spot for file path error with it getting clipped
        if (strcmp(cur_path, "/") == 0) {
            snprintf(cur_path, sizeof(cur_path), "/%s", row_info[idx].name);
        } else {
            snprintf(cur_path, sizeof(cur_path), "%s/%s", cur_path, row_info[idx].name);
        }
        // Reasigning list info
        build_file_list(file_list);
    } else if (has_jpeg_ext(row_info[idx].name)) {
        char path[320];
        if (strcmp(cur_path, "/") == 0) {
            snprintf(path, sizeof(path), "/%s", row_info[idx].name);
        } else {
            snprintf(path, sizeof(path), "%s/%s", cur_path, row_info[idx].name);
        }
        printf("tapped file: %s, opening as jpeg viewer\n", path);
        show_jpeg_viewer(path);
    } else {
        printf("tapped file: %s\n", row_info[idx].name);
    }
}

// File view: Pull fatfs data over sdio from attached sd card
static void build_file_list(lv_obj_t *lst) {
    FILINFO fno; FF_DIR dir; FRESULT result;
    // Cleaning/removing preexisting items from list
    lv_obj_clean(lst);

    // Opening/Entering directory
    f_opendir(&fs, &dir, cur_path);

    // list title - note for future thomas: figure out string manipluations better
    char title[300];
    snprintf(title, sizeof(title), "Fs: %s", cur_path);
    lv_list_add_text(lst, title);

    // Adding path traversal button (../)
    if (cur_path[1] != '\0') {     // not cur_path != '/'
        lv_obj_t *btn = lv_list_add_button(lst, LV_SYMBOL_DIRECTORY, "...\0");
        lv_obj_add_event_cb(btn, file_row_cb, LV_EVENT_CLICKED, (void *)(uintptr_t)100); // 100 is just a temperary index value
    }

    // Item read loop, lim 64 elements
    for (int i = 0; i < 64; i++) {
        result = f_readdir(&dir, &fno);
        if (result != FR_OK || fno.fname[0] == 0) break; // if file 'generater' is depleted or fname is of length 0
       
        // Saving file state
        strncpy(row_info[i].name, fno.fname, sizeof(row_info[i].name) - 1); // oh god
        row_info[i].name[sizeof(row_info[i].name) - 1] = '\0';
        row_info[i].is_dir = fno.fattrib & AM_DIR;

        // Adding items from row_info to lvgl list
        const char * icon;
        if (fno.fattrib & AM_DIR) {
            icon = LV_SYMBOL_DIRECTORY;
        } else { 
            icon = LV_SYMBOL_FILE;
        }
        lv_obj_t *btn = lv_list_add_button(lst, icon, fno.fname);

        // Adding per button callback
        lv_obj_add_event_cb(btn, file_row_cb, LV_EVENT_CLICKED, (void *)(uintptr_t)i);
    }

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

    // Overclock, attempt 3 (2026-12): moved here, before almost anything
    // else, to match MicroPython's rp2 port -- which runs set_sys_clock_khz()
    // immediately before psram_init() in main(), and did this same
    // overclock+PSRAM combination repeatedly with no hang issues. Earlier
    // attempts in this C port ran the clock switch much later (inside
    // nt35510_init(), after psram_bringup() already ran at 150MHz) and both
    // 258MHz and 240MHz at that location correlated with severe PSRAM
    // cold-boot hang streaks (see PSRAM.c, nt35510_init()). PSRAM.c itself
    // reads clock_get_hz(clk_sys) to size its own QMI timing, so it needs
    // the final clock in place before it runs, not after -- this ordering
    // was never actually tested until now.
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

    if (watchdog_enable_caused_reboot()) {
        printf("boot caused by watchdog timeout (likely PSRAM bring-up stall, see PSRAM.c)\n");
        sleep_ms(50); ws2818_set_color(200,0,0); sleep_ms(200); // something wrong has occured -red
    }

    // External memory device - shares same bus as flash, select pin is 47
    // Will later be used for large multi-page buff, current it is fine if it fails in an expected manor, there are still instances where it will just hang tho
    // placed before nt35510 init so that possible system clock changes don't interfere with its init sequence
    //
    // psram_detect()/psram_bringup() has a known, unresolved intermittent
    // cold-boot hang (genuine CPU stall on a qmi_hw register read, not
    // caught by this file's own bounded busy-wait loops -- see the KNOWN
    // ISSUE note in PSRAM.c). Guard it with the hardware watchdog so a
    // stall reboots and retries instead of sitting frozen forever; disable
    // it again right after a normal return since this guard isn't meant to
    // watch anything past this point.
    watchdog_enable(1500, true);
    printf("Bringing up PSRAM...\n"); // should the following be in a function?... yeah, prob
    int psram_size = psram_bringup(PSRAMSC_PIN);
    watchdog_disable();
    printf("psram_brignup done, size: %d\n",psram_size); // 8,388,608 8,388,608
    sleep_ms(100);
    if (psram_size != 0) {
        volatile uint8_t *psram = (volatile uint8_t *)PSRAM_BASE;
        psram[0] = 0x42;
        printf("psram readback: 0x%02x\n",psram[0]);
    } else {
        printf("PSRAM not detected, skipping readback test\n");
    }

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

    // Test for both the pio sdio protocall and fatfs mounting of said sdio attached drive
    // Presently very bare-bones: no physical card detection gpio 21, ..., and uhh other things too.
    // With the connecting of the card, it will be mounted then opened to the base dir and the contents will be printed out -- man someone cant think of a more inteligent way of stating that
    if (sdio_sdcard_init()) {
        printf("SDIO: card ready, %lu sectors\n", (unsigned long)sdio_sdcard_sector_count());

        // Creating/Mounting file system
        printf("Mounting sd card:\n");
        FRESULT result = f_mount(&fs);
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
    printf("INA226: bus-v: %F, shunt-v: %F\n",ina226_bus_voltage(),ina226_shunt_voltage());

    // ADC measurement of:
    // system voltage - after shunt resistor
    // or battery voltage - before ti management chip.
    rail_adc_init();
    printf("rail voltages: sys rail: %f, bat rail: %f\n",read_rail_voltage(SYS_RAIL),read_rail_voltage(BAT_RAIL));

    // PWM en to led driver for backlight, gpio20
    // set to full brightness at the moment
    backlight_init();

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
        sleep_ms(next_ms ? next_ms : 5);
    }
}
