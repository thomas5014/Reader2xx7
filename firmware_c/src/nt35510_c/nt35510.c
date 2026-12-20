// nt35510.c -- a COPY, not a shared reference (see CMakeLists.txt): this
// started as ports/rp2/nt35510_c/nt35510.c, referenced in place like
// cst3240_c still is, but is diverging now that the DMA draw path is
// becoming non-blocking (double-buffered LVGL render/flush) specifically
// for this bare-metal build -- that's a real behavior change the
// MicroPython rp2 port doesn't want, so from here on the two copies are
// expected to drift apart on purpose.
//
// nt35510.c -- C port of the bit-banged bus path from
// micropython_easychecks/display_check1.py. Faithfully transcribed from
// that file (validated working on real hardware this session) rather than
// redesigned, specifically to avoid reintroducing bugs that already cost
// real debugging time there (RP2350's GPIO_HI_OUT register-offset shift,
// the DB0-DB15 bit-reversed pinout, vendor init sequence values).
//
// PIO/DMA fast path is a deliberate follow-up, not included here -- get
// this bit-banged path verified on hardware first, same order the Python
// driver itself was originally proven before its DMA path was added.

#include "nt35510.h"

#include <stdio.h>
#include <stdbool.h>
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/clocks.h"
#include "hardware/structs/sio.h"
#include "pico/time.h"
#include <arm_acle.h>  // __rbit(); RP2350.h also declares it but redefines dozens of SDK address macros

#define WR_PIN  17
#define CS_PIN  19
#define DC_PIN  18
#define RST_PIN 16

#define DATA_MASK 0xFFFFu
#define WR_MASK   (1u << WR_PIN)
#define DC_MASK   (1u << DC_PIN)

// ARM rbit reverses all 32 bits; shifting right 16 leaves the bit-reversed
// 16-bit value in the low half -- same trick as the Python _rev16 asm_thumb
// function (rbit + lsr 16). DB0-DB15 = GPIO15..GPIO0 (physically reversed),
// so every value placed on the bus needs this before it reaches gpio_out.
static inline uint32_t rev16(uint32_t v) {
    return __rbit(v) >> 16;
}

// WR-low pulse width padding -- matches the Python driver's _strobe_n
// (asm_thumb) finding: two back-to-back stores with no padding produce a
// WR-low pulse whose *wall-clock* width shrinks as the CPU clock rises,
// until it's shorter than the panel's minimum low-pulse spec (measured
// there as unreliable above ~100MHz with only 2 cycles of padding; no
// vendor AC-timing table to compute an exact margin from, so this is
// empirical, same as there). Missing this entirely is why fills topped
// out at 130MHz here.
static inline void wr_pulse(uint32_t low, uint32_t high) {
    sio_hw->gpio_out = low;
    __asm volatile ("nop\n nop\n nop\n nop");
    sio_hw->gpio_out = high;
}

void nt35510_cmd(uint16_t value) {
    uint32_t out = sio_hw->gpio_out;
    out = (out & ~(DC_MASK | DATA_MASK)) | rev16(value);
    wr_pulse(out & ~WR_MASK, out | WR_MASK);
}

void nt35510_data(uint16_t value) {
    uint32_t out = sio_hw->gpio_out;
    out = (out & ~DATA_MASK) | DC_MASK | rev16(value);
    wr_pulse(out & ~WR_MASK, out | WR_MASK);
}

static void nt35510_cmddata(uint16_t c, uint16_t d) {
    nt35510_cmd(c);
    nt35510_data(d);
}

// MADCTL=0x00 (portrait) is resent before every window write, matching the
// vendor demo (NT35510.h, LCD_SetPos_Vertical) and the Python set_window().
void nt35510_set_window(int x0, int y0, int x1, int y1) {
    nt35510_cmddata(0x3600, 0x00);

    nt35510_cmddata(0x2A00, (x0 >> 8) & 0xFF);
    nt35510_cmddata(0x2A01, x0 & 0xFF);
    nt35510_cmddata(0x2A02, (x1 >> 8) & 0xFF);
    nt35510_cmddata(0x2A03, x1 & 0xFF);

    nt35510_cmddata(0x2B00, (y0 >> 8) & 0xFF);
    nt35510_cmddata(0x2B01, y0 & 0xFF);
    nt35510_cmddata(0x2B02, (y1 >> 8) & 0xFF);
    nt35510_cmddata(0x2B03, y1 & 0xFF);

    nt35510_cmd(0x2C00);  // write memory start
}

// Repeated calls to nt35510_data() redo the rev16()/masking work and pay a
// real function-call cost (it's a non-static exported function, so the
// compiler won't freely inline it) on every single pixel -- wasted, since
// a fill's value never changes between pixels. Mirrors the Python driver's
// _bus_write16_fast/_strobe_n split: compute the two GPIO_OUT values once,
// then just strobe between them in a tight loop.
static void wr_strobe_n(uint32_t low, uint32_t high, uint32_t count) {
    for (uint32_t i = 0; i < count; i++) {
        sio_hw->gpio_out = low;
        __asm volatile ("nop\n nop\n nop\n nop");
        sio_hw->gpio_out = high;
    }
}

void nt35510_fill_rect(int x, int y, int width, int height, uint16_t color) {
    nt35510_set_window(x, y, x + width - 1, y + height - 1);
    uint32_t out = (sio_hw->gpio_out & ~DATA_MASK) | DC_MASK | rev16(color);
    uint32_t n = (uint32_t)width * (uint32_t)height;
    wr_strobe_n(out & ~WR_MASK, out | WR_MASK, n);
}

void nt35510_fill(uint16_t color) {
    nt35510_fill_rect(0, 0, NT35510_WIDTH, NT35510_HEIGHT, color);
}

// Arbitrary per-pixel data (unlike fill_rect, the value genuinely changes
// every iteration so it can't be hoisted out of the loop) -- mirrors the
// Python driver's _bus_write16_buf: hoist the parts that never change
// (WR/DATA bits cleared, DC set) into base_low once, then per pixel only
// recompute rev16() and OR it in. Same WR-pulse padding as wr_strobe_n --
// this is the same class of tight back-to-back-store loop that needed it
// there, no reason to assume this one is naturally slower/safer.
void nt35510_draw_buf(int x, int y, int width, int height, const uint16_t *buf) {
    nt35510_set_window(x, y, x + width - 1, y + height - 1);
    uint32_t base_low = (sio_hw->gpio_out & ~DATA_MASK & ~WR_MASK) | DC_MASK;
    uint32_t n = (uint32_t)width * (uint32_t)height;
    for (uint32_t i = 0; i < n; i++) {
        uint32_t low = base_low | rev16(buf[i]);
        sio_hw->gpio_out = low;
        __asm volatile ("nop\n nop\n nop\n nop");
        sio_hw->gpio_out = low | WR_MASK;
    }
}

// ---------------------------------------------------------------------------
// PIO + DMA fast path, derived from _pio_16wr_dma in nt35510-copy.py: one
// 32-bit FIFO word = 2 pixels (little-endian, pixel 0 in the low half, i.e.
// native RGB565 buffer order). The bit reversal DB0-DB15 = GPIO15..0 is done
// by `mov pins, ::isr`, so no software pass is needed. WR idles high while
// the SM waits at PULL.
//
// The PIO/SM/DMA channel are claimed lazily on first use. PIO0 is skipped
// on purpose: rp2350_sdio_init() clears all of PIO0's instruction memory.
// ---------------------------------------------------------------------------
#define DMA_PIO_FREQ_HZ 100000000u // not clean div when freq != 258/int - 129 does seem to be at the "works but not always cleanly"

static volatile bool dma_pending = false;
// extra pixel after dma:
// dma consumes 2 pixels at a time - 32bits, 16bit each
static bool trailing_pending;
static uint16_t trailing_value;

static PIO g_pio;
static int g_sm = -1;
static int g_dma = -1;
static uint g_off;

static bool dma_path_init(void) {
    if (g_sm >= 0 && g_dma >= 0) {
        // Already claimed from a previous call -- but don't just trust that
        // it's idle. On the MicroPython build, a *soft* reset can land
        // asynchronously mid-draw (it doesn't re-run crt0, so these claim
        // statics survive it untouched while LVGL's GC-rooted state gets
        // wiped and rebuilt fresh around them -- see modlvport.c's
        // lvport_init_display/touch for the full story). If that happened,
        // the DMA channel could still be mid-transfer and the SM still
        // enabled from the interrupted call. Force both back to a known-
        // idle state before reuse; this is a no-op in the normal case
        // (nothing in flight), so it costs nothing when nothing's wrong.
        if (dma_channel_is_busy(g_dma)) {
            dma_channel_abort(g_dma);
        }
        if (pio_sm_is_claimed(g_pio, g_sm)) {
            pio_sm_set_enabled(g_pio, g_sm, false);
        }
        return true;
    }

    // Timing of the original (hardware-proven) Python program: WR low for 2
    // PIO cycles per pixel (IN + MOV; ~24 ns at 84 MHz), data changing on
    // the MOV, WR rising on the following NOP. The one difference: PULL runs
    // with WR HIGH, so the SM parks with WR high while waiting for data and
    // stopping it can't emit a strobe. 7 cycles per 2 pixels.
    uint16_t instr[7];
    instr[0] = pio_encode_pull(false, true)                    | pio_encode_sideset(1, 1);

    instr[1] = pio_encode_in(pio_osr, 16)                      | pio_encode_sideset(1, 0);
    instr[2] = pio_encode_mov_reverse(pio_pins, pio_isr)       | pio_encode_sideset(1, 0);  // pixel 0
    instr[3] = pio_encode_nop()                                | pio_encode_sideset(1, 1);

    instr[4] = pio_encode_in(pio_osr, 32)                      | pio_encode_sideset(1, 0);
    instr[5] = pio_encode_mov_reverse(pio_pins, pio_isr)       | pio_encode_sideset(1, 0);  // pixel 1
    instr[6] = pio_encode_nop()                                | pio_encode_sideset(1, 1);
    
    pio_program_t prog = { .instructions = instr, .length = 7, .origin = -1 };

    PIO cands[2] = { pio2, pio1 };
    for (int i = 0; i < 2 && g_sm < 0; i++) {
        PIO p = cands[i];
        if (pio_get_gpio_base(p) != 0 || !pio_can_add_program(p, &prog)) continue;
        int sm = pio_claim_unused_sm(p, false);
        if (sm < 0) continue;
        g_pio = p;
        g_sm = sm;
    }
    if (g_sm < 0) return false;

    g_off = pio_add_program(g_pio, &prog);
    g_dma = dma_claim_unused_channel(false);
    if (g_dma < 0) return false;
    return true;
}

static void dma_path_start_sm(void) {
    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_wrap(&c, g_off, g_off + 6);
    sm_config_set_out_pins(&c, 0, 16);
    sm_config_set_sideset_pins(&c, WR_PIN);
    sm_config_set_sideset(&c, 1, false, false);
    sm_config_set_out_shift(&c, true, false, 32);
    sm_config_set_in_shift(&c, true, false, 32);
    // Recomputed every draw so machine.freq() changes are followed.
    sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / DMA_PIO_FREQ_HZ);
    pio_sm_init(g_pio, g_sm, g_off, &c);

    // Order matters. gpio_set_function() rewrites the whole pad control
    // register (it also wipes any OUTOVER override), and once WR belongs to
    // the PIO its level is the PIO's own output latch, which resets to 0.
    // Handing WR over first therefore drops it LOW, and setting the latch
    // high afterwards is a rising edge = a write strobe that the panel takes
    // as pixel 0 (whole image one pixel late). So: finish every exec that
    // touches the latches first (exec'd instructions carry side 0, so the
    // WR-high `nop side 1` must be the LAST one), and only then switch the
    // pads over -- WR goes SIO-high -> PIO-high with no edge.
    pio_sm_set_consecutive_pindirs(g_pio, g_sm, 0, 16, true);
    pio_sm_set_consecutive_pindirs(g_pio, g_sm, WR_PIN, 1, true);
    pio_sm_exec(g_pio, g_sm, pio_encode_nop() | pio_encode_sideset(1, 1));
    for (int i = 0; i < 16; i++) pio_gpio_init(g_pio, i);
    pio_gpio_init(g_pio, WR_PIN);
    pio_sm_set_enabled(g_pio, g_sm, true);
}

// WR is high (SM parked at PULL, or just stopped there), and SIO's own WR
// output bit is high too, so switching the pads back makes no edge.
static void dma_path_stop_sm(void) {
    pio_sm_set_enabled(g_pio, g_sm, false);
    for (int i = 0; i < 16; i++) gpio_set_function(i, GPIO_FUNC_SIO);
    gpio_set_function(WR_PIN, GPIO_FUNC_SIO);
}

// Pixels sent as 32-bit words via DMA; an unaligned head pixel and an odd
// tail pixel are bit-banged in poll function. Non Blocking. Falls back to the bit-banged path if
// no PIO/SM/DMA channel could be claimed.
void nt35510_draw_buf_dma(int x, int y, int width, int height, const uint16_t *buf) {
    if (!dma_path_init()) {
        printf("dma/pio issue - falling back to sio bit banging\n");
        nt35510_draw_buf(x, y, width, height, buf);
        return;
    }
    // using dma method of displaying now - past fallback
    nt35510_set_window(x, y, x + width - 1, y + height - 1);
    uint32_t n = (uint32_t)width * (uint32_t)height;

    if ((uintptr_t)buf & 2) {              // DMA reads must be word aligned
        nt35510_data(buf[0]);
        buf++;
        n--;
    }
    uint32_t words = n / 2;
    if (words) {
        sio_hw->gpio_set = DC_MASK;        // data, not command
        dma_path_start_sm();

        dma_channel_config dc = dma_channel_get_default_config(g_dma);
        channel_config_set_transfer_data_size(&dc, DMA_SIZE_32);
        channel_config_set_read_increment(&dc, true);
        channel_config_set_write_increment(&dc, false);
        channel_config_set_dreq(&dc, pio_get_dreq(g_pio, g_sm, true));
        dma_channel_configure(g_dma, &dc, &g_pio->txf[g_sm], buf, words, true);
        // marking state as pending(in progress for poll function)
        dma_pending = true;
    }
    if (n & 1) {
        trailing_pending = true;
        trailing_value = buf[n - 1];
    } else {
        trailing_pending = false;
    }
}

// Now with draw buf dma non-blocking, we need a seperate check for whether or not 
bool nt35510_draw_buf_dma_poll(void) {
    if (!dma_pending) return false;
    if (dma_channel_is_busy(g_dma)) return false;
    // FIFO empty is not enough: the last word is still being shifted
    // out. TXSTALL re-asserts once the SM is back at its blocking PULL.
    while (!pio_sm_is_tx_fifo_empty(g_pio, g_sm)) tight_loop_contents();
    uint32_t stall = 1u << (PIO_FDEBUG_TXSTALL_LSB + g_sm);
    g_pio->fdebug = stall;
    while (!(g_pio->fdebug & stall)) tight_loop_contents();

    dma_path_stop_sm();

    if (trailing_pending) {
        nt35510_data(trailing_value);
        trailing_pending = false;
    }

    dma_pending = false;
    return true;
}

// Timing matches the vendor demo (NT35510.h, nt35510_Initial): a "warm"
// panel (only the RP2350, not the panel, power-cycles between firmware
// runs) needs the full spec'd low-pulse width to reset cleanly -- a
// shorter pulse worked inconsistently in the Python driver's early
// versions for exactly this reason.
static void nt35510_hw_reset(void) {
    gpio_put(RST_PIN, 1); sleep_ms(50);
    gpio_put(RST_PIN, 0); sleep_ms(100);
    gpio_put(RST_PIN, 1); sleep_ms(50);
}

// Verified against the actual EastRising demo firmware for this panel
// (ER-TFT043-9_8051_Tutorial/ER-TFT043-9_8080_16Bit/NT35510.h,
// nt35510_Initial()) -- transcribed value-for-value from the Python
// version, which was itself corrected against this same vendor source
// after an earlier, wrong sequence left the panel in a marginal analog
// operating point (inconsistent behavior across resets, not a clean
// failure).
static void nt35510_init_extra(void) {
    // LV2 page 1 -- analog bias (AVDD/AVEE/VCL/VGH/VGL/VCOM)
    nt35510_cmddata(0xF000, 0x55);
    nt35510_cmddata(0xF001, 0xAA);
    nt35510_cmddata(0xF002, 0x52);
    nt35510_cmddata(0xF003, 0x08);
    nt35510_cmddata(0xF004, 0x01);

    nt35510_cmddata(0xB000, 0x0C);  // AVDD 5.2V
    nt35510_cmddata(0xB001, 0x0C);
    nt35510_cmddata(0xB002, 0x0C);
    nt35510_cmddata(0xB600, 0x34);  // AVDD ratio
    nt35510_cmddata(0xB601, 0x34);
    nt35510_cmddata(0xB602, 0x34);

    nt35510_cmddata(0xB100, 0x0C);  // AVEE -5.2V
    nt35510_cmddata(0xB101, 0x0C);
    nt35510_cmddata(0xB102, 0x0C);
    nt35510_cmddata(0xB700, 0x34);  // AVEE ratio
    nt35510_cmddata(0xB701, 0x34);
    nt35510_cmddata(0xB702, 0x34);

    nt35510_cmddata(0xB200, 0x00);  // VCL -2.5V
    nt35510_cmddata(0xB201, 0x00);
    nt35510_cmddata(0xB202, 0x00);
    nt35510_cmddata(0xB800, 0x34);  // VCL ratio
    nt35510_cmddata(0xB801, 0x34);
    nt35510_cmddata(0xB802, 0x34);

    nt35510_cmddata(0xBF00, 0x01);  // VGH 15V (free pump)
    nt35510_cmddata(0xB300, 0x08);
    nt35510_cmddata(0xB301, 0x08);
    nt35510_cmddata(0xB302, 0x08);
    nt35510_cmddata(0xB900, 0x34);  // VGH ratio
    nt35510_cmddata(0xB901, 0x34);
    nt35510_cmddata(0xB902, 0x34);

    nt35510_cmddata(0xB500, 0x08);  // VGL_REG -10V
    nt35510_cmddata(0xB501, 0x08);
    nt35510_cmddata(0xB502, 0x08);
    nt35510_cmddata(0xBA00, 0x14);  // VGLX ratio
    nt35510_cmddata(0xBA01, 0x14);
    nt35510_cmddata(0xBA02, 0x14);

    nt35510_cmddata(0xBC00, 0x00);  // VGMP/VGSP 4.5V/0V
    nt35510_cmddata(0xBC01, 0x80);
    nt35510_cmddata(0xBC02, 0x00);
    nt35510_cmddata(0xBD00, 0x00);  // VGMN/VGSN -4.5V/0V
    nt35510_cmddata(0xBD01, 0x80);
    nt35510_cmddata(0xBD02, 0x00);

    nt35510_cmddata(0xBE00, 0x00);  // VCOM
    nt35510_cmddata(0xBE01, 0x50);

    // Gamma tables R+/G+/B+/R-/G-/B- (0xD1xx-0xD6xx) -- identical curve on
    // all six per the vendor sequence.
    static const uint8_t gamma[52] = {
        0x00, 0x37, 0x00, 0x50, 0x00, 0x70, 0x00, 0x8A, 0x00, 0x9F,
        0x00, 0xB7, 0x00, 0xD9, 0x01, 0x0D, 0x01, 0x32, 0x01, 0x6C,
        0x01, 0x9C, 0x01, 0xE9, 0x02, 0x29, 0x02, 0x2B, 0x02, 0x69,
        0x02, 0xAD, 0x02, 0xD8, 0x03, 0x11, 0x03, 0x37, 0x03, 0x64,
        0x03, 0x84, 0x03, 0xA0, 0x03, 0xB0, 0x03, 0xB9, 0x03, 0xBE,
        0x03, 0xC1,
    };
    static const uint16_t gamma_pages[6] = {
        0xD100, 0xD200, 0xD300, 0xD400, 0xD500, 0xD600,
    };
    for (int p = 0; p < 6; p++) {
        for (int off = 0; off < 52; off++) {
            nt35510_cmddata(gamma_pages[p] + off, gamma[off]);
        }
    }

    // LV2 page 0 -- display control / timing
    nt35510_cmddata(0xF000, 0x55);
    nt35510_cmddata(0xF001, 0xAA);
    nt35510_cmddata(0xF002, 0x52);
    nt35510_cmddata(0xF003, 0x08);
    nt35510_cmddata(0xF004, 0x00);

    nt35510_cmddata(0xB100, 0xFC);
    nt35510_cmddata(0xB101, 0x00);

    nt35510_cmddata(0xB400, 0x10);

    nt35510_cmddata(0xB600, 0x05);  // source hold time

    nt35510_cmddata(0xB700, 0x70);  // gate EQ control
    nt35510_cmddata(0xB701, 0x70);

    nt35510_cmddata(0xB800, 0x01);  // source EQ control (mode 2)
    nt35510_cmddata(0xB801, 0x05);
    nt35510_cmddata(0xB802, 0x05);
    nt35510_cmddata(0xB803, 0x05);

    nt35510_cmddata(0xBC00, 0x00);  // inversion mode (column)
    nt35510_cmddata(0xBC01, 0x00);
    nt35510_cmddata(0xBC02, 0x00);

    nt35510_cmddata(0xCC00, 0x03);  // BOE's setting (default)
    nt35510_cmddata(0xCC01, 0x50);
    nt35510_cmddata(0xCC02, 0x50);

    nt35510_cmddata(0xBD00, 0x01);  // display timing
    nt35510_cmddata(0xBD01, 0x84);
    nt35510_cmddata(0xBD02, 0x07);
    nt35510_cmddata(0xBD03, 0x31);
    nt35510_cmddata(0xBD04, 0x00);

    nt35510_cmddata(0x3500, 0x00);  // tearing effect line off
}

void nt35510_init(void) {
    // Overclock moved OUT of here and into main(), immediately before
    // psram_bringup() (2026-12). Both 258MHz and 240MHz attempts with the
    // clock switch living in this function (see git history) correlated
    // with the PSRAM cold-boot hang (PSRAM.c) firing many times in a row
    // (13, then 7) instead of its documented ~80-90% baseline, and a
    // controlled test with zero overclock anywhere came back clean on the
    // first attempt. But PSRAM.c's own header comment explains the likely
    // mechanism: psram_bringup() reads clock_get_hz(clk_sys) to compute its
    // own QMI timing, so it has to run *after* the system clock is at its
    // real final frequency to get that right -- which is exactly why
    // MicroPython's rp2 port calls set_sys_clock_khz() and then psram_init()
    // back-to-back, before almost anything else, rather than overclocking
    // later like this function used to. This project had never actually
    // tested that proven order; main() now does the clock switch first and
    // psram_bringup() right after, same as MicroPython.

    // DB0-DB15 (GPIO0-15): initialize low first, same as the Python driver,
    // to clear RP2350 pad isolation before any bus write.
    for (int i = 0; i < 16; i++) {
        gpio_init(i);
        gpio_set_dir(i, GPIO_OUT);
        gpio_put(i, 0);
    }

    gpio_init(WR_PIN);  gpio_set_dir(WR_PIN, GPIO_OUT);  gpio_put(WR_PIN, 1);
    gpio_init(CS_PIN);  gpio_set_dir(CS_PIN, GPIO_OUT);  gpio_put(CS_PIN, 1);
    gpio_init(DC_PIN);  gpio_set_dir(DC_PIN, GPIO_OUT);  gpio_put(DC_PIN, 1);
    gpio_init(RST_PIN); gpio_set_dir(RST_PIN, GPIO_OUT); gpio_put(RST_PIN, 1);

    gpio_put(CS_PIN, 0);
    nt35510_hw_reset();
    nt35510_init_extra();

    nt35510_cmddata(0x3A00, 0x55);           // pixel format
    nt35510_cmd(0x1100); sleep_ms(120);      // sleep out
    nt35510_cmd(0x2900); sleep_ms(50);       // display on
}
