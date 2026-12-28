// PSRAM.c -- see PSRAM.h. Talks directly to the QMI peripheral (the same
// controller that serves flash XIP reads) to detect and bring up the APS6404
// PSRAM chip wired to XIP chip-select 1. Originally ported from
// ports/rp2/rp2_psram.c.
//
// ── The rule this file exists to follow ──────────────────────────────
// Bring-up drives the QMI in direct (non-XIP) mode. While direct mode is
// enabled, flash can't be read through XIP: an instruction fetch or literal
// load from flash that misses the XIP cache can't complete, and the CPU
// stalls with nothing left to un-stall it. So the whole direct-mode window is
// one SRAM function (psram_direct_session) that calls nothing, run with
// interrupts masked so no handler in flash can run either; everything that
// needs flash -- clock_get_hz(), the 64-bit timing division, printf -- happens
// before or after it. tools/check_psram_direct.py verifies this on the linked
// ELF after every build (CMakeLists.txt): it follows every call and literal
// in psram_bringup()'s interrupt-masked window and fails the build if any of
// it reaches flash.
//
// ── History: the intermittent bring-up hang (2026-12) ─────────────────
// Some boots used to hang inside bring-up (a genuine CPU stall, confirmed
// earlier with a GPIO probe). Its bounded busy-wait loops never fired.
//
// Confirmed unsafe flash dependency: the original driver (from
// rp2_psram.c) enabled direct mode, sent the QPI-enable command, and only
// then called clock_get_hz(clk_sys) -- a flash function, reached through a
// SRAM veneer -- to compute the M1 timing, still in direct mode. It also
// printf'd and sleep_ms()'d with interrupts masked, and its timeout paths
// returned with direct mode still on (and CS1 still asserted in detect), so
// even a "recovered" timeout would stall on the next flash fetch. With
// stage marks added (watchdog scratch[0], PSRAM.h), the original driver
// stopped at stage 0x66 -- immediately before that clock_get_hz() call, never
// reaching the mark after it -- on 75 of 75 recorded boots, with the ID read
// correctly (5d53) and no wait loop exhausted. The only code between those
// two marks is the flash call and the 64-bit division (which the ELF check
// shows is in SRAM).
//
// Suspected cause of the intermittency (not proven): the call only stalls
// when clock_get_hz() isn't in the XIP cache. main() calls it just before
// bring-up (the "overclocked" printf), so it was usually still cached; boots
// where the code in between happened to evict it hung. Consistent with that,
// the instrumented build -- which runs a longer printf-heavy boot report in
// between -- failed every time instead of occasionally.
//
// The earlier explanation recorded here -- that nt35510_init() running before
// psram_bringup() disturbed the QMI bus, "resolved" by moving the call
// earlier -- is obsolete: it rested on a run of good boots, and the located
// stall is in bring-up itself, before nt35510_init() runs.
//
// Fix: this driver -- same QMI command sequence, wait conditions, PSRAM clock
// and timing values (M1 timing 0x60404302 at 258 MHz), with the timing
// computed before direct mode, nothing printed or slept with interrupts
// masked, and every timeout releasing CS and leaving direct mode before it
// returns. Hardware result before adoption: 2 + 12 power cycles, 252 boots
// (cold, watchdog-timeout and forced resets) with 0 failures, vs 75/75
// failures of the instrumented original. Fewer than 15 of those were cold
// boots, so the cold-boot evidence alone is still thin; the boot record keeps
// counting in production.
#include "PSRAM.h"

#include <stdio.h>
#include <stdint.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/structs/qmi.h"
#include "hardware/structs/xip_ctrl.h"
#include "hardware/structs/pads_bank0.h"
#include "hardware/structs/powman.h"
#include "hardware/structs/watchdog.h"
#include "hardware/watchdog.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"
#include "hardware/address_mapped.h"
#include "hardware/regs/addressmap.h"

// PSRAM through the uncached, non-allocating XIP alias (for the readback check)
#define PSRAM_NC_BASE (XIP_NOCACHE_NOALLOC_BASE + (PSRAM_BASE - XIP_BASE))
#define PROBE_WORD 0xa55ac33cu
#define WATCHDOG_MS 1500

// One MMIO store each: can't block, doesn't touch flash.
#define TRACE(n) (watchdog_hw->scratch[0] = PSRAM_STAGE(n))
// A wait loop ran out: keep the CSR sample and the first such stage of this boot.
#define NOTE_TIMEOUT(stage) do {                                               \
        watchdog_hw->scratch[1] = qmi_hw->direct_csr;                          \
        if (!(watchdog_hw->scratch[2] >> 16))                                  \
            watchdog_hw->scratch[2] |= (0x8000u | (uint32_t)(stage)) << 16;    \
        TRACE(0x8000u | (stage));                                              \
    } while (0)
#define SET_ID(kgd, eid) (watchdog_hw->scratch[2] = (watchdog_hw->scratch[2] & 0xffff0000u) | \
                                                    ((uint32_t)(kgd) << 8) | (eid))

static size_t psram_size_from_id(uint8_t kgd, uint8_t eid) {
    if (kgd != 0x5D) return 0;
    size_t psram_size = 1024 * 1024; // 1 MiB
    uint8_t size_id = eid >> 5;
    if (eid == 0x26 || size_id == 2) {
        psram_size *= 8; // 8 MiB
    } else if (size_id == 0) {
        psram_size *= 2; // 2 MiB
    } else if (size_id == 1) {
        psram_size *= 4; // 4 MiB
    }
    return psram_size;
}

// ── Bring-up ──────────────────────────────────────────────────────────

// Bound on each QMI status wait. On running out: note it, then recover.
#define WAIT_WHILE(stage, cond) do {                                           \
        TRACE(stage);                                                          \
        uint32_t left_ = 100000u;                                              \
        while ((cond) && --left_) {                                            \
        }                                                                      \
        if (!left_) { NOTE_TIMEOUT(stage); goto recover; }                     \
    } while (0)
#define CSR_BUSY (qmi_hw->direct_csr & QMI_DIRECT_CSR_BUSY_BITS)
#define CSR_TX_FULL ((qmi_hw->direct_csr & QMI_DIRECT_CSR_TXEMPTY_BITS) == 0)

// The whole direct-mode window: ID read, QPI enable, M1 setup. Runs from SRAM
// with interrupts masked and calls nothing (tools/check_psram_direct.py).
// Returns the ID (KGD << 8 | EID) with bit 16 set on success; 0 on a timeout
// (CS released, direct mode off) or a non-APS6404 ID (direct mode off).
static uint32_t __no_inline_not_in_flash_func(psram_direct_session)(uint32_t m1_timing) {
    uint32_t kgd = 0, eid = 0;

    TRACE(0x10);
    qmi_hw->direct_csr = 30 << QMI_DIRECT_CSR_CLKDIV_LSB | QMI_DIRECT_CSR_EN_BITS;
    // cooldown of the last XIP transfer (direct-mode BUSY) before the first direct operation
    WAIT_WHILE(0x11, CSR_BUSY);

    // Exit QPI mode in case it's already on: F5, transmitted as quad.
    TRACE(0x12);
    qmi_hw->direct_csr |= QMI_DIRECT_CSR_ASSERT_CS1N_BITS;
    qmi_hw->direct_tx = QMI_DIRECT_TX_OE_BITS | QMI_DIRECT_TX_IWIDTH_VALUE_Q << QMI_DIRECT_TX_IWIDTH_LSB | 0xf5;
    WAIT_WHILE(0x13, CSR_BUSY);

    TRACE(0x14);
    (void)qmi_hw->direct_rx;
    qmi_hw->direct_csr &= ~(QMI_DIRECT_CSR_ASSERT_CS1N_BITS);

    // Read the ID: 9F, then 6 dummy bytes; bytes 5 and 6 are KGD and EID.
    qmi_hw->direct_csr |= QMI_DIRECT_CSR_ASSERT_CS1N_BITS;
    for (uint32_t i = 0; i < 7; i++) {
        TRACE(0x20 + i);
        qmi_hw->direct_tx = i == 0 ? 0x9f : 0xff;
        WAIT_WHILE(0x30 + i, CSR_TX_FULL);
        WAIT_WHILE(0x38 + i, CSR_BUSY);
        TRACE(0x40 + i);
        uint32_t b = qmi_hw->direct_rx & 0xffu;
        if (i == 5) kgd = b;
        else if (i == 6) eid = b;
    }
    SET_ID(kgd, eid);

    TRACE(0x50);
    qmi_hw->direct_csr &= ~(QMI_DIRECT_CSR_ASSERT_CS1N_BITS | QMI_DIRECT_CSR_EN_BITS);

    TRACE(0x51);
    if (kgd != 0x5D) return 0;   // not an APS6404: direct mode is already off

    // Enable QPI mode on the PSRAM: direct mode, auto CS1, clkdiv of 10, then 35.
    TRACE(0x60);
    qmi_hw->direct_csr = 10 << QMI_DIRECT_CSR_CLKDIV_LSB | QMI_DIRECT_CSR_EN_BITS | QMI_DIRECT_CSR_AUTO_CS1N_BITS;
    WAIT_WHILE(0x61, CSR_BUSY);
    TRACE(0x62);
    qmi_hw->direct_tx = QMI_DIRECT_TX_NOPUSH_BITS | 0x35;
    WAIT_WHILE(0x63, CSR_BUSY);

    // Memory-mapped access on M1: timing (computed by the caller), quad EB reads, quad 38 writes.
    TRACE(0x70);
    qmi_hw->m[1].timing = m1_timing;
    qmi_hw->m[1].rfmt =
        QMI_M0_RFMT_PREFIX_WIDTH_VALUE_Q << QMI_M0_RFMT_PREFIX_WIDTH_LSB |
            QMI_M0_RFMT_ADDR_WIDTH_VALUE_Q << QMI_M0_RFMT_ADDR_WIDTH_LSB |
            QMI_M0_RFMT_SUFFIX_WIDTH_VALUE_Q << QMI_M0_RFMT_SUFFIX_WIDTH_LSB |
            QMI_M0_RFMT_DUMMY_WIDTH_VALUE_Q << QMI_M0_RFMT_DUMMY_WIDTH_LSB |
            QMI_M0_RFMT_DATA_WIDTH_VALUE_Q << QMI_M0_RFMT_DATA_WIDTH_LSB |
            QMI_M0_RFMT_PREFIX_LEN_VALUE_8 << QMI_M0_RFMT_PREFIX_LEN_LSB |
            6 << QMI_M0_RFMT_DUMMY_LEN_LSB;
    qmi_hw->m[1].rcmd = 0xEB;
    qmi_hw->m[1].wfmt =
        QMI_M0_WFMT_PREFIX_WIDTH_VALUE_Q << QMI_M0_WFMT_PREFIX_WIDTH_LSB |
            QMI_M0_WFMT_ADDR_WIDTH_VALUE_Q << QMI_M0_WFMT_ADDR_WIDTH_LSB |
            QMI_M0_WFMT_SUFFIX_WIDTH_VALUE_Q << QMI_M0_WFMT_SUFFIX_WIDTH_LSB |
            QMI_M0_WFMT_DUMMY_WIDTH_VALUE_Q << QMI_M0_WFMT_DUMMY_WIDTH_LSB |
            QMI_M0_WFMT_DATA_WIDTH_VALUE_Q << QMI_M0_WFMT_DATA_WIDTH_LSB |
            QMI_M0_WFMT_PREFIX_LEN_VALUE_8 << QMI_M0_WFMT_PREFIX_LEN_LSB;
    qmi_hw->m[1].wcmd = 0x38;

    TRACE(0x64);
    qmi_hw->direct_csr = 0;
    __dsb();
    TRACE(0x65);
    hw_set_bits(&xip_ctrl_hw->ctrl, XIP_CTRL_WRITABLE_M1_BITS);
    return 0x10000u | kgd << 8 | eid;

recover:
    // A wait ran out (noted above). Release CS1 and leave direct mode, so the
    // caller's next flash fetch can be served. If the controller really is
    // wedged, that fetch stalls and the armed watchdog resets the chip with
    // this stage (0x7e) and the timeout code (scratch[2] high half) kept.
    qmi_hw->direct_csr = 0;
    __dsb();
    TRACE(0x7e);
    return 0;
}

static uint32_t s_m1_timing;   // last computed, for the failure record
static int s_clock_hz;

size_t __no_inline_not_in_flash_func(psram_bringup)(unsigned int cs_pin) {
    TRACE(0x02);
    gpio_set_function(cs_pin, GPIO_FUNC_XIP_CS1);
    // Workaround for RP2350-E14 (rpr480_board.h sets PICO_RP2350_A2_SUPPORTED=1):
    // the bootrom's automatic pad-isolation clear only runs for GPIO0, not the
    // real PSRAM CS1 pin (GPIO47). Ported from pico-sdk 2.3.1's hardware_psram.
    hw_clear_bits(&pads_bank0_hw->io[cs_pin], PADS_BANK0_GPIO0_ISO_BITS);

    // M1 timing for APS6404, computed here while flash is still available
    // (clock_get_hz() is in flash, the 64-bit division may be).
    //
    // Using an rxdelay equal to the divisor isn't enough when running the APS6404 close to 133MHz.
    // So: don't allow running at divisor 1 above 100MHz (because delay of 2 would be too late),
    // and add an extra 1 to the rxdelay if the divided clock is > 100MHz (i.e. sys clock > 200MHz).
    // - Max select must be <= 8us.  The value is given in multiples of 64 system clocks.
    // - Min deselect must be >= 18ns.  The value is given in system clock cycles - ceil(divisor / 2).
    TRACE(0x03);
    const int max_psram_freq = 133000000;
    const int clock_hz = clock_get_hz(clk_sys);
    int divisor = (clock_hz + max_psram_freq - 1) / max_psram_freq;
    if (divisor == 1 && clock_hz > 100000000) divisor = 2;
    int rxdelay = divisor;
    if (clock_hz / divisor > 100000000) rxdelay += 1;
    const int clock_period_fs = 1000000000000000ll / clock_hz;
    const int max_select = (125 * 1000000) / clock_period_fs;  // 125 = 8000ns / 64
    const int min_deselect = (18 * 1000000 + (clock_period_fs - 1)) / clock_period_fs - (divisor + 1) / 2;
    const uint32_t m1_timing = 1u << QMI_M1_TIMING_COOLDOWN_LSB |
        QMI_M1_TIMING_PAGEBREAK_VALUE_1024 << QMI_M1_TIMING_PAGEBREAK_LSB |
        (uint32_t)max_select << QMI_M1_TIMING_MAX_SELECT_LSB |
        (uint32_t)min_deselect << QMI_M1_TIMING_MIN_DESELECT_LSB |
        (uint32_t)rxdelay << QMI_M1_TIMING_RXDELAY_LSB |
        (uint32_t)divisor << QMI_M1_TIMING_CLKDIV_LSB;
    s_m1_timing = m1_timing;
    s_clock_hz = clock_hz;

    TRACE(0x04);
    uint32_t intr_stash = save_and_disable_interrupts();
    uint32_t r = psram_direct_session(m1_timing);
    TRACE(0x71);
    restore_interrupts(intr_stash);
    TRACE(0x72);

    if (!r) return 0;
    return psram_size_from_id((uint8_t)(r >> 8), (uint8_t)r);
}

// ── Cross-reset record ────────────────────────────────────────────────

#define S3_BOOTS(s3) ((s3) & 0x3ffu)
#define S3_CLASS(s3) (((s3) >> 10) & 0x7u)
#define S3_CONSEC(s3) (((s3) >> 13) & 0x3u)
#define S3_FAILS(s3) (((s3) >> 15) & 0xffu)
#define S3_FIRST(s3) ((s3) >> 23)   // bit 8: exhausted wait; 7:0 stage
#define S3_MAKE(first, fails, consec, cls, boots)                                                   \
    ((uint32_t)(first) << 23 | ((uint32_t)(fails) & 0xffu) << 15 | ((uint32_t)(consec) & 0x3u) << 13 | \
     ((uint32_t)(cls) & 0x7u) << 10 | ((uint32_t)(boots) & 0x3ffu))

static struct {
    int cls;
    uint32_t chip_reset, reason;
    bool prev_failed;                // the previous boot left a stage mark behind
    int prev_cls;
    uint32_t s0, s1, s2;             // what the previous boot left in scratch[0..2]
    bool attempted;                  // this boot ran bring-up
} s_boot;

static const char *class_name(int cls) {
    switch (cls) {
    case PSRAM_BOOT_COLD: return "cold";
    case PSRAM_BOOT_RUN_PIN: return "run-pin";
    case PSRAM_BOOT_WATCHDOG: return "watchdog";
    case PSRAM_BOOT_FORCED: return "forced";
    default: return "other";
    }
}

static uint32_t first_failure_code(uint32_t s0) {
    return ((s0 & 0x8000u) ? 0x100u : 0u) | (s0 & 0xffu);
}

// Classifies this boot and folds the previous boot's outcome into scratch[3].
// The watchdog REASON register decides first (TIMER with the SDK's scratch[4]
// marker = our armed watchdog ran out; otherwise a requested reboot such as
// UF2, picotool or watchdog_reboot). POWMAN CHIP_RESET is used only when
// REASON is 0: its HAD_POR bit stays set across watchdog resets (they reset
// the PSM, not the power manager), so on its own it can't tell a watchdog
// reset from a power cycle.
static void record_begin(void) {
    uint32_t chip_reset = powman_hw->chip_reset, reason = watchdog_hw->reason;
    int cls;
    if (reason) cls = watchdog_enable_caused_reboot() ? PSRAM_BOOT_WATCHDOG : PSRAM_BOOT_FORCED;
    else if (chip_reset & (POWMAN_CHIP_RESET_HAD_POR_BITS | POWMAN_CHIP_RESET_HAD_BOR_BITS)) cls = PSRAM_BOOT_COLD;
    else if (chip_reset & POWMAN_CHIP_RESET_HAD_RUN_LOW_BITS) cls = PSRAM_BOOT_RUN_PIN;
    else cls = PSRAM_BOOT_OTHER;

    uint32_t s0 = watchdog_hw->scratch[0], s1 = watchdog_hw->scratch[1], s2 = watchdog_hw->scratch[2];
    uint32_t s3 = watchdog_hw->scratch[3];
    if (cls == PSRAM_BOOT_COLD) {
        if (s0 | s1 | s2 | s3)   // power-on should have cleared them
            printf("PSRAM diag: scratch nonzero after power-on: %08lx %08lx %08lx %08lx (cleared)\n",
                   (unsigned long)s0, (unsigned long)s1, (unsigned long)s2, (unsigned long)s3);
        s0 = s1 = s2 = s3 = 0;
    }
    unsigned boots = S3_BOOTS(s3), fails = S3_FAILS(s3), consec = S3_CONSEC(s3);
    uint32_t first = S3_FIRST(s3);
    bool prev_failed = (s0 >> 16) == 0x5053u;
    if (prev_failed) {
        if (fails < 0xff) fails++;
        if (consec < 3) consec++;
        if (!first) first = first_failure_code(s0);
    } else {
        consec = 0;
    }
    if (boots < 0x3ff) boots++;
    watchdog_hw->scratch[3] = S3_MAKE(first, fails, consec, cls, boots);
    watchdog_hw->scratch[0] = 0;

    s_boot.cls = cls;
    s_boot.chip_reset = chip_reset;
    s_boot.reason = reason;
    s_boot.prev_failed = prev_failed;
    s_boot.prev_cls = (int)S3_CLASS(s3);
    s_boot.s0 = s0;
    s_boot.s1 = s1;
    s_boot.s2 = s2;
}

// Counts this boot as failed in scratch[3] directly (when it doesn't reboot
// for the next boot to count it).
static void record_this_failure(void) {
    uint32_t s3 = watchdog_hw->scratch[3], s0 = watchdog_hw->scratch[0];
    unsigned fails = S3_FAILS(s3), consec = S3_CONSEC(s3);
    uint32_t first = S3_FIRST(s3);
    if (fails < 0xff) fails++;
    if (consec < 3) consec++;
    if (!first) first = first_failure_code(s0);
    watchdog_hw->scratch[3] = S3_MAKE(first, fails, consec, S3_CLASS(s3), S3_BOOTS(s3));
}

static void print_record(const char *why) {
    uint32_t s3 = watchdog_hw->scratch[3];
    printf("PSRAM diag: %s\n", why);
    printf("  boot #%u since power-on, class=%s (chip_reset=%08lx watchdog_reason=%lx); failed boots since "
           "power-on %u, consecutive %u of %u allowed\n",
           (unsigned)S3_BOOTS(s3), class_name(s_boot.cls), (unsigned long)s_boot.chip_reset,
           (unsigned long)s_boot.reason, (unsigned)S3_FAILS(s3), (unsigned)S3_CONSEC(s3), PSRAM_MAX_FAILED_BOOTS);
    if (s_boot.prev_failed)
        printf("  previous boot (class=%s) stopped at stage=%08lx timeout_csr=%08lx id=%04lx first_timeout=%04lx\n",
               class_name(s_boot.prev_cls), (unsigned long)s_boot.s0, (unsigned long)s_boot.s1,
               (unsigned long)(s_boot.s2 & 0xffffu), (unsigned long)(s_boot.s2 >> 16));
    if (s_boot.attempted) {
        uint32_t s2 = watchdog_hw->scratch[2];
        printf("  this boot: stage=%08lx timeout_csr=%08lx id=%04lx first_timeout=%04lx, M1 timing 0x%08lx "
               "(clk_sys %d Hz)\n",
               (unsigned long)watchdog_hw->scratch[0], (unsigned long)watchdog_hw->scratch[1],
               (unsigned long)(s2 & 0xffffu), (unsigned long)(s2 >> 16), (unsigned long)s_m1_timing, s_clock_hz);
    }
    uint32_t first = S3_FIRST(s3);
    if (first)
        printf("  first failure since power-on: stage=%s%02lx\n", (first & 0x100u) ? "80" : "",
               (unsigned long)(first & 0xffu));
}

// No PSRAM, no further QMI access: stays here, reporting, until the board is
// reset. Any reset other than the watchdog starts a fresh set of attempts
// (scratch[0] is left clear, so the next boot doesn't count this one again).
static void __attribute__((noreturn)) sram_only_mode(void (*alarm)(bool on)) {
    watchdog_disable();
    watchdog_hw->scratch[0] = 0;
    for (unsigned t = 0;; t++) {
        if (t % 20 == 0) {
            print_record("SRAM-only diagnostic mode: PSRAM disabled after repeated bring-up failures. "
                         "Reset or power-cycle to retry.");
            stdio_flush();
        }
        if (alarm) alarm(t & 1);
        sleep_ms(500);
    }
}

size_t psram_boot(unsigned int cs_pin, void (*alarm)(bool on)) {
    record_begin();
    unsigned consec = S3_CONSEC(watchdog_hw->scratch[3]);
    if (s_boot.prev_failed) {
        if (alarm) {
            alarm(true);
            sleep_ms(200);
            alarm(false);
        }
        if (consec < PSRAM_MAX_FAILED_BOOTS) print_record("previous boot failed PSRAM bring-up; retrying");
    }
    if (consec >= PSRAM_MAX_FAILED_BOOTS) sram_only_mode(alarm);

    watchdog_hw->scratch[1] = 0;
    watchdog_hw->scratch[2] = 0;
    watchdog_hw->scratch[0] = PSRAM_STAGE(0x01);
    s_boot.attempted = true;
    watchdog_enable(WATCHDOG_MS, true);
    size_t size = psram_bringup(cs_pin);
    uint32_t probe = 0;
    if (size) {
        // Destructive check of the first word, before anything owns PSRAM.
        volatile uint32_t *p = (volatile uint32_t *)PSRAM_NC_BASE;
        watchdog_hw->scratch[0] = PSRAM_STAGE(0x80);
        *p = PROBE_WORD;
        __dsb();
        watchdog_hw->scratch[0] = PSRAM_STAGE(0x81);
        probe = *p;
        __dsb();
    }
    watchdog_hw->scratch[0] = PSRAM_STAGE(0x82);
    watchdog_disable();

    if (size && probe == PROBE_WORD) {
        watchdog_hw->scratch[0] = 0;   // bring-up finished
        uint32_t s3 = watchdog_hw->scratch[3];
        watchdog_hw->scratch[3] = S3_MAKE(S3_FIRST(s3), S3_FAILS(s3), 0, S3_CLASS(s3), S3_BOOTS(s3));
        printf("PSRAM: %u KiB OK (id %04lx)%s\n", (unsigned)(size >> 10),
               (unsigned long)(watchdog_hw->scratch[2] & 0xffffu), s_boot.prev_failed ? ", recovered" : "");
        return size;
    }

    // Returned failure: the QMI is out of direct mode, PSRAM unusable.
    uint32_t stage = watchdog_hw->scratch[0];
    watchdog_hw->scratch[0] = PSRAM_STAGE(0x83);
    if (size) printf("PSRAM diag: uncached readback 0x%08lx, expected 0x%08lx\n", (unsigned long)probe,
                     (unsigned long)PROBE_WORD);
    else printf("PSRAM diag: bring-up failed at stage=%08lx\n", (unsigned long)stage);
    if (consec + 1 >= PSRAM_MAX_FAILED_BOOTS) {
        record_this_failure();
        sram_only_mode(alarm);
    }
    print_record("PSRAM bring-up failed; rebooting to retry");
    stdio_flush();
    sleep_ms(100);   // let USB send it
    watchdog_reboot(0, 0, 1);
    for (;;) tight_loop_contents();
}

// ── Warm-reset soak (test only) ───────────────────────────────────────

void psram_diag_reboot_test(unsigned boots) {
    unsigned n = S3_BOOTS(watchdog_hw->scratch[3]);
    if (boots > 1000) boots = 1000;   // boot counter is 10 bits
    if (n < boots) {
        bool timeout = n & 1;   // alternate: real watchdog timeout / forced reboot
        printf("PSRAM reboot test: boot %u of %u done (class=%s), next reset: %s\n", n, boots,
               class_name(s_boot.cls), timeout ? "watchdog timeout" : "forced reboot");
        stdio_flush();
        sleep_ms(100);   // let USB send it
        if (timeout) {
            watchdog_enable(1, true);
            for (;;) tight_loop_contents();
        }
        watchdog_reboot(0, 0, 1);
        for (;;) tight_loop_contents();
    }
    uint32_t s3 = watchdog_hw->scratch[3];
    printf("PSRAM reboot test: done, %u boots since power-on, %u failed\n", n, (unsigned)S3_FAILS(s3));
}
