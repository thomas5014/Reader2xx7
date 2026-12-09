// PSRAM.c -- see PSRAM.h. Ported from ports/rp2/rp2_psram.c: this talks
// directly to the QMI peripheral (the same controller that serves flash
// XIP reads) to detect and bring up the APS6404 PSRAM chip wired to XIP
// chip-select 1.
//
// Unlike the other drivers ported into this project, calling this at
// the "wrong" time has sharper consequences than just "nothing happens
// yet": psram_bringup() briefly drives the QMI controller in direct
// (non-XIP) mode, which interrupts normal flash-code fetches for that
// duration. That's why the ported code runs with interrupts disabled
// (save_and_disable_interrupts()/restore_interrupts(), kept below) and
// why every function touching QMI is __no_inline_not_in_flash_func --
// it has to actually execute from RAM, not flash, while flash's own
// read path is unavailable.
//
// It also reads clock_get_hz(clk_sys) to compute PSRAM clock-divider/
// timing values, so it must run after the system clock is at its real
// final frequency. In the MicroPython rp2 port this is why psram_init()
// is called immediately after set_sys_clock_khz() in main(), before
// almost anything else. Here, pico_stdlib's own runtime init already
// sets the system clock before our main() is even entered, so that
// ordering constraint is already satisfied no matter where in main()
// you call psram_bringup() -- but since this prints the detected PSRAM
// ID via printf, call it after stdio_init_all() (and its settle delay)
// if you want to actually see that line, same as every other driver's
// init print in main.c.
//
// KNOWN ISSUE, unresolved (2026-12): on some cold boots, execution hangs
// completely inside psram_detect()/psram_bringup(), before any of its
// printf's ever appear -- confirmed (via a GPIO/LED probe placed after
// this call) to be a genuine CPU stall, not just a USB-CDC/printf
// transport issue. All six busy-wait loops in this file are already
// bounded with a software iteration counter (see `timeout` below), but
// that fix had zero effect on this symptom -- which rules out "a status
// bit never clears" as the cause, since a bounded spin on that would
// bail out in microseconds, not hang for seconds. The likely remaining
// explanation is a stall at the bus level itself (the CPU's read of a
// qmi_hw register never completing), which no software timeout can
// catch, since the loop body never finishes an iteration to begin with.
// Also ruled out: PSRAM being left in a bad state by a previously
// interrupted transaction, recoverable only by a true power-cycle --
// tested via a genuine full power removal (not just the RUN-pin reset,
// and not just this board's power-switch, which is soft-latched through
// an LTC2954 and may not fully discharge the rails on a quick toggle),
// and the hang still recurs intermittently even then. Root cause not
// yet found; would need a scope/logic analyzer on the QMI/PSRAM CS1 and
// SCLK lines during a hang to go further. For now: just a known quirk,
// recoverable by retrying the reset/power-cycle a few times.
#include "PSRAM.h"

#include <stdio.h>
#include <stdint.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/structs/ioqspi.h"
#include "hardware/structs/qmi.h"
#include "hardware/structs/xip_ctrl.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

static size_t __no_inline_not_in_flash_func(psram_detect)(void) {
    int psram_size = 0;

    // Try and read the PSRAM ID via direct_csr.
    qmi_hw->direct_csr = 30 << QMI_DIRECT_CSR_CLKDIV_LSB | QMI_DIRECT_CSR_EN_BITS;

    // Need to poll for the cooldown on the last XIP transfer to expire
    // (via direct-mode BUSY flag) before it is safe to perform the first
    // direct-mode operation

    // While functioning 80-90% of the time, there are still times when the
    // the psram during starting power up and init will get caught in a dead loop.
    // with timers and interrupts being ingored for the most part a simple count down is the easiest way to break out

    uint32_t timeout = 100000;  // arbitrary generous bound, see note below
    while ((qmi_hw->direct_csr & QMI_DIRECT_CSR_BUSY_BITS) != 0 && --timeout) {
    }
    if (timeout == 0) return 0; // bail out


    // Exit out of QMI in case we've inited already
    qmi_hw->direct_csr |= QMI_DIRECT_CSR_ASSERT_CS1N_BITS;

    // Transmit as quad.
    qmi_hw->direct_tx = QMI_DIRECT_TX_OE_BITS | QMI_DIRECT_TX_IWIDTH_VALUE_Q << QMI_DIRECT_TX_IWIDTH_LSB | 0xf5;

    timeout = 100000;
    while ((qmi_hw->direct_csr & QMI_DIRECT_CSR_BUSY_BITS) != 0 && --timeout) {
    }
    if (timeout == 0) return 0; // bail out

    (void)qmi_hw->direct_rx;

    qmi_hw->direct_csr &= ~(QMI_DIRECT_CSR_ASSERT_CS1N_BITS);

    // Read the id
    qmi_hw->direct_csr |= QMI_DIRECT_CSR_ASSERT_CS1N_BITS;
    uint8_t kgd = 0;
    uint8_t eid = 0;

    for (size_t i = 0; i < 7; i++) {
        if (i == 0) {
            qmi_hw->direct_tx = 0x9f;
        } else {
            qmi_hw->direct_tx = 0xff;
        }

        timeout = 100000;
        while ((qmi_hw->direct_csr & QMI_DIRECT_CSR_TXEMPTY_BITS) == 0 && --timeout) {
        }
        if (timeout == 0) return 0; // bail out

        timeout = 100000;
        while ((qmi_hw->direct_csr & QMI_DIRECT_CSR_BUSY_BITS) != 0 && --timeout) {
        }
        if (timeout == 0) return 0; // bail out

        if (i == 5) {
            kgd = qmi_hw->direct_rx;
        } else if (i == 6) {
            eid = qmi_hw->direct_rx;
        } else {
            (void)qmi_hw->direct_rx;
        }
    }

    // Disable direct csr.
    qmi_hw->direct_csr &= ~(QMI_DIRECT_CSR_ASSERT_CS1N_BITS | QMI_DIRECT_CSR_EN_BITS);

    printf("PSRAM ID: kgd=0x%02x eid=0x%02x\n", kgd, eid);

    if (kgd == 0x5D) {
        psram_size = 1024 * 1024; // 1 MiB
        uint8_t size_id = eid >> 5;
        if (eid == 0x26 || size_id == 2) {
            psram_size *= 8; // 8 MiB
        } else if (size_id == 0) {
            psram_size *= 2; // 2 MiB
        } else if (size_id == 1) {
            psram_size *= 4; // 4 MiB
        }
    }

    return psram_size;
}

size_t __no_inline_not_in_flash_func(psram_bringup)(unsigned int cs_pin) {
    gpio_set_function(cs_pin, GPIO_FUNC_XIP_CS1);

    uint32_t intr_stash = save_and_disable_interrupts();

    size_t psram_size = psram_detect();

    printf("psram bringup debug, psram detect passed\n");
    sleep_ms(100);

    if (!psram_size) {
        restore_interrupts(intr_stash);
        return 0;
    }

    // Enable direct mode, PSRAM CS, clkdiv of 10.
    qmi_hw->direct_csr = 10 << QMI_DIRECT_CSR_CLKDIV_LSB |
        QMI_DIRECT_CSR_EN_BITS |
        QMI_DIRECT_CSR_AUTO_CS1N_BITS;

    uint32_t timeout = 100000;
    while (qmi_hw->direct_csr & QMI_DIRECT_CSR_BUSY_BITS && --timeout) {
    }
    if (timeout == 0) { // bail out
        restore_interrupts(intr_stash);
        return 0;
    }

    // Enable QPI mode on the PSRAM
    const uint CMD_QPI_EN = 0x35;

    qmi_hw->direct_tx = QMI_DIRECT_TX_NOPUSH_BITS | CMD_QPI_EN;

    timeout = 100000;
    while (qmi_hw->direct_csr & QMI_DIRECT_CSR_BUSY_BITS && --timeout) {
    }
    if (timeout == 0) { // bail out
        restore_interrupts(intr_stash);
        return 0;
    }
    
    // Set PSRAM timing for APS6404
    //
    // Using an rxdelay equal to the divisor isn't enough when running the APS6404 close to 133MHz.
    // So: don't allow running at divisor 1 above 100MHz (because delay of 2 would be too late),
    // and add an extra 1 to the rxdelay if the divided clock is > 100MHz (i.e. sys clock > 200MHz).
    const int max_psram_freq = 133000000;
    const int clock_hz = clock_get_hz(clk_sys);
    int divisor = (clock_hz + max_psram_freq - 1) / max_psram_freq;
    if (divisor == 1 && clock_hz > 100000000) {
        divisor = 2;
    }
    int rxdelay = divisor;
    if (clock_hz / divisor > 100000000) {
        rxdelay += 1;
    }

    // - Max select must be <= 8us.  The value is given in multiples of 64 system clocks.
    // - Min deselect must be >= 18ns.  The value is given in system clock cycles - ceil(divisor / 2).
    const int clock_period_fs = 1000000000000000ll / clock_hz;
    const int max_select = (125 * 1000000) / clock_period_fs;  // 125 = 8000ns / 64
    const int min_deselect = (18 * 1000000 + (clock_period_fs - 1)) / clock_period_fs - (divisor + 1) / 2;

    qmi_hw->m[1].timing = 1 << QMI_M1_TIMING_COOLDOWN_LSB |
        QMI_M1_TIMING_PAGEBREAK_VALUE_1024 << QMI_M1_TIMING_PAGEBREAK_LSB |
        max_select << QMI_M1_TIMING_MAX_SELECT_LSB |
        min_deselect << QMI_M1_TIMING_MIN_DESELECT_LSB |
        rxdelay << QMI_M1_TIMING_RXDELAY_LSB |
        divisor << QMI_M1_TIMING_CLKDIV_LSB;

    // Set PSRAM commands and formats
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

    // Disable direct mode
    qmi_hw->direct_csr = 0;

    // Enable writes to PSRAM
    hw_set_bits(&xip_ctrl_hw->ctrl, XIP_CTRL_WRITABLE_M1_BITS);

    restore_interrupts(intr_stash);

    return psram_size;
}
