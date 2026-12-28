// PSRAM.h -- see PSRAM.c. QMI-level bring-up of the APS6404 PSRAM on XIP
// chip-select 1, plus the boot diagnostics and bounded recovery around it.
// Originally ported from ports/rp2/rp2_psram.c (without its GC-heap wiring).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Memory-mapped base address for PSRAM once bring-up succeeds (QMI chip-select
// 1's XIP window). Ordinary loads/stores to [PSRAM_BASE, PSRAM_BASE + size)
// work after that.
#define PSRAM_BASE 0x11000000u

// Consecutive failed boots allowed before psram_boot() stops retrying and
// enters the SRAM-only diagnostic mode.
#define PSRAM_MAX_FAILED_BOOTS 3

// The whole boot-time sequence; call once early in main(), after stdio and
// the final system clock are set, with core 1 parked and no DMA reading XIP:
//   - classifies this boot and updates the cross-reset record (below);
//   - after PSRAM_MAX_FAILED_BOOTS consecutive failed boots, doesn't touch
//     the QMI again: enters the SRAM-only diagnostic mode (never returns);
//   - arms the watchdog (1.5 s), brings PSRAM up (psram_bringup), checks an
//     uncached write/readback of the first word, disarms the watchdog;
//   - on success prints one line and returns the size in bytes;
//   - on failure prints the full record and reboots to retry (a hang is
//     reset by the watchdog instead), or enters the diagnostic mode if that
//     was the last allowed attempt.
// Detailed diagnostics are printed only after / on failures.
// `alarm` (may be NULL) drives a status indicator: called with true/false to
// flash it after a failed boot and to blink it in the diagnostic mode.
size_t psram_boot(unsigned int cs_pin, void (*alarm)(bool on));

// Detect and configure the chip only (psram_boot does this inside its
// watchdog / record handling). Returns the size in bytes, or 0 on a non-APS6404
// ID or a timed-out QMI wait (QMI left out of direct mode either way).
size_t psram_bringup(unsigned int cs_pin);

// Warm-reset soak test (off in production, main.c PSRAM_REBOOT_TEST): while
// fewer than `boots` boots since power-on, resets the chip again --
// alternately a real watchdog timeout and a forced watchdog reboot -- then
// prints a summary and returns.
void psram_diag_reboot_test(unsigned boots);

// ── Cross-reset record (watchdog scratch registers) ───────────────────
// They survive a watchdog reset, not a power cycle:
//   scratch[0]  stage reached, 0x5053xxxx (codes below); 0 = no bring-up in
//               progress (finished, or not started)
//   scratch[1]  QMI DIRECT_CSR sampled when a wait loop ran out
//   scratch[2]  bits 15:0 PSRAM ID (KGD << 8 | EID; 5d53 on this board);
//               bits 31:16 the first exhausted wait of this boot (0x8000 | stage)
//   scratch[3]  since power-on: 31:23 first failure (bit 8 = an exhausted
//               wait, 7:0 its stage); 22:15 failed boots (saturating);
//               14:13 consecutive failed boots (saturating at 3);
//               12:10 class of the boot that wrote it; 9:0 boot count
// scratch[4..7] are the SDK's / bootrom's.
//
// Stage codes (low half of scratch[0]):
//   01 before bringup            02 GPIO setup
//   03 timing calculation (before the IRQ mask and direct mode)
//   04 IRQ mask
//   10 enter detect              11 initial BUSY
//   12 assert CS / issue F5      13 F5 status
//   14 consume F5 / change CS
//   20..26 ID transmit           30..36 ID TXEMPTY wait   38..3e ID BUSY wait
//   40..46 ID receive (index 0..6)
//   50 exit detection (direct mode off)   51 validate ID
//   60 enter QPI command mode    61 initial BUSY
//   62 issue 35                  63 QPI status
//   70 configure mapped access   64 leave direct mode      65 direct mode off
//   7e timeout recovery: CS released, direct mode off
//   71 restore interrupts        72 return
//   80 first uncached write      81 first uncached read    82 disable watchdog
//   83 bring-up returned a failure (ID / timeout / readback); retry pending
// 0x8000 | wait code: that wait loop exhausted its counter; scratch[1] is
// then its CSR sample. A stage mark left behind means that boot didn't
// finish: a hang (reset by the watchdog) or a returned failure (83).
#define PSRAM_STAGE(n) (0x50530000u | (n))

// Boot classes (scratch[3] bits 12:10)
enum { PSRAM_BOOT_COLD = 1, PSRAM_BOOT_RUN_PIN, PSRAM_BOOT_WATCHDOG, PSRAM_BOOT_FORCED, PSRAM_BOOT_OTHER };
