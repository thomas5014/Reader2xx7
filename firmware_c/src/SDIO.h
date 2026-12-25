// SDIO.h -- see SDIO.c. Ported from micropython_easychecks-adjacent
// ports/rp2/modsdio.c: the proven SD-card-over-SDIO bring-up/read/write
// sequence, with the MicroPython VFS/mp_obj wrapper layer stripped out.
#pragma once

#include <stdint.h>
#include <stdbool.h>

// Call once at startup, before any other sdio_sdcard_* function. Brings the
// SD card up through CMD0..CMD16 (see SDIO.c for the full sequence), then
// negotiates CMD6 high-speed mode automatically -- falling back to
// SDIO_DEFAULT_SPEED (sdio_rp2350_config.h) if the card doesn't support it
// or the switch fails. Returns true on success either way.
bool sdio_sdcard_init(void);

// Read/write `count` consecutive 512-byte blocks starting at `sector`.
// `buf` must be word-aligned and at least count*512 bytes. Both retry
// transiently-failed transfers internally (matching the proven driver's
// SD_READ_ATTEMPTS/SD_WRITE_ATTEMPTS behavior) and return 0 on success,
// a negative value on failure.
int sdio_sdcard_read_blocks(uint32_t sector, uint8_t *buf, uint32_t count);
int sdio_sdcard_write_blocks(uint32_t sector, const uint8_t *buf, uint32_t count);

// Total card capacity in 512-byte sectors, valid after sdio_sdcard_init()
// succeeds.
uint32_t sdio_sdcard_sector_count(void);

// Negotiates SD high-speed mode via CMD6 (the correct high-speed sampling
// scheme, but downclocked below its 50 MHz nominal rate -- see
// SDIO_HIGHSPEED_DOWNCLOCK_HZ in SDIO.c) and, only if a real test read at
// the new timing succeeds, switches the bus to it. Returns false, leaving
// the bus at its previous speed, if the card doesn't support high speed,
// the switch is rejected, or the test read fails.
bool sdio_sdcard_enable_high_speed(void);

// Transfer-error counters, tracked internally since sdio_sdcard_init().
typedef struct {
    uint32_t reads, read_blocks, read_retries, read_fails;
    uint32_t writes, write_blocks, write_retries, write_fails;
    uint32_t crc_errors, data_timeouts, cmd_timeouts, other_errors;
    uint32_t rx_stall_xfers;   // read attempts during which the RX SM stalled on a full FIFO
    uint32_t rx_stall_failed;  // ... of which the transfer then failed (CRC/timeout)
} sdio_sdcard_stats_t;

// Stress tests: when on, a read that fails all attempts returns an error
// instead of stepping the bus down to a slower high-speed tier.
void sdio_sdcard_set_no_downshift(bool on);
// Data-path error logging (CRC lines, block dumps); returns the old setting.
bool sdio_sdcard_set_verbose(bool on);

// Snapshot of the counters above -- for comparing runs, e.g. before/after
// sdio_sdcard_enable_high_speed().
void sdio_sdcard_get_stats(sdio_sdcard_stats_t *out);

// Zeroes the counters above, so a fresh comparison run starts from 0.
void sdio_sdcard_reset_stats(void);

// Benchmarks CMD17 (count=1, looped) vs CMD18 (count=N, one transfer) reads
// at N = 1, 2, 4, 8, 16, 32, 64 sectors over 256 sectors starting at
// start_sector, printing elapsed time/throughput and the crc/retry/fail
// stats for each, then verifies one 64-sector CMD18 read against the same
// 64 sectors read back one at a time via CMD17, byte-for-byte. Both internal
// buffers are plain SRAM (32 KB + 512 B) -- not a stand-in for the PSRAM
// destinations real file reads use, just a clean measurement of the SDIO
// transfer itself. Read-only: nothing is ever written back to the card.
void sdio_sdcard_benchmark_multiblock(uint32_t start_sector);
// Weak hook called with on=true before and on=false after every SD block
// transfer; override it to pause DMA traffic that would starve the SDIO
// channels (see SDIO.c).
void sdio_bus_quiesce(bool on);

