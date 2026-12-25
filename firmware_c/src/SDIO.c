// SDIO.c -- see SDIO.h.
//
// Ported from micropython/ports/rp2/modsdio.c: that file's sdcard_init(),
// sdcard_readblocks()/sdcard_writeblocks() (and their *_once() helpers),
// sd_wait_ready(), parse_sector_count(), and the stats/pull-up/log-callback
// plumbing they depend on, are carried over essentially unchanged -- this is
// the same SD-card-over-SDIO bring-up sequence (CMD0 -> CMD8 -> ACMD41 ->
// CMD2 -> CMD3 -> CMD9 -> CMD7 -> ACMD42 -> ACMD6 -> CMD16) already proven
// against real hardware there, not a rewrite. Everything from modsdio.c's
// sdcard_make_new() onward (the MicroPython SDCard type, its ioctl/pads/
// stats/VFS glue) is left behind -- bare-metal has no VFS to plug into, just
// the plain-C functions declared in SDIO.h.
//
// modsdio.c's CMD6/high-speed negotiation (sdcard_cmd6()/
// sdcard_enable_high_speed()) is also ported below, essentially unchanged.
// sdcard_init() now negotiates it automatically on every bring-up: a
// controlled A/B test over 2MB of raw sectors (2026-12) measured 0 crc/
// timeout/retry errors and ~2.3x faster than SDIO_MMC default speed at the
// nominal 50MHz high-speed rate -- but a later real file read hit
// persistent CRC errors at that same nominal rate on a different sector,
// the raw-wire ringing risk documented in sdio_rp2350_config.h showing up
// under real filesystem access patterns the controlled test didn't happen
// to exercise. sdcard_enable_high_speed() now negotiates CMD6 (the correct
// high-speed sampling scheme -- see that function) but runs the bus well
// under 50MHz (SDIO_HIGHSPEED_DOWNCLOCK_HZ), trading throughput for margin;
// sdcard_readblocks() also now falls back further, to plain
// SDIO_DEFAULT_SPEED, if even that still exhausts its retries on some read.
// Fails closed at every stage if a card doesn't support it: bus just stays
// at SDIO_DEFAULT_SPEED, same as before CMD6 was added.

#include "SDIO.h"

#include <stdio.h>
#include <string.h>
#include <hardware/gpio.h>
#include "pico/stdlib.h"
#include "pico/time.h"

#include "sdio_rp2350.h"
#include "hardware/pio.h"

/* ── SD card commands ─────────────────────────────────────────────────── */
#define SD_CMD0   0   /* GO_IDLE_STATE */
#define SD_CMD2   2   /* ALL_SEND_CID */
#define SD_CMD3   3   /* SEND_RELATIVE_ADDR */
#define SD_CMD7   7   /* SELECT_CARD */
#define SD_CMD8   8   /* SEND_IF_COND */
#define SD_CMD9   9   /* SEND_CSD */
#define SD_CMD12  12  /* STOP_TRANSMISSION */
#define SD_CMD13  13  /* SEND_STATUS */
#define SD_CMD16  16  /* SET_BLOCKLEN */
#define SD_CMD17  17  /* READ_SINGLE_BLOCK */
#define SD_CMD18  18  /* READ_MULTIPLE_BLOCK */
#define SD_CMD24  24  /* WRITE_BLOCK */
#define SD_CMD25  25  /* WRITE_MULTIPLE_BLOCK */
#define SD_CMD55  55  /* APP_CMD prefix */
#define SD_CMD6   6   /* SWITCH_FUNC */
#define SD_ACMD6  6   /* SET_BUS_WIDTH */
#define SD_ACMD41 41  /* SD_SEND_OP_COND */
#define SD_ACMD42 42  /* SET_CLR_CARD_DETECT (disconnect DAT3 pull-up) */

/* Plain error codes in place of MicroPython's -MP_EIO/-MP_ETIMEDOUT. */
#define SDIO_RC_EIO       (-1)
#define SDIO_RC_ETIMEDOUT (-2)

/* Gates the data-path error lines (and the library's own error log) so a
 * settings sweep isn't flooded; init-time progress lines always print. */
static bool g_verbose = true;

/* ── SDIO library log callback (sdio_rp2350_config.h's SDIO_ERRMSG calls
 * this) ──────────────────────────────────────────────────────────────── */
/* Call sites in sdio_rp2350.cpp use two conventions: most pass a plain
 * message with arg1/arg2 as extra context ("(N, M)" appended), but the CRC
 * lines embed their own "%08x" placeholders expecting arg1/arg2 substituted
 * in. Route by whether msg contains '%' so both render correctly. */
void sdio_mp_print(const char *msg, int arg1, int arg2) {
    if (!g_verbose) {
        return;
    }
    if (strchr(msg, '%') != NULL) {
        printf(msg, arg1, arg2);
        printf("\n");
    } else {
        printf("%s (%d, %d)\n", msg, arg1, arg2);
    }
}

/* ── transfer statistics ──────────────────────────────────────────────── */
static sdio_sdcard_stats_t g_stats;

static void note_status(sdio_status_t st) {
    switch (st) {
        case SDIO_ERR_RESPONSE_TIMEOUT: g_stats.cmd_timeouts++;  break;
        case SDIO_ERR_DATA_TIMEOUT:     g_stats.data_timeouts++; break;
        case SDIO_ERR_RESPONSE_CRC:
        case SDIO_ERR_DATA_CRC:
        case SDIO_ERR_WRITE_CRC:        g_stats.crc_errors++;    break;
        default:                        g_stats.other_errors++;  break;
    }
}

/* Internal pull-ups on CMD and D0-D3 (see the comment in sdcard_init).
 * sdio_rp2350 does not call gpio_pull_up() itself. */
static bool g_pull_enabled = true;

static void apply_pull(void) {
    static const uint8_t pins[5] = { SDIO_CMD, SDIO_D0, SDIO_D1, SDIO_D2, SDIO_D3 };
    for (int i = 0; i < 5; i++) {
        if (g_pull_enabled) {
            gpio_pull_up(pins[i]);
        } else {
            gpio_disable_pulls(pins[i]);
        }
    }
}

/* ── module state ──────────────────────────────────────────────────────── */
static struct {
    bool     initialized;
    bool     is_sdhc;       /* SDHC/SDXC: sector addressing; older: byte addressing */
    bool     high_speed;    /* true once sdcard_enable_high_speed() has switched the
                              * bus up; cleared by sdcard_readblocks()'s fallback once
                              * the last entry in SDIO_HIGHSPEED_TIERS_HZ has also been
                              * exhausted (see that function) -- the rest of the session
                              * then stays at SDIO_DEFAULT_SPEED instead of re-risking
                              * the same wall. */
    int      hs_tier;       /* index into SDIO_HIGHSPEED_TIERS_HZ currently active
                              * while high_speed is true -- see that array's comment. */
    uint32_t rca;           /* relative card address, pre-shifted into bits [31:16] */
    uint32_t sector_count;
} g_sdcard;

/* ── CSD parsing ──────────────────────────────────────────────────────── */
/*
 * CSD is received as 16 bytes, byte[0] = MSB (bit 127) of the 128-bit register.
 *
 * CSD v2 (SDHC/SDXC):
 *   C_SIZE[21:0] at bits [69:48]
 *   -> byte[7] bits[5:0] | byte[8] | byte[9]
 *   sector_count = (C_SIZE + 1) * 1024
 *
 * CSD v1 (<=2 GB):
 *   READ_BL_LEN at bits [83:80] = byte[5] bits[3:0]
 *   C_SIZE[11:0] at bits [73:62]
 *   C_SIZE_MULT[2:0] at bits [49:47]
 */
static uint32_t parse_sector_count(const uint8_t csd[16]) {
    uint8_t ver = (csd[0] >> 6) & 0x3;
    if (ver == 1) {
        uint32_t c_size = ((uint32_t)(csd[7] & 0x3F) << 16)
                        | ((uint32_t)csd[8] << 8)
                        |  (uint32_t)csd[9];
        return (c_size + 1) * 1024u;
    } else {
        uint32_t read_bl_len  = csd[5] & 0x0F;
        uint32_t c_size       = (((uint32_t)(csd[6] & 0x03)) << 10)
                              | ((uint32_t)csd[7] << 2)
                              | (((uint32_t)csd[8] >> 6) & 0x03);
        uint32_t c_size_mult  = (((uint32_t)(csd[9] & 0x03)) << 1)
                              | (((uint32_t)csd[10] >> 7) & 0x01);
        uint32_t block_len    = 1u << read_bl_len;
        uint32_t mult         = 1u << (c_size_mult + 2);
        return (c_size + 1) * mult * (block_len / 512u);
    }
}

static bool sdcard_enable_high_speed(void);

/* ── SD card initialisation ──────────────────────────────────────────── */
static int sdcard_init(void) {
    sdio_status_t st;
    uint32_t reply;
    uint8_t  cid[16], csd[16];

    g_sdcard.initialized  = false;
    g_sdcard.is_sdhc      = false;
    g_sdcard.high_speed   = false;
    g_sdcard.hs_tier      = 0;
    g_sdcard.rca          = 0;
    g_sdcard.sector_count = 0;

    /* Enable internal pull-ups on CMD and DAT lines. The SD spec requires
     * the host to hold these lines high; without pull-ups, DAT0-3 float to
     * 0 and every data read returns zeros. */
    apply_pull();

    /* Start SDIO bus at ~300 kHz */
    rp2350_sdio_init(rp2350_sdio_get_timing(SDIO_INITIALIZE));

    /* Pad tuning experiments against the recurring high-speed-tier CRC
     * errors documented throughout this file (2026-12). Both CMD and CLK
     * have an inline 24ohm series resistor on this board (confirmed
     * 2026-12), already damping those two lines in hardware; every CRC
     * failure seen has been on a data read (D0-D3), never a CMD or CLK-
     * timing failure, so pad tuning should only ever touch D0-D3,
     * overriding CMD/CLK back to the library's defaults right after (each
     * GPIO's pad control is its own register; rp2350_sdio_set_pads() sets
     * CMD and D0-D3 together, see apply_pads() in sdio_rp2350.cpp -- CLK
     * is separate via clk_drive/clk_slew, left untouched below).
     *
     * One variable at a time first, both on the whole CMD+D0-D3 group:
     * - Slow slew (SLOW instead of default FAST): didn't fix the CRC
     *   errors (same sectors still failed, recovered on retry as always).
     *   Reverted.
     * - Drive strength 4mA, then 2mA (default 8mA), slew FAST: also no
     *   measurable difference either way on the CRC errors.
     *
     * (A CMD55/ACMD41 response-timeout burst was seen during the slow-slew
     * test and first blamed on the pad change, but checking the full
     * capture history shows that burst only ever follows a watchdog-
     * timeout reboot -- see PSRAM.c -- regardless of pad settings,
     * including runs with CMD left at its default. Not a pad regression; a
     * separate, pre-existing post-watchdog-recovery quirk.)
     *
     * A scope capture of CLK during a real CRC-error read (2026-12) showed
     * short, irregular-width pulses clustered where a single clean
     * transition should be, at no frequency matching any configured bus
     * rate -- the signature of ringing re-crossing the logic threshold
     * several times per real edge, consistent with the raw-wire ringing
     * risk this file has documented all along. A follow-up scope capture
     * at default pads (25MHz, default speed) showed CLK itself rounded and
     * only mildly ringing, so the resistor is doing real work there -- but
     * that was at default speed, not the high-speed tier where the CRC
     * errors actually happen, so CLK isn't cleared yet either.
     *
     * Current combination: D0-D3 at 4mA/FAST, CMD left at the library
     * default (8mA/FAST, its resistor already damping it), CLK at 4mA/SLOW
     * (GPIO_SLEW_RATE only has SLOW/FAST -- no true "mid" step -- so SLOW
     * is the extra margin available beyond its own resistor). */
    rp2350_sdio_pads_t pads;
    rp2350_sdio_get_pads(&pads);
    pads.drive = GPIO_DRIVE_STRENGTH_4MA;
    pads.slew = GPIO_SLEW_RATE_FAST;
    pads.clk_drive = GPIO_DRIVE_STRENGTH_4MA;
    pads.clk_slew = GPIO_SLEW_RATE_SLOW;
    rp2350_sdio_set_pads(&pads);

    /* rp2350_sdio_set_pads() above sets CMD and D0-D3 together (see
     * apply_pads() in sdio_rp2350.cpp); override CMD back to the library
     * default right after -- each GPIO's pad control is its own register. */
    gpio_set_drive_strength(SDIO_CMD, GPIO_DRIVE_STRENGTH_8MA);
    gpio_set_slew_rate(SDIO_CMD, GPIO_SLEW_RATE_FAST);

    sleep_ms(2);

    /* CMD0 -> CMD8 handshake, retry up to 5 times */
    st = SDIO_ERR_RESPONSE_TIMEOUT;
    for (int i = 0; i < 5; i++) {
        rp2350_sdio_command(SD_CMD0, 0, NULL, 0, SDIO_FLAG_NO_LOGMSG);
        sleep_ms(1);
        reply = 0;
        st = rp2350_sdio_command_u32(SD_CMD8, 0x1AAu, &reply, SDIO_FLAG_NO_LOGMSG);
        if (st == SDIO_OK && reply == 0x1AAu) break;
        printf("sdcard_init: CMD8 attempt %d st=%d reply=0x%08lx\n", i, (int)st, (unsigned long)reply);
        sleep_ms(5);
    }
    if (st != SDIO_OK || reply != 0x1AAu) {
        printf("sdcard_init: CMD8 failed st=%d reply=0x%08lx\n", (int)st, (unsigned long)reply);
        return SDIO_RC_EIO;
    }

    /* ACMD41: wait for card to become ready (busy bit clears). Individual
     * command failures are retried until the deadline -- some cards need a
     * moment right after CMD8 and time out the first CMD55. */
    uint32_t ocr = 0;
    uint32_t deadline = to_ms_since_boot(get_absolute_time()) + 2000;
    for (;;) {
        if (to_ms_since_boot(get_absolute_time()) > deadline) {
            printf("sdcard_init: ACMD41 timeout ocr=0x%08lx last_st=%d\n",
                   (unsigned long)ocr, (int)st);
            return SDIO_RC_ETIMEDOUT;
        }
        st = rp2350_sdio_command_u32(SD_CMD55, 0, &reply, 0);
        if (st != SDIO_OK) {
            printf("sdcard_init: CMD55 (pre-ACMD41) st=%d, retrying\n", (int)st);
            sleep_ms(10);
            continue;
        }
        st = rp2350_sdio_command_u32(SD_ACMD41, SDIO_CARD_OCR_MODE, &ocr,
                SDIO_FLAG_NO_CRC | SDIO_FLAG_NO_CMD_TAG);
        if (st != SDIO_OK) {
            printf("sdcard_init: ACMD41 st=%d, retrying\n", (int)st);
            sleep_ms(10);
            continue;
        }
        if (ocr & (1u << 31)) break;
    }

    g_sdcard.is_sdhc = (ocr & (1u << 30)) != 0; /* CCS bit */
    printf("sdcard_init: ocr=0x%08lx is_sdhc=%d\n", (unsigned long)ocr, (int)g_sdcard.is_sdhc);

    /* CMD2: get CID */
    if (rp2350_sdio_command(SD_CMD2, 0, cid, 16,
            SDIO_FLAG_NO_CRC | SDIO_FLAG_NO_CMD_TAG) != SDIO_OK) {
        printf("sdcard_init: CMD2 failed\n");
        return SDIO_RC_EIO;
    }
    printf("sdcard_init: CID MID=0x%02x OID=%c%c PNM=%c%c%c%c%c PRV=%d.%d\n",
           cid[0],
           cid[1], cid[2],
           cid[3], cid[4], cid[5], cid[6], cid[7],
           (cid[8] >> 4) & 0xF, cid[8] & 0xF);
    printf("sdcard_init: CID raw:");
    for (int i = 0; i < 16; i++) printf(" %02x", cid[i]);
    printf("\n");

    /* CMD3: get relative card address */
    if (rp2350_sdio_command_u32(SD_CMD3, 0, &reply, 0) != SDIO_OK) {
        printf("sdcard_init: CMD3 failed\n");
        return SDIO_RC_EIO;
    }
    g_sdcard.rca = reply & 0xFFFF0000u;
    printf("sdcard_init: rca=0x%08lx CMD3_status=0x%04lx\n",
           (unsigned long)g_sdcard.rca, (unsigned long)(reply & 0xFFFF));

    /* CMD9: get CSD -> sector count */
    if (rp2350_sdio_command(SD_CMD9, g_sdcard.rca, csd, 16,
            SDIO_FLAG_NO_CRC | SDIO_FLAG_NO_CMD_TAG) != SDIO_OK) {
        printf("sdcard_init: CMD9 failed\n");
        return SDIO_RC_EIO;
    }
    g_sdcard.sector_count = parse_sector_count(csd);
    printf("sdcard_init: CSD ver=%d TRAN_SPEED=0x%02x CCCL=0x%03x sectors=%lu\n",
           (csd[0] >> 6) & 3, csd[3],
           ((uint32_t)(csd[4] << 4) | (csd[5] >> 4)),
           (unsigned long)g_sdcard.sector_count);
    printf("sdcard_init: CSD raw:");
    for (int i = 0; i < 16; i++) printf(" %02x", csd[i]);
    printf("\n");

    /* CMD7: select card */
    if (rp2350_sdio_command_u32(SD_CMD7, g_sdcard.rca, &reply, 0) != SDIO_OK) {
        printf("sdcard_init: CMD7 failed\n");
        return SDIO_RC_EIO;
    }
    printf("sdcard_init: CMD7 reply=0x%08lx\n", (unsigned long)reply);

    /* ACMD42: disconnect internal 50 kOhm pull-up on DAT3/CD */
    if (rp2350_sdio_command_u32(SD_CMD55, g_sdcard.rca, &reply, 0) != SDIO_OK) {
        printf("sdcard_init: CMD55 (pre-ACMD42) failed\n");
        return SDIO_RC_EIO;
    }
    if (rp2350_sdio_command_u32(SD_ACMD42, 0, &reply, 0) != SDIO_OK) {
        printf("sdcard_init: ACMD42 failed\n");
        return SDIO_RC_EIO;
    }
    printf("sdcard_init: ACMD42 reply=0x%08lx\n", (unsigned long)reply);

    /* ACMD6: switch to 4-bit bus width */
    if (rp2350_sdio_command_u32(SD_CMD55, g_sdcard.rca, &reply, 0) != SDIO_OK) {
        printf("sdcard_init: CMD55 (pre-ACMD6) failed\n");
        return SDIO_RC_EIO;
    }
    printf("sdcard_init: CMD55 reply=0x%08lx (APP_CMD=%d)\n",
           (unsigned long)reply, (int)((reply >> 5) & 1));
    if (rp2350_sdio_command_u32(SD_ACMD6, 2, &reply, 0) != SDIO_OK) {
        printf("sdcard_init: ACMD6 failed\n");
        return SDIO_RC_EIO;
    }
    printf("sdcard_init: ACMD6 reply=0x%08lx (ILLEGAL_CMD=%d)\n",
           (unsigned long)reply, (int)((reply >> 22) & 1));

    /* CMD16: explicitly set block length to 512 bytes (required for SDSC cards) */
    if (rp2350_sdio_command_u32(SD_CMD16, 512, &reply, 0) != SDIO_OK) {
        printf("sdcard_init: CMD16 failed\n");
        return SDIO_RC_EIO;
    }
    printf("sdcard_init: CMD16 reply=0x%08lx\n", (unsigned long)reply);

    /* Switch the bus up to SDIO_DEFAULT_SPEED now that CMD0-CMD16 have
     * finished at the safe 300 kHz initialization clock. */
    rp2350_sdio_init(rp2350_sdio_get_timing(SDIO_DEFAULT_SPEED));
    sleep_ms(1);

    printf("sdcard_init: GPIO after ACMD6/CMD16: CLK=%d CMD=%d D0=%d D1=%d D2=%d D3=%d\n",
           (int)gpio_get(SDIO_CLK), (int)gpio_get(SDIO_CMD),
           (int)gpio_get(SDIO_D0), (int)gpio_get(SDIO_D1),
           (int)gpio_get(SDIO_D2), (int)gpio_get(SDIO_D3));

    /* ACMD51: read SCR register (8 bytes) -- informational only, non-fatal. */
    {
        static uint32_t scr_buf[2] __attribute__((aligned(4)));
        scr_buf[0] = scr_buf[1] = 0;
        sdio_status_t scr_st = SDIO_ERR_INVALID_PARAM;
        if (rp2350_sdio_command_u32(SD_CMD55, g_sdcard.rca, &reply, 0) == SDIO_OK &&
            rp2350_sdio_command_u32(51, 0, &reply, SDIO_FLAG_STOP_CLK) == SDIO_OK) {
            scr_st = rp2350_sdio_rx_start((uint8_t *)scr_buf, 1, 8);
            if (scr_st == SDIO_OK) {
                do { scr_st = rp2350_sdio_rx_poll(NULL); } while (scr_st == SDIO_BUSY);
            }
            rp2350_sdio_stop();
        }
        uint8_t *s = (uint8_t *)scr_buf;
        printf("sdcard_init: SCR st=%d raw: %02x %02x %02x %02x %02x %02x %02x %02x\n",
               (int)scr_st, s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7]);
        if (scr_st != SDIO_OK && scr_st != SDIO_ERR_DATA_CRC) {
            printf("sdcard_init: SCR read hard-failed st=%d (non-fatal)\n", (int)scr_st);
        }
    }

    g_sdcard.initialized = true;

    /* Negotiate CMD6 high-speed mode as part of normal bring-up, at a
     * downclocked rate (see SDIO_HIGHSPEED_DOWNCLOCK_HZ) after a real file
     * read showed persistent CRC errors at the full 50MHz nominal rate on
     * this board's wiring (2026-12). Fails closed: sdcard_enable_high_speed()
     * leaves the bus at SDIO_DEFAULT_SPEED and init still succeeds if the
     * card doesn't support it or the switch/verify fails; sdcard_readblocks()
     * separately falls back the same way if a read later exhausts its
     * retries even at the downclocked rate.
     *
     * NOTE for a future low-power/powman wake tier (see project power-mode
     * notes): this always pushes the bus to the faster mode. A power-
     * constrained wake path that only needs a few sectors (e.g. a bookmark
     * read before going back to sleep) may prefer to skip this and stay at
     * the slower SDIO_DEFAULT_SPEED -- the higher clock draws more current
     * while running, and for a tiny transfer the negotiation overhead
     * itself (two CMD6 round trips plus a verify read) can cost more than
     * it saves. Worth a parameter here, or a separate low-power init path,
     * if/when that tier gets built -- not needed yet. */
    sdcard_enable_high_speed();

    return 0;
}

/* Downclocked CMD6 experiment (2026-12, see project notes): a real file
 * read hit persistent CRC errors at nominal 50 MHz high-speed on this
 * board's raw wiring, even though a controlled A/B test over 2MB of raw
 * sectors came back clean. Before giving up the high-speed *sampling
 * scheme* entirely (which is what actually fixed the old 25MHz CRC errors
 * -- see sdio_rp2350_config.h -- not clock speed by itself), try it at a
 * lower clock first: CMD6 still switches the card into its real high-speed
 * mode, but the bus runs well under the 50MHz nominal rate, trading some
 * throughput for margin against the ringing. rp2350_sdio_get_timing_hz()
 * can't do this -- it always clears use_high_speed (see sdio_rp2350.cpp) --
 * so this builds the timing struct by hand from the HIGHSPEED preset. */
/* Cascade of progressively safer rates to try after CMD6, instead of a
 * single fixed downclock -- all three still use the correct high-speed
 * *sampling scheme* (via sdio_highspeed_timing_at() below), never the
 * default-speed protocol, until the last tier is also exhausted.
 *
 * These values aren't tied to any particular sys_clk_hz -- the overclock
 * target has moved more than once while chasing both SDIO margin and
 * PSRAM/boot stability (see nt35510_init()), and sdio_highspeed_timing_at()'s
 * ceiling-rounding handles whatever the actual sys_clk_hz is safely either
 * way (never overshoots the requested rate, just lands on the nearest
 * achievable divider at or under it). */
static const uint32_t SDIO_HIGHSPEED_TIERS_HZ[] = { 43000000u, 32250000u, 21500000u };
#define SDIO_HIGHSPEED_TIER_COUNT \
    (sizeof(SDIO_HIGHSPEED_TIERS_HZ) / sizeof(SDIO_HIGHSPEED_TIERS_HZ[0]))

static rp2350_sdio_timing_t sdio_highspeed_timing_at(uint32_t data_hz) {
    rp2350_sdio_timing_t t = rp2350_sdio_get_timing(SDIO_HIGHSPEED);
    /* Round the divider down, then bump it up by one if that would run
     * faster than requested -- a request here is a ceiling, same as the
     * library's own divide_clockrate(..., strict=true) (sdio_rp2350.cpp).
     * A plain truncating divide silently rounds the *rate* up (smaller
     * divider = higher clock) whenever data_hz doesn't evenly divide
     * sys_clk_hz, defeating the whole point of downclocking for margin. */
    uint32_t div = t.sys_clk_hz / data_hz;
    if (div == 0 || t.sys_clk_hz / div > data_hz) div++;
    if (div < (uint32_t)SDIO_MIN_HS_DATA_CLK_DIVIDER) div = SDIO_MIN_HS_DATA_CLK_DIVIDER;
    if (div > (uint32_t)SDIO_MAX_HS_DATA_CLK_DIVIDER) div = SDIO_MAX_HS_DATA_CLK_DIVIDER;
    t.data_clk_divider = (int)div;
    t.target_hz = t.sys_clk_hz / div;
    return t;
}

/* ── low-level block transfer ────────────────────────────────────────── */
static int sdcard_readblocks_once(uint32_t sector, uint8_t *buf, uint32_t count, bool dump) {
    uint32_t reply;
    uint8_t  cmd     = (count == 1) ? SD_CMD17 : SD_CMD18;
    uint32_t address = g_sdcard.is_sdhc ? sector : sector * 512u;

    /* SDIO_FLAG_STOP_CLK: halt the clock right after the command response,
     * so the card can't start its data block before the rx state machine is
     * actually watching D0 for the start bit (see modsdio.c's original
     * comment for the full race explanation). */
    sdio_status_t st;
    st = rp2350_sdio_command_u32(cmd, address, &reply, SDIO_FLAG_STOP_CLK);
    if (st != SDIO_OK) {
        note_status(st);
        if (g_verbose) {
            printf("readblocks: CMD%d failed st=%d sector=%lu\n",
                   (count == 1) ? 17 : 18, (int)st, (unsigned long)sector);
        }
        return SDIO_RC_EIO;
    }

    /* RXSTALL is sticky: set whenever the data SM blocked on a full RX FIFO,
     * i.e. the RX DMA fell behind (the SM drives CLK by side-set, so a stall
     * stops the clock rather than dropping nibbles). Order: cleared here;
     * rx_start's pio_sm_init clears it again *before* enabling the SM;
     * sampled after the poll loop, before rp2350_sdio_stop() or any retry
     * (each attempt is counted separately). */
    const uint32_t rxstall = 1u << (PIO_FDEBUG_RXSTALL_LSB + SDIO_SM);
    SDIO_PIO->fdebug = rxstall;
    st = rp2350_sdio_rx_start(buf, count, SDIO_BLOCK_SIZE);
    if (st == SDIO_OK) {
        do { st = rp2350_sdio_rx_poll(NULL); } while (st == SDIO_BUSY);
        if (SDIO_PIO->fdebug & rxstall) {
            g_stats.rx_stall_xfers++;
            if (st != SDIO_OK) g_stats.rx_stall_failed++;
        }
    } else if (g_verbose) {
        printf("readblocks: rx_start failed st=%d\n", (int)st);
    }
    rp2350_sdio_stop();

    if (st != SDIO_OK) {
        note_status(st);
        /* A failed CMD18 leaves the card mid-stream; abort it so a retry
         * starts from a clean card state. */
        if (count > 1)
            rp2350_sdio_command_u32(SD_CMD12, 0, &reply, 0);
        if (g_verbose) {
            printf("readblocks: st=%d sector=%lu\n", (int)st, (unsigned long)sector);
        }
        if (dump && g_verbose) {
            for (int i = 0; i < SDIO_BLOCK_SIZE; i++) {
                if (i % 16 == 0) printf("\n%03x:", i);
                printf(" %02x", buf[i]);
            }
            printf("\n");
        }
        return SDIO_RC_EIO;
    }

    if (count > 1)
        rp2350_sdio_command_u32(SD_CMD12, 0, &reply, 0);

    return 0;
}

/* Every real-world SD host retries failed reads -- occasional transient CRC
 * errors are expected, especially on raw-wire connections. */
#define SD_READ_ATTEMPTS 3
static bool g_no_downshift = false;
void sdio_sdcard_set_no_downshift(bool on) { g_no_downshift = on; }
bool sdio_sdcard_set_verbose(bool on) { bool was = g_verbose; g_verbose = on; return was; }
static int sdcard_readblocks(uint32_t sector, uint8_t *buf, uint32_t count) {
    int rc = SDIO_RC_EIO;
    g_stats.reads++;
    g_stats.read_blocks += count;
    for (int attempt = 0; attempt < SD_READ_ATTEMPTS; attempt++) {
        rc = sdcard_readblocks_once(sector, buf, count,
                                     attempt == SD_READ_ATTEMPTS - 1);
        if (rc == 0) {
            if (attempt > 0 && g_verbose)
                printf("readblocks: sector %lu OK on attempt %d\n",
                       (unsigned long)sector, attempt + 1);
            return 0;
        }
        if (attempt < SD_READ_ATTEMPTS - 1)
            g_stats.read_retries++;
    }
    if (g_no_downshift) {       /* stress tests: count failures at the current speed */
        g_stats.read_fails++;
        return rc;
    }

    /* All high-speed attempts failed identically (real CRC mismatches, not a
     * one-off) -- this is exactly the raw-wire ringing risk documented in
     * sdio_rp2350_config.h, just surfacing on a real file/sector instead of
     * the controlled A/B test's range. Step down through the remaining,
     * safer SDIO_HIGHSPEED_TIERS_HZ entries (still the correct high-speed
     * sampling scheme, just slower) before finally giving up on high speed
     * altogether and dropping to true SDIO_DEFAULT_SPEED; stay at whichever
     * tier works for the rest of the session instead of re-risking the same
     * wall on every subsequent read. */
    while (g_sdcard.high_speed) {
        if ((size_t)(g_sdcard.hs_tier + 1) >= SDIO_HIGHSPEED_TIER_COUNT) break;

        g_sdcard.hs_tier++;
        rp2350_sdio_timing_t t = sdio_highspeed_timing_at(SDIO_HIGHSPEED_TIERS_HZ[g_sdcard.hs_tier]);
        printf("readblocks: sector %lu failed at high speed after %d attempts, "
               "dropping to %lu kHz\n",
               (unsigned long)sector, SD_READ_ATTEMPTS, (unsigned long)(t.target_hz / 1000u));
        rp2350_sdio_set_timing(t);

        for (int attempt = 0; attempt < SD_READ_ATTEMPTS; attempt++) {
            rc = sdcard_readblocks_once(sector, buf, count,
                                         attempt == SD_READ_ATTEMPTS - 1);
            if (rc == 0) {
                printf("readblocks: sector %lu OK at %lu kHz on attempt %d\n",
                       (unsigned long)sector, (unsigned long)(t.target_hz / 1000u), attempt + 1);
                return 0;
            }
            if (attempt < SD_READ_ATTEMPTS - 1)
                g_stats.read_retries++;
        }
    }

    if (g_sdcard.high_speed) {
        printf("readblocks: sector %lu failed at lowest high-speed tier, "
               "falling back to default speed\n",
               (unsigned long)sector);
        rp2350_sdio_set_timing(rp2350_sdio_get_timing(SDIO_DEFAULT_SPEED));
        g_sdcard.high_speed = false;

        for (int attempt = 0; attempt < SD_READ_ATTEMPTS; attempt++) {
            rc = sdcard_readblocks_once(sector, buf, count,
                                         attempt == SD_READ_ATTEMPTS - 1);
            if (rc == 0) {
                printf("readblocks: sector %lu OK at default speed on attempt %d\n",
                       (unsigned long)sector, attempt + 1);
                return 0;
            }
            if (attempt < SD_READ_ATTEMPTS - 1)
                g_stats.read_retries++;
        }
    }

    g_stats.read_fails++;
    return rc;
}

/* After a write the card can stay busy programming (DAT0 held low); CMD13
 * is legal in every state, so poll it until the card is back in the
 * transfer state and READY_FOR_DATA. */
#define SD_READY_TIMEOUT_US 1000000

static bool sd_wait_ready(uint32_t timeout_us) {
    uint32_t start = time_us_32();
    do {
        uint32_t reply;
        if (rp2350_sdio_command_u32(SD_CMD13, g_sdcard.rca, &reply, SDIO_FLAG_NO_LOGMSG) == SDIO_OK) {
            /* R1: CURRENT_STATE = bits 12:9 (4 = tran), READY_FOR_DATA = bit 8 */
            if ((reply & (1u << 8)) && ((reply >> 9) & 0xF) == 4) {
                return true;
            }
        }
    } while ((uint32_t)(time_us_32() - start) < timeout_us);
    return false;
}

/* ── CMD6 (SWITCH_FUNC) / high-speed mode ────────────────────────────────
 * Ported from modsdio.c's sdcard_cmd6()/sdcard_enable_high_speed() -- see
 * that file's CLAUDE.md discussion for the full derivation. CMD6's response
 * is a 64-byte status block read over the data line, not a normal R1 reply:
 *   byte 13 bit 1       = group-1 function 1 (high speed) is supported
 *   byte 16 low nibble  = group-1 function CURRENTLY selected (1 = high speed)
 * Those offsets come from the SD Physical Layer spec, not vendored here, so
 * enable_high_speed() below does a real test read at the new timing before
 * committing to it rather than trusting the parsed bytes alone -- if the
 * offsets are wrong, this fails closed (reverts, returns false) instead of
 * silently running the bus at a timing the card never actually agreed to. */
#define SD_CMD6_ARG(mode, g1) (((uint32_t)(mode) << 31) | 0x00FFFFF0u | (uint32_t)(g1))

static uint8_t g_cmd6_status[64] __attribute__((aligned(4)));

static bool sdcard_cmd6(uint32_t arg) {
    uint32_t reply;
    if (rp2350_sdio_command_u32(SD_CMD6, arg, &reply, SDIO_FLAG_STOP_CLK) != SDIO_OK) {
        return false;
    }
    if (rp2350_sdio_rx_start(g_cmd6_status, 1, 64) != SDIO_OK) {
        rp2350_sdio_stop();
        return false;
    }
    sdio_status_t st;
    do { st = rp2350_sdio_rx_poll(NULL); } while (st == SDIO_BUSY);
    rp2350_sdio_stop();
    return st == SDIO_OK;
}

static bool sdcard_enable_high_speed(void) {
    if (!g_sdcard.initialized) return false;

    rp2350_sdio_clock_info_t before;
    rp2350_sdio_get_clock_info(&before);

    if (!sd_wait_ready(SD_READY_TIMEOUT_US)) {
        if (g_verbose) printf("enable_high_speed: card not ready\n");
        return false;
    }

    /* Check mode: does the card claim to support high speed at all? */
    if (!sdcard_cmd6(SD_CMD6_ARG(0, 1)) || !(g_cmd6_status[13] & 0x02)) {
        if (g_verbose) printf("enable_high_speed: not supported by card\n");
        return false;
    }

    /* Set mode: actually select it. */
    if (!sdcard_cmd6(SD_CMD6_ARG(1, 1)) || (g_cmd6_status[16] & 0x0F) != 1) {
        if (g_verbose) printf("enable_high_speed: switch command failed\n");
        return false;
    }

    /* Functional check, not just a status-byte trust -- block 0 always
     * exists and reading it is non-destructive. Single-attempt low-level
     * read (not the retrying, stats-counted sdcard_readblocks): a failure
     * here means try the next, safer tier, not revert straight to
     * default-speed protocol. */
    uint32_t verify_buf[SDIO_BLOCK_SIZE / 4] __attribute__((aligned(4)));
    for (size_t tier = 0; tier < SDIO_HIGHSPEED_TIER_COUNT; tier++) {
        rp2350_sdio_timing_t t = sdio_highspeed_timing_at(SDIO_HIGHSPEED_TIERS_HZ[tier]);
        rp2350_sdio_set_timing(t);

        if (sdcard_readblocks_once(0, (uint8_t *)verify_buf, 1, false) == 0) {
            g_sdcard.high_speed = true;
            g_sdcard.hs_tier = (int)tier;
            if (g_verbose) printf("enable_high_speed: switched to high-speed mode (%lu kHz)\n",
                (unsigned long)(t.target_hz / 1000u));
            return true;
        }

        if (g_verbose) {
            printf("enable_high_speed: tier %lu kHz test read failed\n",
                (unsigned long)(t.target_hz / 1000u));
        }
    }

    if (g_verbose) printf("enable_high_speed: all tiers failed, reverting\n");
    rp2350_sdio_set_timing(rp2350_sdio_get_timing_hz(before.target_hz));
    return false;
}

static int sdcard_writeblocks_once(uint32_t sector, const uint8_t *buf, uint32_t count) {
    uint32_t reply;
    uint8_t  cmd     = (count == 1) ? SD_CMD24 : SD_CMD25;
    uint32_t address = g_sdcard.is_sdhc ? sector : sector * 512u;

    if (!sd_wait_ready(SD_READY_TIMEOUT_US)) {
        note_status(SDIO_ERR_STOP_TIMEOUT);
        if (g_verbose) {
            printf("writeblocks: card not ready before write, sector=%lu\n",
                   (unsigned long)sector);
        }
        return SDIO_RC_EIO;
    }

    sdio_status_t st = rp2350_sdio_command_u32(cmd, address, &reply, SDIO_FLAG_STOP_CLK);
    if (st != SDIO_OK) {
        note_status(st);
        return SDIO_RC_EIO;
    }
    st = rp2350_sdio_tx_start(buf, count, SDIO_BLOCK_SIZE);
    if (st == SDIO_OK) {
        do { st = rp2350_sdio_tx_poll(NULL); } while (st == SDIO_BUSY);
    }
    rp2350_sdio_stop();

    if (st != SDIO_OK) {
        note_status(st);
        rp2350_sdio_command_u32(SD_CMD12, 0, &reply, SDIO_FLAG_NO_LOGMSG);
        sd_wait_ready(SD_READY_TIMEOUT_US);
        if (g_verbose) {
            printf("writeblocks: st=%d sector=%lu\n", (int)st, (unsigned long)sector);
        }
        return SDIO_RC_EIO;
    }

    if (count > 1) {
        rp2350_sdio_command_u32(SD_CMD12, 0, &reply, 0);
        if (!sd_wait_ready(SD_READY_TIMEOUT_US)) {
            note_status(SDIO_ERR_STOP_TIMEOUT);
            if (g_verbose) {
                printf("writeblocks: card still busy after stop, sector=%lu\n",
                       (unsigned long)sector);
            }
            return SDIO_RC_EIO;
        }
    }

    return 0;
}

/* Retry wrapper, mirroring sdcard_readblocks. */
#define SD_WRITE_ATTEMPTS 3
static int sdcard_writeblocks(uint32_t sector, const uint8_t *buf, uint32_t count) {
    int rc = SDIO_RC_EIO;
    g_stats.writes++;
    g_stats.write_blocks += count;
    for (int attempt = 0; attempt < SD_WRITE_ATTEMPTS; attempt++) {
        rc = sdcard_writeblocks_once(sector, buf, count);
        if (rc == 0) {
            if (attempt > 0 && g_verbose)
                printf("writeblocks: sector %lu OK on attempt %d\n",
                       (unsigned long)sector, attempt + 1);
            return 0;
        }
        if (attempt < SD_WRITE_ATTEMPTS - 1)
            g_stats.write_retries++;
    }
    g_stats.write_fails++;
    return rc;
}

/* ── bus quiescing ─────────────────────────────────────────────────────
 * The SDIO RX/TX DMA channels share the DMA engine with everything else.
 * A long-running DMA from slow memory (e.g. the panel streaming from
 * uncached PSRAM, ~160 ns per word) delays the SDIO channel enough to
 * overflow/underflow its PIO FIFO at 43 MHz -> CRC errors. The application
 * overrides this weak hook to pause such transfers for the duration of each
 * SD transfer (on=true before, on=false after). */
__attribute__((weak)) void sdio_bus_quiesce(bool on) { (void)on; }

/* ── public API (see SDIO.h) ─────────────────────────────────────────── */
bool sdio_sdcard_init(void) {
    sdio_mp_print("sdio_sdcard_init: starting SD card init", 0, 0);
    return sdcard_init() == 0;
}

int sdio_sdcard_read_blocks(uint32_t sector, uint8_t *buf, uint32_t count) {
    sdio_bus_quiesce(true);
    int rc = sdcard_readblocks(sector, buf, count);
    sdio_bus_quiesce(false);
    return rc;
}

int sdio_sdcard_write_blocks(uint32_t sector, const uint8_t *buf, uint32_t count) {
    sdio_bus_quiesce(true);
    int rc = sdcard_writeblocks(sector, buf, count);
    sdio_bus_quiesce(false);
    return rc;
}

uint32_t sdio_sdcard_sector_count(void) {
    return g_sdcard.sector_count;
}

bool sdio_sdcard_enable_high_speed(void) {
    return sdcard_enable_high_speed();
}

void sdio_sdcard_get_stats(sdio_sdcard_stats_t *out) {
    *out = g_stats;
}

void sdio_sdcard_reset_stats(void) {
    memset(&g_stats, 0, sizeof(g_stats));
}

/* ── CMD17 vs CMD18 multiblock benchmark ──────────────────────────────────
 * Both buffers are plain on-chip SRAM, never PSRAM -- the point of this
 * test is throughput/correctness of the SDIO transfer itself, so the
 * PSRAM-write-stall issue diskio.c's staging buffer now works around
 * doesn't belong in the measurement. */
#define SDIO_BENCH_TOTAL_SECTORS 256
#define SDIO_BENCH_MAX_CHUNK     64
static uint8_t s_bench_buf[SDIO_BENCH_MAX_CHUNK * SDIO_BLOCK_SIZE] __attribute__((aligned(4)));
static uint8_t s_bench_ref[SDIO_BLOCK_SIZE] __attribute__((aligned(4)));

void sdio_sdcard_benchmark_multiblock(uint32_t start_sector) {
    if (!g_sdcard.initialized) {
        printf("sdio_sdcard_benchmark_multiblock: card not initialized\n");
        return;
    }

    static const uint32_t ns[] = { 1, 2, 4, 8, 16, 32, 64 };
    for (size_t i = 0; i < sizeof(ns) / sizeof(ns[0]); i++) {
        uint32_t n = ns[i];
        sdio_sdcard_stats_t before, after;
        sdio_sdcard_get_stats(&before);

        uint64_t t0 = time_us_64();
        uint32_t sector = start_sector;
        uint32_t remaining = SDIO_BENCH_TOTAL_SECTORS;
        bool ok = true;
        while (remaining > 0) {
            uint32_t chunk = remaining < n ? remaining : n;
            if (sdio_sdcard_read_blocks(sector, s_bench_buf, chunk) != 0) {
                ok = false;
                break;
            }
            sector += chunk;
            remaining -= chunk;
        }
        uint64_t elapsed_us = time_us_64() - t0;

        sdio_sdcard_get_stats(&after);
        uint32_t bytes = SDIO_BENCH_TOTAL_SECTORS * SDIO_BLOCK_SIZE;
        double kbps = elapsed_us ? ((double)bytes / 1024.0) / ((double)elapsed_us / 1e6) : 0.0;
        printf("sdio bench: N=%2lu %s %llu us, %.1f KB/s, crc=%lu retries=%lu fails=%lu\n",
               (unsigned long)n, ok ? "ok  " : "FAIL",
               (unsigned long long)elapsed_us, kbps,
               (unsigned long)(after.crc_errors - before.crc_errors),
               (unsigned long)(after.read_retries - before.read_retries),
               (unsigned long)(after.read_fails - before.read_fails));
    }

    /* Correctness check: one CMD18 read of SDIO_BENCH_MAX_CHUNK sectors, vs
     * the same sectors read back one at a time via CMD17, byte-for-byte. */
    if (sdio_sdcard_read_blocks(start_sector, s_bench_buf, SDIO_BENCH_MAX_CHUNK) != 0) {
        printf("sdio bench: multiblock verify read failed\n");
        return;
    }
    bool mismatch = false;
    for (uint32_t i = 0; i < SDIO_BENCH_MAX_CHUNK; i++) {
        if (sdio_sdcard_read_blocks(start_sector + i, s_bench_ref, 1) != 0) {
            printf("sdio bench: single-block verify read failed at sector %lu\n",
                   (unsigned long)(start_sector + i));
            mismatch = true;
            break;
        }
        if (memcmp(s_bench_buf + i * SDIO_BLOCK_SIZE, s_bench_ref, SDIO_BLOCK_SIZE) != 0) {
            printf("sdio bench: data mismatch at sector %lu (multiblock vs single)\n",
                   (unsigned long)(start_sector + i));
            mismatch = true;
        }
    }
    if (!mismatch) {
        printf("sdio bench: multiblock data verified identical to single-sector reads (%d sectors)\n",
               SDIO_BENCH_MAX_CHUNK);
    }
}
