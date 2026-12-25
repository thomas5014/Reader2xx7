// Host equivalence test for the entropy-decoder / input options in jpeg.inl
// (JPEG_MCU_FUSED, JPEG_MCU_STRDZERO, JPEG_MCU_ZZSRAM, JPEG_INPUT_KIND 2).
// Decodes every file given on the command line with the original code paths
// and with each option combination, at several scale options, and compares
// return codes, error codes, callback geometry and every output pixel.
//
// Built for the same 32-bit bit reservoir and byte-wise MOTOLONG as the
// RP2350 (JPEG_FORCE_32BIT), portable C paths (NO_SIMD):
//   cc -arch x86_64 -O2 -w -o /tmp/jet tools/jpeg_entropy_test.c
// On the host JPEG_ZERO128 is memset and JPEGFFBytes is the C fallback; the
// Arm instruction sequences are checked on the device (jent / jdet output).
#define __LINUX__
#define NO_SIMD
#define JPEG_FORCE_32BIT
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../src/jpegdec/JPEGDEC.h"

static int g_word;                      // JPEG_INPUT_KIND, switched at run time
#define JPEG_INPUT_KIND (g_word ? 2 : 0)
#define JPEG_MCU_BODIES
#define JPEG_INPUT_BODIES
#define JPEG_WANT_FUSED 1
typedef int (*mcu_fn_t)(JPEGIMAGE *, int, int *);
static mcu_fn_t s_mcu;
static void gmd(JPEGIMAGE *p);
#define JPEG_DECODEMCU s_mcu
#define JPEG_GETMOREDATA gmd
#include "../src/jpegdec/jpeg.inl"

static void gmd(JPEGIMAGE *p) { if (g_word) JPEGGetMoreData_body(p, 1); else JPEGGetMoreData_body(p, 0); }
#define MCU_DEF(n) static int mcu_##n(JPEGIMAGE *p, int i, int *d) { \
    return JPEGDecodeMCU_body(p, i, d, ((n) >> 2) & 1, ((n) >> 1) & 1, (n) & 1); }
MCU_DEF(0) MCU_DEF(1) MCU_DEF(2) MCU_DEF(3) MCU_DEF(4) MCU_DEF(5) MCU_DEF(6) MCU_DEF(7)
static const mcu_fn_t k_mcu[8] = { mcu_0, mcu_1, mcu_2, mcu_3, mcu_4, mcu_5, mcu_6, mcu_7 };

#define MAXW 4096
#define MAXH 4096
typedef struct { uint16_t *px; int w, h, calls; uint32_t sig; } frame_t;
static frame_t *g_fr;

static int draw(JPEGDRAW *d) {
    frame_t *f = g_fr;
    f->calls++;
    f->sig = f->sig * 31u + (uint32_t)(d->x * 7 + d->y * 13 + d->iWidth * 17 + d->iHeight * 19 + d->iWidthUsed);
    for (int r = 0; r < d->iHeight; r++) {
        int y = d->y + r;
        if (y < 0 || y >= MAXH) continue;
        for (int c = 0; c < d->iWidthUsed && d->x + c < MAXW; c++)
            f->px[y * MAXW + d->x + c] = d->pPixels[r * d->iWidth + c];
    }
    return 1;
}

typedef struct { int open_ok, dec_ok, err, w, h; } res_t;

// The original decoder reads past the end of JPEGIMAGE on truncated input
// (the bit-reservoir pointer runs off ucFileBuf; see ASan). Zeroed padding
// behind the struct makes those reads deterministic, so the comparison
// stays meaningful for such files.
static struct { JPEGIMAGE img; uint8_t pad[1 << 20]; } s_img_pad;
#define img s_img_pad.img

static res_t run(uint8_t *data, int size, int opt, frame_t *f) {
    res_t r = { 0 };
    memset(&s_img_pad, 0, sizeof s_img_pad);
    memset(f->px, 0x5A, (size_t)MAXW * MAXH * 2);
    f->calls = 0; f->sig = 0;
    g_fr = f;
    r.open_ok = JPEG_openRAM(&img, data, size, draw);
    if (r.open_ok) {
        r.w = img.iWidth; r.h = img.iHeight;
        if (r.w <= MAXW && r.h <= MAXH)
            r.dec_ok = JPEG_decode(&img, 0, 0, opt);
        r.err = img.iError;
        JPEG_close(&img);
    } else r.err = img.iError;
    return r;
}
#undef img

int main(int argc, char **argv) {
    static const int opts[] = { 0, JPEG_SCALE_HALF, JPEG_SCALE_QUARTER, JPEG_SCALE_EIGHTH };
    frame_t ref = { malloc((size_t)MAXW * MAXH * 2) }, got = { malloc((size_t)MAXW * MAXH * 2) };
    long files = 0, runs = 0, fails = 0, decoded = 0, fused_files = 0;
    for (int a = 1; a < argc; a++) {
        FILE *fp = fopen(argv[a], "rb");
        if (!fp) { printf("cannot open %s\n", argv[a]); continue; }
        fseek(fp, 0, SEEK_END);
        long n = ftell(fp);
        fseek(fp, 0, SEEK_SET);
        uint8_t *buf = calloc(1, n + 4096); // zeroed slack: reads past the data are deterministic
        fread(buf, 1, n, fp);
        fclose(fp);
        files++;
        for (unsigned o = 0; o < sizeof opts / sizeof opts[0]; o++) {
            g_word = 0; s_mcu = k_mcu[0];
            res_t rr = run(buf, (int)n, opts[o], &ref);
            if (o == 0 && rr.dec_ok) {
                decoded++;
                int nf = 0;
                for (int i = 0; i < 4; i++) nf += cFusedSlot[i] >= 0;
                if (nf) fused_files++;
            }
            for (int v = 1; v < 16; v++) {
                g_word = v >> 3; s_mcu = k_mcu[v & 7];
                res_t rg = run(buf, (int)n, opts[o], &got);
                runs++;
                int bad = memcmp(&rr, &rg, sizeof rr) || ref.calls != got.calls || ref.sig != got.sig;
                long px_bad = 0;
                if (!bad && rr.dec_ok) {
                    for (int y = 0; y < rr.h && y < MAXH; y++)
                        px_bad += memcmp(&ref.px[y * MAXW], &got.px[y * MAXW], (size_t)(rr.w < MAXW ? rr.w : MAXW) * 2) != 0;
                    bad = px_bad != 0;
                }
                if (bad) {
                    fails++;
                    printf("MISMATCH %s opt %d variant fused=%d strd=%d zz=%d word=%d: ref ok %d/%d err %d calls %d, got ok %d/%d err %d calls %d, rows differing %ld\n",
                           argv[a], opts[o], (v >> 2) & 1, (v >> 1) & 1, v & 1, v >> 3, rr.open_ok, rr.dec_ok, rr.err,
                           ref.calls, rg.open_ok, rg.dec_ok, rg.err, got.calls, px_bad);
                }
            }
        }
        free(buf);
    }
    printf("files %ld (decoded %ld, with fused tables %ld), variant runs %ld, mismatches %ld\n",
           files, decoded, fused_files, runs, fails);
    return fails != 0;
}
