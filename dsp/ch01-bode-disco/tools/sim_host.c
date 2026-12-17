/*
 * Host simulator for Ch1 20 Hz - 20 kHz Bode Plotter (STM32F769I-DISCO).
 *
 * Drives the exact bode_engine.c 48 kHz Gordon-Smith quadrature lock-in sweep
 * through a simulated analog DUT (1st-order RC, 2nd-order RLC, 2nd-order notch,
 * or through wire) and renders the pixel-exact 800x480 ARGB8888 LCD framebuffer.
 */

#include "bode_engine.h"
#include "bode_ui.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static bode_engine_t g_eng;
static uint32_t g_fb[FB_UI_W * FB_UI_H];

typedef struct {
    double b0, b1, b2, a1, a2;
    double s1, s2;
} biquad_t;

static void dut_init_through(biquad_t *q)
{
    memset(q, 0, sizeof(*q));
    q->b0 = 1.0;
}

static void dut_init_rc(biquad_t *q, double fc, double fs)
{
    /* Bilinear 1st-order RC low-pass H(s) = 1 / (1 + s/wc) */
    memset(q, 0, sizeof(*q));
    double k = tan(M_PI * fc / fs);
    double norm = 1.0 / (1.0 + k);
    q->b0 = k * norm;
    q->b1 = k * norm;
    q->a1 = (k - 1.0) * norm;
}

static void dut_init_rlc(biquad_t *q, double fc, double Q, double fs)
{
    /* Bilinear 2nd-order RLC low-pass H(s) = 1 / (1 + s/(Q*wc) + (s/wc)^2) */
    memset(q, 0, sizeof(*q));
    double k = tan(M_PI * fc / fs);
    double k2 = k * k;
    double norm = 1.0 / (1.0 + k / Q + k2);
    q->b0 = k2 * norm;
    q->b1 = 2.0 * k2 * norm;
    q->b2 = k2 * norm;
    q->a1 = 2.0 * (k2 - 1.0) * norm;
    q->a2 = (1.0 - k / Q + k2) * norm;
}

static void dut_init_notch(biquad_t *q, double fc, double Q, double fs)
{
    memset(q, 0, sizeof(*q));
    double w0 = 2.0 * M_PI * fc / fs;
    double beta = tan(0.5 * w0 / Q);
    double b0 = 1.0 / (1.0 + beta);
    double cw = cos(w0);
    q->b0 = b0;
    q->b1 = -2.0 * b0 * cw;
    q->b2 = b0;
    q->a1 = -2.0 * b0 * cw;
    q->a2 = 2.0 * b0 - 1.0;
}

static inline double dut_step(biquad_t *q, double x)
{
    double y = q->b0 * x + q->s1;
    q->s1 = q->b1 * x - q->a1 * y + q->s2;
    q->s2 = q->b2 * x - q->a2 * y;
    return y;
}

int main(int argc, char **argv)
{
    const char *out_path = NULL;
    const char *dut_spec = "rlc:1000:2.5";
    fb_theme_t theme = FB_THEME_LIGHT;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--dut") == 0 && i + 1 < argc) {
            dut_spec = argv[++i];
        } else if (strcmp(argv[i], "--theme") == 0 && i + 1 < argc) {
            theme = (strcmp(argv[++i], "dark") == 0) ? FB_THEME_DARK : FB_THEME_LIGHT;
        }
    }
    if (!out_path) {
        fprintf(stderr, "Usage: %s --out <fb.bin> [--dut rc:1000|rlc:1000:2.5|notch:1000:10|through] [--theme light|dark]\n",
                argv[0]);
        return 1;
    }

    biquad_t dut;
    if (strncmp(dut_spec, "rc:", 3) == 0) {
        dut_init_rc(&dut, atof(dut_spec + 3), BODE_FS_HZ);
    } else if (strncmp(dut_spec, "rlc:", 4) == 0) {
        double fc = 1000.0, q = 2.5;
        sscanf(dut_spec + 4, "%lf:%lf", &fc, &q);
        dut_init_rlc(&dut, fc, q, BODE_FS_HZ);
    } else if (strncmp(dut_spec, "notch:", 6) == 0) {
        double fc = 1000.0, q = 10.0;
        sscanf(dut_spec + 6, "%lf:%lf", &fc, &q);
        dut_init_notch(&dut, fc, q, BODE_FS_HZ);
    } else {
        dut_init_through(&dut);
    }

    bode_engine_init(&g_eng, 0U); /* Single-shot complete sweep */
    bode_engine_set_drive_pct(&g_eng, 25U); /* Headroom for resonant DUTs */
    bode_engine_start_sweep(&g_eng);

    int16_t rx[256 * 2];
    int16_t tx[256 * 2];
    memset(rx, 0, sizeof(rx));
    memset(tx, 0, sizeof(tx));

    /* Run full 81-point lock-in sweep */
    for (uint32_t blk = 0; blk < 2000U && g_eng.running; blk++) {
        /* Feed previous TX through simulated DUT into RX (L=Ref, R=DUT) */
        for (uint32_t i = 0; i < 256U; i++) {
            double x = (double)tx[2U * i] / 32768.0;
            double y = dut_step(&dut, x);
            if (y > 0.999) y = 0.999;
            if (y < -0.999) y = -0.999;
            rx[2U * i]      = tx[2U * i];
            rx[2U * i + 1U] = (int16_t)llround(y * 32767.0);
        }
        bode_engine_process_block(&g_eng, rx, tx, 256U);
    }

    bode_ui_init_fb(g_fb, &g_eng, theme);

    FILE *fout = fopen(out_path, "wb");
    if (!fout) { perror("fopen output"); return 1; }
    fwrite(g_fb, sizeof(uint32_t), FB_UI_W * FB_UI_H, fout);
    fclose(fout);
    return 0;
}
