/*
 * Host simulator for Ch6 Real-Time FFT Spectrum Analyzer (STM32F769I-DISCO).
 *
 * Compiles the exact same fft_analyzer.c, fft_ui.c, dsp/common/fb_draw.h,
 * dsp/common/host_rfft.h, and ST sFONT tables natively on Linux/macOS to
 * produce a pixel-exact 800x480 ARGB8888 framebuffer from any 48 kHz mono
 * float32 audio stream.
 */

#include "fft_analyzer.h"
#include "fft_ui.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SIM_BLOCK_SIZE      512U    /* 10.67 ms @ 48 kHz (matches app_fft.c) */
#define SIM_UI_DIV          5U      /* ~53.3 ms (~18.8 Hz) matches 55 ms UI refresh */

static fft_analyzer_t g_an;
static uint32_t g_fb[FB_UI_W * FB_UI_H];

static fft_size_idx_t parse_fft_size(int n)
{
    switch (n) {
    case 512:  return FFT_SIZE_512;
    case 1024: return FFT_SIZE_1024;
    case 2048: return FFT_SIZE_2048;
    case 4096: return FFT_SIZE_4096;
    default:   return FFT_SIZE_1024;
    }
}

static fft_win_t parse_win(const char *s)
{
    if (strcmp(s, "rect") == 0) return FFT_WIN_RECT;
    if (strcmp(s, "hamm") == 0 || strcmp(s, "hamming") == 0) return FFT_WIN_HAMMING;
    return FFT_WIN_HANN;
}

static fft_peak_mode_t parse_peak_mode(const char *s)
{
    if (strcmp(s, "hold") == 0) return FFT_PEAK_HOLD;
    if (strcmp(s, "off") == 0)  return FFT_PEAK_OFF;
    return FFT_PEAK_DECAY;
}

static void usage(const char *prog)
{
    fprintf(stderr,
            "Usage: %s --in <f32_mono> --out <fb_argb8888.bin> [options]\n"
            "  --theme dark|light        Color theme (default: dark)\n"
            "  --fft 512|1024|2048|4096  FFT size N (default: 1024)\n"
            "  --win rect|hann|hamm      Window function (default: hann)\n"
            "  --scale lin|log           Frequency axis scale (default: lin)\n"
            "  --peak decay|hold|off     Peak envelope mode (default: decay)\n"
            "  --input line|mic          Input badge label (default: line)\n"
            "  --frozen                  Show FROZEN status badge\n"
            "  --fs <hz>                 Sample rate in Hz (default: 48000)\n",
            prog);
}

int main(int argc, char **argv)
{
    const char *in_path = NULL;
    const char *out_path = NULL;
    fb_theme_t theme = FB_THEME_DARK;
    fft_size_idx_t size_idx = FFT_SIZE_1024;
    fft_win_t win_type = FFT_WIN_HANN;
    fft_peak_mode_t peak_mode = FFT_PEAK_DECAY;
    uint8_t log_scale = 0U;
    uint8_t active_linein = 1U;
    uint8_t frozen = 0U;
    float fs = 48000.0f;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--in") == 0 && i + 1 < argc) {
            in_path = argv[++i];
        } else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--theme") == 0 && i + 1 < argc) {
            theme = (strcmp(argv[++i], "light") == 0) ? FB_THEME_LIGHT : FB_THEME_DARK;
        } else if (strcmp(argv[i], "--fft") == 0 && i + 1 < argc) {
            size_idx = parse_fft_size(atoi(argv[++i]));
        } else if (strcmp(argv[i], "--win") == 0 && i + 1 < argc) {
            win_type = parse_win(argv[++i]);
        } else if (strcmp(argv[i], "--scale") == 0 && i + 1 < argc) {
            log_scale = (strcmp(argv[++i], "log") == 0) ? 1U : 0U;
        } else if (strcmp(argv[i], "--peak") == 0 && i + 1 < argc) {
            peak_mode = parse_peak_mode(argv[++i]);
        } else if (strcmp(argv[i], "--input") == 0 && i + 1 < argc) {
            active_linein = (strcmp(argv[++i], "mic") == 0) ? 0U : 1U;
        } else if (strcmp(argv[i], "--frozen") == 0) {
            frozen = 1U;
        } else if (strcmp(argv[i], "--fs") == 0 && i + 1 < argc) {
            fs = (float)atof(argv[++i]);
        } else {
            usage(argv[0]);
            return 1;
        }
    }

    if (!in_path || !out_path) {
        usage(argv[0]);
        return 1;
    }

    FILE *fin = fopen(in_path, "rb");
    if (!fin) {
        perror("fopen input");
        return 1;
    }

    fft_analyzer_init(&g_an, fs);
    g_an.peak_mode = peak_mode;
    fft_analyzer_configure(&g_an, size_idx, win_type);

    float block[SIM_BLOCK_SIZE];
    uint32_t blk_cnt = 0U;
    uint8_t dirty = 0U;
    for (;;) {
        size_t n = fread(block, sizeof(float), SIM_BLOCK_SIZE, fin);
        if (n == 0) break;
        fft_analyzer_push_block(&g_an, block, (uint32_t)n);
        dirty = 1U;
        blk_cnt++;
        if ((blk_cnt % SIM_UI_DIV) == 0U) {
            fft_analyzer_compute(&g_an);
            dirty = 0U;
        }
    }
    fclose(fin);

    if (dirty || blk_cnt == 0U) {
        fft_analyzer_compute(&g_an);
    }

    fft_ui_state_t st;
    memset(&st, 0, sizeof(st));
    st.active_linein = active_linein;
    st.monitor_on = 1U;
    st.log_scale = log_scale;
    st.peak_mode = peak_mode;
    st.frozen = frozen;
    st.theme = theme;

    fft_ui_init(g_fb, &g_an, &st);

    FILE *fout = fopen(out_path, "wb");
    if (!fout) {
        perror("fopen output");
        return 1;
    }
    size_t written = fwrite(g_fb, sizeof(uint32_t), FB_UI_W * FB_UI_H, fout);
    fclose(fout);
    if (written != (size_t)(FB_UI_W * FB_UI_H)) {
        fprintf(stderr, "Error: short write to %s\n", out_path);
        return 1;
    }

    return 0;
}
