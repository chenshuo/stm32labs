/*
 * Host simulator for Ch10 Real-Time Pitch Shifter, YIN & Auto-Tune (STM32F769I-DISCO).
 *
 * Compiles the exact same pitch_engine.c, pitch_ui.c, dsp/common/fb_draw.h,
 * and ST sFONT tables natively on Linux/macOS to produce both a pixel-exact
 * 800x480 ARGB8888 framebuffer and optional processed 32 kHz float32 audio.
 */

#include "pitch_engine.h"
#include "pitch_ui.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static pitch_engine_t g_eng;
static uint32_t g_fb[FB_UI_W * FB_UI_H];

static pitch_mode_t parse_mode(const char *s)
{
    if (strcmp(s, "bypass") == 0)   return PITCH_MODE_BYPASS;
    if (strcmp(s, "autotune") == 0 || strcmp(s, "atune") == 0) return PITCH_MODE_AUTOTUNE;
    if (strcmp(s, "harmony") == 0 || strcmp(s, "harm") == 0)   return PITCH_MODE_HARMONY;
    return PITCH_MODE_SHIFT;
}

static void usage(const char *prog)
{
    fprintf(stderr,
            "Usage: %s --in <f32_mono> --out <fb_argb8888.bin> [options]\n"
            "  --theme dark|light                 Color theme (default: dark)\n"
            "  --mode bypass|shift|autotune|harm  Operating mode (default: shift)\n"
            "  --semi <-12..+12>                  Manual shift in semitones (default: 4)\n"
            "  --ola                              Use naive Fairbanks OLA instead of WSOLA\n"
            "  --input line|mic                   Input badge label (default: line)\n"
            "  --frozen                           Show FROZEN status badge\n"
            "  --fs <hz>                          Sample rate in Hz (default: 32000)\n"
            "  --out-f32 <path>                   Optional processed float32 audio output\n",
            prog);
}

int main(int argc, char **argv)
{
    const char *in_path = NULL;
    const char *out_path = NULL;
    const char *out_f32_path = NULL;
    fb_theme_t theme = FB_THEME_DARK;
    pitch_mode_t mode = PITCH_MODE_SHIFT;
    int32_t semitones = 4;
    uint8_t use_wsola = 1U;
    uint8_t active_linein = 1U;
    uint8_t frozen = 0U;
    float fs = 32000.0f;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--in") == 0 && i + 1 < argc) {
            in_path = argv[++i];
        } else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--out-f32") == 0 && i + 1 < argc) {
            out_f32_path = argv[++i];
        } else if (strcmp(argv[i], "--theme") == 0 && i + 1 < argc) {
            theme = (strcmp(argv[++i], "light") == 0) ? FB_THEME_LIGHT : FB_THEME_DARK;
        } else if (strcmp(argv[i], "--mode") == 0 && i + 1 < argc) {
            mode = parse_mode(argv[++i]);
        } else if (strcmp(argv[i], "--semi") == 0 && i + 1 < argc) {
            semitones = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--ola") == 0) {
            use_wsola = 0U;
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
    FILE *fout_audio = NULL;
    if (out_f32_path) {
        fout_audio = fopen(out_f32_path, "wb");
        if (!fout_audio) {
            perror("fopen out-f32");
            fclose(fin);
            return 1;
        }
    }

    pitch_engine_init(&g_eng, fs);
    pitch_engine_set_semitones(&g_eng, semitones);
    pitch_engine_set_mode(&g_eng, mode);
    pitch_engine_set_wsola(&g_eng, use_wsola);
    g_eng.cur_ratio = g_eng.target_ratio;

    float in_blk[PITCH_BLOCK_SIZE];
    float out_blk[PITCH_BLOCK_SIZE];

    for (;;) {
        size_t n = fread(in_blk, sizeof(float), PITCH_BLOCK_SIZE, fin);
        if (n == 0) break;
        if (n < PITCH_BLOCK_SIZE) {
            memset(&in_blk[n], 0, (PITCH_BLOCK_SIZE - n) * sizeof(float));
        }
        pitch_engine_process_block(&g_eng, in_blk, out_blk);
        if (fout_audio) {
            fwrite(out_blk, sizeof(float), n, fout_audio);
        }
    }

    fclose(fin);
    if (fout_audio) {
        fclose(fout_audio);
    }

    pitch_ui_state_t st;
    memset(&st, 0, sizeof(st));
    st.active_linein = active_linein;
    st.frozen = frozen;
    st.theme = theme;
    st.mode = g_eng.mode;
    st.semitones = g_eng.semitones;
    st.use_wsola = g_eng.use_wsola;
    st.cpu_pct = 0.0f;

    pitch_ui_init(g_fb, &g_eng, &st);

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
