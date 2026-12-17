/*
 * Host simulator for Ch4 Real-Time IIR Notch & Howling Suppressor (STM32F769I-DISCO).
 */

#include "notch_engine.h"
#include "notch_ui.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static notch_engine_t g_eng;
static uint32_t g_fb[FB_UI_W * FB_UI_H];

static void usage(const char *prog)
{
    fprintf(stderr,
            "Usage: %s --in <f32_mono> --out <fb_argb8888.bin> [options]\n"
            "  --theme dark|light   Color theme (default: dark)\n"
            "  --bypass             Disable NHS (show unsuppressed howling)\n"
            "  --gain <float>       Loop gain (default: 1.0)\n"
            "  --q <float>          Notch Q factor (default: 30)\n"
            "  --input line|mic     Input badge (default: mic)\n"
            "  --frozen             Show FROZEN badge\n"
            "  --fs <hz>            Sample rate (default: 22050)\n"
            "  --out-f32 <path>     Optional suppressed float32 audio output\n",
            prog);
}

int main(int argc, char **argv)
{
    const char *in_path = NULL;
    const char *out_path = NULL;
    const char *out_f32_path = NULL;
    fb_theme_t theme = FB_THEME_DARK;
    uint8_t nhs_en = 1U;
    uint8_t active_linein = 0U;
    uint8_t frozen = 0U;
    float gain = 1.0f;
    float q = 30.0f;
    float fs = 22050.0f;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--in") == 0 && i + 1 < argc) {
            in_path = argv[++i];
        } else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--out-f32") == 0 && i + 1 < argc) {
            out_f32_path = argv[++i];
        } else if (strcmp(argv[i], "--theme") == 0 && i + 1 < argc) {
            theme = (strcmp(argv[++i], "light") == 0) ? FB_THEME_LIGHT : FB_THEME_DARK;
        } else if (strcmp(argv[i], "--bypass") == 0) {
            nhs_en = 0U;
        } else if (strcmp(argv[i], "--gain") == 0 && i + 1 < argc) {
            gain = (float)atof(argv[++i]);
        } else if (strcmp(argv[i], "--q") == 0 && i + 1 < argc) {
            q = (float)atof(argv[++i]);
        } else if (strcmp(argv[i], "--input") == 0 && i + 1 < argc) {
            active_linein = (strcmp(argv[++i], "line") == 0) ? 1U : 0U;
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
    if (!fin) { perror("fopen input"); return 1; }
    FILE *fout_audio = NULL;
    if (out_f32_path) {
        fout_audio = fopen(out_f32_path, "wb");
        if (!fout_audio) { perror("fopen out-f32"); fclose(fin); return 1; }
    }

    notch_engine_init(&g_eng, fs);
    notch_engine_set_nhs(&g_eng, nhs_en);
    notch_engine_set_gain(&g_eng, gain);
    notch_engine_set_q(&g_eng, q);

    float in_blk[NOTCH_BLOCK_SIZE];
    float out_blk[NOTCH_BLOCK_SIZE];
    for (;;) {
        size_t n = fread(in_blk, sizeof(float), NOTCH_BLOCK_SIZE, fin);
        if (n == 0) break;
        if (n < NOTCH_BLOCK_SIZE) {
            memset(&in_blk[n], 0, (NOTCH_BLOCK_SIZE - n) * sizeof(float));
        }
        notch_engine_process_block(&g_eng, in_blk, out_blk);
        if (fout_audio) fwrite(out_blk, sizeof(float), n, fout_audio);
    }

    fclose(fin);
    if (fout_audio) fclose(fout_audio);

    notch_ui_state_t st = {
        .active_linein = active_linein,
        .nhs_en = g_eng.nhs_en,
        .frozen = frozen,
        .theme = theme,
        .loop_gain = g_eng.loop_gain,
        .q_factor = g_eng.q_factor,
        .num_active = g_eng.num_active
    };
    notch_ui_init(g_fb, &g_eng, &st);

    FILE *fout = fopen(out_path, "wb");
    if (!fout) { perror("fopen output"); return 1; }
    fwrite(g_fb, sizeof(uint32_t), FB_UI_W * FB_UI_H, fout);
    fclose(fout);
    return 0;
}
