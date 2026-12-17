/*
 * Host simulator for Ch4 7-Band IIR Equalizer (STM32F769I-DISCO).
 */

#include "biquad_eq.h"
#include "eq_ui.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static biquad_eq_t g_eq;
static uint32_t g_fb[FB_UI_W * FB_UI_H];

static eq_preset_t parse_preset(const char *s)
{
    if (strcmp(s, "bass") == 0)   return EQ_PRESET_BASS;
    if (strcmp(s, "vocal") == 0)  return EQ_PRESET_VOCAL;
    if (strcmp(s, "vshape") == 0) return EQ_PRESET_VSHAPE;
    if (strcmp(s, "phone") == 0)  return EQ_PRESET_PHONE;
    return EQ_PRESET_FLAT;
}

int main(int argc, char **argv)
{
    const char *out_path = NULL;
    const char *preset = "vshape";
    const char *gains_csv = NULL;
    fb_theme_t theme = FB_THEME_LIGHT;
    uint8_t bypass = 0U;
    uint8_t sel_band = 3U;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--preset") == 0 && i + 1 < argc) {
            preset = argv[++i];
        } else if (strcmp(argv[i], "--gains") == 0 && i + 1 < argc) {
            gains_csv = argv[++i];
        } else if (strcmp(argv[i], "--theme") == 0 && i + 1 < argc) {
            theme = (strcmp(argv[++i], "dark") == 0) ? FB_THEME_DARK : FB_THEME_LIGHT;
        } else if (strcmp(argv[i], "--bypass") == 0) {
            bypass = 1U;
        } else if (strcmp(argv[i], "--band") == 0 && i + 1 < argc) {
            sel_band = (uint8_t)atoi(argv[++i]);
        }
    }
    if (!out_path) {
        fprintf(stderr, "Usage: %s --out <fb.bin> [--preset flat|bass|vocal|vshape|phone] [--gains g0,...,g6] [--theme light|dark]\n",
                argv[0]);
        return 1;
    }

    biquad_eq_init(&g_eq, 48000.0f);
    biquad_eq_apply_preset(&g_eq, parse_preset(preset));
    if (gains_csv) {
        char tmp[128];
        strncpy(tmp, gains_csv, sizeof(tmp) - 1U);
        tmp[sizeof(tmp) - 1U] = '\0';
        char *tok = strtok(tmp, ",");
        for (uint32_t b = 0; b < EQ_NUM_BANDS && tok; b++) {
            biquad_eq_set_band_db(&g_eq, b, (float)atof(tok));
            tok = strtok(NULL, ",");
        }
    }

    eq_ui_status_t st = {
        .bypass = bypass,
        .active_linein = 1U,
        .selected_band = sel_band,
        .cpu_x10 = 0U,
        .peak = 0.0f,
        .theme = theme
    };
    eq_ui_init(g_fb, &g_eq, &st);

    FILE *fout = fopen(out_path, "wb");
    if (!fout) { perror("fopen output"); return 1; }
    fwrite(g_fb, sizeof(uint32_t), FB_UI_W * FB_UI_H, fout);
    fclose(fout);
    return 0;
}
