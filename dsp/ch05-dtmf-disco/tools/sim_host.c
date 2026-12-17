/*
 * Host simulator for Ch5 Real-Time Goertzel DTMF Decoder (STM32F769I-DISCO).
 */

#include "dtmf_decoder.h"
#include "dtmf_ui.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static dtmf_decoder_t g_dtmf;
static uint32_t g_fb[FB_UI_W * FB_UI_H];

int main(int argc, char **argv)
{
    const char *in_path = NULL;
    const char *out_path = NULL;
    fb_theme_t theme = FB_THEME_LIGHT;
    uint8_t harm_en = 1U;
    uint8_t active_linein = 1U;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--in") == 0 && i + 1 < argc) {
            in_path = argv[++i];
        } else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--theme") == 0 && i + 1 < argc) {
            theme = (strcmp(argv[++i], "dark") == 0) ? FB_THEME_DARK : FB_THEME_LIGHT;
        } else if (strcmp(argv[i], "--no-harm") == 0) {
            harm_en = 0U;
        } else if (strcmp(argv[i], "--input") == 0 && i + 1 < argc) {
            active_linein = (strcmp(argv[++i], "mic") == 0) ? 0U : 1U;
        }
    }
    if (!in_path || !out_path) {
        fprintf(stderr, "Usage: %s --in <8k_f32> --out <fb.bin> [--theme light|dark] [--no-harm]\n", argv[0]);
        return 1;
    }

    FILE *fin = fopen(in_path, "rb");
    if (!fin) { perror("fopen input"); return 1; }

    dtmf_decoder_init(&g_dtmf);
    dtmf_decoder_set_harm_check(&g_dtmf, harm_en);
    dtmf_ui_init_fb(g_fb, theme);

    float blk[128];
    uint32_t blk_cnt = 0U;
    for (;;) {
        size_t n = fread(blk, sizeof(float), 128U, fin);
        if (n == 0) break;
        dtmf_decoder_process(&g_dtmf, blk, (uint32_t)n);
        blk_cnt++;
        if ((blk_cnt % 3U) == 0U) {
            dtmf_ui_state_t ui;
            memcpy(ui.tone_db, g_dtmf.tone_db, sizeof(ui.tone_db));
            ui.active_row = g_dtmf.active_row;
            ui.active_col = g_dtmf.active_col;
            ui.active_digit = g_dtmf.active_digit;
            ui.harm_check_en = g_dtmf.harm_check_en;
            ui.harm_rejected = g_dtmf.harm_rejected;
            ui.monitor_on = 1U;
            ui.active_linein = active_linein;
            ui.cpu_pct_x10 = 0U;
            ui.history = g_dtmf.history;
            ui.history_len = g_dtmf.history_len;
            ui.history_seq = g_dtmf.history_seq;
            ui.total_digits = g_dtmf.total_digits;
            ui.theme = theme;
            dtmf_ui_update(&ui);
        }
    }
    fclose(fin);

    /* Final UI refresh */
    dtmf_ui_state_t ui;
    memcpy(ui.tone_db, g_dtmf.tone_db, sizeof(ui.tone_db));
    ui.active_row = g_dtmf.active_row;
    ui.active_col = g_dtmf.active_col;
    ui.active_digit = g_dtmf.active_digit;
    ui.harm_check_en = g_dtmf.harm_check_en;
    ui.harm_rejected = g_dtmf.harm_rejected;
    ui.monitor_on = 1U;
    ui.active_linein = active_linein;
    ui.cpu_pct_x10 = 0U;
    ui.history = g_dtmf.history;
    ui.history_len = g_dtmf.history_len;
    ui.history_seq = g_dtmf.history_seq;
    ui.total_digits = g_dtmf.total_digits;
    ui.theme = theme;
    dtmf_ui_update(&ui);

    FILE *fout = fopen(out_path, "wb");
    if (!fout) { perror("fopen output"); return 1; }
    fwrite(g_fb, sizeof(uint32_t), FB_UI_W * FB_UI_H, fout);
    fclose(fout);
    return 0;
}
