/*
 * Host simulator for Ch9 Sampling, Aliasing & Quantization (STM32F769I-DISCO).
 *
 * Compiles the exact same samp_engine.c, samp_ui.c, dsp/common/fb_draw.h,
 * dsp/common/host_rfft.h, and ST sFONT tables natively on Linux/macOS to
 * produce a pixel-exact 800x480 ARGB8888 framebuffer and optional processed
 * 48 kHz float32 audio.
 */

#include "samp_engine.h"
#include "samp_ui.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static samp_engine_t g_eng;
static uint32_t g_fb[FB_UI_W * FB_UI_H];

static samp_mode_t parse_mode(const char *s)
{
    if (strcmp(s, "alias") == 0)  return SAMP_MODE_ALIAS;
    if (strcmp(s, "invert") == 0) return SAMP_MODE_INVERT;
    if (strcmp(s, "quant") == 0)  return SAMP_MODE_QUANT;
    if (strcmp(s, "dither") == 0) return SAMP_MODE_DITHER;
    if (strcmp(s, "nshape") == 0) return SAMP_MODE_NSHAPE;
    return SAMP_MODE_ALIAS;
}

static void usage(const char *prog)
{
    fprintf(stderr,
            "Usage: %s --out <fb_argb8888.bin> [options]\n"
            "  --in <f32_mono_48k>               Input audio (required for 9B modes)\n"
            "  --out-f32 <path>                  Optional processed 48 kHz float32 output\n"
            "  --mode alias|invert|quant|dither|nshape (default: alias)\n"
            "  --freq <hz>                       9A DAC input frequency (default: 6000)\n"
            "  --bits <4|5|6>                    9B quantizer word length (default: 4)\n"
            "  --theme dark|light                Color theme (default: light)\n"
            "  --input line|mic                  Input badge label (default: line)\n"
            "  --frozen                          Show FROZEN status badge\n",
            prog);
}

int main(int argc, char **argv)
{
    const char *in_path = NULL;
    const char *out_path = NULL;
    const char *out_f32_path = NULL;
    samp_mode_t mode = SAMP_MODE_ALIAS;
    fb_theme_t theme = FB_THEME_LIGHT;
    float dac_freq = 6000.0f;
    uint8_t bits = 4U;
    uint8_t active_linein = 1U;
    uint8_t frozen = 0U;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--in") == 0 && i + 1 < argc) {
            in_path = argv[++i];
        } else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--out-f32") == 0 && i + 1 < argc) {
            out_f32_path = argv[++i];
        } else if (strcmp(argv[i], "--mode") == 0 && i + 1 < argc) {
            mode = parse_mode(argv[++i]);
        } else if (strcmp(argv[i], "--freq") == 0 && i + 1 < argc) {
            dac_freq = (float)atof(argv[++i]);
        } else if (strcmp(argv[i], "--bits") == 0 && i + 1 < argc) {
            bits = (uint8_t)atoi(argv[++i]);
        } else if (strcmp(argv[i], "--theme") == 0 && i + 1 < argc) {
            theme = (strcmp(argv[++i], "dark") == 0) ? FB_THEME_DARK : FB_THEME_LIGHT;
        } else if (strcmp(argv[i], "--input") == 0 && i + 1 < argc) {
            active_linein = (strcmp(argv[++i], "mic") == 0) ? 0U : 1U;
        } else if (strcmp(argv[i], "--frozen") == 0) {
            frozen = 1U;
        } else {
            usage(argv[0]);
            return 1;
        }
    }

    if (!out_path) {
        usage(argv[0]);
        return 1;
    }

    samp_engine_init(&g_eng);
    samp_engine_set_mode(&g_eng, mode);
    samp_engine_set_bits(&g_eng, bits);
    samp_engine_set_dac_freq(&g_eng, dac_freq);
    g_eng.auto_sweep = 0U;

    if (mode == SAMP_MODE_ALIAS) {
        samp_engine_analyze_alias(&g_eng, NULL);
    } else {
        if (!in_path) {
            fprintf(stderr, "Error: --in is required for 9B mode '%s'\n",
                    k_samp_mode_short[mode]);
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

        float in_blk[SAMP_AUDIO_BLOCK];
        float out_blk[SAMP_AUDIO_BLOCK];
        uint32_t blk_cnt = 0;

        for (;;) {
            size_t n = fread(in_blk, sizeof(float), SAMP_AUDIO_BLOCK, fin);
            if (n == 0) break;
            if (n < SAMP_AUDIO_BLOCK) {
                memset(&in_blk[n], 0, (SAMP_AUDIO_BLOCK - n) * sizeof(float));
            }
            samp_engine_process_audio(&g_eng, in_blk, out_blk);
            if (fout_audio) {
                fwrite(out_blk, sizeof(float), n, fout_audio);
            }
            blk_cnt++;
            if (n == SAMP_AUDIO_BLOCK && blk_cnt >= 4U && (blk_cnt & 1U) == 0U) {
                samp_engine_analyze_audio(&g_eng);
            }
        }
        if (blk_cnt > 0U && !g_eng.audio_ema_valid) {
            samp_engine_analyze_audio(&g_eng);
        }

        fclose(fin);
        if (fout_audio) fclose(fout_audio);
    }

    samp_ui_state_t st;
    memset(&st, 0, sizeof(st));
    st.active_linein = active_linein;
    st.input_sel     = active_linein ? 2U : 1U;
    st.muted         = 0U;
    st.frozen        = frozen;
    st.theme         = theme;
    st.mode          = g_eng.mode;
    st.bits          = g_eng.bits;
    st.auto_sweep    = g_eng.auto_sweep;
    st.hw_jumper_ok  = g_eng.hw_jumper_ok;

    samp_ui_init(g_fb, &g_eng, &st);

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
