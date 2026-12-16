/*
 * Host simulator for Ch7 STFT Spectrogram & Denoiser (STM32F769I-DISCO).
 *
 * Compiles the exact same spec_engine.c, spec_ui.c, and ST sFONT tables
 * natively on Linux/macOS to produce a pixel-exact 800x480 ARGB8888
 * framebuffer from any 22.05 kHz mono float32 audio stream.
 *
 * Typically invoked via render_wav.py, or compiled directly:
 *   gcc -O2 -DHOST_SIM -I../Core/Inc -I../../../bsp/Fonts \
 *       sim_host.c ../Core/Src/spec_engine.c ../Core/Src/spec_ui.c \
 *       ../../../bsp/Fonts/font12.c ../../../bsp/Fonts/font16.c \
 *       ../../../bsp/Fonts/font20.c -lm -o /tmp/ch07_sim_host
 */

#include "spec_engine.h"
#include "spec_ui.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static spec_engine_t g_eng;
static uint32_t g_fb[SPEC_UI_W * SPEC_UI_H];

static spec_size_idx_t parse_fft_size(int n)
{
    switch (n) {
    case 256:  return SPEC_N_256;
    case 512:  return SPEC_N_512;
    case 1024: return SPEC_N_1024;
    case 2048: return SPEC_N_2048;
    default:   return SPEC_N_512;
    }
}

static void usage(const char *prog)
{
    fprintf(stderr,
            "Usage: %s --in <f32_mono> --out <fb_argb8888.bin> [options]\n"
            "  --theme dark|light     Color theme (default: dark)\n"
            "  --fft 256|512|1024|2048 STFT window size (default: 512)\n"
            "  --scale lin|log        Frequency axis scale (default: lin)\n"
            "  --input line|mic       Input badge label (default: line)\n"
            "  --denoise              Enable 7B spectral subtraction denoiser\n"
            "  --noise-sec <sec>      Learn noise spectrum starting at t=0 for <sec>\n"
            "  --frozen               Show FROZEN status badge\n"
            "  --fs <hz>              Sample rate in Hz (default: 22050)\n"
            "  --out-f32 <path>       Optional processed float32 audio output\n",
            prog);
}

int main(int argc, char **argv)
{
    const char *in_path = NULL;
    const char *out_path = NULL;
    const char *out_f32_path = NULL;
    spec_theme_t theme = SPEC_THEME_DARK;
    spec_size_idx_t size_idx = SPEC_N_512;
    uint8_t log_scale = 0;
    uint8_t active_linein = 1;
    uint8_t denoise_en = 0;
    uint8_t frozen = 0;
    float noise_sec = -1.0f;
    float fs = 22050.0f;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--in") == 0 && i + 1 < argc) {
            in_path = argv[++i];
        } else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--out-f32") == 0 && i + 1 < argc) {
            out_f32_path = argv[++i];
        } else if (strcmp(argv[i], "--theme") == 0 && i + 1 < argc) {
            const char *t = argv[++i];
            theme = (strcmp(t, "light") == 0) ? SPEC_THEME_LIGHT : SPEC_THEME_DARK;
        } else if (strcmp(argv[i], "--fft") == 0 && i + 1 < argc) {
            size_idx = parse_fft_size(atoi(argv[++i]));
        } else if (strcmp(argv[i], "--scale") == 0 && i + 1 < argc) {
            const char *s = argv[++i];
            log_scale = (strcmp(s, "log") == 0) ? 1U : 0U;
        } else if (strcmp(argv[i], "--input") == 0 && i + 1 < argc) {
            const char *in_src = argv[++i];
            active_linein = (strcmp(in_src, "mic") == 0) ? 0U : 1U;
        } else if (strcmp(argv[i], "--denoise") == 0) {
            denoise_en = 1U;
        } else if (strcmp(argv[i], "--noise-sec") == 0 && i + 1 < argc) {
            noise_sec = (float)atof(argv[++i]);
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

    spec_engine_init(&g_eng, fs);
    spec_engine_set_size(&g_eng, size_idx);
    if (noise_sec >= 0.0f) {
        spec_engine_start_noise_learn(&g_eng);
    } else if (denoise_en) {
        spec_engine_set_denoise(&g_eng, 1U);
    }

    spec_ui_state_t st;
    memset(&st, 0, sizeof(st));
    st.active_linein = active_linein;
    st.log_scale = log_scale;
    st.denoise_en = g_eng.denoise_en;
    st.noise_learning = g_eng.noise_learning;
    st.noise_ready = g_eng.noise_ready;
    st.frozen = 0U;
    st.theme = theme;
    st.fft_size = g_eng.fft_size;

    spec_ui_init(g_fb, &st, fs);

    float in_hop[SPEC_HOP_SIZE];
    float out_hop[SPEC_HOP_SIZE];
    uint32_t hop_cnt = 0;
    uint32_t noise_done_hop = (noise_sec > 0.0f)
        ? (uint32_t)((noise_sec * fs) / (float)SPEC_HOP_SIZE)
        : 0U;

    for (;;) {
        size_t n = fread(in_hop, sizeof(float), SPEC_HOP_SIZE, fin);
        if (n == 0) {
            break;
        }
        if (n < SPEC_HOP_SIZE) {
            memset(&in_hop[n], 0, (SPEC_HOP_SIZE - n) * sizeof(float));
        }

        if (noise_sec >= 0.0f && denoise_en && !g_eng.denoise_en &&
            g_eng.noise_ready && hop_cnt >= noise_done_hop) {
            spec_engine_set_denoise(&g_eng, 1U);
        }

        spec_engine_process_hop(&g_eng, in_hop, out_hop);
        if (fout_audio) {
            fwrite(out_hop, sizeof(float), n, fout_audio);
        }

        hop_cnt++;
        if ((hop_cnt & 1U) == 0U) {
            spec_ui_push_column(&g_eng, &st);
        }
    }

    st.denoise_en = g_eng.denoise_en;
    st.noise_learning = g_eng.noise_learning;
    st.noise_ready = g_eng.noise_ready;
    st.frozen = frozen;
    spec_ui_update_chrome(&st, fs);

    fclose(fin);
    if (fout_audio) {
        fclose(fout_audio);
    }

    FILE *fout = fopen(out_path, "wb");
    if (!fout) {
        perror("fopen output");
        return 1;
    }
    size_t written = fwrite(g_fb, sizeof(uint32_t), SPEC_UI_W * SPEC_UI_H, fout);
    fclose(fout);
    if (written != (size_t)(SPEC_UI_W * SPEC_UI_H)) {
        fprintf(stderr, "Error: short write to %s\n", out_path);
        return 1;
    }

    return 0;
}
