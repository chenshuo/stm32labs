#include "samp_ui.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef HOST_SIM
#include "stm32f769i_discovery_lcd.h"
#include "stm32f769i_discovery_ts.h"
#endif

/* Layout A (9A Aliasing): left FFT panel + right folding diagram */
#define SPEC8A_X0           56U
#define SPEC8A_Y0           118U
#define SPEC8A_W            440U
#define SPEC8A_H            272U
#define SPEC8A_X1           (SPEC8A_X0 + SPEC8A_W)
#define SPEC8A_Y1           (SPEC8A_Y0 + SPEC8A_H)

#define FOLD_X0             550U
#define FOLD_Y0             118U
#define FOLD_W              236U
#define FOLD_H              272U
#define FOLD_X1             (FOLD_X0 + FOLD_W)
#define FOLD_Y1             (FOLD_Y0 + FOLD_H)
#define FOLD_FIN_MAX        12000.0f
#define FOLD_FA_MAX         4000.0f

/* Layout B (9B Audio Spectrum): full-width FFT panel */
#define SPEC8B_X0           56U
#define SPEC8B_Y0           118U
#define SPEC8B_W            730U
#define SPEC8B_H            272U
#define SPEC8B_X1           (SPEC8B_X0 + SPEC8B_W)
#define SPEC8B_Y1           (SPEC8B_Y0 + SPEC8B_H)

#define PLOT_SLICES         4U
#define PLOT_SLICE_H        (SPEC8B_H / PLOT_SLICES) /* 68 rows/slice */

#define DB_TOP              0.0f
#define DB_BOT              (-100.0f)

/* Bottom 6 touch buttons */
#define BTN_COUNT           6U
#define BTN_Y0              426U
#define BTN_H               44U
#define BTN_W               122U
#define BTN_GAP             8U
#define BTN_X0              14U

typedef struct {
    uint32_t bg;
    uint32_t topbar;
    uint32_t card;
    uint32_t border;
    uint32_t grid;
    uint32_t grid_major;
    uint32_t band_tint;
    uint32_t text;
    uint32_t muted;
    uint32_t trace;
    uint32_t trace_fill;
    uint32_t fold_curve;
    uint32_t marker;
    uint32_t warn;
    uint32_t pill_on;
    uint32_t pill_off;
    uint32_t pill_warn;
    uint32_t pill_mode;
    uint32_t pill_idle;
    uint32_t pill_text;
    uint32_t btn_bg;
    uint32_t btn_act;
} samp_pal_t;

static const samp_pal_t k_pal_dark = {
    .bg         = 0xFF0F172AU,
    .topbar     = 0xFF1E293BU,
    .card       = 0xFF162033U,
    .border     = 0xFF334155U,
    .grid       = 0xFF1E293BU,
    .grid_major = 0xFF334155U,
    .band_tint  = 0xFF122B3DU,
    .text       = 0xFFF1F5F9U,
    .muted      = 0xFF94A3B8U,
    .trace      = 0xFF22D3EEU,
    .trace_fill = 0xFF0E4F66U,
    .fold_curve = 0xFF38BDF8U,
    .marker     = 0xFFF59E0BU,
    .warn       = 0xFFF43F5EU,
    .pill_on    = 0xFF16A34AU,
    .pill_off   = 0xFFDC2626U,
    .pill_warn  = 0xFFD97706U,
    .pill_mode  = 0xFF0284C7U,
    .pill_idle  = 0xFF334155U,
    .pill_text  = 0xFFFFFFFFU,
    .btn_bg     = 0xFF1E293BU,
    .btn_act    = 0xFF0284C7U
};

static const samp_pal_t k_pal_light = {
    .bg         = 0xFFFFFFFFU,
    .topbar     = 0xFFF1F5F9U,
    .card       = 0xFFFFFFFFU,
    .border     = 0xFF94A3B8U,
    .grid       = 0xFFF1F5F9U,
    .grid_major = 0xFFCBD5E1U,
    .band_tint  = 0xFFE0F2FEU,
    .text       = 0xFF0F172AU,
    .muted      = 0xFF475569U,
    .trace      = 0xFF0369A1U,
    .trace_fill = 0xFFBAE6FDU,
    .fold_curve = 0xFF0369A1U,
    .marker     = 0xFFEA580CU,
    .warn       = 0xFFDC2626U,
    .pill_on    = 0xFF15803DU,
    .pill_off   = 0xFFB91C1CU,
    .pill_warn  = 0xFFB45309U,
    .pill_mode  = 0xFF0369A1U,
    .pill_idle  = 0xFF64748BU,
    .pill_text  = 0xFFFFFFFFU,
    .btn_bg     = 0xFFE2E8F0U,
    .btn_act    = 0xFF0369A1U
};

typedef enum {
    UI_STAGE_IDLE = 0,
    UI_STAGE_BG_TOP,
    UI_STAGE_BG_BOT,
    UI_STAGE_TOPBAR,
    UI_STAGE_STRIP,
    UI_STAGE_CHROME,
    UI_STAGE_BUTTONS,
    UI_STAGE_PLOT_0,
    UI_STAGE_PLOT_1,
    UI_STAGE_PLOT_2,
    UI_STAGE_PLOT_3,
    UI_STAGE_FOLD
} ui_stage_t;

typedef struct {
    float dac_freq_hz;
    float alias_theory_hz;
    float alias_meas_hz;
    float alias_peak_db;
} ui_eng_snap_t;

static struct {
    uint32_t        *fb;
    uint8_t          ready;
    uint8_t          ts_ok;
    uint32_t         last_touch_ms;
    samp_ui_state_t  prev;

    /* Incremental render job state + SRAM row-major work buffers */
    ui_stage_t       stage;
    samp_ui_state_t  cur;
    ui_eng_snap_t    snap;
    uint8_t          need_bg;
    uint8_t          need_top;
    uint8_t          need_strip;
    uint8_t          need_chrome;
    uint8_t          need_btn;
    uint8_t          need_plot;
    uint8_t          has_trace;
    uint16_t         trace_y[SPEC8B_W];
    uint16_t         trace_lo[SPEC8B_W];
    uint16_t         trace_hi[SPEC8B_W];
    uint32_t         row_buf[SPEC8B_W];
} g_ui;

static inline const samp_pal_t *get_pal(fb_theme_t theme)
{
    return (theme == FB_THEME_LIGHT) ? &k_pal_light : &k_pal_dark;
}

static void ui_fill_rect(uint32_t *fb, uint16_t x, uint16_t y,
                         uint16_t w, uint16_t h, uint32_t col)
{
    if (x >= FB_UI_W || y >= FB_UI_H || w == 0U || h == 0U) return;
    if ((uint32_t)x + w > FB_UI_W) w = (uint16_t)(FB_UI_W - x);
    if ((uint32_t)y + h > FB_UI_H) h = (uint16_t)(FB_UI_H - y);
#ifndef HOST_SIM
    if ((uint32_t)w * (uint32_t)h >= 256U) {
        BSP_LCD_SetTextColor(col);
        BSP_LCD_FillRect(x, y, w, h);
        return;
    }
#endif
    fb_fill_rect(fb, x, y, w, h, col);
}

static void draw_centered_text(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                               const char *s, const sFONT *font,
                               uint32_t fg, uint32_t bg)
{
    uint32_t len = (uint32_t)strlen(s);
    uint32_t tw = len * font->Width;
    uint16_t tx = (tw < w) ? (uint16_t)(x + (w - tw) / 2U) : x;
    uint16_t ty = (font->Height < h) ? (uint16_t)(y + (h - font->Height) / 2U) : y;
    fb_draw_text(g_ui.fb, tx, ty, s, font, fg, bg);
}

static void draw_pill(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                      const char *s, uint32_t bg, uint32_t fg)
{
    ui_fill_rect(g_ui.fb, x, y, w, h, bg);
    draw_centered_text(x, y, w, h, s, &Font12, fg, bg);
}

static void draw_dashed_vline(uint16_t x, uint16_t y0, uint16_t y1, uint32_t col)
{
    for (uint16_t y = y0; y < y1; y = (uint16_t)(y + 6U)) {
        uint16_t seg = (y + 3U <= y1) ? 3U : (uint16_t)(y1 - y);
        fb_vline(g_ui.fb, x, y, seg, col);
    }
}

static void draw_dashed_hline(uint16_t x0, uint16_t x1, uint16_t y, uint32_t col)
{
    for (uint16_t x = x0; x < x1; x = (uint16_t)(x + 6U)) {
        uint16_t seg = (x + 3U <= x1) ? 3U : (uint16_t)(x1 - x);
        fb_hline(g_ui.fb, x, y, seg, col);
    }
}

/* Fill a circle clipped strictly inside [x0, x1) x [y0, y1) so dots never bleed past borders */
static void draw_clipped_circle(int32_t x0, int32_t y0, int32_t x1, int32_t y1,
                                int32_t cx, int32_t cy, int32_t r, uint32_t col)
{
    int32_t r2 = r * r;
    for (int32_t dy = -r; dy <= r; dy++) {
        int32_t py = cy + dy;
        if (py < y0 || py >= y1) continue;
        for (int32_t dx = -r; dx <= r; dx++) {
            int32_t px = cx + dx;
            if (px < x0 || px >= x1) continue;
            if (dx * dx + dy * dy <= r2) {
                fb_pixel(g_ui.fb, px, py, col);
            }
        }
    }
}

static int32_t db_to_y(float db, uint16_t y0, uint16_t h)
{
    if (db > DB_TOP) db = DB_TOP;
    if (db < DB_BOT) db = DB_BOT;
    float frac = (DB_TOP - db) / (DB_TOP - DB_BOT);
    int32_t y = (int32_t)y0 + (int32_t)lroundf(frac * (float)(h - 1U));
    if (y < (int32_t)y0 + 1) y = (int32_t)y0 + 1;
    if (y >= (int32_t)(y0 + h) - 1) y = (int32_t)(y0 + h) - 2;
    return y;
}

static void draw_topbar(const samp_ui_state_t *st)
{
    const samp_pal_t *p = get_pal(st->theme);
    ui_fill_rect(g_ui.fb, 0U, 0U, FB_UI_W, 44U, p->topbar);
    fb_hline(g_ui.fb, 0U, 43U, FB_UI_W, p->border);

    fb_draw_text(g_ui.fb, 14U, 12U, "Ch9: Sampling, Aliasing & Quant",
                 &Font20, p->text, p->topbar);

    if (st->mode == SAMP_MODE_ALIAS) {
        draw_pill(494U, 9U, 86U, 26U,
                  st->hw_jumper_ok ? "HW:PA4" : "SIM:8k",
                  st->hw_jumper_ok ? p->pill_on : p->pill_warn, p->pill_text);
    } else {
        draw_pill(494U, 9U, 86U, 26U,
                  st->active_linein ? "IN:LINE" : "IN:MIC",
                  st->active_linein ? p->pill_on : p->pill_idle, p->pill_text);
    }

    draw_pill(588U, 9U, 96U, 26U,
              k_samp_mode_short[st->mode], p->pill_mode, p->pill_text);

    draw_pill(692U, 9U, 94U, 26U,
              st->frozen ? "FROZEN" : "LIVE",
              st->frozen ? p->pill_off : p->pill_on, p->pill_text);
}

static void draw_readout_strip(const ui_eng_snap_t *snap, const samp_ui_state_t *st)
{
    const samp_pal_t *p = get_pal(st->theme);
    char line1[80];
    char line2[96];
    char right[48];

    ui_fill_rect(g_ui.fb, 14U, 50U, 772U, 44U, p->card);
    fb_draw_rect(g_ui.fb, 14U, 50U, 772U, 44U, p->border);

    if (st->mode == SAMP_MODE_ALIAS) {
        snprintf(line1, sizeof(line1), "FIN:%5.2f kHz -> ALIAS:%5.2f kHz",
                 (double)(snap->dac_freq_hz * 0.001f),
                 (double)(snap->alias_theory_hz * 0.001f));
        snprintf(right, sizeof(right), "MEAS:%5.2f kHz (%+.0fdB)",
                 (double)(snap->alias_meas_hz * 0.001f),
                 (double)snap->alias_peak_db);
        snprintf(line2, sizeof(line2),
                 "9A: DAC1(PA4@180k)->ADC1(PA6@8k) | fs/2=4.00kHz | %s | SWEEP:%s",
                 st->hw_jumper_ok ? "HW JUMPER OK" : "SIM FALLBACK",
                 st->auto_sweep ? "ON" : "OFF");

        fb_draw_text(g_ui.fb, 24U, 54U, line1, &Font20, p->marker, p->card);
        fb_draw_text(g_ui.fb, 514U, 57U, right, &Font16, p->trace, p->card);
        fb_draw_text(g_ui.fb, 24U, 79U, line2, &Font12, p->muted, p->card);
    } else if (st->mode == SAMP_MODE_INVERT) {
        fb_draw_text(g_ui.fb, 24U, 54U, "(-1)^m Spectral Inversion (8 kHz)",
                     &Font20, p->trace, p->card);
        fb_draw_text(g_ui.fb, 534U, 57U, "f_out = 4.0k - f_in",
                     &Font16, p->marker, p->card);
        fb_draw_text(g_ui.fb, 24U, 79U,
                     "9B: 3.5kHz LPF -> 6x Decim -> (-1)^m -> 6x Interp | Voice flips around 2.0 kHz",
                     &Font12, p->muted, p->card);
    } else {
        float sqnr = 6.02f * (float)st->bits + 1.76f;
        const char *title = (st->mode == SAMP_MODE_QUANT)  ? "Truncation (Harmonic Spurs)" :
                            (st->mode == SAMP_MODE_DITHER) ? "+ TPDF Dither (White Floor)" :
                                                             "+ Noise Shaping (1 - z^-1)";
        snprintf(line1, sizeof(line1), "%u-bit %s", (unsigned)st->bits, title);
        snprintf(right, sizeof(right), "SQNR(theory):%4.1fdB", (double)sqnr);

        if (st->mode == SAMP_MODE_QUANT) {
            snprintf(line2, sizeof(line2),
                     "9B: Mid-tread %u-bit quantizer (L=%u): error correlates with signal -> odd harmonics",
                     (unsigned)st->bits, (unsigned)(1U << st->bits));
        } else if (st->mode == SAMP_MODE_DITHER) {
            snprintf(line2, sizeof(line2),
                     "9B: +/-1 LSB TPDF dither before %u-bit quantizer: eliminates spurs -> flat white floor",
                     (unsigned)st->bits);
        } else {
            snprintf(line2, sizeof(line2),
                     "9B: TPDF + 1st-order error feedback Hn(z)=1-z^-1 (%u-bit): pushes noise above 4 kHz",
                     (unsigned)st->bits);
        }

        fb_draw_text(g_ui.fb, 24U, 54U, line1, &Font20, p->trace, p->card);
        fb_draw_text(g_ui.fb, 567U, 57U, right, &Font16, p->marker, p->card);
        fb_draw_text(g_ui.fb, 24U, 79U, line2, &Font12, p->muted, p->card);
    }
}

static void draw_panel_chrome(const samp_ui_state_t *st)
{
    const samp_pal_t *p = get_pal(st->theme);
    char lbl[24];

    /* Clear entire visualization region down to BTN_Y0 (y = 98..425) so axis labels
     * including Font12 underscores at y = 420 are completely erased on mode switches. */
    ui_fill_rect(g_ui.fb, 0U, 98U, FB_UI_W, (uint16_t)(BTN_Y0 - 98U), p->bg);

    if (st->mode == SAMP_MODE_ALIAS) {
        /* Left panel header + axes */
        fb_draw_text(g_ui.fb, SPEC8A_X0, 102U,
                     "Sampled Spectrum (fs=8.0 kHz, 512-pt Hann FFT)",
                     &Font12, p->muted, p->bg);

        for (int32_t db = 0; db >= -100; db -= 20) {
            int32_t y = db_to_y((float)db, SPEC8A_Y0, SPEC8A_H);
            snprintf(lbl, sizeof(lbl), "%4d", (int)db);
            fb_draw_text(g_ui.fb, 20U, (uint16_t)(y - 6), lbl, &Font12, p->muted, p->bg);
        }
        fb_draw_text(g_ui.fb, 14U, 102U, "dBFS", &Font12, p->muted, p->bg);

        static const char *const k_x8a[5] = { "0", "1k", "2k", "3k", "4k" };
        for (uint32_t i = 0; i < 5U; i++) {
            uint16_t x = (uint16_t)(SPEC8A_X0 + (i * SPEC8A_W) / 4U);
            uint16_t tx = (i == 4U) ? (uint16_t)(x - 14U) : (uint16_t)(x - 4U);
            fb_draw_text(g_ui.fb, tx, (uint16_t)(SPEC8A_Y1 + 5U), k_x8a[i],
                         &Font12, p->muted, p->bg);
        }
        fb_draw_text(g_ui.fb, (uint16_t)(SPEC8A_X0 + SPEC8A_W / 2U - 36U),
                     (uint16_t)(SPEC8A_Y1 + 19U), "f_alias (Hz)", &Font12, p->muted, p->bg);

        /* Right panel header + axes */
        fb_draw_text(g_ui.fb, FOLD_X0, 102U,
                     "Aliasing Fold: f_alias vs f_in",
                     &Font12, p->muted, p->bg);

        static const char *const k_yfold[5] = { "4k", "3k", "2k", "1k", "0" };
        for (uint32_t i = 0; i < 5U; i++) {
            uint16_t y = (uint16_t)(FOLD_Y0 + (i * (FOLD_H - 1U)) / 4U);
            fb_draw_text(g_ui.fb, (uint16_t)(FOLD_X0 - 24U), (uint16_t)(y - 6U),
                         k_yfold[i], &Font12, p->muted, p->bg);
        }
        static const char *const k_xfold[4] = { "0", "4k", "8k", "12k" };
        for (uint32_t i = 0; i < 4U; i++) {
            uint16_t x = (uint16_t)(FOLD_X0 + (i * (FOLD_W - 1U)) / 3U);
            uint16_t tx = (i == 3U) ? (uint16_t)(x - 21U) : (uint16_t)(x - 5U);
            fb_draw_text(g_ui.fb, tx, (uint16_t)(FOLD_Y1 + 5U),
                         k_xfold[i], &Font12, p->muted, p->bg);
        }
        fb_draw_text(g_ui.fb, (uint16_t)(FOLD_X0 + FOLD_W / 2U - 28U),
                     (uint16_t)(FOLD_Y1 + 19U), "f_in (Hz)", &Font12, p->muted, p->bg);
    } else {
        const char *hdr = (st->mode == SAMP_MODE_INVERT)
            ? "Inverted Audio Spectrum (0 - 4.0 kHz Voice Band, 1024-pt Hann FFT)"
            : "48 kHz Processed Audio Spectrum (0 - 24.0 kHz, 1024-pt Hann FFT, Shaded 0-4 kHz Band)";
        fb_draw_text(g_ui.fb, SPEC8B_X0, 102U, hdr, &Font12, p->muted, p->bg);

        for (int32_t db = 0; db >= -100; db -= 20) {
            int32_t y = db_to_y((float)db, SPEC8B_Y0, SPEC8B_H);
            snprintf(lbl, sizeof(lbl), "%4d", (int)db);
            fb_draw_text(g_ui.fb, 20U, (uint16_t)(y - 6), lbl, &Font12, p->muted, p->bg);
        }
        fb_draw_text(g_ui.fb, 14U, 102U, "dBFS", &Font12, p->muted, p->bg);

        if (st->mode == SAMP_MODE_INVERT) {
            static const char *const k_xinv[5] = { "0", "1k", "2k", "3k", "4k" };
            for (uint32_t i = 0; i < 5U; i++) {
                uint16_t x = (uint16_t)(SPEC8B_X0 + (i * SPEC8B_W) / 4U);
                uint16_t tx = (i == 4U) ? (uint16_t)(x - 14U) : (uint16_t)(x - 4U);
                fb_draw_text(g_ui.fb, tx, (uint16_t)(SPEC8B_Y1 + 5U), k_xinv[i],
                             &Font12, p->muted, p->bg);
            }
        } else {
            static const char *const k_x24[7] = { "0", "4k", "8k", "12k", "16k", "20k", "24k" };
            for (uint32_t i = 0; i < 7U; i++) {
                uint16_t x = (uint16_t)(SPEC8B_X0 + (i * SPEC8B_W) / 6U);
                uint16_t tx = (i == 6U) ? (uint16_t)(x - 21U) : (uint16_t)(x - 7U);
                fb_draw_text(g_ui.fb, tx, (uint16_t)(SPEC8B_Y1 + 5U), k_x24[i],
                             &Font12, p->muted, p->bg);
            }
        }
        fb_draw_text(g_ui.fb, (uint16_t)(SPEC8B_X0 + SPEC8B_W / 2U - 45U),
                     (uint16_t)(SPEC8B_Y1 + 19U), "Frequency (Hz)", &Font12, p->muted, p->bg);
    }
}

/* Precompute per-column spectrum Y and 2-px vertical stroke bounds in SRAM */
static void prepare_trace_columns(const samp_engine_t *eng,
                                  uint16_t y0, uint16_t w, uint16_t h,
                                  float fmax_hz)
{
    uint32_t nbins = eng->active_fft_n / 2U + 1U;
    if (nbins < 2U || eng->active_fs <= 0.0f) {
        g_ui.has_trace = 0U;
        return;
    }

    const float df = eng->active_fs / (float)eng->active_fft_n;
    const uint8_t dense_px = ((fmax_hz / df) < (float)(w - 1U)) ? 1U : 0U;
    const int32_t y_min = (int32_t)y0 + 1;
    const int32_t y_max = (int32_t)(y0 + h) - 2;
    int32_t prev_y = -1;

    for (uint16_t px = 1U; px < (uint16_t)(w - 1U); px++) {
        float best = DB_BOT;
        if (dense_px) {
            float bf = ((float)px / (float)(w - 1U)) * (fmax_hz / df);
            int32_t i0 = (int32_t)floorf(bf);
            int32_t i1 = i0 + 1;
            if (i0 < 1) i0 = 1;
            if (i1 >= (int32_t)nbins) i1 = (int32_t)nbins - 1;
            float frac = bf - (float)i0;
            if (frac < 0.0f) frac = 0.0f;
            if (frac > 1.0f) frac = 1.0f;
            best = eng->mag_db[i0] * (1.0f - frac) + eng->mag_db[i1] * frac;
        } else {
            float f_lo = ((float)px - 0.5f) / (float)(w - 1U) * fmax_hz;
            float f_hi = ((float)px + 0.5f) / (float)(w - 1U) * fmax_hz;
            if (f_lo < 0.0f) f_lo = 0.0f;
            int32_t b_lo = (int32_t)floorf(f_lo / df);
            int32_t b_hi = (int32_t)ceilf(f_hi / df);
            if (b_lo < 1) b_lo = 1;
            if (b_hi >= (int32_t)nbins) b_hi = (int32_t)nbins - 1;
            for (int32_t b = b_lo; b <= b_hi; b++) {
                if (eng->mag_db[b] > best) best = eng->mag_db[b];
            }
        }

        int32_t y = db_to_y(best, y0, h);
        int32_t lo = (prev_y >= 0 && prev_y < y) ? (prev_y - 1) : (y - 1);
        int32_t hi = (prev_y >= 0 && prev_y > y) ? prev_y : y;
        if (lo < y_min) lo = y_min;
        if (hi > y_max) hi = y_max;

        g_ui.trace_y[px]  = (uint16_t)y;
        g_ui.trace_lo[px] = (uint16_t)lo;
        g_ui.trace_hi[px] = (uint16_t)hi;
        prev_y = y;
    }
    g_ui.has_trace = 1U;
}

/* Render one horizontal strip [ry0 .. ry1) of the active spectrum panel row-by-row.
 * Composing each row in zero-wait-state SRAM and copying sequentially to SDRAM
 * eliminates flicker, avoids uncached vertical-stride stalls, and keeps every
 * slice under ~1 ms regardless of spectrum height (ovr = 0 at 48 kHz). */
static void draw_spectrum_slice(uint32_t slice_idx)
{
    const samp_ui_state_t *st = &g_ui.cur;
    const samp_pal_t *p = get_pal(st->theme);
    const uint8_t is_8a = (st->mode == SAMP_MODE_ALIAS) ? 1U : 0U;
    const uint16_t x0 = is_8a ? SPEC8A_X0 : SPEC8B_X0;
    const uint16_t y0 = is_8a ? SPEC8A_Y0 : SPEC8B_Y0;
    const uint16_t w  = is_8a ? SPEC8A_W  : SPEC8B_W;
    const uint16_t h  = is_8a ? SPEC8A_H  : SPEC8B_H;

    const uint16_t ry_start = (uint16_t)(slice_idx * PLOT_SLICE_H);
    const uint16_t ry_end   = (slice_idx + 1U < PLOT_SLICES) ? (uint16_t)(ry_start + PLOT_SLICE_H) : h;

    /* Precompute horizontal dB gridline Y positions (-20, -40, -60, -80 dB) */
    uint16_t hgrid[4];
    for (uint32_t i = 0; i < 4U; i++) {
        hgrid[i] = (uint16_t)db_to_y((float)(-20 * (int32_t)(i + 1U)), y0, h);
    }

    /* Precompute vertical gridline X offsets (relative to x0) */
    uint16_t vgrid[5];
    uint32_t vgrid_n = 0U;
    uint32_t ndiv = (is_8a || st->mode == SAMP_MODE_INVERT) ? 4U : 6U;
    for (uint32_t i = 1U; i < ndiv; i++) {
        vgrid[vgrid_n++] = (uint16_t)((i * w) / ndiv);
    }

    /* Optional 0-4 kHz shaded band width (relative to x0) */
    const uint16_t band_w = (!is_8a && st->mode != SAMP_MODE_INVERT) ? (uint16_t)(w / 6U) : 0U;

    /* Dashed vertical marker X offset (relative to x0) */
    uint16_t marker_rx = 0U;
    if (is_8a) {
        float fa_frac = g_ui.snap.alias_theory_hz / 4000.0f;
        if (fa_frac < 0.0f) fa_frac = 0.0f;
        if (fa_frac > 1.0f) fa_frac = 1.0f;
        marker_rx = (uint16_t)((uint32_t)lroundf(fa_frac * (float)(w - 2U)) + 1U);
    } else if (st->mode == SAMP_MODE_INVERT) {
        marker_rx = (uint16_t)(w / 2U);
    } else {
        marker_rx = (uint16_t)(w / 6U);
    }

    const uint32_t col_card   = p->card;
    const uint32_t col_band   = p->band_tint;
    const uint32_t col_grid   = p->grid;
    const uint32_t col_fill   = p->trace_fill;
    const uint32_t col_trace  = p->trace;
    const uint32_t col_marker = p->marker;
    const uint32_t col_border = p->border;

    for (uint16_t ry = ry_start; ry < ry_end; ry++) {
        const uint16_t y = (uint16_t)(y0 + ry);
        uint32_t *row = g_ui.row_buf;

        if (ry == 0U || ry == (uint16_t)(h - 1U)) {
            for (uint16_t px = 0U; px < w; px++) row[px] = col_border;
        } else {
            uint8_t is_hgrid = (y == hgrid[0] || y == hgrid[1] ||
                                y == hgrid[2] || y == hgrid[3]) ? 1U : 0U;
            if (is_hgrid) {
                for (uint16_t px = 1U; px < (uint16_t)(w - 1U); px++) row[px] = col_grid;
            } else {
                uint16_t px = 1U;
                if (band_w > 0U) {
                    uint16_t bend = (band_w < (uint16_t)(w - 1U)) ? (uint16_t)(band_w + 1U) : (uint16_t)(w - 1U);
                    for (; px < bend; px++) row[px] = col_band;
                }
                for (; px < (uint16_t)(w - 1U); px++) row[px] = col_card;
                for (uint32_t g = 0; g < vgrid_n; g++) {
                    row[vgrid[g]] = col_grid;
                }
            }

            if (g_ui.has_trace) {
                for (uint16_t px = 1U; px < (uint16_t)(w - 1U); px++) {
                    if (y >= g_ui.trace_lo[px] && y <= g_ui.trace_hi[px]) {
                        row[px] = col_trace;
                    } else if (y > g_ui.trace_hi[px]) {
                        row[px] = col_fill;
                    }
                }
            }

            if (marker_rx > 0U && marker_rx < (uint16_t)(w - 1U) && ((ry - 1U) % 6U) < 3U) {
                row[marker_rx] = col_marker;
            }

            row[0] = col_border;
            row[w - 1U] = col_border;
        }

        memcpy(&g_ui.fb[(uint32_t)y * FB_UI_W + x0], row, (size_t)w * sizeof(uint32_t));
    }

    /* Overlay static annotations on slice 0 (top 68 rows) for 9B */
    if (!is_8a && slice_idx == 0U) {
        if (st->mode == SAMP_MODE_INVERT) {
            uint16_t x_mid = (uint16_t)(SPEC8B_X0 + SPEC8B_W / 2U);
            fb_draw_text(g_ui.fb, (uint16_t)(x_mid + 6U), (uint16_t)(SPEC8B_Y0 + 8U),
                         "Mirror Axis: 2.0 kHz", &Font12, p->marker, p->card);
        } else {
            fb_draw_text(g_ui.fb, (uint16_t)(SPEC8B_X0 + 6U), (uint16_t)(SPEC8B_Y0 + 8U),
                         "0-4kHz Audio", &Font12, p->marker, p->band_tint);
            if (st->mode == SAMP_MODE_NSHAPE) {
                fb_draw_text(g_ui.fb, (uint16_t)(SPEC8B_X1 - 216U), (uint16_t)(SPEC8B_Y0 + 8U),
                             "Noise pushed high (+20dB/dec)", &Font12, p->marker, p->card);
            }
        }
    }

    /* Overlay clipped peak dot + tag on final slice for 9A */
    if (is_8a && slice_idx == PLOT_SLICES - 1U) {
        float fm_frac = g_ui.snap.alias_meas_hz / 4000.0f;
        if (fm_frac < 0.0f) fm_frac = 0.0f;
        if (fm_frac > 1.0f) fm_frac = 1.0f;
        int32_t x_pk = (int32_t)SPEC8A_X0 + (int32_t)lroundf(fm_frac * (float)(SPEC8A_W - 2U)) + 1;
        int32_t y_pk = db_to_y(g_ui.snap.alias_peak_db, SPEC8A_Y0, SPEC8A_H);
        draw_clipped_circle((int32_t)SPEC8A_X0 + 1, (int32_t)SPEC8A_Y0 + 1,
                            (int32_t)SPEC8A_X1 - 1, (int32_t)SPEC8A_Y1 - 1,
                            x_pk, y_pk, 5, p->marker);
        draw_clipped_circle((int32_t)SPEC8A_X0 + 1, (int32_t)SPEC8A_Y0 + 1,
                            (int32_t)SPEC8A_X1 - 1, (int32_t)SPEC8A_Y1 - 1,
                            x_pk, y_pk, 2, p->card);

        char tag[24];
        snprintf(tag, sizeof(tag), "%.2f kHz", (double)(g_ui.snap.alias_meas_hz * 0.001f));
        int32_t tx = x_pk + 9;
        if (tx + 62 > (int32_t)SPEC8A_X1 - 4) tx = x_pk - 68;
        int32_t ty = y_pk - 6;
        if (ty < (int32_t)SPEC8A_Y0 + 4) ty = (int32_t)SPEC8A_Y0 + 4;
        if (ty > (int32_t)SPEC8A_Y1 - 16) ty = (int32_t)SPEC8A_Y1 - 16;
        fb_draw_text(g_ui.fb, (uint16_t)tx, (uint16_t)ty, tag, &Font12, p->marker, p->card);
    }
}

static void draw_fold_panel_8a(void)
{
    const samp_ui_state_t *st = &g_ui.cur;
    const samp_pal_t *p = get_pal(st->theme);

    ui_fill_rect(g_ui.fb, FOLD_X0, FOLD_Y0, FOLD_W, FOLD_H, p->card);

    /* Horizontal grid (1k, 2k, 3k) */
    for (uint32_t i = 1U; i <= 3U; i++) {
        uint16_t y = (uint16_t)(FOLD_Y0 + (i * (FOLD_H - 1U)) / 4U);
        fb_hline(g_ui.fb, FOLD_X0, y, FOLD_W, p->grid);
    }

    /* Nyquist zone boundaries at 4 kHz (Z1/Z2) and 8 kHz (Z2/Z3) */
    uint16_t xz1 = (uint16_t)(FOLD_X0 + (FOLD_W - 1U) / 3U);
    uint16_t xz2 = (uint16_t)(FOLD_X0 + (2U * (FOLD_W - 1U)) / 3U);
    draw_dashed_vline(xz1, FOLD_Y0 + 1U, FOLD_Y1 - 1U, p->grid_major);
    draw_dashed_vline(xz2, FOLD_Y0 + 1U, FOLD_Y1 - 1U, p->grid_major);

    fb_draw_text(g_ui.fb, (uint16_t)(FOLD_X0 + 28U), (uint16_t)(FOLD_Y0 + 6U), "Z1", &Font12, p->muted, p->card);
    fb_draw_text(g_ui.fb, (uint16_t)(xz1 + 28U), (uint16_t)(FOLD_Y0 + 6U), "Z2", &Font12, p->muted, p->card);
    fb_draw_text(g_ui.fb, (uint16_t)(xz2 + 28U), (uint16_t)(FOLD_Y0 + 6U), "Z3", &Font12, p->muted, p->card);

    /* Triangle fold curve: (0,0) -> (4k,4k) -> (8k,0) -> (12k,4k) */
    int32_t y_bot = (int32_t)FOLD_Y1 - 2;
    int32_t y_top = (int32_t)FOLD_Y0 + 2;
    for (int32_t dy = 0; dy <= 1; dy++) {
        fb_draw_line(g_ui.fb, (int32_t)FOLD_X0 + 1, y_bot - dy, (int32_t)xz1, y_top + dy, p->fold_curve);
        fb_draw_line(g_ui.fb, (int32_t)xz1, y_top + dy, (int32_t)xz2, y_bot - dy, p->fold_curve);
        fb_draw_line(g_ui.fb, (int32_t)xz2, y_bot - dy, (int32_t)FOLD_X1 - 2, y_top + dy, p->fold_curve);
    }

    /* Current operating point (f_in, f_alias), strictly clipped inside inner frame */
    float xfrac = g_ui.snap.dac_freq_hz / FOLD_FIN_MAX;
    float yfrac = g_ui.snap.alias_theory_hz / FOLD_FA_MAX;
    if (xfrac < 0.0f) xfrac = 0.0f;
    if (xfrac > 1.0f) xfrac = 1.0f;
    if (yfrac < 0.0f) yfrac = 0.0f;
    if (yfrac > 1.0f) yfrac = 1.0f;

    int32_t cx = (int32_t)FOLD_X0 + 1 + (int32_t)lroundf(xfrac * (float)(FOLD_W - 3U));
    int32_t cy = y_bot - (int32_t)lroundf(yfrac * (float)(y_bot - y_top));

    draw_dashed_hline((uint16_t)(FOLD_X0 + 1U), (uint16_t)cx, (uint16_t)cy, p->marker);
    draw_dashed_vline((uint16_t)cx, (uint16_t)cy, (uint16_t)(FOLD_Y1 - 1U), p->marker);
    draw_clipped_circle((int32_t)FOLD_X0 + 1, (int32_t)FOLD_Y0 + 1,
                        (int32_t)FOLD_X1 - 1, (int32_t)FOLD_Y1 - 1,
                        cx, cy, 6, p->marker);
    draw_clipped_circle((int32_t)FOLD_X0 + 1, (int32_t)FOLD_Y0 + 1,
                        (int32_t)FOLD_X1 - 1, (int32_t)FOLD_Y1 - 1,
                        cx, cy, 2, p->card);

    fb_draw_rect(g_ui.fb, FOLD_X0, FOLD_Y0, FOLD_W, FOLD_H, p->border);
}

static void draw_buttons(const samp_ui_state_t *st)
{
    const samp_pal_t *p = get_pal(st->theme);
    char b0[16], b1[16], b2[16], b3[16];
    uint8_t act[BTN_COUNT] = { 1U, 0U, 0U, 0U, st->frozen ? 1U : 0U,
                               (st->theme == FB_THEME_LIGHT) ? 1U : 0U };

    snprintf(b0, sizeof(b0), "M:%s", k_samp_mode_short[st->mode]);

    if (st->mode == SAMP_MODE_ALIAS) {
        snprintf(b1, sizeof(b1), "FREQ -");
        snprintf(b2, sizeof(b2), "FREQ +");
        snprintf(b3, sizeof(b3), st->auto_sweep ? "SWEEP:ON" : "SWEEP:OFF");
        act[3] = st->auto_sweep ? 1U : 0U;
    } else {
        static const char *const k_in[3] = { "IN:AUTO", "IN:MIC", "IN:LINE" };
        uint8_t idx = (st->input_sel < 3U) ? st->input_sel : 0U;
        snprintf(b1, sizeof(b1), "BITS:%ub", (unsigned)st->bits);
        snprintf(b2, sizeof(b2), "%s", k_in[idx]);
        snprintf(b3, sizeof(b3), st->muted ? "MON:MUTE" : "MON:ON");
        act[1] = (st->mode != SAMP_MODE_INVERT) ? 1U : 0U;
        act[3] = st->muted ? 0U : 1U;
    }

    const char *labels[BTN_COUNT] = {
        b0, b1, b2, b3,
        st->frozen ? "RESUME" : "FREEZE",
        (st->theme == FB_THEME_LIGHT) ? "LIGHT" : "DARK"
    };

    for (uint32_t i = 0; i < BTN_COUNT; i++) {
        uint16_t bx = (uint16_t)(BTN_X0 + i * (BTN_W + BTN_GAP));
        uint32_t bg = act[i] ? p->btn_act : p->btn_bg;
        uint32_t fg = act[i] ? p->pill_text : p->text;
        ui_fill_rect(g_ui.fb, bx, BTN_Y0, BTN_W, BTN_H, bg);
        fb_draw_rect(g_ui.fb, bx, BTN_Y0, BTN_W, BTN_H, p->border);
        draw_centered_text(bx, BTN_Y0, BTN_W, BTN_H, labels[i], &Font16, fg, bg);
    }
}

static void start_job(const samp_engine_t *eng, const samp_ui_state_t *st, uint8_t force_full)
{
    uint8_t theme_changed = force_full || (st->theme != g_ui.prev.theme);
    uint8_t mode_changed  = theme_changed || (st->mode != g_ui.prev.mode);
    uint8_t top_dirty     = mode_changed ||
                            (st->active_linein != g_ui.prev.active_linein) ||
                            (st->hw_jumper_ok != g_ui.prev.hw_jumper_ok) ||
                            (st->frozen != g_ui.prev.frozen);
    uint8_t btn_dirty     = top_dirty ||
                            (st->bits != g_ui.prev.bits) ||
                            (st->auto_sweep != g_ui.prev.auto_sweep) ||
                            (st->input_sel != g_ui.prev.input_sel) ||
                            (st->muted != g_ui.prev.muted);
    uint8_t plot_dirty    = theme_changed || mode_changed || !st->frozen || btn_dirty;

    /* 9B readout strip is purely static per (mode, bits, theme); only 9A has live FIN/MEAS */
    uint8_t strip_dirty   = theme_changed || mode_changed ||
                            (st->bits != g_ui.prev.bits) ||
                            (st->mode == SAMP_MODE_ALIAS && (!st->frozen || btn_dirty));

    g_ui.cur          = *st;
    g_ui.snap.dac_freq_hz     = eng->dac_freq_hz;
    g_ui.snap.alias_theory_hz = eng->alias_theory_hz;
    g_ui.snap.alias_meas_hz   = eng->alias_meas_hz;
    g_ui.snap.alias_peak_db   = eng->alias_peak_db;

    g_ui.need_bg      = theme_changed ? 1U : 0U;
    g_ui.need_top     = top_dirty ? 1U : 0U;
    g_ui.need_strip   = strip_dirty ? 1U : 0U;
    g_ui.need_chrome  = mode_changed ? 1U : 0U;
    g_ui.need_btn     = btn_dirty ? 1U : 0U;
    g_ui.need_plot    = plot_dirty ? 1U : 0U;

    if (plot_dirty) {
        if (st->mode == SAMP_MODE_ALIAS) {
            prepare_trace_columns(eng, SPEC8A_Y0, SPEC8A_W, SPEC8A_H, 4000.0f);
        } else {
            float fmax = (st->mode == SAMP_MODE_INVERT) ? 4000.0f : 24000.0f;
            prepare_trace_columns(eng, SPEC8B_Y0, SPEC8B_W, SPEC8B_H, fmax);
        }
    }

    g_ui.prev  = *st;
    g_ui.stage = UI_STAGE_BG_TOP;
}

uint8_t samp_ui_init(uint32_t *fb, const samp_engine_t *eng, const samp_ui_state_t *st)
{
    memset(&g_ui, 0, sizeof(g_ui));
    g_ui.fb = fb;

#ifndef HOST_SIM
    if (BSP_LCD_Init() != LCD_OK) {
        return 0;
    }
    BSP_LCD_LayerDefaultInit(0, (uint32_t)fb);
    BSP_LCD_SelectLayer(0);
    BSP_LCD_DisplayOn();
    g_ui.ts_ok = (BSP_TS_Init(FB_UI_W, FB_UI_H) == TS_OK) ? 1U : 0U;
#endif

    g_ui.ready = 1U;
    samp_ui_redraw_all(eng, st);
    return 1U;
}

void samp_ui_begin_update(const samp_engine_t *eng, const samp_ui_state_t *st)
{
    if (!g_ui.ready) return;
    start_job(eng, st, 0U);
}

uint8_t samp_ui_step(void)
{
    if (!g_ui.ready || g_ui.stage == UI_STAGE_IDLE) return 0U;

    const samp_pal_t *p = get_pal(g_ui.cur.theme);

    while (g_ui.stage != UI_STAGE_IDLE) {
        ui_stage_t s = g_ui.stage;
        switch (s) {
        case UI_STAGE_BG_TOP:
            g_ui.stage = UI_STAGE_BG_BOT;
            if (g_ui.need_bg) {
                ui_fill_rect(g_ui.fb, 0U, 0U, FB_UI_W, FB_UI_H / 2U, p->bg);
                return 1U;
            }
            break;
        case UI_STAGE_BG_BOT:
            g_ui.stage = UI_STAGE_TOPBAR;
            if (g_ui.need_bg) {
                ui_fill_rect(g_ui.fb, 0U, FB_UI_H / 2U, FB_UI_W, FB_UI_H / 2U, p->bg);
                return 1U;
            }
            break;
        case UI_STAGE_TOPBAR:
            g_ui.stage = UI_STAGE_STRIP;
            if (g_ui.need_top) {
                draw_topbar(&g_ui.cur);
                return 1U;
            }
            break;
        case UI_STAGE_STRIP:
            g_ui.stage = UI_STAGE_CHROME;
            if (g_ui.need_strip) {
                draw_readout_strip(&g_ui.snap, &g_ui.cur);
                return 1U;
            }
            break;
        case UI_STAGE_CHROME:
            g_ui.stage = UI_STAGE_BUTTONS;
            if (g_ui.need_chrome) {
                draw_panel_chrome(&g_ui.cur);
                return 1U;
            }
            break;
        case UI_STAGE_BUTTONS:
            g_ui.stage = UI_STAGE_PLOT_0;
            if (g_ui.need_btn) {
                draw_buttons(&g_ui.cur);
                return 1U;
            }
            break;
        case UI_STAGE_PLOT_0:
        case UI_STAGE_PLOT_1:
        case UI_STAGE_PLOT_2:
        case UI_STAGE_PLOT_3: {
            uint32_t idx = (uint32_t)(s - UI_STAGE_PLOT_0);
            if (idx + 1U < PLOT_SLICES) {
                g_ui.stage = (ui_stage_t)(UI_STAGE_PLOT_0 + idx + 1U);
            } else {
                g_ui.stage = (g_ui.cur.mode == SAMP_MODE_ALIAS) ? UI_STAGE_FOLD : UI_STAGE_IDLE;
            }
            if (g_ui.need_plot) {
                draw_spectrum_slice(idx);
                return (g_ui.stage != UI_STAGE_IDLE) ? 1U : 0U;
            }
            break;
        }
        case UI_STAGE_FOLD:
            g_ui.stage = UI_STAGE_IDLE;
            if (g_ui.need_plot && g_ui.cur.mode == SAMP_MODE_ALIAS) {
                draw_fold_panel_8a();
            }
            return 0U;
        default:
            g_ui.stage = UI_STAGE_IDLE;
            return 0U;
        }
    }
    return 0U;
}

uint8_t samp_ui_is_busy(void)
{
    return (g_ui.stage != UI_STAGE_IDLE) ? 1U : 0U;
}

void samp_ui_redraw_all(const samp_engine_t *eng, const samp_ui_state_t *st)
{
    if (!g_ui.ready) return;
    start_job(eng, st, 1U);
    while (samp_ui_step()) {
    }
}

void samp_ui_update(const samp_engine_t *eng, const samp_ui_state_t *st)
{
    if (!g_ui.ready) return;
    start_job(eng, st, 0U);
    while (samp_ui_step()) {
    }
}

#ifndef HOST_SIM
samp_ui_evt_t samp_ui_poll_touch(uint32_t now_ms)
{
    if (!g_ui.ready || !g_ui.ts_ok) {
        return SAMP_UI_EVT_NONE;
    }
    if (now_ms - g_ui.last_touch_ms < 220U) {
        return SAMP_UI_EVT_NONE;
    }

    TS_StateTypeDef ts;
    if (BSP_TS_GetState(&ts) != TS_OK || ts.touchDetected == 0U) {
        return SAMP_UI_EVT_NONE;
    }

    uint16_t x = ts.touchX[0];
    uint16_t y = ts.touchY[0];
    if (y >= BTN_Y0 && y <= BTN_Y0 + BTN_H) {
        for (uint32_t i = 0; i < BTN_COUNT; i++) {
            uint16_t bx = (uint16_t)(BTN_X0 + i * (BTN_W + BTN_GAP));
            if (x >= bx && x <= bx + BTN_W) {
                g_ui.last_touch_ms = now_ms;
                return (samp_ui_evt_t)(SAMP_UI_EVT_CYCLE_MODE + i);
            }
        }
    }
    return SAMP_UI_EVT_NONE;
}
#endif
