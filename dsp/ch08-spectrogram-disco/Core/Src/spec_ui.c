#include "spec_ui.h"

#include "fb_draw.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef HOST_SIM
#include "main.h"
#include "stm32f769i_discovery_lcd.h"
#include "stm32f769i_discovery_ts.h"
#define WF_SCRATCH_ADDR     0xC0200000U /* Off-screen SDRAM scratch for overlap-safe DMA2D scroll */
#endif

/* Waterfall plot geometry */
#define PLOT_X0             58U
#define PLOT_Y0             58U
#define PLOT_W              688U
#define PLOT_H              340U
#define PLOT_X1             (PLOT_X0 + PLOT_W)
#define PLOT_Y1             (PLOT_Y0 + PLOT_H)
#define COL_STEP_PX         1U      /* 1 px per 256-sample hop (11.61 ms -> 688 px = 8.0 s) */
#define WF_FIFO_SLOTS       8U      /* 8-column SRAM FIFO (~93 ms buffer, 10.6 KB) */
#define WF_BATCH_COLS       4U      /* Batch 4 cols (4 px / 46.4 ms = 21.5 fps) per DMA2D scroll */

/* Colorbar on the right */
#define CBAR_X0             762U
#define CBAR_W              14U

/* Bottom 6 touch buttons */
#define BTN_COUNT           6U
#define BTN_Y0              426U
#define BTN_H               44U
#define BTN_W               122U
#define BTN_GAP             8U
#define BTN_X0              14U

#define LOG_F_MIN           60.0f

typedef struct {
    uint32_t bg;
    uint32_t topbar;
    uint32_t card;
    uint32_t border;
    uint32_t text;
    uint32_t muted;
    uint32_t btn_bg;
    uint32_t btn_act;
    uint32_t pill_on;
    uint32_t pill_off;
    uint32_t pill_warn;
    uint32_t pill_idle;
    uint32_t pill_text;
    uint32_t wf_bg;
} theme_pal_t;

static const theme_pal_t k_pal_dark = {
    .bg        = 0xFF0F172AU,
    .topbar    = 0xFF1E293BU,
    .card      = 0xFF162033U,
    .border    = 0xFF334155U,
    .text      = 0xFFF1F5F9U,
    .muted     = 0xFF94A3B8U,
    .btn_bg    = 0xFF1E293BU,
    .btn_act   = 0xFF0284C7U,
    .pill_on   = 0xFF16A34AU,
    .pill_off  = 0xFFDC2626U,
    .pill_warn = 0xFFD97706U,
    .pill_idle = 0xFF334155U,
    .pill_text = 0xFFFFFFFFU,
    .wf_bg     = 0xFF040410U
};

static const theme_pal_t k_pal_light = {
    .bg        = 0xFFFFFFFFU,
    .topbar    = 0xFFF1F5F9U,
    .card      = 0xFFFFFFFFU,
    .border    = 0xFF94A3B8U,
    .text      = 0xFF0F172AU,
    .muted     = 0xFF475569U,
    .btn_bg    = 0xFFE2E8F0U,
    .btn_act   = 0xFF0369A1U,
    .pill_on   = 0xFF15803DU,
    .pill_off  = 0xFFB91C1CU,
    .pill_warn = 0xFFB45309U,
    .pill_idle = 0xFF64748BU,
    .pill_text = 0xFFFFFFFFU,
    .wf_bg     = 0xFFFFFFFFU
};

#ifndef HOST_SIM
typedef enum {
    WF_DMA_IDLE = 0,
    WF_DMA_PASS1,
    WF_DMA_PASS2
} wf_dma_state_t;
#endif

static struct {
    uint32_t       *fb;
    uint8_t         ready;
    uint8_t         ts_ok;
    uint32_t        last_touch_ms;
    uint32_t        lut_dark[256];
    uint32_t        lut_light[256];
    spec_ui_state_t prev;
#ifndef HOST_SIM
    wf_dma_state_t  dma_state;
    uint32_t        dma_t0;
    uint32_t        last_dma2d_cycles;
    uint32_t        last_col_cpu_cycles;
    uint32_t        col_fifo[WF_FIFO_SLOTS][PLOT_H];
    uint32_t        fifo_wr;
    uint32_t        fifo_rd;
    uint32_t        batch_cols;
    uint32_t        col_produced;
    uint32_t        col_dropped;
#endif
} g_ui;

#ifndef HOST_SIM
static void dma2d_wait_idle(void)
{
    while ((DMA2D->CR & DMA2D_CR_START) != 0U) {
    }
    DMA2D->IFCR = DMA2D_IFCR_CTCIF | DMA2D_IFCR_CTEIF | DMA2D_IFCR_CCEIF;
}

static void dma2d_start_m2m(uint32_t src_addr, uint32_t dst_addr,
                            uint32_t width, uint32_t height,
                            uint32_t src_offset, uint32_t dst_offset)
{
    DMA2D->IFCR    = DMA2D_IFCR_CTCIF | DMA2D_IFCR_CTEIF | DMA2D_IFCR_CCEIF;
    DMA2D->CR      = DMA2D_M2M;
    DMA2D->FGPFCCR = DMA2D_INPUT_ARGB8888;
    DMA2D->OPFCCR  = DMA2D_OUTPUT_ARGB8888;
    DMA2D->FGOR    = src_offset;
    DMA2D->OOR     = dst_offset;
    DMA2D->FGMAR   = src_addr;
    DMA2D->OMAR    = dst_addr;
    DMA2D->NLR     = (width << DMA2D_NLR_PL_Pos) | height;
    DMA2D->CR     |= DMA2D_CR_START;
}
#endif

#ifndef HOST_SIM
static void wf_advance_active_dma(void);
#endif

static void ui_fill_rect(uint32_t *fb, uint16_t x, uint16_t y,
                         uint16_t w, uint16_t h, uint32_t col)
{
    if (x >= SPEC_UI_W || y >= SPEC_UI_H || w == 0U || h == 0U) return;
    if ((uint32_t)x + w > SPEC_UI_W) w = (uint16_t)(SPEC_UI_W - x);
    if ((uint32_t)y + h > SPEC_UI_H) h = (uint16_t)(SPEC_UI_H - y);
#ifndef HOST_SIM
    if ((uint32_t)w * (uint32_t)h >= 256U) {
        while (g_ui.dma_state != WF_DMA_IDLE) {
            wf_advance_active_dma();
        }
        dma2d_wait_idle();
        BSP_LCD_SetTextColor(col);
        BSP_LCD_FillRect(x, y, w, h);
        return;
    }
#endif
    fb_fill_rect(fb, x, y, w, h, col);
}

/* Drawing primitives provided by shared dsp/common/fb_draw.h */

/* ---------- Colormaps (Inferno for Dark, Print-friendly White->Blue->Black for Light) ---------- */

static uint32_t lerp_rgb(uint8_t r0, uint8_t g0, uint8_t b0,
                         uint8_t r1, uint8_t g1, uint8_t b1, float t)
{
    uint8_t r = (uint8_t)(r0 + (r1 - r0) * t + 0.5f);
    uint8_t g = (uint8_t)(g0 + (g1 - g0) * t + 0.5f);
    uint8_t b = (uint8_t)(b0 + (b1 - b0) * t + 0.5f);
    return 0xFF000000U | ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
}

static void build_colormaps(void)
{
    /* Dark Inferno stops */
    static const uint8_t d_stops[6][3] = {
        {   4,   4,  16 },  /* 0.0: near black */
        {  58,  15, 110 },  /* 0.2: deep purple */
        { 140,  41, 129 },  /* 0.4: magenta */
        { 221,  81,  58 },  /* 0.6: vermilion */
        { 252, 165,  10 },  /* 0.8: bright amber */
        { 252, 255, 164 },  /* 1.0: pale yellow */
    };
    /* Light print-friendly stops (pure white background -> slate blue -> crimson/black) */
    static const uint8_t l_stops[6][3] = {
        { 255, 255, 255 },  /* 0.0: pure white (silence) */
        { 219, 234, 254 },  /* 0.2: pale ice blue */
        {  96, 165, 250 },  /* 0.4: sky blue */
        {  37,  99, 235 },  /* 0.6: strong cobalt */
        { 126,  34, 206 },  /* 0.8: deep violet */
        {  15,  23,  42 },  /* 1.0: rich ink black */
    };

    for (uint32_t i = 0; i < 256U; i++) {
        float pos = ((float)i / 255.0f) * 5.0f;
        uint32_t idx = (uint32_t)pos;
        if (idx >= 5U) idx = 4U;
        float t = pos - (float)idx;
        g_ui.lut_dark[i] = lerp_rgb(d_stops[idx][0], d_stops[idx][1], d_stops[idx][2],
                                    d_stops[idx + 1U][0], d_stops[idx + 1U][1], d_stops[idx + 1U][2], t);
        g_ui.lut_light[i] = lerp_rgb(l_stops[idx][0], l_stops[idx][1], l_stops[idx][2],
                                     l_stops[idx + 1U][0], l_stops[idx + 1U][1], l_stops[idx + 1U][2], t);
    }
}

static inline const theme_pal_t *get_pal(spec_theme_t theme)
{
    return (theme == SPEC_THEME_LIGHT) ? &k_pal_light : &k_pal_dark;
}

/* ---------- Chrome drawing ---------- */

static void draw_topbar(const spec_ui_state_t *st)
{
    const theme_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    char buf[40];

    ui_fill_rect(fb, 0, 0, SPEC_UI_W, 44, p->topbar);
    fb_hline(fb, 0, 44, SPEC_UI_W, p->border);

    fb_draw_text(fb, 14, 12, "Ch8: STFT Spectrogram & Denoiser", &Font20, p->text, p->topbar);

    /* Input badge */
    uint32_t in_col = st->active_linein ? p->btn_act : p->pill_idle;
    ui_fill_rect(fb, 474, 8, 96, 28, in_col);
    fb_draw_text(fb, 482, 14, st->active_linein ? "IN:LINE" : "IN: MIC", &Font16, p->pill_text, in_col);

    /* Denoise status badge */
    uint32_t dn_col = st->noise_learning ? p->pill_warn : (st->denoise_en ? p->pill_on : p->pill_idle);
    const char *dn_lbl = st->noise_learning ? "LEARN " : (st->denoise_en ? "DN:ON " : "DN:OFF");
    ui_fill_rect(fb, 578, 8, 92, 28, dn_col);
    fb_draw_text(fb, 590, 14, dn_lbl, &Font16, p->pill_text, dn_col);

    /* Freeze badge */
    uint32_t fr_col = st->frozen ? p->pill_off : p->pill_on;
    ui_fill_rect(fb, 678, 8, 108, 28, fr_col);
    snprintf(buf, sizeof(buf), "%s", st->frozen ? " FROZEN " : "  LIVE  ");
    fb_draw_text(fb, 686, 14, buf, &Font16, p->pill_text, fr_col);
}

static void draw_axes_and_colorbar(const spec_ui_state_t *st, float fs)
{
    const theme_pal_t *p = get_pal(st->theme);
    const uint32_t *lut = (st->theme == SPEC_THEME_LIGHT) ? g_ui.lut_light : g_ui.lut_dark;
    uint32_t *fb = g_ui.fb;
    const float f_nyq = fs * 0.5f;
    char buf[16];

    /* Clear left Y-axis margin & bottom X-axis margin & right colorbar margin */
    ui_fill_rect(fb, 0, 46, PLOT_X0 - 1U, PLOT_Y1 - 46U + 24U, p->bg);
    ui_fill_rect(fb, 0, PLOT_Y1 + 1U, SPEC_UI_W, BTN_Y0 - (PLOT_Y1 + 1U), p->bg);
    ui_fill_rect(fb, PLOT_X1 + 1U, 46, SPEC_UI_W - (PLOT_X1 + 1U), PLOT_Y1 - 46U + 10U, p->bg);

    /* Y-axis frequency labels */
    if (st->log_scale) {
        static const float k_lf[] = { 100.0f, 300.0f, 1000.0f, 3000.0f, 10000.0f };
        static const char *const k_ll[] = { " 100", " 300", "  1k", "  3k", " 10k" };
        for (uint32_t i = 0; i < 5U; i++) {
            float t = log10f(k_lf[i] / LOG_F_MIN) / log10f(f_nyq / LOG_F_MIN);
            uint16_t y = (uint16_t)(PLOT_Y1 - 1U - (uint16_t)(t * (float)(PLOT_H - 1U)));
            fb_hline(fb, PLOT_X0 - 4U, y, 4U, p->border);
            fb_draw_text(fb, 6, (y > 6U) ? (y - 6U) : 0U, k_ll[i], &Font12, p->muted, p->bg);
        }
    } else {
        for (uint32_t khz = 0; khz <= 10U; khz += 2U) {
            float t = ((float)khz * 1000.0f) / f_nyq;
            if (t > 1.0f) t = 1.0f;
            uint16_t y = (uint16_t)(PLOT_Y1 - 1U - (uint16_t)(t * (float)(PLOT_H - 1U)));
            fb_hline(fb, PLOT_X0 - 4U, y, 4U, p->border);
            snprintf(buf, sizeof(buf), "%2lukHz", (unsigned long)khz);
            fb_draw_text(fb, 4, (y > 6U) ? (y - 6U) : 0U, buf, &Font12, p->muted, p->bg);
        }
    }

    /* X-axis time span & info (1 px pushed every 256-sample hop -> 688 px = 7.99 s) */
    float span_sec = ((float)(PLOT_W / COL_STEP_PX) * (float)SPEC_HOP_SIZE) / fs;
    snprintf(buf, sizeof(buf), "-%.1fs", (double)span_sec);
    fb_draw_text(fb, PLOT_X0, PLOT_Y1 + 6U, buf, &Font12, p->muted, p->bg);
    fb_draw_text(fb, PLOT_X1 - 28U, PLOT_Y1 + 6U, "0.0s", &Font12, p->muted, p->bg);

    char info[64];
    float df = fs / (float)st->fft_size;
    float win_ms = 1000.0f * (float)st->fft_size / fs;
    snprintf(info, sizeof(info), "Hann N=%lu (%.1fms, df=%.1fHz)  Scale:%s",
             (unsigned long)st->fft_size, (double)win_ms, (double)df,
             st->log_scale ? "Log" : "Linear");
    fb_draw_text(fb, PLOT_X0 + 126U, PLOT_Y1 + 6U, info, &Font12, p->muted, p->bg);

    /* Right colorbar */
    for (uint16_t dy = 0; dy < PLOT_H; dy++) {
        uint32_t idx = 255U - (uint32_t)((dy * 255U) / (PLOT_H - 1U));
        fb_hline(fb, CBAR_X0, (uint16_t)(PLOT_Y0 + dy), CBAR_W, lut[idx]);
    }
    fb_draw_rect(fb, CBAR_X0 - 1U, PLOT_Y0 - 1U, CBAR_W + 2U, PLOT_H + 2U, p->border);
    fb_draw_text(fb, CBAR_X0 - 6U, PLOT_Y0 - 12U, "-5dB", &Font12, p->muted, p->bg);
    fb_draw_text(fb, CBAR_X0 - 6U, PLOT_Y1 + 6U, "-85dB", &Font12, p->muted, p->bg);

    /* Plot border */
    fb_draw_rect(fb, PLOT_X0 - 1U, PLOT_Y0 - 1U, PLOT_W + 2U, PLOT_H + 2U, p->border);
}

static void draw_buttons(const spec_ui_state_t *st)
{
    const theme_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    char labels[BTN_COUNT][16];
    snprintf(labels[0], sizeof(labels[0]), "N:%lu", (unsigned long)st->fft_size);
    snprintf(labels[1], sizeof(labels[1]), "%s", st->log_scale ? "LOG 11k" : "LIN 11k");
    snprintf(labels[2], sizeof(labels[2]), "%s", st->denoise_en ? "DN:ON" : "DN:OFF");
    snprintf(labels[3], sizeof(labels[3]), "%s", st->noise_learning ? "LEARN.." : "NOISE");
    snprintf(labels[4], sizeof(labels[4]), "%s", st->frozen ? "RESUME" : "FREEZE");
    snprintf(labels[5], sizeof(labels[5]), "%s", (st->theme == SPEC_THEME_LIGHT) ? "LIGHT" : "DARK");

    for (uint32_t i = 0; i < BTN_COUNT; i++) {
        uint16_t bx = (uint16_t)(BTN_X0 + i * (BTN_W + BTN_GAP));
        uint32_t bg = p->btn_bg;
        uint32_t fg = p->text;
        if (i == 2U && st->denoise_en) { bg = p->pill_on; fg = p->pill_text; }
        if (i == 3U && st->noise_learning) { bg = p->pill_warn; fg = p->pill_text; }
        if (i == 4U && st->frozen) { bg = p->pill_off; fg = p->pill_text; }

        ui_fill_rect(fb, bx, BTN_Y0, BTN_W, BTN_H, bg);
        fb_draw_rect(fb, bx, BTN_Y0, BTN_W, BTN_H, p->border);
        uint16_t len = (uint16_t)strlen(labels[i]);
        uint16_t tx = (uint16_t)(bx + (BTN_W - len * Font16.Width) / 2U);
        fb_draw_text(fb, tx, BTN_Y0 + 14U, labels[i], &Font16, fg, bg);
    }
}

/* ---------- Waterfall column rendering & scrolling ---------- */

static void render_column_pixels(const spec_engine_t *eng,
                                 const spec_ui_state_t *st,
                                 uint32_t out_col[PLOT_H])
{
    const uint32_t *lut = (st->theme == SPEC_THEME_LIGHT) ? g_ui.lut_light : g_ui.lut_dark;
    const uint32_t n_bins = eng->fft_size / 2U;
    const float f_nyq = eng->fs * 0.5f;
    const float bin_hz = eng->fs / (float)eng->fft_size;
    const float db_span = SPEC_MAX_DB - SPEC_MIN_DB;
    const float log_step = st->log_scale ? powf(LOG_F_MIN / f_nyq, 1.0f / (float)PLOT_H) : 1.0f;
    const float lin_step = f_nyq / (float)PLOT_H;
    float f_hi = f_nyq;

    for (uint16_t dy = 0; dy < PLOT_H; dy++) {
        /* dy = 0 is top (Nyquist), dy = PLOT_H - 1 is bottom (0 Hz or LOG_F_MIN) */
        float f_lo;
        if (st->log_scale) {
            f_lo = (dy + 1U == PLOT_H) ? LOG_F_MIN : (f_hi * log_step);
        } else {
            f_lo = (dy + 1U == PLOT_H) ? 0.0f : (f_hi - lin_step);
        }

        int32_t k0 = (int32_t)floorf(f_lo / bin_hz);
        int32_t k1 = (int32_t)ceilf(f_hi / bin_hz);
        f_hi = f_lo;

        if (k0 < 0) k0 = 0;
        if (k1 > (int32_t)n_bins) k1 = (int32_t)n_bins;
        if (k1 < k0) k1 = k0;

        float best_db = SPEC_MIN_DB;
        for (int32_t k = k0; k <= k1; k++) {
            if (eng->mag_db[k] > best_db) best_db = eng->mag_db[k];
        }

        float norm = (best_db - SPEC_MIN_DB) / db_span;
        if (norm < 0.0f) norm = 0.0f;
        if (norm > 1.0f) norm = 1.0f;
        out_col[dy] = lut[(uint32_t)(norm * 255.0f + 0.5f)];
    }
}

#ifdef HOST_SIM
static void stamp_column_1px(const uint32_t col_buf[PLOT_H])
{
    const uint16_t x_col = PLOT_X1 - COL_STEP_PX;
    for (uint16_t dy = 0; dy < PLOT_H; dy++) {
        g_ui.fb[(uint32_t)(PLOT_Y0 + dy) * SPEC_UI_W + x_col] = col_buf[dy];
    }
}
#endif

/* ---------- Public API ---------- */

uint8_t spec_ui_init(uint32_t *fb, const spec_ui_state_t *st, float fs)
{
    memset(&g_ui, 0, sizeof(g_ui));
    g_ui.fb = fb;
    build_colormaps();

#ifndef HOST_SIM
    if (BSP_LCD_Init() != LCD_OK) {
        return 0;
    }
    BSP_LCD_LayerDefaultInit(0, (uint32_t)fb);
    BSP_LCD_SelectLayer(0);
    BSP_LCD_DisplayOn();
    g_ui.ts_ok = (BSP_TS_Init(SPEC_UI_W, SPEC_UI_H) == TS_OK) ? 1U : 0U;
#endif

    g_ui.ready = 1U;
    spec_ui_redraw_chrome(st, fs);
    spec_ui_clear_waterfall(st);
    g_ui.prev = *st;
    return 1U;
}

void spec_ui_clear_waterfall(const spec_ui_state_t *st)
{
    if (!g_ui.ready) return;
    const theme_pal_t *p = get_pal(st->theme);
    ui_fill_rect(g_ui.fb, PLOT_X0, PLOT_Y0, PLOT_W, PLOT_H, p->wf_bg);
#ifndef HOST_SIM
    g_ui.fifo_rd = g_ui.fifo_wr;
    g_ui.batch_cols = 0U;
    g_ui.dma_state = WF_DMA_IDLE;
#endif
}

void spec_ui_redraw_chrome(const spec_ui_state_t *st, float fs)
{
    if (!g_ui.ready) return;
    const theme_pal_t *p = get_pal(st->theme);
    /* Clear top & bottom margins without erasing waterfall contents */
    ui_fill_rect(g_ui.fb, 0, 45, SPEC_UI_W, PLOT_Y0 - 46U, p->bg);
    ui_fill_rect(g_ui.fb, 0, BTN_Y0 - 6U, SPEC_UI_W, SPEC_UI_H - (BTN_Y0 - 6U), p->bg);
    draw_topbar(st);
    draw_axes_and_colorbar(st, fs);
    draw_buttons(st);
}

void spec_ui_update_chrome(const spec_ui_state_t *st, float fs)
{
    if (!g_ui.ready) return;
    if (st->theme != g_ui.prev.theme) {
        spec_ui_redraw_chrome(st, fs);
        spec_ui_clear_waterfall(st);
        g_ui.prev = *st;
        return;
    }
    if (st->active_linein != g_ui.prev.active_linein ||
        st->denoise_en != g_ui.prev.denoise_en ||
        st->noise_learning != g_ui.prev.noise_learning ||
        st->frozen != g_ui.prev.frozen) {
        draw_topbar(st);
        draw_buttons(st);
    }
    if (st->log_scale != g_ui.prev.log_scale || st->fft_size != g_ui.prev.fft_size) {
        draw_axes_and_colorbar(st, fs);
        draw_buttons(st);
    }
    g_ui.prev = *st;
}

void spec_ui_push_column(const spec_engine_t *eng, const spec_ui_state_t *st)
{
    if (!g_ui.ready || st->frozen) return;

#ifndef HOST_SIM
    g_ui.col_produced++;
    if ((uint32_t)(g_ui.fifo_wr - g_ui.fifo_rd) >= WF_FIFO_SLOTS) {
        g_ui.col_dropped++;
        return;
    }
    uint32_t slot = g_ui.fifo_wr & (WF_FIFO_SLOTS - 1U);
    uint32_t t0 = DWT->CYCCNT;
    render_column_pixels(eng, st, g_ui.col_fifo[slot]);
    g_ui.last_col_cpu_cycles = DWT->CYCCNT - t0;
    g_ui.fifo_wr++;
#else
    const uint32_t copy_w = PLOT_W - COL_STEP_PX;
    for (uint16_t row = 0; row < PLOT_H; row++) {
        uint32_t *line = &g_ui.fb[(uint32_t)(PLOT_Y0 + row) * SPEC_UI_W + PLOT_X0];
        memmove(line, line + COL_STEP_PX, copy_w * sizeof(uint32_t));
    }
    uint32_t col_buf[PLOT_H];
    render_column_pixels(eng, st, col_buf);
    stamp_column_1px(col_buf);
#endif
}

#ifndef HOST_SIM
static void wf_advance_active_dma(void)
{
    if (g_ui.dma_state == WF_DMA_IDLE) return;
    if ((DMA2D->CR & DMA2D_CR_START) != 0U) return;

    if (g_ui.dma_state == WF_DMA_PASS1) {
        /* Pass 2 (non-blocking): Copy scratch -> [PLOT_X0 .. PLOT_X1 - shift_px) */
        const uint32_t shift_px = g_ui.batch_cols * COL_STEP_PX;
        const uint32_t copy_w = PLOT_W - shift_px;
        uint32_t dst_addr = (uint32_t)&g_ui.fb[(uint32_t)PLOT_Y0 * SPEC_UI_W + PLOT_X0];
        dma2d_start_m2m(WF_SCRATCH_ADDR, dst_addr, copy_w, PLOT_H, 0U, SPEC_UI_W - copy_w);
        g_ui.dma_state = WF_DMA_PASS2;
        return;
    }

    /* Pass 2 done: stamp all batch_cols columns chronologically at the right edge */
    DMA2D->IFCR = DMA2D_IFCR_CTCIF | DMA2D_IFCR_CTEIF | DMA2D_IFCR_CCEIF;
    const uint32_t n = g_ui.batch_cols;
    const uint16_t x_base = (uint16_t)(PLOT_X1 - n * COL_STEP_PX);
    for (uint16_t dy = 0; dy < PLOT_H; dy++) {
        uint32_t *dst = &g_ui.fb[(uint32_t)(PLOT_Y0 + dy) * SPEC_UI_W + x_base];
        for (uint32_t c = 0; c < n; c++) {
            uint32_t slot = (g_ui.fifo_rd + c) & (WF_FIFO_SLOTS - 1U);
            dst[c] = g_ui.col_fifo[slot][dy];
        }
    }
    g_ui.fifo_rd += n;
    g_ui.batch_cols = 0U;
    g_ui.last_dma2d_cycles = DWT->CYCCNT - g_ui.dma_t0;
    g_ui.dma_state = WF_DMA_IDLE;
}

void spec_ui_service_dma(void)
{
    if (!g_ui.ready) return;

    wf_advance_active_dma();
    if (g_ui.dma_state != WF_DMA_IDLE) return;

    /* Trigger next 2-pass batch scroll once >= WF_BATCH_COLS columns are queued */
    uint32_t avail = (uint32_t)(g_ui.fifo_wr - g_ui.fifo_rd);
    if (avail >= WF_BATCH_COLS) {
        uint32_t n = (avail > WF_FIFO_SLOTS) ? WF_FIFO_SLOTS : avail;
        uint32_t shift_px = n * COL_STEP_PX;
        uint32_t copy_w = PLOT_W - shift_px;
        uint32_t src_addr = (uint32_t)&g_ui.fb[(uint32_t)PLOT_Y0 * SPEC_UI_W + PLOT_X0 + shift_px];
        g_ui.batch_cols = n;
        g_ui.dma_t0 = DWT->CYCCNT;
        dma2d_start_m2m(src_addr, WF_SCRATCH_ADDR, copy_w, PLOT_H, SPEC_UI_W - copy_w, 0U);
        g_ui.dma_state = WF_DMA_PASS1;
    }
}

uint8_t spec_ui_is_scrolling(void)
{
    return (g_ui.dma_state != WF_DMA_IDLE) ? 1U : 0U;
}

uint32_t spec_ui_last_dma2d_cycles(void)
{
    return g_ui.last_dma2d_cycles;
}

uint32_t spec_ui_last_col_cpu_cycles(void)
{
    return g_ui.last_col_cpu_cycles;
}

uint32_t spec_ui_col_produced(void)
{
    return g_ui.col_produced;
}

uint32_t spec_ui_col_dropped(void)
{
    return g_ui.col_dropped;
}

void spec_ui_reset_stats(void)
{
    g_ui.col_produced = 0U;
    g_ui.col_dropped = 0U;
}

void spec_ui_bench_scroll(const spec_engine_t *eng,
                          uint32_t *out_dma2d_cyc,
                          uint32_t *out_col_lin_cyc,
                          uint32_t *out_col_log_cyc)
{
    if (!g_ui.ready) {
        if (out_dma2d_cyc)   *out_dma2d_cyc = 0U;
        if (out_col_lin_cyc) *out_col_lin_cyc = 0U;
        if (out_col_log_cyc) *out_col_log_cyc = 0U;
        return;
    }

    const uint32_t shift_px = WF_BATCH_COLS * COL_STEP_PX;
    const uint32_t copy_w = PLOT_W - shift_px;
    uint32_t src_addr = (uint32_t)&g_ui.fb[(uint32_t)PLOT_Y0 * SPEC_UI_W + PLOT_X0 + shift_px];
    uint32_t dst_addr = (uint32_t)&g_ui.fb[(uint32_t)PLOT_Y0 * SPEC_UI_W + PLOT_X0];

    dma2d_wait_idle();
    g_ui.dma_state = WF_DMA_IDLE;

    /* Benchmark Linear & Log column CPU rendering (340 px) */
    spec_ui_state_t st;
    memset(&st, 0, sizeof(st));
    st.theme = SPEC_THEME_DARK;
    st.fft_size = eng->fft_size;

    st.log_scale = 0U;
    render_column_pixels(eng, &st, g_ui.col_fifo[0]); /* warm-up */
    __disable_irq();
    uint32_t t0 = DWT->CYCCNT;
    render_column_pixels(eng, &st, g_ui.col_fifo[0]);
    uint32_t lin_cyc = DWT->CYCCNT - t0;
    __enable_irq();

    st.log_scale = 1U;
    render_column_pixels(eng, &st, g_ui.col_fifo[0]); /* warm-up */
    __disable_irq();
    t0 = DWT->CYCCNT;
    render_column_pixels(eng, &st, g_ui.col_fifo[0]);
    uint32_t log_cyc = DWT->CYCCNT - t0;
    __enable_irq();

    /* Benchmark 2-pass DMA2D batch scroll (684x340 ARGB8888, 4 cols = 46.4 ms budget) */
    dma2d_start_m2m(src_addr, WF_SCRATCH_ADDR, copy_w, PLOT_H, SPEC_UI_W - copy_w, 0U);
    dma2d_wait_idle();
    dma2d_start_m2m(WF_SCRATCH_ADDR, dst_addr, copy_w, PLOT_H, 0U, SPEC_UI_W - copy_w);
    dma2d_wait_idle(); /* warm-up */

    t0 = DWT->CYCCNT;
    dma2d_start_m2m(src_addr, WF_SCRATCH_ADDR, copy_w, PLOT_H, SPEC_UI_W - copy_w, 0U);
    dma2d_wait_idle();
    dma2d_start_m2m(WF_SCRATCH_ADDR, dst_addr, copy_w, PLOT_H, 0U, SPEC_UI_W - copy_w);
    dma2d_wait_idle();
    uint32_t dma_cyc = DWT->CYCCNT - t0;

    g_ui.last_dma2d_cycles = dma_cyc;
    g_ui.last_col_cpu_cycles = lin_cyc;

    if (out_dma2d_cyc)   *out_dma2d_cyc = dma_cyc;
    if (out_col_lin_cyc) *out_col_lin_cyc = lin_cyc;
    if (out_col_log_cyc) *out_col_log_cyc = log_cyc;
}

spec_ui_evt_t spec_ui_poll_touch(uint32_t now_ms)
{
    if (!g_ui.ready || !g_ui.ts_ok) return SPEC_UI_EVT_NONE;
    if (now_ms - g_ui.last_touch_ms < 220U) return SPEC_UI_EVT_NONE;

    TS_StateTypeDef ts;
    if (BSP_TS_GetState(&ts) != TS_OK || ts.touchDetected == 0U) return SPEC_UI_EVT_NONE;

    uint16_t x = ts.touchX[0];
    uint16_t y = ts.touchY[0];
    if (y >= BTN_Y0 && y <= BTN_Y0 + BTN_H) {
        for (uint32_t i = 0; i < BTN_COUNT; i++) {
            uint16_t bx = (uint16_t)(BTN_X0 + i * (BTN_W + BTN_GAP));
            if (x >= bx && x <= bx + BTN_W) {
                g_ui.last_touch_ms = now_ms;
                return (spec_ui_evt_t)(SPEC_UI_EVT_CYCLE_SIZE + i);
            }
        }
    }
    return SPEC_UI_EVT_NONE;
}
#endif
