#include "dtmf_ui.h"

#include <stdio.h>
#include <string.h>

#ifndef HOST_SIM
#include "stm32f769i_discovery_lcd.h"
#endif

/* Bar chart geometry */
#define BAR_TOP             92U
#define BAR_BOT             272U
#define BAR_HEIGHT          (BAR_BOT - BAR_TOP) /* 180 px => 3 px/dB over [-60, 0] dBFS */
#define BAR_WIDTH           68U
#define DIVIDER_X           448U

/* Horizontal gridlines and detection threshold Y positions */
#define Y_GRID_0            92U
#define Y_GRID_N20          152U
#define Y_GRID_N40          212U
#define Y_THRESH            218U /* -42 dBFS */

/* Decoded digits panel geometry */
#define DIGITS_Y            362U
#define DIGIT_W_3X          (17U * 3U)          /* 51 px (Font24 * 3) */
#define DIGIT_H_3X          (24U * 3U)          /* 72 px (Font24 * 3) */
#define DIGIT_STEP_X        54U
#define DIGIT_START_X       24U

#define REJ_HOLD_FRAMES     8U

typedef struct {
    uint32_t bg;
    uint32_t topbar;
    uint32_t card;
    uint32_t border;
    uint32_t grid;
    uint32_t text;
    uint32_t muted;
    uint32_t amber;
    uint32_t gold;
    uint32_t bar_cap;
    uint32_t pill_on;
    uint32_t pill_off;
    uint32_t pill_text;
    uint32_t low_idle;
    uint32_t low_act;
    uint32_t high_idle;
    uint32_t high_act;
    uint32_t digit_old;
} dtmf_pal_t;

static const dtmf_pal_t k_pal_dark = {
    .bg        = 0xFF0F172AU,
    .topbar    = 0xFF1E293BU,
    .card      = 0xFF162033U,
    .border    = 0xFF334155U,
    .grid      = 0xFF263449U,
    .text      = 0xFFF1F5F9U,
    .muted     = 0xFF94A3B8U,
    .amber     = 0xFFF59E0BU,
    .gold      = 0xFFFACC15U,
    .bar_cap   = 0xFFFFFFFFU,
    .pill_on   = 0xFF16A34AU,
    .pill_off  = 0xFFDC2626U,
    .pill_text = 0xFFFFFFFFU,
    .low_idle  = 0xFF0EA5E9U,
    .low_act   = 0xFF22D3EEU,
    .high_idle = 0xFF10B981U,
    .high_act  = 0xFF4ADE80U,
    .digit_old = 0xFF0EA5E9U
};

static const dtmf_pal_t k_pal_light = {
    .bg        = 0xFFFFFFFFU,
    .topbar    = 0xFFF1F5F9U,
    .card      = 0xFFFFFFFFU,
    .border    = 0xFF94A3B8U,
    .grid      = 0xFFE2E8F0U,
    .text      = 0xFF0F172AU,
    .muted     = 0xFF475569U,
    .amber     = 0xFFDC2626U,
    .gold      = 0xFFB45309U,
    .bar_cap   = 0xFF0F172AU,
    .pill_on   = 0xFF15803DU,
    .pill_off  = 0xFFB91C1CU,
    .pill_text = 0xFFFFFFFFU,
    .low_idle  = 0xFF93C5FDU,
    .low_act   = 0xFF0369A1U,
    .high_idle = 0xFF86EFACU,
    .high_act  = 0xFF15803DU,
    .digit_old = 0xFF0369A1U
};

static const uint16_t k_bar_x[DTMF_NUM_TONES] = {
    80U, 170U, 260U, 350U, 478U, 574U, 670U
};

static const char *const k_freq_labels[DTMF_NUM_TONES] = {
    "697", "770", "852", "941", "1209", "1336", "1477"
};

static struct {
    uint32_t  *fb;
    uint8_t    ready;
    fb_theme_t theme;
    uint8_t    prev_harm_en;
    uint8_t    prev_linein;
    uint8_t    prev_mon;
    uint32_t   prev_cpu_x10;
    uint8_t    prev_status_mode;
    char       prev_active_digit;
    uint8_t    rej_hold_cnt;
    float      smooth_db[DTMF_NUM_TONES];
    uint16_t   prev_bar_h[DTMF_NUM_TONES];
    uint8_t    prev_bar_act[DTMF_NUM_TONES];
    int16_t    prev_db_int[DTMF_NUM_TONES];
    uint32_t   prev_history_seq;
    uint32_t   prev_total_digits;
} g_ui;

static inline const dtmf_pal_t *get_pal(void)
{
    return (g_ui.theme == FB_THEME_LIGHT) ? &k_pal_light : &k_pal_dark;
}

static void draw_dashed_hline(uint16_t x0, uint16_t x1, uint16_t y, uint32_t color)
{
    for (uint16_t x = x0; x <= x1; x++) {
        if (((x >> 2) & 1U) == 0U) {
            fb_pixel(g_ui.fb, x, y, color);
        }
    }
}

static void draw_dashed_vline(uint16_t x, uint16_t y0, uint16_t y1, uint32_t color)
{
    for (uint16_t y = y0; y <= y1; y++) {
        if (((y >> 2) & 1U) == 0U) {
            fb_pixel(g_ui.fb, x, y, color);
        }
    }
}

static void restore_plot_grid_slice(uint16_t x0, uint16_t x1, uint16_t y_top, uint16_t y_bot_excl)
{
    const dtmf_pal_t *p = get_pal();
    if (Y_GRID_0 >= y_top && Y_GRID_0 < y_bot_excl)     draw_dashed_hline(x0, x1, Y_GRID_0, p->grid);
    if (Y_GRID_N20 >= y_top && Y_GRID_N20 < y_bot_excl) draw_dashed_hline(x0, x1, Y_GRID_N20, p->grid);
    if (Y_GRID_N40 >= y_top && Y_GRID_N40 < y_bot_excl) draw_dashed_hline(x0, x1, Y_GRID_N40, p->grid);
    if (Y_THRESH >= y_top && Y_THRESH < y_bot_excl)     draw_dashed_hline(x0, x1, Y_THRESH, p->amber);
}

static void draw_text_centered(uint16_t y, const char *s, const sFONT *font, uint32_t fg, uint32_t bg)
{
    uint16_t len = (uint16_t)strlen(s);
    uint16_t w = (uint16_t)(len * font->Width);
    uint16_t x = (w < FB_UI_W) ? (uint16_t)((FB_UI_W - w) / 2U) : 0U;
    fb_draw_text(g_ui.fb, x, y, s, font, fg, bg);
}

/* Draw one Font24 glyph scaled 3x (51x72 px) directly into the ARGB8888 framebuffer */
static void draw_char_scaled3(uint16_t x, uint16_t y, char ch, uint32_t fg, uint32_t bg)
{
    if ((uint8_t)ch < ' ' || (uint8_t)ch > '~') ch = ' ';
    const uint32_t w = Font24.Width;
    const uint32_t h = Font24.Height;
    const uint32_t bpr = (w + 7U) / 8U;
    const uint8_t *glyph = &Font24.table[((uint32_t)(uint8_t)ch - ' ') * h * bpr];
    uint32_t *fb = g_ui.fb;

    for (uint32_t row = 0; row < h; row++) {
        const uint8_t *prow = &glyph[row * bpr];
        uint32_t bits = ((uint32_t)prow[0] << 16) | ((uint32_t)prow[1] << 8) | (uint32_t)prow[2];
        uint32_t dst_y0 = y + row * 3U;
        for (uint32_t col = 0; col < w; col++) {
            uint32_t px = (bits & (1UL << (23U - col))) ? fg : bg;
            uint32_t dst_x0 = x + col * 3U;
            for (uint32_t dy = 0; dy < 3U; dy++) {
                uint32_t *dst = &fb[(dst_y0 + dy) * FB_UI_W + dst_x0];
                dst[0] = px;
                dst[1] = px;
                dst[2] = px;
            }
        }
    }
}

static void draw_harm_pill(uint8_t en)
{
    const dtmf_pal_t *p = get_pal();
    uint32_t bg = en ? p->pill_on : p->pill_off;
    fb_fill_rect(g_ui.fb, 608U, 8U, 178U, 32U, bg);
    fb_draw_text(g_ui.fb, 625U, 16U, en ? "2nd-Harm: ON " : "2nd-Harm: OFF", &Font16, p->pill_text, bg);
}

static void draw_input_label(uint8_t active_linein)
{
    const dtmf_pal_t *p = get_pal();
    fb_draw_text(g_ui.fb, 296U, 16U, active_linein ? "IN:LINE" : "IN:MIC ", &Font16, p->text, p->topbar);
}

static void draw_mon_cpu_label(uint8_t mon, uint32_t cpu_x10)
{
    const dtmf_pal_t *p = get_pal();
    char buf[24];
    unsigned long whole = (unsigned long)(cpu_x10 / 10U);
    unsigned long frac  = (unsigned long)(cpu_x10 % 10U);
    if (whole > 99UL) { whole = 99UL; frac = 9UL; }
    if (cpu_x10 > 0U) {
        snprintf(buf, sizeof(buf), "MON:%-3s CPU:%2lu.%lu%%", mon ? "ON" : "OFF", whole, frac);
    } else {
        snprintf(buf, sizeof(buf), "MON:%-3s  fs: 8kHz", mon ? "ON" : "OFF");
    }
    fb_draw_text(g_ui.fb, 392U, 16U, buf, &Font16, p->text, p->topbar);
}

static void draw_status_badge(uint8_t mode, char digit)
{
    const dtmf_pal_t *p = get_pal();
    char buf[16];
    uint32_t col = p->muted;

    if (mode == 1U) {
        snprintf(buf, sizeof(buf), "KEY: %c  ", digit ? digit : ' ');
        col = p->gold;
    } else if (mode == 2U) {
        snprintf(buf, sizeof(buf), "2H REJ  ");
        col = p->amber;
    } else {
        snprintf(buf, sizeof(buf), "IDLE    ");
        col = p->muted;
    }
    fb_draw_text(g_ui.fb, 682U, 64U, buf, &Font16, col, p->card);
}

static uint16_t db_to_bar_h(float db)
{
    if (db <= DTMF_MIN_DB) return 0U;
    if (db >= DTMF_MAX_DB) return BAR_HEIGHT;
    float h = (db - DTMF_MIN_DB) * ((float)BAR_HEIGHT / (DTMF_MAX_DB - DTMF_MIN_DB));
    if (h < 0.0f) return 0U;
    if (h > (float)BAR_HEIGHT) return BAR_HEIGHT;
    return (uint16_t)(h + 0.5f);
}

static void draw_bar_delta(uint32_t idx, uint16_t new_h, uint8_t new_act)
{
    const dtmf_pal_t *p = get_pal();
    uint32_t *fb = g_ui.fb;
    uint16_t x = k_bar_x[idx];
    uint16_t prev_h = g_ui.prev_bar_h[idx];
    uint8_t prev_act = g_ui.prev_bar_act[idx];
    uint32_t bar_col = (idx < DTMF_NUM_LOW)
                           ? (new_act ? p->low_act : p->low_idle)
                           : (new_act ? p->high_act : p->high_idle);

    if (new_act != prev_act) {
        if (new_h < prev_h) {
            uint16_t y_old_top = (uint16_t)(BAR_BOT - prev_h);
            uint16_t y_new_top = (uint16_t)(BAR_BOT - new_h);
            fb_fill_rect(fb, x, y_old_top, BAR_WIDTH, (uint16_t)(y_new_top - y_old_top), p->card);
            restore_plot_grid_slice(x, (uint16_t)(x + BAR_WIDTH - 1U), y_old_top, y_new_top);
        }
        if (new_h > 0U) {
            uint16_t y_new_top = (uint16_t)(BAR_BOT - new_h);
            fb_fill_rect(fb, x, y_new_top, BAR_WIDTH, new_h, bar_col);
            uint16_t cap_h = (new_h < 3U) ? new_h : 3U;
            fb_fill_rect(fb, x, y_new_top, BAR_WIDTH, cap_h, p->bar_cap);
        }
    } else if (new_h != prev_h) {
        if (prev_h > 0U && new_h > prev_h) {
            uint16_t old_cap_h = (prev_h < 3U) ? prev_h : 3U;
            uint16_t y_old_top = (uint16_t)(BAR_BOT - prev_h);
            fb_fill_rect(fb, x, y_old_top, BAR_WIDTH, old_cap_h, bar_col);
        }
        if (new_h > prev_h) {
            uint16_t y_new_top = (uint16_t)(BAR_BOT - new_h);
            fb_fill_rect(fb, x, y_new_top, BAR_WIDTH, (uint16_t)(new_h - prev_h), bar_col);
        } else {
            uint16_t y_old_top = (uint16_t)(BAR_BOT - prev_h);
            uint16_t y_new_top = (uint16_t)(BAR_BOT - new_h);
            fb_fill_rect(fb, x, y_old_top, BAR_WIDTH, (uint16_t)(y_new_top - y_old_top), p->card);
            restore_plot_grid_slice(x, (uint16_t)(x + BAR_WIDTH - 1U), y_old_top, y_new_top);
        }
        if (new_h > 0U) {
            uint16_t y_new_top = (uint16_t)(BAR_BOT - new_h);
            uint16_t cap_h = (new_h < 3U) ? new_h : 3U;
            fb_fill_rect(fb, x, y_new_top, BAR_WIDTH, cap_h, p->bar_cap);
        }
    }

    g_ui.prev_bar_h[idx] = new_h;
    g_ui.prev_bar_act[idx] = new_act;
}

static void draw_bar_db_text(uint32_t idx, int16_t db_int)
{
    const dtmf_pal_t *p = get_pal();
    char buf[16];
    snprintf(buf, sizeof(buf), "%3ddB", (int)db_int);
    fb_draw_text(g_ui.fb, (uint16_t)(k_bar_x[idx] + 16U), 298U, buf, &Font12, p->muted, p->card);
}

static void draw_digits_panel(const char *history, uint8_t len, uint32_t total)
{
    const dtmf_pal_t *p = get_pal();
    char cnt_buf[20];
    snprintf(cnt_buf, sizeof(cnt_buf), "Total:%4lu", (unsigned long)total);
    fb_draw_text(g_ui.fb, 640U, 335U, cnt_buf, &Font16, p->muted, p->card);

    fb_fill_rect(g_ui.fb, 20U, 358U, 758U, 88U, p->card);

    if (len == 0U || history == NULL) {
        draw_text_centered(388U, "Listening for DTMF tones...", &Font20, p->muted, p->card);
        return;
    }

    if (len > DTMF_HISTORY_MAX) len = DTMF_HISTORY_MAX;

    for (uint8_t i = 0; i < len; i++) {
        uint16_t sx = (uint16_t)(DIGIT_START_X + (uint16_t)i * DIGIT_STEP_X);
        uint8_t is_newest = (i == (uint8_t)(len - 1U));
        uint32_t fg = is_newest ? p->gold : p->digit_old;

        draw_char_scaled3(sx, DIGITS_Y, history[i], fg, p->card);
        fb_fill_rect(g_ui.fb, sx, 438U, DIGIT_W_3X, is_newest ? 3U : 2U, is_newest ? p->gold : p->border);
    }
}

static void draw_static_chrome(void)
{
    const dtmf_pal_t *p = get_pal();
    uint32_t *fb = g_ui.fb;

    fb_clear(fb, p->bg);

    /* 1. Top status bar */
    fb_fill_rect(fb, 0U, 0U, FB_UI_W, 47U, p->topbar);
    fb_hline(fb, 0U, 47U, FB_UI_W, p->border);
    fb_draw_text(fb, 14U, 14U, "DTMF Goertzel N=205", &Font20, p->text, p->topbar);

    /* 2. Upper spectrum card */
    fb_fill_rect(fb, 12U, 56U, 775U, 262U, p->card);
    fb_draw_rect(fb, 12U, 56U, 775U, 262U, p->border);

    fb_draw_text(fb, 166U, 64U, "LOW GROUP (Row)", &Font16, p->low_act, p->card);
    fb_draw_text(fb, 490U, 64U, "HIGH GROUP (Col)", &Font16, p->high_act, p->card);

    fb_draw_text(fb, 18U, 86U,  "  0", &Font12, p->muted, p->card);
    fb_draw_text(fb, 18U, 146U, "-20", &Font12, p->muted, p->card);
    fb_draw_text(fb, 18U, 206U, "-40", &Font12, p->muted, p->card);
    fb_draw_text(fb, 18U, 264U, "-60", &Font12, p->muted, p->card);

    fb_vline(fb, 46U, BAR_TOP, BAR_HEIGHT, p->border);
    fb_hline(fb, 46U, BAR_BOT, 722U, p->border);

    draw_dashed_hline(48U, 442U, Y_GRID_0, p->grid);
    draw_dashed_hline(454U, 768U, Y_GRID_0, p->grid);
    draw_dashed_hline(48U, 442U, Y_GRID_N20, p->grid);
    draw_dashed_hline(454U, 768U, Y_GRID_N20, p->grid);
    draw_dashed_hline(48U, 442U, Y_GRID_N40, p->grid);
    draw_dashed_hline(454U, 768U, Y_GRID_N40, p->grid);
    draw_dashed_hline(48U, 442U, Y_THRESH, p->amber);
    draw_dashed_hline(454U, 768U, Y_THRESH, p->amber);
    draw_dashed_vline(DIVIDER_X, 66U, 310U, p->border);

    for (uint32_t k = 0; k < DTMF_NUM_TONES; k++) {
        uint16_t off = (k < DTMF_NUM_LOW) ? 17U : 12U;
        fb_draw_text(fb, (uint16_t)(k_bar_x[k] + off), 278U, k_freq_labels[k], &Font16, p->text, p->card);
    }

    /* 3. Lower decoded-digits card */
    fb_fill_rect(fb, 12U, 328U, 775U, 124U, p->card);
    fb_draw_rect(fb, 12U, 328U, 775U, 124U, p->border);
    fb_draw_text(fb, 24U, 335U, "DECODED DIGITS (last 14)", &Font16, p->text, p->card);

    /* 4. Bottom hint footer */
    draw_text_centered(460U,
                       "USER btn: 2nd-Harm | UART: [2] 2nd-Harm  [c] Clear  [t] Theme  [m] Mon  [i] Input  [+/-] Vol",
                       &Font12, p->muted, p->bg);
}

static void reset_cached_state(void)
{
    for (uint32_t k = 0; k < DTMF_NUM_TONES; k++) {
        g_ui.prev_bar_h[k] = 0U;
        g_ui.prev_bar_act[k] = 0U;
        g_ui.prev_db_int[k] = 999;
    }
    g_ui.prev_harm_en = 0xFFU;
    g_ui.prev_linein = 0xFFU;
    g_ui.prev_mon = 0xFFU;
    g_ui.prev_cpu_x10 = 0xFFFFFFFFUL;
    g_ui.prev_status_mode = 0xFFU;
    g_ui.prev_history_seq = 0xFFFFFFFFUL;
}

uint8_t dtmf_ui_init_fb(uint32_t *fb, fb_theme_t theme)
{
    memset(&g_ui, 0, sizeof(g_ui));
    g_ui.fb = fb;
    g_ui.theme = theme;
    for (uint32_t k = 0; k < DTMF_NUM_TONES; k++) {
        g_ui.smooth_db[k] = DTMF_MIN_DB;
    }
    reset_cached_state();

    draw_static_chrome();
    draw_harm_pill(1U);
    draw_input_label(0U);
    draw_mon_cpu_label(1U, 0U);
    draw_status_badge(0U, '\0');
    for (uint32_t k = 0; k < DTMF_NUM_TONES; k++) {
        draw_bar_db_text(k, (int16_t)DTMF_MIN_DB);
        g_ui.prev_db_int[k] = (int16_t)DTMF_MIN_DB;
    }
    draw_digits_panel(NULL, 0U, 0U);

    g_ui.prev_harm_en = 1U;
    g_ui.prev_linein = 0U;
    g_ui.prev_mon = 1U;
    g_ui.prev_cpu_x10 = 0U;
    g_ui.prev_status_mode = 0U;
    g_ui.prev_history_seq = 0U;
    g_ui.prev_total_digits = 0U;
    g_ui.ready = 1U;
    return 1U;
}

#ifndef HOST_SIM
uint8_t dtmf_ui_init(void)
{
    if (BSP_LCD_Init() != LCD_OK) return 0U;
    BSP_LCD_LayerDefaultInit(LTDC_ACTIVE_LAYER_BACKGROUND, LCD_FB_START_ADDRESS);
    BSP_LCD_SelectLayer(LTDC_ACTIVE_LAYER_BACKGROUND);
    BSP_LCD_DisplayOn();
    return dtmf_ui_init_fb((uint32_t *)LCD_FB_START_ADDRESS, FB_THEME_DARK);
}
#endif

void dtmf_ui_update(const dtmf_ui_state_t *st)
{
    if (!g_ui.ready || st == NULL) return;

    if (st->theme != g_ui.theme) {
        g_ui.theme = st->theme;
        draw_static_chrome();
        reset_cached_state();
    }

    if (st->harm_check_en != g_ui.prev_harm_en) {
        draw_harm_pill(st->harm_check_en);
        g_ui.prev_harm_en = st->harm_check_en;
    }
    if (st->active_linein != g_ui.prev_linein) {
        draw_input_label(st->active_linein);
        g_ui.prev_linein = st->active_linein;
    }
    if (st->monitor_on != g_ui.prev_mon || st->cpu_pct_x10 != g_ui.prev_cpu_x10) {
        draw_mon_cpu_label(st->monitor_on, st->cpu_pct_x10);
        g_ui.prev_mon = st->monitor_on;
        g_ui.prev_cpu_x10 = st->cpu_pct_x10;
    }

    if (st->harm_rejected && st->harm_check_en) {
        g_ui.rej_hold_cnt = REJ_HOLD_FRAMES;
    } else if (g_ui.rej_hold_cnt > 0U) {
        g_ui.rej_hold_cnt--;
    }

    uint8_t status_mode = 0U;
    if (st->active_digit != '\0') {
        status_mode = 1U;
    } else if (g_ui.rej_hold_cnt > 0U && st->harm_check_en) {
        status_mode = 2U;
    }
    if (status_mode != g_ui.prev_status_mode ||
        (status_mode == 1U && st->active_digit != g_ui.prev_active_digit)) {
        draw_status_badge(status_mode, st->active_digit);
        g_ui.prev_status_mode = status_mode;
        g_ui.prev_active_digit = st->active_digit;
    }

    for (uint32_t k = 0; k < DTMF_NUM_TONES; k++) {
        float raw = st->tone_db[k];
        if (raw < DTMF_MIN_DB) raw = DTMF_MIN_DB;
        if (raw > DTMF_MAX_DB) raw = DTMF_MAX_DB;

        if (raw >= g_ui.smooth_db[k]) g_ui.smooth_db[k] = raw;
        else g_ui.smooth_db[k] = 0.72f * g_ui.smooth_db[k] + 0.28f * raw;

        uint8_t act = 0U;
        if (k < DTMF_NUM_LOW) act = ((int8_t)k == st->active_row) ? 1U : 0U;
        else act = ((int8_t)(k - DTMF_NUM_LOW) == st->active_col) ? 1U : 0U;

        uint16_t h = db_to_bar_h(g_ui.smooth_db[k]);
        draw_bar_delta(k, h, act);

        int16_t db_int = (int16_t)(g_ui.smooth_db[k] - 0.5f);
        if (g_ui.smooth_db[k] >= 0.0f) db_int = 0;
        if (db_int < -60) db_int = -60;
        if (db_int != g_ui.prev_db_int[k]) {
            draw_bar_db_text(k, db_int);
            g_ui.prev_db_int[k] = db_int;
        }
    }

    if (st->history_seq != g_ui.prev_history_seq || st->total_digits != g_ui.prev_total_digits) {
        draw_digits_panel(st->history, st->history_len, st->total_digits);
        g_ui.prev_history_seq = st->history_seq;
        g_ui.prev_total_digits = st->total_digits;
    }
}
