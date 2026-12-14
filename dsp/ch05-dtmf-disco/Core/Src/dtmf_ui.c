#include "dtmf_ui.h"

#include "stm32f769i_discovery_lcd.h"

#include <stdio.h>
#include <string.h>

/* Screen dimensions (800x480 landscape DSI video mode) */
#define UI_WIDTH            800U
#define UI_HEIGHT           480U

/* Dark slate color palette (ARGB8888) */
#define COL_BG              0xFF0F172AU
#define COL_TOPBAR          0xFF1E293BU
#define COL_CARD            0xFF162033U
#define COL_BORDER          0xFF334155U
#define COL_GRID            0xFF263449U
#define COL_TEXT            0xFFF1F5F9U
#define COL_MUTED           0xFF94A3B8U
#define COL_AMBER           0xFFF59E0BU
#define COL_GOLD            0xFFFACC15U
#define COL_WHITE           0xFFFFFFFFU

#define COL_PILL_ON         0xFF16A34AU
#define COL_PILL_OFF        0xFFDC2626U

#define COL_LOW_IDLE        0xFF0EA5E9U
#define COL_LOW_ACT         0xFF22D3EEU
#define COL_HIGH_IDLE       0xFF10B981U
#define COL_HIGH_ACT        0xFF4ADE80U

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

/* Hold "2H REJ" indicator briefly so human eye catches transient speech rejections */
#define REJ_HOLD_FRAMES     8U

static const uint16_t k_bar_x[DTMF_NUM_TONES] = {
    80U, 170U, 260U, 350U, 478U, 574U, 670U
};

static const char *const k_freq_labels[DTMF_NUM_TONES] = {
    "697", "770", "852", "941", "1209", "1336", "1477"
};

/* Cached previous state for zero-flicker dirty-region updates */
static struct {
    uint8_t ready;
    uint8_t prev_harm_en;
    uint8_t prev_linein;
    uint8_t prev_mon;
    uint32_t prev_cpu_x10;
    uint8_t prev_status_mode;   /* 0=idle, 1=key, 2=2h_rej */
    char prev_active_digit;
    uint8_t rej_hold_cnt;
    float smooth_db[DTMF_NUM_TONES];
    uint16_t prev_bar_h[DTMF_NUM_TONES];
    uint8_t prev_bar_act[DTMF_NUM_TONES];
    int16_t prev_db_int[DTMF_NUM_TONES];
    uint32_t prev_history_seq;
    uint32_t prev_total_digits;
} g_ui;

static void draw_dashed_hline(uint16_t x0, uint16_t x1, uint16_t y, uint32_t color)
{
    for (uint16_t x = x0; x <= x1; x++) {
        if (((x >> 2) & 1U) == 0U) {
            BSP_LCD_DrawPixel(x, y, color);
        }
    }
}

static void draw_dashed_vline(uint16_t x, uint16_t y0, uint16_t y1, uint32_t color)
{
    for (uint16_t y = y0; y <= y1; y++) {
        if (((y >> 2) & 1U) == 0U) {
            BSP_LCD_DrawPixel(x, y, color);
        }
    }
}

static void restore_plot_grid_slice(uint16_t x0, uint16_t x1, uint16_t y_top, uint16_t y_bot_excl)
{
    if (Y_GRID_0 >= y_top && Y_GRID_0 < y_bot_excl) {
        draw_dashed_hline(x0, x1, Y_GRID_0, COL_GRID);
    }
    if (Y_GRID_N20 >= y_top && Y_GRID_N20 < y_bot_excl) {
        draw_dashed_hline(x0, x1, Y_GRID_N20, COL_GRID);
    }
    if (Y_GRID_N40 >= y_top && Y_GRID_N40 < y_bot_excl) {
        draw_dashed_hline(x0, x1, Y_GRID_N40, COL_GRID);
    }
    if (Y_THRESH >= y_top && Y_THRESH < y_bot_excl) {
        draw_dashed_hline(x0, x1, Y_THRESH, COL_AMBER);
    }
}

/* Draw one Font24 glyph scaled 3x (51x72 px) directly into the ARGB8888 SDRAM framebuffer */
static void draw_char_scaled3(uint16_t x, uint16_t y, char ch, uint32_t fg, uint32_t bg)
{
    if ((uint8_t)ch < ' ' || (uint8_t)ch > '~') {
        ch = ' ';
    }

    const uint32_t w = Font24.Width;   /* 17 */
    const uint32_t h = Font24.Height;  /* 24 */
    const uint32_t bytes_per_row = (w + 7U) / 8U; /* 3 */
    const uint8_t *glyph = &Font24.table[((uint32_t)(uint8_t)ch - ' ') * h * bytes_per_row];
    volatile uint32_t *fb = (volatile uint32_t *)LCD_FB_START_ADDRESS;

    for (uint32_t row = 0; row < h; row++) {
        const uint8_t *prow = &glyph[row * bytes_per_row];
        uint32_t bits = ((uint32_t)prow[0] << 16) |
                        ((uint32_t)prow[1] << 8)  |
                        ((uint32_t)prow[2]);

        uint32_t dst_y0 = y + row * 3U;
        for (uint32_t col = 0; col < w; col++) {
            uint32_t px = (bits & (1UL << (23U - col))) ? fg : bg;
            uint32_t dst_x0 = x + col * 3U;

            for (uint32_t dy = 0; dy < 3U; dy++) {
                volatile uint32_t *dst = &fb[(dst_y0 + dy) * UI_WIDTH + dst_x0];
                dst[0] = px;
                dst[1] = px;
                dst[2] = px;
            }
        }
    }
}

static void draw_harm_pill(uint8_t en)
{
    uint32_t bg = en ? COL_PILL_ON : COL_PILL_OFF;
    BSP_LCD_SetTextColor(bg);
    BSP_LCD_FillRect(608U, 8U, 178U, 32U);

    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetBackColor(bg);
    BSP_LCD_SetTextColor(COL_WHITE);
    BSP_LCD_DisplayStringAt(625U, 16U,
                            (uint8_t *)(en ? "2nd-Harm: ON " : "2nd-Harm: OFF"),
                            LEFT_MODE);
}

static void draw_input_label(uint8_t active_linein)
{
    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetBackColor(COL_TOPBAR);
    BSP_LCD_SetTextColor(COL_TEXT);
    BSP_LCD_DisplayStringAt(296U, 16U,
                            (uint8_t *)(active_linein ? "IN:LINE" : "IN:MIC "),
                            LEFT_MODE);
}

static void draw_mon_cpu_label(uint8_t mon, uint32_t cpu_x10)
{
    char buf[24];
    unsigned long whole = (unsigned long)(cpu_x10 / 10U);
    unsigned long frac = (unsigned long)(cpu_x10 % 10U);
    if (whole > 99UL) {
        whole = 99UL;
        frac = 9UL;
    }

    snprintf(buf, sizeof(buf), "MON:%-3s CPU:%2lu.%lu%%",
             mon ? "ON" : "OFF", whole, frac);

    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetBackColor(COL_TOPBAR);
    BSP_LCD_SetTextColor(COL_TEXT);
    BSP_LCD_DisplayStringAt(392U, 16U, (uint8_t *)buf, LEFT_MODE);
}

static void draw_status_badge(uint8_t mode, char digit)
{
    char buf[16];
    uint32_t col = COL_MUTED;

    if (mode == 1U) {
        snprintf(buf, sizeof(buf), "KEY: %c  ", digit ? digit : ' ');
        col = COL_GOLD;
    } else if (mode == 2U) {
        snprintf(buf, sizeof(buf), "2H REJ  ");
        col = COL_AMBER;
    } else {
        snprintf(buf, sizeof(buf), "IDLE    ");
        col = COL_MUTED;
    }

    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetBackColor(COL_CARD);
    BSP_LCD_SetTextColor(col);
    BSP_LCD_DisplayStringAt(682U, 64U, (uint8_t *)buf, LEFT_MODE);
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
    uint16_t x = k_bar_x[idx];
    uint16_t prev_h = g_ui.prev_bar_h[idx];
    uint8_t prev_act = g_ui.prev_bar_act[idx];
    uint32_t bar_col = (idx < DTMF_NUM_LOW)
                           ? (new_act ? COL_LOW_ACT : COL_LOW_IDLE)
                           : (new_act ? COL_HIGH_ACT : COL_HIGH_IDLE);

    if (new_act != prev_act) {
        /* Active state flipped: erase vacated band if shrinking, repaint whole active bar */
        if (new_h < prev_h) {
            uint16_t y_old_top = (uint16_t)(BAR_BOT - prev_h);
            uint16_t y_new_top = (uint16_t)(BAR_BOT - new_h);
            BSP_LCD_SetTextColor(COL_CARD);
            BSP_LCD_FillRect(x, y_old_top, BAR_WIDTH, (uint16_t)(y_new_top - y_old_top));
            restore_plot_grid_slice(x, (uint16_t)(x + BAR_WIDTH - 1U), y_old_top, y_new_top);
        }
        if (new_h > 0U) {
            uint16_t y_new_top = (uint16_t)(BAR_BOT - new_h);
            BSP_LCD_SetTextColor(bar_col);
            BSP_LCD_FillRect(x, y_new_top, BAR_WIDTH, new_h);
            uint16_t cap_h = (new_h < 3U) ? new_h : 3U;
            BSP_LCD_SetTextColor(COL_WHITE);
            BSP_LCD_FillRect(x, y_new_top, BAR_WIDTH, cap_h);
        }
    } else if (new_h != prev_h) {
        /* Clear old 3 px white cap before extending or shrinking */
        if (prev_h > 0U) {
            uint16_t old_cap_h = (prev_h < 3U) ? prev_h : 3U;
            uint16_t y_old_top = (uint16_t)(BAR_BOT - prev_h);
            if (new_h > prev_h) {
                BSP_LCD_SetTextColor(bar_col);
                BSP_LCD_FillRect(x, y_old_top, BAR_WIDTH, old_cap_h);
            }
        }

        if (new_h > prev_h) {
            uint16_t y_new_top = (uint16_t)(BAR_BOT - new_h);
            BSP_LCD_SetTextColor(bar_col);
            BSP_LCD_FillRect(x, y_new_top, BAR_WIDTH, (uint16_t)(new_h - prev_h));
        } else {
            uint16_t y_old_top = (uint16_t)(BAR_BOT - prev_h);
            uint16_t y_new_top = (uint16_t)(BAR_BOT - new_h);
            BSP_LCD_SetTextColor(COL_CARD);
            BSP_LCD_FillRect(x, y_old_top, BAR_WIDTH, (uint16_t)(y_new_top - y_old_top));
            restore_plot_grid_slice(x, (uint16_t)(x + BAR_WIDTH - 1U), y_old_top, y_new_top);
        }

        if (new_h > 0U) {
            uint16_t y_new_top = (uint16_t)(BAR_BOT - new_h);
            uint16_t cap_h = (new_h < 3U) ? new_h : 3U;
            BSP_LCD_SetTextColor(COL_WHITE);
            BSP_LCD_FillRect(x, y_new_top, BAR_WIDTH, cap_h);
        }
    }

    g_ui.prev_bar_h[idx] = new_h;
    g_ui.prev_bar_act[idx] = new_act;
}

static void draw_bar_db_text(uint32_t idx, int16_t db_int)
{
    char buf[8];
    snprintf(buf, sizeof(buf), "%3ddB", (int)db_int);
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetBackColor(COL_CARD);
    BSP_LCD_SetTextColor(COL_MUTED);
    BSP_LCD_DisplayStringAt((uint16_t)(k_bar_x[idx] + 16U), 298U, (uint8_t *)buf, LEFT_MODE);
}

static void draw_digits_panel(const char *history, uint8_t len, uint32_t total)
{
    char cnt_buf[20];
    snprintf(cnt_buf, sizeof(cnt_buf), "Total:%4lu", (unsigned long)total);
    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetBackColor(COL_CARD);
    BSP_LCD_SetTextColor(COL_MUTED);
    BSP_LCD_DisplayStringAt(640U, 335U, (uint8_t *)cnt_buf, LEFT_MODE);

    /* Clear interior slot region */
    BSP_LCD_SetTextColor(COL_CARD);
    BSP_LCD_FillRect(20U, 358U, 758U, 88U);

    if (len == 0U || history == NULL) {
        BSP_LCD_SetFont(&Font20);
        BSP_LCD_SetBackColor(COL_CARD);
        BSP_LCD_SetTextColor(COL_MUTED);
        BSP_LCD_DisplayStringAt(0U, 388U, (uint8_t *)"Listening for DTMF tones...", CENTER_MODE);
        return;
    }

    if (len > DTMF_HISTORY_MAX) {
        len = DTMF_HISTORY_MAX;
    }

    for (uint8_t i = 0; i < len; i++) {
        uint16_t sx = (uint16_t)(DIGIT_START_X + (uint16_t)i * DIGIT_STEP_X);
        uint8_t is_newest = (i == (uint8_t)(len - 1U));
        uint32_t fg = is_newest ? COL_GOLD : COL_LOW_IDLE;

        draw_char_scaled3(sx, DIGITS_Y, history[i], fg, COL_CARD);

        BSP_LCD_SetTextColor(is_newest ? COL_GOLD : COL_BORDER);
        BSP_LCD_FillRect(sx, 438U, DIGIT_W_3X, is_newest ? 3U : 2U);
    }
}

static void draw_static_chrome(void)
{
    BSP_LCD_Clear(COL_BG);

    /* 1. Top status bar */
    BSP_LCD_SetTextColor(COL_TOPBAR);
    BSP_LCD_FillRect(0U, 0U, UI_WIDTH, 47U);
    BSP_LCD_SetTextColor(COL_BORDER);
    BSP_LCD_FillRect(0U, 47U, UI_WIDTH, 1U);

    BSP_LCD_SetFont(&Font20);
    BSP_LCD_SetBackColor(COL_TOPBAR);
    BSP_LCD_SetTextColor(COL_WHITE);
    BSP_LCD_DisplayStringAt(14U, 14U, (uint8_t *)"DTMF Goertzel N=205", LEFT_MODE);

    /* 2. Upper spectrum card */
    BSP_LCD_SetTextColor(COL_CARD);
    BSP_LCD_FillRect(12U, 56U, 775U, 262U);
    BSP_LCD_SetTextColor(COL_BORDER);
    BSP_LCD_DrawRect(12U, 56U, 775U, 262U);

    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetBackColor(COL_CARD);
    BSP_LCD_SetTextColor(COL_LOW_ACT);
    BSP_LCD_DisplayStringAt(166U, 64U, (uint8_t *)"LOW GROUP (Row)", LEFT_MODE);
    BSP_LCD_SetTextColor(COL_HIGH_ACT);
    BSP_LCD_DisplayStringAt(490U, 64U, (uint8_t *)"HIGH GROUP (Col)", LEFT_MODE);

    /* Y-axis labels and baseline */
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetBackColor(COL_CARD);
    BSP_LCD_SetTextColor(COL_MUTED);
    BSP_LCD_DisplayStringAt(18U, 86U,  (uint8_t *)"  0", LEFT_MODE);
    BSP_LCD_DisplayStringAt(18U, 146U, (uint8_t *)"-20", LEFT_MODE);
    BSP_LCD_DisplayStringAt(18U, 206U, (uint8_t *)"-40", LEFT_MODE);
    BSP_LCD_DisplayStringAt(18U, 264U, (uint8_t *)"-60", LEFT_MODE);

    BSP_LCD_SetTextColor(COL_BORDER);
    BSP_LCD_DrawVLine(46U, BAR_TOP, BAR_HEIGHT);
    BSP_LCD_DrawHLine(46U, BAR_BOT, 722U);

    /* Horizontal gridlines + threshold line + vertical Low|High group separator */
    draw_dashed_hline(48U, 442U, Y_GRID_0, COL_GRID);
    draw_dashed_hline(454U, 768U, Y_GRID_0, COL_GRID);
    draw_dashed_hline(48U, 442U, Y_GRID_N20, COL_GRID);
    draw_dashed_hline(454U, 768U, Y_GRID_N20, COL_GRID);
    draw_dashed_hline(48U, 442U, Y_GRID_N40, COL_GRID);
    draw_dashed_hline(454U, 768U, Y_GRID_N40, COL_GRID);
    draw_dashed_hline(48U, 442U, Y_THRESH, COL_AMBER);
    draw_dashed_hline(454U, 768U, Y_THRESH, COL_AMBER);
    draw_dashed_vline(DIVIDER_X, 66U, 310U, COL_BORDER);

    /* Bar frequency labels */
    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetBackColor(COL_CARD);
    BSP_LCD_SetTextColor(COL_TEXT);
    for (uint32_t k = 0; k < DTMF_NUM_TONES; k++) {
        uint16_t off = (k < DTMF_NUM_LOW) ? 17U : 12U;
        BSP_LCD_DisplayStringAt((uint16_t)(k_bar_x[k] + off), 278U,
                                (uint8_t *)k_freq_labels[k], LEFT_MODE);
    }

    /* 3. Lower decoded-digits card */
    BSP_LCD_SetTextColor(COL_CARD);
    BSP_LCD_FillRect(12U, 328U, 775U, 124U);
    BSP_LCD_SetTextColor(COL_BORDER);
    BSP_LCD_DrawRect(12U, 328U, 775U, 124U);

    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetBackColor(COL_CARD);
    BSP_LCD_SetTextColor(COL_TEXT);
    BSP_LCD_DisplayStringAt(24U, 335U, (uint8_t *)"DECODED DIGITS (last 14)", LEFT_MODE);

    /* 4. Bottom hint footer */
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetBackColor(COL_BG);
    BSP_LCD_SetTextColor(COL_MUTED);
    BSP_LCD_DisplayStringAt(0U, 460U,
                            (uint8_t *)"USER btn: 2nd-Harm | UART: [2] 2nd-Harm  [c] Clear  [m] Monitor  [i] Input  [+/-] Vol",
                            CENTER_MODE);
}

uint8_t dtmf_ui_init(void)
{
    memset(&g_ui, 0, sizeof(g_ui));
    for (uint32_t k = 0; k < DTMF_NUM_TONES; k++) {
        g_ui.smooth_db[k] = DTMF_MIN_DB;
        g_ui.prev_db_int[k] = 999; /* force initial draw */
    }
    g_ui.prev_harm_en = 0xFFU;
    g_ui.prev_linein = 0xFFU;
    g_ui.prev_mon = 0xFFU;
    g_ui.prev_cpu_x10 = 0xFFFFFFFFUL;
    g_ui.prev_status_mode = 0xFFU;
    g_ui.prev_history_seq = 0xFFFFFFFFUL;

    if (BSP_LCD_Init() != LCD_OK) {
        return 0U;
    }

    BSP_LCD_LayerDefaultInit(LTDC_ACTIVE_LAYER_BACKGROUND, LCD_FB_START_ADDRESS);
    BSP_LCD_SelectLayer(LTDC_ACTIVE_LAYER_BACKGROUND);
    BSP_LCD_DisplayOn();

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

void dtmf_ui_update(const dtmf_ui_state_t *st)
{
    if (!g_ui.ready || st == NULL) {
        return;
    }

    /* Top bar dirty updates */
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

    /* Card status badge (KEY / 2H REJ / IDLE) */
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

    /* 7 frequency bars: fast attack, slow decay + dirty-slice redraw */
    for (uint32_t k = 0; k < DTMF_NUM_TONES; k++) {
        float raw = st->tone_db[k];
        if (raw < DTMF_MIN_DB) raw = DTMF_MIN_DB;
        if (raw > DTMF_MAX_DB) raw = DTMF_MAX_DB;

        if (raw >= g_ui.smooth_db[k]) {
            g_ui.smooth_db[k] = raw;
        } else {
            g_ui.smooth_db[k] = 0.72f * g_ui.smooth_db[k] + 0.28f * raw;
        }

        uint8_t act = 0U;
        if (k < DTMF_NUM_LOW) {
            act = ((int8_t)k == st->active_row) ? 1U : 0U;
        } else {
            act = ((int8_t)(k - DTMF_NUM_LOW) == st->active_col) ? 1U : 0U;
        }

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

    /* Decoded digit strip */
    if (st->history_seq != g_ui.prev_history_seq || st->total_digits != g_ui.prev_total_digits) {
        draw_digits_panel(st->history, st->history_len, st->total_digits);
        g_ui.prev_history_seq = st->history_seq;
        g_ui.prev_total_digits = st->total_digits;
    }
}
