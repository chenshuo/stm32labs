#include "notch_ui.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef HOST_SIM
#include "stm32f769i_discovery_lcd.h"
#include "stm32f769i_discovery_ts.h"
#endif

/* Main spectrum plot geometry (0 .. 10 kHz, 0 .. -90 dBFS) */
#define PLOT_X0             56U
#define PLOT_Y0             116U
#define PLOT_W              720U
#define PLOT_H              278U
#define PLOT_X1             (PLOT_X0 + PLOT_W)
#define PLOT_Y1             (PLOT_Y0 + PLOT_H)
#define PLOT_FMAX           10000.0f
#define PLOT_DB_TOP         0.0f
#define PLOT_DB_BOT         (-90.0f)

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
    uint32_t text;
    uint32_t muted;
    uint32_t pre_trace;
    uint32_t post_trace;
    uint32_t post_fill;
    uint32_t notch_col;
    uint32_t pill_on;
    uint32_t pill_off;
    uint32_t pill_idle;
    uint32_t pill_text;
    uint32_t btn_bg;
    uint32_t btn_act;
} notch_pal_t;

static const notch_pal_t k_pal_dark = {
    .bg         = 0xFF0F172AU,
    .topbar     = 0xFF1E293BU,
    .card       = 0xFF162033U,
    .border     = 0xFF334155U,
    .grid       = 0xFF263449U,
    .text       = 0xFFF1F5F9U,
    .muted      = 0xFF94A3B8U,
    .pre_trace  = 0xFFF59E0BU,
    .post_trace = 0xFF22D3EEU,
    .post_fill  = 0xFF0E4F66U,
    .notch_col  = 0xFFF43F5EU,
    .pill_on    = 0xFF16A34AU,
    .pill_off   = 0xFFDC2626U,
    .pill_idle  = 0xFF334155U,
    .pill_text  = 0xFFFFFFFFU,
    .btn_bg     = 0xFF1E293BU,
    .btn_act    = 0xFF0284C7U
};

static const notch_pal_t k_pal_light = {
    .bg         = 0xFFFFFFFFU,
    .topbar     = 0xFFF1F5F9U,
    .card       = 0xFFFFFFFFU,
    .border     = 0xFF94A3B8U,
    .grid       = 0xFFE2E8F0U,
    .text       = 0xFF0F172AU,
    .muted      = 0xFF475569U,
    .pre_trace  = 0xFFEA580CU,
    .post_trace = 0xFF0369A1U,
    .post_fill  = 0xFFBAE6FDU,
    .notch_col  = 0xFFDC2626U,
    .pill_on    = 0xFF15803DU,
    .pill_off   = 0xFFB91C1CU,
    .pill_idle  = 0xFF64748BU,
    .pill_text  = 0xFFFFFFFFU,
    .btn_bg     = 0xFFE2E8F0U,
    .btn_act    = 0xFF0369A1U
};

static struct {
    uint32_t         *fb;
    uint8_t           ready;
    uint8_t           ts_ok;
    uint32_t          last_touch_ms;
    notch_ui_state_t  prev;
} g_ui;

static inline const notch_pal_t *get_pal(fb_theme_t theme)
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

static uint16_t db_to_y(float db)
{
    if (db > PLOT_DB_TOP) db = PLOT_DB_TOP;
    if (db < PLOT_DB_BOT) db = PLOT_DB_BOT;
    float frac = (PLOT_DB_TOP - db) / (PLOT_DB_TOP - PLOT_DB_BOT);
    uint16_t y = (uint16_t)(PLOT_Y0 + (uint16_t)(frac * (float)(PLOT_H - 2U)) + 1U);
    if (y >= PLOT_Y1) y = PLOT_Y1 - 1U;
    return y;
}

static uint16_t freq_to_x(float f)
{
    if (f < 0.0f) f = 0.0f;
    if (f > PLOT_FMAX) f = PLOT_FMAX;
    return (uint16_t)(PLOT_X0 + (uint16_t)((f / PLOT_FMAX) * (float)(PLOT_W - 1U)));
}

static void draw_topbar(const notch_ui_state_t *st)
{
    const notch_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;

    ui_fill_rect(fb, 0, 0, FB_UI_W, 44, p->topbar);
    fb_hline(fb, 0, 44, FB_UI_W, p->border);

    fb_draw_text(fb, 14, 12, "Ch4: IIR Howling Suppressor", &Font20, p->text, p->topbar);

    uint32_t in_col = st->active_linein ? p->btn_act : p->pill_idle;
    ui_fill_rect(fb, 474, 8, 96, 28, in_col);
    fb_draw_text(fb, 482, 14, st->active_linein ? "IN:LINE" : "IN: MIC", &Font16, p->pill_text, in_col);

    uint32_t nhs_col = st->nhs_en ? p->pill_on : p->pill_idle;
    ui_fill_rect(fb, 578, 8, 92, 28, nhs_col);
    fb_draw_text(fb, 586, 14, st->nhs_en ? "NHS:ON " : "NHS:OFF", &Font16, p->pill_text, nhs_col);

    uint32_t fr_col = st->frozen ? p->pill_off : p->pill_on;
    ui_fill_rect(fb, 678, 8, 108, 28, fr_col);
    fb_draw_text(fb, 688, 14, st->frozen ? " FROZEN " : "  LIVE  ", &Font16, p->pill_text, fr_col);
}

static void draw_readout_strip(const notch_engine_t *eng, const notch_ui_state_t *st)
{
    const notch_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    char buf[64];

    ui_fill_rect(fb, 14, 50, FB_UI_W - 28U, 44, p->card);
    fb_draw_rect(fb, 14, 50, FB_UI_W - 28U, 44, p->border);

    snprintf(buf, sizeof(buf), "GAIN:%4.2fx", (double)st->loop_gain);
    fb_draw_text(fb, 24, 64, buf, &Font16, p->text, p->card);

    snprintf(buf, sizeof(buf), "SLOTS:%lu/%u (Q=%u)",
             (unsigned long)eng->num_active,
             (unsigned)NOTCH_MAX_SLOTS,
             (unsigned)(st->q_factor + 0.5f));
    fb_draw_text(fb, 148, 64, buf, &Font16, p->post_trace, p->card);

    if (eng->num_active == 0U) {
        fb_draw_text(fb, 360, 64, "No howling locked", &Font16, p->muted, p->card);
    } else {
        char list[48];
        size_t pos = 0U;
        list[0] = '\0';
        for (uint32_t i = 0; i < NOTCH_MAX_SLOTS; i++) {
            if (!eng->slots[i].active) continue;
            int n = snprintf(list + pos, sizeof(list) - pos, "%s%.0fHz",
                             (pos > 0U) ? " " : "", (double)eng->slots[i].freq_hz);
            if (n <= 0 || pos + (size_t)n >= sizeof(list) - 1U) break;
            pos += (size_t)n;
        }
        fb_draw_text(fb, 360, 64, list, &Font16, p->notch_col, p->card);
    }
}

static void draw_axes(const notch_ui_state_t *st)
{
    const notch_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    char buf[16];

    /* Plot header + legend */
    ui_fill_rect(fb, 0, 96, FB_UI_W, PLOT_Y0 - 96U, p->bg);
    fb_draw_text(fb, PLOT_X0, 100, "Pre/Post-Notch Spectrum (0-10 kHz)", &Font12, p->text, p->bg);
    fb_fill_rect(fb, 354, 104, 16, 3, p->pre_trace);
    fb_draw_text(fb, 376, 100, "Pre-Notch (Input)", &Font12, p->muted, p->bg);
    fb_fill_rect(fb, 514, 104, 16, 3, p->post_trace);
    fb_draw_text(fb, 536, 100, "Post-Notch (Out)", &Font12, p->muted, p->bg);
    fb_fill_rect(fb, 668, 104, 14, 3, p->notch_col);
    fb_draw_text(fb, 688, 100, "Locked Notch", &Font12, p->muted, p->bg);

    /* Y-axis dBFS labels */
    for (int32_t db = 0; db >= -90; db -= 15) {
        uint16_t y = db_to_y((float)db);
        snprintf(buf, sizeof(buf), "%4ld", (long)db);
        fb_hline(fb, PLOT_X0 - 4U, y, 4U, p->border);
        fb_draw_text(fb, 14, (y > 6U) ? (y - 5U) : 0U, buf, &Font12, p->muted, p->bg);
    }

    /* X-axis frequency labels */
    for (uint32_t khz = 0; khz <= 10U; khz += 2U) {
        uint16_t x = freq_to_x((float)khz * 1000.0f);
        snprintf(buf, sizeof(buf), "%lukHz", (unsigned long)khz);
        uint16_t lx = (khz == 0U) ? x : ((khz == 10U) ? (uint16_t)(x - 32U) : (uint16_t)(x - 14U));
        fb_draw_text(fb, lx, PLOT_Y1 + 6U, buf, &Font12, p->muted, p->bg);
    }
}

static void draw_spectrum(const notch_engine_t *eng, const notch_ui_state_t *st)
{
    const notch_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    const uint32_t n_bins = NOTCH_FFT_SIZE / 2U;
    const float bin_hz = eng->fs / (float)NOTCH_FFT_SIZE;

    ui_fill_rect(fb, PLOT_X0 + 1U, PLOT_Y0 + 1U, PLOT_W - 2U, PLOT_H - 2U, p->card);

    /* Gridlines */
    for (int32_t db = -15; db >= -75; db -= 15) {
        fb_hline(fb, PLOT_X0 + 1U, db_to_y((float)db), PLOT_W - 2U, p->grid);
    }
    for (uint32_t khz = 2; khz < 10U; khz += 2U) {
        fb_vline(fb, freq_to_x((float)khz * 1000.0f), PLOT_Y0 + 1U, PLOT_H - 2U, p->grid);
    }

    /* Spectrum curves (2 px horizontal step, max-bin aggregation) */
    uint16_t prev_x = PLOT_X0 + 1U;
    uint16_t prev_iy = PLOT_Y1 - 1U;
    uint16_t prev_oy = PLOT_Y1 - 1U;

    for (uint16_t dx = 0; dx < PLOT_W - 2U; dx += 2U) {
        float f0 = ((float)dx / (float)(PLOT_W - 1U)) * PLOT_FMAX;
        float f1 = ((float)(dx + 2U) / (float)(PLOT_W - 1U)) * PLOT_FMAX;
        int32_t k0 = (int32_t)floorf(f0 / bin_hz);
        int32_t k1 = (int32_t)ceilf(f1 / bin_hz);
        if (k0 < 1) k0 = 1;
        if (k1 > (int32_t)n_bins) k1 = (int32_t)n_bins;
        if (k1 < k0) k1 = k0;

        float in_db = NOTCH_MIN_DB;
        float out_db = NOTCH_MIN_DB;
        for (int32_t k = k0; k <= k1; k++) {
            if (eng->in_mag_db[k] > in_db)   in_db = eng->in_mag_db[k];
            if (eng->out_mag_db[k] > out_db) out_db = eng->out_mag_db[k];
        }

        uint16_t x = (uint16_t)(PLOT_X0 + 1U + dx);
        uint16_t iy = db_to_y(in_db);
        uint16_t oy = db_to_y(out_db);

        /* Soft vertical fill under post-notch output curve */
        if (oy < PLOT_Y1 - 2U) {
            fb_vline(fb, x, oy, (uint16_t)((PLOT_Y1 - 1U) - oy), p->post_fill);
        }

        /* Pre-notch (raw howling) input curve */
        if (dx > 0U) {
            fb_draw_line(fb, prev_x, prev_iy, x, iy, p->pre_trace);
        }

        /* Post-notch suppressed output curve (2 px stroke) */
        if (dx > 0U) {
            fb_draw_line(fb, prev_x, prev_oy, x, oy, p->post_trace);
            if (prev_oy > PLOT_Y0 + 1U && oy > PLOT_Y0 + 1U) {
                fb_draw_line(fb, prev_x, prev_oy - 1, x, oy - 1, p->post_trace);
            }
        }

        prev_x = x;
        prev_iy = iy;
        prev_oy = oy;
    }

    /* Locked notch vertical dashed markers + frequency labels */
    uint16_t last_lbl_x = 0U;
    uint8_t stagger = 0U;
    for (uint32_t i = 0; i < NOTCH_MAX_SLOTS; i++) {
        if (!eng->slots[i].active) continue;
        float f = eng->slots[i].freq_hz;
        if (f > PLOT_FMAX) continue;
        uint16_t nx = freq_to_x(f);
        for (uint16_t y = PLOT_Y0 + 2U; y < PLOT_Y1 - 4U; y += 6U) {
            fb_vline(fb, nx, y, 3U, p->notch_col);
        }
        char tag[16];
        snprintf(tag, sizeof(tag), "%.2fk", (double)(f * 0.001f));
        uint16_t tx = (nx + 42U < PLOT_X1) ? (uint16_t)(nx + 4U) : (uint16_t)(nx - 42U);
        uint16_t ty = (uint16_t)(PLOT_Y0 + 6U);
        if (last_lbl_x != 0U && (tx >= last_lbl_x ? (tx - last_lbl_x) : (last_lbl_x - tx)) < 46U) {
            stagger ^= 1U;
        } else {
            stagger = 0U;
        }
        if (stagger) ty += 14U;
        fb_draw_text(fb, tx, ty, tag, &Font12, p->notch_col, p->card);
        last_lbl_x = tx;
    }

    fb_draw_rect(fb, PLOT_X0, PLOT_Y0, PLOT_W, PLOT_H, p->border);
}

static void draw_buttons(const notch_ui_state_t *st)
{
    const notch_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    char labels[BTN_COUNT][16];

    snprintf(labels[0], sizeof(labels[0]), "%s", st->nhs_en ? "NHS:ON" : "NHS:OFF");
    snprintf(labels[1], sizeof(labels[1]), "CLEAR");
    snprintf(labels[2], sizeof(labels[2]), "GAIN -");
    snprintf(labels[3], sizeof(labels[3]), "GAIN +");
    snprintf(labels[4], sizeof(labels[4]), "Q:%u", (unsigned)(st->q_factor + 0.5f));
    snprintf(labels[5], sizeof(labels[5]), "%s", (st->theme == FB_THEME_LIGHT) ? "LIGHT" : "DARK");

    for (uint32_t i = 0; i < BTN_COUNT; i++) {
        uint16_t bx = (uint16_t)(BTN_X0 + i * (BTN_W + BTN_GAP));
        uint32_t bg = p->btn_bg;
        uint32_t fg = p->text;
        if (i == 0U && st->nhs_en) { bg = p->pill_on; fg = p->pill_text; }

        ui_fill_rect(fb, bx, BTN_Y0, BTN_W, BTN_H, bg);
        fb_draw_rect(fb, bx, BTN_Y0, BTN_W, BTN_H, p->border);
        uint16_t len = (uint16_t)strlen(labels[i]);
        uint16_t tx = (uint16_t)(bx + (BTN_W - len * Font16.Width) / 2U);
        fb_draw_text(fb, tx, BTN_Y0 + 14U, labels[i], &Font16, fg, bg);
    }
}

uint8_t notch_ui_init(uint32_t *fb, const notch_engine_t *eng, const notch_ui_state_t *st)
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
    notch_ui_redraw_all(eng, st);
    return 1U;
}

void notch_ui_redraw_all(const notch_engine_t *eng, const notch_ui_state_t *st)
{
    if (!g_ui.ready) return;

    const notch_pal_t *p = get_pal(st->theme);
    ui_fill_rect(g_ui.fb, 0U, 0U, FB_UI_W, FB_UI_H, p->bg);
    draw_topbar(st);
    draw_readout_strip(eng, st);
    draw_axes(st);
    draw_spectrum(eng, st);
    draw_buttons(st);
    g_ui.prev = *st;
}

void notch_ui_update(const notch_engine_t *eng, const notch_ui_state_t *st)
{
    if (!g_ui.ready) return;

    if (st->theme != g_ui.prev.theme) {
        notch_ui_redraw_all(eng, st);
        return;
    }

    uint8_t top_dirty = (st->active_linein != g_ui.prev.active_linein) ||
                        (st->nhs_en != g_ui.prev.nhs_en) ||
                        (st->frozen != g_ui.prev.frozen);
    uint8_t btn_dirty = top_dirty || (st->q_factor != g_ui.prev.q_factor);

    if (top_dirty) draw_topbar(st);
    if (btn_dirty) draw_buttons(st);
    if (!st->frozen || btn_dirty || st->num_active != g_ui.prev.num_active ||
        st->loop_gain != g_ui.prev.loop_gain) {
        draw_readout_strip(eng, st);
        draw_spectrum(eng, st);
    }

    g_ui.prev = *st;
}

#ifndef HOST_SIM
notch_ui_evt_t notch_ui_poll_touch(uint32_t now_ms)
{
    if (!g_ui.ready || !g_ui.ts_ok) {
        return NOTCH_UI_EVT_NONE;
    }
    if (now_ms - g_ui.last_touch_ms < 220U) {
        return NOTCH_UI_EVT_NONE;
    }

    TS_StateTypeDef ts;
    if (BSP_TS_GetState(&ts) != TS_OK || ts.touchDetected == 0U) {
        return NOTCH_UI_EVT_NONE;
    }

    uint16_t x = ts.touchX[0];
    uint16_t y = ts.touchY[0];
    if (y >= BTN_Y0 && y <= BTN_Y0 + BTN_H) {
        for (uint32_t i = 0; i < BTN_COUNT; i++) {
            uint16_t bx = (uint16_t)(BTN_X0 + i * (BTN_W + BTN_GAP));
            if (x >= bx && x <= bx + BTN_W) {
                g_ui.last_touch_ms = now_ms;
                return (notch_ui_evt_t)(NOTCH_UI_EVT_TOGGLE_NHS + i);
            }
        }
    }
    return NOTCH_UI_EVT_NONE;
}
#endif
