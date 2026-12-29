#include "pitch_ui.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef HOST_SIM
#include "stm32f769i_discovery_lcd.h"
#include "stm32f769i_discovery_ts.h"
#endif

/* Left panel: Pitch Trajectory f0(t) */
#define TRAJ_X0             50U
#define TRAJ_Y0             116U
#define TRAJ_W              480U    /* 2 px * PITCH_HIST_LEN (240) */
#define TRAJ_H              278U
#define TRAJ_X1             (TRAJ_X0 + TRAJ_W)
#define TRAJ_Y1             (TRAJ_Y0 + TRAJ_H)
#define TRAJ_SPAN_SEMI      24.0f   /* 2 octaves vertical window */

/* Right panel: YIN CMNDF d'(tau) */
#define YIN_X0              574U
#define YIN_Y0              116U
#define YIN_W               212U
#define YIN_H               278U
#define YIN_X1              (YIN_X0 + YIN_W)
#define YIN_Y1              (YIN_Y0 + YIN_H)
#define YIN_YMAX            1.5f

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
    uint32_t text;
    uint32_t muted;
    uint32_t in_trace;
    uint32_t out_trace;
    uint32_t yin_trace;
    uint32_t thresh;
    uint32_t marker;
    uint32_t pill_on;
    uint32_t pill_off;
    uint32_t pill_warn;
    uint32_t pill_idle;
    uint32_t pill_text;
    uint32_t btn_bg;
    uint32_t btn_act;
} pitch_pal_t;

static const pitch_pal_t k_pal_dark = {
    .bg         = 0xFF0F172AU,
    .topbar     = 0xFF1E293BU,
    .card       = 0xFF162033U,
    .border     = 0xFF334155U,
    .grid       = 0xFF1E293BU,
    .grid_major = 0xFF334155U,
    .text       = 0xFFF1F5F9U,
    .muted      = 0xFF94A3B8U,
    .in_trace   = 0xFFF59E0BU,
    .out_trace  = 0xFF22D3EEU,
    .yin_trace  = 0xFF38BDF8U,
    .thresh     = 0xFFF43F5EU,
    .marker     = 0xFFFACC15U,
    .pill_on    = 0xFF16A34AU,
    .pill_off   = 0xFFDC2626U,
    .pill_warn  = 0xFFD97706U,
    .pill_idle  = 0xFF334155U,
    .pill_text  = 0xFFFFFFFFU,
    .btn_bg     = 0xFF1E293BU,
    .btn_act    = 0xFF0284C7U
};

static const pitch_pal_t k_pal_light = {
    .bg         = 0xFFFFFFFFU,
    .topbar     = 0xFFF1F5F9U,
    .card       = 0xFFFFFFFFU,
    .border     = 0xFF94A3B8U,
    .grid       = 0xFFF1F5F9U,
    .grid_major = 0xFFCBD5E1U,
    .text       = 0xFF0F172AU,
    .muted      = 0xFF475569U,
    .in_trace   = 0xFFEA580CU,
    .out_trace  = 0xFF0369A1U,
    .yin_trace  = 0xFF0369A1U,
    .thresh     = 0xFFDC2626U,
    .marker     = 0xFFB45309U,
    .pill_on    = 0xFF15803DU,
    .pill_off   = 0xFFB91C1CU,
    .pill_warn  = 0xFFB45309U,
    .pill_idle  = 0xFF64748BU,
    .pill_text  = 0xFFFFFFFFU,
    .btn_bg     = 0xFFE2E8F0U,
    .btn_act    = 0xFF0369A1U
};

static const char *const k_pitch_names[12] = {
    "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"
};

static struct {
    uint32_t         *fb;
    uint8_t           ready;
    uint8_t           ts_ok;
    uint32_t          last_touch_ms;
    pitch_ui_state_t  prev;
    int32_t           last_midi_lo;
} g_ui;

static inline const pitch_pal_t *get_pal(fb_theme_t theme)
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

static int32_t choose_midi_lo(const pitch_engine_t *eng)
{
    float sum = 0.0f;
    uint32_t cnt = 0U;
    for (uint32_t i = 0; i < PITCH_HIST_LEN; i++) {
        if (eng->hist_in_midi[i] > 20.0f) {
            sum += eng->hist_in_midi[i];
            cnt++;
        }
        if (eng->hist_out_midi[i] > 20.0f) {
            sum += eng->hist_out_midi[i];
            cnt++;
        }
    }
    if (cnt == 0U) {
        return 48; /* Default C3..C5 */
    }
    float avg = sum / (float)cnt;
    /* Snap bottom of 24-semitone window to nearest C or G for clean axis labels */
    if (avg < 52.0f) return 36; /* C2..C4 (bass voice) */
    if (avg < 66.0f) return 48; /* C3..C5 (speech / C4-E4 melody) */
    if (avg < 74.0f) return 55; /* G3..G5 (tenor / alto / guitar) */
    return 60;                  /* C4..C6 (violin / soprano / whistle) */
}

static uint16_t midi_to_y(float midi, int32_t midi_lo)
{
    float t = (midi - (float)midi_lo) / TRAJ_SPAN_SEMI;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    uint16_t y = (uint16_t)(TRAJ_Y1 - 2U - (uint16_t)(t * (float)(TRAJ_H - 4U)));
    return y;
}

static uint16_t cmndf_to_y(float v)
{
    if (v < 0.0f) v = 0.0f;
    if (v > YIN_YMAX) v = YIN_YMAX;
    float t = v / YIN_YMAX;
    return (uint16_t)(YIN_Y1 - 2U - (uint16_t)(t * (float)(YIN_H - 4U)));
}

static void draw_topbar(const pitch_ui_state_t *st)
{
    const pitch_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;

    ui_fill_rect(fb, 0, 0, FB_UI_W, 44, p->topbar);
    fb_hline(fb, 0, 44, FB_UI_W, p->border);

    fb_draw_text(fb, 14, 12, "Ch10: Realtime Pitch & Auto-Tune", &Font20, p->text, p->topbar);

    uint32_t in_col = st->active_linein ? p->btn_act : p->pill_idle;
    ui_fill_rect(fb, 474, 8, 96, 28, in_col);
    fb_draw_text(fb, 482, 14, st->active_linein ? "IN:LINE" : "IN: MIC", &Font16, p->pill_text, in_col);

    uint32_t alg_col = st->use_wsola ? p->pill_on : p->pill_warn;
    ui_fill_rect(fb, 578, 8, 92, 28, alg_col);
    fb_draw_text(fb, 591, 14, st->use_wsola ? "WSOLA " : " OLA  ", &Font16, p->pill_text, alg_col);

    uint32_t fr_col = st->frozen ? p->pill_off : p->pill_on;
    ui_fill_rect(fb, 678, 8, 108, 28, fr_col);
    fb_draw_text(fb, 688, 14, st->frozen ? " FROZEN " : "  LIVE  ", &Font16, p->pill_text, fr_col);
}

static void draw_readout_strip(const pitch_engine_t *eng, const pitch_ui_state_t *st)
{
    const pitch_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    char buf[48];

    ui_fill_rect(fb, 14, 50, FB_UI_W - 28U, 44, p->card);
    fb_draw_rect(fb, 14, 50, FB_UI_W - 28U, 44, p->border);

    if (eng->has_pitch) {
        snprintf(buf, sizeof(buf), "IN:%6.1fHz %-3s%+3ldc",
                 (double)eng->in_f0_hz, eng->in_note, (long)eng->in_cents);
        fb_draw_text(fb, 24, 62, buf, &Font20, p->in_trace, p->card);
    } else {
        fb_draw_text(fb, 24, 62, "IN:   --- Hz  --    ", &Font20, p->muted, p->card);
    }

    if (st->mode == PITCH_MODE_BYPASS) {
        fb_draw_text(fb, 326, 62, "OUT: BYPASS (Dry)", &Font20, p->muted, p->card);
    } else if (st->mode == PITCH_MODE_AUTOTUNE) {
        if (eng->has_pitch) {
            snprintf(buf, sizeof(buf), "ATUNE:%-3s (%+3ldc)",
                     eng->out_note, (long)eng->auto_cents);
            fb_draw_text(fb, 326, 62, buf, &Font20, p->out_trace, p->card);
        } else {
            fb_draw_text(fb, 326, 62, "ATUNE: waiting   ", &Font20, p->muted, p->card);
        }
    } else {
        const char *tag = (st->mode == PITCH_MODE_HARMONY) ? "HARM" : "SHIFT";
        if (eng->has_pitch) {
            snprintf(buf, sizeof(buf), "%s:%+3ldst -> %-3s",
                     tag, (long)st->semitones, eng->out_note);
        } else {
            snprintf(buf, sizeof(buf), "%s:%+3ld semitones", tag, (long)st->semitones);
        }
        fb_draw_text(fb, 326, 62, buf, &Font20, p->out_trace, p->card);
    }

    if (st->cpu_pct > 0.05f) {
        snprintf(buf, sizeof(buf), "%4.1f%% CPU", (double)st->cpu_pct);
    } else {
        snprintf(buf, sizeof(buf), " %4.1f kHz", (double)(eng->fs * 0.001f));
    }
    fb_draw_text(fb, 672, 64, buf, &Font16, p->muted, p->card);
}

static void draw_panel_chrome(const pitch_ui_state_t *st, int32_t midi_lo)
{
    const pitch_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    char buf[16];

    /* Clear margins around both panels */
    ui_fill_rect(fb, 0, 96, FB_UI_W, TRAJ_Y0 - 96U, p->bg);
    ui_fill_rect(fb, 0, TRAJ_Y0, TRAJ_X0, TRAJ_H + 28U, p->bg);
    ui_fill_rect(fb, TRAJ_X1 + 1U, TRAJ_Y0, YIN_X0 - (TRAJ_X1 + 1U), TRAJ_H + 28U, p->bg);
    ui_fill_rect(fb, 0, TRAJ_Y1 + 1U, FB_UI_W, BTN_Y0 - (TRAJ_Y1 + 1U), p->bg);

    /* Panel headers */
    fb_draw_text(fb, TRAJ_X0, 100, "Pitch Trajectory f0(t)", &Font12, p->text, p->bg);
    fb_fill_rect(fb, TRAJ_X0 + 230U, 104, 14, 3, p->in_trace);
    fb_draw_text(fb, TRAJ_X0 + 248U, 100, "Input", &Font12, p->muted, p->bg);
    fb_fill_rect(fb, TRAJ_X0 + 306U, 104, 14, 3, p->out_trace);
    fb_draw_text(fb, TRAJ_X0 + 324U, 100, "Output", &Font12, p->muted, p->bg);

    fb_draw_text(fb, YIN_X0, 100, "YIN CMNDF d'(tau)", &Font12, p->text, p->bg);

    /* Left Y-axis musical note labels (C, D, E, G, A every octave) */
    for (int32_t m = midi_lo; m <= midi_lo + (int32_t)TRAJ_SPAN_SEMI; m++) {
        int32_t pc = ((m % 12) + 12) % 12;
        if (pc == 0 || pc == 2 || pc == 4 || pc == 7 || pc == 9) {
            uint16_t y = midi_to_y((float)m, midi_lo);
            int32_t oct = (m / 12) - 1;
            snprintf(buf, sizeof(buf), "%2s%d", k_pitch_names[pc], (int)oct);
            fb_hline(fb, TRAJ_X0 - 4U, y, 4U, p->border);
            fb_draw_text(fb, 18, (y > 6U) ? (y - 6U) : 0U, buf, &Font12,
                         (pc == 0) ? p->text : p->muted, p->bg);
        }
    }

    /* Left X-axis time span labels */
    float span_sec = ((float)PITCH_HIST_LEN * (float)(PITCH_BLOCK_SIZE * 2U)) / 32000.0f;
    snprintf(buf, sizeof(buf), "-%.1fs", (double)span_sec);
    fb_draw_text(fb, TRAJ_X0, TRAJ_Y1 + 6U, buf, &Font12, p->muted, p->bg);
    fb_draw_text(fb, TRAJ_X0 + TRAJ_W / 2U - 14U, TRAJ_Y1 + 6U, "Time", &Font12, p->muted, p->bg);
    fb_draw_text(fb, TRAJ_X1 - 28U, TRAJ_Y1 + 6U, "0.0s", &Font12, p->muted, p->bg);

    /* Right Y-axis CMNDF labels */
    static const float k_yv[] = { 0.0f, 0.5f, 1.0f, 1.5f };
    for (uint32_t i = 0; i < 4U; i++) {
        uint16_t y = cmndf_to_y(k_yv[i]);
        snprintf(buf, sizeof(buf), "%.1f", (double)k_yv[i]);
        fb_hline(fb, YIN_X0 - 4U, y, 4U, p->border);
        fb_draw_text(fb, YIN_X0 - 28U, (y > 6U) ? (y - 6U) : 0U, buf, &Font12, p->muted, p->bg);
    }

    /* Right X-axis lag labels (tau = 0 .. 200 @ 16 kHz = 0 .. 12.5 ms) */
    fb_draw_text(fb, YIN_X0, YIN_Y1 + 6U, "0ms", &Font12, p->muted, p->bg);
    fb_draw_text(fb, YIN_X0 + YIN_W / 2U - 12U, YIN_Y1 + 6U, "6ms", &Font12, p->muted, p->bg);
    fb_draw_text(fb, YIN_X1 - 28U, YIN_Y1 + 6U, "12ms", &Font12, p->muted, p->bg);
}

static void draw_plots(const pitch_engine_t *eng, const pitch_ui_state_t *st, int32_t midi_lo)
{
    const pitch_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;

    /* ---------- 1. Left panel: Pitch trajectory ---------- */
    ui_fill_rect(fb, TRAJ_X0 + 1U, TRAJ_Y0 + 1U, TRAJ_W - 2U, TRAJ_H - 2U, p->card);

    /* Horizontal 12-TET semitone grid */
    for (int32_t m = midi_lo + 1; m < midi_lo + (int32_t)TRAJ_SPAN_SEMI; m++) {
        int32_t pc = ((m % 12) + 12) % 12;
        uint16_t gy = midi_to_y((float)m, midi_lo);
        uint32_t gcol = (pc == 0 || pc == 2 || pc == 4 || pc == 5 ||
                         pc == 7 || pc == 9 || pc == 11) ? p->grid_major : p->grid;
        fb_hline(fb, TRAJ_X0 + 1U, gy, TRAJ_W - 2U, gcol);
    }

    /* Vertical 1-second gridlines */
    for (uint32_t s = 1U; s <= 3U; s++) {
        uint16_t gx = (uint16_t)(TRAJ_X1 - (uint16_t)((float)s * (32000.0f / 512.0f) * 2.0f));
        if (gx > TRAJ_X0 + 4U && gx < TRAJ_X1 - 4U) {
            fb_vline(fb, gx, TRAJ_Y0 + 1U, TRAJ_H - 2U, p->grid);
        }
    }

    /* Plot input pitch (dashed amber) and output pitch (solid blue/cyan) */
    uint8_t prev_in_ok = 0U, prev_out_ok = 0U;
    uint16_t prev_x = TRAJ_X0 + 1U;
    uint16_t prev_iy = 0U, prev_oy = 0U;
    float prev_im = 0.0f, prev_om = 0.0f;

    for (uint32_t i = 0; i < PITCH_HIST_LEN; i++) {
        uint32_t idx = (eng->hist_wr + i) % PITCH_HIST_LEN;
        float im = eng->hist_in_midi[idx];
        float om = eng->hist_out_midi[idx];
        uint16_t x = (uint16_t)(TRAJ_X0 + i * 2U);

        uint8_t in_ok = (im >= (float)midi_lo && im <= (float)midi_lo + TRAJ_SPAN_SEMI);
        uint8_t out_ok = (om >= (float)midi_lo && om <= (float)midi_lo + TRAJ_SPAN_SEMI);

        if (in_ok) {
            uint16_t iy = midi_to_y(im, midi_lo);
            if (prev_in_ok && fabsf(im - prev_im) < 5.0f && ((i & 1U) == 0U)) {
                fb_draw_line(fb, prev_x, prev_iy, x, iy, p->in_trace);
                if (iy > TRAJ_Y0 + 1U) {
                    fb_draw_line(fb, prev_x, prev_iy - 1, x, iy - 1, p->in_trace);
                }
            } else if ((i & 1U) == 0U) {
                fb_fill_rect(fb, x, iy, 2, 2, p->in_trace);
            }
            prev_iy = iy;
            prev_im = im;
        }
        prev_in_ok = in_ok;

        if (out_ok) {
            uint16_t oy = midi_to_y(om, midi_lo);
            if (prev_out_ok && fabsf(om - prev_om) < 5.0f) {
                fb_draw_line(fb, prev_x, prev_oy, x, oy, p->out_trace);
                if (oy > TRAJ_Y0 + 1U) {
                    fb_draw_line(fb, prev_x, prev_oy - 1, x, oy - 1, p->out_trace);
                }
            } else {
                fb_fill_rect(fb, x, oy, 2, 2, p->out_trace);
            }
            prev_oy = oy;
            prev_om = om;
        }
        prev_out_ok = out_ok;
        prev_x = x;
    }

    fb_draw_rect(fb, TRAJ_X0, TRAJ_Y0, TRAJ_W, TRAJ_H, p->border);

    /* ---------- 2. Right panel: YIN CMNDF d'(tau) ---------- */
    ui_fill_rect(fb, YIN_X0 + 1U, YIN_Y0 + 1U, YIN_W - 2U, YIN_H - 2U, p->card);

    /* Horizontal reference lines at 0.5 and 1.0 */
    fb_hline(fb, YIN_X0 + 1U, cmndf_to_y(0.5f), YIN_W - 2U, p->grid);
    fb_hline(fb, YIN_X0 + 1U, cmndf_to_y(1.0f), YIN_W - 2U, p->grid_major);

    /* Dashed YIN threshold line at 0.15 */
    uint16_t th_y = cmndf_to_y(PITCH_YIN_THRESH);
    for (uint16_t dx = 2U; dx < YIN_W - 4U; dx += 6U) {
        fb_hline(fb, (uint16_t)(YIN_X0 + dx), th_y, 3U, p->thresh);
    }

    /* Plot CMNDF curve */
    uint16_t px = YIN_X0 + 1U;
    uint16_t py = cmndf_to_y(eng->yin_cmndf[0]);
    for (uint32_t tau = 1U; tau <= PITCH_YIN_MAX_TAU; tau++) {
        uint16_t cx = (uint16_t)(YIN_X0 + 1U + (tau * (YIN_W - 3U)) / PITCH_YIN_MAX_TAU);
        uint16_t cy = cmndf_to_y(eng->yin_cmndf[tau]);
        fb_draw_line(fb, px, py, cx, cy, p->yin_trace);
        if (cy > YIN_Y0 + 1U && py > YIN_Y0 + 1U) {
            fb_draw_line(fb, px, py - 1, cx, cy - 1, p->yin_trace);
        }
        px = cx;
        py = cy;
    }

    /* Highlight detected valley tau* */
    if (eng->has_pitch && eng->yin_best_tau >= PITCH_YIN_MIN_TAU) {
        uint16_t vx = (uint16_t)(YIN_X0 + 1U + (eng->yin_best_tau * (YIN_W - 3U)) / PITCH_YIN_MAX_TAU);
        uint16_t vy = cmndf_to_y(eng->yin_best_val);
        fb_fill_circle(fb, vx, vy, 4, p->marker);

        char tbuf[24];
        snprintf(tbuf, sizeof(tbuf), "tau=%lu (%.0fHz)",
                 (unsigned long)eng->yin_best_tau, (double)eng->in_f0_hz);
        fb_draw_text(fb, YIN_X0 + 8U, YIN_Y0 + 8U, tbuf, &Font12, p->marker, p->card);
    }

    fb_draw_rect(fb, YIN_X0, YIN_Y0, YIN_W, YIN_H, p->border);
}

static void draw_buttons(const pitch_ui_state_t *st)
{
    const pitch_pal_t *p = get_pal(st->theme);
    uint32_t *fb = g_ui.fb;
    char labels[BTN_COUNT][16];

    snprintf(labels[0], sizeof(labels[0]), "%s", k_pitch_mode_short[st->mode]);
    snprintf(labels[1], sizeof(labels[1]), "SEMI -");
    snprintf(labels[2], sizeof(labels[2]), "SEMI +");
    snprintf(labels[3], sizeof(labels[3]), "%s", st->use_wsola ? "WSOLA" : "OLA");
    snprintf(labels[4], sizeof(labels[4]), "%s", st->frozen ? "RESUME" : "FREEZE");
    snprintf(labels[5], sizeof(labels[5]), "%s", (st->theme == FB_THEME_LIGHT) ? "LIGHT" : "DARK");

    for (uint32_t i = 0; i < BTN_COUNT; i++) {
        uint16_t bx = (uint16_t)(BTN_X0 + i * (BTN_W + BTN_GAP));
        uint32_t bg = p->btn_bg;
        uint32_t fg = p->text;
        if (i == 0U && st->mode != PITCH_MODE_BYPASS) { bg = p->btn_act; fg = p->pill_text; }
        if (i == 3U && st->use_wsola) { bg = p->pill_on; fg = p->pill_text; }
        if (i == 4U && st->frozen) { bg = p->pill_off; fg = p->pill_text; }

        ui_fill_rect(fb, bx, BTN_Y0, BTN_W, BTN_H, bg);
        fb_draw_rect(fb, bx, BTN_Y0, BTN_W, BTN_H, p->border);

        uint16_t len = (uint16_t)strlen(labels[i]);
        uint16_t tx = (uint16_t)(bx + (BTN_W - len * Font16.Width) / 2U);
        fb_draw_text(fb, tx, BTN_Y0 + 14U, labels[i], &Font16, fg, bg);
    }
}

uint8_t pitch_ui_init(uint32_t *fb, const pitch_engine_t *eng, const pitch_ui_state_t *st)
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
    pitch_ui_redraw_all(eng, st);
    return 1U;
}

void pitch_ui_redraw_all(const pitch_engine_t *eng, const pitch_ui_state_t *st)
{
    if (!g_ui.ready) return;

    const pitch_pal_t *p = get_pal(st->theme);
    int32_t midi_lo = choose_midi_lo(eng);
    ui_fill_rect(g_ui.fb, 0U, 0U, FB_UI_W, FB_UI_H, p->bg);
    draw_topbar(st);
    draw_readout_strip(eng, st);
    draw_panel_chrome(st, midi_lo);
    draw_plots(eng, st, midi_lo);
    draw_buttons(st);

    g_ui.prev = *st;
    g_ui.last_midi_lo = midi_lo;
}

void pitch_ui_update(const pitch_engine_t *eng, const pitch_ui_state_t *st)
{
    if (!g_ui.ready) return;

    if (st->theme != g_ui.prev.theme) {
        pitch_ui_redraw_all(eng, st);
        return;
    }

    uint8_t top_dirty = (st->active_linein != g_ui.prev.active_linein) ||
                        (st->use_wsola != g_ui.prev.use_wsola) ||
                        (st->frozen != g_ui.prev.frozen);
    uint8_t btn_dirty = top_dirty ||
                        (st->mode != g_ui.prev.mode) ||
                        (st->semitones != g_ui.prev.semitones);

    if (top_dirty) {
        draw_topbar(st);
    }
    if (btn_dirty) {
        draw_buttons(st);
    }

    if (!st->frozen || btn_dirty) {
        int32_t midi_lo = choose_midi_lo(eng);
        if (midi_lo != g_ui.last_midi_lo) {
            draw_panel_chrome(st, midi_lo);
            g_ui.last_midi_lo = midi_lo;
        }
        draw_readout_strip(eng, st);
        draw_plots(eng, st, midi_lo);
    }

    g_ui.prev = *st;
}

#ifndef HOST_SIM
pitch_ui_evt_t pitch_ui_poll_touch(uint32_t now_ms)
{
    if (!g_ui.ready || !g_ui.ts_ok) {
        return PITCH_UI_EVT_NONE;
    }
    if (now_ms - g_ui.last_touch_ms < 220U) {
        return PITCH_UI_EVT_NONE;
    }

    TS_StateTypeDef ts;
    if (BSP_TS_GetState(&ts) != TS_OK || ts.touchDetected == 0U) {
        return PITCH_UI_EVT_NONE;
    }

    uint16_t x = ts.touchX[0];
    uint16_t y = ts.touchY[0];
    if (y >= BTN_Y0 && y <= BTN_Y0 + BTN_H) {
        for (uint32_t i = 0; i < BTN_COUNT; i++) {
            uint16_t bx = (uint16_t)(BTN_X0 + i * (BTN_W + BTN_GAP));
            if (x >= bx && x <= bx + BTN_W) {
                g_ui.last_touch_ms = now_ms;
                return (pitch_ui_evt_t)(PITCH_UI_EVT_CYCLE_MODE + i);
            }
        }
    }
    return PITCH_UI_EVT_NONE;
}
#endif
