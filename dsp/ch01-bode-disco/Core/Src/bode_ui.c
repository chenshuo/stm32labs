#include "bode_ui.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef HOST_SIM
#include "stm32f769i_discovery_lcd.h"
#endif

/* Plot shared horizontal geometry: 3 decades [20, 20kHz] -> 236 px/decade */
#define PLOT_X          66U
#define PLOT_W          708U
#define PLOT_X2         (PLOT_X + PLOT_W)   /* 774 */

/* Magnitude plot: +20 dB .. -60 dB (80 dB span => exact 2.0 px/dB) */
#define MAG_TOP         60U
#define MAG_H           160U
#define MAG_BOT         (MAG_TOP + MAG_H)   /* 220 */
#define MAG_MAX_DB      20.0f
#define MAG_MIN_DB      (-60.0f)

/* Phase plot: +180 deg .. -180 deg (360 deg span => exact 0.4 px/deg) */
#define PHA_TOP         240U
#define PHA_H           144U
#define PHA_BOT         (PHA_TOP + PHA_H)   /* 384 */

/* Footer card geometry */
#define FOOT_X          12U
#define FOOT_Y          410U
#define FOOT_W          776U
#define FOOT_H          64U

typedef struct {
    uint32_t bg;
    uint32_t topbar;
    uint32_t card;
    uint32_t border;
    uint32_t grid_minor;
    uint32_t grid_major;
    uint32_t grid_zero;
    uint32_t text;
    uint32_t muted;
    uint32_t mag_col;
    uint32_t pha_col;
    uint32_t summary;
    uint32_t green;
    uint32_t red;
    uint32_t warn_bg;
    uint32_t warn_fg;
    uint32_t pill_idle;
    uint32_t pill_text;
    uint32_t head_dot;
} bode_pal_t;

static const bode_pal_t k_pal_dark = {
    .bg         = 0xFF0F172AU,
    .topbar     = 0xFF1E293BU,
    .card       = 0xFF162033U,
    .border     = 0xFF334155U,
    .grid_minor = 0xFF1E2B40U,
    .grid_major = 0xFF2B3C56U,
    .grid_zero  = 0xFF475569U,
    .text       = 0xFFF1F5F9U,
    .muted      = 0xFF94A3B8U,
    .mag_col    = 0xFF22D3EEU,
    .pha_col    = 0xFFF59E0BU,
    .summary    = 0xFFFACC15U,
    .green      = 0xFF16A34AU,
    .red        = 0xFFDC2626U,
    .warn_bg    = 0xFFF59E0BU,
    .warn_fg    = 0xFF0F172AU,
    .pill_idle  = 0xFF334155U,
    .pill_text  = 0xFFFFFFFFU,
    .head_dot   = 0xFFFFFFFFU
};

static const bode_pal_t k_pal_light = {
    .bg         = 0xFFFFFFFFU,
    .topbar     = 0xFFF1F5F9U,
    .card       = 0xFFFFFFFFU,
    .border     = 0xFF94A3B8U,
    .grid_minor = 0xFFF1F5F9U,
    .grid_major = 0xFFE2E8F0U,
    .grid_zero  = 0xFF94A3B8U,
    .text       = 0xFF0F172AU,
    .muted      = 0xFF475569U,
    .mag_col    = 0xFF0369A1U,
    .pha_col    = 0xFFEA580CU,
    .summary    = 0xFFB45309U,
    .green      = 0xFF15803DU,
    .red        = 0xFFB91C1CU,
    .warn_bg    = 0xFFD97706U,
    .warn_fg    = 0xFFFFFFFFU,
    .pill_idle  = 0xFF64748BU,
    .pill_text  = 0xFFFFFFFFU,
    .head_dot   = 0xFF0F172AU
};

/* Vertical grid lines across 20 Hz .. 20 kHz */
typedef struct {
    float       freq_hz;
    uint8_t     is_major;
    const char *label;
} xgrid_tick_t;

static const xgrid_tick_t k_xgrid[] = {
    {    20.0f, 1U, "20"   },
    {    30.0f, 0U, NULL   },
    {    50.0f, 0U, NULL   },
    {   100.0f, 1U, "100"  },
    {   200.0f, 1U, "200"  },
    {   300.0f, 0U, NULL   },
    {   500.0f, 0U, NULL   },
    {  1000.0f, 1U, "1k"   },
    {  2000.0f, 1U, "2k"   },
    {  3000.0f, 0U, NULL   },
    {  5000.0f, 0U, NULL   },
    { 10000.0f, 1U, "10k"  },
    { 20000.0f, 1U, "20kHz"}
};

static uint32_t  *g_fb = NULL;
static fb_theme_t g_theme = FB_THEME_DARK;
static uint16_t   k_pt_x[BODE_NUM_POINTS];
static uint16_t   k_xgrid_px[sizeof(k_xgrid) / sizeof(k_xgrid[0])];

static inline const bode_pal_t *get_pal(void)
{
    return (g_theme == FB_THEME_LIGHT) ? &k_pal_light : &k_pal_dark;
}

static uint16_t freq_to_x(float freq_hz)
{
    double norm = log10((double)freq_hz / BODE_FMIN_HZ) / 3.0;
    if (norm < 0.0) norm = 0.0;
    else if (norm > 1.0) norm = 1.0;
    return (uint16_t)(PLOT_X + (uint16_t)llround(norm * (double)PLOT_W));
}

static uint16_t mag_to_y(float mag_db)
{
    if (mag_db > MAG_MAX_DB) mag_db = MAG_MAX_DB;
    else if (mag_db < MAG_MIN_DB) mag_db = MAG_MIN_DB;
    int32_t y = (int32_t)MAG_TOP + (int32_t)lroundf((MAG_MAX_DB - mag_db) * 2.0f);
    if (y <= (int32_t)MAG_TOP) return MAG_TOP + 1U;
    if (y >= (int32_t)MAG_BOT) return MAG_BOT - 1U;
    return (uint16_t)y;
}

static uint16_t pha_to_y(float phase_deg)
{
    if (phase_deg > 180.0f) phase_deg = 180.0f;
    else if (phase_deg < -180.0f) phase_deg = -180.0f;
    int32_t y = (int32_t)PHA_TOP + (int32_t)lroundf((180.0f - phase_deg) * 0.4f);
    if (y <= (int32_t)PHA_TOP) return PHA_TOP + 1U;
    if (y >= (int32_t)PHA_BOT) return PHA_BOT - 1U;
    return (uint16_t)y;
}

static void fmt_signed_tenth(char *buf, size_t sz, float val)
{
    int32_t t = (int32_t)lroundf(val * 10.0f);
    char sign = (t < 0) ? '-' : '+';
    if (t < 0) t = -t;
    snprintf(buf, sz, "%c%ld.%ld", sign, (long)(t / 10), (long)(t % 10));
}

static void fmt_freq_short(char *buf, size_t sz, float freq_hz)
{
    if (freq_hz <= 0.0f) {
        snprintf(buf, sz, "--");
    } else if (freq_hz < 1000.0f) {
        snprintf(buf, sz, "%uHz", (unsigned)lroundf(freq_hz));
    } else if (freq_hz < 10000.0f) {
        uint32_t hk = (uint32_t)lroundf(freq_hz * 0.1f);
        snprintf(buf, sz, "%u.%02uk", (unsigned)(hk / 100U), (unsigned)(hk % 100U));
    } else {
        uint32_t dk = (uint32_t)lroundf(freq_hz * 0.01f);
        snprintf(buf, sz, "%u.%uk", (unsigned)(dk / 10U), (unsigned)(dk % 10U));
    }
}

static void draw_clipped_dot(uint16_t cx, uint16_t cy,
                             uint16_t x0, uint16_t x1,
                             uint16_t y0, uint16_t y1,
                             uint16_t radius, uint32_t col)
{
    int32_t r = (int32_t)radius;
    for (int32_t dy = -r; dy <= r; dy++) {
        int32_t py = (int32_t)cy + dy;
        if (py < (int32_t)y0 || py > (int32_t)y1) continue;
        for (int32_t dx = -r; dx <= r; dx++) {
            int32_t px = (int32_t)cx + dx;
            if (px >= (int32_t)x0 && px <= (int32_t)x1) {
                fb_pixel(g_fb, px, py, col);
            }
        }
    }
}

static void draw_clipped_line(int32_t ax, int32_t ay, int32_t bx, int32_t by,
                              uint16_t x0, uint16_t x1,
                              uint16_t y0, uint16_t y1,
                              uint32_t col)
{
    int32_t dx = abs(bx - ax);
    int32_t sx = (ax < bx) ? 1 : -1;
    int32_t dy = -abs(by - ay);
    int32_t sy = (ay < by) ? 1 : -1;
    int32_t err = dx + dy;

    for (;;) {
        if (ax >= (int32_t)x0 && ax <= (int32_t)x1) {
            if (ay >= (int32_t)y0 && ay <= (int32_t)y1) {
                fb_pixel(g_fb, ax, ay, col);
            }
            if ((ay + 1) >= (int32_t)y0 && (ay + 1) <= (int32_t)y1) {
                fb_pixel(g_fb, ax, ay + 1, col);
            }
        }
        if (ax == bx && ay == by) break;
        int32_t e2 = 2 * err;
        if (e2 >= dy) { err += dy; ax += sx; }
        if (e2 <= dx) { err += dx; ay += sy; }
    }
}

static void draw_plot_grid_slice(uint16_t sx0, uint16_t sx1)
{
    const bode_pal_t *p = get_pal();
    if (sx0 <= PLOT_X) sx0 = PLOT_X + 1U;
    if (sx1 >= PLOT_X2) sx1 = PLOT_X2 - 1U;
    if (sx0 > sx1) return;
    uint16_t sw = (uint16_t)(sx1 - sx0 + 1U);

    fb_fill_rect(g_fb, sx0, MAG_TOP + 1U, sw, MAG_H - 1U, p->card);
    fb_fill_rect(g_fb, sx0, PHA_TOP + 1U, sw, PHA_H - 1U, p->card);

    for (uint32_t g = 0U; g < (sizeof(k_xgrid) / sizeof(k_xgrid[0])); g++) {
        uint16_t gx = k_xgrid_px[g];
        if (gx >= sx0 && gx <= sx1 && gx > PLOT_X && gx < PLOT_X2) {
            uint32_t gc = k_xgrid[g].is_major ? p->grid_major : p->grid_minor;
            fb_vline(g_fb, gx, MAG_TOP + 1U, MAG_H - 1U, gc);
            fb_vline(g_fb, gx, PHA_TOP + 1U, PHA_H - 1U, gc);
        }
    }

    static const uint16_t k_mag_y[3] = { MAG_TOP + 40U, MAG_TOP + 80U, MAG_TOP + 120U };
    for (uint32_t i = 0U; i < 3U; i++) {
        fb_hline(g_fb, sx0, k_mag_y[i], sw, (i == 0U) ? p->grid_zero : p->grid_major);
    }

    static const uint16_t k_pha_y[3] = { PHA_TOP + 36U, PHA_TOP + 72U, PHA_TOP + 108U };
    for (uint32_t i = 0U; i < 3U; i++) {
        fb_hline(g_fb, sx0, k_pha_y[i], sw, (i == 1U) ? p->grid_zero : p->grid_major);
    }
}

static void draw_trace_slice(const bode_engine_t *eng,
                             uint16_t k_start,
                             uint16_t k_end,
                             uint16_t sx0,
                             uint16_t sx1)
{
    const bode_pal_t *pal = get_pal();
    if (sx0 <= PLOT_X) sx0 = PLOT_X + 1U;
    if (sx1 >= PLOT_X2) sx1 = PLOT_X2 - 1U;
    if (k_end >= BODE_NUM_POINTS) k_end = BODE_NUM_POINTS - 1U;

    for (uint16_t k = k_start; k < k_end; k++) {
        const bode_point_t *a = &eng->points[k];
        const bode_point_t *b = &eng->points[k + 1U];
        if ((a->flags & BODE_FLAG_VALID) == 0U || (b->flags & BODE_FLAG_VALID) == 0U) {
            continue;
        }
        draw_clipped_line((int32_t)k_pt_x[k], (int32_t)mag_to_y(a->mag_db),
                          (int32_t)k_pt_x[k + 1U], (int32_t)mag_to_y(b->mag_db),
                          sx0, sx1, MAG_TOP + 1U, MAG_BOT - 1U, pal->mag_col);

        if (fabsf(b->phase_deg - a->phase_deg) <= 180.0f) {
            draw_clipped_line((int32_t)k_pt_x[k], (int32_t)pha_to_y(a->phase_deg),
                              (int32_t)k_pt_x[k + 1U], (int32_t)pha_to_y(b->phase_deg),
                              sx0, sx1, PHA_TOP + 1U, PHA_BOT - 1U, pal->pha_col);
        }
    }

    for (uint16_t k = k_start; k <= k_end; k++) {
        const bode_point_t *p = &eng->points[k];
        if ((p->flags & BODE_FLAG_VALID) == 0U) continue;
        uint8_t is_head = (eng->running && ((k + 1U) == eng->cur_idx)) ? 1U : 0U;
        uint16_t rad = is_head ? 2U : 1U;
        uint32_t mc = ((p->flags & BODE_FLAG_CLIP) != 0U) ? pal->red : (is_head ? pal->head_dot : pal->mag_col);
        uint32_t pc = ((p->flags & BODE_FLAG_CLIP) != 0U) ? pal->red : (is_head ? pal->head_dot : pal->pha_col);

        draw_clipped_dot(k_pt_x[k], mag_to_y(p->mag_db), sx0, sx1, MAG_TOP + 1U, MAG_BOT - 1U, rad, mc);
        draw_clipped_dot(k_pt_x[k], pha_to_y(p->phase_deg), sx0, sx1, PHA_TOP + 1U, PHA_BOT - 1U, rad, pc);
    }
}

static void draw_header_badges(const bode_engine_t *eng)
{
    const bode_pal_t *p = get_pal();
    char text[48];

    uint32_t state_col = p->warn_bg;
    uint32_t state_fg  = p->warn_fg;
    const char *state_str = "HOLD";
    if (eng->cal_mode) {
        state_col = p->mag_col;
        state_fg  = p->pill_text;
        state_str = "CAL!";
    } else if (eng->running) {
        state_col = p->green;
        state_fg  = p->pill_text;
        state_str = eng->continuous ? "LIVE" : "ONCE";
    }
    fb_fill_rect(g_fb, 272U, 7U, 88U, 28U, state_col);
    fb_draw_text(g_fb, 294U, 13U, state_str, &Font16, state_fg, state_col);

    uint32_t cal_col = p->pill_idle;
    const char *cal_str = "CAL:OFF";
    if (eng->cal_failed) {
        cal_col = p->red;
        cal_str = "CAL:ERR";
    } else if (eng->cal_valid) {
        cal_col = p->green;
        cal_str = "CAL: ON";
    }
    fb_fill_rect(g_fb, 368U, 7U, 106U, 28U, cal_col);
    fb_draw_text(g_fb, 382U, 13U, cal_str, &Font16, p->pill_text, cal_col);

    fb_fill_rect(g_fb, 482U, 6U, 310U, 30U, p->topbar);

    char fstr[16];
    uint16_t show_idx = eng->cur_idx;
    if (show_idx >= BODE_NUM_POINTS) show_idx = BODE_NUM_POINTS - 1U;
    fmt_freq_short(fstr, sizeof(fstr), eng->points[show_idx].freq_hz);
    snprintf(text, sizeof(text), "DRV:%2u%%  PT:%2u/%u %-6s",
             (unsigned)eng->drive_pct,
             (unsigned)(show_idx + 1U),
             (unsigned)BODE_NUM_POINTS,
             fstr);
    fb_draw_text(g_fb, 486U, 13U, text, &Font16, p->text, p->topbar);
}

static void draw_footer_summary(const bode_engine_t *eng)
{
    const bode_pal_t *p = get_pal();
    char pk_mag[16], pk_freq[16], fc_str[16], ref_str[16], line1[112];

    fb_fill_rect(g_fb, FOOT_X + 2U, FOOT_Y + 2U, FOOT_W - 4U, 32U, p->card);

    const bode_summary_t *s = &eng->summary;
    if (s->valid_count == 0U) {
        snprintf(line1, sizeof(line1), "SWEEP #%lu  Waiting for first sweep completion...",
                 (unsigned long)eng->sweep_count);
    } else {
        fmt_signed_tenth(pk_mag, sizeof(pk_mag), s->peak_mag_db);
        fmt_freq_short(pk_freq, sizeof(pk_freq), s->peak_freq_hz);
        fmt_freq_short(fc_str, sizeof(fc_str), s->f_minus3db_hz);
        fmt_signed_tenth(ref_str, sizeof(ref_str), s->min_ref_dbfs);

        snprintf(line1, sizeof(line1), "PK:%sdB @ %-6s  -3dB:%-6s  REF:%sdB  #%lu",
                 pk_mag, pk_freq, fc_str, ref_str, (unsigned long)eng->sweep_count);
    }
    fb_draw_text(g_fb, FOOT_X + 12U, FOOT_Y + 10U, line1, &Font16, p->summary, p->card);

    fb_fill_rect(g_fb, 688U, FOOT_Y + 6U, 94U, 24U, p->card);
    if (s->any_clip) {
        fb_fill_rect(g_fb, 692U, FOOT_Y + 7U, 88U, 20U, p->red);
        fb_draw_text(g_fb, 708U, FOOT_Y + 11U, "ADC CLIP!", &Font12, p->pill_text, p->red);
    } else if (s->any_ref_low) {
        fb_fill_rect(g_fb, 692U, FOOT_Y + 7U, 88U, 20U, p->warn_bg);
        fb_draw_text(g_fb, 706U, FOOT_Y + 11U, "REF LOW!", &Font12, p->warn_fg, p->warn_bg);
    }
}

static void draw_static_chrome(const bode_engine_t *eng)
{
    const bode_pal_t *p = get_pal();
    fb_clear(g_fb, p->bg);

    fb_fill_rect(g_fb, 0U, 0U, FB_UI_W, 41U, p->topbar);
    fb_hline(g_fb, 0U, 41U, FB_UI_W, p->border);
    fb_draw_text(g_fb, 14U, 11U, "CH01 BODE PLOTTER", &Font20, p->text, p->topbar);

    fb_fill_rect(g_fb, 66U, 48U, 10U, 6U, p->mag_col);
    fb_draw_text(g_fb, 82U, 45U, "MAGNITUDE (+20 to -60 dB, 48 kHz Lock-In)", &Font12, p->mag_col, p->bg);

    fb_fill_rect(g_fb, 66U, 228U, 10U, 6U, p->pha_col);
    fb_draw_text(g_fb, 82U, 225U, "PHASE (+180 to -180 deg, H = R_DUT / L_REF)", &Font12, p->pha_col, p->bg);

    static const struct { uint16_t y; const char *txt; } k_mag_labels[] = {
        { MAG_TOP,        " +20" }, { MAG_TOP + 40U,  "   0" },
        { MAG_TOP + 80U,  " -20" }, { MAG_TOP + 120U, " -40" }, { MAG_BOT, " -60" }
    };
    for (uint32_t i = 0U; i < 5U; i++) {
        fb_draw_text(g_fb, 26U, k_mag_labels[i].y - 6U, k_mag_labels[i].txt, &Font12, p->muted, p->bg);
    }
    fb_draw_text(g_fb, 10U, MAG_TOP + 74U, "dB", &Font12, p->muted, p->bg);

    static const struct { uint16_t y; const char *txt; } k_pha_labels[] = {
        { PHA_TOP,        "+180" }, { PHA_TOP + 36U,  " +90" },
        { PHA_TOP + 72U,  "   0" }, { PHA_TOP + 108U, " -90" }, { PHA_BOT, "-180" }
    };
    for (uint32_t i = 0U; i < 5U; i++) {
        fb_draw_text(g_fb, 26U, k_pha_labels[i].y - 6U, k_pha_labels[i].txt, &Font12, p->muted, p->bg);
    }
    fb_draw_text(g_fb, 6U, PHA_TOP + 66U, "deg", &Font12, p->muted, p->bg);

    draw_plot_grid_slice(PLOT_X + 1U, PLOT_X2 - 1U);
    fb_draw_rect(g_fb, PLOT_X, MAG_TOP, PLOT_W, MAG_H, p->border);
    fb_draw_rect(g_fb, PLOT_X, PHA_TOP, PLOT_W, PHA_H, p->border);

    for (uint32_t g = 0U; g < (sizeof(k_xgrid) / sizeof(k_xgrid[0])); g++) {
        if (k_xgrid[g].label != NULL) {
            size_t len = strlen(k_xgrid[g].label);
            int32_t lx = (int32_t)k_xgrid_px[g] - ((int32_t)len * 7) / 2;
            if (lx < 2) lx = 2;
            if (lx > (int32_t)(FB_UI_W - (uint16_t)(len * 7U) - 4U)) {
                lx = (int32_t)(FB_UI_W - (uint16_t)(len * 7U) - 4U);
            }
            fb_draw_text(g_fb, (uint16_t)lx, PHA_BOT + 6U, k_xgrid[g].label, &Font12, p->muted, p->bg);
        }
    }

    fb_fill_rect(g_fb, FOOT_X, FOOT_Y, FOOT_W, FOOT_H, p->card);
    fb_draw_rect(g_fb, FOOT_X, FOOT_Y, FOOT_W, FOOT_H, p->border);
    fb_draw_text(g_fb, FOOT_X + 12U, FOOT_Y + 42U,
                 "WIRE: CN13(OUT)->Ref(L)&DUT->CN14(L=Ref,R=DUT) | BTN:Pause/Cal | UART:s/c/k/d/t/+/-",
                 &Font12, p->muted, p->card);

    draw_header_badges(eng);
    draw_footer_summary(eng);
}

void bode_ui_init_fb(uint32_t *fb, const bode_engine_t *eng, fb_theme_t theme)
{
    g_fb = fb;
    g_theme = theme;
    for (uint16_t k = 0U; k < BODE_NUM_POINTS; k++) {
        k_pt_x[k] = freq_to_x(eng->points[k].freq_hz);
    }
    for (uint32_t g = 0U; g < (sizeof(k_xgrid) / sizeof(k_xgrid[0])); g++) {
        k_xgrid_px[g] = freq_to_x(k_xgrid[g].freq_hz);
    }

    draw_static_chrome(eng);
    draw_trace_slice(eng, 0U, BODE_NUM_POINTS - 1U, PLOT_X + 1U, PLOT_X2 - 1U);
}

#ifndef HOST_SIM
void bode_ui_init(const bode_engine_t *eng)
{
    BSP_LCD_Init();
    BSP_LCD_LayerDefaultInit(LTDC_ACTIVE_LAYER_BACKGROUND, LCD_FB_START_ADDRESS);
    BSP_LCD_SelectLayer(LTDC_ACTIVE_LAYER_BACKGROUND);
    BSP_LCD_DisplayOn();
    bode_ui_init_fb((uint32_t *)LCD_FB_START_ADDRESS, eng, FB_THEME_DARK);
}
#endif

void bode_ui_set_theme(fb_theme_t theme, const bode_engine_t *eng)
{
    g_theme = theme;
    if (g_fb != NULL) {
        bode_ui_redraw_all(eng);
    }
}

fb_theme_t bode_ui_get_theme(void)
{
    return g_theme;
}

void bode_ui_redraw_all(const bode_engine_t *eng)
{
    if (g_fb == NULL) return;
    draw_static_chrome(eng);
    draw_trace_slice(eng, 0U, BODE_NUM_POINTS - 1U, PLOT_X + 1U, PLOT_X2 - 1U);
}

void bode_ui_update(bode_engine_t *eng)
{
    if (g_fb == NULL) return;
    int32_t first_dirty = -1;
    int32_t last_dirty = -1;

    for (uint16_t k = 0U; k < BODE_NUM_POINTS; k++) {
        if (eng->point_dirty[k]) {
            if (first_dirty < 0) first_dirty = (int32_t)k;
            last_dirty = (int32_t)k;
            eng->point_dirty[k] = 0U;
        }
    }

    if (first_dirty >= 0) {
        uint16_t f_idx = (uint16_t)first_dirty;
        uint16_t l_idx = (uint16_t)last_dirty;
        uint16_t sx0 = (f_idx > 0U) ? (uint16_t)(k_pt_x[f_idx - 1U] - 2U) : (PLOT_X + 1U);
        uint16_t sx1 = (l_idx + 1U < BODE_NUM_POINTS)
                           ? (uint16_t)(k_pt_x[l_idx + 1U] + 2U) : (PLOT_X2 - 1U);
        if (sx0 <= PLOT_X) sx0 = PLOT_X + 1U;
        if (sx1 >= PLOT_X2) sx1 = PLOT_X2 - 1U;

        uint16_t seg_start = (f_idx >= 2U) ? (uint16_t)(f_idx - 2U) : 0U;
        uint16_t seg_end = (uint16_t)((l_idx + 2U < BODE_NUM_POINTS) ? (l_idx + 2U) : (BODE_NUM_POINTS - 1U));

        draw_plot_grid_slice(sx0, sx1);
        draw_trace_slice(eng, seg_start, seg_end, sx0, sx1);
        draw_header_badges(eng);
    }

    if (eng->summary_dirty) {
        eng->summary_dirty = 0U;
        draw_header_badges(eng);
        draw_footer_summary(eng);
    }
}
