#include "bode_ui.h"

#include "stm32f769i_discovery_lcd.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Screen dimensions (800x480 landscape DSI video mode) */
#define UI_WIDTH        800U
#define UI_HEIGHT       480U

/* Dark slate color palette (ARGB8888, consistent with ch05-dtmf-disco) */
#define COL_BG          0xFF0F172AU
#define COL_TOPBAR      0xFF1E293BU
#define COL_CARD        0xFF162033U
#define COL_BORDER      0xFF334155U
#define COL_GRID_MINOR  0xFF1E2B40U
#define COL_GRID_MAJOR  0xFF2B3C56U
#define COL_GRID_ZERO   0xFF475569U
#define COL_TEXT        0xFFF1F5F9U
#define COL_MUTED       0xFF94A3B8U
#define COL_CYAN        0xFF22D3EEU
#define COL_AMBER       0xFFF59E0BU
#define COL_GOLD        0xFFFACC15U
#define COL_GREEN       0xFF16A34AU
#define COL_RED         0xFFDC2626U
#define COL_WHITE       0xFFFFFFFFU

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

static uint16_t k_pt_x[BODE_NUM_POINTS];
static uint16_t k_xgrid_px[sizeof(k_xgrid) / sizeof(k_xgrid[0])];

static uint16_t freq_to_x(float freq_hz)
{
    double norm = log10((double)freq_hz / BODE_FMIN_HZ) / 3.0;
    if (norm < 0.0) {
        norm = 0.0;
    } else if (norm > 1.0) {
        norm = 1.0;
    }
    return (uint16_t)(PLOT_X + (uint16_t)llround(norm * (double)PLOT_W));
}

static uint16_t mag_to_y(float mag_db)
{
    if (mag_db > MAG_MAX_DB) {
        mag_db = MAG_MAX_DB;
    } else if (mag_db < MAG_MIN_DB) {
        mag_db = MAG_MIN_DB;
    }
    int32_t y = (int32_t)MAG_TOP + (int32_t)lroundf((MAG_MAX_DB - mag_db) * 2.0f);
    if (y <= (int32_t)MAG_TOP) {
        return MAG_TOP + 1U;
    }
    if (y >= (int32_t)MAG_BOT) {
        return MAG_BOT - 1U;
    }
    return (uint16_t)y;
}

static uint16_t pha_to_y(float phase_deg)
{
    if (phase_deg > 180.0f) {
        phase_deg = 180.0f;
    } else if (phase_deg < -180.0f) {
        phase_deg = -180.0f;
    }
    int32_t y = (int32_t)PHA_TOP + (int32_t)lroundf((180.0f - phase_deg) * 0.4f);
    if (y <= (int32_t)PHA_TOP) {
        return PHA_TOP + 1U;
    }
    if (y >= (int32_t)PHA_BOT) {
        return PHA_BOT - 1U;
    }
    return (uint16_t)y;
}

static void fmt_signed_tenth(char *buf, size_t sz, float val)
{
    int32_t t = (int32_t)lroundf(val * 10.0f);
    char sign = (t < 0) ? '-' : '+';
    if (t < 0) {
        t = -t;
    }
    snprintf(buf, sz, "%c%ld.%ld", sign, (long)(t / 10), (long)(t % 10));
}

static void fmt_freq_short(char *buf, size_t sz, float freq_hz)
{
    if (freq_hz <= 0.0f) {
        snprintf(buf, sz, "--");
    } else if (freq_hz < 1000.0f) {
        snprintf(buf, sz, "%uHz", (unsigned)lroundf(freq_hz));
    } else if (freq_hz < 10000.0f) {
        uint32_t hk = (uint32_t)lroundf(freq_hz * 0.1f); /* in 0.01 kHz */
        snprintf(buf, sz, "%u.%02uk", (unsigned)(hk / 100U), (unsigned)(hk % 100U));
    } else {
        uint32_t dk = (uint32_t)lroundf(freq_hz * 0.01f); /* in 0.1 kHz */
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
        if (py < (int32_t)y0 || py > (int32_t)y1) {
            continue;
        }
        for (int32_t dx = -r; dx <= r; dx++) {
            int32_t px = (int32_t)cx + dx;
            if (px >= (int32_t)x0 && px <= (int32_t)x1) {
                BSP_LCD_DrawPixel((uint16_t)px, (uint16_t)py, col);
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
                BSP_LCD_DrawPixel((uint16_t)ax, (uint16_t)ay, col);
            }
            if ((ay + 1) >= (int32_t)y0 && (ay + 1) <= (int32_t)y1) {
                BSP_LCD_DrawPixel((uint16_t)ax, (uint16_t)(ay + 1), col);
            }
        }
        if (ax == bx && ay == by) {
            break;
        }
        int32_t e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            ax += sx;
        }
        if (e2 <= dx) {
            err += dx;
            ay += sy;
        }
    }
}

static void draw_plot_grid_slice(uint16_t sx0, uint16_t sx1)
{
    if (sx0 <= PLOT_X) {
        sx0 = PLOT_X + 1U;
    }
    if (sx1 >= PLOT_X2) {
        sx1 = PLOT_X2 - 1U;
    }
    if (sx0 > sx1) {
        return;
    }
    uint16_t sw = (uint16_t)(sx1 - sx0 + 1U);

    /* Clear interior background of both plot boxes inside slice [sx0 .. sx1] */
    BSP_LCD_SetTextColor(COL_CARD);
    BSP_LCD_FillRect(sx0, MAG_TOP + 1U, sw, MAG_H - 1U);
    BSP_LCD_FillRect(sx0, PHA_TOP + 1U, sw, PHA_H - 1U);

    /* Vertical log frequency grid lines falling in [sx0 .. sx1] */
    for (uint32_t g = 0U; g < (sizeof(k_xgrid) / sizeof(k_xgrid[0])); g++) {
        uint16_t gx = k_xgrid_px[g];
        if (gx >= sx0 && gx <= sx1 && gx > PLOT_X && gx < PLOT_X2) {
            BSP_LCD_SetTextColor(k_xgrid[g].is_major ? COL_GRID_MAJOR : COL_GRID_MINOR);
            BSP_LCD_DrawVLine(gx, MAG_TOP + 1U, MAG_H - 1U);
            BSP_LCD_DrawVLine(gx, PHA_TOP + 1U, PHA_H - 1U);
        }
    }

    /* Magnitude horizontal grid lines: +20 (border), 0, -20, -40, -60 (border) */
    static const uint16_t k_mag_y[3] = {
        MAG_TOP + 40U,  /* 0 dB */
        MAG_TOP + 80U,  /* -20 dB */
        MAG_TOP + 120U  /* -40 dB */
    };
    for (uint32_t i = 0U; i < 3U; i++) {
        BSP_LCD_SetTextColor((i == 0U) ? COL_GRID_ZERO : COL_GRID_MAJOR);
        BSP_LCD_DrawHLine(sx0, k_mag_y[i], sw);
    }

    /* Phase horizontal grid lines: +90, 0, -90 */
    static const uint16_t k_pha_y[3] = {
        PHA_TOP + 36U,  /* +90 deg */
        PHA_TOP + 72U,  /* 0 deg */
        PHA_TOP + 108U  /* -90 deg */
    };
    for (uint32_t i = 0U; i < 3U; i++) {
        BSP_LCD_SetTextColor((i == 1U) ? COL_GRID_ZERO : COL_GRID_MAJOR);
        BSP_LCD_DrawHLine(sx0, k_pha_y[i], sw);
    }
}

static void draw_trace_slice(const bode_engine_t *eng,
                             uint16_t k_start,
                             uint16_t k_end,
                             uint16_t sx0,
                             uint16_t sx1)
{
    if (sx0 <= PLOT_X) {
        sx0 = PLOT_X + 1U;
    }
    if (sx1 >= PLOT_X2) {
        sx1 = PLOT_X2 - 1U;
    }
    if (k_end >= BODE_NUM_POINTS) {
        k_end = BODE_NUM_POINTS - 1U;
    }

    /* Connecting line segments */
    for (uint16_t k = k_start; k < k_end; k++) {
        const bode_point_t *a = &eng->points[k];
        const bode_point_t *b = &eng->points[k + 1U];
        if ((a->flags & BODE_FLAG_VALID) == 0U || (b->flags & BODE_FLAG_VALID) == 0U) {
            continue;
        }
        draw_clipped_line((int32_t)k_pt_x[k], (int32_t)mag_to_y(a->mag_db),
                          (int32_t)k_pt_x[k + 1U], (int32_t)mag_to_y(b->mag_db),
                          sx0, sx1, MAG_TOP + 1U, MAG_BOT - 1U, COL_CYAN);

        /* Skip phase wraparound jump across +/-180 deg */
        if (fabsf(b->phase_deg - a->phase_deg) <= 180.0f) {
            draw_clipped_line((int32_t)k_pt_x[k], (int32_t)pha_to_y(a->phase_deg),
                              (int32_t)k_pt_x[k + 1U], (int32_t)pha_to_y(b->phase_deg),
                              sx0, sx1, PHA_TOP + 1U, PHA_BOT - 1U, COL_AMBER);
        }
    }

    /* Point markers (highlight active completed point briefly with brighter 2 px radius) */
    for (uint16_t k = k_start; k <= k_end; k++) {
        const bode_point_t *p = &eng->points[k];
        if ((p->flags & BODE_FLAG_VALID) == 0U) {
            continue;
        }
        uint8_t is_head = (eng->running && ((k + 1U) == eng->cur_idx)) ? 1U : 0U;
        uint16_t rad = is_head ? 2U : 1U;
        uint32_t mc = ((p->flags & BODE_FLAG_CLIP) != 0U) ? COL_RED : (is_head ? COL_WHITE : COL_CYAN);
        uint32_t pc = ((p->flags & BODE_FLAG_CLIP) != 0U) ? COL_RED : (is_head ? COL_WHITE : COL_AMBER);

        draw_clipped_dot(k_pt_x[k], mag_to_y(p->mag_db),
                         sx0, sx1, MAG_TOP + 1U, MAG_BOT - 1U, rad, mc);
        draw_clipped_dot(k_pt_x[k], pha_to_y(p->phase_deg),
                         sx0, sx1, PHA_TOP + 1U, PHA_BOT - 1U, rad, pc);
    }
}

static void draw_header_badges(const bode_engine_t *eng)
{
    char text[48];

    /* Topbar left stays static; redraw dynamic pill badges at x = 270..788 */
    BSP_LCD_SetFont(&Font16);

    /* State pill: LIVE / CAL! / HOLD */
    uint32_t state_col = COL_AMBER;
    const char *state_str = "HOLD";
    if (eng->cal_mode) {
        state_col = COL_CYAN;
        state_str = "CAL!";
    } else if (eng->running) {
        state_col = COL_GREEN;
        state_str = eng->continuous ? "LIVE" : "ONCE";
    }
    BSP_LCD_SetTextColor(state_col);
    BSP_LCD_FillRect(272U, 7U, 88U, 28U);
    BSP_LCD_SetTextColor((eng->cal_mode || !eng->running) ? COL_BG : COL_WHITE);
    BSP_LCD_SetBackColor(state_col);
    BSP_LCD_DisplayStringAt(294U, 13U, (uint8_t *)state_str, LEFT_MODE); /* 4*11=44 px -> (88-44)/2=22 */

    /* Calibration pill: x = 368 .. 476 (108 px) */
    uint32_t cal_col = COL_BORDER;
    const char *cal_str = "CAL:OFF";
    if (eng->cal_failed) {
        cal_col = COL_RED;
        cal_str = "CAL:ERR";
    } else if (eng->cal_valid) {
        cal_col = COL_GREEN;
        cal_str = "CAL: ON";
    }
    BSP_LCD_SetTextColor(cal_col);
    BSP_LCD_FillRect(368U, 7U, 106U, 28U);
    BSP_LCD_SetTextColor(COL_WHITE);
    BSP_LCD_SetBackColor(cal_col);
    BSP_LCD_DisplayStringAt(382U, 13U, (uint8_t *)cal_str, LEFT_MODE); /* 7*11=77 px -> +14 px */

    /* Drive + Active point readout: x = 484 .. 792 */
    BSP_LCD_SetTextColor(COL_TOPBAR);
    BSP_LCD_FillRect(482U, 6U, 310U, 30U);

    char fstr[16];
    uint16_t show_idx = eng->cur_idx;
    if (show_idx >= BODE_NUM_POINTS) {
        show_idx = BODE_NUM_POINTS - 1U;
    }
    fmt_freq_short(fstr, sizeof(fstr), eng->points[show_idx].freq_hz);
    snprintf(text, sizeof(text), "DRV:%2u%%  PT:%2u/%u %-6s",
             (unsigned)eng->drive_pct,
             (unsigned)(show_idx + 1U),
             (unsigned)BODE_NUM_POINTS,
             fstr);
    BSP_LCD_SetTextColor(COL_TEXT);
    BSP_LCD_SetBackColor(COL_TOPBAR);
    BSP_LCD_DisplayStringAt(486U, 13U, (uint8_t *)text, LEFT_MODE);
}

static void draw_footer_summary(const bode_engine_t *eng)
{
    char pk_mag[16];
    char pk_freq[16];
    char fc_str[16];
    char ref_str[16];
    char line1[112];

    BSP_LCD_SetTextColor(COL_CARD);
    BSP_LCD_FillRect(FOOT_X + 2U, FOOT_Y + 2U, FOOT_W - 4U, 32U);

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

    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetTextColor(COL_GOLD);
    BSP_LCD_SetBackColor(COL_CARD);
    BSP_LCD_DisplayStringAt(FOOT_X + 12U, FOOT_Y + 10U, (uint8_t *)line1, LEFT_MODE);

    /* Warning / status badge on right end of footer */
    BSP_LCD_SetTextColor(COL_CARD);
    BSP_LCD_FillRect(688U, FOOT_Y + 6U, 94U, 24U);
    BSP_LCD_SetFont(&Font12);
    if (s->any_clip) {
        BSP_LCD_SetTextColor(COL_RED);
        BSP_LCD_FillRect(692U, FOOT_Y + 7U, 88U, 20U);
        BSP_LCD_SetTextColor(COL_WHITE);
        BSP_LCD_SetBackColor(COL_RED);
        BSP_LCD_DisplayStringAt(708U, FOOT_Y + 11U, (uint8_t *)"ADC CLIP!", LEFT_MODE);
    } else if (s->any_ref_low) {
        BSP_LCD_SetTextColor(COL_AMBER);
        BSP_LCD_FillRect(692U, FOOT_Y + 7U, 88U, 20U);
        BSP_LCD_SetTextColor(COL_BG);
        BSP_LCD_SetBackColor(COL_AMBER);
        BSP_LCD_DisplayStringAt(706U, FOOT_Y + 11U, (uint8_t *)"REF LOW!", LEFT_MODE);
    }
}

static void draw_static_chrome(const bode_engine_t *eng)
{
    BSP_LCD_Clear(COL_BG);

    /* Top header bar */
    BSP_LCD_SetTextColor(COL_TOPBAR);
    BSP_LCD_FillRect(0U, 0U, UI_WIDTH, 41U);
    BSP_LCD_SetTextColor(COL_BORDER);
    BSP_LCD_DrawHLine(0U, 41U, UI_WIDTH);

    BSP_LCD_SetFont(&Font20);
    BSP_LCD_SetTextColor(COL_TEXT);
    BSP_LCD_SetBackColor(COL_TOPBAR);
    BSP_LCD_DisplayStringAt(14U, 11U, (uint8_t *)"CH01 BODE PLOTTER", LEFT_MODE);

    /* Section legends above Magnitude and Phase plots */
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetBackColor(COL_BG);
    BSP_LCD_SetTextColor(COL_CYAN);
    BSP_LCD_FillRect(66U, 48U, 10U, 6U);
    BSP_LCD_DisplayStringAt(82U, 45U, (uint8_t *)"MAGNITUDE (+20 to -60 dB, 48 kHz Lock-In)", LEFT_MODE);

    BSP_LCD_SetTextColor(COL_AMBER);
    BSP_LCD_FillRect(66U, 228U, 10U, 6U);
    BSP_LCD_DisplayStringAt(82U, 225U, (uint8_t *)"PHASE (+180 to -180 deg, H = R_DUT / L_REF)", LEFT_MODE);

    /* Left Y-axis labels for Magnitude */
    static const struct {
        uint16_t    y;
        const char *txt;
    } k_mag_labels[] = {
        { MAG_TOP,          " +20" },
        { MAG_TOP + 40U,    "   0" },
        { MAG_TOP + 80U,    " -20" },
        { MAG_TOP + 120U,   " -40" },
        { MAG_BOT,          " -60" }
    };
    BSP_LCD_SetTextColor(COL_MUTED);
    for (uint32_t i = 0U; i < (sizeof(k_mag_labels) / sizeof(k_mag_labels[0])); i++) {
        BSP_LCD_DisplayStringAt(26U, k_mag_labels[i].y - 6U,
                                (uint8_t *)k_mag_labels[i].txt, LEFT_MODE);
    }
    BSP_LCD_DisplayStringAt(10U, MAG_TOP + 74U, (uint8_t *)"dB", LEFT_MODE);

    /* Left Y-axis labels for Phase */
    static const struct {
        uint16_t    y;
        const char *txt;
    } k_pha_labels[] = {
        { PHA_TOP,          "+180" },
        { PHA_TOP + 36U,    " +90" },
        { PHA_TOP + 72U,    "   0" },
        { PHA_TOP + 108U,   " -90" },
        { PHA_BOT,          "-180" }
    };
    for (uint32_t i = 0U; i < (sizeof(k_pha_labels) / sizeof(k_pha_labels[0])); i++) {
        BSP_LCD_DisplayStringAt(26U, k_pha_labels[i].y - 6U,
                                (uint8_t *)k_pha_labels[i].txt, LEFT_MODE);
    }
    BSP_LCD_DisplayStringAt(6U, PHA_TOP + 66U, (uint8_t *)"deg", LEFT_MODE);

    /* Grid and outer borders */
    draw_plot_grid_slice(PLOT_X + 1U, PLOT_X2 - 1U);
    BSP_LCD_SetTextColor(COL_BORDER);
    BSP_LCD_DrawRect(PLOT_X, MAG_TOP, PLOT_W, MAG_H);
    BSP_LCD_DrawRect(PLOT_X, PHA_TOP, PLOT_W, PHA_H);

    /* Bottom X-axis log frequency labels */
    BSP_LCD_SetTextColor(COL_MUTED);
    BSP_LCD_SetBackColor(COL_BG);
    for (uint32_t g = 0U; g < (sizeof(k_xgrid) / sizeof(k_xgrid[0])); g++) {
        if (k_xgrid[g].label != NULL) {
            size_t len = strlen(k_xgrid[g].label);
            int32_t lx = (int32_t)k_xgrid_px[g] - ((int32_t)len * 7) / 2;
            if (lx < 2) {
                lx = 2;
            }
            if (lx > (int32_t)(UI_WIDTH - (uint16_t)(len * 7U) - 4U)) {
                lx = (int32_t)(UI_WIDTH - (uint16_t)(len * 7U) - 4U);
            }
            BSP_LCD_DisplayStringAt((uint16_t)lx, PHA_BOT + 6U,
                                    (uint8_t *)k_xgrid[g].label, LEFT_MODE);
        }
    }

    /* Footer card frame + static wiring hint line */
    BSP_LCD_SetTextColor(COL_CARD);
    BSP_LCD_FillRect(FOOT_X, FOOT_Y, FOOT_W, FOOT_H);
    BSP_LCD_SetTextColor(COL_BORDER);
    BSP_LCD_DrawRect(FOOT_X, FOOT_Y, FOOT_W, FOOT_H);

    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetTextColor(COL_MUTED);
    BSP_LCD_SetBackColor(COL_CARD);
    BSP_LCD_DisplayStringAt(FOOT_X + 12U, FOOT_Y + 42U,
                            (uint8_t *)"WIRE: CN13(OUT)->Ref(L)&DUT->CN14(L=Ref,R=DUT) | BTN:Pause/Cal | UART:s/c/k/d/+/-",
                            LEFT_MODE);

    draw_header_badges(eng);
    draw_footer_summary(eng);
}

void bode_ui_init(const bode_engine_t *eng)
{
    for (uint16_t k = 0U; k < BODE_NUM_POINTS; k++) {
        k_pt_x[k] = freq_to_x(eng->points[k].freq_hz);
    }
    for (uint32_t g = 0U; g < (sizeof(k_xgrid) / sizeof(k_xgrid[0])); g++) {
        k_xgrid_px[g] = freq_to_x(k_xgrid[g].freq_hz);
    }

    BSP_LCD_Init();
    BSP_LCD_LayerDefaultInit(LTDC_ACTIVE_LAYER_BACKGROUND, LCD_FB_START_ADDRESS);
    BSP_LCD_SelectLayer(LTDC_ACTIVE_LAYER_BACKGROUND);
    BSP_LCD_DisplayOn();

    draw_static_chrome(eng);
    draw_trace_slice(eng, 0U, BODE_NUM_POINTS - 1U, PLOT_X + 1U, PLOT_X2 - 1U);
}

void bode_ui_redraw_all(const bode_engine_t *eng)
{
    draw_static_chrome(eng);
    draw_trace_slice(eng, 0U, BODE_NUM_POINTS - 1U, PLOT_X + 1U, PLOT_X2 - 1U);
}

void bode_ui_update(bode_engine_t *eng)
{
    int32_t first_dirty = -1;
    int32_t last_dirty = -1;

    for (uint16_t k = 0U; k < BODE_NUM_POINTS; k++) {
        if (eng->point_dirty[k]) {
            if (first_dirty < 0) {
                first_dirty = (int32_t)k;
            }
            last_dirty = (int32_t)k;
            eng->point_dirty[k] = 0U;
        }
    }

    if (first_dirty >= 0) {
        uint16_t f_idx = (uint16_t)first_dirty;
        uint16_t l_idx = (uint16_t)last_dirty;
        uint16_t sx0 = (f_idx > 0U) ? (uint16_t)(k_pt_x[f_idx - 1U] - 2U) : (PLOT_X + 1U);
        uint16_t sx1 = (l_idx + 1U < BODE_NUM_POINTS)
                           ? (uint16_t)(k_pt_x[l_idx + 1U] + 2U)
                           : (PLOT_X2 - 1U);
        if (sx0 <= PLOT_X) {
            sx0 = PLOT_X + 1U;
        }
        if (sx1 >= PLOT_X2) {
            sx1 = PLOT_X2 - 1U;
        }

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
