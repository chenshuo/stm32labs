#ifndef DSP_COMMON_FB_DRAW_H
#define DSP_COMMON_FB_DRAW_H

/*
 * Portable 800x480 ARGB8888 direct-framebuffer drawing primitives + ST sFONT
 * bitmap text renderer. Shared between STM32F769I-DISCO (LCD_FB_START_ADDRESS)
 * and native Linux/macOS host screenshot simulators (-DHOST_SIM).
 */

#include "fonts.h"

#include <stdint.h>

#define FB_UI_W             800U
#define FB_UI_H             480U

typedef enum {
    FB_THEME_DARK = 0,
    FB_THEME_LIGHT
} fb_theme_t;

static inline void fb_pixel(uint32_t *fb, int32_t x, int32_t y, uint32_t col)
{
    if (x >= 0 && x < (int32_t)FB_UI_W && y >= 0 && y < (int32_t)FB_UI_H) {
        fb[(uint32_t)y * FB_UI_W + (uint32_t)x] = col;
    }
}

static inline void fb_fill_rect(uint32_t *fb, uint16_t x, uint16_t y,
                                uint16_t w, uint16_t h, uint32_t col)
{
    if (x >= FB_UI_W || y >= FB_UI_H || w == 0U || h == 0U) return;
    if ((uint32_t)x + w > FB_UI_W) w = (uint16_t)(FB_UI_W - x);
    if ((uint32_t)y + h > FB_UI_H) h = (uint16_t)(FB_UI_H - y);

    for (uint16_t row = 0; row < h; row++) {
        uint32_t *p = &fb[(uint32_t)(y + row) * FB_UI_W + x];
        for (uint16_t dx = 0; dx < w; dx++) {
            p[dx] = col;
        }
    }
}

static inline void fb_clear(uint32_t *fb, uint32_t col)
{
    fb_fill_rect(fb, 0U, 0U, FB_UI_W, FB_UI_H, col);
}

static inline void fb_hline(uint32_t *fb, uint16_t x, uint16_t y,
                            uint16_t w, uint32_t col)
{
    fb_fill_rect(fb, x, y, w, 1U, col);
}

static inline void fb_vline(uint32_t *fb, uint16_t x, uint16_t y,
                            uint16_t h, uint32_t col)
{
    fb_fill_rect(fb, x, y, 1U, h, col);
}

static inline void fb_draw_rect(uint32_t *fb, uint16_t x, uint16_t y,
                                uint16_t w, uint16_t h, uint32_t col)
{
    if (w == 0U || h == 0U) return;
    fb_hline(fb, x, y, w, col);
    fb_hline(fb, x, (uint16_t)(y + h - 1U), w, col);
    fb_vline(fb, x, y, h, col);
    fb_vline(fb, (uint16_t)(x + w - 1U), y, h, col);
}

static inline void fb_draw_line(uint32_t *fb, int32_t x0, int32_t y0,
                                int32_t x1, int32_t y1, uint32_t col)
{
    int32_t dx = (x1 >= x0) ? (x1 - x0) : (x0 - x1);
    int32_t sx = (x0 < x1) ? 1 : -1;
    int32_t dy = -((y1 >= y0) ? (y1 - y0) : (y0 - y1));
    int32_t sy = (y0 < y1) ? 1 : -1;
    int32_t err = dx + dy;

    for (;;) {
        fb_pixel(fb, x0, y0, col);
        if (x0 == x1 && y0 == y1) break;
        int32_t e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

static inline void fb_fill_circle(uint32_t *fb, int32_t cx, int32_t cy,
                                  int32_t r, uint32_t col)
{
    int32_t r2 = r * r;
    for (int32_t dy = -r; dy <= r; dy++) {
        for (int32_t dx = -r; dx <= r; dx++) {
            if (dx * dx + dy * dy <= r2) {
                fb_pixel(fb, cx + dx, cy + dy, col);
            }
        }
    }
}

/* Exact ST sFONT bitmap renderer (pixel-identical on STM32 LCD and Linux host) */
static inline void fb_draw_char(uint32_t *fb, uint16_t x, uint16_t y, char ch,
                                const sFONT *font, uint32_t fg, uint32_t bg)
{
    if (ch < 32 || ch > 126) ch = ' ';
    uint16_t w = font->Width;
    uint16_t h = font->Height;
    uint16_t bpr = (uint16_t)((w + 7U) / 8U);
    uint16_t offset = (uint16_t)(8U * bpr - w);
    const uint8_t *glyph = &font->table[(uint32_t)(ch - ' ') * h * bpr];

    for (uint16_t row = 0; row < h; row++) {
        if ((uint32_t)y + row >= FB_UI_H) break;
        const uint8_t *p = &glyph[(uint32_t)row * bpr];
        uint32_t bits = 0U;
        for (uint16_t b = 0; b < bpr; b++) {
            bits = (bits << 8) | p[b];
        }
        uint32_t *dst = &fb[(uint32_t)(y + row) * FB_UI_W + x];
        uint32_t mask = 1U << (w + offset - 1U);
        for (uint16_t col = 0; col < w; col++) {
            if ((uint32_t)x + col >= FB_UI_W) break;
            dst[col] = (bits & mask) ? fg : bg;
            mask >>= 1;
        }
    }
}

static inline void fb_draw_text(uint32_t *fb, uint16_t x, uint16_t y, const char *s,
                                const sFONT *font, uint32_t fg, uint32_t bg)
{
    while (*s != '\0' && (uint32_t)x + font->Width <= FB_UI_W) {
        fb_draw_char(fb, x, y, *s++, font, fg, bg);
        x = (uint16_t)(x + font->Width);
    }
}

#endif /* DSP_COMMON_FB_DRAW_H */
