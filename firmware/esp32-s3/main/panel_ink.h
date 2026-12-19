// Screen primitives. All work is clipped to the active DMA strip.
#pragma once
#include "panel_art.h"
_Static_assert(sizeof(ui_cover) == 206 * WIDTH / 2 && sizeof(ui_voice) == 116 * WIDTH / 2,
               "Regenerate art for this display");

static void poster(int y, int height, const uint8_t *src)
{
    int top = MAX(strip_y, y), end = MIN(strip_y + STRIP, y + height);
    if (top >= end) return;
    uint16_t lut[16];
    for (int i = 0; i < 16; ++i) lut[i] = __builtin_bswap16(ui_palette[i]);
    src += (top - y) * (WIDTH / 2);
    uint16_t *out = pixels + (top - strip_y) * WIDTH;
    for (int i = 0; i < (end - top) * (WIDTH / 2); ++i) {
        uint8_t pair = *src++;
        *out++ = lut[pair >> 4];
        *out++ = lut[pair & 15];
    }
}

// Sloping sides stay inside the rectangular touch target.
static void paper(int x, int y, int w, int h, int tilt_px, uint16_t color)
{
    int last = MIN(y + h, strip_y + STRIP);
    for (int row = MAX(strip_y, y); row < last; ++row) {
        int shift = tilt_px * (y + h - row - 1) / (h - 1);
        rect(x + shift, row, w - tilt_px, 1, color);
    }
}

static int text_width(const char *s)
{
    int width = 0;
    for (const unsigned char *p = (const unsigned char *)s; *p; ++p) {
        if (*p < 0x80) width += 12;
        else if ((*p & 0xf0) == 0xe0) width += 17;
    }
    return width;
}

static void key(int x, int y, int w, int h, const char *text, uint16_t fill, uint16_t ink)
{
    if (y >= strip_y + STRIP || y + h <= strip_y) return;
    paper(x, y, w, h, h > 35 ? 7 : 4, fill);
    chinese(x + (w - text_width(text)) / 2, y + (h - 16) / 2, ink, text);
}

static void slashes(int x, int y, int count, int h, uint16_t color)
{
    for (int i = 0; i < count; ++i) paper(x + i * 9, y, 5 + h / 2, h, h / 2, color);
}

static void header(const char *back, const char *title, const char *state, uint16_t state_color)
{
    if (strip_y >= VIEW_TOP) return;
    rect(0, 0, WIDTH, VIEW_TOP, RED);
    paper(-15, 4, 105, 35, 12, INK);
    for (int d = -7; d <= 7; ++d) rect(20 + abs(d), 20 + d, 4, 2, WHITE);
    chinese(39, 13, WHITE, back);
    chinese(102, 13, WHITE, title);
    int state_x = text_width(state) > 88 ? 185 : 204;
    paper(state_x, 0, WIDTH + 18 - state_x, 42, 18, INK);
    chinese(307 - text_width(state), 13, state_color, state);
    rect(0, 43, WIDTH, 4, INK);
    paper(76, 42, state_x - 76, 3, 10, WHITE);
}

static void stop_key(int x, int y, int w, int h, bool active)
{
    paper(x, y, w, h, 5, active ? WHITE : BUTTON);
    paper(x + 2, y + 2, w - 4, h - 4, 5, active ? RED : BUTTON);
    int mid = x + w / 2;
    rect(mid - 28, y + h / 2 - 6, 12, 12, active ? WHITE : MUTED);
    chinese(mid - 8, y + (h - 16) / 2, active ? WHITE : MUTED, "停止");
}

// Only the masthead animates. Controls and status text remain available at all times.
static int64_t turn_started;
static int turn_step;
static void turn_overlay(void)
{
    if (!turn_step || strip_y >= 43) return;
    bool back = page == PAGE_HOME;
    int edge = back ? 282 - turn_step * 45 : turn_step * 24 + 8;
    for (int y = strip_y; y < MIN(43, strip_y + STRIP); ++y) {
        int x = edge + (42 - y) / 2;
        int left = back ? 0 : 90, right = back ? 266 : 185;
        int a = MAX(x, left), b = MIN(x + 57, right);
        if (b <= a) continue;
        rect(a, y, b - a, 1, INK);
        int stripe = x + (back ? 7 : 41);
        a = MAX(stripe, left);
        b = MIN(stripe + 9, right);
        if (b > a) rect(a, y, b - a, 1, WHITE);
    }
}
