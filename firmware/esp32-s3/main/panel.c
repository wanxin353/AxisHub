#include "arm_ai.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "arm_bus.h"
#include "arm_kinematics.h"
#include "sys/param.h"
enum { WIDTH = 320, HEIGHT = 480, STRIP = 24 };
enum { INK = 0x0841, WHITE = 0xffde, RED = 0xe886, AMBER = 0xfe88,
       BUTTON = 0x31a7, DARK = 0x31a7, MUTED = 0xbdd7, GRID = 0xded9 };

static const char *TAG = "axishub";
static uint16_t *pixels;
static int strip_y;
static esp_lcd_panel_io_handle_t lcd;
static SemaphoreHandle_t lcd_done;
static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t touch;
static const uint8_t font[][7] = {
    {14,17,17,31,17,17,17},{30,17,17,30,17,17,30},{14,17,16,16,16,17,14},
    {30,17,17,17,17,17,30},{31,16,16,30,16,16,31},{31,16,16,30,16,16,16},
    {14,17,16,23,17,17,15},{17,17,17,31,17,17,17},{14,4,4,4,4,4,14},
    {7,2,2,2,18,18,12},{17,18,20,24,20,18,17},{16,16,16,16,16,16,31},
    {17,27,21,21,17,17,17},{17,25,21,19,17,17,17},{14,17,17,17,17,17,14},
    {30,17,17,30,16,16,16},{14,17,17,17,21,18,13},{30,17,17,30,20,18,17},
    {15,16,16,14,1,1,30},{31,4,4,4,4,4,4},{17,17,17,17,17,17,14},
    {17,17,17,17,17,10,4},{17,17,17,21,21,27,17},{17,17,10,4,10,17,17},
    {17,17,10,4,4,4,4},{31,1,2,4,8,16,31},
    {14,17,19,21,25,17,14},{4,12,4,4,4,4,14},{14,17,1,2,4,8,31},
    {30,1,1,14,1,1,30},{2,6,10,18,31,2,2},{31,16,16,30,1,1,30},
    {14,16,16,30,17,17,14},{31,1,2,4,8,8,8},{14,17,17,14,17,17,14},
    {14,17,17,15,1,1,14},
};

static bool lcd_complete(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *event, void *ctx)
{
    BaseType_t wake = pdFALSE;
    xSemaphoreGiveFromISR(lcd_done, &wake);
    return wake == pdTRUE;
}

static void lcd_init(void)
{
    gpio_reset_pin(45);
    gpio_set_direction(45, GPIO_MODE_OUTPUT);
    gpio_set_level(45, 0);
    spi_bus_config_t spi = {
        .sclk_io_num = 12, .mosi_io_num = 11, .miso_io_num = -1,
        .quadwp_io_num = -1, .quadhd_io_num = -1,
        .max_transfer_sz = WIDTH * STRIP * sizeof(*pixels),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &spi, SPI_DMA_CH_AUTO));
    lcd_done = xSemaphoreCreateBinary();
    pixels = heap_caps_malloc(WIDTH * STRIP * sizeof(*pixels), MALLOC_CAP_DMA);
    assert(lcd_done && pixels);
    esp_lcd_panel_io_spi_config_t io = {
        .cs_gpio_num = 10, .dc_gpio_num = 46, .spi_mode = 0,
        .pclk_hz = 40 * 1000 * 1000, .trans_queue_depth = 1,
        .lcd_cmd_bits = 8, .lcd_param_bits = 8, .on_color_trans_done = lcd_complete,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI2_HOST, &io, &lcd));

    // Panel tuning follows LCDWIKI's ES3C40P ST7796 initialization.
    static const struct { uint8_t cmd, len, data[14]; } init[] = {
        {0xf0,1,{0xc3}}, {0xf0,1,{0x96}}, {0x36,1,{0x48}}, {0x3a,1,{0x05}},
        {0xb0,1,{0x80}}, {0xb6,2,{0,2}}, {0xb5,4,{2,3,0,4}}, {0xb1,2,{0x80,0x10}},
        {0xb4,1,{0}}, {0xb7,1,{0xc6}}, {0xc5,1,{0x1c}}, {0xe4,1,{0x31}},
        {0xe8,8,{0x40,0x8a,0,0,0x29,0x19,0xa5,0x33}}, {0xc2,1,{0xa7}},
        {0xe0,14,{0xf0,9,0x13,0x12,0x12,0x2b,0x3c,0x44,0x4b,0x1b,0x18,0x17,0x1d,0x21}},
        {0xe1,14,{0xf0,9,0x13,0x0c,0x0d,0x27,0x3b,0x44,0x4d,0x0b,0x17,0x17,0x1d,0x21}},
        {0x21,0,{0}}, {0xf0,1,{0x3c}}, {0xf0,1,{0x69}}, {0x13,0,{0}}, {0x11,0,{0}},
    };
    for (size_t i = 0; i < sizeof(init) / sizeof(init[0]); ++i) {
        ESP_ERROR_CHECK(esp_lcd_panel_io_tx_param(lcd, init[i].cmd, init[i].data, init[i].len));
    }
    vTaskDelay(pdMS_TO_TICKS(130));
    ESP_ERROR_CHECK(esp_lcd_panel_io_tx_param(lcd, 0x29, NULL, 0));
}

static void rect(int x, int y, int w, int h, uint16_t color)
{
    int left = x < 0 ? 0 : x;
    int right = x + w > WIDTH ? WIDTH : x + w;
    int top = y < strip_y ? strip_y : y;
    int end = y + h > strip_y + STRIP ? strip_y + STRIP : y + h;
    uint16_t wire_color = __builtin_bswap16(color);
    for (int row = top; row < end; ++row) {
        for (int col = left; col < right; ++col) {
            pixels[(row - strip_y) * WIDTH + col] = wire_color;
        }
    }
}

static void label(int x, int y, int scale, uint16_t color, const char *str)
{
    if (y >= strip_y + STRIP || y + 7 * scale <= strip_y) return;
    for (; *str; ++str, x += 6 * scale) {
        int glyph = -1;
        if (*str >= 'A' && *str <= 'Z') glyph = *str - 'A';
        if (*str >= '0' && *str <= '9') glyph = *str - '0' + 26;
        if (*str == '.' || *str == '-' || *str == '+' || *str == '/') {
            if (*str == '.') rect(x + 2 * scale, y + 6 * scale, scale, scale, color);
            if (*str == '-' || *str == '+') rect(x, y + 3 * scale, 5 * scale, scale, color);
            if (*str == '+') rect(x + 2 * scale, y + scale, scale, 5 * scale, color);
            if (*str == '/') for (int i = 0; i < 5; ++i) rect(x + i*scale, y + (5-i)*scale, scale, scale, color);
        }
        if (glyph < 0) continue;
        for (int row = 0; row < 7; ++row) {
            for (int col = 0; col < 5; ++col) {
                if (font[glyph][row] & (16 >> col)) {
                    rect(x + col * scale, y + row * scale, scale, scale, color);
                }
            }
        }
    }
}



static void peripherals_init(void)
{
    gpio_reset_pin(18);
    gpio_set_direction(18, GPIO_MODE_OUTPUT);
    gpio_set_level(18, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(18, 1);
    vTaskDelay(pdMS_TO_TICKS(200));

    i2c_master_bus_config_t i2c = {
        .i2c_port = I2C_NUM_0, .sda_io_num = 16, .scl_io_num = 15,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c, &bus));
    i2c_device_config_t ft = {.device_address = 0x38, .scl_speed_hz = 400000};
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &ft, &touch));
    esp_err_t result = i2c_master_probe(bus, 0x38, 50);
    ESP_LOGI(TAG, "Touch FT6336U: %s", esp_err_to_name(result));
}

static bool read_touch(int *x, int *y)
{
    uint8_t reg = 0x02, data[5];
    if (i2c_master_transmit_receive(touch, &reg, 1, data, sizeof(data), 20) != ESP_OK ||
        (data[0] & 15) == 0 || (data[1] >> 6) == 1) return false;
    *x = ((data[1] & 15) << 8) | data[2];
    *y = ((data[3] & 15) << 8) | data[4];
    return *x < WIDTH && *y < HEIGHT;
}


typedef float vec3[3];
typedef struct { const vec3 *vertices; const uint16_t (*faces)[3]; int count, faces_count, offset; } mesh_t;
typedef struct { int16_t x, y, z; } point_t;
#include "model_data.h"
#include "zh_font.h"

enum { VIEW_TOP = 47, VIEW_END = 274 };
static point_t projected[MODEL_VERTICES];
static uint16_t *view_pixels;
static int16_t *depth;
#define HOME_YAW (-0.65f)
#define HOME_TILT 0.38f
static float angles[AXES], yaw = HOME_YAW, tilt = HOME_TILT, target;
static float cy, sy, ct, st;
static int selected;
enum { PROFILE_TOP = 234 };
typedef enum { PAGE_HOME, PAGE_DIRECT, PAGE_AI, PAGE_CONFIG, PAGE_KINEMATICS } page_t;
static page_t page = PAGE_HOME;
static bool live, target_dirty, choose_target_hint;
enum { BACK_RIGHT = 88, BACK_BOTTOM = 42, MENU_LEFT = 16, MENU_RIGHT = 304,
       DIRECT_TOP = 199, AI_TOP = 280, CONFIG_TOP = 361, MODE_HEIGHT = 70 };
static arm_snapshot_t snapshot;
static arm_config_t draft;
static int config_axis;
static bool config_loaded;
static bool save_failed;
static const char *config_notice;
typedef enum { DRAG_NONE, DRAG_SPEED, DRAG_ACCEL } config_drag_t;
static config_drag_t config_drag;
enum {
    TAB_TOP = 54, TAB_HEIGHT = 40, VEL_TOP = 106, ACC_TOP = 210,
    SLIDER_LEFT = 84, SLIDER_RIGHT = 236, QUICK_TOP = 354, SAVE_TOP = 414, BUTTON_H = 46,
};

static point_t project(const vec3 p)
{
    float x = cy * (p[0] - 0.02f) - sy * (p[1] - 0.13f);
    float y = sy * (p[0] - 0.02f) + cy * (p[1] - 0.13f);
    float z = p[2] - 0.17f;
    return (point_t){179 + lroundf(x * 325), 141 + lroundf((st * y - ct * z) * 325),
                     lroundf((ct * y + st * z) * 8192)};
}

static int cross(point_t a, point_t b, point_t p)
{
    return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
}

static void prepare_view(void)
{
    cy = cosf(yaw);
    sy = sinf(yaw);
    ct = cosf(tilt);
    st = sinf(tilt);
    arm_transform_t frames[AXES + 1];
    arm_fk_chain(angles, frames);
    for (int link = 0; link <= AXES; ++link) {
        const arm_transform_t *pose = &frames[link];
        const mesh_t *mesh = &meshes[link];
        for (int v = 0; v < mesh->count; ++v) {
            vec3 p;
            for (int r = 0; r < 3; ++r) {
                p[r] = pose->xyz[r];
                for (int k = 0; k < 3; ++k) p[r] += pose->rotation[r][k] * mesh->vertices[v][k];
            }
            projected[mesh->offset + v] = project(p);
        }
    }
}
static void plot(int x, int y, uint16_t color)
{
    if ((unsigned)x < WIDTH && y >= VIEW_TOP && y < VIEW_END) {
        view_pixels[(y - VIEW_TOP) * WIDTH + x] = __builtin_bswap16(color);
    }
}

static void line(point_t a, point_t b, uint16_t color)
{
    int dx = abs(b.x-a.x), dy = -abs(b.y-a.y), err = dx + dy;
    int sx = a.x < b.x ? 1 : -1, sy_line = a.y < b.y ? 1 : -1;
    for (;;) {
        plot(a.x, a.y, color);
        if (a.x == b.x && a.y == b.y) break;
        int twice = 2 * err;
        if (twice >= dy) { err += dy; a.x += sx; }
        if (twice <= dx) { err += dx; a.y += sy_line; }
    }
}

static void render_view(void)
{
    for (int i = 0; i < WIDTH * (VIEW_END - VIEW_TOP); ++i) {
        view_pixels[i] = __builtin_bswap16(WHITE);
        depth[i] = INT16_MIN;
    }
    // Print texture goes behind the depth-tested mesh, never across the arm.
    for (int y = VIEW_TOP; y < 234; ++y) {
        int dy = y - VIEW_TOP;
        int edge = WIDTH - 84 + dy * 3 / 4;
        for (int x = edge; x < WIDTH; ++x) {
            bool dot = (dy % 6 < 2) && ((x + dy / 3) % 6 < 2);
            plot(x, y, dot ? INK : RED);
        }
        int left = (dy - 83) * 3 / 4;
        for (int x = 0; x < left; ++x) {
            bool dot = (dy % 5 < 2) && ((x + dy / 2) % 5 < 2);
            if (dot) plot(x, y, DARK);
        }
    }
    for (int i = 0; i < 4; ++i) {
        line((point_t){220+i,47,0}, (point_t){319,110+i,0}, INK);
        line((point_t){0,175+i,0}, (point_t){92+i,233,0}, RED);
    }

    for (int grid = -4; grid <= 4; ++grid) {
        float p = grid * .065f;
        line(project((vec3){p,-.26f,-.12f}), project((vec3){p,.26f,-.12f}), GRID);
        line(project((vec3){-.26f,p,-.12f}), project((vec3){.26f,p,-.12f}), GRID);
    }

    for (int link = 0; link <= AXES; ++link) {
        const mesh_t *mesh = &meshes[link];
        const point_t *vertices = projected + mesh->offset;
        for (int i = 0; i < mesh->faces_count; ++i) {
            const uint16_t *face = mesh->faces[i];
            point_t a = vertices[face[0]], b = vertices[face[1]], c = vertices[face[2]];
            int top = MAX(VIEW_TOP, MIN(a.y, MIN(b.y, c.y)));
            int bottom = MIN(VIEW_END - 1, MAX(a.y, MAX(b.y, c.y)));
            if (top > bottom) continue;
            int left = MAX(0, MIN(a.x, MIN(b.x, c.x)));
            int right = MIN(WIDTH - 1, MAX(a.x, MAX(b.x, c.x)));
            int area = cross(a, b, c);
            if (!area || left > right) continue;
            if (area < 0) { point_t tmp = b; b = c; c = tmp; area = -area; }

            float dz1 = b.z - a.z, dz2 = c.z - a.z;
            float nx = (b.y - a.y) * dz2 - dz1 * (c.y - a.y);
            float ny = dz1 * (c.x - a.x) - (b.x - a.x) * dz2;
            float normal_x = nx * (325.0f / 8192);
            float normal_y = ny * (325.0f / 8192);
            float shade = 0.50f + 0.45f * fabsf((0.3f * normal_x + 0.5f * normal_y + 0.8f * area) /
                sqrtf(normal_x * normal_x + normal_y * normal_y + (float)area * area));
            // Three ink values per material keep the mesh readable at 320 px.
            int tone = shade > .84f ? 2 : shade > .68f ? 1 : 0;
            static const uint16_t metal[] = {INK, 0x528a, 0xad74};
            static const uint16_t focus[] = {0x7804, RED, 0xfb2b};
            uint16_t color = link == selected + 1 ? focus[tone] : metal[tone];

            uint16_t wire = __builtin_bswap16(color);
            int dx_z = lroundf(-nx * 256 / area);
            int dy_z = lroundf(-ny * 256 / area);
            int row_depth = a.z * 256 + (left - a.x) * dx_z + (top - a.y) * dy_z;
            point_t corner = {.x = left, .y = top};
            int row_ab = cross(a, b, corner), row_bc = cross(b, c, corner), row_ca = cross(c, a, corner);
            for (int y = top; y <= bottom; ++y) {
                int z = row_depth, ab = row_ab, bc = row_bc, ca = row_ca;
                int offset = (y - VIEW_TOP) * WIDTH + left;
                for (int x = left; x <= right; ++x, ++offset) {
                    if ((ab | bc | ca) >= 0 && z > depth[offset] * 256) {
                        depth[offset] = z / 256;
                        view_pixels[offset] = wire;
                    }
                    z += dx_z;
                    ab += a.y - b.y;
                    bc += b.y - c.y;
                    ca += c.y - a.y;
                }
                row_depth += dy_z;
                row_ab += b.x - a.x;
                row_bc += c.x - b.x;
                row_ca += a.x - c.x;
            }
        }
    }
}
static void chinese(int x, int y, uint16_t color, const char *text)
{
    if (y >= strip_y + STRIP || y + 16 <= strip_y) return;
    const unsigned char *p = (const unsigned char *)text;
    while (*p) {
        if (*p < 0x80) {
            char ascii[] = {(char)*p++, 0};
            label(x, y + 1, 2, color, ascii);
            x += 12;
            continue;
        }
        if ((*p & 0xf0) != 0xe0 || !p[1] || !p[2]) {
            ++p;
            continue;
        }
        unsigned code = ((p[0] & 15) << 12) | ((p[1] & 63) << 6) | (p[2] & 63);
        p += 3;
        for (size_t i = 0; i < sizeof(zh_font) / sizeof(zh_font[0]); ++i) {
            if (zh_font[i].code != code) continue;
            for (int row = 0; row < 16; ++row) {
                uint16_t bits = zh_font[i].rows[row];
                for (int col = 0; bits; ++col, bits <<= 1) {
                    if (bits & 0x8000) rect(x + col, y + row, 1, 1, color);
                }
            }
            break;
        }
        x += 17;
    }
}

#include "panel_ink.h"

static bool sound_on;
static void speaker(void)
{
    if (strip_y >= 47) return;
    paper(263, 0, 73, 43, 14, INK);
    rect(281, 17, 6, 10, WHITE);
    for (int i = 0; i < 7; ++i) rect(286 + i, 17 - i, 1, 10 + 2*i, WHITE);
    if (sound_on) {
        rect(296, 18, 3, 8, WHITE);
        rect(302, 14, 3, 16, WHITE);
        rect(308, 11, 3, 22, WHITE);
    } else {
        for (int i = 0; i < 10; ++i) {
            rect(298 + i, 17 + i, 3, 2, RED);
            rect(298 + i, 26 - i, 3, 2, RED);
        }
    }
}

static void menu_item(int top, int id, const char *title, const char *description)
{
    if (strip_y >= top + MODE_HEIGHT + 5 || strip_y + STRIP <= top - 3) return;
    bool primary = id == 1;
    uint16_t ink = primary ? INK : WHITE, fill = primary ? WHITE : INK;
    int left = MENU_LEFT, width = MENU_RIGHT - MENU_LEFT;
    paper(left - 6, top + 5, width + 3, MODE_HEIGHT - 1, 20, ink);
    paper(left, top, width, MODE_HEIGHT, 15, fill);
    paper(left - 3, top + 4, 62, MODE_HEIGHT - 10, 12, ink);
    char code[] = {'0', '0' + id, 0};
    label(26, top + 21, 3, primary ? WHITE : INK, code);
    chinese(82, top + 12, ink, title);
    label(190, top + 17, 1, primary ? DARK : MUTED,
          primary ? "MANUAL" : id == 2 ? "VOICE" : "PROFILE");
    chinese(81, top + 40, primary ? DARK : MUTED, description);
    for (int i = -10; i <= 10; ++i)
        rect(278 - abs(i), top + 20 + i, 6, 2, primary ? RED : WHITE);
}

static void draw_home(void)
{
    rect(0, 0, WIDTH, HEIGHT, RED);
    poster(0, 206, ui_cover);
    chinese(18, 152, WHITE, "衡枢六轴机械臂");
    speaker();
    menu_item(DIRECT_TOP, 1, "直接控制", "触屏操控与三维监视");
    menu_item(AI_TOP, 2, "AI 控制", "USB 语音与上位机");
    menu_item(CONFIG_TOP, 3, "机械臂配置", "各轴移动速度与加速度");
    rect(0, 447, WIDTH, 33, INK);
    if (!config_loaded) chinese(20, 455, AMBER, "配置读取失败  已禁止移动");
    else {
        slashes(15, 456, 3, 14, RED);
        label(58, 459, 1, WHITE, "AXISHUB  /  ESP32-S3");
        label(228, 459, 1, WHITE, "06 AXES");
        slashes(280, 456, 3, 14, WHITE);
    }
}

static void draw_axis_tabs(int top, int height, int active, unsigned changed)
{
    if (top >= strip_y + STRIP || top + height <= strip_y) return;
    for (int axis = 0; axis < AXES; ++axis) {
        char name[] = {'J', '1' + axis, 0};
        int x = 12 + axis * 50;
        key(x, top, 46, height, name, axis == active ? WHITE : BUTTON, axis == active ? INK : WHITE);
        if (axis == active) paper(x + 4, top, 18, 5, 6, RED);
        if (changed & (1u << axis)) rect(x, top + height - 4, 43, 4, AMBER);
    }
}



static unsigned changed_axes(void)
{
    arm_config_t saved = arm_config_get();
    unsigned changed = 0;
    for (int i = 0; i < AXES; ++i) {
        if (memcmp(&draft.axis[i], &saved.axis[i], sizeof(arm_profile_t))) changed |= 1u << i;
    }
    return changed;
}

static void draw_parameter(int top, bool speed, uint8_t value)
{
    if (strip_y + STRIP <= top || strip_y >= top + 97) return;
    rect(12, top, 296, 94, WHITE);
    paper(12, top, 140, 33, 11, RED);
    chinese(24, top + 8, WHITE, speed ? "移动速度" : "加速度");
    if (!speed) slashes(96, top + 9, 3, 13, WHITE);
    char number[12];
    if (speed) snprintf(number, sizeof(number), "%d.%d", value / 10, value % 10);
    else snprintf(number, sizeof(number), "%d", value);
    label(230 - 18 * (int)strlen(number), top + 7, 3, value ? INK : RED, number);
    chinese(240, top + 11, INK, "度/秒");
    if (!speed) label(288, top + 6, 1, INK, "2");
    paper(20, top + 40, 46, 44, 6, INK);
    paper(254, top + 40, 46, 44, 6, INK);
    label(35, top + 51, 3, WHITE, "-");
    label(270, top + 51, 3, WHITE, "+");
    int maximum = speed ? ARM_SPEED_MAX_TENTHS : ARM_ACCEL_MAX;
    int span = SLIDER_RIGHT - SLIDER_LEFT;
    int knob = SLIDER_LEFT + (value * span + maximum / 2) / maximum;
    rect(SLIDER_LEFT, top + 55, span + 1, 6, GRID);
    rect(SLIDER_LEFT, top + 55, knob - SLIDER_LEFT + 1, 6, RED);
    for (int i = 1; i < 4; ++i) rect(SLIDER_LEFT + span * i / 4, top + 66, 2, 4, DARK);
    paper(knob - 8, top + 46, 17, 23, 6, INK);
    label(SLIDER_LEFT - 2, top + 74, 1, DARK, "0");
    label(SLIDER_RIGHT - 8, top + 74, 1, DARK, "20");
}

static void draw_config(void)
{
    unsigned changed = changed_axes();
    header(changed ? "取消" : "返回", "机械臂配置",
           save_failed ? "保存失败" : changed ? "未保存" : !config_loaded ? "读取失败" : "已保存",
           save_failed || changed || !config_loaded ? AMBER : WHITE);
    draw_axis_tabs(TAB_TOP, TAB_HEIGHT, config_axis, changed);
    arm_profile_t profile = draft.axis[config_axis];
    draw_parameter(VEL_TOP, true, profile.speed_tenths);
    draw_parameter(ACC_TOP, false, profile.accel);
    int limit = arm_motor_limit_tenths(config_axis);
    if (!profile.speed_tenths || !profile.accel) {
        chinese(16, 319, AMBER, "参数为 0  本轴禁止移动");
    } else if (profile.speed_tenths > limit) {
        char hint[64];
        snprintf(hint, sizeof(hint), "电机限速  最高 %d.%d 度/秒", limit/10, limit%10);
        chinese(16, 319, AMBER, hint);
    } else if (config_notice) {
        chinese(16, 319, WHITE, config_notice);
    } else {
        chinese(16, 319, MUTED, "范围 0-20  设为 0 禁止移动");
    }
    key(12, QUICK_TOP, 144, BUTTON_H, "复制到全部轴", WHITE, INK);
    key(164, QUICK_TOP, 144, BUTTON_H, "本轴恢复默认", WHITE, INK);
    key(12, SAVE_TOP, 144, BUTTON_H, "撤销全部修改", BUTTON, changed ? WHITE : MUTED);
    bool can_save = changed || !config_loaded;
    key(164, SAVE_TOP, 144, BUTTON_H, "保存配置", can_save ? RED : BUTTON, can_save ? WHITE : MUTED);
    slashes(-3, 471, 37, 11, RED);
}



static int slider_step(int x, int left, int right, int steps)
{
    int span = right - left;
    int offset = MAX(0, MIN(span, x - left));
    return (offset * steps + span / 2) / span;
}

static bool adjust_parameter(int x, int direction)
{
    arm_profile_t *p = &draft.axis[config_axis];
    bool speed = config_drag == DRAG_SPEED;
    uint8_t *value = speed ? &p->speed_tenths : &p->accel;
    int max_value = speed ? ARM_SPEED_MAX_TENTHS : ARM_ACCEL_MAX;
    int step = speed ? ARM_SPEED_STEP_TENTHS : 1;
    int next = direction ? *value + direction * step :
               slider_step(x, SLIDER_LEFT, SLIDER_RIGHT, max_value / step) * step;
    if (next == *value || next < 0 || next > max_value) return false;
    *value = next;
    config_notice = NULL;
    return true;
}

static void tap_config(int x, int y)
{
    if (x < 12 || x >= 308) return;
    config_notice = NULL;
    save_failed = false;
    if (y >= TAB_TOP && y < TAB_TOP + TAB_HEIGHT) {
        if ((x - 12) % 50 < 46) config_axis = (x - 12) / 50;
    } else if ((y >= VEL_TOP + 36 && y < VEL_TOP + 90) ||
               (y >= ACC_TOP + 36 && y < ACC_TOP + 90)) {
        config_drag = y < ACC_TOP ? DRAG_SPEED : DRAG_ACCEL;
        if (x < 72 || x >= 248) {
            adjust_parameter(x, x < 72 ? -1 : 1);
            config_drag = DRAG_NONE;
        }
    } else if (y >= QUICK_TOP && y < QUICK_TOP + BUTTON_H) {
        if (x < 156) {
            for (int i = 0; i < AXES; ++i) draft.axis[i] = draft.axis[config_axis];
            config_notice = "已复制到全部轴";
        } else if (x >= 164) {
            draft.axis[config_axis] = arm_config_defaults().axis[config_axis];
            config_notice = "本轴已恢复默认值";
        }
    } else if (y >= SAVE_TOP && y < SAVE_TOP + BUTTON_H) {
        if (x < 156) {
            draft = arm_config_get();
        } else if (x >= 164 && (changed_axes() || !config_loaded)) {
            if (!arm_config_save(&draft)) {
                save_failed = true;
                return;
            }
            config_loaded = true;
        }
    }
}

static ai_view_t ai_state;

static void draw_ai(void)
{
    bool connected = ai_state.authorized;
    bool recording = ai_state.state == AI_RECORDING;
    header("返回", "AI 控制", connected ? "上位机已连接" : "等待上位机",
           connected ? WHITE : AMBER);
    poster(VIEW_TOP, 116, ui_voice);
    if (!connected) {
        rect(0, 163, WIDTH, 123, RED);
        paper(-16, 177, 250, 62, 26, WHITE);
        label(24, 191, 5, INK, "USB");
        label(134, 205, 2, INK, "LINK");
        slashes(238, 180, 5, 48, INK);
        chinese(22, 253, WHITE, "请用 USB 连接电脑");
        // Two separated connectors indicate a missing USB session.
        rect(0, 365, 70, 13, WHITE);
        paper(52, 346, 68, 51, 9, WHITE);
        rect(108, 354, 37, 35, WHITE);
        rect(124, 360, 9, 7, INK);
        rect(124, 377, 9, 7, INK);
        rect(186, 344, 64, 55, WHITE);
        rect(186, 351, 45, 41, INK);
        rect(243, 365, 77, 13, WHITE);
        slashes(150, 348, 2, 44, RED);
        label(102, 430, 1, MUTED, "WAITING FOR HOST");
        slashes(-3, 471, 37, 11, RED);
        return;
    }

    if (ai_state.action) {
        char desc[64];
        static const char *const actions[] = {"", "移动", "轴使能", "轴失能", "设当前为零点", "停止"};
        rect(12, 177, 296, 134, WHITE);
        rect(12, 177, 296, 34, AMBER);
        chinese(24, 186, INK, "请确认机械臂指令");
        snprintf(desc, sizeof(desc), "%02d S", ai_state.seconds_left);
        label(248, 187, 2, INK, desc);
        if (ai_state.action == AI_MOVE) {
            snprintf(desc, sizeof(desc), "J%d", ai_state.axis);
            paper(23, 216, 58, 31, 8, INK);
            label(36, 221, 3, WHITE, desc);
            chinese(90, 224, INK, "到");
            snprintf(desc, sizeof(desc), "%+d", ai_state.angle);
            label(123, 218, 4, RED, desc);
            chinese(126 + 24 * (int)strlen(desc), 224, INK, "度");
            arm_profile_t profile = arm_motion_profile(ai_state.axis - 1);
            int speed = profile.speed_tenths;
            snprintf(desc, sizeof(desc), "配置速度 %d.%d度/秒", speed/10, speed%10);
            chinese(24, 253, INK, desc);
            snprintf(desc, sizeof(desc), "加速度 %d度/秒", profile.accel);
            chinese(24, 281, INK, desc);
            label(24 + text_width(desc), 277, 1, INK, "2");
        } else {
            if (ai_state.action == AI_ENABLE || ai_state.action == AI_DISABLE)
                snprintf(desc, sizeof(desc), "J%d %s", ai_state.axis, actions[ai_state.action]);
            else snprintf(desc, sizeof(desc), "%s", actions[ai_state.action]);
            chinese(24, 252, INK, desc);
        }
        key(12, 327, 144, 54, "取消", BUTTON, WHITE);
        key(164, 327, 144, 54, "确认执行", WHITE, INK);
    } else {
        const char *status = "点一下开始录音";
        if (recording) status = "录音中 最长 5 秒";
        if (ai_state.state == AI_READY) status = "等待电脑读取录音";
        if (ai_state.state == AI_ERROR) status = "麦克风读取失败";
        chinese(16, 181, ai_state.state == AI_ERROR ? AMBER : WHITE, status);
        bool ready = ai_state.state == AI_READY;
        key(12, 214, 296, 62, recording ? "结束录音" : "开始录音",
            ready ? BUTTON : recording ? RED : WHITE, ready ? MUTED : recording ? WHITE : INK);
        if (recording) rect(72, 237, 15, 15, WHITE);
        else if (strip_y <= 251 && strip_y + STRIP > 237) {
            for (int d = -7; d <= 7; ++d) {
                int r = (int)sqrtf(55 - d * d);
                rect(79 - r, 244 + d, r * 2 + 1, 1, ready ? MUTED : RED);
            }
        }
        char duration[24];
        int ticks = ai_state.samples / (AI_RATE / 10);
        snprintf(duration, sizeof(duration), "%d.%d / 5.0 S", ticks / 10, ticks % 10);
        label(16, 299, 2, WHITE, duration);
        label(236, 302, 1, MUTED, recording ? "RECORDING" : "VOICE IN");
        for (int i = 0; i < 50; ++i)
            rect(12 + i * 6, 322, 4, 15, i < ticks ? RED : BUTTON);
        static const char *const results[] = {"", "指令已提交", "指令已取消", "无关节反馈", "确认已超时", "控制器忙"};
        if (ai_state.state == AI_IDLE && ai_state.result)
            chinese(16, 365, ai_state.result == AI_SUBMITTED ? WHITE : AMBER, results[ai_state.result]);
    }
    stop_key(12, 420, 296, 41, true);
}

static void draw_direct(void)
{
    int top = MAX(strip_y, VIEW_TOP);
    int end = MIN(strip_y + STRIP, VIEW_END);
    if (end > top) {
        memcpy(pixels + (top - strip_y) * WIDTH, view_pixels + (top - VIEW_TOP) * WIDTH,
               (end - top) * WIDTH * sizeof(*pixels));
    }
    if (strip_y < VIEW_TOP) {
        char info[24] = "离线预览";
        if (live) snprintf(info, sizeof(info), "在线 %u/6", (unsigned)__builtin_popcount(snapshot.fresh));
        header("返回", "直接控制", info, live && snapshot.fresh != 63 ? AMBER : WHITE);
    }
    if (strip_y < 88) {
        paper(-10, 53, 85, 31, 12, INK);
        char axis[] = {'J', '1' + selected, 0};
        label(14, 58, 3, WHITE, axis);
        slashes(57, 53, 2, 31, RED);
        rect(286, 58, 23, 3, INK);
        rect(306, 58, 3, 22, INK);
    }
    key(212, 194, 96, 36, "运动学", INK, WHITE);
    if (strip_y + STRIP <= PROFILE_TOP) return;
    arm_profile_t profile = arm_motion_profile(selected);
    int speed = profile.speed_tenths;
    bool movable = speed != 0;
    if (strip_y < VIEW_END) {
        rect(0, PROFILE_TOP, WIDTH, VIEW_END - PROFILE_TOP, INK);
        if (movable) {
            char text[36];
            snprintf(text, sizeof(text), "速度 %d.%d度/秒", speed / 10, speed % 10);
            chinese(12, 236, WHITE, text);
            snprintf(text, sizeof(text), "加速度 %d度/秒", profile.accel);
            chinese(12, 255, MUTED, text);
            label(12 + text_width(text), 253, 1, MUTED, "2");
        } else chinese(12, 246, AMBER, "配置已禁止移动");
        if (live) key(174, 239, 134, 32, "设当前为零点", BUTTON, snapshot.fresh == 63 ? WHITE : AMBER);
        else key(174, 239, 134, 32, "复位视角", BUTTON, WHITE);
    }
    draw_axis_tabs(278, 32, selected, 0);
    bool fresh = snapshot.fresh & (1u << selected);
    if (strip_y <= 332 && strip_y + STRIP > 316) {
        char text[36];
        if (!live) {
            snprintf(text, sizeof(text), "角度 %+05.1f", target);
            chinese(12, 317, WHITE, text);
            label(226, 322, 1, MUTED, "PREVIEW");
            slashes(280, 318, 2, 14, RED);
        } else {
            if (fresh) snprintf(text, sizeof(text), "实际 %+05.1f", angles[selected]);
            else snprintf(text, sizeof(text), "实际 --");
            chinese(12, 317, fresh ? WHITE : AMBER, text);
            snprintf(text, sizeof(text), "目标 %+05.1f", target);
            chinese(164, 317, target_dirty ? AMBER : WHITE, text);
        }
    }
    for (int i = 0; i < 4; ++i) {
        static const char *const names[] = {"-5", "-1", "+1", "+5"};
        bool available = !live || fresh;
        key(12 + i * 75, 341, 71, 33, names[i], available ? WHITE : BUTTON, available ? INK : MUTED);
    }
    key(12, 382, 144, 34, "轴使能", BUTTON, live ? WHITE : MUTED);
    key(164, 382, 144, 34, "轴失能", BUTTON, live ? AMBER : MUTED);
    key(12, 424, 94, 33, live ? "离线" : "连接", WHITE, INK);
    bool can_move = live && movable && fresh;
    key(112, 424, 94, 33, "移动", can_move ? AMBER : BUTTON, can_move ? INK : MUTED);
    stop_key(212, 424, 96, 33, live);
    if (strip_y + STRIP <= 462) return;
    const char *msg = live ? snapshot.message : "离线预览";
    char diag[56];
    if (live && strcmp(msg, "读取串口") == 0) {
        if (snapshot.fresh) msg = "串口读取中";
        else if (snapshot.rx_bytes) {
            snprintf(diag, sizeof(diag), "收到 %lu 字节 无位置", (unsigned long)snapshot.rx_bytes);
            msg = diag;
        } else msg = "未收到串口数据";
    }
    if (live && choose_target_hint) msg = "请先调整目标角度";
    chinese(12, 462, live ? AMBER : MUTED, msg);
}

// Both columns refer to the J6 frame in base_link. Only the left column
// follows live feedback. The goal is a copy, never a motor command.
static struct {
    arm_pose_t current, goal;
    arm_ik_t solver;
    int row;
    bool ready, full_pose;
} kin;

static void update_fk(void)
{
    bool ready = !live || snapshot.fresh == (1u << AXES) - 1;
    if (ready) {
        arm_fk(live ? snapshot.angles : angles, &kin.current);
        if (!kin.ready) kin.goal = kin.current;
    } else {
        kin.solver.result.status = IK_IDLE;
    }
    kin.ready = ready;
}

static const char *const kin_steps[] = {"-10", "-1", "-.5", "+.5", "+1", "+10"};
enum { KIN_TOP = 74, KIN_ROW = 33, KIN_STEP = 276, KIN_MODE = 319, KIN_APPLY = 422 };

static float display_value(float value)
{
    return fabsf(value) < 0.005f ? 0 : value;
}

static void draw_kinematics(void)
{
    const arm_ik_result_t *result = &kin.solver.result;
    const bool solved = result->status == IK_SOLVED;
    const bool running = result->status == IK_RUNNING;
    char text[72];
    header("返回", "运动学", !live ? "离线预览" : kin.ready ? "在线 6/6" : "反馈不足",
           kin.ready ? WHITE : AMBER);
    if (strip_y < KIN_TOP) {
        label(12, 57, 1, MUTED, "MM / DEG");
        chinese(82, 51, WHITE, "正解");
        chinese(193, 51, WHITE, "逆解目标");
        slashes(282, 52, 3, 14, RED);
    }
    static const char *const names[] = {"X", "Y", "Z", "RX", "RY", "RZ"};
    for (int i = 0; i < 6; ++i) {
        int y = KIN_TOP + i * KIN_ROW;
        if (strip_y >= y + KIN_ROW || strip_y + STRIP <= y) continue;
        bool active = i == kin.row && kin.ready;
        bool enabled = kin.ready && (i < 3 || kin.full_pose);
        label(12, y + 8, 2, active ? AMBER : MUTED, names[i]);
        if (kin.ready) {
            float value = i < 3 ? kin.current.xyz_mm[i] : kin.current.rpy_deg[i - 3];
            snprintf(text, sizeof(text), "%+7.2f", display_value(value));
            label(56, y + 8, 2, WHITE, text);
        } else label(88, y + 8, 2, MUTED, "--");
        if (enabled) {
            float value = i < 3 ? kin.goal.xyz_mm[i] : kin.goal.rpy_deg[i - 3];
            snprintf(text, sizeof(text), "%+.2f", display_value(value));
        } else strcpy(text, "--");
        key(158, y, 150, 30, text, active ? RED : BUTTON, enabled ? WHITE : MUTED);
        if (active) paper(147, y + 3, 8, 24, 4, AMBER);
    }
    for (int i = 0; i < 6; ++i)
        key(12 + 50*i, KIN_STEP, 46, 36, kin_steps[i], kin.ready ? WHITE : BUTTON, kin.ready ? INK : MUTED);
    key(12, KIN_MODE, 71, 36, "位置", kin.full_pose ? BUTTON : WHITE, kin.full_pose ? MUTED : INK);
    key(87, KIN_MODE, 71, 36, "位姿", kin.full_pose ? WHITE : BUTTON, kin.full_pose ? INK : MUTED);
    key(162, KIN_MODE, 71, 36, "重置", BUTTON, kin.ready ? WHITE : MUTED);
    key(237, KIN_MODE, 71, 36, running ? "取消" : "逆解", kin.ready ? RED : BUTTON, kin.ready ? WHITE : MUTED);
    if (strip_y + STRIP <= 361) return;
    rect(12, 361, 296, 2, BUTTON);
    if (solved) {
        for (int i = 0; i < AXES; ++i) {
            int x = 12 + 100 * (i % 3), y = 371 + 23 * (i / 3);
            char name[] = {'J', '1' + i, 0};
            label(x, y + 4, 1, MUTED, name);
            snprintf(text, sizeof(text), "%+6.2f", display_value(result->degrees[i]));
            label(x + 19, y, 2, WHITE, text);
        }
    } else {
        const char *hint = !kin.ready ? "请等待六轴位置反馈" :
            running ? "梯度下降求解中" :
            result->status == IK_INVALID ? "目标或关节角无效" :
            result->status == IK_NOT_CONVERGED ? "未收敛  请调整目标" :
            "点选目标行后用加减键调整";
        chinese(12, 370, running || result->status == IK_IDLE ? WHITE : AMBER, hint);
        if (result->status == IK_NOT_CONVERGED)
            chinese(12, 394, MUTED, "请核对目标与关节限位");
        else
            chinese(12, 394, MUTED, kin.full_pose ? "位姿  XYZ 和旋转角" : "位置  只求 XYZ");
    }
    if (solved || result->status == IK_NOT_CONVERGED) {
        if (kin.full_pose)
            snprintf(text, sizeof(text), solved ? "%.2fMM %.2f度" : "%.1fMM %.1f度",
                     result->error_mm, result->error_deg);
        else snprintf(text, sizeof(text), "误差 %.2fMM", result->error_mm);
        chinese(12, 423, solved ? WHITE : AMBER, text);
        snprintf(text, sizeof(text), "%s %d次", solved ? "已收敛" : "未收敛", result->iterations);
        chinese(12, 443, AMBER, text);
    } else {
        chinese(12, 431, WHITE, "末端  J6 原点");
    }
    if (live) stop_key(212, KIN_APPLY, 96, 36, true);
    else key(212, KIN_APPLY, 96, 36, "预览解", solved ? AMBER : BUTTON, solved ? INK : MUTED);
    chinese(12, 462, live ? AMBER : MUTED, live ? snapshot.message : "仅预览  不发送运动指令");
}

static void tap_kinematics(int x, int y)
{
    if (x < 12 || x >= 308) return;
    if (live && x >= 212 && y >= KIN_APPLY && y < KIN_APPLY + 36) {
        arm_bus_stop();
        choose_target_hint = false;
        target_dirty = false;
        kin.solver.result.status = IK_IDLE;
        return;
    }
    if (!kin.ready) return;
    if (y >= KIN_TOP && y < KIN_TOP + 6 * KIN_ROW) {
        int row = (y - KIN_TOP) / KIN_ROW;
        if (row < 3 || kin.full_pose) kin.row = row;
        return;
    }
    if (y >= KIN_STEP && y < KIN_STEP + 36 && (x - 12) % 50 < 46) {
        static const float delta[] = {-10, -1, -0.5f, 0.5f, 1, 10};
        float step = delta[(x - 12) / 50];
        if (kin.row < 3) {
            float *p = &kin.goal.xyz_mm[kin.row];
            *p = fmaxf(-999, fminf(999, *p + step));
        } else {
            float *a = &kin.goal.rpy_deg[kin.row - 3];
            *a = remainderf(*a + step, 360);
        }
    } else if (y >= KIN_MODE && y < KIN_MODE + 36 && (x - 12) % 75 < 71) {
        switch ((x - 12) / 75) {
        case 0: kin.full_pose = false; if (kin.row >= 3) kin.row = 0; break;
        case 1: kin.full_pose = true; break;
        case 2: kin.goal = kin.current; break;
        case 3:
            if (kin.solver.result.status != IK_RUNNING) {
                arm_ik_start(&kin.solver, &kin.goal, live ? snapshot.angles : angles, kin.full_pose);
                return;
            }
            break;
        }
    } else return;
    kin.solver.result.status = IK_IDLE;
}

static void draw_scene(void)
{
    if (page != PAGE_HOME) rect(0, 0, WIDTH, HEIGHT, INK);
    switch (page) {
        case PAGE_HOME: draw_home(); break;
        case PAGE_DIRECT: draw_direct(); break;
        case PAGE_AI: draw_ai(); break;
        case PAGE_CONFIG: draw_config(); break;
        case PAGE_KINEMATICS: draw_kinematics(); break;
    }
    turn_overlay();
}



static void paint_rows(int first, int limit)
{
    const uint8_t columns[] = {0, 0, (WIDTH - 1) >> 8, (WIDTH - 1) & 255};

    for (strip_y = first; strip_y < limit; strip_y += STRIP) {
        int end = MIN(strip_y + STRIP, limit) - 1;
        const uint8_t rows[] = {strip_y >> 8, strip_y & 255, end >> 8, end & 255};
        draw_scene();
        ESP_ERROR_CHECK(esp_lcd_panel_io_tx_param(lcd, 0x2a, columns, sizeof(columns)));
        ESP_ERROR_CHECK(esp_lcd_panel_io_tx_param(lcd, 0x2b, rows, sizeof(rows)));
        ESP_ERROR_CHECK(esp_lcd_panel_io_tx_color(lcd, 0x2c, pixels, WIDTH * (end - strip_y + 1) * sizeof(*pixels)));
        xSemaphoreTake(lcd_done, portMAX_DELAY);
    }
}

static void paint(bool full, bool new_view)
{
    if (new_view && page == PAGE_DIRECT) {
        prepare_view();
        render_view();
    }
    paint_rows(full ? 0 : VIEW_TOP, full ? HEIGHT : VIEW_END);
}

static bool navigate(int x, int y)
{
    if (page == PAGE_HOME) {
        if (x >= 268 && y < 46) {
            sound_on = !sound_on && ai_sound_ready();
            ai_play_cue(sound_on ? CUE_PICK : CUE_MUTE);
            return true;
        }
        if (x >= MENU_LEFT && x < MENU_RIGHT) {
            if (y >= DIRECT_TOP && y < DIRECT_TOP + MODE_HEIGHT) {
                page = PAGE_DIRECT;
                return true;
            }
            if (y >= AI_TOP && y < AI_TOP + MODE_HEIGHT) {
                ai_enter();
                ai_state = ai_view();
                page = PAGE_AI;
                return true;
            }
            if (y >= CONFIG_TOP && y < CONFIG_TOP + MODE_HEIGHT) {
                draft = arm_config_get();
                config_axis = selected;
                save_failed = false;
                config_notice = NULL;
                page = PAGE_CONFIG;
                return true;
            }
        }
    } else if (page == PAGE_DIRECT && x >= 212 && x < 308 && y >= 194 && y < 230) {
        memset(&kin, 0, sizeof(kin));
        update_fk();
        page = PAGE_KINEMATICS;
        return true;
    } else if (page == PAGE_KINEMATICS && !live && kin.solver.result.status == IK_SOLVED &&
               x >= 212 && x < 308 && y >= KIN_APPLY && y < KIN_APPLY + 36) {
        memcpy(angles, kin.solver.result.degrees, sizeof(angles));
        target = angles[selected];
        target_dirty = false;
        page = PAGE_DIRECT;
        return true;
    } else if (x >= 12 && x < BACK_RIGHT && y < BACK_BOTTOM) {
        if (page == PAGE_KINEMATICS) {
            page = PAGE_DIRECT;
            return true;
        }
        if (page == PAGE_AI) ai_leave();
        if (live) arm_bus_monitor(false);
        live = false;
        target_dirty = false;
        choose_target_hint = false;
        page = PAGE_HOME;
        return true;
    }
    return false;
}

static void tap(int x, int y)
{
    if (x < 12 || x >= 308) return;
    choose_target_hint = false;
    if (x >= 174 && y >= 239 && y < 271) {
        if (live) {
            target_dirty = false;
            arm_bus_zero();
        } else {
            yaw = HOME_YAW;
            tilt = HOME_TILT;
        }
    } else if (y >= 278 && y < 310) {
        int axis = (x - 12) / 50;
        if ((x - 12) % 50 < 46) {
            selected = axis;
            target = angles[axis];
            target_dirty = false;
        }
    } else if (y >= 341 && y < 374) {
        static const int steps[] = {-5, -1, 1, 5};
        if ((x - 12) % 75 >= 71) return;
        if (live && !(snapshot.fresh & (1u << selected))) return;
        target += steps[(x - 12) / 75];
        target = fmaxf(ARM_TARGET_MIN_DEG, fminf(ARM_TARGET_MAX_DEG, target));
        target_dirty = true;
        if (!live) angles[selected] = target;
    } else if (live && y >= 382 && y < 416) {
        if (x < 156) arm_bus_enable(selected, true);
        if (x >= 164) arm_bus_enable(selected, false);
    } else if (y >= 424 && y < 457) {
        if (x < 106) {
            live = !live;
            target_dirty = false;
            arm_bus_monitor(live);
            if (live) memset(angles, 0, sizeof(angles));
            target = angles[selected];
        } else if (live && x >= 212) {
            arm_bus_stop();
            target_dirty = false;
        } else if (live && x >= 112 && x < 206 && arm_motion_profile(selected).speed_tenths) {
            if (!target_dirty) choose_target_hint = true;
            else if (snapshot.fresh & (1u << selected)) arm_bus_move(selected, target);
        }
    }
}

void app_main(void)
{
    lcd_init();
    size_t count = WIDTH * (VIEW_END - VIEW_TOP);
    view_pixels = heap_caps_malloc(count * sizeof(*view_pixels), MALLOC_CAP_SPIRAM);
    depth = heap_caps_malloc(count * sizeof(*depth), MALLOC_CAP_SPIRAM);
    assert(view_pixels && depth);
    ESP_LOGI(TAG, "3D buffers in PSRAM: %u bytes", (unsigned)(count * 4));
    peripherals_init();
    config_loaded = arm_config_load();
    arm_bus_init();
    ai_init(bus);
    sound_on = ai_sound_ready();
    paint(true, false);
    gpio_set_level(45, 1);
    bool down = false, orbit = false;
    int prev_x = 0, prev_y = 0;
    int64_t last_poll = esp_timer_get_time();
    for (;;) {
        int x, y;
        bool pressed = read_touch(&x, &y);
        bool full = false, new_view = false;
        page_t previous = page;
        bool meter = false, countdown = false;
        if (!pressed) config_drag = DRAG_NONE;
        if (pressed && !down && navigate(x, y)) {
            if (previous != page) {
                if (sound_on) ai_play_cue(page == PAGE_HOME || previous == PAGE_KINEMATICS ? CUE_BACK : CUE_ENTER);
                turn_step = 0;
                turn_started = esp_timer_get_time();
            }
            orbit = false;
            full = true;
            new_view = page == PAGE_DIRECT;
        } else if (pressed && !down && page == PAGE_KINEMATICS) {
            tap_kinematics(x, y);
            full = true;
        } else if (pressed && page == PAGE_CONFIG) {
            if (!down) {
                int prior_axis = config_axis;
                tap_config(x, y);
                if (sound_on && config_axis != prior_axis) ai_play_cue(CUE_PICK);
                full = true;
            }
            if (config_drag != DRAG_NONE && adjust_parameter(x, 0)) full = true;
        } else if (pressed && !down && page == PAGE_DIRECT) {
            orbit = y >= VIEW_TOP && y < PROFILE_TOP;
            if (!orbit) {
                int axis = selected;
                float angle = angles[axis];
                float old_yaw = yaw, old_tilt = tilt;
                bool was_live = live;
                tap(x, y);
                if (sound_on && !live && axis != selected) ai_play_cue(CUE_PICK);
                full = true;
                new_view = was_live != live || axis != selected || angle != angles[axis] ||
                    old_yaw != yaw || old_tilt != tilt;
            }
        } else if (pressed && orbit && page == PAGE_DIRECT) {
            yaw += (x - prev_x) * 0.018f;
            tilt = fmaxf(-1.25f, fminf(1.25f, tilt + (y - prev_y) * 0.013f));
            new_view = x != prev_x || y != prev_y;
        }
        if (page == PAGE_AI) {
            if (pressed && !down && !full && x >= 12 && x < 308) {
                if (ai_state.authorized && y >= 420 && y < 461) {
                    ai_accept(0, false);
                    arm_bus_stop();
                } else if (ai_state.action && y >= 327 && y < 381) {
                    if (x < 156 || x >= 164) ai_accept(ai_state.proposal, x >= 164);
                } else if (y >= 214 && y < 276) ai_record();
            }
            ai_view_t current = ai_view();
            if (ai_state.authorized != current.authorized ||
                ai_state.state != current.state || ai_state.action != current.action ||
                ai_state.proposal != current.proposal || ai_state.result != current.result) full = true;
            meter = ai_state.samples / (AI_RATE/10) != current.samples / (AI_RATE/10);
            countdown = ai_state.seconds_left != current.seconds_left;
            ai_state = current;
        }
        if (pressed) { prev_x = x; prev_y = y; }
        bool down_before = down;
        down = pressed;
        int64_t now = esp_timer_get_time();
        if (live && (full || now - last_poll >= 100000)) {
            arm_snapshot_t latest = arm_bus_snapshot();
            if (latest.fresh != snapshot.fresh || latest.message != snapshot.message ||
                latest.zeroed != snapshot.zeroed ||
                (!latest.fresh && latest.rx_bytes != snapshot.rx_bytes)) full = true;
            if (page == PAGE_KINEMATICS) {
                if (latest.zeroed != snapshot.zeroed) {
                    kin.ready = false;
                    kin.solver.result.status = IK_IDLE;
                }
                if (memcmp(snapshot.angles, latest.angles, sizeof(latest.angles))) full = true;
            }
            snapshot = latest;
            if (page == PAGE_KINEMATICS) update_fk();
            for (int i = 0; i < AXES; ++i) {
                if ((snapshot.fresh & (1u << i)) && fabsf(angles[i] - snapshot.angles[i]) >= 0.03f) {
                    angles[i] = snapshot.angles[i];
                    new_view = true;
                    if (i == selected) full = true;
                }
            }
            if (!target_dirty) target = angles[selected];
            last_poll = now;
        }
        if (page == PAGE_KINEMATICS && kin.solver.result.status == IK_RUNNING) {
            if (arm_ik_step(&kin.solver, 24) != IK_RUNNING) full = true;
        }
        // Animation never sleeps or queues. A new gesture ends it immediately.
        int prior_step = turn_step;
        if (turn_started) {
            int64_t elapsed = now - turn_started;
            if (elapsed >= 182000 || (pressed && previous == page && !down_before)) {
                turn_started = 0;
                turn_step = 0;
            } else {
                turn_step = 1 + (int)(elapsed / 26000);
            }
        }
        if (full || new_view) paint(full, new_view);
        if (previous != page) turn_started = esp_timer_get_time();
        if (!full) {
            if (turn_step != prior_step) paint_rows(0, 43);
            if (page == PAGE_AI && ai_state.authorized) {
                if (countdown && ai_state.action) paint_rows(184, 208);
                if (meter && !ai_state.action) paint_rows(294, 340);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(6));
    }
}
