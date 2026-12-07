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
#include "sys/param.h"
enum { WIDTH = 320, HEIGHT = 480, STRIP = 24 };
enum { BG = 0x08a4, CARD = 0x1948, WHITE = 0xffff,
       MUTED = 0xa576, MINT = 0x5733, AMBER = 0xfe49, INK = 0x0924 };
static const char *TAG = "axishub";
static uint16_t *pixels;
static int strip_y;
static esp_lcd_panel_io_handle_t lcd;
static SemaphoreHandle_t lcd_done;
static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t touch; static const uint8_t font[][7] = {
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
typedef struct { vec3 xyz; float rotation[3][3]; } joint_t;
typedef struct { float rotation[3][3]; vec3 xyz; } pose_t;
typedef struct { int16_t x, y, z; } point_t;
#include "model_data.h"
#include "zh_font.h"

enum { VIEW_TOP = 47, VIEW_END = 274 };
static point_t projected[MODEL_VERTICES];
static uint16_t *view_pixels;
static int16_t *depth;
static float angles[AXES], yaw = -0.65f, tilt = 0.38f, target;
static float cy, sy, ct, st;
static int selected;
static int speed_tenths = 20;
enum { SPEED_LEFT = 17, SPEED_RIGHT = 155, SPEED_TOP = 238, SPEED_BOTTOM = 273, SPEED_STEPS = 9 };
typedef enum { PAGE_HOME, PAGE_DIRECT, PAGE_AI } page_t;
static page_t page = PAGE_HOME;
static bool live, target_dirty, choose_target_hint;
enum { BACK_RIGHT = 88, BACK_BOTTOM = 42, MENU_LEFT = 16, MENU_RIGHT = 304,
       DIRECT_TOP = 182, AI_TOP = 284, MODE_HEIGHT = 84 };
static arm_snapshot_t snapshot;

static void transform(const pose_t *pose, const vec3 p, vec3 out)
{
    for (int r = 0; r < 3; ++r) {
        out[r] = pose->xyz[r];
        for (int k = 0; k < 3; ++k) out[r] += pose->rotation[r][k] * p[k];
    }
}

static pose_t rotate_joint(const pose_t *parent, const joint_t *joint, float radians)
{
    pose_t next = {0};
    transform(parent, joint->xyz, next.xyz);
    float ca = cosf(radians), sa = sinf(radians);
    for (int r = 0; r < 3; ++r) {
        float x = 0, y = 0;
        for (int k = 0; k < 3; ++k) {
            x += parent->rotation[r][k] * joint->rotation[k][0];
            y += parent->rotation[r][k] * joint->rotation[k][1];
            next.rotation[r][2] += parent->rotation[r][k] * joint->rotation[k][2];
        }
        next.rotation[r][0] = ca * x + sa * y;
        next.rotation[r][1] = ca * y - sa * x;
    }
    return next;
}

static point_t project(const vec3 p)
{
    float x = cy * (p[0] - 0.02f) - sy * (p[1] - 0.13f);
    float y = sy * (p[0] - 0.02f) + cy * (p[1] - 0.13f);
    float z = p[2] - 0.17f;
    return (point_t){160 + lroundf(x * 325), 175 + lroundf((st * y - ct * z) * 325),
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
    pose_t pose = {.rotation = {{1,0,0},{0,1,0},{0,0,1}}};
    for (int link = 0; link <= AXES; ++link) {
        if (link) pose = rotate_joint(&pose, &joints[link - 1], angles[link - 1] * 0.01745329252f);
        const mesh_t *mesh = &meshes[link];
        for (int v = 0; v < mesh->count; ++v) {
            vec3 p;
            transform(&pose, mesh->vertices[v], p);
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
        view_pixels[i] = __builtin_bswap16(BG);
        depth[i] = INT16_MIN;
    }
    for (int grid = -4; grid <= 4; ++grid) {
        float p = grid * .065f;
        line(project((vec3){p,-.26f,-.12f}), project((vec3){p,.26f,-.12f}), CARD);
        line(project((vec3){-.26f,p,-.12f}), project((vec3){.26f,p,-.12f}), CARD);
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
            int r = link == selected + 1 ? 14 : 9 + link;
            int g = link == selected + 1 ? 59 : 38 + link;
            int blue = link == selected + 1 ? 22 : 31;
            uint16_t color = ((int)(r * shade) << 11) | ((int)(g * shade) << 5) | (int)(blue * shade);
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

static void key(int x, int y, int w, int h, const char *text, uint16_t fill, uint16_t ink)
{
    int width = 0;
    for (const unsigned char *p = (const unsigned char *)text; *p; ++p) {
        if (*p < 0x80) width += 12;
        else if ((*p & 0xf0) == 0xe0) width += 17;
    }
    rect(x, y, w, h, fill);
    chinese(x + (w - width) / 2, y + (h - 16) / 2, ink, text);
}

static void draw_back(void)
{
    key(12, 7, BACK_RIGHT - 12, 32, "返回", CARD, WHITE);
}

static void draw_home(void)
{
    rect(24, 70, 45, 4, MINT);
    chinese(24, 88, WHITE, "衡枢机械臂");
    chinese(24, 120, MUTED, "选择控制方式");

    rect(MENU_LEFT, DIRECT_TOP, MENU_RIGHT - MENU_LEFT, MODE_HEIGHT, MINT);
    chinese(32, DIRECT_TOP + 18, INK, "直接控制");
    chinese(32, DIRECT_TOP + 49, INK, "触屏操控与三维监视");

    rect(MENU_LEFT, AI_TOP, MENU_RIGHT - MENU_LEFT, MODE_HEIGHT, CARD);
    chinese(32, AI_TOP + 18, WHITE, "AI 控制");
    chinese(32, AI_TOP + 49, MUTED, "USB 语音与上位机");
}

static ai_view_t ai_state;

static void draw_ai(void)
{
    draw_back();
    chinese(104, 14, WHITE, "AI 控制");
    rect(12, 70, 296, 115, CARD);
    if (!ai_state.authorized) {
        chinese(24, 92, AMBER, "等待上位机");
        chinese(24, 134, WHITE, "请用 USB 连接电脑");
        return;
    }
    chinese(24, 91, MINT, "上位机已连接");
    const char *status = "点一下开始录音";
    if (ai_state.state == AI_RECORDING) status = "录音中 最长 5 秒";
    if (ai_state.state == AI_READY) status = "等待电脑读取录音";
    if (ai_state.state == AI_ERROR) status = "麦克风读取失败";
    chinese(24, 132, WHITE, status);
    if (ai_state.action) {
        char desc[64];
        static const char *const actions[] = {"", "移动", "轴使能", "轴失能", "设当前为零点", "停止"};
        if (ai_state.action == AI_MOVE) {
            snprintf(desc, sizeof(desc), "J%d 到 %+d度", ai_state.axis, ai_state.angle);
            chinese(20, 244, WHITE, desc);
            snprintf(desc, sizeof(desc), "速度 %d.%d度/秒", ai_state.speed/10, ai_state.speed%10);
            chinese(20, 276, WHITE, desc);
        } else if (ai_state.action == AI_ENABLE || ai_state.action == AI_DISABLE) {
            snprintf(desc, sizeof(desc), "J%d %s", ai_state.axis, actions[ai_state.action]);
            chinese(20, 244, WHITE, desc);
        } else chinese(20, 244, WHITE, actions[ai_state.action]);
        chinese(20, 202, AMBER, "请确认机械臂指令");
        key(12, 327, 144, 54, "取消", CARD, WHITE);
        key(164, 327, 144, 54, "确认执行", MINT, INK);
    } else {
        key(12, 214, 296, 62, ai_state.state == AI_RECORDING ? "结束录音" : "开始录音",
            ai_state.state == AI_READY ? CARD : MINT, ai_state.state == AI_READY ? MUTED : INK);
    }
    static const char *const results[] = {"", "指令已提交", "指令已取消", "无关节反馈", "确认已超时", "控制器忙"};
    if (!ai_state.action && ai_state.result)
        chinese(20, 327, MUTED, results[ai_state.result]);
    key(12, 420, 296, 41, "停止", 0xa1e6, WHITE);
}

static void draw_scene(void)
{
    rect(0, 0, WIDTH, HEIGHT, BG);
    if (page == PAGE_HOME) {
        draw_home();
        return;
    }
    if (page == PAGE_AI) {
        draw_ai();
        return;
    }
    int top = MAX(strip_y, VIEW_TOP);
    int end = MIN(strip_y + STRIP, VIEW_END);
    if (end > top) {
        memcpy(pixels + (top - strip_y) * WIDTH, view_pixels + (top - VIEW_TOP) * WIDTH,
               (end - top) * WIDTH * sizeof(*pixels));
    }
    draw_back();
    chinese(104, 14, WHITE, "直接控制");
    if (live) {
        char info[24];
        snprintf(info, sizeof(info), "在线 %u/6", (unsigned)__builtin_popcount(snapshot.fresh));
        chinese(222, 14, snapshot.fresh == 63 ? MINT : AMBER, info);
    } else {
        chinese(224, 14, MUTED, "离线预览");
    }
    rect(12, SPEED_TOP, 153, SPEED_BOTTOM - SPEED_TOP, BG);
    char speed_text[32];
    snprintf(speed_text, sizeof(speed_text), "速度 %d.%d度/秒", speed_tenths / 10, speed_tenths % 10);
    chinese(12, SPEED_TOP, WHITE, speed_text);
    const int range = SPEED_RIGHT - SPEED_LEFT;
    const int knob = SPEED_LEFT + (speed_tenths - ARM_SPEED_MIN_TENTHS) * range /
        (ARM_SPEED_MAX_TENTHS - ARM_SPEED_MIN_TENTHS);
    rect(SPEED_LEFT, 261, range + 1, 4, CARD);
    rect(SPEED_LEFT, 261, knob - SPEED_LEFT + 1, 4, MINT);
    rect(knob - 4, 257, 9, 12, WHITE);
    if (live) key(174, 239, 134, 32, "设当前为零点", snapshot.fresh == 63 ? MINT : CARD,
                  snapshot.fresh == 63 ? INK : WHITE);
    for (int axis = 0; axis < AXES; ++axis) {
        char name[] = {'J', '1' + axis, 0};
        int x = 12 + axis * 50;
        key(x, 278, 46, 32, name, axis == selected ? MINT : CARD,
            axis == selected ? INK : WHITE);
    }
    char text[36];
    if (!live) snprintf(text, sizeof(text), "角度 %+05.1f", target);
    else if (snapshot.fresh & (1u << selected)) {
        snprintf(text, sizeof(text), "实际 %+05.1f  目标 %+05.1f", angles[selected], target);
    } else {
        snprintf(text, sizeof(text), "实际 --  目标 %+05.1f", target);
    }
    chinese(12, 316, WHITE, text);
    for (int i = 0; i < 4; ++i) {
        static const char *const names[] = {"-5", "-1", "+1", "+5"};
        key(12 + i * 75, 341, 71, 33, names[i], CARD, WHITE);
    }
    key(12, 382, 144, 34, "轴使能", live ? MINT : CARD, live ? INK : MUTED);
    key(164, 382, 144, 34, "轴失能", CARD, live ? AMBER : MUTED);

    key(12, 424, 94, 33, live ? "离线" : "连接", CARD, WHITE);
    key(112, 424, 94, 33, "移动", live ? MINT : CARD, live ? INK : MUTED);
    key(212, 424, 96, 33, "停止", 0xa1e6, WHITE);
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
    chinese(12, 462, MUTED, msg);
}

static void paint(bool full, bool new_view)
{
    if (new_view && page == PAGE_DIRECT) {
        prepare_view();
        render_view();
    }
    const uint8_t columns[] = {0, 0, (WIDTH - 1) >> 8, (WIDTH - 1) & 255};
    int first = full ? 0 : VIEW_TOP;
    int limit = full ? HEIGHT : VIEW_END;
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

static bool navigate(int x, int y)
{
    if (page == PAGE_HOME) {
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
        }
    } else if (x >= 12 && x < BACK_RIGHT && y < BACK_BOTTOM) {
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
    if (live && x >= 174 && y >= 239 && y < 271) {
        target_dirty = false;
        arm_bus_zero();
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
        } else if (live && x >= 112 && x < 206) {
            if (!target_dirty) choose_target_hint = true;
            else if (snapshot.fresh & (1u << selected)) arm_bus_move(selected, target, speed_tenths);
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
    arm_bus_init();
    ai_init(bus);
    paint(true, false);
    gpio_set_level(45, 1);
    bool down = false, orbit = false, dragging_speed = false;
    int prev_x = 0, prev_y = 0;
    int64_t last_poll = esp_timer_get_time();
    for (;;) {
        int x, y;
        bool pressed = read_touch(&x, &y);
        bool full = false, new_view = false, speed_changed = false;
        if (pressed && !down && navigate(x, y)) {
            orbit = dragging_speed = false;
            full = true;
            new_view = page == PAGE_DIRECT;
        } else if (pressed && !down && page == PAGE_DIRECT) {
            dragging_speed = x >= 12 && x < 165 && y >= SPEED_TOP && y < SPEED_BOTTOM;
            orbit = !dragging_speed && y >= VIEW_TOP && y < VIEW_END &&
                !(live && x >= 174 && y >= 239);
            if (!orbit && !dragging_speed) {
                int axis = selected;
                float angle = angles[axis];
                bool was_live = live;
                tap(x, y);
                full = true;
                new_view = was_live != live || axis != selected || angle != angles[axis];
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
            ai_state = current;
        }
        if (pressed && dragging_speed && page == PAGE_DIRECT) {
            int span = SPEED_RIGHT - SPEED_LEFT;
            int offset = MAX(0, MIN(span, x - SPEED_LEFT));
            int step = (offset * SPEED_STEPS + span / 2) / span;
            int speed = ARM_SPEED_MIN_TENTHS + step * 5;
            speed_changed = speed != speed_tenths;
            speed_tenths = speed;
        }
        if (pressed) { prev_x = x; prev_y = y; }
        down = pressed;
        int64_t now = esp_timer_get_time();
        if (live && (full || now - last_poll >= 100000)) {
            arm_snapshot_t latest = arm_bus_snapshot();
            if (latest.fresh != snapshot.fresh || latest.message != snapshot.message ||
                latest.zeroed != snapshot.zeroed ||
                (!latest.fresh && latest.rx_bytes != snapshot.rx_bytes)) full = true;
            snapshot = latest;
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
        if (full || new_view || speed_changed) paint(full, new_view);
        vTaskDelay(pdMS_TO_TICKS(6));
    }
}



