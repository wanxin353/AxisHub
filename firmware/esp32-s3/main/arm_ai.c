#include "arm_ai.h"
#include "arm_bus.h"
#include "driver/i2s_std.h"
#include "driver/usb_serial_jtag.h"
#include "cJSON.h"
#include "esp_timer.h"
#include "esp_check.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

#define RATE AI_RATE
#define RECORD_MAX (RATE * 5)
#define AUDIO_BLOCK 4096
static const char *TAG = "arm_ai";
static esp_codec_dev_handle_t codec;
static esp_err_t audio_init(i2c_master_bus_handle_t bus)
{
    ESP_RETURN_ON_ERROR(i2c_master_probe(bus, 0x18, 50), TAG, "ES8311 probe");
    i2s_chan_handle_t tx, rx;
    i2s_chan_config_t channels = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    channels.auto_clear = true;
    // Keep TX tail below the existing 100 ms mic warm-up.
    channels.dma_desc_num = 4;
    channels.dma_frame_num = 160;
    ESP_RETURN_ON_ERROR(i2s_new_channel(&channels, &tx, &rx), TAG, "I2S channels");
    i2s_std_config_t std = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        // DO/DI on the schematic are named from the codec's perspective.
        .gpio_cfg = {.mclk = 4, .bclk = 5, .ws = 7, .dout = 8, .din = 6},
    };
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(tx, &std), TAG, "I2S TX");
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(rx, &std), TAG, "I2S RX");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(tx), TAG, "I2S TX enable");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(rx), TAG, "I2S RX enable");

    audio_codec_i2c_cfg_t control = {.port = I2C_NUM_0, .addr = ES8311_CODEC_DEFAULT_ADDR, .bus_handle = bus};
    audio_codec_i2s_cfg_t data = {.port = I2S_NUM_0, .tx_handle = tx, .rx_handle = rx};
    const audio_codec_ctrl_if_t *ctrl = audio_codec_new_i2c_ctrl(&control);
    const audio_codec_data_if_t *stream = audio_codec_new_i2s_data(&data);
    const audio_codec_gpio_if_t *gpio = audio_codec_new_gpio();
    if (!ctrl || !stream || !gpio) return ESP_ERR_NO_MEM;
    es8311_codec_cfg_t config = {
        .ctrl_if = ctrl, .gpio_if = gpio, .codec_mode = ESP_CODEC_DEV_WORK_MODE_BOTH,
        .use_mclk = true, .pa_pin = 1, .pa_reverted = true, .mclk_div = 256,
        .hw_gain = {.pa_voltage = 5.0, .codec_dac_voltage = 3.3},
    };
    const audio_codec_if_t *driver = es8311_codec_new(&config);
    if (!driver) return ESP_FAIL;
    esp_codec_dev_cfg_t dev = {.dev_type = ESP_CODEC_DEV_TYPE_IN_OUT, .codec_if = driver, .data_if = stream};
    codec = esp_codec_dev_new(&dev);
    if (!codec) return ESP_FAIL;
    esp_codec_dev_sample_info_t format = {.bits_per_sample = 16, .channel = 2, .channel_mask = 3, .sample_rate = RATE};
    if (esp_codec_dev_open(codec, &format) != ESP_CODEC_DEV_OK ||
        esp_codec_dev_set_in_gain(codec, 30.0) != ESP_CODEC_DEV_OK) return ESP_FAIL;
    return ESP_OK;
}



static SemaphoreHandle_t lock;
static ai_view_t view;
static bool active;
static uint8_t *pcm;
static char rpc_out[2400];
static int64_t expires, last_request;
static unsigned generation, proposal_sequence;

static const char tool_list[] =
    "{\"tools\":["
    "{\"name\":\"status\",\"description\":\"Read six joint angles and communications status\",\"inputSchema\":{\"type\":\"object\",\"additionalProperties\":false}},"
    "{\"name\":\"move\",\"description\":\"Move one joint to an absolute angle using its saved speed and acceleration.\",\"inputSchema\":{\"type\":\"object\",\"properties\":{"
    "\"axis\":{\"type\":\"integer\",\"minimum\":1,\"maximum\":6},\"angle\":{\"type\":\"integer\",\"minimum\":-180,\"maximum\":180}},"
    "\"required\":[\"axis\",\"angle\"],\"additionalProperties\":false}},"
    "{\"name\":\"enable\",\"description\":\"Enable a specified joint\",\"inputSchema\":{\"type\":\"object\",\"properties\":{\"axis\":{\"type\":\"integer\",\"minimum\":1,\"maximum\":6}},\"required\":[\"axis\"],\"additionalProperties\":false}},"
    "{\"name\":\"disable\",\"description\":\"Disable a specified joint\",\"inputSchema\":{\"type\":\"object\",\"properties\":{\"axis\":{\"type\":\"integer\",\"minimum\":1,\"maximum\":6}},\"required\":[\"axis\"],\"additionalProperties\":false}},"
    "{\"name\":\"zero\",\"description\":\"Set the current six-joint pose as the software zero\",\"inputSchema\":{\"type\":\"object\",\"additionalProperties\":false}},"
    "{\"name\":\"stop\",\"description\":\"Stop all six joints\",\"inputSchema\":{\"type\":\"object\",\"additionalProperties\":false}}]}";

static bool get_int(cJSON *obj, const char *key, int min, int max, int *out)
{
    cJSON *value = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (!cJSON_IsNumber(value) || value->valuedouble < min || value->valuedouble > max ||
        value->valuedouble != value->valueint) return false;
    *out = value->valueint;
    return true;
}

static cJSON *tool_content(const char *text, bool error)
{
    cJSON *result = cJSON_CreateObject();
    cJSON *content = cJSON_AddArrayToObject(result, "content");
    cJSON *item = cJSON_CreateObject();
    cJSON_AddItemToArray(content, item);
    cJSON_AddStringToObject(item, "type", "text");
    cJSON_AddStringToObject(item, "text", text);
    if (error) cJSON_AddBoolToObject(result, "isError", true);
    return result;
}

static cJSON *call_tool(cJSON *params)
{
    const char *name = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(params, "name"));
    cJSON *args = cJSON_GetObjectItemCaseSensitive(params, "arguments");
    if (!name || (args && !cJSON_IsObject(args))) return tool_content("Invalid arguments", true);
    if (!strcmp(name, "status") && !cJSON_GetArraySize(args)) {
        arm_snapshot_t arm = arm_bus_snapshot();
        char data[340], positions[AXES][24];
        for (int i = 0; i < AXES; i++) {
            if (arm.fresh & (1u << i)) snprintf(positions[i], sizeof(positions[i]), "%.2f", arm.angles[i]);
            else strcpy(positions[i], "null");
        }
        snprintf(data, sizeof(data),
                 "{\"zeroed\":%s,\"angles\":[%s,%s,%s,%s,%s,%s],\"uart\":\"%s\"}",
                 arm.zeroed ? "true" : "false", positions[0], positions[1], positions[2],
                 positions[3], positions[4], positions[5], arm.message);
        return tool_content(data, false);
    }

    static const char *const names[] = {"", "move", "enable", "disable", "zero", "stop"};
    int action = 0, axis = 1, angle = 0;
    for (int i = AI_MOVE; i <= AI_STOP; i++) if (!strcmp(name, names[i])) action = i;
    // Legacy USB clients may still include the old speed field. Validate
    // their packet shape but never pass a caller-supplied rate to the bus.
    bool legacy = action == AI_MOVE && cJSON_GetObjectItemCaseSensitive(args, "speed");
    int ignored;
    int count = action == AI_MOVE ? (legacy ? 3 : 2) : (action == AI_ENABLE || action == AI_DISABLE ? 1 : 0);
    if (!action || cJSON_GetArraySize(args) != count ||
        (count && !get_int(args, "axis", 1, AXES, &axis)) ||
        (action == AI_MOVE && !get_int(args, "angle", ARM_TARGET_MIN_DEG, ARM_TARGET_MAX_DEG, &angle)) ||
        (legacy && !get_int(args, "speed", ARM_SPEED_MIN_TENTHS, ARM_SPEED_MAX_TENTHS, &ignored)))
        return tool_content("Unknown tool or invalid arguments", true);
    if (view.state != AI_IDLE || view.action) return tool_content("Board is busy", true);
    int speed = action == AI_MOVE ? arm_motion_profile(axis - 1).speed_tenths : 0;
    if (action == AI_MOVE && !speed)
        return tool_content("该轴禁止移动，请检查机械臂配置中的速度和加速度", true);
    view.action = action;
    view.proposal = ++proposal_sequence;
    view.axis = axis;
    view.angle = angle;
    view.result = 0;
    expires = esp_timer_get_time() + 20000000;
    if (action == AI_MOVE) {
        char detail[160];
        snprintf(detail, sizeof(detail), "J%d 按配置以 %d.%d 度/秒移动，请在屏幕确认", axis, speed/10, speed%10);
        return tool_content(detail, false);
    }
    return tool_content("Awaiting confirmation on ESP32 touchscreen", false);
}

static void rpc_process(const char *input)
{
    cJSON *request = cJSON_ParseWithOpts(input, NULL, true);
    rpc_out[0] = 0;
    cJSON *id = cJSON_GetObjectItemCaseSensitive(request, "id");
    const char *method = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(request, "method"));
    const char *version = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(request, "jsonrpc"));
    cJSON *params = cJSON_GetObjectItemCaseSensitive(request, "params");
    if (!id && method && !strncmp(method,"notifications/",14)) {
        cJSON_Delete(request);
        return;
    }
    cJSON *reply = cJSON_CreateObject();
    cJSON_AddStringToObject(reply, "jsonrpc", "2.0");
    cJSON_AddItemToObject(reply, "id", id ? cJSON_Duplicate(id, true) : cJSON_CreateNull());
    cJSON *result = NULL;
    if (version && !strcmp(version, "2.0") && method && (cJSON_IsNumber(id) || cJSON_IsString(id))) {
        if (!strcmp(method, "initialize"))
            result = cJSON_Parse("{\"protocolVersion\":\"2025-06-18\",\"capabilities\":{\"tools\":{}},"
                                 "\"serverInfo\":{\"name\":\"AxisHub ESP32\",\"version\":\"1.0\"}}");
        else if (!strcmp(method, "tools/list")) result = cJSON_Parse(tool_list);
        else if (!strcmp(method, "tools/call")) result = call_tool(params);
        else if (!strcmp(method, "ping")) result = cJSON_CreateObject();
    }
    if (result) cJSON_AddItemToObject(reply, "result", result);
    else {
        cJSON *error = cJSON_AddObjectToObject(reply, "error");
        cJSON_AddNumberToObject(error, "code", method ? -32601 : -32600);
        cJSON_AddStringToObject(error, "message", "Invalid request or unsupported method");
    }
    if (!cJSON_PrintPreallocated(reply, rpc_out, sizeof(rpc_out), false)) rpc_out[0] = 0;
    cJSON_Delete(reply);
    cJSON_Delete(request);
}

static void expire_pending(void)
{
    if (view.action && esp_timer_get_time() >= expires) {
        view.action = 0;
        view.result = AI_EXPIRED;
    }
}

static void disconnect_host(void)
{
    if (view.authorized) arm_bus_monitor(false);
    view = (ai_view_t){0};
    ++generation;
}

static void reply_usb(const void *data, size_t count, bool error)
{
    char header[24];
    int length = snprintf(header, sizeof(header), "AXISUSB %c %u\n", error ? 'E' : 'D', (unsigned)count);
    TickType_t wait = pdMS_TO_TICKS(300);
    if (usb_serial_jtag_write_bytes(header, length, wait) != length) return;
    if (count) usb_serial_jtag_write_bytes(data, count, wait);
}

static void usb_request(const char *line)
{
    static uint8_t output[AUDIO_BLOCK];
    const char *error = NULL;
    size_t count = 0;
    unsigned token;
    size_t offset;
    char extra;
    xSemaphoreTake(lock, portMAX_DELAY);
    expire_pending();
    if (!active) error = "ERR Open AI Control on ESP32";
    else if (!strcmp(line, "H")) {
        if (view.authorized) disconnect_host();
        view.authorized = true;
        arm_bus_monitor(true);
        count = snprintf((char *)output, sizeof(output), "AxisHub USB 1");
    } else if (!view.authorized) error = "ERR Open USB session";
    else if (!strcmp(line, "Q")) disconnect_host();
    else if (!strcmp(line, "P")) {
        count = snprintf((char *)output, sizeof(output), "%d %d %u %d %d %d",
                         view.state, view.samples, generation, view.action, view.result, AUDIO_BLOCK);
    } else if (!strcmp(line, "D") && view.state == AI_READY) {
        view.state = AI_IDLE;
        view.samples = 0;
    } else if (!strncmp(line, "M ", 2)) {
        rpc_process(line + 2);
        count = strlen(rpc_out);
        memcpy(output, rpc_out, count);
    } else if (sscanf(line, "A %u %zu %c", &token, &offset, &extra) == 2 &&
               token == generation && view.state == AI_READY && offset < (size_t)view.samples) {
        count = (size_t)view.samples - offset;
        if (count > AUDIO_BLOCK) count = AUDIO_BLOCK;
        memcpy(output, pcm + offset, count);
    } else error = "ERR Invalid command or recording expired";
    if (view.authorized) last_request = esp_timer_get_time();
    xSemaphoreGive(lock);
    if (error) reply_usb(error, strlen(error), true);
    else reply_usb(output, count, false);
}

static void usb_task(void *unused)
{
    static char line[640];
    size_t used = 0;
    bool overflow = false;
    uint8_t bytes[128];
    for (;;) {
        int count = usb_serial_jtag_read_bytes(bytes, sizeof(bytes), pdMS_TO_TICKS(80));
        xSemaphoreTake(lock, portMAX_DELAY);
        if (view.authorized && (!usb_serial_jtag_is_connected() ||
                              esp_timer_get_time() - last_request > 12000000))
            disconnect_host();
        xSemaphoreGive(lock);
        for (int i = 0; i < count; i++) {
            if (bytes[i] == '\n') {
                if (used && !overflow) {
                    line[used] = 0;
                    usb_request(line);
                }
                used = 0;
                overflow = false;
            } else if (bytes[i] != '\r') {
                if (used + 1 < sizeof(line)) line[used++] = bytes[i];
                else overflow = true;
            }
        }
    }
}

/* G.711 mu-law compands each 16-bit sample to one byte. */
static uint8_t encode_sample(int value)
{
    unsigned sign = value < 0 ? 0x80 : 0;
    unsigned magnitude = value < 0 ? -value : value;
    if (magnitude > 32635) magnitude = 32635;
    magnitude += 132;
    unsigned segment = 7;
    for (unsigned mask = 0x4000; !(magnitude & mask) && segment; mask >>= 1) --segment;
    return ~(sign | (segment << 4) | ((magnitude >> (segment + 3)) & 15));
}

static void capture(void *unused)
{
    int16_t stereo[320];
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        xSemaphoreTake(lock, portMAX_DELAY);
        unsigned session = generation;
        xSemaphoreGive(lock);
        int dc = 0;
        for (int frame = -10; frame < RECORD_MAX / 160; ++frame) {
            int rc = esp_codec_dev_read(codec, stereo, sizeof(stereo));
            xSemaphoreTake(lock, portMAX_DELAY);
            if (session != generation || view.state != AI_RECORDING) {
                xSemaphoreGive(lock);
                break;
            }
            if (rc != ESP_CODEC_DEV_OK) view.state = AI_ERROR;
            else if (frame >= 0) {
                for (int i = 0; i < 160; ++i) {
                    int raw = stereo[2*i];
                    dc += (raw * 256 - dc) / 128;
                    int value = 4 * (raw - dc / 256);
                    if (value > INT16_MAX) value = INT16_MAX;
                    if (value < INT16_MIN) value = INT16_MIN;
                    pcm[view.samples++] = encode_sample(value);
                }
                if (view.samples == RECORD_MAX) view.state = AI_READY;
            }
            xSemaphoreGive(lock);
        }
    }
}

#include "panel_sfx.h"
static TaskHandle_t ui_player;

bool ai_sound_ready(void)
{
    return ui_player != NULL;
}

void ai_play_cue(ui_cue_t cue)
{
    if (ui_player) xTaskNotify(ui_player, cue, eSetValueWithOverwrite);
}

// No allocation or audio writes on the touch task. Replace stale sounds instead
// of queuing them. The TX DMA automatically clears consumed buffers.
static void play_sounds(void *unused)
{
    static const struct { const int8_t *samples; size_t count; } clips[] = {
        [CUE_MUTE] = {NULL, 0},
        [CUE_ENTER] = {fx_turn, sizeof(fx_turn)},
        [CUE_BACK] = {fx_back, sizeof(fx_back)},
        [CUE_PICK] = {fx_pick, sizeof(fx_pick)},
    };
    int16_t stereo[160 * 2];
    uint32_t cue = CUE_MUTE;
    size_t pos = 0;
    for (;;) {
        TickType_t wait = pos == clips[cue].count ? portMAX_DELAY : 0;
        uint32_t next;
        if (xTaskNotifyWait(0, UINT32_MAX, &next, wait) == pdTRUE) {
            cue = next < sizeof(clips) / sizeof(clips[0]) ? next : CUE_MUTE;
            pos = 0;
        }
        if (cue == CUE_MUTE || pos >= clips[cue].count) continue;
        size_t n = clips[cue].count - pos;
        if (n > 160) n = 160;
        for (size_t i = 0; i < n; ++i)
            stereo[2*i] = stereo[2*i+1] = (int16_t)clips[cue].samples[pos+i] * 220;
        if (esp_codec_dev_write(codec, stereo, n * 2 * sizeof(int16_t)) != ESP_CODEC_DEV_OK)
            pos = clips[cue].count;
        else pos += n;
    }
}


static TaskHandle_t recorder;
void ai_init(i2c_master_bus_handle_t bus)
{
    lock = xSemaphoreCreateMutex();
    assert(lock);
    pcm = heap_caps_malloc(RECORD_MAX * sizeof(*pcm), MALLOC_CAP_SPIRAM);
    if (pcm && audio_init(bus) == ESP_OK &&
        xTaskCreate(capture, "arm_mic", 4096, NULL, 4, &recorder) != pdPASS) recorder = NULL;
    if (recorder && esp_codec_dev_set_out_vol(codec, 53) == ESP_CODEC_DEV_OK &&
        xTaskCreate(play_sounds, "arm_cue", 3072, NULL, 2, &ui_player) != pdPASS) ui_player = NULL;
    usb_serial_jtag_driver_config_t config = {.tx_buffer_size = 8192, .rx_buffer_size = 1024};
    if (usb_serial_jtag_driver_install(&config) == ESP_OK)
        xTaskCreate(usb_task, "arm_usb", 6144, NULL, 5, NULL);
}

void ai_enter(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    active = true;
    xSemaphoreGive(lock);
}

void ai_leave(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    active = false;
    disconnect_host();
    xSemaphoreGive(lock);
}

void ai_record(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    if (view.authorized && !view.action) {
        if (!recorder) view.state = AI_ERROR;
        else if (view.state == AI_RECORDING) {
            view.state = view.samples >= RATE / 3 ? AI_READY : AI_IDLE;
            if (view.state == AI_IDLE) view.samples = 0;
        } else if (view.state != AI_READY) {
            ai_play_cue(CUE_MUTE);
            view.state = AI_RECORDING;
            view.samples = 0;
            ++generation;
            xTaskNotifyGive(recorder);
        }
    }
    xSemaphoreGive(lock);
}

void ai_accept(unsigned proposal, bool accept)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    expire_pending();
    if (!view.action || (proposal && view.proposal != proposal)) {
        xSemaphoreGive(lock);
        return;
    }
    view.result = accept ? AI_NO_FEEDBACK : AI_CANCELED;
    if (view.authorized && accept) {
        arm_snapshot_t arm = arm_bus_snapshot();
        int axis = view.axis - 1;
        bool fresh = axis >= 0 && (arm.fresh & (1u << axis));
        bool queued = false;
        switch (view.action) {
            case AI_MOVE:
                if (fresh) queued = arm_bus_move(axis, view.angle);
                break;
            case AI_ENABLE:
                if (fresh) queued = arm_bus_enable(axis, true);
                break;
            case AI_DISABLE:
                if (fresh) queued = arm_bus_enable(axis, false);
                break;
            case AI_ZERO:
                if (arm.fresh == 63) queued = arm_bus_zero();
                break;
            case AI_STOP:
                arm_bus_stop();
                queued = true;
                break;
        }
        if (queued) view.result = AI_SUBMITTED;
        else if (view.action == AI_ZERO ? arm.fresh == 63 : fresh) view.result = AI_BUSY;
    }
    view.action = 0;
    xSemaphoreGive(lock);
}

ai_view_t ai_view(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    expire_pending();
    ai_view_t result = view;
    // Display the actual proposal deadline without changing it.
    if (result.action) result.seconds_left = (int)((expires - esp_timer_get_time() + 999999) / 1000000);
    xSemaphoreGive(lock);
    return result;
}
