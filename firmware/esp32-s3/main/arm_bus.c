#include "arm_bus.h"
#include <math.h>
#include <stdatomic.h>
#include <string.h>
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define PORT UART_NUM_1
enum { END = 0x6b, READY = 0x3b, STATUS = 0x3a, POSITION = 0x36, MOVE = 0xfd, STOP = 0xfe };
typedef enum { CMD_MOVE, CMD_ZERO, CMD_ENABLE, CMD_DISABLE } command_kind_t;
typedef struct { command_kind_t kind; int axis; float target; uint16_t rate, accel; } command_t;
static QueueHandle_t commands;
static atomic_bool monitor, stop_requested;
static atomic_uint rx_bytes;
static int64_t last_trace;
static portMUX_TYPE shared = portMUX_INITIALIZER_UNLOCKED;
static arm_snapshot_t feedback = {.message = "离线预览"};
static int64_t last_seen[AXES];
static float zero_motor[AXES];

static void message(const char *value)
{
    portENTER_CRITICAL(&shared);
    feedback.message = value;
    portEXIT_CRITICAL(&shared);
}

arm_snapshot_t arm_bus_snapshot(void)
{
    arm_snapshot_t copy;
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&shared);
    copy = feedback;
    copy.rx_bytes = atomic_load(&rx_bytes);
    for (int i = 0; i < AXES; ++i) {
        if (now - last_seen[i] > 750000) copy.fresh &= ~(1u << i);
    }
    portEXIT_CRITICAL(&shared);
    return copy;
}

static bool exchange(const uint8_t *tx, size_t size, uint8_t *reply, size_t wanted)
{
    uart_flush_input(PORT);
    if (uart_write_bytes(PORT, tx, size) != size) return false;
    const int64_t deadline = esp_timer_get_time() + 36000;
    uint8_t data[16];
    size_t used = 0, trace_size = 0;
    uint8_t trace[16];
    while (esp_timer_get_time() < deadline) {
        uint8_t byte;
        if (uart_read_bytes(PORT, &byte, 1, 1) != 1) continue;
        atomic_fetch_add(&rx_bytes, 1);
        if (trace_size < sizeof(trace)) trace[trace_size++] = byte;
        data[used++] = byte;
        while (used >= 2 && (data[0] != tx[0] || data[1] != tx[1])) {
            memmove(data, data + 1, --used);
        }
        if (used < wanted) continue;
        if (data[wanted - 1] == END && !(tx[1] == MOVE && data[2] == 0x9f)) {
            memcpy(reply, data, wanted);
            return true;
        }
        memmove(data, data + 1, --used);
        while (used >= 2 && (data[0] != tx[0] || data[1] != tx[1])) {
            memmove(data, data + 1, --used);
        }
    }
    const int64_t now = esp_timer_get_time();
    if (tx[1] == POSITION && now - last_trace >= 1000000) {
        last_trace = now;
        ESP_LOGW("arm_uart", "J%u no position reply; captured %u bytes",
                 (unsigned)tx[0], (unsigned)trace_size);
        if (trace_size) ESP_LOG_BUFFER_HEX("arm_uart", trace, trace_size);
    }
    return false;
}
static bool query(int axis, uint8_t code, uint8_t *response, size_t length)
{
    const uint8_t command[] = {axis_config[axis].address, code, END};
    return exchange(command, sizeof(command), response, length);
}

static uint32_t load32(const uint8_t *data)
{
    return (uint32_t)data[0] << 24 | (uint32_t)data[1] << 16 |
           (uint32_t)data[2] << 8 | data[3];
}

static bool read_motor(int axis, float *motor)
{
    uint8_t response[8];
    if (!query(axis, POSITION, response, sizeof(response)) || response[2] > 1) return false;
    *motor = load32(response + 3) * (response[2] ? -0.1f : 0.1f);
    return true;
}

static bool read_angle(int axis, float *angle)
{
    float motor;
    if (!read_motor(axis, &motor)) return false;
    const arm_axis_t *cfg = &axis_config[axis];
    *angle = cfg->direction * (motor - zero_motor[axis]) / cfg->ratio;
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&shared);
    feedback.angles[axis] = *angle;
    feedback.fresh |= 1u << axis;
    last_seen[axis] = now;
    portEXIT_CRITICAL(&shared);
    return true;
}

static const char *set_current_zero(int *active)
{
    float candidate[AXES];
    for (int axis = 0; axis < AXES; ++axis) {
        uint8_t status[4];
        if (!query(axis, STATUS, status, sizeof(status)) ||
            !read_motor(axis, &candidate[axis])) return "设零需要六轴反馈";
        if ((status[2] & 0x0e) != 0x02) return "请先停稳六轴";
    }
    if (!atomic_load(&monitor) || atomic_load(&stop_requested)) return "设零已取消";
    memcpy(zero_motor, candidate, sizeof(zero_motor));
    *active = -1;
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&shared);
    memset(feedback.angles, 0, sizeof(feedback.angles));
    feedback.fresh = (1u << AXES) - 1;
    feedback.zeroed = true;
    for (int axis = 0; axis < AXES; ++axis) last_seen[axis] = now;
    portEXIT_CRITICAL(&shared);
    return "已设当前位姿为零点";
}

static const char *run_move(command_t move, int *active)
{
    if (*active >= 0) {
        uint8_t status[4];
        if (!query(*active, STATUS, status, sizeof(status)) ||
            (status[2] & 0x0e) != 0x02) return "上一动作尚未结束";
        *active = -1;
    }
    const int axis = move.axis;
    const arm_axis_t *cfg = &axis_config[axis];
    uint8_t ready[4], status[4], ack[4];
    float measured;
    if (!read_angle(axis, &measured) || !query(axis, READY, ready, sizeof(ready)) ||
        !query(axis, STATUS, status, sizeof(status))) return "关节无应答";
    if ((ready[2] & 0x0f) != 0x03 || (status[2] & 0x0f) != 0x03) return "关节未就绪或未使能";
    const float target = move.target;
    const float minimum = ARM_TARGET_MIN_DEG;
    const float maximum = ARM_TARGET_MAX_DEG;
    if (!isfinite(target) || measured < minimum - 0.01f || measured > maximum + 0.01f ||
        target < minimum || target > maximum) return "超出软件限位";
    if (fabsf(target - measured) < 0.01f) return "已到目标角度";

    const float motor = zero_motor[axis] + cfg->direction * target * cfg->ratio;
    const uint16_t rate = move.rate, accel = move.accel;
    const uint32_t position = lroundf(fabsf(motor) * ((ready[2] & 0x80) ? 100 : 10));
    const uint8_t command[] = {
        cfg->address, MOVE, motor < 0, accel >> 8, accel, accel >> 8, accel,
        rate >> 8, rate, position >> 24, position >> 16, position >> 8, position, 1, 0, END
    };
    if (!atomic_load(&monitor) || atomic_load(&stop_requested)) return "动作已取消";
    *active = axis;
    if (!exchange(command, sizeof(command), ack, sizeof(ack))) {
        atomic_store(&stop_requested, true);
        return "运动应答超时";
    }
    if (ack[2] != 2) {
        *active = -1;
        return "驱动拒绝运动";
    }
    return "驱动已接收运动";
}

static const char *set_axis_enable(int axis, bool enabled, int *active)
{
    uint8_t status[4], ready[4], ack[4];
    if (!query(axis, STATUS, status, sizeof(status))) return "关节无应答";
    if (((status[2] & 1u) != 0) == enabled) {
        return enabled ? "所选轴已使能" : "所选轴已失能";
    }
    if (enabled) {
        if (!query(axis, READY, ready, sizeof(ready))) return "关节无应答";
        if ((ready[2] & 0x0f) != 0x03 || (status[2] & 0x0c)) return "关节未就绪";
    } else if (!(status[2] & 0x02)) {
        return "请先停止该轴";
    }
    if (!atomic_load(&monitor) || atomic_load(&stop_requested)) return "操作已取消";
    const uint8_t command[] = {axis_config[axis].address, 0xf3, 0xab, enabled, 0, END};
    if (!exchange(command, sizeof(command), ack, sizeof(ack))) return "使能操作无应答";
    if (ack[2] != 2) return "驱动拒绝操作";
    if (!enabled && *active == axis) *active = -1;
    if (!query(axis, STATUS, status, sizeof(status)) || ((status[2] & 1u) != 0) != enabled) {
        return "驱动已接收 状态未确认";
    }
    return enabled ? "所选轴已使能" : "所选轴已失能";
}

static void bus_task(void *arg)
{
    int active = -1;
    int axis = 0;
    bool was_monitoring = false;
    for (;;) {
        bool on = atomic_load(&monitor);
        if (atomic_exchange(&stop_requested, false) || (!on && was_monitoring && active >= 0)) {
            xQueueReset(commands);
            bool confirmed = true;
            for (int i = 0; i < AXES; ++i) {
                uint8_t reply[4];
                const uint8_t stop[] = {axis_config[i].address, STOP, 0x98, 0, END};
                if (!exchange(stop, sizeof(stop), reply, sizeof(reply)) || reply[2] != 2) {
                    confirmed = false;
                }
            }
            if (confirmed) active = -1;
            message(confirmed ? "六轴停止已应答" : "部分轴停止无应答");
        }
        if (on) {
            if (!was_monitoring) message("读取串口");
            command_t move;
            if (xQueueReceive(commands, &move, 0) == pdTRUE) {
                switch (move.kind) {
                case CMD_MOVE: message(run_move(move, &active)); break;
                case CMD_ZERO: message(set_current_zero(&active)); break;
                case CMD_ENABLE: message(set_axis_enable(move.axis, true, &active)); break;
                case CMD_DISABLE: message(set_axis_enable(move.axis, false, &active)); break;
                }
            }
            float measured;
            read_angle(axis, &measured);
            axis = (axis + 1) % AXES;
        } else if (was_monitoring) {
            portENTER_CRITICAL(&shared);
            feedback.fresh = 0;
            portEXIT_CRITICAL(&shared);
        }
        was_monitoring = on;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void arm_bus_init(void)
{
    const uart_config_t cfg = {
        .baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(PORT, 512, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(PORT, 43, 44, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    for (int axis = 0; axis < AXES; ++axis) zero_motor[axis] = axis_config[axis].zero;
    commands = xQueueCreate(1, sizeof(command_t));
    assert(commands);
    BaseType_t started = xTaskCreate(bus_task, "arm_uart", 4096, NULL, 5, NULL);
    assert(started == pdPASS);
}

void arm_bus_monitor(bool enabled)
{
    if (enabled) atomic_store(&rx_bytes, 0);
    else xQueueReset(commands);
    atomic_store(&monitor, enabled);
}

bool arm_bus_move(int axis, float target)
{
    if (axis < 0 || axis >= AXES || !atomic_load(&monitor) || atomic_load(&stop_requested)) return false;
    const arm_profile_t profile = arm_motion_profile(axis);
    if (!profile.speed_tenths) return false;
    const arm_axis_t *cfg = &axis_config[axis];
    // The drive uses 0.1 RPM and whole RPM/s. Round down to respect both limits.
    const float rate = floorf(profile.speed_tenths * cfg->ratio / 6);
    const float accel = floorf(profile.accel * cfg->ratio / 6);
    if (!(rate >= 1 && rate <= UINT16_MAX && accel >= 1 && accel <= UINT16_MAX)) return false;
    const command_t move = {
        .kind = CMD_MOVE, .axis = axis, .target = target, .rate = rate, .accel = accel
    };
    return xQueueSend(commands, &move, 0) == pdPASS;
}

void arm_bus_stop(void)
{
    atomic_store(&stop_requested, true);
}

bool arm_bus_zero(void)
{
    if (!atomic_load(&monitor) || atomic_load(&stop_requested)) return false;
    const command_t command = {.kind = CMD_ZERO};
    return xQueueOverwrite(commands, &command) == pdPASS;
}

bool arm_bus_enable(int axis, bool enabled)
{
    if (axis < 0 || axis >= AXES || !atomic_load(&monitor) || atomic_load(&stop_requested)) return false;
    const command_t command = {.kind = enabled ? CMD_ENABLE : CMD_DISABLE, .axis = axis};
    return xQueueSend(commands, &command, 0) == pdPASS;
}




