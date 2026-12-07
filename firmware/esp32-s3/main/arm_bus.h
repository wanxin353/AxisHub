#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { AXES = 6, ARM_TARGET_MIN_DEG = -180, ARM_TARGET_MAX_DEG = 180, ARM_SPEED_MIN_TENTHS = 5, ARM_SPEED_MAX_TENTHS = 50 };
typedef struct {
    uint8_t address;
    float ratio, direction, zero, minimum, maximum, speed, accel, motor_rpm;
} arm_axis_t;
extern const arm_axis_t axis_config[AXES];

typedef struct {
    float angles[AXES];
    uint8_t fresh;
    bool zeroed;
    uint32_t rx_bytes;
    const char *message;
} arm_snapshot_t;

void arm_bus_init(void);
void arm_bus_monitor(bool enabled);
bool arm_bus_move(int axis, float target, int speed_tenths);
void arm_bus_stop(void);
bool arm_bus_zero(void);
bool arm_bus_enable(int axis, bool enabled);
arm_snapshot_t arm_bus_snapshot(void);





