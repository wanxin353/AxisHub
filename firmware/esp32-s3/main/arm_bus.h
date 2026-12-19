#pragma once
#include "arm_config.h"

enum { ARM_TARGET_MIN_DEG = -180, ARM_TARGET_MAX_DEG = 180 };

typedef struct {
    float angles[AXES];
    uint8_t fresh;
    bool zeroed;
    uint32_t rx_bytes;
    const char *message;
} arm_snapshot_t;

void arm_bus_init(void);
void arm_bus_monitor(bool enabled);
bool arm_bus_move(int axis, float target);
void arm_bus_stop(void);
bool arm_bus_zero(void);
bool arm_bus_enable(int axis, bool enabled);
arm_snapshot_t arm_bus_snapshot(void);





