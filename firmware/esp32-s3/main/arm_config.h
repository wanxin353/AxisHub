#pragma once
#include <stdbool.h>
#include <stdint.h>

enum {
    AXES = 6,
    ARM_SPEED_MIN_TENTHS = 5, ARM_SPEED_MAX_TENTHS = 200,
    ARM_SPEED_STEP_TENTHS = 5, ARM_ACCEL_MAX = 20,
};

typedef struct {
    uint8_t address;
    float ratio, direction, zero, minimum, maximum, speed, accel, motor_rpm;
} arm_axis_t;
extern const arm_axis_t axis_config[AXES];

typedef struct {
    uint8_t speed_tenths;  // 0.1 deg/s
    uint8_t accel;         // deg/s^2, symmetric acceleration and braking
} arm_profile_t;
typedef struct { arm_profile_t axis[AXES]; } arm_config_t;

arm_config_t arm_config_defaults(void);
bool arm_config_load(void);
bool arm_config_save(const arm_config_t *config);
arm_config_t arm_config_get(void);
int arm_motor_limit_tenths(int axis);
// Saved values used by every movement and display. Zero speed means disabled.
arm_profile_t arm_motion_profile(int axis);
