#include "arm_config.h"
#include <math.h>
#include "nvs.h"
#include "nvs_flash.h"

// Updates are restricted to the home settings page, with AI and monitoring off.
// UART commands carry a snapshot of their rates, never a reference to this data.
static arm_config_t current;
static const char *const key = "profiles_v1";
_Static_assert(sizeof(arm_config_t) == 2 * AXES, "Update the NVS key for a new layout");

arm_config_t arm_config_defaults(void)
{
    arm_config_t defaults = {0};
    for (int i = 0; i < AXES; ++i) {
        // Retain the effective defaults of firmware predating editable profiles.
        defaults.axis[i].speed_tenths = floorf(fminf(axis_config[i].speed, 5) * 2) * ARM_SPEED_STEP_TENTHS;
        defaults.axis[i].accel = floorf(fminf(axis_config[i].accel, 5));
    }
    return defaults;
}

static bool valid(const arm_config_t *config)
{
    for (int i = 0; i < AXES; ++i) {
        arm_profile_t p = config->axis[i];
        if (p.speed_tenths > ARM_SPEED_MAX_TENTHS || p.speed_tenths % ARM_SPEED_STEP_TENTHS ||
            p.accel > ARM_ACCEL_MAX) return false;
    }
    return true;
}

bool arm_config_load(void)
{
    nvs_handle_t handle;
    // Never erase other NVS data or enable movement on a damaged profile.
    current = (arm_config_t){0};
    if (nvs_flash_init() != ESP_OK) return false;
    esp_err_t err = nvs_open("axishub", NVS_READONLY, &handle);
    arm_config_t saved;
    size_t bytes = sizeof(saved);
    if (err == ESP_OK) {
        err = nvs_get_blob(handle, key, &saved, &bytes);
        nvs_close(handle);
    }
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        current = arm_config_defaults();
        return true;
    }
    if (err != ESP_OK || bytes != sizeof(saved) || !valid(&saved)) return false;
    current = saved;
    return true;
}

bool arm_config_save(const arm_config_t *config)
{
    nvs_handle_t handle;
    if (!valid(config) || nvs_open("axishub", NVS_READWRITE, &handle) != ESP_OK) return false;
    esp_err_t err = nvs_set_blob(handle, key, config, sizeof(*config));
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    if (err != ESP_OK) return false;
    current = *config;
    return true;
}

arm_config_t arm_config_get(void)
{
    return current;
}

int arm_motor_limit_tenths(int axis)
{
    if (axis < 0 || axis >= AXES) return 0;
    const arm_axis_t *cfg = &axis_config[axis];
    return floorf(fminf(ARM_SPEED_MAX_TENTHS, cfg->motor_rpm * 60 / cfg->ratio));
}

arm_profile_t arm_motion_profile(int axis)
{
    if (axis < 0 || axis >= AXES) return (arm_profile_t){0};
    arm_profile_t profile = current.axis[axis];
    int limit = arm_motor_limit_tenths(axis);
    if (profile.speed_tenths > limit) profile.speed_tenths = limit;
    if (!profile.accel || profile.speed_tenths < ARM_SPEED_MIN_TENTHS) profile.speed_tenths = 0;
    return profile;
}
