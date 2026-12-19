#pragma once
#include "arm_config.h"

// Base-relative URDF transforms. Translation is in metres, as in the meshes.
typedef struct { float rotation[3][3], xyz[3]; } arm_transform_t;
typedef struct { float xyz_mm[3], rpy_deg[3]; } arm_pose_t;

// J1..J6 are joint angles in degrees. Frame 0 is base_link, frame 6 is J6.
void arm_fk_chain(const float degrees[AXES], arm_transform_t frames[AXES + 1]);
void arm_fk(const float degrees[AXES], arm_pose_t *pose);

typedef enum { IK_IDLE, IK_RUNNING, IK_SOLVED, IK_NOT_CONVERGED, IK_INVALID } arm_ik_status_t;
typedef struct {
    arm_ik_status_t status;
    int iterations;
    float degrees[AXES];  // Use only if status == IK_SOLVED.
    float error_mm, error_deg;  // error_deg is zero for position-only IK.
} arm_ik_result_t;

// Caller-owned state lets the display and stop key stay responsive between batches.
typedef struct {
    arm_ik_result_t result;
    bool full_pose;
    int restarts;
    arm_transform_t goal;
    float q[AXES], gradient[AXES], history[5], step, best_cost;
} arm_ik_t;

// RPY uses Rz(yaw) Ry(pitch) Rx(roll). Position-only IK ignores RPY.
// Start once, then call arm_ik_step until the status is no longer IK_RUNNING.
void arm_ik_start(arm_ik_t *ik, const arm_pose_t *goal, const float seed_deg[AXES], bool full_pose);
arm_ik_status_t arm_ik_step(arm_ik_t *ik, int budget);
