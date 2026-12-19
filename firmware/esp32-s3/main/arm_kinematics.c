#include "arm_kinematics.h"
#include <float.h>
#include <math.h>
#include <string.h>

typedef struct { float xyz[3], rotation[3][3], axis_z; } joint_t;
#include "model_joints.h"

_Static_assert(sizeof(joints) / sizeof(joints[0]) == AXES, "Check the URDF chain");
#define RAD 0.017453292519943295f
#define ROT_WEIGHT 0.14f  // Equivalent lever arm in metres per radian.
#define POS_TOL_MM 0.2f
#define ROT_TOL_DEG 0.15f
enum { MAX_ITERATIONS = 1000 };

static void chain(const float radians[AXES], arm_transform_t frames[AXES + 1])
{
    frames[0] = (arm_transform_t){.rotation = {{1,0,0},{0,1,0},{0,0,1}}};
    for (int i = 0; i < AXES; ++i) {
        const arm_transform_t *parent = &frames[i];
        arm_transform_t *next = &frames[i + 1];
        const joint_t *joint = &joints[i];
        float a = radians[i] * joint->axis_z;
        float c = cosf(a), s = sinf(a);
        for (int r = 0; r < 3; ++r) {
            float x = 0, y = 0, z = 0, p = parent->xyz[r];
            for (int k = 0; k < 3; ++k) {
                float v = parent->rotation[r][k];
                p += v * joint->xyz[k];
                x += v * joint->rotation[k][0];
                y += v * joint->rotation[k][1];
                z += v * joint->rotation[k][2];
            }
            next->xyz[r] = p;
            next->rotation[r][0] = c*x + s*y;
            next->rotation[r][1] = c*y - s*x;
            next->rotation[r][2] = z;
        }
    }
}

void arm_fk_chain(const float degrees[AXES], arm_transform_t frames[AXES + 1])
{
    float q[AXES];
    for (int i = 0; i < AXES; ++i) q[i] = degrees[i] * RAD;
    chain(q, frames);
}

void arm_fk(const float degrees[AXES], arm_pose_t *pose)
{
    arm_transform_t frames[AXES + 1];
    arm_fk_chain(degrees, frames);
    for (int i = 0; i < 3; ++i) pose->xyz_mm[i] = 1000 * frames[AXES].xyz[i];
    const float (*r)[3] = frames[AXES].rotation;
    float cp = sqrtf(r[0][0]*r[0][0] + r[1][0]*r[1][0]);
    pose->rpy_deg[1] = atan2f(-r[2][0], cp) / RAD;
    if (cp > 1e-6f) {
        pose->rpy_deg[0] = atan2f(r[2][1], r[2][2]) / RAD;
        pose->rpy_deg[2] = atan2f(r[1][0], r[0][0]) / RAD;
    } else {
        pose->rpy_deg[0] = 0;
        pose->rpy_deg[2] = atan2f(-r[0][1], r[1][1]) / RAD;
    }
}

static void rpy_rotation(const float rpy[3], float r[3][3])
{
    float cr = cosf(rpy[0]*RAD), sr = sinf(rpy[0]*RAD);
    float cp = cosf(rpy[1]*RAD), sp = sinf(rpy[1]*RAD);
    float cy = cosf(rpy[2]*RAD), sy = sinf(rpy[2]*RAD);
    r[0][0] = cy*cp; r[0][1] = cy*sp*sr-sy*cr; r[0][2] = cy*sp*cr+sy*sr;
    r[1][0] = sy*cp; r[1][1] = sy*sp*sr+cy*cr; r[1][2] = sy*sp*cr-cy*sr;
    r[2][0] = -sp;   r[2][1] = cp*sr;          r[2][2] = cp*cr;
}

static float dot(const float a[3], const float b[3])
{
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

// Rotation vector of R_current R_goal^T in base coordinates. Unlike Euler
// subtraction this uses the short arc across +/-180 and at gimbal lock.
static float rotation_error(const arm_transform_t *tip, const arm_transform_t *goal, float v[3])
{
    float r[3][3];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) r[i][j] = dot(tip->rotation[i], goal->rotation[j]);
    float skew[] = {r[2][1]-r[1][2], r[0][2]-r[2][0], r[1][0]-r[0][1]};
    float length = sqrtf(dot(skew, skew));
    float trace = r[0][0] + r[1][1] + r[2][2];
    float angle = atan2f(length, trace - 1);
    if (trace < 0 && length < 1e-3f) {
        // Near pi the skew part vanishes. Recover the axis from R + I.
        int k = r[0][0] > r[1][1] ? 0 : 1;
        if (r[2][2] > r[k][k]) k = 2;
        for (int i = 0; i < 3; ++i) v[i] = r[i][k] + r[k][i] + (i == k ? 2 : 0);
        float scale = copysignf(angle, dot(v, skew)) / sqrtf(dot(v, v));
        for (int i = 0; i < 3; ++i) v[i] *= scale;
    } else {
        float scale = length > 1e-6f ? angle / length : 0.5f;
        for (int i = 0; i < 3; ++i) v[i] = scale * skew[i];
    }
    return angle;
}

// E = (|p-p_goal|^2 + w^2 |log(R R_goal^T)|^2)/2. Each revolute
// Jacobian column is [axis x (tip-origin), axis], including J2's sign.
static float evaluate(arm_ik_t *ik, const float q[AXES], float gradient[AXES])
{
    arm_transform_t frames[AXES + 1];
    chain(q, frames);
    const arm_transform_t *tip = &frames[AXES];
    float dp[3], dr[3] = {0};
    for (int i = 0; i < 3; ++i) dp[i] = tip->xyz[i] - ik->goal.xyz[i];
    float angle = ik->full_pose ? rotation_error(tip, &ik->goal, dr) : 0;
    float dist2 = dot(dp, dp);
    float cost = 0.5f * (dist2 + ROT_WEIGHT * ROT_WEIGHT * angle * angle);
    for (int j = 0; j < AXES; ++j) {
        const arm_transform_t *f = &frames[j + 1];
        float a[3], d[3];
        for (int i = 0; i < 3; ++i) {
            a[i] = joints[j].axis_z * f->rotation[i][2];
            d[i] = tip->xyz[i] - f->xyz[i];
        }
        float v[] = {a[1]*d[2]-a[2]*d[1], a[2]*d[0]-a[0]*d[2], a[0]*d[1]-a[1]*d[0]};
        gradient[j] = dot(v, dp) + ROT_WEIGHT * ROT_WEIGHT * dot(a, dr);
    }
    bool solved = dist2 <= (POS_TOL_MM * 0.001f) * (POS_TOL_MM * 0.001f) && angle <= ROT_TOL_DEG * RAD;
    if (solved || cost < ik->best_cost) {
        ik->best_cost = cost;
        ik->result.error_mm = 1000 * sqrtf(dist2);
        ik->result.error_deg = angle / RAD;
        for (int i = 0; i < AXES; ++i) {
            // Roundoff in radians -> degrees must not put a limit solution outside the profile.
            ik->result.degrees[i] = fminf(axis_config[i].maximum, fmaxf(axis_config[i].minimum, q[i] / RAD));
        }
        if (solved) ik->result.status = IK_SOLVED;
    }
    return cost;
}

static float project_joint(int i, float q)
{
    return fminf(axis_config[i].maximum * RAD, fmaxf(axis_config[i].minimum * RAD, q));
}

void arm_ik_start(arm_ik_t *ik, const arm_pose_t *goal, const float seed_deg[AXES], bool full_pose)
{
    // The previous result may itself be the next seed.
    float seed[AXES];
    memcpy(seed, seed_deg, sizeof(seed));
    *ik = (arm_ik_t){.result.status = IK_INVALID, .step = 4, .best_cost = FLT_MAX, .full_pose = full_pose};
    for (int i = 0; i < 3; ++i) {
        if (!isfinite(goal->xyz_mm[i]) || fabsf(goal->xyz_mm[i]) > 1e6f ||
            (full_pose && !isfinite(goal->rpy_deg[i]))) return;
        ik->goal.xyz[i] = goal->xyz_mm[i] * 0.001f;
    }
    if (full_pose) rpy_rotation(goal->rpy_deg, ik->goal.rotation);
    for (int i = 0; i < AXES; ++i) {
        if (!isfinite(seed[i])) return;
        ik->q[i] = project_joint(i, seed[i] * RAD);
    }
    ik->result.status = IK_RUNNING;
    ik->history[0] = evaluate(ik, ik->q, ik->gradient);
}

arm_ik_status_t arm_ik_step(arm_ik_t *ik, int budget)
{
    const int window = sizeof(ik->history) / sizeof(ik->history[0]);
    while (budget > 0 && ik->result.status == IK_RUNNING) {
        --budget;
        float ceiling = 0;
        for (int i = 0; i < window; ++i) ceiling = fmaxf(ceiling, ik->history[i]);
        // Near J5 = 0 the J4 and J6 axes oppose one another. A simultaneous
        // change affects the pose very little. Increase the gradient step
        // along (0,0,0,1,0,1) there, keeping both joints within bounds.
        float wrist = 0;
        if (ik->full_pose && fabsf(ik->q[4]) < 0.14f && ik->result.iterations > 25) {
            wrist = 100.0f * (ik->gradient[3] + ik->gradient[5]);
        }
        float q[AXES], grad[AXES], cost = 0;
        bool accepted = false;
        ++ik->result.iterations;
        // Project each gradient step onto the joint bounds. Allow temporary
        // increases relative to the last step, but backtrack against the window.
        for (int attempt = 0; attempt < 20; ++attempt) {
            float slope = 0;
            for (int i = 0; i < AXES; ++i) {
                q[i] = project_joint(i, ik->q[i] - ik->step * ik->gradient[i]);
                slope += (q[i] - ik->q[i]) * ik->gradient[i];
            }
            if (wrist != 0) {
                float shift = -ik->step * wrist;
                for (int j = 3; j <= 5; j += 2) shift = project_joint(j, q[j] + shift) - q[j];
                q[3] = project_joint(3, q[3] + shift);
                q[5] = project_joint(5, q[5] + shift);
                slope += shift * (ik->gradient[3] + ik->gradient[5]);
            }
            if (slope >= 0) break;
            cost = evaluate(ik, q, grad);
            if (ik->result.status == IK_SOLVED) return IK_SOLVED;
            if (cost <= ceiling + 0.0001f * slope) {
                accepted = true;
                break;
            }
            ik->step *= 0.5f;
        }
        // XYZ alone admits many wrist postures. At a limit one of them can
        // be a local minimum. Try the four wrist bends, retaining the best
        // shoulder/elbow angles and the original (projected) J6.
        if (!ik->full_pose && ik->restarts < 4 &&
            (!accepted || ik->result.iterations >= (ik->restarts + 1) * (MAX_ITERATIONS / 5))) {
            for (int j = 0; j < 3; ++j) ik->q[j] = project_joint(j, ik->result.degrees[j] * RAD);
            for (int j = 3; j < 5; ++j) {
                bool high = ik->restarts & (1 << (j - 3));
                ik->q[j] = (high ? axis_config[j].maximum : axis_config[j].minimum) * RAD;
            }
            ++ik->restarts;
            ik->step = 4;
            memset(ik->history, 0, sizeof(ik->history));
            ik->history[ik->result.iterations % window] = evaluate(ik, ik->q, ik->gradient);
            continue;
        }
        if (!accepted || ik->result.iterations >= MAX_ITERATIONS) {
            ik->result.status = IK_NOT_CONVERGED;
            break;
        }
        // Barzilai-Borwein step size from the last displacement and gradient change.
        float ss = 0, sy = 0;
        for (int i = 0; i < AXES; ++i) {
            float s = q[i] - ik->q[i];
            ss += s*s;
            sy += s * (grad[i] - ik->gradient[i]);
        }
        ik->step = sy > 0 ? fminf(1e6f, fmaxf(0.1f, ss/sy)) : 4;
        memcpy(ik->q, q, sizeof(q));
        memcpy(ik->gradient, grad, sizeof(grad));
        ik->history[ik->result.iterations % window] = cost;
    }
    return ik->result.status;
}
