// Native tests: link with main/arm_kinematics.c and libm. No ESP-IDF or serial device required.
#include "arm_kinematics.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static const float zero[AXES] = {0};
static const float mixed[AXES] = {15, -13, 20, 10, 24, 15};

// Reference values from independent double-precision homogeneous URDF transforms.
static void check_fk(const float q[AXES], arm_pose_t expected)
{
    arm_pose_t pose;
    arm_fk(q, &pose);
    for (int i = 0; i < 3; ++i) {
        assert(fabsf(pose.xyz_mm[i] - expected.xyz_mm[i]) < 0.001f);
        assert(fabsf(pose.rpy_deg[i] - expected.rpy_deg[i]) < 0.001f);
    }
}

static void check_gradient(bool full_pose)
{
    arm_pose_t pose;
    arm_fk(mixed, &pose);
    arm_ik_t center, plus, minus;
    float q[AXES] = {-10, 2, -3, 4, -5, 6};
    arm_ik_start(&center, &pose, q, full_pose);
    for (int i = 0; i < AXES; ++i) {
        float old = q[i];
        q[i] = old + 0.1f;
        arm_ik_start(&plus, &pose, q, full_pose);
        q[i] = old - 0.1f;
        arm_ik_start(&minus, &pose, q, full_pose);
        q[i] = old;
        float numeric = (plus.best_cost - minus.best_cost) / (0.2f * 0.01745329252f);
        assert(fabsf(numeric - center.gradient[i]) < 0.00002f);
    }
}

static void solve(arm_ik_t *ik)
{
    for (int i = 0; i < 100 && ik->result.status == IK_RUNNING; ++i) {
        int previous = ik->result.iterations;
        arm_ik_step(ik, 13);
        assert(ik->result.iterations - previous <= 13);
    }
    assert(ik->result.status != IK_RUNNING);
    for (int i = 0; i < AXES; ++i) {
        assert(ik->result.degrees[i] >= axis_config[i].minimum);
        assert(ik->result.degrees[i] <= axis_config[i].maximum);
    }
}

static void round_trip(const float q[AXES], const float seed[AXES], bool full_pose)
{
    arm_pose_t goal;
    arm_fk(q, &goal);
    arm_ik_t ik;
    arm_ik_start(&ik, &goal, seed, full_pose);
    solve(&ik);
    assert(ik.result.status == IK_SOLVED);
    arm_transform_t a[AXES+1], b[AXES+1];
    arm_fk_chain(q, a);
    arm_fk_chain(ik.result.degrees, b);
    float dist2 = 0, diff2 = 0;
    for (int i = 0; i < 3; ++i) {
        float d = a[AXES].xyz[i] - b[AXES].xyz[i];
        dist2 += d*d;
        for (int j = 0; j < 3; ++j) {
            float delta = a[AXES].rotation[i][j] - b[AXES].rotation[i][j];
            diff2 += delta*delta;
        }
    }
    // Frobenius norm of the rotation difference = sqrt(8)*sin(angle/2).
    assert(sqrtf(dist2)*1000 <= 0.2002f);
    if (full_pose) assert(2 * asinf(sqrtf(diff2 / 8)) <= 0.1501f * 0.01745329252f);
    else assert(fabsf(ik.result.degrees[5] - seed[5]) < 0.0001f);
    arm_ik_start(&ik, &goal, ik.result.degrees, full_pose);
    assert(ik.result.status == IK_SOLVED && ik.result.iterations == 0);
}

int main(void)
{
    check_fk(zero, (arm_pose_t){{5.725102f,355.476667f,336.814790f},{-90,0,0}});
    check_fk((float[]){0,25,0,0,0,0}, (arm_pose_t){{5.725100f,429.024176f,201.016281f},{-115,0,0}});
    check_fk(mixed, (arm_pose_t){{77.412309f,310.540359f,329.214357f},{-73.315508f,4.442784f,-9.442693f}});
    check_fk((float[]){0,0,0,0,0,10}, (arm_pose_t){{5.725102f,355.476667f,336.814790f},{-90,10,0}});
    for (int mode = 0; mode <= 1; ++mode) {
        check_gradient(mode);
        round_trip(zero, zero, mode);
        round_trip(mixed, zero, mode);
        round_trip((float[]){-30,20,1,-27,-25,-30}, mixed, mode);
        for (int mask = 0; mask < (1 << AXES); ++mask) {
            float q[AXES];
            for (int i = 0; i < AXES; ++i) q[i] = mask & (1<<i) ? axis_config[i].maximum : axis_config[i].minimum;
            round_trip(q, zero, mode);
        }
    }
    arm_pose_t goal;
    arm_fk(zero, &goal);
    goal.rpy_deg[0] += 360;
    arm_ik_t ik;
    arm_ik_start(&ik, &goal, zero, true);
    assert(ik.result.status == IK_SOLVED);
    goal.rpy_deg[0] -= 180;
    arm_ik_start(&ik, &goal, zero, true);
    assert(ik.result.status == IK_RUNNING && ik.result.error_deg > 179.99f);
    goal.xyz_mm[2] = 999;
    arm_ik_start(&ik, &goal, (float[]){100,-180,20,30,100,90}, false);
    solve(&ik);
    assert(ik.result.status == IK_NOT_CONVERGED && ik.result.error_mm > 100);
    goal.xyz_mm[2] = NAN;
    arm_ik_start(&ik, &goal, zero, true);
    assert(arm_ik_step(&ik, 1) == IK_INVALID);
    puts("FK, gradient, IK round trips, bounds and failure cases passed.");
}
