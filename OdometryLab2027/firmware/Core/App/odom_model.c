#include "odom_model.h"
#include <math.h>

#define TAU 6.2831853071795864769f
#define COS30 0.8660254037844386468f
#define BASE_SCALE (TAU * 0.03f / 86016.0f)

const OdomConfig OdomBaseline = {{BASE_SCALE, BASE_SCALE, BASE_SCALE}, 0.1075f, ODOM_END_ANGLE};

bool OdomConfigValid(const OdomConfig *cfg)
{
    for (unsigned i = 0; i < 3; ++i)
        if (!(cfg->meters_per_tick[i] >= 0.5e-6f && cfg->meters_per_tick[i] <= 6e-6f))
            return false;
    return cfg->arm_m >= 0.04f && cfg->arm_m <= 0.3f && cfg->integrator <= ODOM_SE2;
}

static OdomPose FromWheels(const OdomConfig *cfg, const float s[3])
{
    return (OdomPose){
        (s[1] - s[0]) / (2.0f * COS30),
        (2.0f * s[2] - s[0] - s[1]) / 3.0f,
        -(s[0] + s[1] + s[2]) / (3.0f * cfg->arm_m)
    };
}

void OdomVelocity(const OdomConfig *cfg, const int32_t tpm[3], OdomPose *velocity)
{
    float s[3];
    for (unsigned i = 0; i < 3; ++i)
        s[i] = tpm[i] * cfg->meters_per_tick[i] / 60.0f;
    *velocity = FromWheels(cfg, s);
}

void OdomTargets(const OdomConfig *cfg, const OdomPose *velocity, int32_t tpm[3])
{
    float rotation = cfg->arm_m * velocity->yaw;
    float s[] = {-COS30 * velocity->x - 0.5f * velocity->y - rotation,
                  COS30 * velocity->x - 0.5f * velocity->y - rotation,
                  velocity->y - rotation};
    for (unsigned i = 0; i < 3; ++i)
        tpm[i] = (int32_t)(60.0f * s[i] / cfg->meters_per_tick[i]);
}

int32_t OdomTickDelta(int32_t now, int32_t previous)
{
    uint32_t delta = (uint32_t)now - (uint32_t)previous;
    return delta <= INT32_MAX ? (int32_t)delta : -1 - (int32_t)(UINT32_MAX - delta);
}

bool OdomDeltaPlausible(const OdomConfig *cfg, const int32_t delta[3], uint32_t dt_ms)
{
    if (dt_ms == 0 || dt_ms > 250)
        return false;
    for (unsigned i = 0; i < 3; ++i)
        if (fabsf((float)delta[i]) * cfg->meters_per_tick[i] > 0.003f + 0.002f * dt_ms)
            return false;
    return true;
}

void OdomIntegrate(const OdomConfig *cfg, const int32_t delta[3], OdomPose *pose)
{
    float s[3];
    for (unsigned i = 0; i < 3; ++i)
        s[i] = cfg->meters_per_tick[i] * delta[i];
    OdomPose local = FromWheels(cfg, s);
    float half = 0.5f * local.yaw;
    float heading = pose->yaw + (cfg->integrator == ODOM_END_ANGLE ? local.yaw : half);
    float scale = cfg->integrator == ODOM_SE2 && fabsf(half) > 1e-4f ? sinf(half) / half : 1.0f;
    float c = cosf(heading), sn = sinf(heading);
    pose->x += scale * (c * local.x - sn * local.y);
    pose->y += scale * (sn * local.x + c * local.y);
    pose->yaw += local.yaw;
    if (pose->yaw > TAU || pose->yaw < -TAU)
        pose->yaw = fmodf(pose->yaw, TAU);
}
