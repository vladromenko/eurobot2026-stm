#ifndef ODOM_MODEL_H
#define ODOM_MODEL_H

#include <stdbool.h>
#include <stdint.h>

enum { ODOM_END_ANGLE, ODOM_MID_ANGLE, ODOM_SE2 };

typedef struct { float x, y, yaw; } OdomPose;
typedef struct {
    float meters_per_tick[3];
    float arm_m;
    uint8_t integrator;
} OdomConfig;

extern const OdomConfig OdomBaseline;
bool OdomConfigValid(const OdomConfig *cfg);
void OdomVelocity(const OdomConfig *cfg, const int32_t tpm[3], OdomPose *velocity);
void OdomTargets(const OdomConfig *cfg, const OdomPose *velocity, int32_t tpm[3]);
int32_t OdomTickDelta(int32_t now, int32_t previous);
bool OdomDeltaPlausible(const OdomConfig *cfg, const int32_t delta[3], uint32_t dt_ms);
void OdomIntegrate(const OdomConfig *cfg, const int32_t delta[3], OdomPose *pose);

#endif
