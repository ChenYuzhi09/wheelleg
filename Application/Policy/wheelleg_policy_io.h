#ifndef WHEELLEG_POLICY_IO_H
#define WHEELLEG_POLICY_IO_H

#include "policy_io.h"
#include "wheelleg_chassis.h"

#define ACTOR_DIM RM_ACTOR_DIM

/* One sensor/command snapshot. Arrays are borrowed for the synchronous step. */
typedef struct {
    float height;
    const float *command, *gyro, *gravity; /* 3 values each */
    const float *position, *velocity;      /* 6 values each */
    const float *tail;                    /* 7 mode features */
} PolicyFrame;

bool WheellegPolicy_Step(PolicyPipeline *pipeline, const PolicyFrame *frame);
void Wheelleg_NormalTail(float tail[7]);
void Wheelleg_GyroTail(float tail[7], float speed, float heading, float yaw);
void Wheelleg_JumpTail(float tail[7], float scaled_target, float state_time);

extern const PolicyCodec Policy_WheellegCodec;
#ifdef CUBE_AI_DEFAULT_MODEL
extern const PolicyDefinition Policy_Default;
#endif


#endif
