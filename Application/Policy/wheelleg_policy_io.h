#ifndef WHEELLEG_POLICY_IO_H
#define WHEELLEG_POLICY_IO_H

#include "policy_io.h"
#include "wheelleg_chassis.h"

#define ACTOR_DIM 35

/* One sensor/command snapshot. Arrays are borrowed for the synchronous step. */
typedef struct {
    float height;
    const float *command, *gyro, *gravity; /* 3 values each */
    const float *position, *velocity;      /* 6 values each */
    const float *tail;                    /* 7 mode features */
} PolicyFrame;

bool WheellegPolicy_Step(PolicyPipeline *pipeline, const PolicyFrame *frame);

extern const PolicyCodec Policy_WheellegCodec;
extern const PolicyDefinition Policy_Default;


#endif
