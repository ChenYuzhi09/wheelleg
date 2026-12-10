#ifndef CUBE_AI_POLICY_PIPELINE_H
#define CUBE_AI_POLICY_PIPELINE_H

#include "cube_ai.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum { POLICY_INIT, POLICY_STOP, POLICY_RUNNING, POLICY_EMERGENCY } PolicyState;

/* Tensor buffers belong to one synchronous inference owner. The codec can be
 * shared by policies with identical input, output and action conventions. */
typedef struct {
    const CubeAi_Input *inputs;
    size_t input_count;
    const CubeAi_Output *outputs;
    size_t output_count;
    size_t action_bytes;
    bool (*encode)(const void *observation, const void *previous_action);
    bool (*decode)(void *action);
    void (*reset_history)(void *previous_action); /* Optional; defaults to zero. */
} PolicyCodec;

typedef struct {
    const CubeAi_Model *model;
    const PolicyCodec *codec;
} PolicyDefinition;

/* Initialize active to the default policy. requested is the pending switch.
 * history and scratch are disjoint, aligned buffers of action_bytes.
 * One inference owner calls Init/Step. Supply paired locks for concurrent
 * control calls. publish runs under that lock; NULL action revokes output. */
typedef struct {
    const PolicyDefinition *active, *requested;
    void *history, *scratch;
    size_t action_bytes;
    void (*lock)(void);
    void (*unlock)(void);
    void (*publish)(const void *action);
    PolicyState state;
    uint32_t generation;
    bool has_history;
} PolicyPipeline;

void Pipeline_Init(PolicyPipeline *p);
void Pipeline_SetRunning(PolicyPipeline *p, bool running);
bool Pipeline_Request(PolicyPipeline *p, const PolicyDefinition *policy);
bool Pipeline_Step(PolicyPipeline *p, const void *observation);
const PolicyDefinition *Pipeline_Active(PolicyPipeline *p);
void Pipeline_EmergencyStop(PolicyPipeline *p);
bool Pipeline_ResetEmergency(PolicyPipeline *p);
PolicyState Pipeline_State(PolicyPipeline *p);
uint32_t Pipeline_Generation(PolicyPipeline *p);
#endif
