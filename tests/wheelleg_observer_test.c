#include "wheelleg_policy_io.h"
#include <assert.h>

/* Captured from the original observer before moving the training layout. */
static float expected[ACTOR_DIM] = {
    100, -100, 1, 5, 1.5f, -1, 0, 1, 0, -1,
    2.82862377f, 2.98519754f, -3.98519754f, -5.82862377f, 0, 0,
    20, 0.4f, -0.5f, 20, 0.1f, -0.2f,
    0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 5, 6
};
static CubeAi_Status init(void) { return CUBE_AI_OK; }
static CubeAi_Status run(const CubeAi_Input *in, size_t ni, const CubeAi_Output *out, size_t no)
{
    assert(ni == 1 && no == 1);
    const float *observation = in->data;
    for (size_t i = 0; i < ACTOR_DIM; ++i) assert(observation[i] == expected[i]);
    for (size_t i = 0; i < ACTION_DIM; ++i) ((float *)out->data)[i] = (float)i + 1;
    return CUBE_AI_OK;
}
static const size_t ib[] = {ACTOR_DIM * sizeof(float)}, ob[] = {ACTION_DIM * sizeof(float)};
static const CubeAi_ModelInfo info = {.input_count = 1, .output_count = 1,
                                      .input_bytes = ib, .output_bytes = ob};
const CubeAi_Model CUBE_AI_DEFAULT_MODEL = {init, run, &info};

int main(void)
{
    float history[ACTION_DIM] = {0}, scratch[ACTION_DIM];
    PolicyPipeline p = {.active = &Policy_Default, .history = history,
                        .scratch = scratch, .action_bytes = sizeof history};
    const float cmd[] = {150, -200, 1}, gyro[] = {3, -2, 0}, gravity[] = {1, 0, -1};
    const float pos[] = {1, 2, 3, 4, 5, 6}, vel[] = {400, 4, 5, -300, 1, 2};
    const float tail[] = {0, 1, 2, 3, 4, 5, 6};
    PolicyFrame frame = {.height = 3, .command = cmd, .gyro = gyro, .gravity = gravity,
                         .position = pos, .velocity = vel, .tail = tail};
    Pipeline_Init(&p);
    Pipeline_SetRunning(&p, true);
    for (unsigned i = 0; i < 2; ++i) {
        assert(WheellegPolicy_Step(&p, &frame));
        for (size_t joint = 0; joint < ACTION_DIM; ++joint) expected[22 + joint] = (float)joint + 1;
    }
}
