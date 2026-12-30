#include "Policy_Task.h"
#include <assert.h>

static float captured[ACTOR_DIM];

static CubeAi_Status fake_init(void) { return CUBE_AI_OK; }
static CubeAi_Status fake_run(const CubeAi_Input *in, size_t ni, const CubeAi_Output *out, size_t no)
{
    assert(ni == 1 && no == 1);
    for (size_t i = 0; i < ACTOR_DIM; ++i) captured[i] = ((const float *)in->data)[i];
    for (size_t i = 0; i < ACTION_DIM; ++i) ((float *)out->data)[i] = 0.0f;
    return CUBE_AI_OK;
}
static const size_t in_bytes[] = {ACTOR_DIM * sizeof(float)};
static const size_t out_bytes[] = {ACTION_DIM * sizeof(float)};
static const CubeAi_ModelInfo model_info = {.input_count = 1, .output_count = 1,
    .input_bytes = in_bytes, .output_bytes = out_bytes};
const CubeAi_Model CUBE_AI_DEFAULT_MODEL = {fake_init, fake_run, &model_info};

int main(void) {
    JumpCourse course;
    float act[6]={1,2,-3,-4,5,-6};
    float cmd[3]={1.5f,0,0};
    JumpCourse_Begin(&course,3.14f,0);
    assert(fabsf(JumpCourse_Error(&course,-3.14f))<.004f);
    cmd[2]=2.7f;
    JumpCourse_Command(&course,Jump_Crouch,3.14f,cmd);
    assert(cmd[2]==0);
    JumpCourse_Action(&course,Jump_Crouch,3.14f,0,1.5f,act);
    /* JumpCourse_Action keeps hip actions intact and stabilizes only wheel yaw. */
    assert(act[0]==1 && act[1]==2 && act[2]==-3 && act[3]==-4);
    assert(fabsf(act[4]-act[5]-11)<1e-5f);
    JumpCourse_Action(&course,Jump_Flight,2,1,1.5f,act);
    assert(act[4]==-act[5]);
    cmd[2]=.6f;
    JumpCourse_Command(&course,Jump_Land,3.14f,cmd);
    assert(cmd[2]==.6f && !course.straight);
    JumpCourse_Begin(&course,0,1);
    assert(!course.straight);

    const float zeros[6] = {0};
    const float gravity[3] = {0, 0, -1};
    const float command[3] = {1.5f, 0.0f, 0.0f};
    float tail[7], history[ACTION_DIM] = {0}, scratch[ACTION_DIM] = {0};
    PolicyPipeline pipeline = {
        .active = &Policy_Default, .history = history, .scratch = scratch,
        .action_bytes = sizeof scratch,
    };
    Pipeline_Init(&pipeline);
    Pipeline_SetRunning(&pipeline, true);
    PolicyFrame frame = {
        .height = .22f, .command = command, .gyro = zeros, .gravity = gravity,
        .position = hip_default_position_rad, .velocity = zeros, .tail = tail,
    };

    Wheelleg_JumpTail(tail, 0.0f, .2f);
    assert(WheellegPolicy_Step(&pipeline, &frame));
    assert(fabsf(captured[0] - 1.5f) < 1e-6f);
    assert(captured[15] == 0.0f && captured[32] == 1.0f && captured[33] == 0.0f);
    assert(fabsf(captured[34] - .2f) < 1e-5f);
    assert(fabsf(captured[3] - 1.1f) < 1e-5f);

    Wheelleg_NormalTail(tail);
    assert(WheellegPolicy_Step(&pipeline, &frame));
    assert(captured[15] == 0 && captured[28] == 1 && captured[32] == 0);

    Wheelleg_GyroTail(tail, .1f, 0, 0);
    assert(WheellegPolicy_Step(&pipeline, &frame));
    assert(captured[15] == 0 && captured[29] == 1 && captured[28] == 0);
    return 0;
}
