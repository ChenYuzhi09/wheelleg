#include "Policy_Task.h"
#include "model_constants.h"
#include <assert.h>
#include <string.h>

/* Include the production task translation unit to exercise static RunPolicy(). */
#include "../Application/Task/Src/Policy_Task.c"

static float captured[ACTOR_DIM];
static float model_action[ACTION_DIM] = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, -6.0f};

static CubeAi_Status fake_init(void) { return CUBE_AI_OK; }
static CubeAi_Status fake_run(const CubeAi_Input *in, size_t ni, const CubeAi_Output *out, size_t no)
{
    assert(ni == 1 && no == 1);
    memcpy(captured, in->data, sizeof captured);
    memcpy(out->data, model_action, sizeof model_action);
    return CUBE_AI_OK;
}
static const size_t in_bytes[] = {ACTOR_DIM * sizeof(float)};
static const size_t out_bytes[] = {ACTION_DIM * sizeof(float)};
static const CubeAi_ModelInfo model_info = {.input_count = 1, .output_count = 1,
    .input_bytes = in_bytes, .output_bytes = out_bytes};
const CubeAi_Model rl_policy_model = {fake_init, fake_run, &model_info};

Remote_Info_Typedef remote_ctrl;
INS_Info_Typedef INS_Info;
TickType_t policy_test_tick;
void vTaskDelayUntil(TickType_t *wake, TickType_t period) { policy_test_tick += period; *wake = policy_test_tick; }
bool Comm_ReadPolicyState(Chassis_Mode_e *mode) { if (mode) *mode = Chassis_Follow; return false; }
bool Comm_CanResetPolicy(void) { return false; }
bool Detect_IsFallen(void) { return false; }
bool INS_ReadValid(float gyro[3], float gravity[3], float accel[3])
{
    memcpy(gyro, INS_Info.Gyro, sizeof INS_Info.Gyro);
    memcpy(gravity, INS_Info.Gravity, sizeof INS_Info.Gravity);
    memcpy(accel, INS_Info.Accel, sizeof INS_Info.Accel);
    return true;
}
void Control_ReadDrivePlan(float *load, float *limit_mps, float *cut_loss)
{
    *load = 0.0f; *limit_mps = POLICY_MAX_VX_MPS; *cut_loss = 0.0f;
}
bool Control_ReadJointFeedback(float position[ACTION_DIM], float velocity[ACTION_DIM])
{
    memset(position, 0, ACTION_DIM * sizeof(float));
    memset(velocity, 0, ACTION_DIM * sizeof(float));
    return true;
}
bool Control_ReadJumpFeedback(Control_JumpFeedback_t *fb) { (void)fb; return false; }
void Control_SelfRightRequest(void) {}
void Control_SelfRightStop(void) {}
bool Control_SelfRightActive(void) { return false; }
SelfRightStage_e Control_SelfRightStage(void) { return SR_OFF; }

static void test_run_policy_jump_course(void)
{
    Pipeline_Init(&pipeline);
    Pipeline_SetRunning(&pipeline, true);
    const float position[6] = {-1.8286236f, -0.9851977f, -0.9851977f, -1.8286236f, 0.0f, 0.0f};
    const float velocity[6] = {0};
    const float command[3] = {0.5f, 0.0f, 0.0f}; /* Below pitch-trim vx window. */
    const float gyro[3] = {0};
    const float gravity[3] = {0, 0, -1};
    float tail[7];
    Wheelleg_NormalTail(tail);
    PolicyFrame frame = {
        .height = .22f, .command = command, .gyro = gyro, .gravity = gravity,
        .position = position, .velocity = velocity, .tail = tail,
    };

    model_action[0] = 1.0f; model_action[1] = 2.0f;
    model_action[2] = 3.0f; model_action[3] = 4.0f;
    model_action[4] = 10.0f; model_action[5] = 20.0f;
    policy_yaw = 0.5f;
    jump_course = (JumpCourse){.straight = true, .heading = 0.0f, .trim_s = 0.0f};

    /* Ground phase: wheel mean is -5, yaw feedback is saturated to +0.4. */
    policy_jump.phase = Jump_Crouch;
    assert(RunPolicy(&frame) == CUBE_AI_OK);
    assert(fabsf(Policy_Info.action[0] - 1.0f) < 1e-5f);
    assert(fabsf(Policy_Info.action[3] - 4.0f) < 1e-5f);
    assert(fabsf(Policy_Info.action[4] - (-4.6f)) < 1e-5f);
    assert(fabsf(Policy_Info.action[5] - 5.4f) < 1e-5f);

    /* 2A2: Flight keeps the raw model wheel actions instead of symmetrizing them. */
    policy_jump.phase = Jump_Flight;
    assert(RunPolicy(&frame) == CUBE_AI_OK);
    assert(Policy_Info.action[4] == 10.0f && Policy_Info.action[5] == 20.0f);

    /* Non-straight jumps do not apply the straight-course wheel correction. */
    policy_jump.phase = Jump_Crouch;
    jump_course.straight = false;
    assert(RunPolicy(&frame) == CUBE_AI_OK);
    assert(Policy_Info.action[4] == 10.0f && Policy_Info.action[5] == 20.0f);
}


static float test_random(uint32_t *state)
{
    *state = *state * 1664525u + 1013904223u;
    return (float)(*state >> 8) / 8388608.0f - 1.0f; /* [-1, 1] */
}

static void test_model_contract_parity(void)
{
    _Static_assert(POLICY_HEIGHT_DEFAULT_M == 0.20f, "2C keeps 0.20 m default height");
    _Static_assert(POLICY_HEIGHT_MAX_M == 0.38f, "2C keeps 0.38 m height limit");

    /* Nominal and jump soft-PD hip torques match exact linear PD formula in unsaturated region. */
    uint32_t state = 0x12345678u;
    for (unsigned mode = 0; mode < 2U; ++mode) {
        const bool soft = mode == 1U;
        const float kp = soft ? HIP_SOFT_KP : HIP_KP;
        const float kd = soft ? HIP_SOFT_KD : HIP_KD;
        for (unsigned n = 0; n < 256U; ++n) {
            float action[ACTION_DIM], position[ACTION_DIM], velocity[ACTION_DIM], torque[ACTION_DIM];
            for (unsigned i = 0; i < ACTION_DIM; ++i) {
                action[i] = 0.05f * test_random(&state);
                velocity[i] = 0.2f * test_random(&state);
            }
            for (unsigned i = 0; i < 4; ++i) position[i] = rm_hip_default_position_rad[i];
            Wheelleg_MotorTorqueMode(torque, action, position, velocity, soft);
            for (unsigned i = 0; i < 4; ++i) {
                const float target = rm_hip_default_position_rad[i] + action[i] * rm_motor_direction[i] * HIP_POSITION_SCALE;
                const float expected = kp * (target - position[i]) - kd * velocity[i];
                assert(fabsf(torque[i] - expected) < 1e-5f);
            }
        }
    }

    /* Explicit 2C override: hip 0 target clamps to +pi rather than RM limit (+2.984513...). */
    {
        const float action[ACTION_DIM] = {20.0f, 0, 0, 0, 0, 0};
        const float position[ACTION_DIM] = {3.0f, 0, 0, 0, 0, 0};
        const float velocity[ACTION_DIM] = {0};
        float torque[ACTION_DIM];
        Wheelleg_MotorTorque(torque, action, position, velocity);
        const float expected = RM_HIP_KP * (3.141592653589793f - 3.0f);
        assert(fabsf(torque[0] - expected) < 1e-5f);
    }

    /* Observation codec parity for Normal, Gyro and Jump tails with zero initial history. */
    float history[ACTION_DIM] = {0}, scratch[ACTION_DIM] = {0};
    PolicyPipeline p = {
        .active = &Policy_Default, .history = history, .scratch = scratch,
        .action_bytes = sizeof scratch,
    };
    Pipeline_Init(&p);
    Pipeline_SetRunning(&p, true);
    const float command[3] = {0.8f, -0.2f, 0.3f};
    const float gyro[3] = {0.2f, -0.3f, 0.4f};
    const float gravity[3] = {0.1f, -0.2f, -0.97f};
    const float position[6] = {-1.7f, -1.1f, -0.8f, -2.0f, 0.3f, -0.4f};
    const float velocity[6] = {1, -2, 3, -4, 5, -6};
    float tail[7];

    for (unsigned mode = 0; mode < 3U; ++mode) {
        if (mode == 0U) Wheelleg_NormalTail(tail);
        else if (mode == 1U) Wheelleg_GyroTail(tail, 0.2f, 0.3f, 0.4f);
        else Wheelleg_JumpTail(tail, 0.0f, 0.0f);
        PolicyFrame frame = {
            .height = 0.2f, .command = command, .gyro = gyro, .gravity = gravity,
            .position = position, .velocity = velocity, .tail = tail,
        };
        memset(history, 0, sizeof history);
        p.has_history = false;
        assert(WheellegPolicy_Step(&p, &frame));
        for (unsigned k = 0; k < 7U; ++k)
            assert(fabsf(captured[28U + k] - tail[k]) < 1e-6f);
        assert(fabsf(captured[3] - frame.height * RM_HEIGHT_SCALE) < 1e-6f);
        assert(fabsf(captured[16] - velocity[0] * rm_motor_direction[0] * RM_JOINT_VEL_SCALE) < 1e-5f);
    }
}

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
    PolicyPipeline local_pipeline = {
        .active = &Policy_Default, .history = history, .scratch = scratch,
        .action_bytes = sizeof scratch,
    };
    Pipeline_Init(&local_pipeline);
    Pipeline_SetRunning(&local_pipeline, true);
    PolicyFrame frame = {
        .height = .22f, .command = command, .gyro = zeros, .gravity = gravity,
        .position = rm_hip_default_position_rad, .velocity = zeros, .tail = tail,
    };

    Wheelleg_JumpTail(tail, 0.0f, 0.0f);
    assert(WheellegPolicy_Step(&local_pipeline, &frame));
    assert(fabsf(captured[0] - 1.5f) < 1e-6f);
    assert(captured[15] == 0.0f && captured[32] == 1.0f && captured[33] == 0.0f);
    assert(captured[34] == 0.0f && captured[33] == 0.0f);
    assert(fabsf(captured[3] - 1.1f) < 1e-5f);

    Wheelleg_NormalTail(tail);
    assert(WheellegPolicy_Step(&local_pipeline, &frame));
    assert(captured[15] == 0 && captured[28] == 1 && captured[32] == 0);

    Wheelleg_GyroTail(tail, .1f, 0, 0);
    assert(WheellegPolicy_Step(&local_pipeline, &frame));
    assert(captured[15] == 0 && captured[29] == 1 && captured[28] == 0);

    test_run_policy_jump_course();
    test_model_contract_parity();
    return 0;
}
