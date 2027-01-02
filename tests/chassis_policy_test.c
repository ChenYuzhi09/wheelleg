#include "Policy_Task.h"
#include "Task_Config.h"
#include "cmsis_os.h"
#include "Comm_Task.h"
#include "Control_Task.h"
#include "Detect_Task.h"
#include "INS_Task.h"
#include "remote_control.h"
#include <stdlib.h>
#include <assert.h>
#include <math.h>

Remote_Info_Typedef remote_ctrl;
INS_Info_Typedef INS_Info;
static bool imu_ok = true;
static unsigned calls_at_imu_fail;
bool INS_ReadValid(float gyro[3], float gravity[3], float accel[3])
{
    memcpy(gyro, INS_Info.Gyro, sizeof INS_Info.Gyro);
    memcpy(gravity, INS_Info.Gravity, sizeof INS_Info.Gravity);
    memcpy(accel, INS_Info.Accel, sizeof INS_Info.Accel);
    return imu_ok;
}
static bool armed;
bool Comm_ReadPolicyState(Chassis_Mode_e *mode)
{
    if (mode) *mode = Chassis_Follow;
    return armed;
}
bool Detect_IsFallen(void) { return false; }
void Control_ReadDrivePlan(float *load, float *limit_mps, float *cut_loss)
{
    *load = 0.0f;
    *limit_mps = POLICY_MAX_VX_MPS;
    *cut_loss = 0.0f;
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
uint32_t policy_test_tick;
static bool disarmed;
bool Comm_CanResetPolicy(void) { return disarmed; }

static unsigned calls;
static bool interrupt_run;
static bool invalid_output;
static float last_expected[ACTION_DIM];
static float last_prev0;
static CubeAi_Status init_ok(void) { return CUBE_AI_OK; }
static CubeAi_Status infer(const CubeAi_Input *in, size_t ni, const CubeAi_Output *out, size_t no)
{
    assert(ni == 1 && no == 1);
    ++calls;
    const float *obs = in->data;
    float *action = out->data;
    last_prev0 = obs[22];
    for (size_t i = 0; i < ACTION_DIM; ++i) {
        action[i] = obs[0] + obs[22] + (float)i;
        last_expected[i] = action[i];
    }
    if (invalid_output) action[ACTION_DIM - 1] = NAN;
    if (interrupt_run) Policy_EmergencyStop();
    return CUBE_AI_OK;
}
static const size_t input_bytes[] = {ACTOR_DIM * sizeof(float)};
static const size_t output_bytes[] = {ACTION_DIM * sizeof(float)};
static const CubeAi_ModelInfo info = {.input_count = 1, .output_count = 1,
    .input_bytes = input_bytes, .output_bytes = output_bytes};
const CubeAi_Model CUBE_AI_DEFAULT_MODEL = {.init = init_ok, .run = infer, .info = &info};
const CubeAi_Model alternate_model = {.init = init_ok, .run = infer, .info = &info};
static const PolicyDefinition other = {&alternate_model, &Policy_WheellegCodec};

static void assert_expected_action(const float action[ACTION_DIM])
{
    for (size_t i = 0; i < ACTION_DIM; ++i)
        assert(fabsf(action[i] - last_expected[i]) < 1e-6f);
}

/* At each yield the real task has finished one full policy cycle. */
void vTaskDelayUntil(TickType_t *wake, TickType_t period)
{
    static unsigned cycle;
    static uint32_t before_stop;
    static float first_action0;
    float action[ACTION_DIM];
    assert(period == pdMS_TO_TICKS(POLICY_PERIOD_MS));
    switch (++cycle) {
    case 1:
        assert(Policy_GetState() == POLICY_STOP && calls == 0);
        armed = true;
        break;
    case 2:
        assert(calls == 1 && Policy_ReadLatestAction(action));
        assert_expected_action(action);
        assert(last_prev0 == 0.0f);
        /* main's power planner ramps vx from standstill rather than jumping. */
        assert(Policy_Info.command[0] > 0.0f && Policy_Info.command[0] < POLICY_MAX_VX_MPS);
        first_action0 = action[0];
        break;
    case 3:
        assert(Policy_ReadLatestAction(action));
        assert_expected_action(action);
        assert(last_prev0 == first_action0); /* final post-processed action feeds history */
        policy_test_tick += POLICY_ACTION_TIMEOUT_MS;
        assert(!Policy_ReadLatestAction(action));
        assert(Policy_RequestSwitch(&other));
        break;
    case 4:
        assert(Policy_GetActive() == &other);
        assert(Policy_ReadLatestAction(action));
        assert_expected_action(action);
        assert(last_prev0 == 0.0f); /* switching policy resets previous_action history */
        Policy_Info.torque[0] = 3;
        before_stop = Policy_GetGeneration();
        interrupt_run = true;
        break;
    case 5:
        assert(Policy_GetState() == POLICY_EMERGENCY && Policy_GetGeneration() != before_stop);
        for (unsigned i = 0; i < ACTION_DIM; ++i) {
            assert(Policy_Info.action[i] == 0 && Policy_Info.previous_action[i] == 0);
            assert(Policy_Info.torque[i] == 0);
        }
        assert(!Policy_ReadLatestAction(action) && !Policy_RequestSwitch(&Policy_Default));
        assert(!Policy_ResetEmergency());
        break;
    case 6:
        assert(calls == 4 && Policy_GetState() == POLICY_EMERGENCY);
        armed = false;
        disarmed = true;
        assert(Policy_ResetEmergency());
        break;
    case 7:
        assert(Policy_GetState() == POLICY_STOP);
        interrupt_run = false;
        armed = true;
        break;
    case 8:
        assert(Policy_ReadLatestAction(action));
        assert_expected_action(action);
        assert(last_prev0 == 0.0f);
        invalid_output = true;
        break;
    case 9:
        assert(Policy_GetState() == POLICY_EMERGENCY && !Policy_ReadLatestAction(action));
        calls_at_imu_fail = calls;
        invalid_output = false;
        imu_ok = false;
        armed = false;
        disarmed = true;
        break;
    case 10:
        assert(Policy_GetState() == POLICY_EMERGENCY);
        assert(Policy_ResetEmergency());
        armed = true;
        disarmed = false;
        break;
    case 11:
        assert(Policy_GetState() == POLICY_STOP);
        assert(!Policy_ReadLatestAction(action));
        assert(calls == calls_at_imu_fail); /* IMU invalid blocks inference and self-right start */
        exit(EXIT_SUCCESS);
    default:
        abort();
    }
    policy_test_tick += period;
    *wake = policy_test_tick;
}

int main(void)
{
    remote_ctrl.DT7_rc.ch[3] = 660;
    Policy_Task(NULL);
    return EXIT_FAILURE;
}
