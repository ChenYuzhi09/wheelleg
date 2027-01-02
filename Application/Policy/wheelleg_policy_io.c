#include "wheelleg_policy_io.h"
#include <string.h>

#define GYRO_FRAME_COMMAND RM_GYRO_FRAME_COMMAND
#define NORMAL_FLAG_IDX RM_NORMAL_FLAG_IDX
#define CMD_LIMIT RM_CMD_LIMIT
#define HEIGHT_SCALE RM_HEIGHT_SCALE
#define HEIGHT_LIMIT RM_HEIGHT_LIMIT
#define ANG_VEL_SCALE RM_ANG_VEL_SCALE
#define JOINT_VEL_SCALE RM_JOINT_VEL_SCALE
#define SENSOR_POS_LIMIT RM_SENSOR_POS_LIMIT
#define SENSOR_VEL_LIMIT RM_SENSOR_VEL_LIMIT
#define PREVIOUS_ACTION_LIMIT RM_PREVIOUS_ACTION_LIMIT
#define GYRO_BODY_VELOCITY_OBSERVATION RM_GYRO_BODY_VELOCITY_OBSERVATION

enum { COMMAND, HEIGHT, GYRO, GRAVITY, POSITION, VELOCITY, TAIL };

static const PolicyField fields[] = {
    {COMMAND, 3, 1, true, -CMD_LIMIT, CMD_LIMIT, NULL, NULL},
    {HEIGHT, 1, HEIGHT_SCALE, true, 0, HEIGHT_LIMIT, NULL, NULL},
    {GYRO, 3, ANG_VEL_SCALE, true, -SENSOR_POS_LIMIT, SENSOR_POS_LIMIT, NULL, NULL},
    {GRAVITY, 3, 1, true, -SENSOR_POS_LIMIT, SENSOR_POS_LIMIT, NULL, NULL},
    {POSITION, 4, 1, true, -SENSOR_POS_LIMIT, SENSOR_POS_LIMIT, rm_hip_default_position_rad, rm_motor_direction},
    {.source = POLICY_ZEROS, .count = 2, .scale = 1},
    {VELOCITY, 6, JOINT_VEL_SCALE, true, -SENSOR_VEL_LIMIT, SENSOR_VEL_LIMIT, NULL, rm_motor_direction},
    {POLICY_PREVIOUS_ACTION, 6, 1, true, -PREVIOUS_ACTION_LIMIT, PREVIOUS_ACTION_LIMIT, NULL, NULL},
    {.source = TAIL, .count = 7, .scale = 1},
};

static _Alignas(32) float observation[ACTOR_DIM];
static _Alignas(32) float raw_action[ACTION_DIM];
static const CubeAi_Input input = {observation, sizeof observation};
static const CubeAi_Output output = {raw_action, sizeof raw_action};

static bool encode(const void *sample, const void *previous)
{
    return PolicyObserver_Build(observation, ACTOR_DIM, sample, (PolicySignal){previous, ACTION_DIM},
                                fields, sizeof fields / sizeof fields[0]);
}

static bool decode(void *action)
{
    return PolicyActions_Decode(action, ACTION_DIM, (PolicySignal){raw_action, ACTION_DIM}, NULL);
}

const PolicyCodec Policy_WheellegCodec = {
    .inputs = &input, .input_count = 1, .outputs = &output, .output_count = 1,
    .action_bytes = ACTION_DIM * sizeof(float), .encode = encode, .decode = decode,
};
#ifdef CUBE_AI_DEFAULT_MODEL
const PolicyDefinition Policy_Default = {&CUBE_AI_DEFAULT_MODEL, &Policy_WheellegCodec};
#endif

void Wheelleg_NormalTail(float tail[7])
{
    memset(tail, 0, 7 * sizeof(float));
    tail[0] = 1.0f;
}

void Wheelleg_GyroTail(float tail[7], float speed, float heading, float yaw)
{
    float joint = -yaw;
    if (GYRO_FRAME_COMMAND) {
        if (speed > 0.0f) joint += heading;
        heading = 0.0f;
    }
    tail[0] = 0.0f;
    tail[1] = 1.0f;
    tail[2] = speed;
    tail[3] = sinf(heading);
    tail[4] = cosf(heading);
    tail[5] = sinf(joint);
    tail[6] = cosf(joint);
}

void Wheelleg_JumpTail(float tail[7], float scaled_target, float state_time)
{
    memset(tail, 0, 7 * sizeof(float));
    tail[4] = 1.0f;
    tail[5] = scaled_target;
    tail[6] = state_time;
}

bool WheellegPolicy_Step(PolicyPipeline *pipeline, const PolicyFrame *frame)
{
    const float *command = frame->command;
#if !GYRO_BODY_VELOCITY_OBSERVATION
    float gyro_command[3] = {0};
    if (frame->tail[1] > 0.5f) {
        gyro_command[2] = command[2];
        command = gyro_command;
    }
#endif
    const PolicySignal signals[] = {
        [COMMAND] = {command, 3}, [HEIGHT] = {&frame->height, 1},
        [GYRO] = {frame->gyro, 3}, [GRAVITY] = {frame->gravity, 3},
        [POSITION] = {frame->position, 6}, [VELOCITY] = {frame->velocity, 6},
        [TAIL] = {frame->tail, 7},
    };
    const PolicyObservation sample = {signals, sizeof signals / sizeof signals[0]};
    return Pipeline_Step(pipeline, &sample);
}
