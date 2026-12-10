#include "policy_io.h"
#include <assert.h>
#include <math.h>

static const PolicyField fields[] = {
    {.source = 0, .count = 1, .scale = 2},
    {.source = POLICY_PREVIOUS_ACTION, .count = 2, .scale = 1},
};
static const PolicyActionChannel channels[] = {{1, -1, 2}, {0, 1, 0}};
static _Alignas(32) float observation[3];
static _Alignas(32) float raw_action[2];
static const CubeAi_Input input = {observation, sizeof observation};
static const CubeAi_Output output = {raw_action, sizeof raw_action};

static bool encode(const void *sample, const void *previous)
{
    return PolicyObserver_Build(observation, 3, sample, (PolicySignal){previous, 2},
                                fields, sizeof fields / sizeof fields[0]);
}

static bool decode(void *action)
{
    return PolicyActions_Decode(action, 2, (PolicySignal){raw_action, 2}, channels);
}

static const PolicyCodec io = {
    .inputs = &input, .input_count = 1, .outputs = &output, .output_count = 1,
    .action_bytes = 2 * sizeof(float), .encode = encode, .decode = decode,
};

static CubeAi_Status init(void) { return CUBE_AI_OK; }
static CubeAi_Status run(const CubeAi_Input *inputs, size_t ni, const CubeAi_Output *outputs, size_t no)
{
    assert(ni == 1 && no == 1);
    const float *obs = inputs[0].data;
    float *raw = outputs[0].data;
    raw[0] = obs[0] + obs[1];
    raw[1] = obs[2];
    return CUBE_AI_OK;
}

int main(void)
{
    const size_t input_bytes[] = {3 * sizeof(float)}, output_bytes[] = {2 * sizeof(float)};
    const CubeAi_ModelInfo info = {.input_count = 1, .output_count = 1,
                                   .input_bytes = input_bytes, .output_bytes = output_bytes};
    const CubeAi_Model model = {init, run, &info};
    const PolicyDefinition def = {&model, &io};
    float sample = 3, history[2], scratch[2];
    PolicySignal signal = {&sample, 1};
    PolicyObservation obs = {&signal, 1};
    PolicyPipeline p = {.active = &def, .history = history, .scratch = scratch,
                        .action_bytes = sizeof history};
    Pipeline_Init(&p);
    Pipeline_SetRunning(&p, true);
    assert(Pipeline_Step(&p, &obs) && history[0] == 2 && history[1] == 6);
    assert(Pipeline_Step(&p, &obs) && history[0] == -4 && history[1] == 8);
    signal.count = 0;
    assert(!Pipeline_Step(&p, &obs) && Pipeline_State(&p) == POLICY_EMERGENCY);
    assert(history[0] == 0 && history[1] == 0);
    float invalid[] = {1, NAN};
    assert(!PolicyActions_Decode(scratch, 2, (PolicySignal){invalid, 2}, NULL));
}
