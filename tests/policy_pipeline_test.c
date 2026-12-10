#include "policy_pipeline.h"
#include <assert.h>

static uint8_t x, y, sum;
static CubeAi_Input inputs[] = {{&x, 1}, {&y, 1}};
static CubeAi_Output outputs[] = {{&sum, 1}};
static PolicyPipeline *stop_during_encode;
static unsigned runs;
static CubeAi_Status init(void) { return CUBE_AI_OK; }
static CubeAi_Status add(const CubeAi_Input *in, size_t ni, const CubeAi_Output *out, size_t no)
{
    assert(ni == 2 && no == 1);
    ++runs;
    *(uint8_t *)out->data = *(const uint8_t *)in[0].data + *(const uint8_t *)in[1].data;
    return CUBE_AI_OK;
}
static bool encode(const void *sample, const void *history)
{
    x = *(const uint8_t *)sample;
    y = *(const uint8_t *)history;
    if (stop_during_encode) Pipeline_EmergencyStop(stop_during_encode);
    return true;
}
static bool decode(void *action) { *(uint8_t *)action = sum; return true; }
static bool twice(void *action) { *(uint8_t *)action = 2 * sum; return true; }
static void start_at_three(void *history) { *(uint8_t *)history = 3; }

int main(void)
{
    const size_t sizes[] = {1, 1};
    const CubeAi_ModelInfo info = {.input_count = 2, .output_count = 1,
                                   .input_bytes = sizes, .output_bytes = sizes};
    const CubeAi_Model model = {init, add, &info};
    const PolicyCodec codec = {inputs, 2, outputs, 1, 1, encode, decode, NULL};
    PolicyCodec alternate_codec = codec;
    alternate_codec.decode = twice;
    alternate_codec.reset_history = start_at_three;
    const PolicyDefinition first = {&model, &codec}, second = {&model, &alternate_codec};
    uint8_t history = 99, scratch, sample = 2;
    PolicyPipeline p = {.active = &first, .history = &history,
                        .scratch = &scratch, .action_bytes = sizeof history};
    Pipeline_Init(&p);
    Pipeline_SetRunning(&p, true);
    assert(Pipeline_Step(&p, &sample) && history == 2);
    assert(Pipeline_Step(&p, &sample) && history == 4);
    PolicyCodec mismatch = codec;
    mismatch.input_count = 1;
    const PolicyDefinition incompatible = {&model, &mismatch};
    assert(!Pipeline_Request(&p, &incompatible) && Pipeline_Active(&p) == &first);
    assert(Pipeline_Request(&p, &second) && Pipeline_Active(&p) == &first);
    assert(Pipeline_Step(&p, &sample) && history == 10 && Pipeline_Active(&p) == &second);
    assert(Pipeline_Step(&p, &sample) && history == 24);
    assert(Pipeline_Request(&p, &first));
    stop_during_encode = &p;
    assert(!Pipeline_Step(&p, &sample) && history == 0 && runs == 4);
    assert(Pipeline_Active(&p) == &second && !Pipeline_Request(&p, &first));
    assert(!Pipeline_Step(&p, &sample) && Pipeline_ResetEmergency(&p));
    stop_during_encode = NULL;
    Pipeline_Init(&p);
    Pipeline_SetRunning(&p, true);
    assert(Pipeline_Step(&p, &sample) && history == 10);
    Pipeline_SetRunning(&p, false);
    assert(history == 0 && !Pipeline_Step(&p, &sample));
}
