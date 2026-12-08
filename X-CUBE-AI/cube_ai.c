#include "cube_ai.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include CUBE_AI_MODEL_HEADER
#include CUBE_AI_MODEL_DATA_HEADER

#define JOIN_IMPL(prefix, suffix) prefix##suffix
#define JOIN(prefix, suffix) JOIN_IMPL(prefix, suffix)
#define MODEL_API(suffix) JOIN(CUBE_AI_MODEL_API, suffix)
#define MODEL_VALUE(suffix) JOIN(CUBE_AI_MODEL_MACRO, suffix)

#define INPUT_COUNT MODEL_VALUE(_IN_NUM)
#define OUTPUT_COUNT MODEL_VALUE(_OUT_NUM)
#define ACTIVATION_COUNT MODEL_VALUE(_DATA_ACTIVATIONS_COUNT)
#define ACTIVATION_ALIGNMENT MODEL_VALUE(_ACTIVATIONS_ALIGNMENT)

static const size_t input_bytes[INPUT_COUNT] = MODEL_VALUE(_IN_SIZE_BYTES);
static const size_t output_bytes[OUTPUT_COUNT] = MODEL_VALUE(_OUT_SIZE_BYTES);
static const CubeAi_ModelInfo model_info = {
    .name = MODEL_VALUE(_MODEL_NAME),
    .input_count = INPUT_COUNT,
    .output_count = OUTPUT_COUNT,
    .input_bytes = input_bytes,
    .output_bytes = output_bytes,
    .external_buffer_alignment = ACTIVATION_ALIGNMENT,
};

#if ACTIVATION_COUNT > 0
/* Reserve padding so every activation pool can start at an aligned address. */
static const size_t activation_bytes[ACTIVATION_COUNT] = MODEL_VALUE(_DATA_ACTIVATIONS_SIZES);
_Alignas(ACTIVATION_ALIGNMENT) static uint8_t activation_storage[
    MODEL_VALUE(_DATA_ACTIVATIONS_SIZE) + (ACTIVATION_COUNT - 1) * (ACTIVATION_ALIGNMENT - 1)];
#endif

static ai_handle network;
static bool ready;
static ai_buffer input_templates[INPUT_COUNT];
static ai_buffer output_templates[OUTPUT_COUNT];

const CubeAi_ModelInfo *CubeAi_GetModelInfo(void)
{
    return &model_info;
}

CubeAi_Status CubeAi_Deinit(void)
{
    ready = false;
    if (network != AI_HANDLE_NULL) {
        network = MODEL_API(_destroy)(network);
    }
    return network == AI_HANDLE_NULL ? CUBE_AI_OK : CUBE_AI_RUNTIME_ERROR;
}

CubeAi_Status CubeAi_Init(void)
{
    if (ready) {
        return CUBE_AI_OK;
    }
    if (CubeAi_Deinit() != CUBE_AI_OK) {
        return CUBE_AI_RUNTIME_ERROR;
    }

#if ACTIVATION_COUNT > 0
    ai_handle pools[ACTIVATION_COUNT];
    size_t offset = 0;
    for (size_t i = 0; i < ACTIVATION_COUNT; ++i) {
        pools[i] = &activation_storage[offset];
        offset += activation_bytes[i];
        offset = (offset + ACTIVATION_ALIGNMENT - 1) & ~(size_t)(ACTIVATION_ALIGNMENT - 1);
    }
#else
    const ai_handle *pools = NULL;
#endif

    const ai_error error = MODEL_API(_create_and_init)(&network, pools, NULL);
    if (error.type != AI_ERROR_NONE || network == AI_HANDLE_NULL) {
        CubeAi_Deinit();
        return CUBE_AI_INIT_FAILED;
    }

    ai_u16 input_count = 0;
    ai_u16 output_count = 0;
    const ai_buffer *inputs = MODEL_API(_inputs_get)(network, &input_count);
    const ai_buffer *outputs = MODEL_API(_outputs_get)(network, &output_count);
    if (!inputs || !outputs || input_count != INPUT_COUNT || output_count != OUTPUT_COUNT) {
        CubeAi_Deinit();
        return CUBE_AI_INIT_FAILED;
    }

    memcpy(input_templates, inputs, sizeof input_templates);
    memcpy(output_templates, outputs, sizeof output_templates);
    ready = true;
    return CUBE_AI_OK;
}

static bool valid_buffer(const void *data, size_t bytes, size_t expected, const ai_buffer *tensor)
{
    /* External model buffers are used directly by the runtime. */
    return data && bytes == expected &&
           (tensor->data || (uintptr_t)data % ACTIVATION_ALIGNMENT == 0);
}

CubeAi_Status CubeAi_Run(const CubeAi_Input *inputs, size_t input_count,
                         const CubeAi_Output *outputs, size_t output_count)
{
    if (!ready) {
        return CUBE_AI_NOT_INITIALIZED;
    }
    if (!inputs || !outputs || input_count != INPUT_COUNT || output_count != OUTPUT_COUNT) {
        return CUBE_AI_INVALID_BUFFERS;
    }

    for (size_t i = 0; i < INPUT_COUNT; ++i) {
        if (!valid_buffer(inputs[i].data, inputs[i].bytes, input_bytes[i], &input_templates[i])) {
            return CUBE_AI_INVALID_BUFFERS;
        }
    }
    for (size_t i = 0; i < OUTPUT_COUNT; ++i) {
        if (!valid_buffer(outputs[i].data, outputs[i].bytes, output_bytes[i], &output_templates[i])) {
            return CUBE_AI_INVALID_BUFFERS;
        }
    }

    ai_buffer run_inputs[INPUT_COUNT];
    ai_buffer run_outputs[OUTPUT_COUNT];
    memcpy(run_inputs, input_templates, sizeof run_inputs);
    memcpy(run_outputs, output_templates, sizeof run_outputs);

    for (size_t i = 0; i < INPUT_COUNT; ++i) {
        if (run_inputs[i].data) {
            memcpy(run_inputs[i].data, inputs[i].data, input_bytes[i]);
        } else {
            run_inputs[i].data = AI_HANDLE_PTR(inputs[i].data);
        }
    }
    for (size_t i = 0; i < OUTPUT_COUNT; ++i) {
        if (!run_outputs[i].data) {
            run_outputs[i].data = AI_HANDLE_PTR(outputs[i].data);
        }
    }

    if (MODEL_API(_run)(network, run_inputs, run_outputs) != 1) {
        return CUBE_AI_RUNTIME_ERROR;
    }

    for (size_t i = 0; i < OUTPUT_COUNT; ++i) {
        if (output_templates[i].data) {
            memcpy(outputs[i].data, run_outputs[i].data, output_bytes[i]);
        }
    }
    return CUBE_AI_OK;
}
