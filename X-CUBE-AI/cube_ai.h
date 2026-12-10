#ifndef CUBE_AI_H
#define CUBE_AI_H

#include <stddef.h>

typedef enum {
    CUBE_AI_OK = 0,
    CUBE_AI_NOT_INITIALIZED,
    CUBE_AI_INVALID_BUFFERS,
    CUBE_AI_INIT_FAILED,
    CUBE_AI_RUNTIME_ERROR
} CubeAi_Status;

typedef struct {
    const char *name;
    size_t input_count;
    size_t output_count;
    const size_t *input_bytes;
    const size_t *output_bytes;
    size_t external_buffer_alignment;
} CubeAi_ModelInfo;

typedef struct {
    const void *data;
    size_t bytes;
} CubeAi_Input;

typedef struct {
    void *data;
    size_t bytes;
} CubeAi_Output;

typedef struct {
    CubeAi_Status (*init)(void);
    CubeAi_Status (*run)(const CubeAi_Input *, size_t, const CubeAi_Output *, size_t);
    const CubeAi_ModelInfo *info;
} CubeAi_Model;

/* CMake exposes the configured default under its actual model symbol. */
#ifdef CUBE_AI_DEFAULT_MODEL
extern const CubeAi_Model CUBE_AI_DEFAULT_MODEL;
#endif

/* One model instance. Serialize Init, Run and Deinit in the calling task(s). */
CubeAi_Status CubeAi_Init(void);
CubeAi_Status CubeAi_Deinit(void);

/* Available before Init. Sizes and tensor order come from the generated model. */
const CubeAi_ModelInfo *CubeAi_GetModelInfo(void);

/* Supply one batch in the model's native tensor layouts and types. */
CubeAi_Status CubeAi_Run(const CubeAi_Input *inputs, size_t input_count,
                         const CubeAi_Output *outputs, size_t output_count);


#endif
