set(CUBE_AI_MODEL "rl_policy" CACHE STRING "Generated model name. Leave empty to disable CubeAI.")
set(CUBE_AI_MODEL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/App" CACHE PATH "CubeAI generated model directory")
set(CUBE_AI_RUNTIME_DIR "${PROJECT_SOURCE_DIR}/Middlewares/ST/AI" CACHE PATH "CubeAI runtime directory")
set(CUBE_AI_RUNTIME_LIBRARY "NetworkRuntime1020_CM7_GCC.a" CACHE STRING "CubeAI archive filename under the runtime Lib directory")

if(CUBE_AI_MODEL STREQUAL "")
    return()
endif()

if(NOT CUBE_AI_MODEL MATCHES "^[A-Za-z_][A-Za-z0-9_]*$")
    message(FATAL_ERROR "CUBE_AI_MODEL must be the generated C prefix, e.g. rl_policy")
endif()

set(model "${CUBE_AI_MODEL_DIR}/${CUBE_AI_MODEL}")
set(runtime "${CUBE_AI_RUNTIME_DIR}/Lib/${CUBE_AI_RUNTIME_LIBRARY}")
foreach(file IN ITEMS "${model}.c" "${model}.h" "${model}_data.c" "${model}_data.h"
                      "${CUBE_AI_RUNTIME_DIR}/Inc/ai_platform.h" "${runtime}")
    if(NOT EXISTS "${file}")
        message(FATAL_ERROR "CubeAI file missing: ${file}. Check CUBE_AI_MODEL, CUBE_AI_MODEL_DIR and the runtime settings.")
    endif()
endforeach()

add_library(cube_ai STATIC cube_ai.c "${model}.c" "${model}_data.c")
if(EXISTS "${model}_data_params.c")
    target_sources(cube_ai PRIVATE "${model}_data_params.c")
endif()

string(TOUPPER "${CUBE_AI_MODEL}" model_upper)
target_include_directories(cube_ai
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}"
    PRIVATE "${CUBE_AI_MODEL_DIR}" "${CUBE_AI_RUNTIME_DIR}/Inc"
)
target_compile_definitions(cube_ai
    PUBLIC CUBE_AI_ENABLED=1
    PRIVATE
        CUBE_AI_MODEL_HEADER="${CUBE_AI_MODEL}.h"
        CUBE_AI_MODEL_DATA_HEADER="${CUBE_AI_MODEL}_data.h"
        CUBE_AI_MODEL_API=ai_${CUBE_AI_MODEL}
        CUBE_AI_MODEL_MACRO=AI_${model_upper}
)
target_link_libraries(cube_ai PRIVATE "${runtime}" m)
target_link_libraries(${CMAKE_PROJECT_NAME} cube_ai)
