set(CUBE_AI_MODEL "rl_policy" CACHE STRING "Generated model name. Leave empty to disable CubeAI.")
set(CUBE_AI_MODEL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/App" CACHE PATH "CubeAI generated model directory")
set(CUBE_AI_RUNTIME_DIR "${PROJECT_SOURCE_DIR}/Middlewares/ST/AI" CACHE PATH "CubeAI runtime directory")
set(CUBE_AI_RUNTIME_LIBRARY "NetworkRuntime1020_CM7_GCC.a" CACHE STRING "CubeAI archive filename under the runtime Lib directory")

if(CUBE_AI_MODEL STREQUAL "")
    return()
endif()

# Add a separately generated Legacy C model with its own handle and activation pool.
# Call after add_subdirectory(X-CUBE-AI) when integrating another policy adapter.
function(cube_ai_add_model name directory)
    if(NOT name MATCHES "^[A-Za-z_][A-Za-z0-9_]*$")
        message(FATAL_ERROR "Invalid CubeAI model prefix: ${name}")
    endif()
    set(target "cube_ai_${name}")
    set(model "${directory}/${name}")
    set(runtime "${CUBE_AI_RUNTIME_DIR}/Lib/${CUBE_AI_RUNTIME_LIBRARY}")
    add_library(${target} STATIC "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/cube_ai.c"
        "${model}.c" "${model}_data.c")
    if(EXISTS "${model}_data_params.c")
        target_sources(${target} PRIVATE "${model}_data_params.c")
    endif()
    string(TOUPPER "${name}" model_upper)
    set(binding_dir "${CMAKE_CURRENT_BINARY_DIR}/bindings/${name}")
    configure_file("${CMAKE_CURRENT_FUNCTION_LIST_DIR}/model_binding.h.in"
        "${binding_dir}/model_binding.h" @ONLY)
    target_include_directories(${target} PUBLIC "${CMAKE_CURRENT_FUNCTION_LIST_DIR}"
        PRIVATE "${binding_dir}" "${directory}" "${CUBE_AI_RUNTIME_DIR}/Inc")
    target_compile_definitions(${target} PUBLIC CUBE_AI_ENABLED=1 PRIVATE
        CUBE_AI_MODEL_DESCRIPTOR=${name}_model)
    if(name STREQUAL CUBE_AI_MODEL)
        target_compile_definitions(${target} PUBLIC CUBE_AI_DEFAULT_MODEL=${name}_model)
    else()
        foreach(api IN ITEMS Init Deinit Run GetModelInfo)
            target_compile_definitions(${target} PRIVATE CubeAi_${api}=CubeAi_${name}_${api})
        endforeach()
    endif()
    target_link_libraries(${target} PRIVATE "${runtime}" m)
    target_link_libraries(${CMAKE_PROJECT_NAME} ${target})
endfunction()

cube_ai_add_model("${CUBE_AI_MODEL}" "${CUBE_AI_MODEL_DIR}")
add_library(cube_ai ALIAS cube_ai_${CUBE_AI_MODEL})

add_library(policy_pipeline STATIC policy_pipeline.c policy_io.c)
target_link_libraries(policy_pipeline PUBLIC m)
target_include_directories(policy_pipeline PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(${CMAKE_PROJECT_NAME} policy_pipeline)
