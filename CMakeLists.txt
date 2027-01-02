cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME COD_H7_Template)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
    Application/Policy/wheelleg_policy_io.c
    Application/Policy/wheelleg_chassis.c
    Application/Task/Src/Policy_Task.c
    Application/Task/Inc/Policy_Task.h)
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/STM32H723xG_flash.ld")

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Prebuilt CMSIS-DSP library supplied with the original MDK project.  Despite
# the .lib suffix, this is a GNU-compatible ARM ELF archive.
add_library(CMSIS_DSP STATIC IMPORTED)
set_target_properties(CMSIS_DSP PROPERTIES
    IMPORTED_LOCATION
        "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/ARM/DSP/Lib/arm_cortexM7lfdp_math.lib"
)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Application tasks
    Application/Task/Src/INS_Task.c
    Application/Task/Src/Control_Task.c
    Application/Task/Src/Comm_Task.c
    Application/Task/Src/Detect_Task.c

    # Board support package
    Bsp/Src/bsp_can.c
    Bsp/Src/bsp_uart.c
    Bsp/Src/bsp_adc.c
    Bsp/Src/bsp_gpio.c
    Bsp/Src/bsp_pwm.c
    Bsp/Src/bsp_spi.c
    Bsp/Src/bsp_tick.c
    Bsp/Src/bsp_mcu.c

    # Device components
    Components/Device/Src/motor.c
    Components/Device/Src/remote_control.c
    Components/Device/Src/referee_system.c
    Components/Device/Src/minipc.c
    Components/Device/Src/bmi088.c

    # Controllers and algorithms
    Components/Controller/Src/pid.c
    Components/Controller/Src/power_control.c
        Components/Controller/Src/trajectory_limiter.c
    Components/Algorithm/Src/kalman_filter.c
    Components/Algorithm/Src/quaternion.c
    Components/Algorithm/Src/lpf.c
    Components/Algorithm/Src/ramp.c
    Components/Algorithm/Src/rls.c
    Components/Algorithm/Src/crc.c

    # SEGGER SystemView sources used by the original MDK project
    SystemView/SEGGER/SEGGER_RTT.c
    SystemView/SEGGER/SEGGER_SYSVIEW.c
    SystemView/Sample/FreeRTOSV10/SEGGER_SYSVIEW_FreeRTOS.c
    SystemView/Sample/FreeRTOSV10/Config/Cortex-M/SEGGER_SYSVIEW_Config_FreeRTOS.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    Application/Policy
    onnx
    Application/Task/Inc
    Bsp/Inc
    Components/Device/Inc
    Components/Controller/Inc
    Components/Algorithm/Inc
    SystemView/Config
    SystemView/SEGGER
    SystemView/SEGGER/Syscalls
    SystemView/Sample/FreeRTOSV10
    SystemView/Sample/FreeRTOSV10/Patch
)

# FreeRTOSConfig.h enables SystemView tracing, so these paths must also be
# visible while the CubeMX FreeRTOS object library itself is compiled.
target_include_directories(stm32cubemx INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/SystemView/Config
    ${CMAKE_CURRENT_SOURCE_DIR}/SystemView/SEGGER
    ${CMAKE_CURRENT_SOURCE_DIR}/SystemView/Sample/FreeRTOSV10
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    ARM_MATH_CM7
    __FPU_PRESENT=1U
    ARM_MATH_CHECK
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    CMSIS_DSP
)

add_subdirectory(X-CUBE-AI)

# Generate files accepted by common STM32 flashing tools and show image size.
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex
            $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary
            $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
    COMMENT "Generating HEX/BIN images and reporting firmware size"
)
