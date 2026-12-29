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
set(CMAKE_PROJECT_NAME ch10-pitch-disco)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Shared BSP & CMSIS-DSP paths (repo-relative)
set(BSP_DIR "${CMAKE_SOURCE_DIR}/../../bsp")
set(CMSIS_DSP_DIR "${CMAKE_SOURCE_DIR}/../../third_party/CMSIS-DSP")

# Build CMSIS-DSP (fast aggregate build, unused code stripped by --gc-sections)
set(CMSISCORE "${CMAKE_SOURCE_DIR}/Drivers/CMSIS" CACHE PATH "" FORCE)
set(DISABLEFLOAT16 ON CACHE BOOL "" FORCE)
set(FASTBUILD ON CACHE BOOL "" FORCE)
set(CMSISDSP_INSTALL OFF CACHE BOOL "" FORCE)
add_subdirectory(${CMSIS_DSP_DIR}/Source ${CMAKE_BINARY_DIR}/CMSIS-DSP)

# Compile CMSIS-DSP at -O2 (consistent with Ch3/Ch7 benchmarks) instead of Release -Os
target_compile_options(CMSISDSP PRIVATE -O2)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Src/app_pitch.c
    Core/Src/pitch_engine.c
    Core/Src/pitch_ui.c

    # Extra HAL drivers required by F769I-DISCO Audio, SDRAM & DSI LCD BSP
    Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_sai.c
    Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_dfsdm.c
    Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_sdram.c
    Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_ll_fmc.c
    Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_dma2d.c
    Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_dsi.c
    Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_ltdc.c
    Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_ltdc_ex.c

    # STM32F769I-Discovery BSP (Audio + WM8994 + SDRAM + LCD + Touch)
    ${BSP_DIR}/STM32F769I-Discovery/stm32f769i_discovery.c
    ${BSP_DIR}/STM32F769I-Discovery/stm32f769i_discovery_audio.c
    ${BSP_DIR}/STM32F769I-Discovery/stm32f769i_discovery_sdram.c
    ${BSP_DIR}/STM32F769I-Discovery/stm32f769i_discovery_lcd.c
    ${BSP_DIR}/STM32F769I-Discovery/stm32f769i_discovery_ts.c
    ${BSP_DIR}/Components/wm8994/wm8994.c
    ${BSP_DIR}/Components/otm8009a/otm8009a.c
    ${BSP_DIR}/Components/nt35510/nt35510.c
    ${BSP_DIR}/Components/ft6x06/ft6x06.c
)

# Keep pitch DSP and UI paths optimized even under Debug preset
set_source_files_properties(
    Core/Src/app_pitch.c
    Core/Src/pitch_engine.c
    Core/Src/pitch_ui.c
    PROPERTIES COMPILE_OPTIONS "-O2"
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/../common
    ${BSP_DIR}/STM32F769I-Discovery
    ${BSP_DIR}/Components/Common
    ${BSP_DIR}/Components/wm8994
    ${BSP_DIR}/Components/otm8009a
    ${BSP_DIR}/Components/nt35510
    ${BSP_DIR}/Components/adv7533
    ${BSP_DIR}/Components/ft6x06
    ${BSP_DIR}/Fonts
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    ARM_MATH_CM7
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    CMSISDSP
)

# Enable %f formatting under newlib-nano for both UART logs and LCD readouts
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -Wl,-u,_printf_float)
