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
set(CMAKE_PROJECT_NAME ch03-fir-lowpass-disco)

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

# Compile CMSIS-DSP at -O2 to match app_fir.c (fair kernel comparison across Debug/Release)
# Configure with -DCMSISDSP_OPT=-Os to benchmark the library at -Os instead
set(CMSISDSP_OPT "-O2" CACHE STRING "Optimization level for CMSIS-DSP")
target_compile_options(CMSISDSP PRIVATE ${CMSISDSP_OPT})

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Src/app_fir.c

    # Extra HAL drivers required by F769I-DISCO Audio & SDRAM BSP
    Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_sai.c
    Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_dfsdm.c
    Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_sdram.c
    Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_ll_fmc.c

    # STM32F769I-Discovery BSP (Audio + WM8994 + SDRAM)
    ${BSP_DIR}/STM32F769I-Discovery/stm32f769i_discovery.c
    ${BSP_DIR}/STM32F769I-Discovery/stm32f769i_discovery_audio.c
    ${BSP_DIR}/STM32F769I-Discovery/stm32f769i_discovery_sdram.c
    ${BSP_DIR}/Components/wm8994/wm8994.c
)

# Keep FIR kernels and benchmark optimized at -O2 even under Debug preset
set_source_files_properties(Core/Src/app_fir.c PROPERTIES
    COMPILE_OPTIONS "-O2"
    COMPILE_DEFINITIONS "CMSISDSP_OPT_STR=\"${CMSISDSP_OPT}\"")

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/../common
    ${BSP_DIR}/STM32F769I-Discovery
    ${BSP_DIR}/Components/Common
    ${BSP_DIR}/Components/wm8994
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
