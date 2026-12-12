cmake_minimum_required(VERSION 3.20)

# Must be set BEFORE project() so toolchain is picked up
# Usage: cmake -B _build -DCMAKE_TOOLCHAIN_FILE=Cmake/arm-none-eabi.cmake -G "MinGW Makefiles"

project(ACE C ASM)

# --------------------------------------------------------------------------
# Global MCU flags
# --------------------------------------------------------------------------
set(MCU_CPU_FLAGS "-mcpu=cortex-m4 -mthumb -mabi=aapcs")
set(MCU_FPU_FLAGS "-mfloat-abi=hard -mfpu=fpv4-sp-d16")
set(MCU_DEFINES   "-DSTM32F407xx")

set(MCU_FLAGS "${MCU_CPU_FLAGS} ${MCU_FPU_FLAGS}" CACHE STRING "MCU compiler flags")

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug)
endif()
separate_arguments(MCU_FLAGS_LIST UNIX_COMMAND "${MCU_FLAGS}")
add_compile_options(${MCU_FLAGS_LIST} -ffunction-sections -fdata-sections -Wall)
add_compile_definitions(STM32F407xx USE_HAL_DRIVER)
add_link_options(${MCU_FLAGS_LIST})

find_program(CMAKE_OBJCOPY arm-none-eabi-objcopy HINTS $ENV{TOOLCHAIN_TUNG})

# --------------------------------------------------------------------------
# Flash Probe Interface (Default: JLINK)
# --------------------------------------------------------------------------
set(PROBE_PORT "JLINK" CACHE STRING "Programming probe interface (JLINK, SWD, etc.)")

# --------------------------------------------------------------------------
# Subdirectories — order matters (dependencies first)
# --------------------------------------------------------------------------
add_subdirectory(SDK)
add_subdirectory(OS/threadx)
add_subdirectory(Bootloader)
add_subdirectory(Application)
