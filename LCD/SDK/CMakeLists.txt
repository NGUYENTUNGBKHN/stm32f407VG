# SDK layer: CMSIS + stm32f4xx HAL -> static library stm32_lib
file(GLOB HAL_SRCS ${CMAKE_CURRENT_SOURCE_DIR}/Driver/hal/Src/*.c)
add_library(stm32_lib STATIC ${HAL_SRCS} ${CMAKE_CURRENT_SOURCE_DIR}/Device/Src/system_stm32f4xx.c)
target_include_directories(stm32_lib PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/Device/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/Driver/hal/Inc
    ${CMAKE_SOURCE_DIR}/Common)
target_compile_options(stm32_lib PRIVATE -Wno-unused-parameter)
