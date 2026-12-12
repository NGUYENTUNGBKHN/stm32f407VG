# ThreadX kernel + cortex_m4 GNU port -> static library tx_cortex_m4
file(GLOB TX_COMMON_SRCS ${CMAKE_CURRENT_SOURCE_DIR}/common/src/*.c)
file(GLOB TX_PORT_SRCS   ${CMAKE_CURRENT_SOURCE_DIR}/ports/cortex_m4/gnu/src/*.c
                         ${CMAKE_CURRENT_SOURCE_DIR}/ports/cortex_m4/gnu/src/*.S)
add_library(tx_cortex_m4 STATIC ${TX_COMMON_SRCS} ${TX_PORT_SRCS})
target_include_directories(tx_cortex_m4 PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/common/inc
    ${CMAKE_CURRENT_SOURCE_DIR}/ports/cortex_m4/gnu/inc)
