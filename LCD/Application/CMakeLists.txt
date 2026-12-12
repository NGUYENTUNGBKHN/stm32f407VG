# Application image (runs at 0x08020000), ThreadX demo
add_executable(app main.c app_it.c startup.c syscalls.c debug_uart.c tx_initialize_low_level.S
    ${CMAKE_SOURCE_DIR}/Drivers/TS35/ts35_lcd.c
    ${CMAKE_SOURCE_DIR}/Drivers/TS35/ads7843e.c)
target_include_directories(app PRIVATE ${CMAKE_SOURCE_DIR}/Common ${CMAKE_SOURCE_DIR}/Drivers/TS35)
target_link_libraries(app PRIVATE tx_cortex_m4 stm32_lib)
target_link_options(app PRIVATE -T${CMAKE_CURRENT_SOURCE_DIR}/app.ld -Wl,-Map=app.map,--gc-sections --specs=nano.specs)

add_custom_command(TARGET app POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:app> $<TARGET_FILE:app>.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:app> $<TARGET_FILE:app>.hex
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:app>)

# Flash with: cmake --build _build --target flash_app   (override probe: -DPROBE_PORT=SWD)
add_custom_target(flash_app
    COMMAND STM32_Programmer_CLI.exe -c port=${PROBE_PORT} -w $<TARGET_FILE:app>.bin 0x08020000 -v -rst
    DEPENDS app)
