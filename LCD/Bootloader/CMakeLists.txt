# Bootloader image (runs at 0x08000000)
add_executable(boot boot_main.c boot_startup.c)
target_include_directories(boot PRIVATE ${CMAKE_SOURCE_DIR}/Common)
target_link_libraries(boot PRIVATE stm32_lib)
target_link_options(boot PRIVATE -T${CMAKE_CURRENT_SOURCE_DIR}/boot.ld -Wl,-Map=boot.map,--gc-sections --specs=nano.specs --specs=nosys.specs)

add_custom_command(TARGET boot POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:boot> $<TARGET_FILE:boot>.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:boot> $<TARGET_FILE:boot>.hex
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:boot>)

# Flash with: cmake --build _build --target flash_boot   (override probe: -DPROBE_PORT=SWD)
add_custom_target(flash_boot
    COMMAND STM32_Programmer_CLI.exe -c port=${PROBE_PORT} -w $<TARGET_FILE:boot>.bin 0x08000000 -v -rst
    DEPENDS boot)
