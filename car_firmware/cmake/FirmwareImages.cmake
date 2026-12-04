find_package(Python3 3.9 REQUIRED COMPONENTS Interpreter)
set(image_prefix "${PROJECT_BINARY_DIR}/${PROJECT_NAME}")
set(boot_bin "${image_prefix}_boot.bin")
set(app_bin "${image_prefix}_app.bin")
set(manifest_bin "${image_prefix}_manifest.bin")
set(ota_package "${image_prefix}.ota")
set(ota_tool "${PROJECT_SOURCE_DIR}/tools/wl1_ota.py")

function(wl1_link_image target script map_name)
    target_link_options(${target} PRIVATE "-T${script}" "-Wl,-Map=${PROJECT_BINARY_DIR}/${map_name}.map"
        "-Wl,-z,noexecstack")
    set_property(TARGET ${target} APPEND PROPERTY LINK_DEPENDS "${script}")
endfunction()

add_executable(wl1_boot.elf
    Bootloader/main.c Bootloader/ota.c
    Core/Startup/startup_stm32f411ceux.s Core/Src/system_stm32f4xx.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c)
wl1_link_image(wl1_boot.elf "${PROJECT_SOURCE_DIR}/Bootloader/boot.ld" wl1_boot)
add_custom_command(OUTPUT "${boot_bin}"
    COMMAND ${CMAKE_OBJCOPY} -O binary --gap-fill 0xFF $<TARGET_FILE:wl1_boot.elf> "${boot_bin}"
    DEPENDS wl1_boot.elf VERBATIM)

# Link the same application objects twice. The first link supplies the exact
# bytes for OTA. The second also embeds the loader and the verified manifest
# in separate Flash regions so a debugger can still program the main ELF.
add_library(wl1_application OBJECT ${SOURCES})
target_compile_definitions(wl1_application PRIVATE USER_VECT_TAB_ADDRESS VECT_TAB_OFFSET=0x8200U)
add_executable(wl1_app.elf $<TARGET_OBJECTS:wl1_application>)
set_target_properties(wl1_app.elf PROPERTIES LINKER_LANGUAGE CXX)
wl1_link_image(wl1_app.elf "${LINKER_SCRIPT}" wl1_app)
add_custom_command(OUTPUT "${app_bin}" "${manifest_bin}" "${ota_package}"
    COMMAND ${CMAKE_OBJCOPY} -O binary --gap-fill 0xFF $<TARGET_FILE:wl1_app.elf> "${app_bin}"
    COMMAND "${Python3_EXECUTABLE}" "${ota_tool}" pack --input "${app_bin}"
        --output "${ota_package}" --header-output "${manifest_bin}"
    DEPENDS wl1_app.elf "${ota_tool}" VERBATIM)
set(boot_sections "${PROJECT_BINARY_DIR}/boot_sections.S")
configure_file("${CMAKE_CURRENT_LIST_DIR}/boot_sections.S.in" "${boot_sections}" @ONLY)
set_source_files_properties("${boot_sections}" PROPERTIES OBJECT_DEPENDS "${boot_bin};${manifest_bin}")
add_executable(${PROJECT_NAME}.elf $<TARGET_OBJECTS:wl1_application> "${boot_sections}")
set_target_properties(${PROJECT_NAME}.elf PROPERTIES LINKER_LANGUAGE CXX)
wl1_link_image(${PROJECT_NAME}.elf "${LINKER_SCRIPT}" ${PROJECT_NAME})

# FactoryDefaults uses the target compiler and the runtime record encoder.
add_library(wl1_factory_defaults OBJECT ${CMAKE_CURRENT_LIST_DIR}/../tools/FactoryDefaults.cpp)
set(image_outputs
    "${image_prefix}.hex" "${image_prefix}.bin"
    "${image_prefix}_update.hex" "${image_prefix}_update.bin"
    "${image_prefix}_factory.hex" "${image_prefix}_factory.bin"
    "${image_prefix}_defaults.bin")

# OUTPUT dependencies regenerate missing images and rebuild when defaults change,
# even when the application ELF itself has not needed relinking.
add_custom_command(OUTPUT ${image_outputs}
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${PROJECT_NAME}.elf> "${image_prefix}_update.hex"
    COMMAND ${CMAKE_OBJCOPY} -O binary --gap-fill 0xFF $<TARGET_FILE:${PROJECT_NAME}.elf> "${image_prefix}_update.bin"
    COMMAND ${CMAKE_OBJCOPY} -O binary --only-section=.motion_defaults
        $<TARGET_OBJECTS:wl1_factory_defaults> "${image_prefix}_defaults.bin"
    COMMAND ${CMAKE_OBJCOPY} -O ihex
        --add-section ".motion_defaults=${image_prefix}_defaults.bin"
        --set-section-flags .motion_defaults=alloc,load,readonly,data
        --change-section-address .motion_defaults=0x08060000
        $<TARGET_FILE:${PROJECT_NAME}.elf> "${image_prefix}_factory.hex"
    COMMAND ${CMAKE_OBJCOPY} -I ihex -O binary --gap-fill 0xFF
        "${image_prefix}_factory.hex" "${image_prefix}_factory.bin"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${image_prefix}_update.hex" "${image_prefix}.hex"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${image_prefix}_update.bin" "${image_prefix}.bin"
    DEPENDS ${PROJECT_NAME}.elf wl1_factory_defaults $<TARGET_OBJECTS:wl1_factory_defaults>
        "${CMAKE_CURRENT_LIST_FILE}"
    COMMENT "Building update (preserve parameters) and factory (default parameters) images"
    VERBATIM)
add_custom_target(firmware_images ALL DEPENDS ${image_outputs} "${ota_package}")

set(WL1_OPENOCD_CONFIG "${PROJECT_SOURCE_DIR}/STlink.cfg" CACHE FILEPATH "OpenOCD probe configuration")
find_program(WL1_OPENOCD_EXECUTABLE NAMES openocd)
foreach(image_mode IN ITEMS update factory)
    # Explicitly erase all application sectors. Factory additionally erases the
    # WHOLE journal: an old valid record after slot zero must not survive.
    if(image_mode STREQUAL "factory")
        set(image_last_sector 7)
    else()
        set(image_last_sector 6)
    endif()
    configure_file("${CMAKE_CURRENT_LIST_DIR}/flash-image.cfg.in"
        "${PROJECT_BINARY_DIR}/flash_${image_mode}.cfg" @ONLY)
    if(WL1_OPENOCD_EXECUTABLE)
        add_custom_target(flash_${image_mode}
            COMMAND "${WL1_OPENOCD_EXECUTABLE}" -f "${WL1_OPENOCD_CONFIG}"
                -f "${PROJECT_BINARY_DIR}/flash_${image_mode}.cfg"
            DEPENDS firmware_images
            COMMENT "Flashing ${image_mode} image (erase sectors 0..${image_last_sector})"
            USES_TERMINAL VERBATIM)
    endif()
endforeach()
