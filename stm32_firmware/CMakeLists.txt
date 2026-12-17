cmake_minimum_required(VERSION 3.22)

# --- Bare-metal ARM toolchain (STM32CubeCLT) ---
set(CMAKE_SYSTEM_NAME      Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(CMAKE_C_COMPILER   arm-none-eabi-gcc)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
set(CMAKE_OBJCOPY      arm-none-eabi-objcopy CACHE FILEPATH "objcopy")
set(CMAKE_SIZE         arm-none-eabi-size    CACHE FILEPATH "size")

# Bare-metal: do not link a full executable during the compiler ABI test.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

project(stm32_firmware C ASM)

set(MCU_FLAGS
    -mcpu=cortex-m4
    -mthumb
    -mfpu=fpv4-sp-d16
    -mfloat-abi=hard
)

# --- A/B slot layout (mirrors stm32_bootloader/modules/slots/slots.h) ---
# boot 8K | slotA 58K @0x08002000 | slotB 58K @0x08010800 | settings 4K
# Each slot: 512 B header area at slot base, image right after it.
# 512 keeps the image base VTOR-aligned (86-vector table, ARMv7-M).
set(SLOT_A_IMG_BASE "0x08002200")
set(SLOT_B_IMG_BASE "0x08010A00")
set(SLOT_IMG_CAP    "0xE600") # 0xE800 - 512

set(APP_SOURCES
    main.c
    startup_stm32g431xx.s
    modules/delay/delay.c
    modules/led/led.c
    modules/uart3/uart3.c
    modules/link/link.c
    modules/i2c3/i2c3.c
    modules/mcp23017/mcp23017.c
    modules/buttons/buttons.c
    modules/valves/valves.c
    modules/power/power.c
    modules/settings/settings.c
    modules/mpu6050/mpu6050.c
    modules/adc/adc.c
    modules/compressor/compressor.c
    modules/control/control.c
    modules/service/service.c
    modules/sim/sim.c
    modules/pasm/pasm.c
    modules/buzzer/buzzer.c
    modules/fdcan/fdcan.c
    modules/diag/diag.c
    modules/journal/journal.c
)

set(APP_INCLUDES
    modules/delay
    modules/led
    modules/uart3
    modules/link
    modules/i2c3
    modules/mcp23017
    modules/buttons
    modules/valves
    modules/power
    modules/settings
    modules/mpu6050
    modules/adc
    modules/compressor
    modules/control
    modules/service
    modules/sim
    modules/pasm
    modules/buzzer
    modules/fdcan
    modules/diag
    modules/journal
)

function(add_fw_variant suffix img_base)
    set(APP_FLASH_ORIGIN "${img_base}")
    set(APP_FLASH_LENGTH "${SLOT_IMG_CAP}")
    set(ld_file "${CMAKE_BINARY_DIR}/STM32G431RBTx_FLASH_${suffix}.ld")
    # configure_file substitutes current vars; re-set per variant.
    configure_file(
        "${CMAKE_CURRENT_SOURCE_DIR}/STM32G431RBTx_FLASH.ld.in"
        "${ld_file}" @ONLY)

    add_executable(stm32_firmware_${suffix}.elf ${APP_SOURCES})
    target_include_directories(stm32_firmware_${suffix}.elf PRIVATE ${APP_INCLUDES})
    target_compile_options(stm32_firmware_${suffix}.elf PRIVATE
        ${MCU_FLAGS}
        -Os
        -ffunction-sections
        -fdata-sections
        -Wall
    )
    target_link_options(stm32_firmware_${suffix}.elf PRIVATE
        ${MCU_FLAGS}
        -specs=nosys.specs
        -T${ld_file}
        -Wl,--gc-sections
        -Wl,-Map=${CMAKE_BINARY_DIR}/stm32_firmware_${suffix}.map
    )
    add_custom_command(TARGET stm32_firmware_${suffix}.elf POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:stm32_firmware_${suffix}.elf> ${CMAKE_BINARY_DIR}/stm32_firmware_${suffix}.bin
        COMMAND ${CMAKE_SIZE}                $<TARGET_FILE:stm32_firmware_${suffix}.elf>
        COMMENT "Generating stm32_firmware_${suffix}.bin"
    )
endfunction()

add_fw_variant(A "${SLOT_A_IMG_BASE}")
add_fw_variant(B "${SLOT_B_IMG_BASE}")

# --- ABPK dual-variant OTA package (stm32.bin) + ST-Link recovery images ---
find_program(OTA_PYTHON NAMES python3 python)
if(NOT OTA_PYTHON)
    message(FATAL_ERROR "python3/python not found (needed for OTA packaging)")
endif()

add_custom_command(
    OUTPUT "${CMAKE_BINARY_DIR}/stm32.bin"
           "${CMAKE_BINARY_DIR}/stm32_slotA_full.bin"
           "${CMAKE_BINARY_DIR}/stm32_slotB_full.bin"
    COMMAND "${OTA_PYTHON}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/make_ota_package.py"
            --a-bin "${CMAKE_BINARY_DIR}/stm32_firmware_A.bin"
            --b-bin "${CMAKE_BINARY_DIR}/stm32_firmware_B.bin"
            --out-dir "${CMAKE_BINARY_DIR}"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tools/make_ota_package.py"
            stm32_firmware_A.elf stm32_firmware_B.elf
    COMMENT "Packaging ABPK OTA bundle (both slot variants)"
    VERBATIM)

add_custom_target(ota_package ALL
    DEPENDS "${CMAKE_BINARY_DIR}/stm32.bin"
            "${CMAKE_BINARY_DIR}/stm32_slotA_full.bin"
            "${CMAKE_BINARY_DIR}/stm32_slotB_full.bin")
