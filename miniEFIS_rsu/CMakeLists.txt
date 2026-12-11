# MiniEFIS remote sensor unit (RSU): STM32F103 + Honeywell ASDXRRX001PGAA5 on the
# MiniEFIS CAN bus (../miniEFIS/docs/CAN_PROTOCOL.md), with a CAN bootloader (docs/BOOTLOADER.md).
#
#   mkdir -p build && cd build && cmake .. && make
#   make flash          bootloader + application over SWD (ST-Link, OpenOCD)
#   make flash-can      application over CAN through the bootloader
#   make host-tests     portable code tested on this PC

cmake_minimum_required(VERSION 3.16)

if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_LIST_DIR}/cmake/arm-none-eabi.cmake
        CACHE FILEPATH "Cross toolchain")
endif()

project(miniefis_rsu VERSION 0.1.0 LANGUAGES C CXX ASM)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE MinSizeRel CACHE STRING "Build type" FORCE)
endif()

# ---- Options ---------------------------------------------------------------
set(FLASH_SIZE_KB 64 CACHE STRING "Flash of the part: 64 (STM32F103C8) or 128 (CB)")
set(BOOTLOADER_SIZE_KB 8 CACHE STRING "Flash kept for the bootloader")
set(BOOTLOADER_VERSION_MAJOR 1)
set(BOOTLOADER_VERSION_MINOR 0)
set(OPENOCD_ARGS "-f interface/stlink.cfg -f target/stm32f1x.cfg" CACHE STRING
    "OpenOCD interface and target (add '-c \"set CPUTAPID 0\"' before the target for CKS32/APM32 clones)")
set(CAN_INTERFACE socketcan CACHE STRING "python-can interface for flash-can")
set(CAN_CHANNEL can0 CACHE STRING "python-can channel for flash-can")

find_package(Python3 COMPONENTS Interpreter REQUIRED)

# Code shared with the display unit: protocol, image header, CRC, the
# bootloader's command engine (../shared).
set(SHARED_DIR ${CMAKE_CURRENT_LIST_DIR}/../shared)

math(EXPR APP_BASE "0x08000000 + ${BOOTLOADER_SIZE_KB} * 1024" OUTPUT_FORMAT HEXADECIMAL)
math(EXPR APP_SIZE_KB "${FLASH_SIZE_KB} - ${BOOTLOADER_SIZE_KB}")

# ---- Flags shared by both images --------------------------------------------
set(MCU_FLAGS -mcpu=cortex-m3 -mthumb)

add_library(mcu_options INTERFACE)
target_compile_options(mcu_options INTERFACE
    ${MCU_FLAGS}
    -Wall -Wextra -Wshadow -Wdouble-promotion
    -ffunction-sections -fdata-sections -fno-common
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit>
    -g3)
target_compile_features(mcu_options INTERFACE cxx_std_17 c_std_11)
target_compile_definitions(mcu_options INTERFACE
    STM32F103xB
    FLASH_SIZE_KB=${FLASH_SIZE_KB}
    APP_BASE=${APP_BASE}
    BOOTLOADER_VERSION_MAJOR=${BOOTLOADER_VERSION_MAJOR}
    BOOTLOADER_VERSION_MINOR=${BOOTLOADER_VERSION_MINOR}
    FW_VERSION_MAJOR=${PROJECT_VERSION_MAJOR}
    FW_VERSION_MINOR=${PROJECT_VERSION_MINOR}
    FW_VERSION_PATCH=${PROJECT_VERSION_PATCH})
target_include_directories(mcu_options INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/third_party/cmsis/core
    ${CMAKE_CURRENT_LIST_DIR}/third_party/cmsis/device
    ${CMAKE_CURRENT_LIST_DIR}/common/include
    ${SHARED_DIR}/include)
target_link_options(mcu_options INTERFACE
    ${MCU_FLAGS}
    --specs=nano.specs --specs=nosys.specs -nostartfiles
    -Wl,--gc-sections -Wl,--print-memory-usage
    -L${CMAKE_BINARY_DIR}/linker -L${CMAKE_CURRENT_LIST_DIR}/common/linker)

# Linker scripts carry the memory map, so they are generated from the options.
configure_file(common/linker/bootloader.ld.in ${CMAKE_BINARY_DIR}/linker/bootloader.ld @ONLY)
configure_file(common/linker/app.ld.in ${CMAKE_BINARY_DIR}/linker/app.ld @ONLY)

# Code both images run on the target.
add_library(common_target STATIC
    common/src/startup.c
    common/src/sysclk.cpp
    common/src/can.cpp
    ${SHARED_DIR}/src/crc32.cpp
    ${SHARED_DIR}/src/image.cpp)
target_link_libraries(common_target PUBLIC mcu_options)

function(firmware_outputs target)
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${target}>
        COMMAND ${CMAKE_OBJCOPY} -O binary --gap-fill 0xFF $<TARGET_FILE:${target}> ${CMAKE_BINARY_DIR}/${target}.bin
        COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${target}> ${CMAKE_BINARY_DIR}/${target}.hex
        BYPRODUCTS ${CMAKE_BINARY_DIR}/${target}.bin ${CMAKE_BINARY_DIR}/${target}.hex
        VERBATIM)
endfunction()

add_subdirectory(bootloader)
add_subdirectory(app)

# ---- Signed image, combined image, flashing ----------------------------------
# The bootloader starts only an image whose header carries its size and
# CRC-32: tools/sign_image.py fills them in. rsu_app_signed.bin is what
# goes over CAN; rsu_combined.hex (bootloader + signed app) over SWD.
add_custom_command(
    OUTPUT rsu_app_signed.bin rsu_app_signed.hex rsu_combined.hex
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/tools/sign_image.py
        --app rsu_app.bin --base ${APP_BASE}
        --bootloader rsu_bootloader.bin
        --out rsu_app_signed
        --combined rsu_combined.hex
    DEPENDS rsu_app rsu_bootloader ${CMAKE_CURRENT_LIST_DIR}/tools/sign_image.py
    COMMENT "Signing application image"
    VERBATIM)
add_custom_target(images ALL DEPENDS rsu_app_signed.bin rsu_combined.hex)

separate_arguments(_openocd_args UNIX_COMMAND "${OPENOCD_ARGS}")
add_custom_target(flash
    COMMAND openocd ${_openocd_args}
        -c "program ${CMAKE_BINARY_DIR}/rsu_combined.hex verify reset exit"
    DEPENDS images
    USES_TERMINAL
    COMMENT "Flashing bootloader and application over SWD")

add_custom_target(flash-can
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/tools/can_flash.py
        -i ${CAN_INTERFACE} -c ${CAN_CHANNEL} ${CMAKE_BINARY_DIR}/rsu_app_signed.bin
    DEPENDS images
    USES_TERMINAL
    COMMENT "Flashing application over CAN")

add_custom_target(host-tests
    COMMAND ${CMAKE_COMMAND} -E env --unset=CC --unset=CXX
        ${CMAKE_COMMAND} -S ${CMAKE_CURRENT_LIST_DIR}/test -B ${CMAKE_BINARY_DIR}/host-tests
    COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR}/host-tests
    COMMAND ${CMAKE_COMMAND} -E chdir ${CMAKE_BINARY_DIR}/host-tests ctest --output-on-failure
    USES_TERMINAL
    COMMENT "Building and running host tests")
