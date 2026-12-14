# Host build of the portable code: CRC, image check, pressure conversion,
# NMEA parsing and the GPS node, protocol packing and the bootloader's command engine (against a
# simulated flash). No toolchain or hardware needed:
#
#   cmake -B build-host test && cmake --build build-host && ctest --test-dir build-host

cmake_minimum_required(VERSION 3.16)
project(rsu_host_tests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(ROOT ${CMAKE_CURRENT_LIST_DIR}/..)
set(SHARED_DIR ${ROOT}/../shared)

find_package(Python3 COMPONENTS Interpreter)

add_executable(host_tests
    test_main.cpp
    ${SHARED_DIR}/src/crc32.cpp
    ${SHARED_DIR}/src/image.cpp
    ${ROOT}/app/pressure.cpp
    ${ROOT}/app/nmea.cpp
    ${ROOT}/app/gps.cpp
    ${ROOT}/app/gps_link.cpp
    ${ROOT}/app/ubx.cpp
    ${SHARED_DIR}/src/boot_engine.cpp)
target_include_directories(host_tests PRIVATE
    ${ROOT}/common/include ${SHARED_DIR}/include ${ROOT}/app ${ROOT}/bootloader)
target_compile_options(host_tests PRIVATE -Wall -Wextra -Wshadow -fsanitize=address,undefined)
target_link_options(host_tests PRIVATE -fsanitize=address,undefined)
if(Python3_FOUND)
    target_compile_definitions(host_tests PRIVATE
        PYTHON="${Python3_EXECUTABLE}"
        SIGN_IMAGE="${ROOT}/tools/sign_image.py"
        SCRATCH_DIR="${CMAKE_CURRENT_BINARY_DIR}")
endif()

enable_testing()
add_test(NAME host_tests COMMAND host_tests)
