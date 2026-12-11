# Host tests of the shared code: the node updater against the bootloader's
# command engine, over a simulated bus and flash. No toolchain or hardware:
#
#   cmake -B build-host test && cmake --build build-host && ctest --test-dir build-host

cmake_minimum_required(VERSION 3.16)
project(miniefis_shared_tests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(SHARED_DIR ${CMAKE_CURRENT_LIST_DIR}/..)

add_executable(shared_tests
    test_node_updater.cpp
    ${SHARED_DIR}/src/crc32.cpp
    ${SHARED_DIR}/src/image.cpp
    ${SHARED_DIR}/src/boot_engine.cpp
    ${SHARED_DIR}/src/node_updater.cpp)
target_include_directories(shared_tests PRIVATE ${SHARED_DIR}/include)
target_compile_options(shared_tests PRIVATE -Wall -Wextra -Wshadow -fsanitize=address,undefined)
target_link_options(shared_tests PRIVATE -fsanitize=address,undefined)

enable_testing()
add_test(NAME shared_tests COMMAND shared_tests)
