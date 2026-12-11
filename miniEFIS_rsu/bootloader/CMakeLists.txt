add_executable(rsu_bootloader
    main.cpp
    ${SHARED_DIR}/src/boot_engine.cpp
    flash_f1.cpp)
target_include_directories(rsu_bootloader PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(rsu_bootloader PRIVATE common_target)
target_link_options(rsu_bootloader PRIVATE
    -Tbootloader.ld
    -Wl,-Map=${CMAKE_BINARY_DIR}/rsu_bootloader.map)
set_target_properties(rsu_bootloader PROPERTIES
    SUFFIX .elf
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
    LINK_DEPENDS "${CMAKE_BINARY_DIR}/linker/bootloader.ld;${CMAKE_SOURCE_DIR}/common/linker/sections.ld")
firmware_outputs(rsu_bootloader)
