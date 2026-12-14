execute_process(
    COMMAND git describe --always --dirty --tags
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE FW_BUILD OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(NOT FW_BUILD)
    set(FW_BUILD "dev")
endif()
string(SUBSTRING "${FW_BUILD}" 0 15 FW_BUILD)

add_executable(rsu_app
    main.cpp
    adc.cpp
    pressure.cpp
    nmea.cpp
    gps.cpp
    gps_link.cpp
    ubx.cpp
    gps_uart.cpp
    image_header.cpp)
target_include_directories(rsu_app PRIVATE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(rsu_app PRIVATE common_target)
target_compile_definitions(rsu_app PRIVATE FW_BUILD="${FW_BUILD}")
target_link_options(rsu_app PRIVATE
    -Tapp.ld
    -Wl,-Map=${CMAKE_BINARY_DIR}/rsu_app.map)
set_target_properties(rsu_app PROPERTIES
    SUFFIX .elf
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
    LINK_DEPENDS "${CMAKE_BINARY_DIR}/linker/app.ld;${CMAKE_SOURCE_DIR}/common/linker/sections.ld")
firmware_outputs(rsu_app)
