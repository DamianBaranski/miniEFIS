# The code every unit on the CAN bus shares, from ../shared at the top of
# the repository: the protocol, the application image header and its CRC,
# and the node updater (the display unit's side of a node's bootloader).
# The RSU builds the same sources.
set(SHARED_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../shared")

idf_component_register(
    SRCS "${SHARED_DIR}/src/crc32.cpp"
         "${SHARED_DIR}/src/image.cpp"
         "${SHARED_DIR}/src/node_updater.cpp"
    INCLUDE_DIRS "${SHARED_DIR}/include")
