# SHA-1 and base64 for the WebSocket handshake (comm/SaWebSocketServer).
find_package(OpenSSL REQUIRED)

# --- RLM6843 MSS core: prebuilt library + its public headers copied into this plugin ---
add_library(arc_mss_core SHARED IMPORTED)
set_target_properties(arc_mss_core PROPERTIES
    IMPORTED_LOCATION "${CMAKE_CURRENT_SOURCE_DIR}/lib/libarc_mss_core.so"
    INTERFACE_INCLUDE_DIRECTORIES "${CMAKE_CURRENT_SOURCE_DIR}/lib/include"
    # Host mode of diagnostics.h: needs only <stdint.h>, not the firmware/TI headers.
    # MAX_TRACKS must match RLM6843 mmw_config.h (currently 8), otherwise DiagnosticsData_u layout differs.
    INTERFACE_COMPILE_DEFINITIONS "DIAGNOSTICS_DESCRIPTOR_GENERATION;MAX_TRACKS=8"
)

add_library(SaPlugin SHARED
    src/SaPlugin.cpp
    src/SaRadar.cpp
    src/SaSky.cpp
    src/SaAnchor.cpp
    src/LinkModel/SaLinkModel.cpp
    src/LinkModel/SaSimpleLink.cpp
    src/comm/SaMavlinkLink.cpp
    src/comm/SaWebSocketServer.cpp
)

target_include_directories(SaPlugin PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(SaPlugin PRIVATE
    gz-sim${GZ_SIM_VER}::gz-sim${GZ_SIM_VER}
    arc_mss_core
    OpenSSL::Crypto
)

# .so goes to build/ because run-simulation.sh looks for plugins there.
set_target_properties(SaPlugin PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
)