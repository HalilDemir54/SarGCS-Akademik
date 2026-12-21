add_library(sar_bridge_core STATIC
    include/sar_bridge/mavlink_headers.hpp
    include/sar_bridge/link.hpp
    include/sar_bridge/link_uri.hpp
    include/sar_bridge/serial_link.hpp
    include/sar_bridge/udp_link.hpp
    include/sar_bridge/tcp_link.hpp
    include/sar_bridge/telemetry_buffer.hpp
    include/sar_bridge/bridge_config.hpp
    include/sar_bridge/mavlink_router.hpp
    include/sar_bridge/rpc_server.hpp
    src/socket_platform.hpp
    src/link_uri.cpp
    src/serial_link.cpp
    src/udp_link.cpp
    src/tcp_link.cpp
    src/telemetry_buffer.cpp
    src/bridge_config.cpp
    src/mavlink_router.cpp
    src/rpc_server.cpp
)

add_library(sar::bridge_core ALIAS sar_bridge_core)

target_include_directories(sar_bridge_core
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(sar_bridge_core PUBLIC cxx_std_20)

target_link_libraries(sar_bridge_core
    PUBLIC
        sar::protocol
        mavlink::ardupilotmega
    PRIVATE
        nlohmann_json::nlohmann_json
)

if(WIN32)
    target_link_libraries(sar_bridge_core PRIVATE ws2_32)
endif()

if(MSVC)
    target_compile_definitions(sar_bridge_core PUBLIC NOMINMAX WIN32_LEAN_AND_MEAN)
    target_compile_options(sar_bridge_core PRIVATE /W4 /utf-8 /permissive-)
else()
    target_compile_options(sar_bridge_core PRIVATE -Wall -Wextra -Wpedantic -Werror=return-type)
endif()

add_executable(sar_mav_bridge
    src/main.cpp
)

target_link_libraries(sar_mav_bridge
    PRIVATE
        sar_bridge_core
)

if(MSVC)
    target_compile_options(sar_mav_bridge PRIVATE /W4 /utf-8 /permissive-)
else()
    target_compile_options(sar_mav_bridge PRIVATE -Wall -Wextra -Wpedantic -Werror=return-type)
endif()

if(SAR_BUILD_TESTS)
    include(GoogleTest)

    add_executable(sar_mav_bridge_tests
        tests/test_link_uri.cpp
        tests/test_telemetry_buffer.cpp
        tests/test_mavlink_router.cpp
        tests/test_rpc_server.cpp
        tests/test_loopback_links.cpp
    )

    target_link_libraries(sar_mav_bridge_tests
        PRIVATE
            sar_bridge_core
            nlohmann_json::nlohmann_json
            GTest::gtest_main
    )

    if(MSVC)
        target_compile_options(sar_mav_bridge_tests PRIVATE /W4 /utf-8 /permissive-)
    else()
        target_compile_options(sar_mav_bridge_tests PRIVATE -Wall -Wextra -Wpedantic -Werror=return-type)
    endif()

    gtest_discover_tests(sar_mav_bridge_tests)
endif()
