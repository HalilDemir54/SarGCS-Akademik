add_library(sar_protocol STATIC
    src/types.cpp
    src/geo.cpp
    src/framing.cpp
    src/messages.cpp
    src/clock_sync.cpp
)

add_library(sar::protocol ALIAS sar_protocol)

target_include_directories(sar_protocol
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(sar_protocol PUBLIC cxx_std_20)

target_link_libraries(sar_protocol
    PRIVATE
        nlohmann_json::nlohmann_json
)

if(MSVC)
    target_compile_options(sar_protocol PRIVATE /W4 /utf-8 /permissive-)
else()
    target_compile_options(sar_protocol PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(SAR_BUILD_TESTS)
    include(GoogleTest)

    add_executable(sar_protocol_tests
        tests/test_types_smoke.cpp
        tests/test_geo.cpp
        tests/test_dedup.cpp
        tests/test_framing.cpp
        tests/test_messages.cpp
        tests/test_clock_sync.cpp
    )

    target_link_libraries(sar_protocol_tests
        PRIVATE
            sar::protocol
            GTest::gtest_main
    )

    if(MSVC)
        target_compile_options(sar_protocol_tests PRIVATE /W4 /utf-8 /permissive-)
    else()
        target_compile_options(sar_protocol_tests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    gtest_discover_tests(sar_protocol_tests)
endif()
