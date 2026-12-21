set(CMAKE_AUTOMOC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets Network SerialPort Sql Test)

add_library(gcs_core STATIC
    core/mavlink/mavlink_headers.hpp
    core/mavlink/vehicle_state.hpp
    core/mavlink/vehicle_state.cpp
    core/mavlink/mavlink_session.hpp
    core/mavlink/mavlink_session.cpp
    core/mavlink/failsafe_monitor.hpp
    core/mavlink/failsafe_monitor.cpp
    core/mavlink/parameter_manager.hpp
    core/mavlink/parameter_manager.cpp
    core/mavlink/mission_manager.hpp
    core/mavlink/mission_manager.cpp
    core/mavlink/mission_planner.hpp
    core/mavlink/mission_planner.cpp
    core/comms/transport.hpp
    core/comms/udp_transport.hpp
    core/comms/udp_transport.cpp
    core/comms/serial_transport.hpp
    core/comms/serial_transport.cpp
    core/comms/tcp_transport.hpp
    core/comms/tcp_transport.cpp
    core/map/tile_cache.hpp
    core/map/tile_cache.cpp
    core/storage/session_database.hpp
    core/storage/session_database.cpp
    core/sar/sar_types.hpp
    core/sar/sar_detection_store.hpp
    core/sar/sar_detection_store.cpp
    core/sar/sar_bridge_server.hpp
    core/sar/sar_bridge_server.cpp
    vlm/vlm_types.hpp
    vlm/vlm_utils.hpp
    vlm/vlm_utils.cpp
    vlm/vlm_supervisor.hpp
    vlm/vlm_supervisor.cpp
    vlm/vlm_worker.hpp
    vlm/vlm_worker.cpp
    ui/theme.hpp
    ui/theme.cpp
    ui/failsafe_banner_widget.hpp
    ui/failsafe_banner_widget.cpp
    ui/live_camera_widget.hpp
    ui/live_camera_widget.cpp
    ui/pfd_hud_widget.hpp
    ui/pfd_hud_widget.cpp
    ui/telemetry_panel.hpp
    ui/telemetry_panel.cpp
    ui/telemetry_plot_widget.hpp
    ui/telemetry_plot_widget.cpp
    ui/offline_map_widget.hpp
    ui/offline_map_widget.cpp
    ui/detection_pin_overlay.hpp
    ui/detection_pin_overlay.cpp
    ui/pin_popup_dialog.hpp
    ui/pin_popup_dialog.cpp
    ui/sar_panel.hpp
    ui/sar_panel.cpp
    ui/tile_prefetch_dialog.hpp
    ui/tile_prefetch_dialog.cpp
    ui/mission_panel.hpp
    ui/mission_panel.cpp
    ui/parameter_panel.hpp
    ui/parameter_panel.cpp
    ui/mavlink_console_widget.hpp
    ui/mavlink_console_widget.cpp
    ui/main_window.hpp
    ui/main_window.cpp
)

add_library(sar::gcs_core ALIAS gcs_core)

target_include_directories(gcs_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_features(gcs_core PUBLIC cxx_std_20)

target_link_libraries(gcs_core
    PUBLIC
        sar::protocol
        mavlink::ardupilotmega
        Qt6::Widgets
        Qt6::Network
        Qt6::SerialPort
        Qt6::Sql
)

if(MSVC)
    target_compile_definitions(gcs_core PUBLIC NOMINMAX WIN32_LEAN_AND_MEAN)
    target_compile_options(gcs_core PRIVATE /W4 /utf-8 /permissive-)
else()
    target_compile_options(gcs_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(SarGcs
    main.cpp
)

if(WIN32)
    set_target_properties(SarGcs PROPERTIES
        WIN32_EXECUTABLE $<IF:$<CONFIG:Release>,TRUE,FALSE>
    )
endif()

target_link_libraries(SarGcs
    PRIVATE
        gcs_core
        Qt6::Widgets
)

if(MSVC)
    target_compile_options(SarGcs PRIVATE /W4 /utf-8 /permissive-)
else()
    target_compile_options(SarGcs PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(SAR_BUILD_TESTS)
    include(GoogleTest)

    add_executable(gcs_core_tests
        tests/test_main.cpp
        tests/test_gcs_smoke.cpp
        tests/test_transports.cpp
        tests/test_mavlink_session.cpp
        tests/test_parameter_manager.cpp
        tests/test_mission_manager.cpp
        tests/test_tile_cache.cpp
        tests/test_session_database.cpp
        tests/test_sar_detection_store.cpp
        tests/test_sar_bridge_server.cpp
        tests/test_sar_ui.cpp
        tests/test_vlm_engine.cpp
        tests/test_failsafe_and_camera.cpp
        tests/test_mission_planner_and_telemetry.cpp
        tests/test_ui_widgets.cpp
    )

    target_link_libraries(gcs_core_tests
        PRIVATE
            gcs_core
            Qt6::Test
            GTest::gtest
    )

    target_compile_definitions(gcs_core_tests
        PRIVATE
            SAR_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
    )

    if(MSVC)
        target_compile_options(gcs_core_tests PRIVATE /W4 /utf-8 /permissive-)
    else()
        target_compile_options(gcs_core_tests PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    if(WIN32)
        gtest_discover_tests(gcs_core_tests
            DISCOVERY_MODE PRE_TEST
            PROPERTIES
                ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
                ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:Qt6::Core>"
        )
    else()
        gtest_discover_tests(gcs_core_tests
            DISCOVERY_MODE PRE_TEST
            PROPERTIES
                ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
        )
    endif()
endif()
