cmake_minimum_required(VERSION 3.24)

project(sar_drone VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(SAR_BUILD_TESTS "Build unit tests for sar_protocol" ON)
option(SAR_BUILD_GCS "Build Qt 6 GCS application and tests" ON)
option(SAR_BUILD_PI5_BRIDGE "Build Qt-free Raspberry Pi 5 MAVLink bridge" ON)

include(FetchContent)

set(JSON_BuildTests OFF CACHE INTERNAL "")
FetchContent_Declare(
    nlohmann_json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG v3.11.3
    GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(nlohmann_json)

if(SAR_BUILD_TESTS)
    enable_testing()
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(
        googletest
        GIT_REPOSITORY https://github.com/google/googletest.git
        GIT_TAG v1.15.2
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(googletest)
endif()

add_subdirectory(common)

if(SAR_BUILD_GCS OR SAR_BUILD_PI5_BRIDGE)
    FetchContent_Declare(
        mavlink_c_v2
        URL https://github.com/mavlink/c_library_v2/archive/d64fc6de53da2ac20b7c747a54bf656803aaa9a4.zip
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    )
    FetchContent_MakeAvailable(mavlink_c_v2)
    add_library(mavlink_ardupilotmega INTERFACE)
    add_library(mavlink::ardupilotmega ALIAS mavlink_ardupilotmega)
    target_include_directories(mavlink_ardupilotmega SYSTEM INTERFACE "${mavlink_c_v2_SOURCE_DIR}")
endif()

if(SAR_BUILD_GCS)
    add_subdirectory(gcs_cpp)
endif()

if(SAR_BUILD_PI5_BRIDGE)
    add_subdirectory(companion_pi5/mavlink_bridge)
endif()
