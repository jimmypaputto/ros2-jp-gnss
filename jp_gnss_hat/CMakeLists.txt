cmake_minimum_required(VERSION 3.11)
project(jp_gnss_hat)

# gnsshat release fetched when no system install is found; bump here only.
set(JP_GNSSHAT_GIT_TAG v3.0.1)
string(REGEX REPLACE "^v" "" JP_GNSSHAT_MIN_VERSION "${JP_GNSSHAT_GIT_TAG}")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 20)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rcl REQUIRED)
find_package(rcl_yaml_param_parser REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(jp_gnss_hat_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)

# gnsshat — jimmypaputto/gnsshat driver (https://github.com/jimmypaputto/gnsshat)
# Uses system-installed version if available, otherwise fetches ${JP_GNSSHAT_GIT_TAG}
# from GitHub.
# System dependency: libgpiod-dev (sudo apt install libgpiod-dev)
find_library(GNSSHAT_LIBRARY gnsshat)
find_path(GNSSHAT_INCLUDE_DIR jimmypaputto/GnssHat.hpp)

if(GNSSHAT_LIBRARY AND GNSSHAT_INCLUDE_DIR)
    set(_gnsshat_version "unknown")
    set(_gnsshat_version_hpp "${GNSSHAT_INCLUDE_DIR}/jimmypaputto/Version.hpp")
    if(EXISTS "${_gnsshat_version_hpp}")
        file(STRINGS "${_gnsshat_version_hpp}" _gnsshat_version_line
            REGEX "^#define GNSS_HAT_VERSION \"[^\"]+\"")
        if(_gnsshat_version_line MATCHES "\"([^\"]+)\"")
            set(_gnsshat_version "${CMAKE_MATCH_1}")
        endif()
    endif()
    message(STATUS "Found system gnsshat ${_gnsshat_version}: ${GNSSHAT_LIBRARY}")
    if(_gnsshat_version STREQUAL "unknown"
            OR _gnsshat_version VERSION_LESS JP_GNSSHAT_MIN_VERSION)
        message(WARNING
            "System gnsshat version ${_gnsshat_version} is older than the supported "
            "${JP_GNSSHAT_MIN_VERSION}. Update it (sudo make install in gnsshat) "
            "or remove it to fetch ${JP_GNSSHAT_GIT_TAG} from GitHub.")
    endif()
else()
    message(STATUS "System gnsshat not found — fetching ${JP_GNSSHAT_GIT_TAG} from GitHub")
    include(FetchContent)
    FetchContent_Declare(gnsshat
        GIT_REPOSITORY https://github.com/jimmypaputto/gnsshat.git
        GIT_TAG ${JP_GNSSHAT_GIT_TAG}
        GIT_SHALLOW TRUE
    )
    FetchContent_GetProperties(gnsshat)
    if(NOT gnsshat_POPULATED)
        FetchContent_Populate(gnsshat)
        add_subdirectory(${gnsshat_SOURCE_DIR} ${gnsshat_BINARY_DIR} EXCLUDE_FROM_ALL)
    endif()
    set(GNSSHAT_FETCHED TRUE)
endif()

add_executable(
    gnss_node
    src/Config.cpp
    src/Converter.cpp
    src/GnssNode.cpp
    src/GraphCheck.cpp
    src/Main.cpp
    src/Ntrip.cpp
    src/Rtk.cpp
)
ament_target_dependencies(
    gnss_node
    rcl
    rcl_yaml_param_parser
    rclcpp
    rclcpp_lifecycle
    lifecycle_msgs
    std_msgs
    sensor_msgs
    geometry_msgs
    diagnostic_msgs
    ament_index_cpp
    jp_gnss_hat_msgs
)
target_link_libraries(gnss_node gnsshat yaml-cpp)

# ---- Unit tests ----
if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)

    set(JP_GNSS_LIB_SOURCES
        src/Config.cpp
        src/Converter.cpp
        src/GraphCheck.cpp
        src/Ntrip.cpp
        src/Rtk.cpp
    )

    macro(jp_gnss_hat_add_test TARGET_NAME TEST_SOURCE)
        ament_add_gtest(${TARGET_NAME} ${TEST_SOURCE} ${JP_GNSS_LIB_SOURCES})
        ament_target_dependencies(${TARGET_NAME}
            rclcpp rclcpp_lifecycle std_msgs sensor_msgs geometry_msgs
            diagnostic_msgs jp_gnss_hat_msgs)
        target_link_libraries(${TARGET_NAME} gnsshat yaml-cpp)
        target_compile_definitions(${TARGET_NAME} PRIVATE
            JP_GNSS_HAT_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    endmacro()

    jp_gnss_hat_add_test(test_config    test/test_config.cpp)
    jp_gnss_hat_add_test(test_converter test/test_converter.cpp)
    jp_gnss_hat_add_test(test_rtk       test/test_rtk.cpp)
    jp_gnss_hat_add_test(test_ntrip     test/test_ntrip.cpp)
    jp_gnss_hat_add_test(test_graph_check test/test_graph_check.cpp)
endif()

install(
    DIRECTORY config/
    DESTINATION share/${PROJECT_NAME}/config/
)

install(
    DIRECTORY launch/
    DESTINATION share/${PROJECT_NAME}/launch/
)

install(
    TARGETS gnss_node
    DESTINATION lib/${PROJECT_NAME}
)

if(GNSSHAT_FETCHED)
    install(TARGETS gnsshat LIBRARY DESTINATION lib)
endif()

ament_package()
