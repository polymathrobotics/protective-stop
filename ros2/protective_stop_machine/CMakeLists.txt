# SPDX-FileCopyrightText: 2026 Polymath Robotics, Inc.
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.8)
project(protective_stop_machine)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
# libcurl is a system dep (rosdep libcurl-dev), so ament_auto skips it.
find_package(CURL REQUIRED)
find_package(pstop_c REQUIRED)
find_package(pstop_common REQUIRED)

# Typed, validated parameters (SR-M-01 floors are the timing.* bounds).
generate_parameter_library(${PROJECT_NAME}_parameters
  src/${PROJECT_NAME}_params.yaml
)

# app_version for the fleet check-in payload — single source of truth is
# package.xml, so extract it here rather than hardcoding a second copy.
file(READ ${CMAKE_CURRENT_SOURCE_DIR}/package.xml _pkg_xml)
string(REGEX MATCH "<version>([0-9]+\\.[0-9]+\\.[0-9]+)</version>" _ "${_pkg_xml}")
set(PSTOP_MACHINE_APP_VERSION "${CMAKE_MATCH_1}")

# Composable component library; the executable is code-generated below.
add_library(${PROJECT_NAME} SHARED
  src/machine_bridge_node.cpp
  src/software_backend.cpp
  src/hardware_backend.cpp
  src/announce.cpp
  src/fleet_checkin.cpp
)
target_compile_definitions(${PROJECT_NAME} PRIVATE
  PSTOP_MACHINE_APP_VERSION="${PSTOP_MACHINE_APP_VERSION}")
# set ros2 distro humble for maintainance
if("$ENV{ROS_DISTRO}" STREQUAL "humble")
  target_compile_definitions(${PROJECT_NAME} PRIVATE ROS2_HUMBLE)
endif()
target_include_directories(${PROJECT_NAME} PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>"
)
target_link_libraries(${PROJECT_NAME}
  PUBLIC
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    diagnostic_updater::diagnostic_updater
    ${lifecycle_msgs_TARGETS}
    ${diagnostic_msgs_TARGETS}
    ${protective_stop_msg_TARGETS}
    ${PROJECT_NAME}_parameters
  PRIVATE
    # pstop_c is an implementation detail, not public API.
    pstop_c::pstop
    pstop_c::transport_udp
    pstop_common::pstop_common
    rclcpp_components::component
    CURL::libcurl
    magic_enum::magic_enum
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "protective_stop_machine::MachineBridgeNode"
  EXECUTABLE machine_bridge_node
)

# ${PROJECT_NAME}_parameters is a header-only INTERFACE target (compiled into the
# component .so), so it needs no separate install.
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # Tests link the component library instead of recompiling its sources.
  ament_add_gtest(test_json_lite test/test_json_lite.cpp)
  target_include_directories(test_json_lite PRIVATE include)

  # Operator-authorization policy (SAFETY): unlisted remote = stop-only (may STOP,
  # never re-arm); only a listed operator may re-arm. Header-only decision fn, no
  # ROS runtime / no pstop link.
  ament_add_gtest(test_admission_policy test/test_admission_policy.cpp)
  target_include_directories(test_admission_policy PRIVATE include)

  # Fleet overview check-in (announce) payload builder — header-inline,
  # network-free. Verifies the JSON shape matches the host runner's announce
  # (name+port core) plus the additive machine/status fields. No POST, no live fleet.
  ament_add_gtest(test_announce test/test_announce.cpp)
  target_include_directories(test_announce PRIVATE include)

  # Fleet DEVICE check-in — network-free. build_checkin_payload / checkin_state /
  # checkin_endpoint are header-inline; the disabled-when-empty guard is exercised
  # via the real FleetCheckin (linked from the component lib), which never touches
  # the network when the base URL is empty. Locks the ESP32 fleet_ota_checkin()
  # schema (device_type="machine" + required fields).
  ament_add_gtest(test_fleet_checkin test/test_fleet_checkin.cpp)
  target_include_directories(test_fleet_checkin PRIVATE include)
  target_link_libraries(test_fleet_checkin ${PROJECT_NAME} CURL::libcurl)

  # Pure /state.json -> MachineSnapshot mapping (SR-M-03 / DU-9).
  ament_add_gtest(test_hardware_parse test/test_hardware_parse.cpp)
  target_link_libraries(test_hardware_parse ${PROJECT_NAME} CURL::libcurl)

  # Hardware backend HTTP/threading against a loopback stub + closed port (SR-M-03).
  ament_add_gtest(test_hardware_backend test/test_hardware_backend.cpp)
  target_include_directories(test_hardware_backend PRIVATE test)
  target_link_libraries(test_hardware_backend ${PROJECT_NAME} CURL::libcurl)

  # Software backend counts a bonded-then-silent remote as a heartbeat-timeout
  # stop (real loopback UDP, hand-built BOND frame).
  ament_add_gtest(test_software_backend test/test_software_backend.cpp)
  target_include_directories(test_software_backend PRIVATE test
    $<TARGET_PROPERTY:pstop_c::pstop,INTERFACE_INCLUDE_DIRECTORIES>)
  target_link_libraries(test_software_backend ${PROJECT_NAME} CURL::libcurl)

  # Lifecycle transitions + spun-executor runtime paths (SR-M-01 / SR-M-07).
  ament_add_gtest(test_lifecycle test/test_lifecycle.cpp)
  target_link_libraries(test_lifecycle ${PROJECT_NAME})

  # test_node_runtime drives the loopback HTTP stub (http_stub.hpp) directly.
  ament_add_gtest(test_node_runtime test/test_node_runtime.cpp)
  target_include_directories(test_node_runtime PRIVATE test
    $<TARGET_PROPERTY:pstop_c::pstop,INTERFACE_INCLUDE_DIRECTORIES>)
  target_link_libraries(test_node_runtime ${PROJECT_NAME} CURL::libcurl)
endif()

ament_package()
