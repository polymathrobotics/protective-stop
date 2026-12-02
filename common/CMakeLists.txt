# SPDX-FileCopyrightText: 2026 Polymath Robotics, Inc.
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.14)
project(pstop_common NONE)

add_library(pstop_common INTERFACE)
target_include_directories(pstop_common INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<INSTALL_INTERFACE:include/pstop_common>
)

install(TARGETS pstop_common EXPORT pstop_commonTargets)
install(FILES pstop_aux_channel.h DESTINATION include/pstop_common)
install(EXPORT pstop_commonTargets
  NAMESPACE pstop_common::
  FILE pstop_commonConfig.cmake
  DESTINATION share/pstop_common/cmake
)
install(FILES package.xml DESTINATION share/pstop_common)
