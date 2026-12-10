# Copyright 2021 eve autonomy inc. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.5)
project(eve_cmd_gate)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-unused-parameter)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(eve_cmd_gate SHARED
  src/eve_cmd_gate.cpp
)

rclcpp_components_register_node(eve_cmd_gate
  PLUGIN "eve_cmd_gate::EveCmdGate"
  EXECUTABLE eve_cmd_gate_node)

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)

  # Unit test of eve_cmd_gate (run with an isolated ROS_DOMAIN_ID)
  ament_add_ros_isolated_gtest(test_eve_cmd_gate
    test/test_eve_cmd_gate.cpp
  )
  target_include_directories(test_eve_cmd_gate PRIVATE include)
  target_link_libraries(test_eve_cmd_gate eve_cmd_gate)
  ament_target_dependencies(test_eve_cmd_gate
    rclcpp
    autoware_adapi_v1_msgs
    autoware_state_machine_msgs
    tier4_external_api_msgs
    tier4_api_utils
    eve_cmd_gate_msgs
  )
endif()

ament_auto_package(INSTALL_TO_SHARE
  launch
)
