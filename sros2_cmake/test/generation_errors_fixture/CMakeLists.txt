# Copyright 2026 Open Source Robotics Foundation, Inc.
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

cmake_minimum_required(VERSION 3.20)
project(sros2_cmake_generation_errors_fixture NONE)

include("${SROS2_CMAKE_DIR}/sros2_generate_artifacts.cmake")
set(DEFAULT_KEYSTORE "${CMAKE_BINARY_DIR}/keystore")
set(SECURITY ON)
# Enclave names must be absolute, so ros2 security generate_artifacts fails.
sros2_generate_artifacts(ENCLAVES not/absolute)
