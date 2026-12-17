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

# Run with:
#   cmake -DSROS2_CMAKE_DIR=<cmake dir> -DFIXTURE_DIR=<generation_errors_fixture dir>
#     -DTEST_WORK_DIR=<dir> -P test_generation_errors.cmake

unset(ENV{ROS_SECURITY_KEYSTORE})
file(REMOVE_RECURSE "${TEST_WORK_DIR}")

# A failed generation must fail the configure, and show the tool's error.
execute_process(
  COMMAND "${CMAKE_COMMAND}" -S "${FIXTURE_DIR}" -B "${TEST_WORK_DIR}/build"
    "-DSROS2_CMAKE_DIR=${SROS2_CMAKE_DIR}"
  RESULT_VARIABLE result OUTPUT_VARIABLE out ERROR_VARIABLE err)
if(result EQUAL 0)
  message(FATAL_ERROR "a failed generation didn't fail the configure:\n${out}\n${err}")
endif()
if(NOT err MATCHES "Failed to generate security artifacts")
  message(FATAL_ERROR "missing 'Failed to generate security artifacts' in:\n${err}")
endif()
if(NOT err MATCHES "'not/absolute' is not a valid enclave name")
  message(FATAL_ERROR "the error of ros2 security is not in the message:\n${err}")
endif()
