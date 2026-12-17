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
#   cmake -DSROS2_CMAKE_DIR=<cmake dir> -DTEST_WORK_DIR=<dir> -P test_function_scope.cmake

include("${SROS2_CMAKE_DIR}/sros2_generate_artifacts.cmake")
file(REMOVE_RECURSE "${TEST_WORK_DIR}")
unset(ENV{ROS_SECURITY_KEYSTORE})

# Without SECURITY, the call must not end the caller.
function(call_without_security)
  set(SECURITY OFF)
  sros2_generate_artifacts(ENCLAVES /test/enclave)
  set(reached_after_call TRUE PARENT_SCOPE)
endfunction()
call_without_security()
if(NOT reached_after_call)
  message(FATAL_ERROR "sros2_generate_artifacts() ended the caller when SECURITY was off")
endif()

# With SECURITY, a caller variable named PROGRAM must not replace ros2,
# and the variables used inside must not leak into the caller.
set(SECURITY ON)
set(PROGRAM "sros2_cmake_test_not_a_program")
set(DEFAULT_KEYSTORE "${TEST_WORK_DIR}/keystore")
sros2_generate_artifacts(ENCLAVES /test/enclave)
if(NOT EXISTS "${DEFAULT_KEYSTORE}/enclaves/test/enclave/cert.pem")
  message(FATAL_ERROR "the enclave was not created in ${DEFAULT_KEYSTORE}")
endif()
if(NOT PROGRAM STREQUAL "sros2_cmake_test_not_a_program")
  message(FATAL_ERROR "sros2_generate_artifacts() changed PROGRAM to '${PROGRAM}'")
endif()
foreach(var SECURITY_KEYSTORE generate_artifacts_command nb_enclaves policy
    GENERATE_ARTIFACTS_RESULT GENERATE_ARTIFACTS_ERROR _command _keystore _result)
  if(DEFINED ${var})
    message(FATAL_ERROR "sros2_generate_artifacts() left '${var}' defined in the caller")
  endif()
endforeach()
