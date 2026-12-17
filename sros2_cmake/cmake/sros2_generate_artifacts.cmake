# Copyright 2016-2020 Open Source Robotics Foundation, Inc.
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

function(sros2_generate_artifacts)
  # sros2_generate_artifacts(ENCLAVES <enclave_1> <enclave_2>...<enclave_n>)
  #
  # ENCLAVES (function multi-arg) takes the enclave names for which artifacts will be generated
  # SECURITY (cmake arg) if not defined or OFF, will not generate keystore/keys/permissions
  # POLICY_FILE (cmake arg) if defined, policies defined in the file will used to generate
  #   permission files for all the enclaves listed in the policy file.
  # ROS_SECURITY_KEYSTORE (env variable) will be the location of the keystore
  #
  # This is a function: the variables it uses don't leak into the caller's scope.
  # The ros2 executable is looked up once and cached in SROS2_CMAKE_ROS2_EXECUTABLE.
  if(NOT SECURITY)
    message(STATUS "Not generating security files")
    return()
  endif()

  find_program(SROS2_CMAKE_ROS2_EXECUTABLE ros2)
  if(NOT SROS2_CMAKE_ROS2_EXECUTABLE)
    message(WARNING
      "Failed to generate security artifacts: the 'ros2' executable was not found. "
      "Source a ROS 2 installation or set SROS2_CMAKE_ROS2_EXECUTABLE.")
    return()
  endif()

  if(DEFINED ENV{ROS_SECURITY_KEYSTORE})
    set(_keystore "$ENV{ROS_SECURITY_KEYSTORE}")
  else()
    set(_keystore "${DEFAULT_KEYSTORE}")
  endif()
  cmake_parse_arguments(_ARG "" "" "ENCLAVES" ${ARGN})
  set(_command "${SROS2_CMAKE_ROS2_EXECUTABLE}" security generate_artifacts -k "${_keystore}")
  if(_ARG_ENCLAVES)
    list(APPEND _command -e ${_ARG_ENCLAVES})
  endif()
  if(POLICY_FILE)
    if(EXISTS "${POLICY_FILE}")
      list(APPEND _command -p "${POLICY_FILE}")
    else()
      message(WARNING "policy file '${POLICY_FILE}' doesn't exist, skipping..")
    endif()
  endif()

  list(JOIN _command " " _command_line)
  message(STATUS "Executing: ${_command_line}")
  execute_process(
    COMMAND ${_command}
    RESULT_VARIABLE _result
    ERROR_VARIABLE _error
  )
  if(NOT _result EQUAL 0)
    message(WARNING "Failed to generate security artifacts: ${_error}")
  else()
    message(STATUS "artifacts generated successfully")
  endif()
endfunction()
