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

macro(sros2_generate_artifacts)
  # sros2_generate_artifacts(ENCLAVES <enclave_1> <enclave_1>...<enclave_1>)
  #
  # ENCLAVES (macro multi-arg) takes the enclave names for which artifacts will be generated
  # SECURITY (cmake arg) if not defined or OFF, will not generate keystore/keys/permissions
  # POLICY_FILE (cmake arg) if defined, policies defined in the file will used to generate
  #   permission files for all the enclaves listed in the policy file.
  # ROS_SECURITY_KEYSTORE (env variable) will be the location of the keystore
  if(NOT SECURITY)
    message(STATUS "Not generating security files")
    return()
  endif()
  find_program(PROGRAM ros2)

  if(DEFINED ENV{ROS_SECURITY_KEYSTORE})
    set(SECURITY_KEYSTORE $ENV{ROS_SECURITY_KEYSTORE})
  else()
    set(SECURITY_KEYSTORE ${DEFAULT_KEYSTORE})
  endif()
  cmake_parse_arguments(ros2_generate_security_artifacts "" "" "ENCLAVES" ${ARGN})
  set(generate_artifacts_command ${PROGRAM} security generate_artifacts -k ${SECURITY_KEYSTORE})
  list(LENGTH ros2_generate_security_artifacts_ENCLAVES nb_enclaves)
  if(${nb_enclaves} GREATER "0")
    list(APPEND generate_artifacts_command "-e")
    foreach(enclave ${ros2_generate_security_artifacts_ENCLAVES})
        list(APPEND generate_artifacts_command ${enclave})
    endforeach()
  endif()
  if(POLICY_FILE)
    # A relative path is relative to the directory of the calling CMakeLists.txt.
    get_filename_component(policy "${POLICY_FILE}" ABSOLUTE BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
    if(NOT EXISTS "${policy}")
      message(FATAL_ERROR "policy file '${POLICY_FILE}' doesn't exist (looked for '${policy}')")
    endif()
    list(APPEND generate_artifacts_command -p ${policy})

    # Configure again when the policy, or a file it includes with xi:include, changes.
    set(_sros2_policy_files "${policy}")
    set(_sros2_policy_index 0)
    list(LENGTH _sros2_policy_files _sros2_policy_count)
    while(_sros2_policy_index LESS _sros2_policy_count)
      list(GET _sros2_policy_files ${_sros2_policy_index} _sros2_policy_file)
      get_filename_component(_sros2_policy_dir "${_sros2_policy_file}" DIRECTORY)
      file(READ "${_sros2_policy_file}" _sros2_policy_content)
      string(REGEX MATCHALL "href=\"[^\"]+\"" _sros2_hrefs "${_sros2_policy_content}")
      foreach(_sros2_href IN LISTS _sros2_hrefs)
        string(REGEX REPLACE "^href=\"(.*)\"$" "\\1" _sros2_href "${_sros2_href}")
        get_filename_component(_sros2_included "${_sros2_href}" ABSOLUTE BASE_DIR "${_sros2_policy_dir}")
        if(EXISTS "${_sros2_included}" AND NOT "${_sros2_included}" IN_LIST _sros2_policy_files)
          list(APPEND _sros2_policy_files "${_sros2_included}")
        endif()
      endforeach()
      math(EXPR _sros2_policy_index "${_sros2_policy_index} + 1")
      list(LENGTH _sros2_policy_files _sros2_policy_count)
    endwhile()
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${_sros2_policy_files})
  endif()

  message(STATUS "Executing: ${generate_artifacts_command}")
  execute_process(
    COMMAND ${generate_artifacts_command}
    RESULT_VARIABLE GENERATE_ARTIFACTS_RESULT
    ERROR_VARIABLE GENERATE_ARTIFACTS_ERROR
  )
  if(NOT ${GENERATE_ARTIFACTS_RESULT} EQUAL 0)
    message(WARNING "Failed to generate security artifacts: ${GENERATE_ARTIFACTS_ERROR}")
  else()
    message(STATUS "artifacts generated successfully")
    # Configure again, and so generate the artifacts again, if the keystore or one of
    # the enclaves is deleted.
    set(_sros2_generated_files "${SECURITY_KEYSTORE}/enclaves/governance.p7s")
    foreach(enclave ${ros2_generate_security_artifacts_ENCLAVES})
      list(APPEND _sros2_generated_files "${SECURITY_KEYSTORE}/enclaves${enclave}/permissions.p7s")
    endforeach()
    foreach(_sros2_generated_file IN LISTS _sros2_generated_files)
      if(EXISTS "${_sros2_generated_file}")
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_sros2_generated_file}")
      endif()
    endforeach()
  endif()
endmacro()

