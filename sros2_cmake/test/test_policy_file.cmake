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
#   cmake -DSROS2_CMAKE_DIR=<cmake dir> -DFIXTURE_DIR=<policy_fixture dir> -DTEST_WORK_DIR=<dir>
#     -P test_policy_file.cmake

unset(ENV{ROS_SECURITY_KEYSTORE})
file(REMOVE_RECURSE "${TEST_WORK_DIR}")
file(COPY "${FIXTURE_DIR}/" DESTINATION "${TEST_WORK_DIR}/src")
set(src "${TEST_WORK_DIR}/src")
set(build "${TEST_WORK_DIR}/build")
set(permissions "${build}/keystore/enclaves/fixture/talker/permissions.xml")

function(expect_permissions topic)
  if(NOT EXISTS "${permissions}")
    message(FATAL_ERROR "${permissions} doesn't exist")
  endif()
  file(READ "${permissions}" content)
  if(NOT content MATCHES "<topic>rt/${topic}</topic>")
    message(FATAL_ERROR "${permissions} doesn't allow '${topic}'")
  endif()
endfunction()

function(run)
  execute_process(COMMAND ${ARGN} RESULT_VARIABLE result OUTPUT_VARIABLE out ERROR_VARIABLE err)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "'${ARGN}' failed:\n${out}\n${err}")
  endif()
endfunction()

# A relative POLICY_FILE is relative to the source directory, and its includes are used.
run("${CMAKE_COMMAND}" -S "${src}" -B "${build}"
  "-DSROS2_CMAKE_DIR=${SROS2_CMAKE_DIR}" -DPOLICY_FILE=policy/fixture.policy.xml)
expect_permissions(chatter)
expect_permissions(news)

# Editing an included file regenerates the permissions on the next build.
execute_process(COMMAND "${CMAKE_COMMAND}" -E sleep 1)
file(READ "${src}/policy/common/topics.xml" topics)
string(REPLACE "news" "weather" topics "${topics}")
file(WRITE "${src}/policy/common/topics.xml" "${topics}")
run("${CMAKE_COMMAND}" --build "${build}")
expect_permissions(weather)

# A deleted keystore is generated again on the next build.
file(REMOVE_RECURSE "${build}/keystore")
run("${CMAKE_COMMAND}" --build "${build}")
expect_permissions(weather)

# A POLICY_FILE that doesn't exist is an error.
execute_process(
  COMMAND "${CMAKE_COMMAND}" -S "${src}" -B "${TEST_WORK_DIR}/build_missing"
    "-DSROS2_CMAKE_DIR=${SROS2_CMAKE_DIR}" -DPOLICY_FILE=policy/missing.policy.xml
  RESULT_VARIABLE result OUTPUT_VARIABLE out ERROR_VARIABLE err)
if(result EQUAL 0 OR NOT err MATCHES "policy file 'policy/missing.policy.xml' doesn't exist")
  message(FATAL_ERROR "a missing POLICY_FILE didn't fail the configure:\n${out}\n${err}")
endif()
