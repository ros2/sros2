cmake_minimum_required(VERSION 3.20)
project(sros2_cmake)

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_test REQUIRED)
  ament_add_test(test_generation_errors
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${CMAKE_COMMAND}"
      "-DSROS2_CMAKE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/cmake"
      "-DFIXTURE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/test/generation_errors_fixture"
      "-DTEST_WORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/test_generation_errors"
      -P "${CMAKE_CURRENT_SOURCE_DIR}/test/test_generation_errors.cmake"
    TIMEOUT 60)
endif()

ament_package(
  CONFIG_EXTRAS "sros2_cmake-extras.cmake"
)

install(
  DIRECTORY cmake
  DESTINATION share/${PROJECT_NAME}
)
