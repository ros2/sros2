cmake_minimum_required(VERSION 3.20)
project(secure_chatter)

find_package(ament_cmake REQUIRED)
find_package(sros2_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING AND SECURITY)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_secure_chatter.py
    ENV
      ROS_SECURITY_KEYSTORE=${CMAKE_INSTALL_PREFIX}/ros2_security/keystore
      ROS_SECURITY_ENABLE=true
      ROS_SECURITY_STRATEGY=Enforce
      RMW_IMPLEMENTATION=rmw_cyclonedds_cpp)
endif()

ament_package()

set(POLICY_FILE "${CMAKE_CURRENT_SOURCE_DIR}/security/chatter.policy.xml")
sros2_generate_artifacts(ENCLAVES /secure_chatter/talker /secure_chatter/listener)
