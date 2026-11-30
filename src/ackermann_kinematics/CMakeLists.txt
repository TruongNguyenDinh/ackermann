cmake_minimum_required(VERSION 3.8)
project(ackermann_kinematics)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(ackermann_kinematics src/ackermann_kinematics_node.cpp)
target_compile_features(ackermann_kinematics PUBLIC cxx_std_17)
ament_target_dependencies(ackermann_kinematics
  rclcpp
  geometry_msgs
  std_msgs
)

install(TARGETS ackermann_kinematics
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(kinematics_integration test/test_kinematics.py
    TIMEOUT 60
    ENV KINEMATICS_EXECUTABLE=$<TARGET_FILE:ackermann_kinematics>)
endif()

ament_package()
