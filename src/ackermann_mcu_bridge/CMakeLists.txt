cmake_minimum_required(VERSION 3.8)
project(ackermann_mcu_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(mcu_bridge src/mcu_bridge_node.cpp)
target_compile_features(mcu_bridge PUBLIC cxx_std_17)
ament_target_dependencies(mcu_bridge rclcpp sensor_msgs std_msgs)
install(TARGETS mcu_bridge DESTINATION lib/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()
