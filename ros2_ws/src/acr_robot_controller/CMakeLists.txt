cmake_minimum_required(VERSION 3.8)
project(acr_robot_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
add_definitions(-Dlinux)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(anscer_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)

include_directories(
  include
  ${PROJECT_SOURCE_DIR}/include/acr_robot_controller
)

add_executable(acr_robot_controller
  src/LowerLevelInterface.cpp
  src/LowerLevelComputations.cpp
  src/RosClass.cpp
  src/RoboteqController.cpp
  src/RoboteqDevice.cpp
)

ament_target_dependencies(acr_robot_controller
  geometry_msgs
  rclcpp
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  anscer_msgs
  rclcpp_action
  sensor_msgs
)

# modbus is likely a system library
target_link_libraries(acr_robot_controller modbus)

install(TARGETS acr_robot_controller
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
