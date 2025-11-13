cmake_minimum_required(VERSION 3.5)
project(acr_robot_controller)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find ROS2 packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(anscer_msgs REQUIRED)

# Find the modbus library
find_library(MODBUS_LIBRARY NAMES modbus)
if(NOT MODBUS_LIBRARY)
  message(FATAL_ERROR "modbus library not found")
endif()

# Add include directories
include_directories(include)

# Define the executable
add_executable(acr_robot_controller
  src/LowerLevelInterface.cpp
  src/LowerLevelComputations.cpp
  src/RosClass.cpp
  src/RoboteqController.cpp
  src/RoboteqDevice.cpp
)

# Link dependencies
ament_target_dependencies(acr_robot_controller
  rclcpp
  rclcpp_action
  geometry_msgs
  std_msgs
  sensor_msgs
  anscer_msgs
)
# Link the modbus library separately
target_link_libraries(acr_robot_controller ${MODBUS_LIBRARY})

# Installation rules
install(TARGETS acr_robot_controller
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# Add the ament_package() call at the end
ament_package()
