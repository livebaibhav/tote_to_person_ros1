cmake_minimum_required(VERSION 3.8)
project(graph_creator_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(graph_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GraphCreatorMode.msg"
  "msg/EdgeCreationType.msg"
  "msg/EdgeDirectionCreationType.msg"
  "msg/GraphCreatorState.msg"
  "msg/GraphGeneratorConfig.msg"
  "msg/SelectedGraphElements.msg"
  "msg/SnapPoseConfig.msg"
  "srv/SetGraphCreatorMode.srv"
  "srv/SetEdgeCreationType.srv"
  "srv/SetEdgeDirectionCreationType.srv"
  "srv/GetGraphCreatorState.srv"
  "srv/GenerateGraph.srv"
  "srv/SetSnapPose.srv"
  DEPENDENCIES geometry_msgs graph_msgs std_msgs
)

ament_package()
