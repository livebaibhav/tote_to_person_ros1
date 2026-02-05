cmake_minimum_required(VERSION 3.8)
project(graph_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Vertex.msg"
  "msg/Edge.msg"
  "msg/Property.msg"
  "msg/GraphMetaData.msg"
  "msg/Graph.msg"
  "srv/GetGraph.srv"
  "srv/SaveGraph.srv"
  "srv/LoadGraph.srv"
  "srv/GetGraphPlan.srv"
  DEPENDENCIES geometry_msgs nav_msgs std_msgs
)

ament_package()
