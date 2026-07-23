cmake_minimum_required(VERSION 2.8.3)
project(simple_takeoff)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  mavros_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS roscpp mavros_msgs geometry_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(simple_takeoff_node
  src/simple_takeoff_node.cpp
)

target_link_libraries(simple_takeoff_node
  ${catkin_LIBRARIES}
)

install(TARGETS simple_takeoff_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
