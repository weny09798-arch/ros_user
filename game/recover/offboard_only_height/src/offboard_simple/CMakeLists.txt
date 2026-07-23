cmake_minimum_required(VERSION 2.8.3)
project(offboard_simple)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  mavros_msgs
)

catkin_package()

include_directories(${catkin_INCLUDE_DIRS})

add_executable(offboard_simple_node src/offboard_simple.cpp)
target_link_libraries(offboard_simple_node ${catkin_LIBRARIES})
