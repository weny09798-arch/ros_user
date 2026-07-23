cmake_minimum_required(VERSION 2.8.3)
project(offboard_node)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  mavros_msgs
  geometry_msgs
  std_msgs
  uart_screen_cpp
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES offboard_node
  CATKIN_DEPENDS roscpp mavros_msgs geometry_msgs std_msgs uart_screen_cpp
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

# Build the offboard_node library (for potential reuse)
add_library(offboard_node
  src/offboard_node.cpp
  src/smooth_mover.cpp
)

target_link_libraries(offboard_node
  ${catkin_LIBRARIES}
)

# Build the executable
add_executable(offboard_node_node
  src/main.cpp
)

target_link_libraries(offboard_node_node
  offboard_node
  ${catkin_LIBRARIES}
)

# Build the target publisher node
add_executable(target_publisher_node
  src/target_publisher.cpp
)

target_link_libraries(target_publisher_node
  ${catkin_LIBRARIES}
)

install(TARGETS offboard_node offboard_node_node target_publisher_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
