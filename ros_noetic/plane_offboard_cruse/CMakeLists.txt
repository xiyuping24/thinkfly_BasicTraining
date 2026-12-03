cmake_minimum_required(VERSION 3.0.2)
project(plane_autotakeoff)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  mavros_msgs              
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp std_msgs mavros_msgs   # ★ 加 mavros_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(plane_autotakeoff_lib
  src/planeautotakeoff.cpp
  src/callbacks.cpp
  src/takeoffs.cpp
  src/waits.cpp
  src/run.cpp
  src/sends.cpp
)

add_executable(plane_autotakeoff_node
  src/main.cpp
)

target_link_libraries(plane_autotakeoff_node
  plane_autotakeoff_lib
  ${catkin_LIBRARIES}
)
