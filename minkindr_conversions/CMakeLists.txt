cmake_minimum_required(VERSION 3.5)
project(minkindr_conversions)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

#############
# Header-only INTERFACE target
#############
add_library(minkindr_conversions INTERFACE)
target_include_directories(minkindr_conversions INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${tf2_geometry_msgs_INCLUDE_DIRS}
)

ament_target_dependencies(minkindr_conversions INTERFACE
  rclcpp
  geometry_msgs
  tf2_eigen
  tf2_geometry_msgs
)

install(DIRECTORY include/
  DESTINATION include
)

# Export include directories for downstream packages.
ament_export_include_directories(include)

ament_package()
