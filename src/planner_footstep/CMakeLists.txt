cmake_minimum_required(VERSION 3.8)
project(planner_footstep)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(g1_msgs_for_walk REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(planner_footstep_node src/planner_footstep.cpp)
target_link_libraries(planner_footstep_node
  Eigen3::Eigen)
ament_target_dependencies(planner_footstep_node
  g1_msgs_for_walk
  rclcpp
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

target_link_libraries(planner_footstep_node
  Eigen3::Eigen
)

target_include_directories(planner_footstep_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(DIRECTORY include/ DESTINATION include)

install(TARGETS planner_footstep_node
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS planner_footstep_node
  DESTINATION lib/${PROJECT_NAME})
  
 if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()


ament_package()