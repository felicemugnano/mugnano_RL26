cmake_minimum_required(VERSION 3.8)
project(pinocchio_controller)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)
find_package(proxsuite REQUIRED)
find_package(g1_msgs_for_walk REQUIRED)

# Libreria con il wrapper di Pinocchio (header in include/, cpp in src/)
add_library(pinocchio_robot_model src/pinocchio_modello_robot.cpp)
target_include_directories(pinocchio_robot_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(pinocchio_robot_model PUBLIC
  pinocchio::pinocchio
  Eigen3::Eigen)


add_library(MyQp src/MyQp.cpp)
target_include_directories(MyQp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(MyQp PUBLIC
  pinocchio::pinocchio	
  proxsuite::proxsuite
  Eigen3::Eigen)

# Nodo controller (header-only: foot_force.hpp e wbc_qp.hpp stanno in include/)
add_executable(pinocchio_controller_node src/pinocchio_controller_node.cpp)
target_link_libraries(pinocchio_controller_node
  pinocchio_robot_model
  MyQp
  Eigen3::Eigen)
ament_target_dependencies(pinocchio_controller_node
  g1_msgs_for_walk
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs)

install(DIRECTORY include/ DESTINATION include)

install(TARGETS pinocchio_robot_model
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS pinocchio_controller_node
  DESTINATION lib/${PROJECT_NAME})
  
 if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
