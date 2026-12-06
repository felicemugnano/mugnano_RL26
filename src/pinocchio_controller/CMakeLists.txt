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
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)
find_package(proxsuite REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
if(TARGET cereal::cereal)
  set_target_properties(cereal::cereal PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES /usr/include)
endif()
find_package(g1_msgs_for_walk REQUIRED)
find_package(rclcpp_action REQUIRED)

add_library(pinocchio_robot_model src/pinocchio_modello_robot.cpp)
target_include_directories(pinocchio_robot_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(pinocchio_robot_model PUBLIC
  pinocchio::pinocchio
  Eigen3::Eigen)


add_library(GraspServer src/GraspServer.cpp)
target_include_directories(GraspServer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(GraspServer PUBLIC
  pinocchio::pinocchio
  Eigen3::Eigen)
ament_target_dependencies(GraspServer PUBLIC
  rclcpp 
  rclcpp_action 
  std_msgs 
  g1_msgs_for_walk)
  

add_library(MyQp src/MyQp.cpp)
target_include_directories(MyQp PUBLIC /opt/ros/humble/include)
target_include_directories(MyQp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(MyQp PUBLIC
  pinocchio::pinocchio	
  Eigen3::Eigen)

add_executable(pinocchio_controller_node src/pinocchio_controller_node.cpp)
target_link_libraries(pinocchio_controller_node
  pinocchio_robot_model
  MyQp
  Eigen3::Eigen
  GraspServer)
ament_target_dependencies(pinocchio_controller_node
  g1_msgs_for_walk
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs)

add_executable(odom_pelvis_tf_node src/odom_pelvis_tf.cpp)
ament_target_dependencies(odom_pelvis_tf_node
  rclcpp
  geometry_msgs
  tf2_ros
  tf2
  nav_msgs)
  
add_executable(delivery_manager src/delivery_manager.cpp)
ament_target_dependencies(delivery_manager
  rclcpp 
  rclcpp_action 
  geometry_msgs 
  nav2_msgs 
  tf2_ros 
  g1_msgs_for_walk
  tf2_geometry_msgs)
install(TARGETS delivery_manager DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)

install(TARGETS pinocchio_robot_model
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS pinocchio_controller_node odom_pelvis_tf_node
  DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY launch config rviz_conf maps
  DESTINATION share/${PROJECT_NAME}
)
  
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
