cmake_minimum_required(VERSION 3.8)
project(mapping)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(mapping_2d_node
  src/mapping_2D.cpp
)
add_executable(mapping_3d_node
  src/mapping_3D.cpp
)

target_include_directories(mapping_3d_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_include_directories(mapping_2d_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(mapping_2d_node
  rclcpp
  sensor_msgs
  nav_msgs
  cv_bridge
  visualization_msgs
  geometry_msgs
  std_msgs
  tf2
)
ament_target_dependencies(mapping_3d_node
  rclcpp
  sensor_msgs
  nav_msgs
  cv_bridge
  visualization_msgs
  geometry_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)
target_link_libraries(mapping_3d_node
  ${OpenCV_LIBRARIES}
)

install(TARGETS mapping_2d_node
  DESTINATION lib/${PROJECT_NAME}
)
target_link_libraries(mapping_2d_node
  ${OpenCV_LIBRARIES}
)

install(TARGETS mapping_3d_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY launch config worlds rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(gazebo_mapping test/test_gazebo_mapping.py TIMEOUT 60)
endif()

ament_package()
