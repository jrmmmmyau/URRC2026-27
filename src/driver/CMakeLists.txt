cmake_minimum_required(VERSION 3.8)
project(driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(driver_node
  src/driver_node.cpp
  src/driver/driver.cpp
)


target_include_directories(driver_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(driver_node
  rclcpp
  geometry_msgs
  std_msgs
  sensor_msgs
)


add_executable(teleop_driver_node
  src/teleop_driver_node.cpp
  src/driver/teleop_driver.cpp
)
target_compile_features(teleop_driver_node PRIVATE cxx_std_17)

target_include_directories(teleop_driver_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(teleop_driver_node
  rclcpp
  geometry_msgs
  std_msgs
  sensor_msgs
)

install(
  TARGETS driver_node teleop_driver_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(steering_settler_test test/steering_settler_test.cpp)
  target_include_directories(steering_settler_test PRIVATE include)
  target_compile_features(steering_settler_test PRIVATE cxx_std_17)
  add_test(NAME steering_settler COMMAND steering_settler_test)
endif()

ament_package()
