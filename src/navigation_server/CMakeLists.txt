cmake_minimum_required(VERSION 3.8)
project(navigation_server)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Threads REQUIRED)

# Public planning interface; keep its package and service names stable.
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/PlanPath.srv"
  DEPENDENCIES geometry_msgs nav_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

# ROS-independent planning algorithms, shared by the planner and verifier.
add_library(navigation_planning INTERFACE)
target_compile_features(navigation_planning INTERFACE cxx_std_17)
target_include_directories(navigation_planning INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(navsrv src/planning/navigation_server.cpp)
ament_target_dependencies(navsrv rclcpp geometry_msgs nav_msgs std_msgs)
target_link_libraries(navsrv navigation_planning "${cpp_typesupport_target}")

add_executable(map_verifier_server src/planning/map_verifier_server.cpp)
ament_target_dependencies(map_verifier_server rclcpp nav_msgs geometry_msgs)
target_link_libraries(map_verifier_server navigation_planning "${cpp_typesupport_target}")

# One node with two controller implementations, selected by pure_pursuit.
add_library(navigation_control STATIC
  src/control/cmd_vel_publisher.cpp
  src/control/pure_pursuit_controller.cpp
  src/control/waypoint_controller.cpp
)
target_compile_features(navigation_control PUBLIC cxx_std_17)
target_include_directories(navigation_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(navigation_control rclcpp nav_msgs std_msgs geometry_msgs tf2)

add_executable(cmd_vel_publisher src/control/cmd_vel_publisher_node.cpp)
target_link_libraries(cmd_vel_publisher navigation_control)
ament_target_dependencies(cmd_vel_publisher rclcpp nav_msgs std_msgs geometry_msgs)

# Standalone command-line tools.
add_executable(map_publisher src/tools/map_publisher.cpp)
ament_target_dependencies(map_publisher rclcpp nav_msgs ament_index_cpp)

add_executable(plan_client src/tools/plan_client.cpp)
ament_target_dependencies(plan_client rclcpp geometry_msgs nav_msgs)
target_link_libraries(plan_client "${cpp_typesupport_target}")

# Interactive map publisher and fake robot for manual testing.
add_executable(test_map_publisher src/testing/test_map_publisher.cpp)
ament_target_dependencies(test_map_publisher
  rclcpp nav_msgs geometry_msgs visualization_msgs ament_index_cpp)
target_link_libraries(test_map_publisher Threads::Threads)

add_executable(cmd_vel_test_publisher src/testing/cmd_vel_test_publisher.cpp)
ament_target_dependencies(cmd_vel_test_publisher rclcpp nav_msgs std_msgs geometry_msgs tf2)

install(TARGETS
  navsrv map_verifier_server cmd_vel_publisher map_publisher plan_client
  test_map_publisher cmd_vel_test_publisher
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch maps tools docs DESTINATION share/${PROJECT_NAME})
install(FILES README.md LICENSE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_planning test/test_planning.cpp)
  target_link_libraries(test_planning navigation_planning)
  add_test(NAME navigation_planning COMMAND test_planning)

  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
