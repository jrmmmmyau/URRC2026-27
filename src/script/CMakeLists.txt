cmake_minimum_required(VERSION 3.8)
project(script)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(extraction src/extraction.cpp)
target_compile_features(extraction PUBLIC cxx_std_17)

add_executable(deposition src/deposition.cpp)
target_compile_features(deposition PUBLIC cxx_std_17)

add_executable(deposition_coupling src/deposition_coupling.cpp)
target_include_directories(deposition_coupling PRIVATE include)
target_compile_features(deposition_coupling PUBLIC cxx_std_17)
ament_target_dependencies(deposition_coupling rclcpp sensor_msgs std_msgs)

install(TARGETS extraction deposition deposition_coupling
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(deposition_kinematics_test test/deposition_kinematics_test.cpp)
  target_include_directories(deposition_kinematics_test PRIVATE include)
  target_compile_features(deposition_kinematics_test PUBLIC cxx_std_17)
  add_test(NAME deposition_kinematics COMMAND deposition_kinematics_test)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
