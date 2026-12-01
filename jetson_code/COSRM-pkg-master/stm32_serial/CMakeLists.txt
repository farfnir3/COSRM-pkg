cmake_minimum_required(VERSION 3.8)
project(stm32_serial)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(serial REQUIRED)
find_package(motor_angle REQUIRED)

add_executable(motor_angle_set src/motor_angle_set.cpp)
ament_target_dependencies(
  motor_angle_set
  rclcpp
  message_filters
  yaml-cpp
  serial
  motor_angle
  std_msgs
)

add_executable(exp_loop src/exp_loop.cpp)
ament_target_dependencies(
  exp_loop
  rclcpp
  message_filters
  yaml-cpp
  serial
  motor_angle
  std_msgs
)

  target_link_libraries(motor_angle_set yaml-cpp)
  target_link_libraries(exp_loop yaml-cpp)

if(BUILD_TESTING)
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

install(TARGETS
  motor_angle_set
  exp_loop
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
