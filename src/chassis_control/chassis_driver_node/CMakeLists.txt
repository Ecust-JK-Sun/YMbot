cmake_minimum_required(VERSION 3.8)
project(chassis_driver_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(chassis_driver_node src/chassis_driver_node.cpp)
target_include_directories(chassis_driver_node PRIVATE include/chassis_driver_node)
ament_target_dependencies(chassis_driver_node rclcpp std_msgs geometry_msgs)

install(TARGETS chassis_driver_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/chassis_motion_test DESTINATION lib/${PROJECT_NAME})
install(FILES config/route.example.yaml DESTINATION share/${PROJECT_NAME}/config)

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

ament_package()
