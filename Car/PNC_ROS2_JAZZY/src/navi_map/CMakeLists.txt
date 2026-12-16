cmake_minimum_required(VERSION 3.16)
project(navi_map)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(ros1_compat REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/StateMsg.msg
  DEPENDENCIES std_msgs
)

include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

set(NAVI_MAP_DEPS
  ros1_compat
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  cv_bridge
  image_transport
  tf2
  tf2_geometry_msgs
  pcl_ros
  pcl_conversions
)

add_executable(ransac_ground_node src/groud_ransac.cpp)
ament_target_dependencies(ransac_ground_node ${NAVI_MAP_DEPS})
target_link_libraries(ransac_ground_node ${PCL_LIBRARIES})

add_executable(map_maintain_node src/MapMaintain.cpp)
ament_target_dependencies(map_maintain_node ${NAVI_MAP_DEPS})
target_link_libraries(map_maintain_node yaml-cpp)

add_executable(read_pcd_node src/readPCD.cpp)
ament_target_dependencies(read_pcd_node ${NAVI_MAP_DEPS})
target_link_libraries(read_pcd_node ${PCL_LIBRARIES})

add_executable(navi_map_missionmaker src/missionmaker.cpp)
ament_target_dependencies(navi_map_missionmaker ${NAVI_MAP_DEPS})
target_link_libraries(navi_map_missionmaker yaml-cpp)

install(TARGETS
  ransac_ground_node
  map_maintain_node
  read_pcd_node
  navi_map_missionmaker
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config launch maps rviz PCD DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/obstacle_only_map_publisher.py
  scripts/inflated_map_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
