cmake_minimum_required(VERSION 3.16)
project(front2end_search)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_BUILD_TYPE Release)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(ros1_compat REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(decomp_ros_utils REQUIRED)
find_package(decomp_ros_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(Protobuf REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED COMPONENTS io)
find_package(ompl REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

find_path(OMPL_COMPAT_INCLUDE_DIR
  NAMES ompl/base/spaces/ReedsSheppStateSpace.h
  PATHS /opt/ros/jazzy/include/ompl-1.7 /usr/include/ompl-1.7 /usr/include/ompl-1.6
)
find_library(OMPL_COMPAT_LIBRARY
  NAMES ompl
  PATHS /opt/ros/jazzy/lib/x86_64-linux-gnu /usr/lib/x86_64-linux-gnu
)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/StateMsg.msg
  msg/SingleMinco.msg
  msg/MincoTraj.msg
  msg/Trajectory.msg
  srv/SendPath.srv
  DEPENDENCIES std_msgs geometry_msgs nav_msgs builtin_interfaces
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

set(THIRD_PARTY_INCLUDE_DIRS ${PROJECT_SOURCE_DIR}/thirdparty)
set(PLAN_UTILS_INCLUDE_DIRS ${PROJECT_SOURCE_DIR}/include/plan_utils)

include_directories(
  include
  ${THIRD_PARTY_INCLUDE_DIRS}
  ${PLAN_UTILS_INCLUDE_DIRS}
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp
  ${OpenCV_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${OMPL_INCLUDE_DIRS}
  ${ompl_INCLUDE_DIRS}
  ${OMPL_COMPAT_INCLUDE_DIR}
  ${EIGEN3_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIRS}
)

protobuf_generate_cpp(PROTO_SRCS PROTO_HDRS proto/minco_config.proto)

set(FRONT2END_DEPS
  ros1_compat
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  visualization_msgs
  builtin_interfaces
  cv_bridge
  image_transport
  tf2
  tf2_geometry_msgs
  pcl_ros
  pcl_conversions
  decomp_ros_utils
  decomp_ros_msgs
  ackermann_msgs
)

set(SEARCH_SRCS
  src/search/kino_astar.cpp
  src/search/astar.cpp
  src/search/jps.cpp
  src/search/rrt.cpp
)

add_executable(planning_server
  src/app/PlanningServer.cpp
  src/test/traj_optimizer.cpp
  ${SEARCH_SRCS}
  ${PROTO_SRCS}
)
ament_target_dependencies(planning_server ${FRONT2END_DEPS})
target_link_libraries(planning_server
  yaml-cpp
  ${Protobuf_LIBRARIES}
  ${OMPL_COMPAT_LIBRARY}
  ${PCL_LIBRARIES}
  ${cpp_typesupport_target}
)

add_executable(astar_PlanningServer
  src/app/astar_PlanningServer.cpp
  src/test/traj_optimizer.cpp
  src/search/astar.cpp
  ${PROTO_SRCS}
)
ament_target_dependencies(astar_PlanningServer ${FRONT2END_DEPS})
target_link_libraries(astar_PlanningServer
  yaml-cpp
  ${Protobuf_LIBRARIES}
  ${OMPL_COMPAT_LIBRARY}
  ${PCL_LIBRARIES}
  ${cpp_typesupport_target}
)

install(TARGETS planning_server astar_PlanningServer DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config launch rviz roadpoint DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(${FRONT2END_DEPS} rosidl_default_runtime)
ament_package()
