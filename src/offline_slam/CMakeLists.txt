cmake_minimum_required(VERSION 3.8)
project(offline_slam)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()
# graph_based_slam と同じ（ros-humble-libg2o の g2o を使う）
add_compile_definitions(G2O_USE_VENDORED_CERES)

find_package(ament_cmake REQUIRED)
# rclcpp はメッセージの直列化（rclcpp::Serialization）だけに使う。rclcpp::init・ノードは使わない
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(ndt_omp_ros2 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree search registration)
find_package(g2o REQUIRED COMPONENTS g2o::core g2o::types_slam3d g2o::solver_eigen)
find_package(yaml-cpp REQUIRED)
find_package(OpenMP REQUIRED)

add_library(offline_slam_core STATIC
  src/config.cpp
  src/bag_io.cpp
  src/ndt.cpp
  src/scan_matcher.cpp
  src/loop_closure.cpp
  src/pose_correction.cpp
)
target_include_directories(offline_slam_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${PCL_INCLUDE_DIRS}
)
target_compile_definitions(offline_slam_core PUBLIC ${PCL_DEFINITIONS})
ament_target_dependencies(offline_slam_core
  rclcpp
  rosbag2_cpp
  rosbag2_storage
  sensor_msgs
  geometry_msgs
  pcl_conversions
  ndt_omp_ros2
)
target_link_libraries(offline_slam_core
  ${PCL_LIBRARIES}
  g2o::core
  g2o::types_slam3d
  g2o::solver_eigen
  yaml-cpp
  OpenMP::OpenMP_CXX
)

add_executable(offline_slam src/main.cpp)
target_link_libraries(offline_slam offline_slam_core)
install(TARGETS offline_slam RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pose_correction test/test_pose_correction.cpp)
  target_link_libraries(test_pose_correction offline_slam_core)
  ament_add_gtest(test_reorder_buffer test/test_reorder_buffer.cpp)
  target_link_libraries(test_reorder_buffer offline_slam_core)
endif()

ament_package()
