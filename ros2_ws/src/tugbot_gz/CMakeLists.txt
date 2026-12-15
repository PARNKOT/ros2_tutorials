cmake_minimum_required(VERSION 3.20)
project(tugbot_gz)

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
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(PCL 1.14 REQUIRED COMPONENTS common io filters search segmentation visualization)

add_library(tugbot_clustering STATIC src/clustering.cpp src/box3d.cpp)
target_compile_features(tugbot_clustering PUBLIC cxx_std_17)
target_link_libraries(tugbot_clustering PUBLIC pcl_common pcl_filters pcl_search pcl_segmentation)

add_executable(point_cloud_convert src/point_cloud_cluster.cpp)
target_link_libraries(point_cloud_convert PRIVATE
  tugbot_clustering rclcpp::rclcpp ${std_msgs_TARGETS} ${sensor_msgs_TARGETS}
  pcl_io pcl_visualization)

add_executable(point_cloud_viewer src/point_cloud_viewer.cpp)
target_link_libraries(point_cloud_viewer PRIVATE tugbot_clustering pcl_io pcl_visualization)

add_executable(ground_truth_tf src/ground_truth_tf.cpp)
target_compile_features(ground_truth_tf PRIVATE cxx_std_17)
target_link_libraries(ground_truth_tf PRIVATE
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${tf2_msgs_TARGETS}
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_ros::tf2_ros)

# install c++ executables
install(TARGETS
  point_cloud_convert
  point_cloud_viewer
  ground_truth_tf
  DESTINATION lib/${PROJECT_NAME})

# Install resources
install(
  DIRECTORY
    launch
    config
    worlds
  DESTINATION share/${PROJECT_NAME}
)

# install python executables
install(
  PROGRAMS
    scripts/imu_processor.py
  DESTINATION lib/${PROJECT_NAME}
)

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
