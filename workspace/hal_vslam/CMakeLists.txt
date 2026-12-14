cmake_minimum_required(VERSION 3.8)
project(hal_vslam)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(isaac_ros_cuvslam REQUIRED)
find_package(isaac_ros_visual_slam_interfaces REQUIRED)
# find_package(nvblox_msgs REQUIRED)
# find_package(nvblox_ros REQUIRED)

# nvblox disabled for now (nothing consumes its output) - uncomment to bring it back
#
#
# add_library(mesh_to_pointcloud SHARED src/mesh_to_pointcloud.cpp)
# target_compile_features(mesh_to_pointcloud PRIVATE cxx_std_17)
# target_link_libraries(mesh_to_pointcloud
#   rclcpp::rclcpp
#   rclcpp_components::component
#   ${nvblox_msgs_TARGETS}
#   ${sensor_msgs_TARGETS}
# )
# rclcpp_components_register_node(mesh_to_pointcloud
#   PLUGIN "hal_vslam::MeshToPointCloudComponent"
#   EXECUTABLE mesh_to_pointcloud_exec
# )
#
# install(TARGETS mesh_to_pointcloud
#   ARCHIVE DESTINATION lib
#   LIBRARY DESTINATION lib
#   RUNTIME DESTINATION bin
# )

add_library(mock_vio_component SHARED src/mock_vio.cpp)
target_compile_features(mock_vio_component PRIVATE cxx_std_17)
target_include_directories(mock_vio_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(mock_vio_component
  rclcpp::rclcpp
  rclcpp_components::component
  ${nav_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  tf2_ros::tf2_ros
)
rclcpp_components_register_node(mock_vio_component
  PLUGIN "hal_vslam::MockVIO"
  EXECUTABLE mock_vio
)

install(TARGETS mock_vio_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  src/anti_teleport_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
