cmake_minimum_required(VERSION 3.8)
project(hal_vslam)

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(isaac_ros_visual_slam_interfaces REQUIRED)
find_package(nvblox_msgs QUIET)

# Build component library (requires nvblox_msgs)
if(nvblox_msgs_FOUND)
  add_library(mesh_to_pointcloud SHARED src/mesh_to_pointcloud.cpp)
  target_compile_features(mesh_to_pointcloud PRIVATE cxx_std_17)
  ament_target_dependencies(mesh_to_pointcloud
    rclcpp
    rclcpp_components
    nvblox_msgs
    sensor_msgs
  )

  rclcpp_components_register_node(mesh_to_pointcloud
    PLUGIN "hal_vslam::MeshToPointCloudComponent"
    EXECUTABLE mesh_to_pointcloud_exec
  )

  install(TARGETS mesh_to_pointcloud
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
else()
  message(WARNING "hal_vslam: nvblox_msgs not found - skipping mesh_to_pointcloud component (nvblox not installed in this image yet)")
endif()

add_executable(odom_manager src/odom_manager.cpp)
target_compile_features(odom_manager PRIVATE cxx_std_17)
ament_target_dependencies(odom_manager
  rclcpp
  nav_msgs
  std_srvs
  isaac_ros_visual_slam_interfaces
)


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

install(TARGETS odom_manager
  DESTINATION lib/${PROJECT_NAME}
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
