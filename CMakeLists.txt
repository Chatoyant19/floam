cmake_minimum_required(VERSION 3.5)
project(floam)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(Ceres REQUIRED)
####print ceres info###
get_target_property(CERES_INCLUDE_DIR Ceres::ceres INTERFACE_INCLUDE_DIRECTORIES)
message(STATUS ">>> Ceres include dirs: ${CERES_INCLUDE_DIR}")

get_target_property(CERES_LIBS Ceres::ceres INTERFACE_LINK_LIBRARIES)
message(STATUS ">>> Ceres libraries: ${CERES_LIBS}")
####print ceres info###
find_package(pcl_conversions REQUIRED)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  # ${CERES_INCLUDE_DIRS}
)

# libraries
SET(Libraries
   rclcpp
   sensor_msgs
   geometry_msgs
   nav_msgs
   std_msgs
   tf2
   tf2_ros
   pcl_conversions
)

add_executable(floam_laser_processing_node
  src/laserProcessingNode.cpp
  src/laserProcessingClass.cpp
  src/lidar.cpp
)
target_link_libraries(floam_laser_processing_node
  ${PCL_LIBRARIES}
)
ament_target_dependencies(floam_laser_processing_node
  ${Libraries}
  
)

add_executable(floam_odom_estimation_node
  src/odomEstimationNode.cpp
  src/lidarOptimization.cpp
  src/lidar.cpp
  src/odomEstimationClass.cpp
)
target_link_libraries(floam_odom_estimation_node
  ${PCL_LIBRARIES}
  Ceres::ceres 
)
ament_target_dependencies(floam_odom_estimation_node
  ${Libraries}
)

# add_executable(floam_laser_mapping_node
#   src/laserMappingNode.cpp
#   src/laserMappingClass.cpp
#   src/lidar.cpp
# )
# ament_target_dependencies(floam_laser_mapping_node
#   rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs tf2 tf2_ros tf2_geometry_msgs
#   Eigen3 PCL Ceres
# )

install(TARGETS
  floam_laser_processing_node
  floam_odom_estimation_node
  # floam_laser_mapping_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY rviz
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(Eigen3 PCL Ceres)
ament_package()
