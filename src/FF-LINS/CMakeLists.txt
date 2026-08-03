cmake_minimum_required(VERSION 3.10)
project(ff_lins)

## Build Options

set(CMAKE_CXX_STANDARD 17)
# LIO eval workspace: Hesai uses PointCloud2; skip livox_ros_driver
add_definitions(-DDISABLE_LIVOX)
if (CMAKE_BUILD_TYPE STREQUAL Release)
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -O3")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -O3")
endif()

## ThirdParty Libraries

# glog
list(APPEND CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)

# abseil
set(ABSL_PROPAGATE_CXX_STD ON CACHE BOOL "" FORCE)
set(ABSL_BUILD_TESTING OFF CACHE BOOL "" FORCE)
add_subdirectory(thirdparty/abseil-cpp-20230125.0)

## FF-LINS

# FF-LINS Library
add_subdirectory(ff_lins)

## Executable

# ROS interface (no livox_ros_driver — Hesai/Velodyne/Ouster via PointCloud2)
find_package(catkin REQUIRED COMPONENTS
    roscpp std_msgs sensor_msgs nav_msgs geometry_msgs
    pcl_conversions rosbag tf2_ros)
catkin_package(
    LIBRARIES
    CATKIN_DEPENDS roscpp std_msgs sensor_msgs nav_msgs geometry_msgs
                   pcl_conversions rosbag tf2_ros)
include_directories(
    ${catkin_INCLUDE_DIRS})

# FF-LINS ROS
include_directories(
    ${PROJECT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/ff_lins)
add_executable(${PROJECT_NAME}_ros
    ROS/main.cc
    ROS/fusion.cc
    ROS/lidar/lidar_converter.cc
    ROS/lidar/lidar_viewer_rviz.cc)

add_dependencies(${PROJECT_NAME}_ros ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(${PROJECT_NAME}_ros
    ${catkin_LIBRARIES}
    ff_lins
    stdc++fs)

# PCL
find_package(PCL REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})
target_link_libraries(${PROJECT_NAME}_ros ${PCL_LIBRARIES})
