cmake_minimum_required(VERSION 3.16...3.26)

# LiDAR input type — selected at build time:
#   catkin build se3_lio --cmake-args -DLIDAR_TYPE=hesai
set(LIDAR_TYPE "hesai" CACHE STRING "LiDAR input type: ouster | hesai | livox | velodyne")
if(LIDAR_TYPE STREQUAL "livox")
    add_compile_definitions(LIDAR_LIVOX)
    set(SE3_LIO_NEED_LIVOX TRUE)
elseif(LIDAR_TYPE STREQUAL "hesai")
    add_compile_definitions(LIDAR_HESAI)
elseif(LIDAR_TYPE STREQUAL "velodyne")
    add_compile_definitions(LIDAR_VELODYNE)
elseif(LIDAR_TYPE STREQUAL "ouster")
    add_compile_definitions(LIDAR_OUSTER)
else()
    message(FATAL_ERROR "Unknown LIDAR_TYPE '${LIDAR_TYPE}' (expected: ouster | hesai | livox | velodyne)")
endif()
message(STATUS "SE3-LIO LiDAR input type: ${LIDAR_TYPE}")

set(SE3_LIO_CATKIN_COMPONENTS
    roscpp
    rospy
    pcl_conversions
    pcl_ros
    std_msgs
    sensor_msgs
    nav_msgs
    geometry_msgs
    tf2_ros
    rosbag
    message_generation
)
if(SE3_LIO_NEED_LIVOX)
    list(APPEND SE3_LIO_CATKIN_COMPONENTS livox_ros_driver2)
endif()

find_package(catkin REQUIRED COMPONENTS ${SE3_LIO_CATKIN_COMPONENTS})
find_package(PCL REQUIRED)
catkin_package()

# Reach workspace shared offline bag helper
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../../../../include)

set(SE3_LIO_CPP_INSTALL_DIR ${PROJECT_SOURCE_DIR}/../cpp/se3_lio/install)
set(SE3_LIO_CPP_DIR ${PROJECT_SOURCE_DIR}/../cpp/se3_lio)
if(EXISTS ${SE3_LIO_CPP_INSTALL_DIR})
    message(STATUS "Using installed SE3-LIO C++ core library from ${SE3_LIO_CPP_INSTALL_DIR}...")
    link_directories(${SE3_LIO_CPP_INSTALL_DIR}/lib/se3_lio)

    add_executable(lio_node src/lio_node.cpp)
    target_link_libraries(lio_node ${catkin_LIBRARIES} core synchronizer pipeline Sophus::Sophus)
    target_include_directories(lio_node
        PRIVATE
        ${catkin_INCLUDE_DIRS}
        ${SE3_LIO_CPP_INSTALL_DIR}/include/se3_lio
    )
elseif (EXISTS ${SE3_LIO_CPP_DIR})
    message(STATUS "Building SE3-LIO C++ core library from source...")
    add_subdirectory(
        ${PROJECT_SOURCE_DIR}/../cpp/se3_lio
        ${CMAKE_CURRENT_BINARY_DIR}/se3_lio
    )
    include_directories(${PROJECT_SOURCE_DIR}/../cpp)

    add_executable(lio_node ${CMAKE_CURRENT_SOURCE_DIR}/src/lio_node.cpp)
    target_link_libraries(lio_node ${catkin_LIBRARIES} se3_lio::synchronizer se3_lio::pipeline)
    target_include_directories(lio_node
        PRIVATE
        ${catkin_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}/src
    )

else()
    message(FATAL_ERROR "SE3-LIO C++ core library not found. Please build the C++ core first.")
endif()

# Python (rospy) node — optional
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/scripts/se3_lio_node.py)
  catkin_install_python(PROGRAMS
      scripts/se3_lio_node.py
      DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
endif()
