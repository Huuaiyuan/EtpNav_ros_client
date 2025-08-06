cmake_minimum_required(VERSION 3.0.2)
project(lidar2depth)


add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  image_transport
  pcl_conversions
  pcl_ros
  roscpp
  rospy
  sensor_msgs
  geometry_msgs
  std_msgs
  tf2_ros
  message_generation
)

 add_message_files(
   FILES
   Mesh.msg
   Submap.msg
 )

 add_service_files(
  FILES
  GetMap.srv
  GetPoses.srv
  GetStamps.srv
)

generate_messages(DEPENDENCIES std_msgs geometry_msgs sensor_msgs)

find_package(OpenCV REQUIRED)
message(WARNING "OpenCV_VERSION: ${OpenCV_VERSION}")


set(CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)
find_package(Eigen3)


catkin_package(
  INCLUDE_DIRS CATKIN_DEPENDS roscpp rospy std_msgs tf2_ros
  CATKIN_DEPENDS message_runtime
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PROJECT_SOURCE_DIR}/src/camera
)

add_executable(lidar2depth src/lidar2depth.cpp)

target_link_libraries(lidar2depth 
  ${catkin_LIBRARIES} 
  ${OpenCV_LIBS} 
  ${PCL_LIBRARIES} 
)


#add_library(lidar2depthImage SHARED
#  src/camera/create_camera.cpp)

add_executable(lidar2depthImage src/lidar2depthImage.cpp src/camera/create_camera.cpp)

target_link_libraries(lidar2depthImage 
  ${catkin_LIBRARIES} 
  ${OpenCV_LIBS} 
  ${PCL_LIBRARIES} 
)


