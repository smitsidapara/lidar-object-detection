cmake_minimum_required(VERSION 3.16)
project(lidar_object_detection LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# Without this the program is built without optimisation and runs many times slower.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# The detector itself knows nothing about ROS.
add_library(detector STATIC src/detector.cpp src/kitti.cpp)
target_include_directories(detector PUBLIC include)

add_executable(detect_drive src/detect_drive.cpp)
target_link_libraries(detect_drive detector)

add_executable(kitti_player_node src/kitti_player_node.cpp)
target_link_libraries(kitti_player_node detector)
ament_target_dependencies(kitti_player_node rclcpp sensor_msgs)

add_executable(detector_node src/detector_node.cpp)
target_link_libraries(detector_node detector)
ament_target_dependencies(detector_node geometry_msgs rclcpp sensor_msgs visualization_msgs)

install(TARGETS detect_drive kitti_player_node detector_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_detector tests/test_detector.cpp)
  target_link_libraries(test_detector detector)
endif()

ament_package()
