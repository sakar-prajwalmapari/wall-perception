cmake_minimum_required(VERSION 3.10)
project(compute_normals)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(PCL REQUIRED)
find_package(octomap REQUIRED)
find_package(pcl_conversions REQUIRED)

include_directories(${PCL_INCLUDE_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_executable(compute_normals compute_normals_livox.cpp)
add_executable(compute_euclid compute_euclid.cpp)
add_executable(compute compute.cpp)
add_executable(wall_segment wall_segment.cpp)
add_executable(uuid_seq uuid_seq.cpp)
add_executable(extract_wall extract_wall.cpp)
add_executable(detect detect.cpp)
add_executable(wall_segmentation_livox wall_segmentation_livox.cpp)
add_executable(validate validate.cpp)
add_executable(reconstruct reconstruct.cpp)
add_executable(mopping mopping.cpp)
add_executable(detect_obj reconstruct1.cpp)

ament_target_dependencies(mopping
  rclcpp
  sensor_msgs
  nav_msgs
  pcl_conversions
)

target_link_libraries(compute_normals ${PCL_LIBRARIES})
target_link_libraries(compute_euclid ${PCL_LIBRARIES})
target_link_libraries(compute ${PCL_LIBRARIES})
target_link_libraries(wall_segment ${PCL_LIBRARIES})
target_link_libraries(wall_segmentation_livox ${PCL_LIBRARIES})
target_link_libraries(uuid_seq ${PCL_LIBRARIES})
target_link_libraries(extract_wall ${PCL_LIBRARIES})
target_link_libraries(validate ${PCL_LIBRARIES})
target_link_libraries(detect ${PCL_LIBRARIES})
target_link_libraries(reconstruct ${PCL_LIBRARIES})
target_link_libraries(mopping ${PCL_LIBRARIES})
target_link_libraries(detect_obj ${PCL_LIBRARIES})
