cmake_minimum_required(VERSION 3.10)
project(wall_segmentation)

# =========================
# Dependencies
# =========================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)
find_package(octomap REQUIRED)

include_directories(
  ${PCL_INCLUDE_DIRS}
)

add_definitions(${PCL_DEFINITIONS})

# =========================
# Executables
# =========================
add_executable(compute_normals src/compute_normals_livox.cpp)
add_executable(compute_euclid  src/compute_euclid.cpp)
add_executable(compute         src/compute.cpp)
add_executable(wall_segment    src/wall_segment.cpp)
add_executable(uuid_seq        src/uuid_seq.cpp)
add_executable(extract_wall   src/extract_wall.cpp)
add_executable(detect          src/detect.cpp)
add_executable(wall_segmentation_livox src/wall_segmentation_livox.cpp)
add_executable(validate        src/validate.cpp)
add_executable(reconstruct     src/reconstruct.cpp)
add_executable(mopping         src/mopping.cpp)

# =========================
# ROS dependencies (ONLY where needed)
# =========================
ament_target_dependencies(mopping
  rclcpp
  sensor_msgs
  nav_msgs
  pcl_conversions
)

# =========================
# Link Libraries
# =========================
set(PCL_TARGETS
  compute_normals
  compute_euclid
  compute
  wall_segment
  uuid_seq
  extract_wall
  detect
  wall_segmentation_livox
  validate
  reconstruct
)

foreach(target ${PCL_TARGETS})
  target_link_libraries(${target}
    ${PCL_LIBRARIES}
  )
endforeach()

target_link_libraries(mopping
  ${PCL_LIBRARIES}
  octomap
)

# =========================
# Install ALL executables
# =========================
install(TARGETS
  compute_normals
  compute_euclid
  compute
  wall_segment
  uuid_seq
  extract_wall
  detect
  wall_segmentation_livox
  validate
  reconstruct
  mopping
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
