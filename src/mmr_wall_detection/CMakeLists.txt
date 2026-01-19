cmake_minimum_required(VERSION 3.8)
project(mmr_wall_detection)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io features filters segmentation search)
find_package(rosidl_default_generators REQUIRED)

# Generate interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/WallInfo.msg"
  "srv/DetectWalls.srv"
  DEPENDENCIES
    sensor_msgs
    nav_msgs
    geometry_msgs
    std_msgs
)

# Include directories
include_directories(
  include
  ${PCL_INCLUDE_DIRS}
)

link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

# Wall detection service node
add_executable(wall_detection_service 
  src/wall_detection_service.cpp
)

ament_target_dependencies(wall_detection_service
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  pcl_conversions
)

target_link_libraries(wall_detection_service
  ${PCL_LIBRARIES}
)

# Link generated interfaces
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(wall_detection_service "${cpp_typesupport_target}")

# Install targets
install(TARGETS
  wall_detection_service
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files and config
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

# Install Python scripts
install(PROGRAMS
  src/test_client.py
  src/nav2_wall_detector_example.py
  src/test_pcd_file.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
