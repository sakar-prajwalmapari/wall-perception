# MMR Wall Detection

ROS2 service package for detecting walls from PointCloud2 or OccupancyGrid data, compatible with Nav2.

## Overview

This package provides a ROS2 service that accepts either:
- `sensor_msgs/PointCloud2` - 3D point cloud data
- `nav_msgs/OccupancyGrid` - 2D occupancy grid (automatically converted to point cloud)

It returns individual wall segments with:
- Unique wall IDs
- Point cloud data for each wall
- Centroid location in map frame
- Distance from sensor
- Distance from previous wall

## Features

- **Nav2 Compatible**: Uses standard ROS2 message types compatible with Nav2
- **Dual Input Support**: Accepts both PointCloud2 and OccupancyGrid
- **Wall Segmentation**: Uses PCL region growing for robust wall detection
- **Configurable Parameters**: Adjustable detection parameters via ROS2 parameters
- **Unique Wall IDs**: Each wall gets a unique identifier

## Dependencies

- ROS2 (Humble/Iron/Rolling)
- PCL (Point Cloud Library)
- pcl_ros
- pcl_conversions
- sensor_msgs
- nav_msgs
- geometry_msgs

## Building

```bash
cd ~/ros2_ws
colcon build --packages-select mmr_wall_detection
source install/setup.bash
```

## Usage

### Launch the service:

```bash
ros2 launch mmr_wall_detection wall_detection.launch.py
```

### Call the service:

```bash
ros2 service call /detect_walls mmr_wall_detection/srv/DetectWalls "{use_pointcloud: true, input_cloud: {header: {frame_id: 'map'}}}"
```

### Service Interface

**Service Name:** `/detect_walls`

**Request:**
- `sensor_msgs/PointCloud2 input_cloud` - Input point cloud
- `nav_msgs/OccupancyGrid input_grid` - Input occupancy grid
- `bool use_pointcloud` - True to use point cloud, false for occupancy grid

**Response:**
- `WallInfo[] walls` - Array of detected walls
- `bool success` - Processing status
- `string message` - Status message

**WallInfo Message:**
- `uint32 id` - Unique wall identifier
- `sensor_msgs/PointCloud2 wall_cloud` - Wall point cloud
- `geometry_msgs/Point centroid` - Wall centroid in map frame
- `float32 distance_from_sensor` - Distance from sensor origin
- `float32 distance_from_previous_wall` - Distance from previous wall

## Parameters

- `voxel_leaf_size` (default: 0.05) - Voxel grid downsampling size
- `normal_radius_search` (default: 0.2) - Radius for normal estimation
- `vertical_threshold` (default: 0.8) - Z-normal threshold for wall detection
- `smoothness_threshold` (default: 20.0) - Smoothness threshold in degrees
- `min_cluster_size` (default: 250) - Minimum points per wall cluster

## Integration with Nav2

This package outputs wall data in standard ROS2 message types, making it compatible with Nav2:

```python
from mmr_wall_detection.srv import DetectWalls

# In your Nav2 node
client = node.create_client(DetectWalls, 'detect_walls')
request = DetectWalls.Request()
request.input_cloud = your_pointcloud  # From your sensor
request.use_pointcloud = True
future = client.call_async(request)

# Process response
response = await future
for wall in response.walls:
    # Use wall.centroid for navigation planning
    # Use wall.wall_cloud for obstacle avoidance
    pass
```

## Example: Using with Point Cloud

```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from mmr_wall_detection.srv import DetectWalls
from sensor_msgs.msg import PointCloud2

class WallDetector(Node):
    def __init__(self):
        super().__init__('wall_detector')
        self.client = self.create_client(DetectWalls, 'detect_walls')
        self.subscription = self.create_subscription(
            PointCloud2,
            '/your_pointcloud_topic',
            self.pointcloud_callback,
            10)
    
    def pointcloud_callback(self, msg):
        request = DetectWalls.Request()
        request.input_cloud = msg
        request.use_pointcloud = True
        
        future = self.client.call_async(request)
        future.add_done_callback(self.response_callback)
    
    def response_callback(self, future):
        response = future.result()
        if response.success:
            self.get_logger().info(f'Detected {len(response.walls)} walls')
            for wall in response.walls:
                self.get_logger().info(
                    f'Wall {wall.id}: centroid at '
                    f'({wall.centroid.x:.2f}, {wall.centroid.y:.2f}, {wall.centroid.z:.2f})')

def main():
    rclpy.init()
    node = WallDetector()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

## License

Apache-2.0

## Author

sakar04
