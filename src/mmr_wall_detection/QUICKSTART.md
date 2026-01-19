# Quick Start Guide - MMR Wall Detection

## Installation

The package has been built successfully. Make sure to source your workspace:

```bash
source ~/ros2_ws/install/setup.bash
```

## Running the Wall Detection Service

### Option 1: Service Only

Launch just the wall detection service:

```bash
ros2 launch mmr_wall_detection wall_detection.launch.py
```

Then call the service manually with your point cloud data:

```bash
ros2 service call /detect_walls mmr_wall_detection/srv/DetectWalls "{use_pointcloud: true}"
```

### Option 2: Full Nav2 Integration

Launch the service with the Nav2 integration example:

```bash
ros2 launch mmr_wall_detection nav2_wall_detection.launch.py pointcloud_topic:=/your/pointcloud/topic
```

This will:
- Start the wall detection service
- Subscribe to your point cloud topic
- Process frames and detect walls
- Publish visualization markers to `/wall_markers`
- Publish individual wall clouds to `/wall_clouds`

## Testing with Sample Data

### Option A: Using a PCD File

If you have a PCD file (like from your original application):

1. Start the wall detection service:

```bash
ros2 launch mmr_wall_detection wall_detection.launch.py
```

2. In another terminal, run the PCD test script:

```bash
ros2 run mmr_wall_detection test_pcd_file.py /path/to/your/file.pcd
```

**Note:** This requires `open3d` and `numpy`. Install with:
```bash
pip install open3d numpy
```

### Option B: Using pcl_ros to Publish PCD

Convert PCD to a ROS2 topic using `pcl_ros`:

```bash
ros2 run pcl_ros pcd_to_pointcloud your_file.pcd 0.1 _frame_id:=map
```

Then launch the wall detection:

```bash
ros2 launch mmr_wall_detection nav2_wall_detection.launch.py pointcloud_topic:=/cloud_pcd
```

## Visualization

To visualize the detected walls in RViz2:

```bash
ros2 run rviz2 rviz2
```

Add these displays:
- MarkerArray: `/wall_markers` - Shows wall centroids and labels
- PointCloud2: `/wall_clouds` - Shows individual wall point clouds

## Service Interface

**Request:**
```
sensor_msgs/PointCloud2 input_cloud
nav_msgs/OccupancyGrid input_grid
bool use_pointcloud  # true for point cloud, false for occupancy grid
```

**Response:**
```
WallInfo[] walls
  - uint32 id
  - sensor_msgs/PointCloud2 wall_cloud
  - geometry_msgs/Point centroid
  - float32 distance_from_sensor
  - float32 distance_from_previous_wall
bool success
string message
```

## Parameters

Edit [config/wall_detection_params.yaml](config/wall_detection_params.yaml):

- `voxel_leaf_size`: Downsampling resolution (default: 0.05m)
- `normal_radius_search`: Normal estimation radius (default: 0.2m)
- `vertical_threshold`: Max |normal_z| for walls (default: 0.8)
- `smoothness_threshold`: Region growing smoothness (default: 20.0°)
- `min_cluster_size`: Minimum points per wall (default: 250)

## Integration with Your Nav2 System

The package outputs standard ROS2 messages compatible with Nav2:

```python
from mmr_wall_detection.srv import DetectWalls

# In your Nav2 behavior/plugin
client = node.create_client(DetectWalls, 'detect_walls')
request = DetectWalls.Request()
request.input_cloud = current_scan  # From your LiDAR/camera
request.use_pointcloud = True

response = await client.call_async(request)

for wall in response.walls:
    # Use wall.centroid for navigation planning
    # wall.centroid.x, wall.centroid.y, wall.centroid.z
    # Use wall.wall_cloud for obstacle avoidance
    pass
```

## Differences from Original Code

The ROS2 service node version:
- ✅ Accepts both PointCloud2 and OccupancyGrid inputs
- ✅ Returns walls with unique IDs
- ✅ Provides centroid locations in map frame
- ✅ Compatible with Nav2 message types
- ✅ Configurable via ROS2 parameters
- ✅ Can be called as a service from any node
- ✅ Includes visualization examples
- ✅ No need for file I/O - works with live data

## Troubleshooting

**Service not available:**
- Check if the service is running: `ros2 service list | grep detect_walls`
- Check logs: `ros2 node info /wall_detection_service`

**No walls detected:**
- Check input point cloud has sufficient points
- Adjust `min_cluster_size` parameter
- Adjust `vertical_threshold` for your environment
- Verify point cloud coordinate frame

**Python dependencies:**
- Ensure you have: `empy==3.3.4`, `catkin_pkg`, `lark`
- Install: `pip install empy==3.3.4 catkin_pkg lark`

## Next Steps

1. Test with your actual robot sensor data
2. Adjust parameters for your environment
3. Integrate into your Nav2 navigation stack
4. Add custom behaviors based on detected walls
