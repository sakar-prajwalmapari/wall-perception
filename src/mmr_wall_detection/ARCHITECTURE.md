# MMR Wall Detection - Architecture & Data Flow

## System Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                     ROS2 Network                                 │
│                                                                   │
│  ┌──────────────┐         ┌─────────────────────┐               │
│  │ Point Cloud  │────────▶│ Wall Detection      │               │
│  │ Source       │         │ Service             │               │
│  │ (LiDAR/      │         │ /detect_walls       │               │
│  │  Camera/     │         └──────────┬──────────┘               │
│  │  PCD File)   │                    │                           │
│  └──────────────┘                    │                           │
│                                       ▼                           │
│  ┌──────────────┐         ┌─────────────────────┐               │
│  │ Occupancy    │────────▶│ Service Response    │               │
│  │ Grid Source  │         │ - Wall IDs          │               │
│  │ (Nav2 Map)   │         │ - Point Clouds      │               │
│  └──────────────┘         │ - Centroids         │               │
│                           │ - Distances         │               │
│                           └──────────┬──────────┘               │
│                                      │                           │
│                                      ▼                           │
│                           ┌─────────────────────┐               │
│                           │ Client Applications │               │
│                           │ - Nav2 Behaviors    │               │
│                           │ - Path Planners     │               │
│                           │ - Visualization     │               │
│                           └─────────────────────┘               │
└─────────────────────────────────────────────────────────────────┘
```

## Data Flow

### Input Processing

```
Input Data (2 options)
    │
    ├─── PointCloud2 ──────────────┐
    │                               │
    └─── OccupancyGrid ─┐          │
                        │          │
                        ▼          │
             Convert to PointCloud │
                        │          │
                        └──────────┘
                               │
                               ▼
                    PCL Point Cloud (XYZ)
                               │
                               ▼
                    ┌──────────────────┐
                    │ Voxel Grid       │
                    │ Downsampling     │
                    └────────┬─────────┘
                             │
                             ▼
                    ┌──────────────────┐
                    │ Normal           │
                    │ Estimation       │
                    └────────┬─────────┘
                             │
                             ▼
                    ┌──────────────────┐
                    │ Vertical Surface │
                    │ Extraction       │
                    │ (|normal_z| < θ) │
                    └────────┬─────────┘
                             │
                             ▼
                    ┌──────────────────┐
                    │ Region Growing   │
                    │ Segmentation     │
                    └────────┬─────────┘
                             │
                             ▼
                      Wall Clusters
```

### Output Generation

```
Wall Clusters
    │
    ├─── For each cluster:
    │       │
    │       ├─── Extract Points ────────────┐
    │       │                                │
    │       ├─── Compute Centroid ──────────┤
    │       │                                │
    │       └─── Calculate Distances ───────┤
    │                                        │
    │                                        ▼
    │                            ┌──────────────────┐
    │                            │ WallSegment      │
    │                            │ - cloud          │
    │                            │ - centroid       │
    │                            │ - dist_sensor    │
    │                            └────────┬─────────┘
    │                                     │
    └─────────────────────────────────────┘
                    │
                    ▼
        ┌──────────────────────┐
        │ Sort by Distance     │
        │ from Sensor          │
        └──────────┬───────────┘
                   │
                   ▼
        ┌──────────────────────┐
        │ Assign Sequential    │
        │ IDs (0, 1, 2, ...)   │
        └──────────┬───────────┘
                   │
                   ▼
        ┌──────────────────────┐
        │ Compute Relative     │
        │ Distances            │
        └──────────┬───────────┘
                   │
                   ▼
        ┌──────────────────────┐
        │ Convert to ROS       │
        │ Messages             │
        └──────────┬───────────┘
                   │
                   ▼
            Service Response
            (WallInfo[])
```

## Component Responsibilities

### Wall Detection Service Node (`wall_detection_service.cpp`)

**Responsibilities:**
- Service endpoint management
- Parameter configuration
- Input validation and conversion
- Wall processing orchestration
- Response generation

**Parameters:**
- `voxel_leaf_size`: Downsampling resolution
- `normal_radius_search`: Neighbor search radius
- `vertical_threshold`: Wall verticality threshold
- `smoothness_threshold`: Segmentation smoothness
- `min_cluster_size`: Minimum wall size

### Nav2 Wall Detector Example (`nav2_wall_detector_example.py`)

**Responsibilities:**
- Point cloud subscription
- Periodic wall detection triggering
- Visualization marker generation
- Wall cloud republishing
- Nav2 integration example

**Publishers:**
- `/wall_markers` - MarkerArray for RViz2
- `/wall_clouds` - Individual wall point clouds

### Test Clients

1. **test_client.py** - Basic service call example
2. **test_pcd_file.py** - PCD file testing utility

## Message Definitions

### WallInfo.msg

```
uint32 id                           # Sequential wall identifier
sensor_msgs/PointCloud2 wall_cloud  # Wall point cloud data
geometry_msgs/Point centroid        # Wall center position
float32 distance_from_sensor        # Distance from origin
float32 distance_from_previous_wall # Distance from previous wall
```

### DetectWalls.srv

**Request:**
```
sensor_msgs/PointCloud2 input_cloud  # Point cloud input
nav_msgs/OccupancyGrid input_grid    # Occupancy grid input
bool use_pointcloud                  # Input type selector
```

**Response:**
```
WallInfo[] walls   # Detected wall array
bool success       # Processing status
string message     # Status message
```

## Integration Points

### With Nav2

```python
# In your Nav2 behavior/plugin
from mmr_wall_detection.srv import DetectWalls

# Call service
client = node.create_client(DetectWalls, 'detect_walls')
request = DetectWalls.Request()
request.input_cloud = sensor_data
request.use_pointcloud = True

response = await client.call_async(request)

# Use detected walls
for wall in response.walls:
    # Plan path avoiding wall.centroid
    # Update costmap with wall.wall_cloud
    # Create waypoints near wall boundaries
```

### With RViz2

```yaml
# Add to your RViz config
Displays:
  - Class: rviz_default_plugins/MarkerArray
    Topic: /wall_markers
    
  - Class: rviz_default_plugins/PointCloud2
    Topic: /wall_clouds
```

## Performance Considerations

### Downsampling
- **Purpose:** Reduce computational load
- **Trade-off:** Resolution vs. speed
- **Default:** 0.05m voxel size
- **Adjust:** Larger for faster processing, smaller for accuracy

### Frame Rate Control
- **Purpose:** Avoid overloading the service
- **Implementation:** Process every Nth frame
- **Default:** Every 10th frame
- **Adjust:** Based on available compute resources

### Memory Usage
- Point cloud size depends on sensor resolution
- Downsampling significantly reduces memory footprint
- Consider using region of interest (ROI) filtering

## Fault Tolerance

### Input Validation
- Empty point cloud check
- Valid frame ID verification
- Data format validation

### Error Handling
- Service call timeout handling
- Exception catching and logging
- Graceful degradation

### Recovery
- Service auto-restart via launch file
- Client reconnection logic
- State persistence (if needed)

## Extensibility

### Custom Filters
Add pre-processing filters:
- Pass-through filter (ROI)
- Statistical outlier removal
- Radius outlier removal

### Custom Metrics
Extend WallInfo message:
- Wall orientation (normal vector)
- Wall dimensions (height, width)
- Surface roughness
- Material properties (if RGB available)

### Multiple Sensors
Aggregate data from multiple sources:
- Merge point clouds
- Sensor fusion
- Multi-resolution processing

---

**Note:** This architecture is designed for modularity and extensibility.
Each component can be modified or replaced independently while maintaining
the overall system functionality.
