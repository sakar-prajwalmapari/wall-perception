# Message definition for a single detected wall

# Unique identifier for this wall
uint32 id

# Point cloud data for this wall segment
sensor_msgs/PointCloud2 wall_cloud

# Centroid location in map frame
geometry_msgs/Point centroid

# Distance from sensor origin
float32 distance_from_sensor

# Distance from previous wall in the sequence
float32 distance_from_previous_wall
