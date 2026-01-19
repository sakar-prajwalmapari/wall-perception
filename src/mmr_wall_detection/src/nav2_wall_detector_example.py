#!/usr/bin/env python3
"""
Example: Wall Detection Integration with Nav2
This shows how to use the wall detection service with a point cloud subscriber
and publish wall information for Nav2 navigation.
"""

import rclpy
from rclpy.node import Node
from mmr_wall_detection.srv import DetectWalls
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray, Marker
from geometry_msgs.msg import Point


class Nav2WallDetector(Node):
    def __init__(self):
        super().__init__('nav2_wall_detector')
        
        # Parameters
        self.declare_parameter('pointcloud_topic', '/point_cloud')
        self.declare_parameter('process_every_n_frames', 10)
        
        self.pointcloud_topic = self.get_parameter('pointcloud_topic').value
        self.process_every_n = self.get_parameter('process_every_n_frames').value
        self.frame_count = 0
        
        # Service client
        self.client = self.create_client(DetectWalls, 'detect_walls')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for wall detection service...')
        
        # Subscribers
        self.subscription = self.create_subscription(
            PointCloud2,
            self.pointcloud_topic,
            self.pointcloud_callback,
            10)
        
        # Publishers for visualization and Nav2
        self.wall_marker_pub = self.create_publisher(
            MarkerArray, 
            '/wall_markers', 
            10)
        
        self.wall_cloud_pub = self.create_publisher(
            PointCloud2,
            '/wall_clouds',
            10)
        
        self.get_logger().info(f'Nav2 Wall Detector ready, subscribing to {self.pointcloud_topic}')
    
    def pointcloud_callback(self, msg):
        self.frame_count += 1
        
        # Process every Nth frame to reduce computational load
        if self.frame_count % self.process_every_n != 0:
            return
        
        self.get_logger().info('Processing point cloud for wall detection...')
        
        # Create service request
        request = DetectWalls.Request()
        request.input_cloud = msg
        request.use_pointcloud = True
        
        # Call service asynchronously
        future = self.client.call_async(request)
        future.add_done_callback(self.wall_detection_callback)
    
    def wall_detection_callback(self, future):
        try:
            response = future.result()
            
            if not response.success:
                self.get_logger().warn(f'Wall detection failed: {response.message}')
                return
            
            self.get_logger().info(f'Detected {len(response.walls)} walls')
            
            # Create markers for visualization
            marker_array = MarkerArray()
            
            for wall in response.walls:
                # Publish individual wall cloud
                self.wall_cloud_pub.publish(wall.wall_cloud)
                
                # Create centroid marker
                centroid_marker = Marker()
                centroid_marker.header = wall.wall_cloud.header
                centroid_marker.ns = "wall_centroids"
                centroid_marker.id = wall.id
                centroid_marker.type = Marker.SPHERE
                centroid_marker.action = Marker.ADD
                centroid_marker.pose.position = wall.centroid
                centroid_marker.pose.orientation.w = 1.0
                centroid_marker.scale.x = 0.3
                centroid_marker.scale.y = 0.3
                centroid_marker.scale.z = 0.3
                centroid_marker.color.r = 1.0
                centroid_marker.color.g = 0.0
                centroid_marker.color.b = 0.0
                centroid_marker.color.a = 1.0
                marker_array.markers.append(centroid_marker)
                
                # Create text marker with ID
                text_marker = Marker()
                text_marker.header = wall.wall_cloud.header
                text_marker.ns = "wall_labels"
                text_marker.id = wall.id + 1000
                text_marker.type = Marker.TEXT_VIEW_FACING
                text_marker.action = Marker.ADD
                text_marker.pose.position = wall.centroid
                text_marker.pose.position.z += 0.5  # Offset above centroid
                text_marker.pose.orientation.w = 1.0
                text_marker.scale.z = 0.3
                text_marker.color.r = 1.0
                text_marker.color.g = 1.0
                text_marker.color.b = 1.0
                text_marker.color.a = 1.0
                text_marker.text = f"Wall {wall.id}\n{wall.distance_from_sensor:.2f}m"
                marker_array.markers.append(text_marker)
                
                # Log wall information
                self.get_logger().info(
                    f'  Wall {wall.id}: '
                    f'Centroid=({wall.centroid.x:.2f}, {wall.centroid.y:.2f}, {wall.centroid.z:.2f}), '
                    f'Distance={wall.distance_from_sensor:.2f}m, '
                    f'From prev={wall.distance_from_previous_wall:.2f}m'
                )
            
            # Publish markers
            self.wall_marker_pub.publish(marker_array)
            
            # Here you can integrate with Nav2:
            # - Use wall centroids as waypoints or boundaries
            # - Update costmap with wall information
            # - Plan paths around detected walls
            
        except Exception as e:
            self.get_logger().error(f'Error processing wall detection response: {str(e)}')


def main(args=None):
    rclpy.init(args=args)
    node = Nav2WallDetector()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
