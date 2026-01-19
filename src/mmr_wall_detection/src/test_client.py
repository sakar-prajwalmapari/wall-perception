#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from mmr_wall_detection.srv import DetectWalls
from sensor_msgs.msg import PointCloud2
import sys


class WallDetectionClient(Node):
    def __init__(self):
        super().__init__('wall_detection_client')
        self.client = self.create_client(DetectWalls, 'detect_walls')
        
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for service...')
    
    def send_request(self, cloud_msg):
        request = DetectWalls.Request()
        request.input_cloud = cloud_msg
        request.use_pointcloud = True
        
        self.get_logger().info('Sending request to detect walls...')
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        
        if future.result() is not None:
            response = future.result()
            self.get_logger().info(f'Success: {response.success}')
            self.get_logger().info(f'Message: {response.message}')
            self.get_logger().info(f'Number of walls: {len(response.walls)}')
            
            for wall in response.walls:
                self.get_logger().info(
                    f'  Wall {wall.id}: '
                    f'Centroid=({wall.centroid.x:.2f}, {wall.centroid.y:.2f}, {wall.centroid.z:.2f}), '
                    f'Distance={wall.distance_from_sensor:.2f}m'
                )
            return response
        else:
            self.get_logger().error('Service call failed')
            return None


def main(args=None):
    rclpy.init(args=args)
    client = WallDetectionClient()
    
    # For testing, you would subscribe to a point cloud topic
    # or load from a file. This is just a template.
    
    client.get_logger().info('Wall detection client ready. Subscribe to a point cloud topic to test.')
    
    rclpy.shutdown()


if __name__ == '__main__':
    main()
