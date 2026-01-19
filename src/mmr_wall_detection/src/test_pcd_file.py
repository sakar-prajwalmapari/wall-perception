#!/usr/bin/env python3
"""
Test the wall detection service with a PCD file.
This script loads a PCD file and calls the wall detection service.
"""

import rclpy
from rclpy.node import Node
from mmr_wall_detection.srv import DetectWalls
from sensor_msgs.msg import PointCloud2, PointField
import struct
import sys


class PCDFileWallDetector(Node):
    def __init__(self):
        super().__init__('pcd_file_wall_detector')
        
        self.client = self.create_client(DetectWalls, 'detect_walls')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for wall detection service...')
        
        self.get_logger().info('Service ready!')
    
    def load_pcd_to_pointcloud2(self, pcd_file):
        """
        Load a PCD file and convert it to PointCloud2 message.
        This is a simple version that assumes ASCII PCD format.
        For binary PCD files, use PCL's native loading.
        """
        try:
            import open3d as o3d
            
            # Load PCD using Open3D
            pcd = o3d.io.read_point_cloud(pcd_file)
            points = np.asarray(pcd.points)
            
            # Create PointCloud2 message
            msg = PointCloud2()
            msg.header.frame_id = 'map'
            msg.header.stamp = self.get_clock().now().to_msg()
            
            msg.height = 1
            msg.width = len(points)
            
            msg.fields = [
                PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            ]
            
            msg.is_bigendian = False
            msg.point_step = 12  # 3 * float32
            msg.row_step = msg.point_step * msg.width
            msg.is_dense = True
            
            # Pack point data
            buffer = []
            for point in points:
                buffer.append(struct.pack('fff', point[0], point[1], point[2]))
            
            msg.data = b''.join(buffer)
            
            self.get_logger().info(f'Loaded {len(points)} points from {pcd_file}')
            return msg
            
        except ImportError:
            self.get_logger().error('Open3D not installed. Install with: pip install open3d')
            return None
        except Exception as e:
            self.get_logger().error(f'Error loading PCD file: {str(e)}')
            return None
    
    def detect_walls_from_pcd(self, pcd_file):
        """Load PCD file and call wall detection service"""
        
        # Load PCD file
        point_cloud = self.load_pcd_to_pointcloud2(pcd_file)
        if point_cloud is None:
            return
        
        # Create service request
        request = DetectWalls.Request()
        request.input_cloud = point_cloud
        request.use_pointcloud = True
        
        self.get_logger().info('Calling wall detection service...')
        
        # Call service
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        
        if future.result() is not None:
            response = future.result()
            self.get_logger().info(f'Success: {response.success}')
            self.get_logger().info(f'Message: {response.message}')
            self.get_logger().info(f'Number of walls detected: {len(response.walls)}')
            
            print('\n' + '='*60)
            print('DETECTED WALLS:')
            print('='*60)
            
            for wall in response.walls:
                print(f'\nWall ID: {wall.id}')
                print(f'  Centroid: ({wall.centroid.x:.3f}, {wall.centroid.y:.3f}, {wall.centroid.z:.3f})')
                print(f'  Distance from sensor: {wall.distance_from_sensor:.3f} m')
                print(f'  Distance from previous wall: {wall.distance_from_previous_wall:.3f} m')
                print(f'  Point cloud size: {len(wall.wall_cloud.data)} bytes')
            
            print('='*60)
            
            return response
        else:
            self.get_logger().error('Service call failed')
            return None


def main(args=None):
    # Check command line arguments
    if len(sys.argv) < 2:
        print('Usage: ros2 run mmr_wall_detection test_pcd_file.py <path_to_pcd_file>')
        print('Example: ros2 run mmr_wall_detection test_pcd_file.py ~/data/scan.pcd')
        return
    
    pcd_file = sys.argv[1]
    
    rclpy.init(args=args)
    node = PCDFileWallDetector()
    
    try:
        # Import numpy here to avoid issues if not installed
        import numpy as np
        globals()['np'] = np
        
        result = node.detect_walls_from_pcd(pcd_file)
        
        if result and result.success:
            print('\n✅ Wall detection completed successfully!')
        else:
            print('\n❌ Wall detection failed!')
            
    except ImportError as e:
        node.get_logger().error(f'Missing dependency: {str(e)}')
        node.get_logger().info('Install with: pip install open3d numpy')
    except Exception as e:
        node.get_logger().error(f'Error: {str(e)}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
