from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('mmr_wall_detection')
    params_file = os.path.join(pkg_share, 'config', 'wall_detection_params.yaml')
    
    # Declare launch arguments
    pointcloud_topic_arg = DeclareLaunchArgument(
        'pointcloud_topic',
        default_value='/point_cloud',
        description='Input point cloud topic'
    )
    
    process_every_n_frames_arg = DeclareLaunchArgument(
        'process_every_n_frames',
        default_value='10',
        description='Process every Nth frame to reduce computational load'
    )
    
    # Wall detection service node
    wall_detection_service = Node(
        package='mmr_wall_detection',
        executable='wall_detection_service',
        name='wall_detection_service',
        output='screen',
        parameters=[params_file]
    )
    
    # Nav2 wall detector example node
    nav2_wall_detector = Node(
        package='mmr_wall_detection',
        executable='nav2_wall_detector_example.py',
        name='nav2_wall_detector',
        output='screen',
        parameters=[{
            'pointcloud_topic': LaunchConfiguration('pointcloud_topic'),
            'process_every_n_frames': LaunchConfiguration('process_every_n_frames')
        }]
    )
    
    return LaunchDescription([
        pointcloud_topic_arg,
        process_every_n_frames_arg,
        wall_detection_service,
        nav2_wall_detector
    ])
