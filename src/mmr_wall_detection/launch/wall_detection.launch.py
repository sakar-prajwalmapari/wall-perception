from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='mmr_wall_detection',
            executable='wall_detection_service',
            name='wall_detection_service',
            output='screen',
            parameters=[{
                'voxel_leaf_size': 0.05,
                'normal_radius_search': 0.2,
                'vertical_threshold': 0.8,
                'smoothness_threshold': 20.0,
                'min_cluster_size': 250
            }]
        )
    ])
