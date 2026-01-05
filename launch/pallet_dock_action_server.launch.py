import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pallet_docking_dir = get_package_share_directory('pallet_docking')

    # Docking action server
    dock_server_node = Node(
        package='pallet_docking',
        executable='pallet_dock_action_server',
        name='pallet_docking_server',
        output='screen',
        parameters=[
            {'retries': 5},
            {'docked_distance_threshold': 0.20},
            {'docked_angular_threshold': 0.15},
            {'abort_distance': 0.50},
            {'abort_angle': 0.20},
            {'y_abort_threshold': 0.50},
            {'max_backup_distance': 1.0},
        ]
    )

    return LaunchDescription([
        dock_server_node,
    ])
