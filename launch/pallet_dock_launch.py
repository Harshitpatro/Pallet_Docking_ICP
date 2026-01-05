import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pallet_docking_dir = get_package_share_directory('pallet_docking')
    config_dir = os.path.join(pallet_docking_dir, 'config')

    # Dock detection node
    dock_detect_node = Node(
        package='pallet_docking',
        executable='dock_detect_node',
        name='dock_detect_node',
        output='screen',
        parameters=[
            {'base_frame': 'base_link'},
            {'dock_frame': 'dock'},
            {'gap': 1.0},
            {'leg_len': 0.8},
            {'step': 0.05},
            {'max_icp_iters': 40},
            {'max_corr_dist': 0.30},
            {'min_matches': 10},
            {'crop_rmin': 0.10},
            {'crop_rmax': 8.0},
            {'crop_xmin': -1.0},
            {'crop_xmax': 3.5},
            {'rmse_max': 0.12},
            {'min_matches_ok': 14},
            {'jump_xy_max': 0.35},
            {'jump_yaw_max': 0.50},
            {'ema_alpha': 0.25},
            {'require_stable_n': 2},
            {'debug_markers': True},
        ]
    )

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
            {'abort_distance': 0.50},         # Increased from 0.40
            {'abort_angle': 0.20},             # Increased from 0.15 to allow better alignment
            {'y_abort_threshold': 0.50},       # Increased from 0.40
            {'max_backup_distance': 1.0},
        ]
    )

    return LaunchDescription([
        dock_detect_node,
        dock_server_node,
    ])
