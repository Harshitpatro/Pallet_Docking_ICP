#!/usr/bin/env python3
"""Simple action client to send docking goal to the pallet_docking server."""

import rclpy
from rclpy.action import ActionClient
from pallet_docking.action import Dock
from geometry_msgs.msg import PoseStamped


def main():
    rclpy.init()
    node = rclpy.create_node('dock_goal_sender')
    
    # Create action client
    client = ActionClient(node, Dock, 'PalletDock')
    
    # Wait for action server to start
    node.get_logger().info('Waiting for action server...')
    if not client.wait_for_server(timeout_sec=5.0):
        node.get_logger().error('Action server not available!')
        rclpy.shutdown()
        return
    
    node.get_logger().info('Action server is ready!')
    
    # Create and send goal
    goal = Dock.Goal()
    goal.dock_id = 'main_dock'
    
    node.get_logger().info('Sending docking goal...')
    future = client.send_goal_async(goal)
    
    # Wait for result
    rclpy.spin_until_future_complete(node, future)
    goal_handle = future.result()
    
    if not goal_handle.accepted:
        node.get_logger().error('Goal rejected!')
        rclpy.shutdown()
        return
    
    node.get_logger().info('Goal accepted! Waiting for result...')
    result_future = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future)
    
    result = result_future.result()
    node.get_logger().info(f'Docking result: docked={result.result.docked}')
    
    rclpy.shutdown()


if __name__ == '__main__':
    main()
