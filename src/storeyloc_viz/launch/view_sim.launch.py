"""View the live Gazebo simulation in RViz2 (run alongside storeyloc_sim sim.launch.py)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('storeyloc_viz')
    rviz_cfg = os.path.join(share, 'rviz', 'storeyloc.rviz')
    return LaunchDescription([
        Node(package='storeyloc_viz', executable='odom_to_tf', name='odom_to_tf',
             output='screen', parameters=[{'use_sim_time': True}]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', rviz_cfg], parameters=[{'use_sim_time': True}]),
    ])
