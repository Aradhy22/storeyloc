"""Replay a recorded bag in RViz2.

The bag already contains /clock, so it is played WITHOUT --clock (avoids a duplicate clock)
and every node uses use_sim_time. The bag's /tf_static carries base_link -> sensor frames;
set static_tf:=true to publish them here if a bag lacks them.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    share = get_package_share_directory('storeyloc_viz')
    rviz_cfg = os.path.join(share, 'rviz', 'storeyloc.rviz')
    bag = LaunchConfiguration('bag').perform(context)
    rate = LaunchConfiguration('rate').perform(context)
    bag_has_clock = LaunchConfiguration('bag_has_clock').perform(context).lower() in ('true', '1')
    static_tf = LaunchConfiguration('static_tf').perform(context).lower() in ('true', '1')

    play = ['ros2', 'bag', 'play', bag, '--rate', rate]
    if not bag_has_clock:
        play.append('--clock')

    actions = [
        ExecuteProcess(cmd=play, output='screen'),
        Node(package='storeyloc_viz', executable='odom_to_tf', name='odom_to_tf',
             output='screen', parameters=[{'use_sim_time': True}]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', rviz_cfg], parameters=[{'use_sim_time': True}]),
    ]
    if static_tf:
        for child, x, y, z in (('lidar_link', 0, 0, 0.3), ('camera_link', 0.2, 0, 0.1),
                               ('imu_link', 0, 0, 0.1)):
            actions.append(Node(
                package='tf2_ros', executable='static_transform_publisher',
                name='tf_base_to_' + child, output='log',
                arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                           '--roll', '0', '--pitch', '0', '--yaw', '0',
                           '--frame-id', 'base_link', '--child-frame-id', child],
                parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='Path to the bag directory'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('bag_has_clock', default_value='true',
                              description='true: bag contains /clock, play without --clock'),
        DeclareLaunchArgument('static_tf', default_value='false',
                              description='publish base_link->sensor static TFs'),
        OpaqueFunction(function=_setup),
    ])
