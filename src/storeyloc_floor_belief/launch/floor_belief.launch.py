from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = {'mode': 'bayes', 'use_zones': 'true', 'zones_file': '', 'initial_floor': '0',
            'use_sim_time': 'true'}
    decl = [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]
    node = Node(
        package='storeyloc_floor_belief', executable='floor_belief_node', name='floor_belief',
        output='screen',
        parameters=[{
            'mode': LaunchConfiguration('mode'),
            'use_zones': LaunchConfiguration('use_zones'),
            'zones_file': LaunchConfiguration('zones_file'),
            'initial_floor': LaunchConfiguration('initial_floor'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }])
    return LaunchDescription(decl + [node])
