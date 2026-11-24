from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument('scenario_file'),
        DeclareLaunchArgument('building_json'),
        DeclareLaunchArgument('out_dir', default_value='/tmp/storeyloc_out'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('fillet_radius', default_value='0.3'),
    ]
    sim = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    return LaunchDescription(args + [
        Node(package='storeyloc_sim_driver', executable='scenario_driver',
             name='scenario_driver', output='screen',
             parameters=[sim, {
                 'scenario_file': LaunchConfiguration('scenario_file'),
                 'building_json': LaunchConfiguration('building_json'),
                 'fillet_radius': ParameterValue(LaunchConfiguration('fillet_radius'), value_type=float),
             }]),
        Node(package='storeyloc_sim_driver', executable='gt_recorder',
             name='gt_recorder', output='screen',
             parameters=[sim, {'out_dir': LaunchConfiguration('out_dir')}]),
    ])
