from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        DeclareLaunchArgument('optical_mode', default_value='auto',
                              description='auto|apply|none: apply the camera_link->optical rotation to the tf extrinsic'),
        DeclareLaunchArgument('profile', default_value='sim_rig', description='default|sim_rig (see VioConfig::applyProfile)'),
        Node(package='storeyloc_vio', executable='vio_node', name='vio_node', output='screen',
             parameters=[{
                 'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                 'publish_tf': ParameterValue(LaunchConfiguration('publish_tf'), value_type=bool),
                 'optical_mode': ParameterValue(LaunchConfiguration('optical_mode'), value_type=str),
                 'profile': ParameterValue(LaunchConfiguration('profile'), value_type=str)}]),
    ])
