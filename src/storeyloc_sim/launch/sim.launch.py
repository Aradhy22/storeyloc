"""Launch Gazebo Harmonic with a generated building world, the ROS bridge and static TFs."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    share = get_package_share_directory('storeyloc_sim')
    world = LaunchConfiguration('world').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1', 'yes')
    world_dir = os.path.join(share, 'worlds', world)
    world_file = os.path.join(world_dir, 'world.sdf')
    if not os.path.isfile(world_file):
        raise RuntimeError('World not found: %s' % world_file)

    gz_cmd = ['gz', 'sim', '-r']
    if headless:
        gz_cmd += ['-s', '--headless-rendering']
    gz_cmd.append(world_file)
    env = dict(os.environ)
    env['GZ_SIM_RESOURCE_PATH'] = world_dir + os.pathsep + env.get('GZ_SIM_RESOURCE_PATH', '')

    gz = ExecuteProcess(cmd=gz_cmd, output='screen', additional_env=env)

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml'),
                     'use_sim_time': True}])

    def tf(child, x, y, z):
        return Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='tf_base_to_' + child, output='log',
            arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link', '--child-frame-id', child],
            parameters=[{'use_sim_time': True}])

    # Poses match the sensor poses in the rig_body link of world.sdf.
    return [gz, bridge, tf('lidar_link', 0, 0, 0.3), tf('camera_link', 0.2, 0, 0.1),
            tf('imu_link', 0, 0, 0.1)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='three_floor_identical',
                              description='World directory name under worlds/'),
        DeclareLaunchArgument('headless', default_value='true',
                              description='true: server only with headless rendering; false: with GUI'),
        OpaqueFunction(function=_setup),
    ])
