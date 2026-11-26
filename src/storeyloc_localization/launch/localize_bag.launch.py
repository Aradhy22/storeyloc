"""Run lidar_localization_ros2 on a recorded bag and record poses for evaluation.

ros2 launch storeyloc_localization localize_bag.launch.py bag:=<rec>/bag map_pcd:=<map.pcd> \
    x:=.. y:=.. z:=.. yaw:=.. start_offset:=<s from bag start> out_dir:=<dir> [rate:=1.0] [imu:=false] \
    [registration:=NDT_OMP|SMALL_GICP]
or  use_map_topic:=true  (map via /map PointCloud2 transient_local, frame "map"; map_pcd ignored)

Ground truth (/rig/odom) is never played: --topics is an explicit allow-list.
Outputs in out_dir: poses.tum, alignment.csv, cpu.csv, localizer.log

vio:=true (Phase 4 T6b): also plays the camera topics, starts storeyloc_vio (+ the /tf_static of the bag, which
`--start-offset` would skip) and makes the localizer take the VIO motion (odom->base_link TF) as registration seed:
enable_map_odom_tf + use_odom_tf_prediction (seed = last accepted map pose * odom_acc^-1 * odom_now). Use imu:=false
with it so that IMU preintegration is not the fallback. record_extra:=true writes degeneracy.csv and vio_odom.tum.
"""
import math, os
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, OpaqueFunction, ExecuteProcess, RegisterEventHandler,
                            TimerAction, Shutdown, IncludeLaunchDescription)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ALLOW = ['/clock', '/lidar/points', '/imu']   # explicit allow-list; /rig/odom deliberately absent
ALLOW_VIO = ['/rgbd/image', '/rgbd/depth_image', '/rgbd/camera_info']


def _script(name):
    """scripts/<name> next to this launch file's package (source tree) or in the installed lib dir."""
    here = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts', name)
    if os.path.exists(here):
        return os.path.realpath(here)
    return os.path.join(get_package_prefix('storeyloc_localization'), 'lib', 'storeyloc_localization', name)


def _b(v):
    return str(v).lower() in ('1', 'true', 'yes')


def setup(context):
    lc = lambda k: LaunchConfiguration(k).perform(context)
    out = os.path.abspath(lc('out_dir')); os.makedirs(out, exist_ok=True)
    use_topic = _b(lc('use_map_topic'))
    reg = lc('registration')
    yaw = float(lc('yaw'))
    cfg = lc('config') or os.path.join(get_package_share_directory('storeyloc_localization'),
                                       'config', 'lidar_localization_sim.yaml')
    params = {
        'use_sim_time': True,
        'registration_method': reg,
        'use_imu_preintegration': _b(lc('imu')),
        'use_pcd_map': not use_topic,
        'map_path': '' if use_topic else os.path.abspath(lc('map_pcd')),
        'set_initial_pose': True,
        'initial_pose_x': float(lc('x')), 'initial_pose_y': float(lc('y')), 'initial_pose_z': float(lc('z')),
        'initial_pose_qx': 0.0, 'initial_pose_qy': 0.0,
        'initial_pose_qz': math.sin(yaw / 2), 'initial_pose_qw': math.cos(yaw / 2),
        'use_odom': False,
    }
    use_vio = _b(lc('vio'))
    if use_vio:
        params['enable_map_odom_tf'] = True
        params['use_odom_tf_prediction'] = True
    if lc('score_threshold'):
        params['score_threshold'] = float(lc('score_threshold'))
    if lc('voxel_leaf_size'):
        params['voxel_leaf_size'] = float(lc('voxel_leaf_size'))
    if lc('ndt_resolution'):
        params['ndt_resolution'] = float(lc('ndt_resolution'))
    sim = {'use_sim_time': True}
    tf_args = lambda child, z: Node(
        package='tf2_ros', executable='static_transform_publisher', name=f'{child}_tf',
        arguments=['--z', z, '--frame-id', 'base_link', '--child-frame-id', child],
        parameters=[sim], output='log')
    loc = Node(package='lidar_localization_ros2', executable='lidar_localization_node', name='lidar_localization',
               parameters=[cfg, params],
               remappings=[('/cloud', '/lidar/points'), ('/imu', '/imu')],
               output='screen', additional_env={'RCUTILS_LOGGING_BUFFERED_STREAM': '0'})
    startup = Node(package='lidar_localization_ros2', executable='start_lifecycle_node.py',
                   arguments=['lidar_localization'], output='screen')
    rec = Node(package='storeyloc_localization', executable='record_tum.py', arguments=['--out', out],
               parameters=[sim], output='screen')
    play_cmd = ['ros2', 'bag', 'play', os.path.abspath(lc('bag')), '--start-offset', lc('start_offset'),
                '--rate', lc('rate'), '--topics'] + ALLOW + (ALLOW_VIO if use_vio else [])
    play = ExecuteProcess(cmd=play_cmd, output='screen', name='bag_play')
    delay = float(lc('play_delay'))
    # only start playback once the lifecycle node is configured+active (map loaded)
    start_play = RegisterEventHandler(OnProcessExit(
        target_action=startup,
        on_exit=[TimerAction(period=delay, actions=[play])]))
    finish = RegisterEventHandler(OnProcessExit(
        target_action=play,
        on_exit=[TimerAction(period=float(lc('tail_sec')), actions=[Shutdown(reason='bag finished')])]))
    actions = [tf_args('lidar_link', '0.3'), tf_args('imu_link', '0.1'), rec, loc, startup, start_play, finish]
    if use_vio:
        actions.append(ExecuteProcess(
            cmd=['python3', _script('tf_static_from_bag.py'), os.path.abspath(lc('bag')),
                 '--ros-args', '-p', 'use_sim_time:=true'], output='screen', name='tf_static_from_bag'))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('storeyloc_vio'), 'launch', 'vio.launch.py')),
            launch_arguments={'use_sim_time': 'true', 'profile': lc('vio_profile')}.items()))
    if _b(lc('record_extra')):
        actions.append(ExecuteProcess(
            cmd=['python3', _script('record_extra.py'), '--out', out, '--ros-args', '-p', 'use_sim_time:=true'],
            output='screen', name='record_extra'))
    return actions


def generate_launch_description():
    d = lambda k, v, desc='': DeclareLaunchArgument(k, default_value=v, description=desc)
    return LaunchDescription([
        d('bag', '', 'bag directory (mcap) of the recording'),
        d('map_pcd', '', 'map PCD in the map frame'),
        d('use_map_topic', 'false', 'take the map from /map instead of map_pcd'),
        d('x', '0.0'), d('y', '0.0'), d('z', '0.0'), d('yaw', '0.0', 'initial pose of base_link in map [rad]'),
        d('start_offset', '0.0', 'seconds from bag start (ros2 bag play --start-offset); see scripts/prep_start.py'),
        d('rate', '1.0'), d('imu', 'false', 'true: IMU preintegration; false: constant-velocity prediction'),
        d('registration', 'NDT_OMP', 'NDT_OMP | SMALL_GICP'),
        d('out_dir', '/tmp/loc_out'),
        d('config', '', 'override params yaml (default: config/lidar_localization_sim.yaml)'),
        d('score_threshold', ''), d('voxel_leaf_size', ''), d('ndt_resolution', ''),
        d('play_delay', '2.0', 's to wait after activation before playback (use ~5 with use_map_topic)'),
        d('tail_sec', '3.0', 's to keep running after playback ends'),
        d('vio', 'false', 'true: run storeyloc_vio and use its odom->base_link TF as the registration seed'),
        d('vio_profile', 'sim_rig', 'storeyloc_vio profile'),
        d('record_extra', 'false', 'true: also record degeneracy.csv and vio_odom.tum (record_extra.py)'),
        OpaqueFunction(function=setup),
    ])
