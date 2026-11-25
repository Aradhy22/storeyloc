"""Multi-floor localization on a recorded bag (floor_local map frames, floor switching, elevator gating).

ros2 launch storeyloc_localization localize_multifloor.launch.py bag:=<rec>/bag map_dir:=<map> zones_file:=<zones.yaml> \
    floor_heights:="[0.0,3.46,7.03]" initial_floor:=0 x:= y:= z:= yaw:= (initial pose in the initial floor's frame) \
    start_offset:=<s> start_sim:=<sim time of start> out_dir:=<dir>

Bag allow-list: /clock /lidar/points /imu /air_pressure (NOT /rig/odom = ground truth).
Nodes: map_server (frame_source floor_local, min_component_keyframes 20), floor_belief (zones+heights from the map),
floor_coordinator (gates /lidar/points -> /lidar/points_gated, selects floors, re-initialises), lidar_localization
(SMALL_GICP + IMU, map from /map), recorder.
"""
import math, os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, OpaqueFunction, ExecuteProcess, RegisterEventHandler,
                            TimerAction, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ALLOW = ['/clock', '/lidar/points', '/imu', '/air_pressure']   # /rig/odom deliberately absent


def setup(context):
    lc = lambda k: LaunchConfiguration(k).perform(context)
    out = os.path.abspath(lc('out_dir')); os.makedirs(out, exist_ok=True)
    yaw = float(lc('yaw'))
    cfg = os.path.join(get_package_share_directory('storeyloc_localization'), 'config', 'lidar_localization_sim.yaml')
    sim = {'use_sim_time': True}
    loc_params = {
        'use_sim_time': True, 'registration_method': 'SMALL_GICP', 'use_imu_preintegration': True,
        'use_pcd_map': False, 'map_path': '', 'set_initial_pose': True,
        'initial_pose_x': float(lc('x')), 'initial_pose_y': float(lc('y')), 'initial_pose_z': float(lc('z')),
        'initial_pose_qx': 0.0, 'initial_pose_qy': 0.0,
        'initial_pose_qz': math.sin(yaw / 2), 'initial_pose_qw': math.cos(yaw / 2),
        'use_odom': False,
    }
    heights = [float(v) for v in lc('floor_heights').strip('[]').split(',')]
    tf = lambda child, z: Node(
        package='tf2_ros', executable='static_transform_publisher', name=f'{child}_tf',
        arguments=['--z', z, '--frame-id', 'base_link', '--child-frame-id', child], parameters=[sim], output='log')
    map_server = Node(package='storeyloc_map_server', executable='map_server', name='map_server', output='screen',
                      parameters=[{'map_dir': os.path.abspath(lc('map_dir')), 'frame_source': 'floor_local',
                                   'initial_floor': int(lc('initial_floor')), 'min_component_keyframes': 20}])
    belief = Node(package='storeyloc_floor_belief', executable='floor_belief_node', name='floor_belief', output='screen',
                  parameters=[{'use_sim_time': True, 'mode': lc('floor_mode'), 'floor_heights': heights,
                               'initial_floor': int(lc('initial_floor')), 'use_zones': lc('use_zones').lower() in ('1', 'true'),
                               'zones_file': os.path.abspath(lc('zones_file')),
                               'ref_start_s': float(lc('start_sim')), 'pose_hint_topic': '/localization/pose_hint'}])
    coord = Node(package='storeyloc_multifloor', executable='floor_coordinator_node', name='floor_coordinator',
                 output='screen',
                 parameters=[{'use_sim_time': True, 'map_dir': os.path.abspath(lc('map_dir')),
                              'initial_floor': int(lc('initial_floor')),
                              'zones_file': os.path.abspath(lc('zones_file')),
                              'post_map_delay_s': 0.1, 'resume_delay_s': 0.1}],
                 additional_env={'RCUTILS_LOGGING_BUFFERED_STREAM': '0'})
    loc = Node(package='lidar_localization_ros2', executable='lidar_localization_node', name='lidar_localization',
               parameters=[cfg, loc_params],
               remappings=[('/cloud', '/lidar/points_gated'), ('/imu', '/imu')],
               output='screen', additional_env={'RCUTILS_LOGGING_BUFFERED_STREAM': '0'})
    startup = Node(package='lidar_localization_ros2', executable='start_lifecycle_node.py',
                   arguments=['lidar_localization'], output='screen')
    rec = Node(package='storeyloc_localization', executable='record_multifloor.py', arguments=['--out', out],
               parameters=[sim], output='screen')
    play = ExecuteProcess(cmd=['ros2', 'bag', 'play', os.path.abspath(lc('bag')), '--start-offset', lc('start_offset'),
                               '--rate', lc('rate'), '--topics'] + ALLOW, output='screen', name='bag_play')
    start_play = RegisterEventHandler(OnProcessExit(
        target_action=startup, on_exit=[TimerAction(period=float(lc('play_delay')), actions=[play])]))
    finish = RegisterEventHandler(OnProcessExit(
        target_action=play, on_exit=[TimerAction(period=float(lc('tail_sec')), actions=[Shutdown(reason='bag finished')])]))
    return [tf('lidar_link', '0.3'), tf('imu_link', '0.1'), map_server, belief, coord, rec, loc, startup, start_play, finish]


def generate_launch_description():
    d = lambda k, v='', desc='': DeclareLaunchArgument(k, default_value=v, description=desc)
    return LaunchDescription([
        d('bag'), d('map_dir'), d('zones_file'), d('floor_heights', '[0.0,3.5,7.0]'), d('initial_floor', '0'),
        d('x', '0.0'), d('y', '0.0'), d('z', '0.0'), d('yaw', '0.0', 'initial pose in the initial floor frame'),
        d('start_offset', '0.0'), d('start_sim', '0.0', 'sim time of the playback start (barometer reference)'),
        d('rate', '1.0'), d('floor_mode', 'bayes', 'bayes | threshold'), d('use_zones', 'true', 'bayes only: zones gating'), d('out_dir', '/tmp/mf_out'),
        d('play_delay', '8.0'), d('tail_sec', '3.0'),
        OpaqueFunction(function=setup),
    ])
