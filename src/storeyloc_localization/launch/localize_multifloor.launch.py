"""Multi-floor localization on a recorded bag (floor_local map frames, floor switching, elevator gating).

ros2 launch storeyloc_localization localize_multifloor.launch.py bag:=<rec>/bag map_dir:=<map> zones_file:=<zones.yaml> \
    floor_heights:="[0.0,3.46,7.03]" initial_floor:=0 x:= y:= z:= yaw:= (initial pose in the initial floor's frame) \
    start_offset:=<s> start_sim:=<sim time of start> out_dir:=<dir>

RELOCALIZATION DEFAULTS (T7b): reloc_hypotheses:=true (hypothesis tracking for cold start / lost / camera cross-check) is the default,
with or without an initial pose; use_camera_reloc defaults to false. The Phase 3 pipeline (single-shot searches, no camera) is
reloc_hypotheses:=false camera_crosscheck:=false use_camera_reloc:=false (run_multifloor.sh: PHASE3=1 passes exactly these).
COLD START: leave x empty (default) = no initial pose and no initial floor: the floor comes from the barometer (absolute
pressure vs <map_dir>/storeyloc_floors.yaml, or floors_file:=), the pose from relocalization (LiDAR whole-floor grid, plus camera
candidates verified by the LiDAR when use_camera_reloc:=true visual_db:=<dir>).
KIDNAP TRIAL: kidnap_t:=<sim time> kidnap_floor:= kidnap_x:= kidnap_y:= kidnap_yaw:= (floor frame) publishes a wrong /initialpose to
the localizer AND to /coordinator/force_pose (the coordinator's belief / last good pose becomes the wrong pose too; the topic is only
subscribed when a kidnap is configured: allow_force_pose).
vio:=true starts storeyloc_vio (part of the main install, no overlay needed; run_multifloor.sh adds the argument for VIO=1) with the bag's /tf_static
republished (tf_static_from_bag.py) and publish_tf:=false; the coordinator then uses /vio/odom. The VIO needs a still IMU window of about
4 s to initialise and never initialises while the robot moves (it exits after init_timeout_s, the coordinator then uses its stationary fallback).
Relocalization (T7b): reloc_hypotheses:=true tracks hypotheses (camera, grid, local) propagated by reloc_odom_topic (default /vio/odom,
published by the VIO node when it runs; without it a stationary fallback is used and scans are not independent evidence);
camera_crosscheck:=true (only effective with use_camera_reloc:=true) checks the tracked pose against the camera at ~1 Hz.

SAFETY RULES (T11d, floor coordinator; design: data/results/phase4/t11a_design/design.md): quality_gate (Fix 1: sustained poor tracking
quality near the mapped places => localizer lost), marginal_accept (Fix 2: a marginal hypothesis acceptance must hold its fit for
marginal_hold_s), crosscheck_kf_gate (Fix 3: no camera cross-check while the tracked pose is far from every mapping keyframe; valid only
together with quality_gate, so it is off whenever quality_gate is false). All three default to true (the Phase 4 modes);
run_multifloor.sh PHASE3=1 passes false for all three (the Phase 3 pipeline exactly). The numeric thresholds (quality_inlier_min, ...,
see QUALITY_ARGS / MARGINAL_ARGS below) are launch arguments too; empty = the coordinator's built-in value.

Bag allow-list: /clock /lidar/points /imu /air_pressure (NOT /rig/odom = ground truth).
Nodes: map_server (frame_source floor_local, min_component_keyframes 20), floor_belief (zones+heights from the map),
floor_coordinator (gates /lidar/points -> /lidar/points_gated, selects floors, re-initialises), lidar_localization
(SMALL_GICP + IMU, map from /map), recorder.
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

ALLOW = ['/clock', '/lidar/points', '/imu', '/air_pressure']   # /rig/odom deliberately absent
CAMERA_TOPICS = ['/rgbd/image', '/rgbd/depth_image']
VIO_TOPICS = ['/rgbd/image', '/rgbd/depth_image', '/rgbd/camera_info']   # storeyloc_vio inputs besides /imu and /tf_static


# numeric thresholds of the safety rules: launch argument name == coordinator parameter name; empty launch value = the node's default
QUALITY_ARGS = [('quality_window_scans', int), ('quality_inlier_min', float), ('quality_cost_max', float), ('quality_kf_radius', float),
                ('quality_persist_s', float), ('quality_grace_s', float), ('quality_gap_s', float)]
MARGINAL_ARGS = [('marginal_cost_above', float), ('marginal_inlier_at_most', float), ('marginal_hold_s', float),
                 ('marginal_hold_mean_cost', float), ('marginal_hold_min_inlier', float), ('marginal_hold_scan_cost', float)]
KF_GATE_ARGS = [('crosscheck_kf_radius', float)]


def _script(name):
    """scripts/<name> in the source tree (symlink install) or in the installed lib dir."""
    here = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts', name)
    if os.path.exists(here):
        return os.path.realpath(here)
    return os.path.join(get_package_prefix('storeyloc_localization'), 'lib', 'storeyloc_localization', name)


def setup(context):
    lc = lambda k: LaunchConfiguration(k).perform(context)
    out = os.path.abspath(lc('out_dir')); os.makedirs(out, exist_ok=True)
    cold = lc('x').strip() == ''
    use_cam = lc('use_camera_reloc').lower() in ('1', 'true')
    use_vio = lc('vio').lower() in ('1', 'true')
    play_topics = list(ALLOW)
    for t in (CAMERA_TOPICS if use_cam else []) + (VIO_TOPICS if use_vio else []):
        if t not in play_topics:
            play_topics.append(t)
    yaw = 0.0 if cold else float(lc('yaw'))
    cfg = os.path.join(get_package_share_directory('storeyloc_localization'), 'config', 'lidar_localization_sim.yaml')
    sim = {'use_sim_time': True}
    loc_params = {
        'use_sim_time': True, 'registration_method': 'SMALL_GICP', 'use_imu_preintegration': True,
        'use_pcd_map': False, 'map_path': '', 'set_initial_pose': not cold,
        'initial_pose_x': 0.0 if cold else float(lc('x')), 'initial_pose_y': 0.0 if cold else float(lc('y')),
        'initial_pose_z': 0.0 if cold else float(lc('z')),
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
                                   'initial_floor': 0 if cold else int(lc('initial_floor')), 'min_component_keyframes': 20}])
    floors_file = lc('floors_file') or os.path.join(os.path.abspath(lc('map_dir')), 'storeyloc_floors.yaml')
    belief = Node(package='storeyloc_floor_belief', executable='floor_belief_node', name='floor_belief', output='screen',
                  parameters=[{'use_sim_time': True, 'mode': lc('floor_mode'), 'floor_heights': heights,
                               'initial_floor': -1 if cold else int(lc('initial_floor')),
                               'floors_file': floors_file if cold else '', 'use_zones': lc('use_zones').lower() in ('1', 'true'),
                               'zones_file': os.path.abspath(lc('zones_file')),
                               'ref_start_s': float(lc('start_sim')), 'pose_hint_topic': '/localization/pose_hint'}])
    flag = lambda k: lc(k).lower() in ('1', 'true')
    safety = {'quality_gate_enabled': flag('quality_gate'), 'marginal_accept_enabled': flag('marginal_accept'),
              'crosscheck_kf_gate_enabled': flag('crosscheck_kf_gate') and flag('quality_gate')}   # Fix 3 is valid only with Fix 1
    for name, typ in QUALITY_ARGS + MARGINAL_ARGS + KF_GATE_ARGS:
        if lc(name).strip() != '':
            safety[name] = typ(lc(name))
    coord = Node(package='storeyloc_multifloor', executable='floor_coordinator_node', name='floor_coordinator',
                 output='screen',
                 parameters=[safety, {'use_sim_time': True, 'map_dir': os.path.abspath(lc('map_dir')),
                              'initial_floor': -1 if cold else int(lc('initial_floor')),
                              'lost_trust_last_pose': lc('lost_trust_last_pose').lower() in ('1', 'true'),
                              'reloc_hypotheses': lc('reloc_hypotheses').lower() in ('1', 'true'),
                              'camera_crosscheck': use_cam and lc('camera_crosscheck').lower() in ('1', 'true'),
                              'reloc_odom_topic': '' if lc('reloc_odom_topic').lower() in ('', 'none') else lc('reloc_odom_topic'),
                              'allow_force_pose': lc('kidnap_x').strip() != '',
                              'use_camera_reloc': use_cam, 'visual_db': os.path.abspath(lc('visual_db')) if lc('visual_db') else '',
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
                               '--rate', lc('rate'), '--playback-duration', lc('play_duration'), '--topics'] + play_topics,
                          output='screen', name='bag_play')
    start_play = RegisterEventHandler(OnProcessExit(
        target_action=startup, on_exit=[TimerAction(period=float(lc('play_delay')), actions=[play])]))
    finish = RegisterEventHandler(OnProcessExit(
        target_action=play, on_exit=[TimerAction(period=float(lc('tail_sec')), actions=[Shutdown(reason='bag finished')])]))
    extra = []
    if lc('kidnap_x').strip() != '':
        extra.append(Node(package='storeyloc_localization', executable='inject_initialpose.py', name='inject_initialpose',
                          parameters=[sim, {'t': float(lc('kidnap_t')), 'x': float(lc('kidnap_x')), 'y': float(lc('kidnap_y')),
                                            'yaw': float(lc('kidnap_yaw')), 'z': float(lc('kidnap_z')),
                                            'floor': int(lc('kidnap_floor'))}],
                          output='screen'))
    if use_vio:
        # visual-inertial odometry (storeyloc_vio, built in the main workspace). NO odom->base_link TF here (publish_tf:=false):
        # the pipeline must not get a second TF tree; the coordinator reads /vio/odom (nav_msgs/Odometry) only. `ros2 bag play
        # --start-offset` skips the bag's /tf_static (the VIO needs the sensor extrinsics): republish it from the bag.
        extra.append(ExecuteProcess(
            cmd=['python3', _script('tf_static_from_bag.py'), os.path.abspath(lc('bag')), '--ros-args', '-p', 'use_sim_time:=true'],
            output='screen', name='tf_static_from_bag'))
        extra.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('storeyloc_vio'), 'launch', 'vio.launch.py')),
            launch_arguments={'use_sim_time': 'true', 'publish_tf': 'false', 'profile': lc('vio_profile')}.items()))
    return [tf('lidar_link', '0.3'), tf('imu_link', '0.1'), map_server, belief, coord, rec, loc, startup, start_play, finish] + extra


def generate_launch_description():
    d = lambda k, v='', desc='': DeclareLaunchArgument(k, default_value=v, description=desc)
    return LaunchDescription([
        d('bag'), d('map_dir'), d('zones_file'), d('floor_heights', '[0.0,3.5,7.0]'), d('initial_floor', '0'),
        d('x', '', 'initial pose in the initial floor frame; EMPTY = cold start'), d('y', '0.0'), d('z', '0.0'), d('yaw', '0.0'),
        d('use_camera_reloc', 'false', 'camera relocalization candidates (verified by the LiDAR) for cold start / lost'),
        d('visual_db', '', 'visual DB directory (visual_db.bin + vocabulary.bin)'),
        d('floors_file', '', 'per-floor reference pressure YAML (default <map_dir>/storeyloc_floors.yaml); cold start only'),
        d('reloc_hypotheses', 'true', 'hypothesis tracking for cold start / lost / cross-check (false: single-shot searches as in T7)'),
        d('camera_crosscheck', 'true', 'camera cross-check while tracking (needs use_camera_reloc); false for the Phase 3 regression'),
        d('quality_gate', 'true', 'Fix 1: sustained poor tracking quality near the mapped places => localizer lost (false for the Phase 3 regression)'),
        d('marginal_accept', 'true', 'Fix 2: a marginal hypothesis acceptance must hold its fit for marginal_hold_s (false for the Phase 3 regression)'),
        d('crosscheck_kf_gate', 'true', 'Fix 3: no camera cross-check while the tracked pose is far from every mapping keyframe (needs quality_gate; false for the Phase 3 regression)'),
        *[d(n, '', 'safety-rule threshold (empty = coordinator default)') for n, _ in QUALITY_ARGS + MARGINAL_ARGS + KF_GATE_ARGS],
        d('reloc_odom_topic', '/vio/odom', 'non-ground-truth odometry (nav_msgs/Odometry) that propagates hypotheses; none = no odometry (stationary fallback). NEVER /rig/odom'),
        d('vio', 'false', 'true: also play /rgbd/camera_info and run storeyloc_vio (main install, publish_tf:=false) -> /vio/odom'),
        d('vio_profile', 'sim_rig', 'storeyloc_vio profile'),
        d('kidnap_floor', '0', 'floor of the injected kidnap pose (frame of kidnap_x/y)'),
        d('lost_trust_last_pose', 'true', 'false: lost -> whole-floor search at once (robot may have been carried away)'),
        d('kidnap_t', '0.0', 'sim time of the injected wrong /initialpose'), d('kidnap_x', '', 'EMPTY = no kidnap'), d('kidnap_y', '0.0'),
        d('kidnap_z', '0.0'), d('kidnap_yaw', '0.0'),
        d('start_offset', '0.0'), d('start_sim', '0.0', 'sim time of the playback start (barometer reference)'),
        d('rate', '1.0'), d('floor_mode', 'bayes', 'bayes | threshold'), d('use_zones', 'true', 'bayes only: zones gating'), d('out_dir', '/tmp/mf_out'),
        d('play_delay', '8.0'), d('play_duration', '-1', 'seconds of the bag to play after the start offset (-1 = to the end)'), d('tail_sec', '3.0'),
        OpaqueFunction(function=setup),
    ])
