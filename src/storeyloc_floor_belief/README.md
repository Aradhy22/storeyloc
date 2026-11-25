# storeyloc_floor_belief

Floor estimator for StoreyLoc (identical floors: the LiDAR cannot tell them apart).

* `FloorBelief` (ROS-free): height/velocity Kalman filter (barometer + gravity-removed IMU z accel, with
  accel-bias state) -> discrete Bayes filter over floors. Floor changes are only possible inside transition
  zones (YAML polygons, `use_zones:=true`); `use_zones:=false` is the ungated baseline. Emission is suspended
  while the robot moves vertically; the committed floor changes only once settled near a floor height.
  Slow barometer-bias re-anchoring when confidently on a floor (inside zones bounded by `anchor_max_err`; OUTSIDE
  every zone a floor change is impossible, so any deviation is bias and is anchored with no cap, and "far from the
  floor" never counts as transitioning there or without recent vertical motion).
  Round 2: stairs are also detected from the localizer's own z (drift-free; `onPosition(..., z)`; `zev_*`: z moved
  >= 0.10 m vs 4-8 s earlier in a stairs zone, confirmed by a barometric change in the same direction, aborted after
  `zev_hold_s` if the barometer rose < `zev_min_rise_m`); an elevator that has stopped is recognised from the IMU
  (ZUPT-ed vertical velocity + quiet accel, `stop_*`) and commits to the nearest floor by the relative height
  change (margin `elevator_commit_frac` x floor spacing); the kind of an episode (stairs/elevator) is decided once
  at its start (z evidence => stairs, walking speed in overlapping zones => stairs, fast path => elevator).
* `ThresholdFloor`: baseline B0 (`mode:=threshold`).
* Node `floor_belief_node`: `/air_pressure`, `/imu`, `/pcl_pose` -> `/floor/belief`, `/floor/id` (latched),
  `/floor/event` (JSON). `P_ref` is the mean pressure over `ref_init_s` from `ref_start_s` on: the robot must be
  at rest at its working height on `initial_floor` then.
* `scripts/eval_floor.py`: replay + scoring against `floors.csv`. `scripts/gt_pose_pub.py`: DEVELOPMENT-ONLY
  oracle position. `scripts/make_zones_dev.py`: DEVELOPMENT-ONLY zones from `building.json`.
* `replay_csv`: dev tool for fast parameter sweeps.

## Zones from the map (`scripts/zones_from_map.py`)
Zones are generated from a StrataSLAM map (`transitions.yaml` keyframes `kf_before`/`kf_after` expressed in each floor's
frame through the fused transforms), per floor frame (`frame: <floor>` in the zones YAML; positions are tested only
against zones of the frame they are expressed in). Inference: the map only holds the transitions driven while
mapping; an elevator transition a -> b implies a shaft spanning all floors between a and b, so an elevator zone is
generated on every floor of the span and connects them any-to-any. Stairs zones exist only for the traversed
adjacent floors (both directions). Floor heights = cumulative `delta_z` (breadth-first from floor 0).
