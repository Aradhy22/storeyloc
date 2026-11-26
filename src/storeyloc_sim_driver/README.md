# storeyloc_sim_driver

Drives the gantry sensor rig and the elevator cabin in Gazebo along scripted
scenarios (minimum-jerk, continuous position/velocity/acceleration at 250 Hz)
and records ground truth.

Nodes: `scenario_driver`, `gt_recorder`; tool `trajectory_info <scenario> <building.json>`
(prints total duration). Launch: `ros2 launch storeyloc_sim_driver drive.launch.py
scenario_file:=... building_json:=... out_dir:=...`.

## Scenario YAML
Top-level `start: {floor, xy, yaw_deg}` (optional) and `segments:` list; each item is one of
`hold {seconds}`, `walk {to, speed}`, `turn {yaw_deg}` (RELATIVE to current yaw),
`stairs {to_floor, path, speed}` (path = waypoints after the current xy; corners are
rounded with `fillet_radius`), `elevator {to_floor, door_wait}`.

Notes: every segment is rest-to-rest. Rig z = `z_floor + sensor_height`. Cabin command =
`cabin_z_per_floor[f] - cabin_z_per_floor[0]` (so the bottom position is 0 whether the JSON
stores absolute z or offsets). `true_floor` = departure floor until the stairs/elevator
movement ends; `in_transition` is true for the whole stairs motion and during cabin motion.

## WARNING: scenario coordinates are placeholders
The coordinates in `scenarios/*.yaml` (40x25 m building around the origin, elevator at
(15, 0), stairs near x = -15) are guesses. They MUST be checked against the generated
`building.json` (elevator centre, stairs zones, walls) before use.

## `cruise` segment (added for the long_corridor world)
`cruise: {path: [[x,y],...], speed: V, ramp: 2.0, fillet: 0.8}` is a rest-to-rest move along a
polyline (corners rounded with `fillet`) that holds a constant speed V between smooth
velocity ramps of `ramp` seconds (duration = ramp + length / V). Unlike `walk` (pure min-jerk,
mean speed = peak / 1.875) the cruise phase really runs at V, so long straight runs take L/V.

`building.json` may carry `rig.model_offset: [x, y, z]` (rig model placed at that world pose);
the driver subtracts it from its absolute x/y/z joint commands. Default: no offset.
