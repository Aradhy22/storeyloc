#!/usr/bin/env python3
"""Phase 5 T1: convert one Elevator-LIO ROS 1 bag into a ROS 2 (Jazzy, mcap) bag laid out like the StoreyLoc recordings.
  /livox/lidar (livox_ros_driver2/CustomMsg, 50 Hz x 4000 pts or 10 Hz x 20000 pts)
        -> /lidar/points  sensor_msgs/msg/PointCloud2 (x, y, z, intensity, t = point time offset [s] from the scan stamp),
           merged into 10 Hz scans (0.1 s windows), frame lidar_link
  /livox/imu (sensor_msgs/Imu, acceleration in g)  -> /imu  sensor_msgs/msg/Imu, acceleration x 9.80665 (m/s^2), frame imu_link
  /camera/image/compressed (if present)            -> /camera/image/compressed (unchanged)
  /LIO/set_elevator_flag (operator trigger, if present) -> /reference/elevator_flag std_msgs/msg/Bool (evaluation only)
  + /clock (rosgraph_msgs/msg/Clock, 100 Hz) and /tf_static (base_link = imu_link; lidar_link from calibration_offsets.yaml)
usage: elio_convert.py <in.bag> <out_dir> [--imu_t_lidar x y z]"""
import argparse, os
import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.rosbag2 import Writer, StoragePlugin
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

G = 9.80665
WIN_NS = 100_000_000  # 0.1 s scans


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inp"); ap.add_argument("out")
    ap.add_argument("--imu_t_lidar", nargs=3, type=float, default=[-0.011, -0.02329, 0.04412])
    a = ap.parse_args()
    t1 = get_typestore(Stores.ROS1_NOETIC); t2 = get_typestore(Stores.ROS2_JAZZY)
    M = t2.types
    with Reader(a.inp) as r:
        extra = {}
        for c in r.connections:
            if c.msgtype not in t1.types and c.msgdef:
                extra.update(get_types_from_msg(c.msgdef.data if hasattr(c.msgdef, "data") else c.msgdef, c.msgtype))
        t1.register(extra)
        with Writer(a.out, version=8, storage_plugin=StoragePlugin.MCAP) as w:
            def conn(topic, typ, latched=False):
                return w.add_connection(topic, typ, typestore=t2)
            c_pts = conn("/lidar/points", "sensor_msgs/msg/PointCloud2")
            c_imu = conn("/imu", "sensor_msgs/msg/Imu")
            c_clk = conn("/clock", "rosgraph_msgs/msg/Clock")
            c_tf = conn("/tf_static", "tf2_msgs/msg/TFMessage", latched=True)
            c_cam = c_flag = None
            Time = M["builtin_interfaces/msg/Time"]; Header = M["std_msgs/msg/Header"]
            def hdr(ns, frame):
                return Header(stamp=Time(sec=int(ns // 1_000_000_000), nanosec=int(ns % 1_000_000_000)), frame_id=frame)
            # static TF at the start
            TS = M["geometry_msgs/msg/TransformStamped"]; Tr = M["geometry_msgs/msg/Transform"]
            V3 = M["geometry_msgs/msg/Vector3"]; Q = M["geometry_msgs/msg/Quaternion"]
            x, y, z = a.imu_t_lidar
            tfs = [TS(header=hdr(r.start_time, "base_link"), child_frame_id="lidar_link",
                      transform=Tr(translation=V3(x=x, y=y, z=z), rotation=Q(x=0.0, y=0.0, z=0.0, w=1.0))),
                   TS(header=hdr(r.start_time, "base_link"), child_frame_id="imu_link",
                      transform=Tr(translation=V3(x=0.0, y=0.0, z=0.0), rotation=Q(x=0.0, y=0.0, z=0.0, w=1.0)))]
            w.write(c_tf, r.start_time, t2.serialize_cdr(M["tf2_msgs/msg/TFMessage"](transforms=tfs), "tf2_msgs/msg/TFMessage"))
            PF = M["sensor_msgs/msg/PointField"]
            fields = [PF(name=n, offset=4 * i, datatype=7, count=1) for i, n in enumerate(["x", "y", "z", "intensity", "t"])]
            buf, win0 = [], None
            next_clock = r.start_time
            stats = {"scans": 0, "imu": 0, "cam": 0, "flag": 0}

            def flush(stamp_ns):
                if not buf:
                    return
                pts = np.concatenate(buf).astype(np.float32)
                msg = M["sensor_msgs/msg/PointCloud2"](header=hdr(stamp_ns, "lidar_link"), height=1, width=len(pts), fields=fields,
                                                     is_bigendian=False, point_step=20, row_step=20 * len(pts),
                                                     data=np.frombuffer(pts.tobytes(), dtype=np.uint8), is_dense=True)
                w.write(c_pts, stamp_ns, t2.serialize_cdr(msg, "sensor_msgs/msg/PointCloud2"))
                stats["scans"] += 1
                buf.clear()

            for c, t, raw in r.messages():
                while next_clock <= t:   # /clock at 100 Hz on the bag's own time
                    w.write(c_clk, next_clock, t2.serialize_cdr(M["rosgraph_msgs/msg/Clock"](clock=Time(sec=int(next_clock // 10**9), nanosec=int(next_clock % 10**9))), "rosgraph_msgs/msg/Clock"))
                    next_clock += 10_000_000
                if c.topic == "/livox/lidar":
                    m = t1.deserialize_ros1(raw, c.msgtype)
                    tb = int(m.timebase)
                    w_start = r.start_time + ((tb - r.start_time) // WIN_NS) * WIN_NS   # fixed 0.1 s grid -> exactly 10 Hz scans
                    if win0 is None:
                        win0 = w_start
                    if w_start != win0:
                        flush(win0); win0 = w_start
                    p = m.points
                    arr = np.array([[q.x, q.y, q.z, float(q.reflectivity), (tb - win0 + int(q.offset_time)) * 1e-9] for q in p], dtype=np.float64)
                    if len(arr):
                        ok = np.isfinite(arr[:, :3]).all(1) & (np.linalg.norm(arr[:, :3], axis=1) > 0.05)
                        buf.append(arr[ok])
                elif c.msgtype.endswith("Imu"):
                    m = t1.deserialize_ros1(raw, c.msgtype)
                    ns = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
                    la = m.linear_acceleration; av = m.angular_velocity
                    out = M["sensor_msgs/msg/Imu"](header=hdr(ns, "imu_link"), orientation=Q(x=0.0, y=0.0, z=0.0, w=1.0),
                                                   orientation_covariance=np.array([-1.0] + [0.0] * 8),
                                                   angular_velocity=V3(x=av.x, y=av.y, z=av.z), angular_velocity_covariance=np.zeros(9),
                                                   linear_acceleration=V3(x=la.x * G, y=la.y * G, z=la.z * G), linear_acceleration_covariance=np.zeros(9))
                    w.write(c_imu, ns, t2.serialize_cdr(out, "sensor_msgs/msg/Imu")); stats["imu"] += 1
                elif c.topic == "/camera/image/compressed":
                    if c_cam is None:
                        c_cam = conn("/camera/image/compressed", "sensor_msgs/msg/CompressedImage")
                    m = t1.deserialize_ros1(raw, c.msgtype)
                    ns = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
                    out = M["sensor_msgs/msg/CompressedImage"](header=hdr(ns, "camera_link"), format=m.format, data=m.data)
                    w.write(c_cam, ns, t2.serialize_cdr(out, "sensor_msgs/msg/CompressedImage")); stats["cam"] += 1
                elif c.topic == "/LIO/set_elevator_flag":
                    if c_flag is None:
                        c_flag = conn("/reference/elevator_flag", "std_msgs/msg/Bool")
                    m = t1.deserialize_ros1(raw, c.msgtype)
                    w.write(c_flag, t, t2.serialize_cdr(M["std_msgs/msg/Bool"](data=bool(m.data)), "std_msgs/msg/Bool")); stats["flag"] += 1
            flush(win0)
    print(os.path.basename(a.inp), stats, flush=True)


if __name__ == "__main__":
    main()
