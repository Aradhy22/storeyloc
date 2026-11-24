#!/usr/bin/env python3
"""Record /pcl_pose -> poses.tum, /alignment_status -> alignment.csv and localizer CPU -> cpu.csv.

Latency columns: recv_sim - stamp (sim-time delay scan stamp -> pose receive) and alignment_time_sec
(wall time of the registration call, from diagnostics).
"""
import argparse, os, time, json
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from diagnostic_msgs.msg import DiagnosticArray

KEYS = ['has_converged', 'fitness_score', 'effective_score_threshold', 'alignment_time_sec', 'filtered_point_count',
        'correction_translation_m', 'correction_yaw_deg', 'failure_category', 'registration_iterations',
        'imu_prediction_active', 'registration_seed_source']


def find_pid(name):
    for d in os.listdir('/proc'):
        if d.isdigit():
            try:
                cmd = open(f'/proc/{d}/cmdline', 'rb').read().decode(errors='ignore')
            except OSError:
                continue
            if os.path.basename(cmd.split('\0')[0]) == name:
                return int(d)
    return None


class Rec(Node):
    def __init__(self, out):
        super().__init__('record_tum')
        os.makedirs(out, exist_ok=True)
        self.tum = open(os.path.join(out, 'poses.tum'), 'w')
        self.al = open(os.path.join(out, 'alignment.csv'), 'w')
        self.al.write('stamp,recv_sim,recv_wall,' + ','.join(KEYS) + ',level,message\n')
        self.cpu = open(os.path.join(out, 'cpu.csv'), 'w')
        self.cpu.write('wall,sim,cpu_percent_of_one_core\n')
        q = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1000, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(PoseWithCovarianceStamped, '/pcl_pose', self.on_pose, q)
        self.create_subscription(DiagnosticArray, '/alignment_status', self.on_status, q)
        self.pid = None; self.last = None
        self.create_timer(1.0, self.on_cpu, clock=Clock(clock_type=ClockType.SYSTEM_TIME))
        self.n_pose = 0; self.n_stat = 0

    def sim(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_pose(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.tum.write(f'{t:.6f} {p.x:.6f} {p.y:.6f} {p.z:.6f} {q.x:.6f} {q.y:.6f} {q.z:.6f} {q.w:.6f}\n')
        self.n_pose += 1

    def on_status(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        for st in m.status:
            kv = {v.key: v.value for v in st.values}
            row = [f'{t:.6f}', f'{self.sim():.6f}', f'{time.time():.6f}'] + [kv.get(k, '').replace(',', ';') for k in KEYS]
            row.append(str(ord(st.level) if isinstance(st.level, bytes) else int(st.level)))
            row.append(st.message.replace(',', ';'))
            self.al.write(",".join(row) + "\n")
            self.n_stat += 1

    def on_cpu(self):
        if self.pid is None:
            self.pid = find_pid('lidar_localization_node')
            if self.pid is None:
                return
        try:
            f = open(f'/proc/{self.pid}/stat').read().rsplit(')', 1)[1].split()
        except OSError:
            self.pid = None; return
        ticks = (int(f[11]) + int(f[12])) / os.sysconf('SC_CLK_TCK')
        now = time.time()
        if self.last:
            self.cpu.write(f'{now:.3f},{self.sim():.3f},{100*(ticks-self.last[1])/(now-self.last[0]):.1f}\n')
        self.last = (now, ticks)
        for fh in (self.tum, self.al, self.cpu):
            fh.flush()


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--out', required=True)
    a, _ = ap.parse_known_args()
    rclpy.init(); n = Rec(a.out)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        for fh in (n.tum, n.al, n.cpu):
            fh.close()
        print(f'recorded {n.n_pose} poses, {n.n_stat} status msgs')


if __name__ == '__main__':
    main()
