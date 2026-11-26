#!/usr/bin/env python3
"""Extra recorders for localizer runs (next to record_tum.py).
 * /alignment_status -> degeneracy.csv: stamp, message, seed source, fitness and every gicp_degeneracy_* key (patch 0001)
 * /vio/odom         -> vio_odom.tum: pose of base_link in the VIO odom frame (stamp = message stamp)
usage: record_extra.py --out <dir>"""
import argparse, os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry

CTX = ['has_converged', 'fitness_score', 'registration_seed_source', 'correction_translation_m', 'correction_yaw_deg']


class Rec(Node):
    def __init__(self, out):
        super().__init__('record_extra')
        os.makedirs(out, exist_ok=True)
        self.f = open(os.path.join(out, 'degeneracy.csv'), 'w'); self.cols = None
        self.v = open(os.path.join(out, 'vio_odom.tum'), 'w')
        q = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1000, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(DiagnosticArray, '/alignment_status', self.on_status, q)
        self.create_subscription(Odometry, '/vio/odom', self.on_vio, q)

    def on_status(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        for st in m.status:
            kv = {x.key: x.value for x in st.values}
            if self.cols is None:
                self.cols = CTX + sorted(k for k in kv if k.startswith('gicp_degeneracy_'))
                self.f.write('stamp,message,' + ','.join(self.cols) + '\n')
            self.f.write(f'{t:.6f},{st.message.replace(",", ";")},' + ','.join(kv.get(c, '').replace(',', ';') for c in self.cols) + '\n')
            self.f.flush()

    def on_vio(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.v.write(f'{t:.6f} {p.x:.6f} {p.y:.6f} {p.z:.6f} {q.x:.6f} {q.y:.6f} {q.z:.6f} {q.w:.6f}\n')
        self.v.flush()


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--out', required=True)
    a, rest = ap.parse_known_args()
    rclpy.init(args=rest); n = Rec(a.out)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.f.close(); n.v.close()


if __name__ == '__main__':
    main()
