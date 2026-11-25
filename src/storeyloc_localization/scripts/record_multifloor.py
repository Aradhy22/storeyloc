#!/usr/bin/env python3
"""Record the multi-floor pipeline: /localization/pose (+ floor id) -> poses_floor.csv, /floor/belief -> belief.csv,
/coordinator/event + /floor/event -> events.log, /alignment_status -> alignment.csv.

poses_floor.csv: stamp,floor,x,y,z,qx,qy,qz,qw  (pose in the frame of floor `floor`)
"""
import argparse, os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from diagnostic_msgs.msg import DiagnosticArray
from storeyloc_interfaces.msg import FloorBelief

KEYS = ['has_converged', 'fitness_score', 'alignment_time_sec', 'failure_category', 'registration_seed_source']


class Rec(Node):
    def __init__(self, out):
        super().__init__('record_multifloor')
        os.makedirs(out, exist_ok=True)
        self.pose = open(os.path.join(out, 'poses_floor.csv'), 'w')
        self.pose.write('stamp,floor,x,y,z,qx,qy,qz,qw\n')
        self.bel = open(os.path.join(out, 'belief.csv'), 'w')
        self.bel.write('stamp,floor,p0,p1,p2,confidence,state,kind,in_zone,baro_height,vz\n')
        self.ev = open(os.path.join(out, 'events.log'), 'w')
        self.al = open(os.path.join(out, 'alignment.csv'), 'w')
        self.al.write('stamp,sim,' + ','.join(KEYS) + '\n')
        q = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=2000, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PoseStamped, '/localization/pose', self.on_pose, q)
        self.create_subscription(FloorBelief, '/floor/belief', self.on_belief, q)
        self.create_subscription(String, '/coordinator/event', lambda m: self.on_ev('coordinator', m), q)
        self.create_subscription(String, '/floor/event', lambda m: self.on_ev('floor_belief', m), q)
        self.create_subscription(DiagnosticArray, '/alignment_status', self.on_status, q)
        self.n = 0
        self.create_timer(1.0, self.flush)

    def sim(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def ts(h):
        return h.stamp.sec + h.stamp.nanosec * 1e-9

    def on_pose(self, m):
        p, o = m.pose.position, m.pose.orientation
        fl = int(m.header.frame_id.split('_')[1])
        self.pose.write(f'{self.ts(m.header):.6f},{fl},{p.x:.6f},{p.y:.6f},{p.z:.6f},{o.x:.6f},{o.y:.6f},{o.z:.6f},{o.w:.6f}\n')
        self.n += 1

    def on_belief(self, m):
        pr = list(m.probabilities) + [0.0] * 3
        self.bel.write(f'{self.ts(m.header):.3f},{m.floor},{pr[0]:.4f},{pr[1]:.4f},{pr[2]:.4f},{m.confidence:.4f},'
                       f'{m.state},{m.transition_kind},{int(m.in_transition_zone)},{m.baro_height:.3f},{m.vertical_velocity:.3f}\n')

    def on_ev(self, who, m):
        self.ev.write(f'{self.sim():.3f} {who} {m.data}\n')

    def on_status(self, m):
        for st in m.status:
            kv = {v.key: v.value for v in st.values}
            self.al.write(f'{self.ts(m.header):.6f},{self.sim():.3f},' + ','.join(kv.get(k, '').replace(',', ';') for k in KEYS) + '\n')

    def flush(self):
        for f in (self.pose, self.bel, self.ev, self.al):
            f.flush()


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--out', required=True)
    a, _ = ap.parse_known_args()
    rclpy.init(); n = Rec(a.out)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        for f in (n.pose, n.bel, n.ev, n.al):
            f.close()
        print(f'recorded {n.n} poses')


if __name__ == '__main__':
    main()
