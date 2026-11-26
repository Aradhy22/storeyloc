import numpy as np, csv
SP = '/tmp/claude-1000/-home-aradhy-major-slam-ws/e4749f51-9d76-4847-b84d-f50fa070cc4a/scratchpad/scans/'
WS = '/home/aradhy/major_slam_ws/'
Tw = {k: np.loadtxt(WS + 'data/maps/p3_s06b_floor%d_T_world_floor.txt' % k).reshape(4, 4) for k in range(3)}
def f2w(f, x, y):
    return Tw[f][0, 0] * x + Tw[f][0, 1] * y + Tw[f][0, 3], Tw[f][1, 0] * x + Tw[f][1, 1] * y + Tw[f][1, 3]
def load(s):
    P = {r['idx']: r for r in csv.DictReader(open(SP + s + '.poses.csv'))}
    rows = []
    for r in csv.DictReader(open(WS + 'data/results/phase4/s10_diagnosis/data/gt_%s.csv' % s)):
        p = P[r['idx']]
        g = lambda k: float(r[k]) if r[k] != '' else np.nan
        f = int(r['floor']); x, y = g('x'), g('y'); wx, wy = f2w(f, x, y)
        rows.append(dict(s=s, idx=int(r['idx']), t=float(r['stamp']), floor=f, x=x, y=y, wx=wx, wy=wy, yaw=g('yaw'), cost=g('cost'), inl=g('inlier'),
                         rc=g('r_cost'), ri=g('r_inlier'), flat=g('flat_delta'), rate=float(p['yaw_rate']), seg=p['segment'],
                         g1c=g('g1_cost'), g1i=g('g1_inlier'), g1d=g('g1_dist'), g2c=g('g2_cost'), g2d=g('g2_dist')))
    return rows
def passes(r):   # strict ceilings on the refined fit (what a hypothesis must satisfy to be accepted)
    return r['rc'] <= 0.05 and r['ri'] >= 0.9
