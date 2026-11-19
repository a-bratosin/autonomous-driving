import sys, csv, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
from mpc_controller import obstacles as O
base = sys.argv[1]
d = np.load(base + '_obs.npz', allow_pickle=True)
o = [a for a in csv.DictReader(open(base + '_obs.csv'))]
t = [a for a in csv.DictReader(open(base + '_tele.csv'))]
T = np.array([float(a['t_host']) for a in t])
hit_t = [float(a['t']) for a in o if int(a['hit'])][0]
print('prima oprire la t_scan %.2f' % hit_t)
for ts, pose, pts in zip(d['t'], d['pose'], d['pts']):
    if abs(ts - hit_t) > 0.35 or pose is None: continue
    i = np.argmin(abs(T - ts)); a = t[i]
    pose = np.asarray(pose, float); vx, vy = float(a['vx']), float(a['vy'])
    c, s = math.cos(pose[2]), math.sin(pose[2])
    rel = pts - pose[:2]; xy = np.c_[c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1]]
    gx = np.maximum(np.abs(xy[:, 0]) - O.HALF_L, 0); gy = np.maximum(np.abs(xy[:, 1]) - O.HALF_W, 0); e = np.hypot(gx, gy)
    j = np.argsort(e)[:5]
    print('t %.2f robot (%.2f,%.2f) v (%.2f,%.2f) | cele mai apropiate (teren, margine cm): %s' % (ts - hit_t, pose[0], pose[1], vx, vy,
          ' '.join('(%.2f,%.2f)%.0f' % (pts[k, 0], pts[k, 1], e[k] * 100) for k in j)))
