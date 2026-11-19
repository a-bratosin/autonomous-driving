import sys, time, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
from mpc_controller import obstacles as O
from mpc_controller.mpc_core import MpcQP
d = np.load('/root/ros2_ws/loguri/lidar/scan_static1.npz', allow_pickle=True)
A, R = d['a'], d['r']
ms, nv, dm, hits = [], [], [], 0
for a, r in zip(A, R):
    t0 = time.perf_counter()
    xy, idx = O.scan_points(r, a[0], a[1] - a[0])
    xy2, keep = O.remove_self(xy)
    hit, dmin = O.swept_hit(xy2, (0.3, 0.0), 0.0)
    pts = O.voxel(O.to_field(xy2, (0, 0, 0))[np.hypot(xy2[:, 0], xy2[:, 1]) < 2.5])
    ms.append((time.perf_counter() - t0) * 1e3); nv.append(len(pts)); dm.append(dmin); hits += hit
print('puncte valide %d, pe robot scoase %d, pentru MPC (voxel 5 cm, < 2.5 m) %d' % (len(xy), (~keep).sum(), int(np.median(nv))))
print('cel mai apropiat punct de marginea robotului: %.2f m; siguranta la 30 cm/s inainte: %d / %d scanari "stop"' % (np.median(dm), hits, len(A)))
print('timp pe scanare: mediana %.1f ms, max %.1f ms' % (np.median(ms), max(ms)))
# unghiurile in jurul robotului: distanta minima pe sectoare de 45 grd (pentru orientarea lidarului)
xy, _ = O.scan_points(R[-1], A[-1][0], A[-1][1] - A[-1][0])
ang = np.degrees(np.arctan2(xy[:, 1], xy[:, 0])); dist = np.hypot(xy[:, 0], xy[:, 1])
for s0 in range(-180, 180, 45):
    m = (ang >= s0) & (ang < s0 + 45)
    print('  sector %4d..%4d grd: cel mai apropiat %.2f m' % (s0, s0 + 45, dist[m].min() if m.any() else float('nan')))
# MPC cu obstacolele reale (robotul in centru, sta pe loc) - timpul de calcul
m = MpcQP(N=20, dt=0.1, n_obs=3, d_safe=0.37)
ref = np.zeros((21, 6)); t = []
for k in range(10):
    t0 = time.perf_counter(); traj, _, info = m.solve(np.zeros(6), ref, pts); t.append((time.perf_counter() - t0) * 1e3)
print('MPC cu %d puncte reale: %.1f ms mediana, randuri obstacol %d, slack %.3f' % (len(pts), np.median(t), info['n_obs_rows'], info['slack']))
