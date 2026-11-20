import sys, time, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor
import mpc_controller.mpc_core as C
from mpc_controller import obstacles as O
from scipy.spatial import cKDTree
F = '/root/ros2_ws/trasee/suzuka_spline.npy'; tree = cKDTree(np.load(F)[:, :2])
S = np.load('/root/ros2_ws/loguri/lidar/suzuka_start_harta.npy')
shape = make_reference('traseu', [1.0, 0.5, 1.0, 1.5], 50, 60, F); ref = PlacedRef(shape, 0, 0, 0)
m = MpcQP(N=20, dt=0.1, a_max=1.0, v_max=0.6, rpm_max=190, n_obs=3, d_safe=0.42, v_lat_max=0.30)
st = np.zeros(6); t = -1.0; gov = TimeGovernor(); tau = t; X = []; hits = 0; edge = 9; ms = []; sl = 0
while tau < shape.T + 1.5 and t < 80:
    tau = gov.step(ref, t, 0.1, st[:2], m.blocked)
    near = S[np.hypot(S[:, 0] - st[0], S[:, 1] - st[1]) < 2.5]
    t0 = time.perf_counter(); traj, _, info = m.solve(st, ref.block(tau, 20, 0.1), near, C.path_ahead(ref, tau, 20, 0.1)); ms.append((time.perf_counter() - t0) * 1e3)
    st = traj[1].copy(); X.append(st[:2].copy()); t += 0.1; sl = max(sl, info['slack'])
    c, s = math.cos(st[2]), math.sin(st[2]); rel = near - st[:2]
    xy = np.c_[c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1]]
    h, dm = O.swept_hit(xy, (c * st[3] + s * st[4], -s * st[3] + c * st[4]), st[5], 0.3, 0.05, 0.03); hits += h; edge = min(edge, dm)
d, _ = tree.query(np.array(X))
print('cu lidar: tur %.1f s (fara intarziere %.1f s) | forma medie %.2f max %.2f cm | opriri siguranta %d | margine min %.0f cm | slack %.3f | %.0f/%.0f ms'
      % (t, shape.T, d.mean() * 100, d.max() * 100, hits, edge * 100, sl, np.median(ms), max(ms)))
