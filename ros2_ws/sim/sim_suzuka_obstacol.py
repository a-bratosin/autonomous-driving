"""Suzuka cu obstacolul inregistrat (suzuka6_obstacol): ce face MPC-ul (abatere, salturi de plan, opriri)."""
import sys, time, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
import mpc_controller.mpc_core as C
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor
from mpc_controller import obstacles as O
from scipy.spatial import cKDTree
F = '/root/ros2_ws/trasee/suzuka_spline.npy'; T = np.load(F)[:, :2]; tree = cKDTree(T)
D = np.load('/root/ros2_ws/loguri/suzuka6_obstacol_obs.npz', allow_pickle=True)
P = np.vstack([p for p in D['pts'] if len(p)]).astype(float)
key = np.floor(P / 0.05).astype(int); key = key[:, 0] * 100000 + key[:, 1]
u, c = np.unique(key, return_counts=True); S = O.voxel(P[np.isin(key, u[c >= 3])], 0.05)
shape = make_reference('traseu', [1.0, 0.5, 1.0, 1.5], 50, 60, F); ref = PlacedRef(shape, 0, 0, 0)
m = MpcQP(N=20, dt=0.1, a_max=1.0, v_max=0.6, rpm_max=190, n_obs=3, d_safe=0.42, v_lat_max=0.30)
st = np.zeros(6); t = -1.0; gov = TimeGovernor(); tau = t; X = []; hits = 0; edge = 9; sl = []; jump = 0; prev = None; blk = 0
while tau < shape.T + 1.5 and t < 80:
    tau = gov.step(ref, t, 0.1, st[:2], m.blocked)
    near = S[np.hypot(S[:, 0] - st[0], S[:, 1] - st[1]) < 2.5]
    traj, _, info = m.solve(st, ref.block(tau, 20, 0.1), near, C.path_ahead(ref, tau, 20, 0.1))
    if prev is not None:   # cat de mult s-a schimbat planul fata de cel anterior (la acelasi moment)
        jump = max(jump, np.max(np.hypot(*(traj[1:10, :2] - prev[2:11, :2]).T)))
    prev = traj.copy(); st = traj[1].copy(); X.append(st.copy()); t += 0.1; sl.append(info['slack']); blk += info['blocked']
    c, s = math.cos(st[2]), math.sin(st[2]); rel = near - st[:2]
    xy = np.c_[c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1]]
    h, dm = O.swept_hit(xy, (c * st[3] + s * st[4], -s * st[3] + c * st[4]), st[5], 0.3, 0.05, 0.03); hits += h; edge = min(edge, dm)
X = np.array(X); d, _ = tree.query(X[:, :2])
print('obstacol pe Suzuka: t %.1f s, tau %.1f din %.1f | abatere max de la traseu %.0f cm | salt de plan max %.1f cm | slack max %.2f | opriri siguranta %d | margine min %.0f cm | blocat %d pasi | final (%.2f, %.2f)'
      % (t, tau, shape.T, d.max() * 100, jump * 100, max(sl), hits, edge * 100, blk, X[-1, 0], X[-1, 1]))
