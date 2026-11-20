import sys, time, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor
from mpc_controller import obstacles as O
d = np.load(sys.argv[1], allow_pickle=True)
P = np.vstack([p for p in d['pts'] if len(p)]).astype(float)
key = np.floor(P / 0.05).astype(int); key = key[:, 0] * 100000 + key[:, 1]
u, cnt = np.unique(key, return_counts=True)
obs = O.voxel(P[np.isin(key, u[cnt >= 0.3 * len(d['pts'])])], 0.05)
SOLV = sys.argv[2] if len(sys.argv) > 2 else 'qpoases'
m = MpcQP(N=20, dt=0.1, a_max=1.5, n_obs=3, d_safe=0.42, v_max=0.55, solver=SOLV)
ref = PlacedRef(make_reference('linie', [300.0, 0.0, 0.0], 50, 60), 0, 0, 0)
st = np.zeros(6); t = -1.0; gov = TimeGovernor(); tau = t; ms = []; qp = []
while tau < ref.T + 1.0 and t < 30:
    tau = gov.step(ref, t, 0.1, st[:2], m.blocked)
    near = obs[np.hypot(obs[:, 0] - st[0], obs[:, 1] - st[1]) < 2.5]
    t0 = time.perf_counter(); traj, _, info = m.solve(st, ref.block(tau, 20, 0.1), near, C.path_ahead(ref, tau, 20, 0.1)); ms.append((time.perf_counter() - t0) * 1e3)
    st = traj[1].copy(); t += 0.1
ms = np.array(ms)
print(SOLV, 'variabile %d, randuri %d: rezolvare med %.0f, p90 %.0f, max %.0f ms; peste 80 ms: %d din %d; final (%.2f, %.2f)' % (m.n, m.m, np.median(ms), np.percentile(ms, 90), ms.max(), (ms > 80).sum(), len(ms), st[0], st[1]))
