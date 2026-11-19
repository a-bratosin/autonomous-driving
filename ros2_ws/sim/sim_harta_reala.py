import sys, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor
from mpc_controller import obstacles as O
d = np.load(sys.argv[1], allow_pickle=True)
P = np.vstack([p for p in d['pts'] if len(p)]).astype(float)
key = np.floor(P / 0.05).astype(int); key = key[:, 0] * 100000 + key[:, 1]
u, cnt = np.unique(key, return_counts=True)
obs = O.voxel(P[np.isin(key, u[cnt >= 0.3 * len(d['pts'])])], 0.05)
v = float(sys.argv[2]); vm = float(sys.argv[3])
m = MpcQP(N=20, dt=0.1, a_max=1.5, n_obs=3, d_safe=0.37, v_max=vm)
ref = PlacedRef(make_reference('linie', [250.0, 0.0, 0.0], v, 60), 0, 0, 0)
st = np.zeros(6); t = -1.0; X = []; gov = TimeGovernor(); tau = t; sl = 0; ms = []
import time
while tau < ref.T + 1.5 and t < 40:
    tau = gov.step(ref, t, 0.1, st[:2], m.blocked)
    near = obs[np.hypot(obs[:, 0] - st[0], obs[:, 1] - st[1]) < 2.5]
    t0 = time.perf_counter(); traj, _, info = m.solve(st, ref.block(tau, 20, 0.1), near); ms.append((time.perf_counter() - t0) * 1e3)
    st = traj[1].copy(); X.append(st.copy()); t += 0.1; sl = max(sl, info['slack'])
X = np.array(X); dmin = min(np.min(np.hypot(obs[:, 0] - x[0], obs[:, 1] - x[1])) for x in X)
off = X[np.abs(X[:, 1]) > 0.02, 0]
print('harta reala, %d cm/s: dist min %.3f m | y %.0f..%.0f cm | iese la x %.2f, revine la x %.2f | v laterala max %.0f, v max %.0f cm/s | final (%.3f, %.3f) | slack %.3f | %.0f ms med'
      % (v, dmin, X[:, 1].min() * 100, X[:, 1].max() * 100, off.min() if len(off) else 0, off.max() if len(off) else 0,
         np.abs(X[:, 4]).max() * 100, np.hypot(X[:, 3], X[:, 4]).max() * 100, X[-1, 0], X[-1, 1], sl, np.median(ms)))
