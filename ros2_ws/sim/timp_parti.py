import sys, time, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
import mpc_controller.mpc_core as C
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor
from mpc_controller import obstacles as O
d = np.load(sys.argv[1], allow_pickle=True)
P = np.vstack([p for p in d['pts'] if len(p)]).astype(float)
key = np.floor(P / 0.05).astype(int); key = key[:, 0] * 100000 + key[:, 1]
u, cnt = np.unique(key, return_counts=True)
obs = O.voxel(P[np.isin(key, u[cnt >= 0.3 * len(d['pts'])])], 0.05)
m = MpcQP(N=20, dt=0.1, a_max=1.5, n_obs=3, d_safe=0.42, v_max=0.55)
T_rows = []; orig = m._obstacle_rows
def timed(*a, **k):
    t0 = time.perf_counter(); r = orig(*a, **k); T_rows.append((time.perf_counter() - t0) * 1e3); return r
m._obstacle_rows = timed
T_qp = []; orig_qp = m.qp
class W:
    def __call__(self, **kw):
        t0 = time.perf_counter(); r = orig_qp(**kw); T_qp.append((time.perf_counter() - t0) * 1e3); return r
    def stats(self): return orig_qp.stats()
m.qp = W()
ref = PlacedRef(make_reference('linie', [300.0, 0.0, 0.0], 50, 60), 0, 0, 0)
st = np.zeros(6); t = -1.0; gov = TimeGovernor(); tau = t; tot = []
while tau < ref.T + 1.0 and t < 30:
    tau = gov.step(ref, t, 0.1, st[:2], m.blocked)
    near = obs[np.hypot(obs[:, 0] - st[0], obs[:, 1] - st[1]) < 2.5]
    t0 = time.perf_counter(); traj, _, info = m.solve(st, ref.block(tau, 20, 0.1), near); tot.append((time.perf_counter() - t0) * 1e3)
    st = traj[1].copy(); t += 0.1
tot, R, Q = np.array(tot), np.array(T_rows), np.array(T_qp)
i = np.argsort(tot)[-6:]
print('total med %.0f max %.0f | obstacole med %.0f max %.0f | QP med %.0f max %.0f' % (np.median(tot), tot.max(), np.median(R), R.max(), np.median(Q), Q.max()))
print('cele mai lente:', ' '.join('%.0f=(%.0f obst + %.0f QP)' % (tot[j], R[j], Q[j]) for j in i))
st = orig_qp.stats(); print('iteratii qpOASES (ultimul):', {k: st[k] for k in st if 'iter' in k.lower() or 'wsr' in k.lower()})
