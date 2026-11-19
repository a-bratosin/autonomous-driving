"""MPC pe harta reala + verificarea de siguranta (swept_hit) la fiecare pas: cand ar opri
siguranta un traseu planificat normal? Pentru acordarea d_safe / safety_horizon."""
import sys, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor
from mpc_controller import obstacles as O
d = np.load(sys.argv[1], allow_pickle=True)
P = np.vstack([p for p in d['pts'] if len(p)]).astype(float)
key = np.floor(P / 0.05).astype(int); key = key[:, 0] * 100000 + key[:, 1]
u, cnt = np.unique(key, return_counts=True)
obs = O.voxel(P[np.isin(key, u[cnt >= 0.3 * len(d['pts'])])], 0.05)
v, vm = float(sys.argv[2]), float(sys.argv[3])
for ds, hor, mg in ((float(sys.argv[4]) if len(sys.argv) > 4 else 0.42, 0.3, 0.03),):
    RPM = float(sys.argv[5]) if len(sys.argv) > 5 else 190.0
    m = MpcQP(N=20, dt=0.1, a_max=1.5, n_obs=3, d_safe=ds, v_max=vm, rpm_max=RPM)
    ref = PlacedRef(make_reference('linie', [250.0, 0.0, 0.0], v, 60), 0, 0, 0)
    st = np.zeros(6); t = -1.0; X = []; gov = TimeGovernor(); tau = t; hits = []; edge = 9
    while tau < ref.T + 1.5 and t < 30:
        tau = gov.step(ref, t, 0.1, st[:2], m.blocked)
        near = obs[np.hypot(obs[:, 0] - st[0], obs[:, 1] - st[1]) < 2.5]
        traj, _, info = m.solve(st, ref.block(tau, 20, 0.1), near); st = traj[1].copy(); X.append(st.copy()); t += 0.1
        import mpc_controller.mpc_core as C
        rpm1 = max(np.max(np.abs(C.wheel_rpm(p[3], p[4], p[5], p[2]))) for p in traj[:11])
        globals().setdefault('RPMS', []).append(rpm1)
        c, s = math.cos(st[2]), math.sin(st[2])
        rel = near - st[:2]; xy = np.c_[c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1]]
        vb = (c * st[3] + s * st[4], -s * st[3] + c * st[4])
        h, dm = O.swept_hit(xy, vb, st[5], hor, 0.05, mg); edge = min(edge, dm)
        if h: hits.append(round(st[0], 2))
    X = np.array(X)
    print('RPM in planul trimis (1 s): max %.0f; v laterala max %.0f cm/s' % (max(RPMS), np.abs(X[:, 4]).max() * 100)); RPMS.clear()
    print('d_safe %.2f, siguranta %.2f s + %.0f cm: opriri %2d %s | margine minima %.1f cm | y max %.0f cm | final (%.2f, %.2f) | blocat %s'
          % (ds, hor, mg * 100, len(hits), ('la x ' + str(hits[:3])) if hits else '', edge * 100, X[:, 1].max() * 100, X[-1, 0], X[-1, 1], m.blocked))
