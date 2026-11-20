"""Variante de netezire pe hartile reale (linie 2.5 m): viteza laterala, acceleratia,
turatia in planul trimis, marginea fata de obstacole, opririle de siguranta, durata, timpul de calcul."""
import sys, math, time, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
import mpc_controller.mpc_core as C
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor
from mpc_controller import obstacles as O
maps = sys.argv[1].split(',')
variants = [(0.60, 1.5, 0.2, None), (0.60, 1.0, 0.2, 0.30), (0.60, 1.0, 0.2, 0.25)]
for mp in maps:
    d = np.load('/root/ros2_ws/loguri/%s_obs.npz' % mp, allow_pickle=True)
    P = np.vstack([p for p in d['pts'] if len(p)]).astype(float)
    key = np.floor(P / 0.05).astype(int); key = key[:, 0] * 100000 + key[:, 1]
    u, cnt = np.unique(key, return_counts=True)
    obs = O.voxel(P[np.isin(key, u[cnt >= 0.3 * len(d['pts'])])], 0.05)
    for vt, am, rj, vl in variants:
        m = MpcQP(N=20, dt=0.1, a_max=am, n_obs=3, d_safe=0.42, v_max=vt, rpm_max=170, r_jerk=(rj, rj, 0.05), v_lat_max=vl)
        ref = PlacedRef(make_reference('linie', [250.0, 0.0, 0.0], 50, 60), 0, 0, 0)
        st = np.zeros(6); t = -1.0; X = []; gov = TimeGovernor(); tau = t; hits = 0; edge = 9; rpm = 0; ms = []; A = []
        while tau < ref.T + 1.5 and t < 30:
            tau = gov.step(ref, t, 0.1, st[:2], m.blocked)
            near = obs[np.hypot(obs[:, 0] - st[0], obs[:, 1] - st[1]) < 2.5]
            t0 = time.perf_counter(); traj, acc, info = m.solve(st, ref.block(tau, 20, 0.1), near, C.path_ahead(ref, tau, 20, 0.1)); ms.append((time.perf_counter() - t0) * 1e3)
            rpm = max(rpm, max(np.max(np.abs(C.wheel_rpm(q[3], q[4], q[5], q[2]))) for q in traj[:11]))
            A.append(math.hypot(acc[0, 0], acc[0, 1]))
            st = traj[1].copy(); X.append(st.copy()); t += 0.1
            c, s = math.cos(st[2]), math.sin(st[2]); rel = near - st[:2]
            xy = np.c_[c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1]]
            h, dm = O.swept_hit(xy, (c * st[3] + s * st[4], -s * st[3] + c * st[4]), st[5], 0.3, 0.05, 0.03)
            hits += h; edge = min(edge, dm)
        X = np.array(X)
        print('%-16s v_lat %s a_max %.1f | v max %3.0f, lat %3.0f cm/s | acc max %.2f m/s2 | RPM %3.0f | margine %4.1f cm | opriri %d | final (%.2f,%.2f) | %4.1f s | %2.0f/%2.0f ms'
              % (mp, vl, am, np.hypot(X[:, 3], X[:, 4]).max() * 100, np.abs(X[:, 4]).max() * 100, max(A), rpm, edge * 100, hits, X[-1, 0], X[-1, 1], t, np.median(ms), np.percentile(ms, 90)))
