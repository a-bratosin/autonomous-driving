import sys, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller'); sys.path.insert(0, '/root/ros2_ws/sim')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor, path_ahead
from sim_obstacol import box
X = 1.25
obs = box(X - 0.10, -0.10, X + 0.10, 0.10)
for wf in (0.42, 0.7, 1.0):
    m = MpcQP(N=20, dt=0.1, a_max=1.5, n_obs=3, d_safe=0.37, v_max=0.25); m.w_front = wf
    ref = PlacedRef(make_reference('linie', [250.0, 0.0, 0.0], 20.0, 60), 0, 0, 0)
    st = np.zeros(6); t = -1.0; P = []; gov = TimeGovernor(); tau = t
    while tau < ref.T + 1.5 and t < 40:
        tau = gov.step(ref, t, 0.1, st[:2], m.blocked); traj, _, info = m.solve(st, ref.block(tau, 20, 0.1), obs, path_ahead(ref, tau, 20, 0.1)); st = traj[1].copy(); P.append(st.copy()); t += 0.1
    P = np.array(P)
    d = min(np.min(np.hypot(obs[:, 0] - p[0], obs[:, 1] - p[1])) for p in P)
    off = P[:, 1] > 0.9 * P[:, 1].max()
    xs = P[off, 0]
    start = P[P[:, 1] > 0.02, 0].min(); end = P[P[:, 1] > 0.02, 0].max()
    print('w_front %.2f: dist min %.3f m | abatere max %.0f cm | iese de pe linie la x %.2f, revine la x %.2f (cutia %.2f..%.2f) | v laterala max %.0f cm/s | v max %.0f cm/s | final (%.3f, %.3f)'
          % (wf, d, P[:, 1].max() * 100, start, end, X - 0.1, X + 0.1, np.abs(P[:, 4]).max() * 100, np.hypot(P[:, 3], P[:, 4]).max() * 100, P[-1, 0], P[-1, 1]))
