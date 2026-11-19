import sys, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller'); sys.path.insert(0, '/root/ros2_ws/sim')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor
from sim_obstacol import box
X = 1.25; obs = box(X - 0.10, -0.10, X + 0.10, 0.10)
for v, vm in ((20, 0.25), (30, 0.35), (40, 0.45)):
    m = MpcQP(N=20, dt=0.1, a_max=1.5, n_obs=3, d_safe=0.37, v_max=vm)
    ref = PlacedRef(make_reference('linie', [250.0, 0.0, 0.0], v, 60), 0, 0, 0)
    st = np.zeros(6); t = -1.0; P = []; gov = TimeGovernor(); tau = t; sl = 0
    while tau < ref.T + 1.5 and t < 40:
        tau = gov.step(ref, t, 0.1, st[:2], m.blocked); traj, _, info = m.solve(st, ref.block(tau, 20, 0.1), obs); st = traj[1].copy(); P.append(st.copy()); t += 0.1; sl = max(sl, info['slack'])
    P = np.array(P); d = min(np.min(np.hypot(obs[:, 0] - p[0], obs[:, 1] - p[1])) for p in P)
    off = P[P[:, 1] > 0.02, 0]
    print('v %d cm/s, VMAX %.2f: dist min %.3f m | abatere %.0f cm | de la x %.2f la %.2f | v laterala max %.0f, v max %.0f cm/s | durata %.1f s | final (%.3f, %.3f) | slack %.3f'
          % (v, vm, d, P[:, 1].max() * 100, off.min(), off.max(), np.abs(P[:, 4]).max() * 100, np.hypot(P[:, 3], P[:, 4]).max() * 100, t, P[-1, 0], P[-1, 1], sl))
