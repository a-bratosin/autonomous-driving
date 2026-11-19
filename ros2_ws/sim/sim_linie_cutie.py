import sys, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller'); sys.path.insert(0, '/root/ros2_ws/sim')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor
from sim_obstacol import box
obs = box(0.65, -0.10, 0.85, 0.10)
VM = float(sys.argv[1]) if len(sys.argv) > 1 else 0.6
m = MpcQP(N=20, dt=0.1, a_max=1.5, n_obs=3, d_safe=0.37, v_max=VM)
ref = PlacedRef(make_reference('linie', [150.0, 0.0, 0.0], 20.0, 60), 0, 0, 0)
st = np.zeros(6); t = -1.0; P = []; gov = TimeGovernor(); tau = t
while tau < ref.T + 1.5 and t < 30:
    tau = gov.step(ref, t, 0.1, st[:2], m.blocked); traj, _, info = m.solve(st, ref.block(tau, 20, 0.1), obs); st = traj[1].copy(); P.append(st.copy()); t += 0.1
P = np.array(P)
d = min(np.min(np.hypot(obs[:, 0] - p[0], obs[:, 1] - p[1])) for p in P)
print('distanta minima centru-cutie %.3f m; y min %.2f max %.2f m; x final %.3f y final %.3f; durata %.1f s (traseul %.1f s); viteza max %.2f m/s'
      % (d, P[:, 1].min(), P[:, 1].max(), P[-1, 0], P[-1, 1], t, ref.T, np.max(np.hypot(P[:, 3], P[:, 4]))))
