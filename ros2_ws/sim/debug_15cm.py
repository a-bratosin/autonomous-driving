import sys, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller'); sys.path.insert(0, '/root/ros2_ws/sim')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor, path_ahead
from sim_obstacol import cylinder
obs = cylinder(0.75, 0.35)
m = MpcQP(N=20, dt=0.1, a_max=1.5, n_obs=3, d_safe=0.37)
ref = PlacedRef(make_reference('elipsa', [60.0, 35.0, 1.0, 0.0], 30.0, 60), 0, 0, 0)
st = np.zeros(6); t = -1.0; gov = TimeGovernor(); tau = t
while t < 14:
    tau = gov.step(ref, t, 0.1, st[:2], m.blocked); traj, _, info = m.solve(st, ref.block(tau, 20, 0.1), obs, path_ahead(ref, tau, 20, 0.1)); st = traj[1].copy(); t += 0.1
    d = np.min(np.hypot(obs[:, 0] - st[0], obs[:, 1] - st[1]))
    if d < 0.369 or info['slack'] > 0.05:
        r0 = [(c, n) for k, c, n in m.obs_rows if k == 0]
        print('t %.1f tau %.1f robot (%.2f,%.2f) d %.3f slack %.3f sides %s | k0: %s' % (t, tau, st[0], st[1], d, info['slack'],
              [(round(float(a[0]),2), round(float(a[1]),2), s) for a, s in m.side_mem], ' '.join('c(%.2f,%.2f)n(%.2f,%.2f)' % (c[0], c[1], n[0], n[1]) for c, n in r0)))
