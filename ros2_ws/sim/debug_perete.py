import sys, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller'); sys.path.insert(0, '/root/ros2_ws/sim')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor
wall = np.c_[np.full(101, -0.40), np.linspace(-1.0, 2.0, 101)]
m = MpcQP(N=20, dt=0.1, a_max=1.5, n_obs=3, d_safe=0.37)
ref = PlacedRef(make_reference('elipsa', [60.0, 35.0, 1.0, 0.0], 30.0, 60), 0, 0, 0)
st = np.zeros(6); t = -1.0; gov = TimeGovernor(); tau = t; prev = None
while t < 20:
    tau = gov.step(ref, t, 0.1, st[:2], m.blocked); traj, _, info = m.solve(st, ref.block(tau, 20, 0.1), wall); st = traj[1].copy()
    if st[0] < -0.0 and (prev is None or round(t, 1) % 0.5 < 0.1):
        rows = [(k, c, n) for k, c, n in m.obs_rows if k == 0]
        print('t %.1f tau %.1f robot (%.3f, %.3f) blocat %s slack %.3f randuri k0: %s' % (t, tau, st[0], st[1], info['blocked'], info['slack'],
              ' '.join('[c(%.2f,%.2f) n(%.2f,%.2f)]' % (c[0], c[1], n[0], n[1]) for _, c, n in rows)))
        prev = t
    if st[0] < -0.40: print('TRECUT de perete la t %.1f' % t); break
    t += 0.1
