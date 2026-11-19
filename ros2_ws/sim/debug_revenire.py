import sys, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller'); sys.path.insert(0, '/root/ros2_ws/sim')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor
from sim_obstacol import box
X = 1.25; obs = box(X - 0.10, -0.10, X + 0.10, 0.10)
m = MpcQP(N=20, dt=0.1, a_max=1.5, n_obs=3, d_safe=0.37, v_max=0.25)
ref = PlacedRef(make_reference('linie', [250.0, 0.0, 0.0], 20.0, 60), 0, 0, 0)
st = np.zeros(6); t = -1.0; gov = TimeGovernor(); tau = t
while t < 12:
    tau = gov.step(ref, t, 0.1, st[:2], m.blocked); traj, _, info = m.solve(st, ref.block(tau, 20, 0.1), obs); st = traj[1].copy(); t += 0.1
    if 1.35 < st[0] < 1.9 and int(round(t * 10)) % 3 == 0:
        ks = {}
        for k, c, n in m.obs_rows: ks.setdefault(k, []).append('n(%.2f,%.2f)' % (n[0], n[1]))
        print('x %.2f y %.2f | sides %s | k0 %s | k10 %s | k19 %s | plan y la k10 %.2f' % (st[0], st[1], [(round(float(a[0]),2), s) for a, s in m.side_mem], ks.get(0), ks.get(10), ks.get(19), traj[11, 1]))
