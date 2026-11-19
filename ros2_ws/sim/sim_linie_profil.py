import sys, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller'); sys.path.insert(0, '/root/ros2_ws/sim')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor, path_ahead
from sim_obstacol import box
X = 1.25; obs = box(X - 0.10, -0.10, X + 0.10, 0.10)
wf = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
m = MpcQP(N=20, dt=0.1, a_max=1.5, n_obs=3, d_safe=0.37, v_max=0.25); m.w_front = wf
ref = PlacedRef(make_reference('linie', [250.0, 0.0, 0.0], 20.0, 60), 0, 0, 0)
st = np.zeros(6); t = -1.0; gov = TimeGovernor(); tau = t; out = []
while tau < ref.T + 1.5 and t < 40:
    tau = gov.step(ref, t, 0.1, st[:2], m.blocked); traj, _, info = m.solve(st, ref.block(tau, 20, 0.1), obs, path_ahead(ref, tau, 20, 0.1)); st = traj[1].copy(); t += 0.1
    out.append((t, st[0], st[1], st[4]))
for r in out[::4]: print('t %4.1f x %5.2f y %5.2f vy %6.1f cm/s' % (r[0], r[1], r[2], r[3] * 100))
