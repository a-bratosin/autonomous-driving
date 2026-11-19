import sys, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller'); sys.path.insert(0, '/root/ros2_ws/sim')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef
from sim_obstacol import cylinder
obs = cylinder(0.75, 0.35)
m = MpcQP(N=20, dt=0.1, a_max=1.5, n_obs=3, d_safe=0.37)
ref = PlacedRef(make_reference('elipsa', [60.0, 35.0, 1.0, 0.0], 30.0, 60), 0, 0, 0)
st = np.zeros(6); t = -1.0
while t < 4.0:
    blk = ref.block(t, 20, 0.1); traj, _, info = m.solve(st, blk, obs); st = traj[1].copy()
    if info['n_obs_rows'] and t > -0.5:
        lat = [(k, c, n) for k, c, n in m.obs_rows]
        k, c, n = lat[0]
        print('t %.1f robot (%.2f, %.2f) ref (%.2f, %.2f) | randuri %d | primul k %d punct (%.2f,%.2f) normala (%.2f,%.2f) | plan la k=10 (%.2f, %.2f)'
              % (t, st[0], st[1], blk[1, 0], blk[1, 1], len(lat), k, c[0], c[1], n[0], n[1], traj[10, 0], traj[10, 1]))
    t += 0.1
