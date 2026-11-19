import sys, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller'); sys.path.insert(0, '/root/ros2_ws/sim')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef
from sim_obstacol import cylinder
obs = cylinder(0.75, 0.35)
m = MpcQP(N=20, dt=0.1, a_max=1.5, n_obs=3, d_safe=0.37)
ref = PlacedRef(make_reference('elipsa', [60.0, 35.0, 1.0, 0.0], 30.0, 60), 0, 0, 0)
st = np.zeros(6); t = -1.0
while t < 12:
    blk = ref.block(t, 20, 0.1); traj, _, info = m.solve(st, blk, obs); st = traj[1].copy()
    z = m.z_prev[m.na:]
    if info['slack'] > 0.01:
        k = int(np.argmax(z)); rows = [(c, n) for kk, c, n in m.obs_rows if kk == k]
        print('t %.1f slack %.3f la k %d | robot (%.2f,%.2f) | plan k (%.2f,%.2f) ref k (%.2f,%.2f) | constrangeri:' % (t, z[k], k, st[0], st[1], traj[k+1,0], traj[k+1,1], blk[k+1,0], blk[k+1,1]),
              ' '.join('[pt (%.2f,%.2f) n (%.2f,%.2f)]' % (c[0], c[1], n[0], n[1]) for c, n in rows), 'sides', [(round(float(a[0]),2), s) for a, s in m.side_mem])
    t += 0.1
