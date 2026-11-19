import sys, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef
d = np.load('/root/ros2_ws/loguri/linie_cutie3_obs.npz', allow_pickle=True)
obs = d['pts'][3].astype(float)
m = MpcQP(N=20, dt=0.1, n_obs=3, d_safe=0.37, v_max=0.35)
ref = PlacedRef(make_reference('linie', [250.0, 0.0, 0.0], 30.0, 60), 0, 0, 0)
st = np.zeros(6)
for tau in (-0.5, -0.3, -0.1, 0.1):
    blk = ref.block(tau, 20, 0.1)
    traj, _, info = m.solve(st, blk, obs)
    z = m.z_prev[m.na:]
    k = int(np.argmax(z))
    print('tau %.1f slack %.3f la k %d | laturi %s | plan y la k5 %.2f k19 %.2f' % (tau, info['slack'], k, [(np.round(c, 2).tolist(), sd) for c, sd in m.side_mem], traj[5, 1], traj[19, 1]))
    for kk, c, n in m.obs_rows:
        if kk == k: print('     k %d punct (%.2f,%.2f) normala (%.2f,%.2f) | ref k (%.2f,%.2f)' % (kk, c[0], c[1], n[0], n[1], blk[kk + 1, 0], blk[kk + 1, 1]))
