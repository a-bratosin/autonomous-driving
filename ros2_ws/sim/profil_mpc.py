import sys, time, cProfile, pstats, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller'); sys.path.insert(0, '/root/ros2_ws/sim')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor
from sim_obstacol import box
d = np.load('/root/ros2_ws/loguri/lidar/scan_static1.npz', allow_pickle=True)
from mpc_controller import obstacles as O
xy, _ = O.scan_points(d['r'][-1], d['a'][-1][0], d['a'][-1][1] - d['a'][-1][0])
walls = O.voxel(xy[np.hypot(xy[:, 0], xy[:, 1]) < 2.5])
obs = np.vstack([walls, box(0.65, -0.10, 0.85, 0.10)])
print('puncte', len(obs))
m = MpcQP(N=20, dt=0.1, n_obs=3, d_safe=0.37, v_max=0.25)
ref = PlacedRef(make_reference('linie', [150.0, 0.0, 0.0], 20.0, 60), 0, 0, 0)
st = np.zeros(6)
def run():
    global st
    for k in range(30):
        traj, _, info = m.solve(st, ref.block(k * 0.1, 20, 0.1), obs); st = traj[1].copy()
try:
    import scipy; print('scipy', scipy.__version__)
except ImportError:
    print('fara scipy')
cProfile.run('run()', '/tmp/prof')
pstats.Stats('/tmp/prof').sort_stats('cumulative').print_stats(12)
