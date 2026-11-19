import sys, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
from mpc_controller import obstacles as O
pts = np.array([[-0.60, 0.1], [-0.40, 0.0], [0.80, 0.0], [0.0, 0.60], [-0.60, 0.6]])
for v in ((0, 0), (0.3, 0), (-0.3, 0), (0, 0.3)):
    print('v', v, '-> pastrate', pts[O.drop_behind(pts, v, 0.25)].tolist())
