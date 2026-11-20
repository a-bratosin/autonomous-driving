import sys, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef
from scipy.spatial import cKDTree
F = '/root/ros2_ws/trasee/suzuka_spline.npy'; tree = cKDTree(np.load(F)[:, :2])
shape = make_reference('traseu', [3.0, 0.5, 1.0, 1.5], 60, 60, F); ref = PlacedRef(shape, 0, 0, 0)
m = MpcQP(N=20, dt=0.1, a_max=1.0, v_max=0.65, rpm_max=190, v_lat_max=0.30)
st = np.zeros(6); t = -1.0; X = []; rpm = 0; EH = []
while t < shape.T + 1.5:
    traj, _, info = m.solve(st, ref.block(t, 20, 0.1)); rpm = max(rpm, info['rpm_max']); st = traj[1].copy(); t += 0.1
    r = ref.at(t); X.append(st.copy()); EH.append(abs(st[2] - r[2]))
X = np.array(X); d, _ = tree.query(X[:, :2])
# viteza la trecerea prin start intre ture
s = shape.S; lap = shape.lap; vj = [shape.V[np.argmin(abs(s - k * lap))] for k in (1, 2)]
print('3 ture: %.1f s | forma medie %.2f max %.2f cm | unghi max %.1f grd | RPM %.0f | viteza la start intre ture %.2f / %.2f m/s | rotire totala %.0f grd | final (%.3f, %.3f, %.1f grd)'
      % (shape.T, d.mean() * 100, d.max() * 100, math.degrees(max(EH)), rpm, vj[0], vj[1], math.degrees(shape.H[-1]), X[-1, 0], X[-1, 1], math.degrees(X[-1, 2])))
