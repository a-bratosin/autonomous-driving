import sys, time, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef
from scipy.spatial import cKDTree
F = '/root/ros2_ws/trasee/suzuka_spline.npy'
tree = cKDTree(np.load(F)[:, :2])
CASES = [(60, 0.5, 1.5, 1.0, 0.30), (60, 0.6, 1.5, 1.0, 0.30), (60, 0.5, 1.5, 1.0, 0.30)]
for v, alat, wl, am, vl in CASES:
    shape = make_reference('traseu', [1.0, alat, 1.0, wl], v, 60, F); ref = PlacedRef(shape, 0, 0, 0)
    m = MpcQP(N=20, dt=0.1, a_max=am, v_max=0.65, rpm_max=190, v_lat_max=vl)
    st = np.zeros(6); t = -1.0; X = []; EH = []; ms = []; rpm = 0; W = []
    while t < shape.T + 1.5:
        t0 = time.perf_counter(); traj, _, info = m.solve(st, ref.block(t, 20, 0.1)); ms.append((time.perf_counter() - t0) * 1e3)
        rpm = max(rpm, info['rpm_max']); st = traj[1].copy(); t += 0.1
        r = ref.at(t); EH.append(abs(st[2] - r[2])); X.append(st[:2].copy()); W.append(abs(st[5]))
    d, _ = tree.query(np.array(X))
    print('v %d, a_lat %.1f, w_lim %.1f, a_max %.1f, v_lat %s: tur %.1f s | forma medie %.2f max %.2f cm | unghi medie %.1f max %.1f grd | w max %.2f rad/s | rotire totala %.0f grd | RPM %.0f | %.0f/%.0f ms'
          % (v, alat, wl, am, vl, shape.T, d.mean() * 100, d.max() * 100, np.degrees(np.mean(EH)), np.degrees(np.max(EH)), max(W), np.degrees(shape.H[-1]), rpm, np.median(ms), max(ms)))
