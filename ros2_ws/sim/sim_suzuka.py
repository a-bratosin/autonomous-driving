import sys, time, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
import mpc_controller.mpc_core as C
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor
F = '/root/ros2_ws/trasee/suzuka_spline.npy'
for v, alat in ((30, 0.3), (50, 0.5), (50, 0.8)):
    shape = make_reference('traseu', [1.0, alat, 0.0], v, 60, F)
    ref = PlacedRef(shape, 0, 0, 0)
    m = MpcQP(N=20, dt=0.1, a_max=1.5, v_max=0.6, rpm_max=190)
    st = np.zeros(6); t = -1.0; E = []; ms = []; rpm = 0; X = []
    while t < shape.T + 1.5:
        t0 = time.perf_counter(); traj, _, info = m.solve(st, ref.block(t, 20, 0.1)); ms.append((time.perf_counter() - t0) * 1e3)
        rpm = max(rpm, info['rpm_max']); st = traj[1].copy(); t += 0.1
        r = ref.at(t); E.append(math.hypot(st[0] - r[0], st[1] - r[1])); X.append(st[:2].copy())
    X = np.array(X); P = shape.XY
    shp = [np.min(np.hypot(P[:, 0] - x[0], P[:, 1] - x[1])) for x in X[::3]]
    print('v %d cm/s, a_lat %.1f: tura %.1f s, v min in curbe %.2f m/s | fata de traseu (timp) medie %.1f max %.1f cm | fata de forma medie %.2f max %.2f cm | RPM %.0f | %.0f ms med, %.0f max | final %.1f cm'
          % (v, alat, shape.T, shape.v_min, np.mean(E) * 100, np.max(E) * 100, np.mean(shp) * 100, np.max(shp) * 100, rpm, np.median(ms), max(ms), E[-1] * 100))

if len(sys.argv) > 1:
    shape = make_reference('traseu', [1.0, 0.5, 0.0], 50, 60, F); ref = PlacedRef(shape, 0, 0, 0)
    m = MpcQP(N=20, dt=0.1, a_max=1.5, v_max=0.6, rpm_max=190); st = np.zeros(6); t = -1.0; X = []
    while t < shape.T + 1.5:
        traj, _, info = m.solve(st, ref.block(t, 20, 0.1)); st = traj[1].copy(); t += 0.1; X.append((t, st[0], st[1]))
    P = shape.XY; worst = sorted(((np.min(np.hypot(P[:, 0] - x, P[:, 1] - y)), t, x, y) for t, x, y in X), reverse=True)[:5]
    for d, t, x, y in worst: print('abatere %.2f cm la t %.1f s, robot (%.2f, %.2f)' % (d * 100, t, x, y))
