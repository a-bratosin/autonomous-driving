import sys, time, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
from mpc_controller import obstacles as O
for f in ('scan_static1', 'cal1'):
    d = np.load('/root/ros2_ws/loguri/lidar/%s.npz' % f, allow_pickle=True)
    rem = []; tot = []; ms = []; near_rem = 0
    for a, r in zip(d['a'], d['r']):
        xy, _ = O.scan_points(r, a[0], a[1] - a[0], r_max=3.0); xy, _ = O.remove_self(xy)
        t0 = time.perf_counter(); xy2, keep = O.remove_isolated(xy); ms.append((time.perf_counter() - t0) * 1e3)
        rem.append((~keep).sum()); tot.append(len(xy))
        near_rem += ((~keep) & (np.hypot(xy[:, 0], xy[:, 1]) < 1.0)).sum()
    print('%s: %d scanari, puncte %d/scanare, izolate scoase %.1f/scanare (max %d), din care la < 1 m: %d in total; %.1f ms' % (f, len(tot), np.mean(tot), np.mean(rem), max(rem), near_rem, np.median(ms)))
# un obiect real mic (cilindru 4 cm la 30 cm) trebuie sa ramana
import math
a = np.linspace(-0.07, 0.07, 25); obj = np.c_[0.30 * np.cos(a), 0.30 * np.sin(a)]
print('obiect de 4 cm la 30 cm: %d puncte, raman %d' % (len(obj), O.remove_isolated(obj)[1].sum()))
