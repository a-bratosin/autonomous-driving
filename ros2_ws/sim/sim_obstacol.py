"""Simulare in bucla inchisa (urmarire perfecta a planului) a MPC-ului cu obstacole.
python3 sim_obstacol.py  ->  pentru fiecare caz: distanta minima, abaterea, revenirea, timpii."""
import sys, time, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
from mpc_controller.mpc_core import MpcQP, make_reference, PlacedRef, TimeGovernor, path_ahead

D_SAFE = 0.42

def cylinder(cx, cy, r=0.08, n=24):
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.c_[cx + r * np.cos(a), cy + r * np.sin(a)]

def box(x0, y0, x1, y1, step=0.03):
    xs = np.arange(x0, x1 + 1e-9, step); ys = np.arange(y0, y1 + 1e-9, step)
    return np.vstack([np.c_[xs, np.full_like(xs, y0)], np.c_[xs, np.full_like(xs, y1)],
                      np.c_[np.full_like(ys, x0), ys], np.c_[np.full_like(ys, x1), ys]])

def run(name, args, obs, v=30.0, along=0.0):
    m = MpcQP(N=20, dt=0.1, a_max=1.5, n_obs=3, d_safe=D_SAFE)
    ref = PlacedRef(make_reference('elipsa', args[:3] + [along], v, 60), 0, 0, 0)
    st = np.zeros(6); t = -1.0; P = []; ms = []; sl = []; dev = []; gov = TimeGovernor(); tau = t
    while tau < ref.T + 1.5 and t < ref.T + 15:
        tau = gov.step(ref, t, 0.1, st[:2], m.blocked)
        blk = ref.block(tau, 20, 0.1)
        t0 = time.perf_counter(); traj, _, info = m.solve(st, blk, obs, path_ahead(ref, tau, 20, 0.1)); ms.append((time.perf_counter() - t0) * 1e3)
        if traj is None:
            print(name, 'QP esuat la t', t); return
        st = traj[1].copy(); sl.append(info['slack'])
        r = ref.at(tau + 0.1); dev.append(math.hypot(st[0] - r[0], st[1] - r[1]))
        P.append(st[:2].copy()); t += 0.1
    P = np.array(P)
    dmin = min(np.min(np.hypot(obs[:, 0] - p[0], obs[:, 1] - p[1])) for p in P) if len(obs) else float('nan')
    print('%-28s dist. min %.3f m (cere %.2f) | abatere max %.1f cm | final %.2f cm | intarziere %.1f s | rezolvare med %.1f max %.1f ms | slack max %.3f'
          % (name, dmin, D_SAFE, max(dev) * 100, dev[-1] * 100, t - tau, np.median(ms), max(ms), max(sl)))
    return P

A = [60.0, 35.0, 1.0]
if __name__ == '__main__' and len(sys.argv) == 1:
  run('fara obstacol', A, np.zeros((0, 2)))
  run('cilindru pe traseu, dreapta', A, cylinder(0.60, 0.35))
  run('cilindru pe traseu, sus', A, cylinder(0.00, 0.70))
  run('cilindru 15 cm langa traseu', A, cylinder(0.60 + 0.15, 0.35))
  run('cutie 30x20 pe traseu', A, box(0.45, 0.25, 0.75, 0.45))
  run('cilindru sus, cu rotire', A, cylinder(0.00, 0.70), along=1.0)

if __name__ == '__main__' and len(sys.argv) > 1 and sys.argv[1] == 'x':
    A, B = 0.60, 0.35
    us = np.linspace(0, 2 * math.pi, 2000)
    E = np.c_[A * np.sin(us), B * (1 - np.cos(us))]
    for name, obs in (('pe traseu dreapta', cylinder(0.60, 0.35)), ('15 cm langa', cylinder(0.75, 0.35)),
                      ('15 cm in interior', cylinder(0.45, 0.35))):
        P = run(name, [60.0, 35.0, 1.0], obs)
        d = [np.min(np.hypot(E[:, 0] - p[0], E[:, 1] - p[1])) for p in P]
        i = int(np.argmax(d)); p = P[i]
        inside = (p[0] / A) ** 2 + ((p[1] - B) / B) ** 2 < 1
        print('   abatere max de la forma %.1f cm, robotul trece %s elipsei' % (d[i] * 100, 'IN INTERIORUL' if inside else 'IN AFARA'))

if __name__ == '__main__' and len(sys.argv) > 1 and sys.argv[1] == 'perete':
    wall = lambda x, y0, y1: np.c_[np.full(int((y1 - y0) / 0.03) + 1, x), np.arange(y0, y1 + 1e-9, 0.03)]
    run('perete 40 cm peste traseu', [60.0, 35.0, 1.0], wall(0.0, 0.50, 0.90))
    run('perete 80 cm peste traseu', [60.0, 35.0, 1.0], wall(0.0, 0.40, 1.20))
    run('perete inchide tot (x=-0.4)', [60.0, 35.0, 1.0], wall(-0.40, -1.0, 2.0))
