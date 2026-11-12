"""MPC liniar pentru Strafer (mecanum), fara ROS: problema QP si traiectoriile de referinta.

Rolul MPC-ului in cascada actuala
---------------------------------
ESP32 (basic_for200hz.ino, modul stream) urmareste la 200 Hz un PLAN: puncte la 0.1 s,
fiecare cu x, y, h si vx, vy, w in cadrul terenului, plus corectia PD dupa Pinpoint.
MPC-ul de pe Jetson nu comanda deci viteze, ci produce acel plan: pornind de la starea
masurata, cauta traseul pe orizontul urmator care se apropie cel mai mult de referinta,
respectand limitele rotilor, ale vitezei si ale accelerarii.

Modelul
-------
In cadrul terenului, pe fiecare axa (x, y, unghi) un dublu integrator, cu acceleratia
constanta pe pas ca intrare:
    v[k+1] = v[k] + a[k] dt
    p[k+1] = p[k] + v[k] dt + a[k] dt^2 / 2
Sasiul e holonom, deci axele sunt independente si dinamica e LINIARA. Singurul cuplaj e
in limitele rotilor: turatia unei roti depinde de viteza in cadrul ROBOTULUI, adica de
unghi. Unghiul pe orizont se ia din solutia de la pasul trecut (sau din masurare la
primul pas), deci constrangerile raman liniare: QP variabil in timp (LTV-MPC).

Variabilele de decizie sunt doar acceleratiile (3 N); pozitiile si vitezele se exprima
din ele (forma condensata). Cu N = 20 sunt 60 de variabile.

Turatiile rotilor (ca wheelSpeeds() din firmware, RPM, + = roata impinge inainte):
    M1 = cf vbx - cl vby - cr w     M2 = cf vbx + cl vby - cr w
    M3 = cf vbx - cl vby + cr w     M4 = cf vbx + cl vby + cr w
cu vbx, vby viteza in cadrul robotului (m/s), w in rad/s.
"""

import math

import casadi as cas
import numpy as np

# ---- Constante din basic_for200hz.ino (masurate, vezi comentariile de acolo) ----
RPM_PER_CMS = 60.0 / (math.pi * 10.4)   # roata de 104 mm
FWD_SCALE = 1.009
LAT_SCALE = 1.09
ROT_RPM_PER_DEGS = 1.239

CF = 100.0 * FWD_SCALE * RPM_PER_CMS          # RPM pe m/s, inainte
CL = 100.0 * LAT_SCALE * RPM_PER_CMS          # RPM pe m/s, lateral
CR = ROT_RPM_PER_DEGS * 180.0 / math.pi       # RPM pe rad/s
SIGN_LAT = np.array([-1.0, 1.0, -1.0, 1.0])
SIGN_ROT = np.array([-1.0, -1.0, 1.0, 1.0])


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def wheel_rpm(vx, vy, w, h):
    """Turatiile M1..M4 pentru viteza (vx, vy) in cadrul terenului si unghiul h."""
    c, s = math.cos(h), math.sin(h)
    vbx, vby = c * vx + s * vy, -s * vx + c * vy
    return CF * vbx + SIGN_LAT * CL * vby + SIGN_ROT * CR * w


class MpcQP(object):
    """QP-ul condensat. solve() primeste starea si referinta, intoarce traseul prezis."""

    def __init__(self, N=20, dt=0.1, q_pos=(40.0, 40.0, 10.0), q_vel=(1.0, 1.0, 0.3),
                 r_acc=(0.05, 0.05, 0.01), r_jerk=(0.2, 0.2, 0.05), terminal=5.0,
                 rpm_max=190.0, v_max=0.6, w_max=2.5, a_max=1.5, alpha_max=4.0,
                 solver='qpoases'):
        self.N, self.dt = N, dt
        self.rpm_max, self.v_max, self.w_max = rpm_max, v_max, w_max
        n = 3 * N
        self.n = n

        k = np.arange(1, N + 1)[:, None]
        i = np.arange(N)[None, :]
        self.Gv = np.where(i < k, dt, 0.0)
        self.Gp = np.where(i < k, dt * dt * (k - i - 0.5), 0.0)
        self.kdt = k[:, 0] * dt

        wk = np.ones(N)
        wk[-1] = terminal
        D = np.eye(N) - np.eye(N, k=-1)
        self.D = D
        self.r_jerk = np.array(r_jerk, float)
        self.q_pos = np.array(q_pos, float)
        self.q_vel = np.array(q_vel, float)
        self.wk = wk

        H = np.zeros((n, n))
        for j in range(3):
            Hj = 2.0 * (q_pos[j] * self.Gp.T @ (wk[:, None] * self.Gp)
                        + q_vel[j] * self.Gv.T @ (wk[:, None] * self.Gv)
                        + r_acc[j] * np.eye(N) + r_jerk[j] * D.T @ D)
            H[j * N:(j + 1) * N, j * N:(j + 1) * N] = Hj
        self.H = 0.5 * (H + H.T)

        lb = np.empty(n)
        lb[:2 * N] = -a_max
        lb[2 * N:] = -alpha_max
        self.lbx, self.ubx = lb, -lb

        # Randuri: 4 roti x N, apoi |vx|, |vy|, |w| x N
        self.m = 7 * N
        opts = {'printLevel': 'none', 'error_on_fail': False} if solver == 'qpoases' else \
            {'error_on_fail': False, 'osqp': {'verbose': False, 'eps_abs': 1e-5, 'eps_rel': 1e-5,
                                              'polish': True, 'max_iter': 4000}}
        self.qp = cas.conic('mpc', solver, {'h': cas.Sparsity.dense(n, n),
                                            'a': cas.Sparsity.dense(self.m, n)}, opts)
        # Rezerva: fara limitele de viteza si de roti (doar acceleratia), mereu fezabila
        self.qp_box = cas.conic('mpc_box', solver, {'h': cas.Sparsity.dense(n, n),
                                                    'a': cas.Sparsity(0, n)}, opts)
        self.z_prev = None
        self.h_pred = None

    # ------------------------------------------------------------------
    def solve(self, x0, ref):
        """x0: (x, y, h, vx, vy, w), cadrul terenului, h continuu.
        ref: matrice (N + 1) x 6, referinta la k = 0..N (doar 1..N intra in cost).
        Intoarce (traseu (N + 1) x 6, acceleratii N x 3, info)."""
        N, dt = self.N, self.dt
        p0 = np.array(x0[:3], float)
        v0 = np.array(x0[3:], float)
        ref = np.asarray(ref, float)

        g = np.zeros(self.n)
        for j in range(3):
            pf = p0[j] + v0[j] * self.kdt
            vf = np.full(N, v0[j])
            ep = self.wk * (pf - ref[1:, j])
            ev = self.wk * (vf - ref[1:, 3 + j])
            a_prev = self.z_prev[j * N + 1] if self.z_prev is not None else 0.0
            d0 = np.zeros(N)
            d0[0] = a_prev
            g[j * N:(j + 1) * N] = 2.0 * (self.q_pos[j] * self.Gp.T @ ep + self.q_vel[j] * self.Gv.T @ ev
                                          - self.r_jerk[j] * self.D.T @ d0)

        # Unghiul pe orizont, pentru limitele rotilor
        if self.h_pred is not None:
            hs = self.h_pred
        else:
            hs = p0[2] + v0[2] * self.kdt

        A = np.zeros((self.m, self.n))
        lba = np.zeros(self.m)
        uba = np.zeros(self.m)
        Gv = self.Gv
        r = 0
        for k in range(N):
            c, s = math.cos(hs[k]), math.sin(hs[k])
            for wi in range(4):
                cx = CF * c - SIGN_LAT[wi] * CL * s
                cy = CF * s + SIGN_LAT[wi] * CL * c
                ch = SIGN_ROT[wi] * CR
                A[r, 0:N] = cx * Gv[k]
                A[r, N:2 * N] = cy * Gv[k]
                A[r, 2 * N:] = ch * Gv[k]
                const = cx * v0[0] + cy * v0[1] + ch * v0[2]
                lba[r] = -self.rpm_max - const
                uba[r] = self.rpm_max - const
                r += 1
        for j, lim in ((0, self.v_max), (1, self.v_max), (2, self.w_max)):
            for k in range(N):
                A[r, j * N:(j + 1) * N] = Gv[k]
                lba[r] = -lim - v0[j]
                uba[r] = lim - v0[j]
                r += 1

        x_init = self._warm()
        sol = self.qp(h=self.H, g=g, a=A, lba=lba, uba=uba, lbx=self.lbx, ubx=self.ubx, x0=x_init)
        ok = self.qp.stats()['success']
        used = 'full'
        if not ok:
            sol = self.qp_box(h=self.H, g=g, lbx=self.lbx, ubx=self.ubx, x0=x_init)
            used = 'box' if self.qp_box.stats()['success'] else 'fail'
        if used == 'fail':
            self.z_prev = None
            self.h_pred = None
            return None, None, {'used': used}
        z = np.array(sol['x']).ravel()
        self.z_prev = z

        acc = z.reshape(3, N).T
        traj = np.zeros((N + 1, 6))
        traj[0] = np.concatenate([p0, v0])
        for j in range(3):
            traj[1:, j] = p0[j] + v0[j] * self.kdt + self.Gp @ acc[:, j]
            traj[1:, 3 + j] = v0[j] + self.Gv @ acc[:, j]
        # unghiul pe orizont la pasul urmator (decalat cu un pas)
        self.h_pred = np.concatenate([traj[2:, 2], traj[-1:, 2] + traj[-1, 5] * dt])
        rpm = max(np.max(np.abs(wheel_rpm(t[3], t[4], t[5], t[2]))) for t in traj)
        return traj, acc, {'used': used, 'rpm_max': rpm}

    def _warm(self):
        if self.z_prev is None:
            return np.zeros(self.n)
        z = self.z_prev.reshape(3, self.N)
        z = np.concatenate([z[:, 1:], z[:, -1:]], axis=1)
        return z.ravel()

    def reset(self):
        self.z_prev = None
        self.h_pred = None


# =====================================================================
#  Traiectorii de referinta. Coordonate fata de start: x inainte, y la stanga,
#  unghi antiorar. at(t) intoarce (x, y, h, vx, vy, w) in SI; t <= 0 = start.
# =====================================================================

class _PathRef(object):
    """Drum dat ca lista (s, x, y, h) in cm / rad, parcurs cu profil trapezoidal."""

    def _finish(self, pts, v, acc):
        self.pts = pts
        self.L = pts[-1][0]
        self.v = min(v, math.sqrt(max(self.L, 1e-9) * acc))
        self.acc = acc
        self.ta = self.v / acc
        self.tc = max((self.L - self.v * self.ta) / self.v, 0.0) if self.v > 0 else 0.0
        self.T = 2 * self.ta + self.tc
        self._s = np.array([p[0] for p in pts])

    def s_of_t(self, t):
        if t <= 0:
            return 0.0, 0.0
        if t < self.ta:
            return 0.5 * self.acc * t * t, self.acc * t
        if t < self.ta + self.tc:
            return 0.5 * self.v * self.ta + self.v * (t - self.ta), self.v
        if t < self.T:
            r = self.T - t
            return self.L - 0.5 * self.acc * r * r, self.acc * r
        return self.L, 0.0

    def at(self, t):
        s, sdot = self.s_of_t(t)
        pts = self.pts
        lo = int(np.searchsorted(self._s, s, side='right')) - 1
        lo = min(max(lo, 0), len(pts) - 2)
        p0, p1 = pts[lo], pts[lo + 1]
        ds = p1[0] - p0[0]
        u = min(max((s - p0[0]) / ds, 0.0), 1.0) if ds > 0 else 1.0
        x = p0[1] + u * (p1[1] - p0[1])
        y = p0[2] + u * (p1[2] - p0[2])
        h = p0[3] + u * (p1[3] - p0[3])
        if ds > 0:
            vx = sdot * (p1[1] - p0[1]) / ds
            vy = sdot * (p1[2] - p0[2]) / ds
            w = sdot * (p1[3] - p0[3]) / ds
        else:
            vx = vy = w = 0.0
        return (x / 100.0, y / 100.0, h, vx / 100.0, vy / 100.0, w)


class EllipseRef(_PathRef):
    """Ca P_ELLIPSE din firmware si stream_test.py: x = a sin t, y = b (1 - cos t).
    a, b in cm (b < 0 = spre dreapta); along = fata pe directia de mers; v cm/s, acc cm/s^2."""

    def __init__(self, a, b, turns=1.0, along=False, v=30.0, acc=60.0):
        n = int(400 * turns) + 1
        pts = []
        s, prev, turn, prev_ang = 0.0, None, 0.0, None
        for k in range(n):
            t = 2 * math.pi * turns * k / (n - 1)
            x, y = a * math.sin(t), b * (1 - math.cos(t))
            h = 0.0
            if along:
                ang = math.atan2(b * math.sin(t), a * math.cos(t))
                if prev_ang is not None:
                    turn += wrap_pi(ang - prev_ang)
                prev_ang = ang
                h = turn
            if prev is not None:
                s += math.hypot(x - prev[0], y - prev[1])
            pts.append((s, x, y, h))
            prev = (x, y)
        self._finish(pts, v, acc)


class LineRef(_PathRef):
    """Linie dreapta dx, dy (cm), rotita cu du grade pe drum. Rotirea intra in lungime
    ca un arc la 20 cm, ca in firmware, ca si rotirea pe loc sa aiba profil."""

    def __init__(self, dx, dy, du=0.0, v=30.0, acc=60.0):
        dh = math.radians(du)
        L = math.hypot(math.hypot(dx, dy), 20.0 * dh)
        self._finish([(0.0, 0.0, 0.0, 0.0), (L, dx, dy, dh)], v, acc)


class HoldRef(object):
    T = 0.0

    def at(self, t):
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


def make_reference(kind, args, v, acc):
    if kind in ('elipsa', 'ellipse'):
        a, b = args[0], args[1]
        turns = args[2] if len(args) > 2 else 1.0
        along = bool(args[3]) if len(args) > 3 else False
        return EllipseRef(a, b, turns, along, v, acc)
    if kind in ('cerc', 'circle'):
        r = args[0]
        turns = args[1] if len(args) > 1 else 1.0
        along = bool(args[2]) if len(args) > 2 else False
        return EllipseRef(abs(r), r, turns, along, v, acc)
    if kind in ('linie', 'line', 'm'):
        return LineRef(args[0], args[1], args[2] if len(args) > 2 else 0.0, v, acc)
    if kind in ('tine', 'hold'):
        return HoldRef()
    raise ValueError('traiectorie necunoscuta: %s' % kind)


class PlacedRef(object):
    """Referinta asezata la pozitia de start (x0, y0, h0) si pornita la momentul t_start."""

    def __init__(self, ref, x0, y0, h0):
        self.ref, self.x0, self.y0, self.h0 = ref, x0, y0, h0
        self.c, self.s = math.cos(h0), math.sin(h0)
        self.T = ref.T

    def at(self, tau):
        x, y, h, vx, vy, w = self.ref.at(tau)
        c, s = self.c, self.s
        return (self.x0 + c * x - s * y, self.y0 + s * x + c * y, self.h0 + h,
                c * vx - s * vy, s * vx + c * vy, w)

    def block(self, tau, N, dt):
        return np.array([self.at(tau + k * dt) for k in range(N + 1)])
