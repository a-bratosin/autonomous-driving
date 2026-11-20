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

Obstacole (v2)
--------------
Cu n_obs > 0, solve() primeste si puncte de obstacol (lidar, cadrul terenului). Pentru
fiecare pas k se aleg cel mult n_obs puncte apropiate de pozitia prezisa la pasul trecut
si se impune cate un semiplan: robotul (un cerc cu raza d_safe) sta de partea libera a
unei drepte prin punct:
    n . p[k] + s[k] >= n . c + d_safe,   s[k] >= 0
Normala n e:
  - radiala, de la punct spre pozitia prezisa, daca traseul dorit trece pe langa punct;
  - LATERALA (perpendiculara pe directia de mers) daca traseul dorit trece prin obstacol.
    Cu normala radiala robotul ar fi impins inapoi si s-ar opri in fata obstacolului;
    cu cea laterala il ocoleste. Partea (stanga / dreapta) e cea in care e deja planul
    anterior, deci ramane aceeasi de la un pas la altul; la egalitate, stanga.
s[k] (o variabila pe pas) face constrangerile "moi": problema are mereu solutie, iar
incalcarea costa rho_lin * s + rho_quad * s^2, mult peste orice eroare de traseu (la
2000 / 2e4, robotul tinut 4 s in fata unui perete a ales sa treaca prin el, in simulare).

Turatiile rotilor (ca wheelSpeeds() din firmware, RPM, + = roata impinge inainte):
    M1 = cf vbx - cl vby - cr w     M2 = cf vbx + cl vby - cr w
    M3 = cf vbx - cl vby + cr w     M4 = cf vbx + cl vby + cr w
cu vbx, vby viteza in cadrul robotului (m/s), w in rad/s.
"""

import math

import casadi as cas
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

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
                 solver='qpoases', n_obs=0, d_safe=0.36, obs_range=0.6,
                 rho_lin=1.0e5, rho_quad=1.0e6, rho_prep_lin=50.0, rho_prep_quad=500.0,
                 v_lat_max=None):
        self.N, self.dt = N, dt
        self.rpm_max, self.v_max, self.w_max = rpm_max, v_max, w_max
        # viteza LATERALA fata de directia traseului (dat la o parte, ocoliri): mersul
        # inainte nu e afectat. None = fara limita separata
        self.v_lat_max = v_lat_max
        self.n_obs, self.d_safe, self.obs_range = int(n_obs), d_safe, obs_range
        self.rho_lin = rho_lin
        self.w_front = 1.0                       # m: ocolirea incepe cand obstacolul e la atat in fata
        self.w_back = 0.9                        # m: si se termina la atat dupa el
        self.max_detour = 0.90                   # m: ocolire mai lata = blocaj, robotul se opreste
        self.blocked = False
        self.side_hyst = 0.25                    # m: cat de mult mai scurta sa fie cealalta parte
        self.side_mem = []
        self.na = 3 * N                         # acceleratiile
        # + doua variabile de slabire pe pas: s (siguranta, scumpa) si s_prep (pregatirea
        # ocolirii, ieftina: o preferinta, nu o limita)
        n = self.na + (N + 1 if self.n_obs > 0 else 0)   # s pe fiecare pas + un s_prep comun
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
        self.rho_prep_lin = rho_prep_lin
        if self.n_obs > 0:
            H[self.na:self.na + N, self.na:self.na + N] = 2.0 * rho_quad * np.eye(N)
            H[self.na + N, self.na + N] = 2.0 * rho_prep_quad
        for j in range(3):
            Hj = 2.0 * (q_pos[j] * self.Gp.T @ (wk[:, None] * self.Gp)
                        + q_vel[j] * self.Gv.T @ (wk[:, None] * self.Gv)
                        + r_acc[j] * np.eye(N) + r_jerk[j] * D.T @ D)
            H[j * N:(j + 1) * N, j * N:(j + 1) * N] = Hj
        self.H = 0.5 * (H + H.T)

        lb = np.empty(n)
        lb[:2 * N] = -a_max
        lb[2 * N:3 * N] = -alpha_max
        self.lbx, self.ubx = lb, -lb
        if self.n_obs > 0:
            self.lbx[self.na:] = 0.0
            self.ubx[self.na:] = cas.inf

        # Randuri: 4 roti x K, apoi |vx|, |vy|, |w| x K, apoi n_obs x N obstacole. K = pasii
        # cu limite: toti din prima secunda, apoi unul din doi (QP mai mic, mai rapid: pe
        # Jetson, cu obstacole, varfurile de calcul treceau de 100 ms)
        self.k_lim = [k for k in range(N) if k < 10 or k % 2 == 1 or k == N - 1]
        K = len(self.k_lim)
        # viteza: |v| <= v_max ca octogon (4 directii, fiecare cu + si -), plus |w|
        self.vdirs = [(1.0, 0.0), (0.0, 1.0), (math.sqrt(0.5), math.sqrt(0.5)), (math.sqrt(0.5), -math.sqrt(0.5))]
        self.m = (4 + len(self.vdirs) + 1 + 1) * K + self.n_obs * N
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
        self.p_pred = None
        self.obs_rows = []

    # ------------------------------------------------------------------
    @staticmethod
    def cluster(obs, gap=0.15):
        """Grupeaza punctele: doua puncte la mai putin de gap sunt in acelasi obstacol."""
        pairs = cKDTree(obs).query_pairs(gap, output_type='ndarray')
        n = len(obs)
        g = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(n, n)) if len(pairs) \
            else coo_matrix((n, n))
        nc, lab = connected_components(g, directed=False)
        return lab, nc

    def _sides(self, obs, lab, nc, ref, path_pts=None):
        """Pentru fiecare obstacol: pe ce parte a traseului il ocolim (+1 stanga, -1 dreapta,
        0 = traseul trece oricum pe langa). Se alege ocolirea mai scurta; partea aleasa se
        pastreaza (side_mem) cat timp cealalta nu e mai scurta cu peste side_hyst."""
        sides = np.zeros(nc)
        mem_new = []
        R = ref[1:, :2]
        V = ref[1:, 3:5]
        # directia de mers de acum (primul pas cu viteza), pentru "obstacolul e in spate"
        k0 = int(np.argmax(np.hypot(V[:, 0], V[:, 1]) > 1e-3))
        sp0 = math.hypot(V[k0, 0], V[k0, 1])
        t0 = V[k0] / sp0 if sp0 > 1e-3 else np.zeros(2)
        tree = cKDTree(path_pts) if path_pts is not None and len(path_pts) > 1 else None
        for q in range(nc):
            P = obs[lab == q]
            cen = P.mean(axis=0)
            if tree is not None and np.min(tree.query(P)[0]) >= self.d_safe:
                # traseul real de acum inainte (orizontul + inca ~1.2 m) trece oricum la
                # cel putin d_safe de tot obstacolul: nu e nevoie de ocolire. Fara asta, pe
                # un circuit cu curbe, prelungirea in linie dreapta facea obstacolele din
                # afara curbelor sa para pe traseu (Suzuka: abateri de 16 cm, in simulare)
                continue
            k = int(np.argmin(np.hypot(R[:, 0] - cen[0], R[:, 1] - cen[1])))
            sp = math.hypot(V[k, 0], V[k, 1])
            if sp < 1e-3:
                continue
            t = V[k] / sp
            rel = P - R[k]
            lat = t[0] * rel[:, 1] - t[1] * rel[:, 0]       # + = punctul e in stanga traseului
            along = rel @ t
            # obstacolele pana la w_front in fata ultimului punct al orizontului (traseul
            # prelungit drept): ocolirea poate incepe inainte ca orizontul sa ajunga la ele
            near = (along > -max(self.w_back, self.d_safe)) & (along < max(self.w_front, self.d_safe))
            if not np.any(near) or (np.min(np.abs(lat[near])) >= self.d_safe and
                                    (np.all(lat[near] > 0) or np.all(lat[near] < 0))):
                continue                                    # traseul trece oricum la distanta
            mem = next((ms for mc, ms in self.side_mem if math.hypot(*(mc - cen)) < 0.30), None)
            if mem is None and sp0 > 1e-3 and np.max((P - ref[0, :2]) @ t0) < 0:
                # obstacol vazut prima data deja IN SPATELE robotului (de ex. un perete in
                # spatele startului): nu l-am ocolit, deci nu ii aplicam rampa de revenire
                continue
            need_left = np.max(lat) + self.d_safe           # cat trebuie mutat robotul in stanga
            need_right = -np.min(lat) + self.d_safe
            if min(need_left, need_right) > self.max_detour:
                self.blocked = True                         # prea lat: robotul se opreste in fata
                continue
            side = 1.0 if need_left <= need_right else -1.0
            for mc, ms in self.side_mem:
                if math.hypot(*(mc - cen)) < 0.30:
                    keep_cost = need_left if ms > 0 else need_right
                    if keep_cost - min(need_left, need_right) < self.side_hyst:
                        side = ms
                    break
            sides[q] = side
            mem_new.append((cen, side))
        self.side_mem = mem_new
        return sides

    def _obstacle_rows(self, p0, v0, ref, obs, path=None):
        """Randurile semiplanelor (vezi docstring-ul modulului). Intoarce (A, lb) pentru
        n_obs * N randuri; randurile nefolosite raman inactive (lb = -inf).
        path: nefolosit inca (anticiparea de-a lungul traseului real e de facut)."""
        N, n_obs = self.N, self.n_obs
        A = np.zeros((n_obs * N, self.n))
        lb = np.full(n_obs * N, -cas.inf)
        self.obs_rows = []
        self.blocked = False
        if obs is None or len(obs) == 0:
            self.side_mem = []
            return A, lb
        obs = np.asarray(obs, float)[:, :2]
        pp = self.p_pred if self.p_pred is not None else ref[1:, :2]
        R = ref[1:, :2]
        V = ref[1:, 3:5]
        reach = self.d_safe + self.obs_range
        # doar punctele la care poate ajunge orizontul
        span = np.vstack([pp, R, p0[None, :2]])
        dmin, _ = cKDTree(span).query(obs)
        obs = obs[dmin < reach]
        if len(obs) == 0:
            self.side_mem = []
            return A, lb
        lab, nc = self.cluster(obs)
        path_pts = np.vstack([ref[:, :2]] + ([np.asarray(path)[:, :2]] if path is not None and len(path) else []))
        sides = self._sides(obs, lab, nc, ref, path_pts)

        sp = np.hypot(V[:, 0], V[:, 1])
        T = np.where(sp[:, None] > 1e-3, V / np.maximum(sp, 1e-9)[:, None], 0.0)   # N x 2
        PERP = np.c_[-T[:, 1], T[:, 0]]
        rows = [[] for _ in range(N)]                       # (nrm, bound, c, pregatire?)
        lat_cl = [set() for _ in range(N)]
        # 1) laterale: un semiplan pe tot obstacolul, cat timp traseul trece pe langa el
        #    (fereastra: w_front inaintea obstacolului, w_back dupa el, pe directia de mers)
        for q in np.nonzero(sides)[0]:
            P = obs[lab == q]
            along = (P[None, :, 0] - R[:, None, 0]) * T[:, None, 0] + (P[None, :, 1] - R[:, None, 1]) * T[:, None, 1]
            act = np.any((along > -self.w_back) & (along < self.w_front), axis=1) & (sp > 1e-3)
            # cat de departe e obstacolul in fata (ahead) sau in spatele (behind) pasului k;
            # pana la d_safe e nevoie de toata distanta laterala, apoi ea scade liniar la 0
            # la w_front in fata / w_back in spate: robotul se da la o parte si revine treptat
            ahead = np.maximum(np.min(along, axis=1), 0.0)
            behind = np.maximum(-np.max(along, axis=1), 0.0)
            r_f = np.clip((self.w_front - ahead) / max(self.w_front - self.d_safe, 1e-6), 0.0, 1.0)
            r_b = np.clip((self.w_back - behind) / max(self.w_back - self.d_safe, 1e-6), 0.0, 1.0)
            ramp = np.minimum(r_f, r_b)
            for k in np.nonzero(act & (ramp > 0))[0]:
                nrm = sides[q] * PERP[k]
                proj = P @ nrm
                j = int(np.argmax(proj))
                # distanta laterala ceruta creste treptat: de la traseu (ramp 0, obstacolul la
                # w_front in fata) la toata (ramp 1, obstacolul la d_safe sau mai aproape)
                full = float(proj[j]) + self.d_safe
                on_path = float(nrm @ R[k])
                if ramp[k] >= 1.0:
                    rows[k].append((nrm, full, P[j], False))
                else:
                    # pregatirea ocolirii: doar o preferinta (slabirea ieftina s_prep), ca sa
                    # nu concureze cu distanta de siguranta fata de alt obstacol
                    rows[k].append((nrm, on_path + ramp[k] * (full - on_path), P[j], True))
                if ramp[k] >= 1.0:
                    # in dreptul obstacolului: doar semiplanul lateral (unul radial l-ar
                    # impinge inapoi). Cu rampa partiala raman si cele radiale: pe o curba
                    # descompunerea inainte / lateral e aproximativa
                    lat_cl[k].add(q)
        # 2) restul: semiplane radiale de la cele mai apropiate puncte (cate unul pe celula
        #    de 15 cm, ca sa fie raspandite)
        cell = np.floor(obs / 0.15).astype(np.int64)
        _, rep_idx = np.unique(cell[:, 0] * 1000003 + cell[:, 1], return_index=True)
        C = obs[rep_idx]
        CL = lab[rep_idx]
        D = np.hypot(C[None, :, 0] - pp[:, None, 0], C[None, :, 1] - pp[:, None, 1])   # N x M
        order = np.argsort(D, axis=1)
        for k in range(N):
            free_slots = n_obs - len(rows[k])
            if free_slots <= 0:
                continue
            for i in order[k]:
                if D[k, i] > reach or free_slots <= 0:
                    break
                if CL[i] in lat_cl[k]:
                    continue
                c = C[i]
                v = pp[k] - c
                if math.hypot(*v) < 1e-3:
                    v = R[k] - c
                if math.hypot(*v) < 1e-3:
                    continue
                nrm = v / math.hypot(*v)
                rows[k].append((nrm, float(nrm @ c) + self.d_safe, c, False))
                free_slots -= 1
        free = p0[None, :2] + v0[None, :2] * self.kdt[:, None]
        for k in range(N):
            # cele de siguranta primele (daca nu incap toate in n_obs randuri)
            rk_sorted = sorted(rows[k], key=lambda r_: r_[3])
            for slot, (nrm, bound, c, prep) in enumerate(rk_sorted[:n_obs]):
                r = k * n_obs + slot
                A[r, 0:N] = nrm[0] * self.Gp[k]
                A[r, N:2 * N] = nrm[1] * self.Gp[k]
                A[r, self.na + N if prep else self.na + k] = 1.0
                lb[r] = bound - nrm @ free[k]
                self.obs_rows.append((k, c, nrm))
        return A, lb

    def solve(self, x0, ref, obs=None, path=None):
        """x0: (x, y, h, vx, vy, w), cadrul terenului, h continuu.
        ref: matrice (N + 1) x 6, referinta la k = 0..N (doar 1..N intra in cost).
        obs: puncte de obstacol M x 2 (m, cadrul terenului), doar daca n_obs > 0.
        path: traseul dorit dupa orizont (K x 2), pentru a incepe ocolirea din timp.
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

        if self.n_obs > 0:
            g[self.na:self.na + N] = self.rho_lin
            g[self.na + N:] = self.rho_prep_lin
        A = np.zeros((self.m, self.n))
        lba = np.zeros(self.m)
        uba = np.zeros(self.m)
        Gv = self.Gv
        r = 0
        for k in self.k_lim:
            c, s = math.cos(hs[k]), math.sin(hs[k])
            for wi in range(4):
                cx = CF * c - SIGN_LAT[wi] * CL * s
                cy = CF * s + SIGN_LAT[wi] * CL * c
                ch = SIGN_ROT[wi] * CR
                A[r, 0:N] = cx * Gv[k]
                A[r, N:2 * N] = cy * Gv[k]
                A[r, 2 * N:3 * N] = ch * Gv[k]
                const = cx * v0[0] + cy * v0[1] + ch * v0[2]
                lba[r] = -self.rpm_max - const
                uba[r] = self.rpm_max - const
                r += 1
        # viteza TOTALA (nu pe fiecare axa): octogonul circumscris cercului de raza v_max
        # (pe diagonale cel mult 8 % peste). Pe axe separate robotul putea merge cu v_max
        # inainte si v_max lateral deodata, adica 1.4 v_max: ocoliri prea bruste.
        for cx, cy in self.vdirs:
            for k in self.k_lim:
                A[r, 0:N] = cx * Gv[k]
                A[r, N:2 * N] = cy * Gv[k]
                c0 = cx * v0[0] + cy * v0[1]
                lba[r] = -self.v_max - c0
                uba[r] = self.v_max - c0
                r += 1
        for k in self.k_lim:
            A[r, 2 * N:3 * N] = Gv[k]
            lba[r] = -self.w_max - v0[2]
            uba[r] = self.w_max - v0[2]
            r += 1
        # viteza laterala fata de traseu (perpendiculara pe viteza referintei la pasul k)
        for k in self.k_lim:
            vr = ref[k + 1, 3:5]
            sp = math.hypot(vr[0], vr[1])
            if self.v_lat_max is None or sp < 1e-3:
                lba[r], uba[r] = -cas.inf, cas.inf          # rand inactiv
            else:
                px, py = -vr[1] / sp, vr[0] / sp
                A[r, 0:N] = px * Gv[k]
                A[r, N:2 * N] = py * Gv[k]
                c0 = px * v0[0] + py * v0[1]
                lba[r] = -self.v_lat_max - c0
                uba[r] = self.v_lat_max - c0
            r += 1
        if self.n_obs > 0:
            Ao, lbo = self._obstacle_rows(p0, v0, ref, obs, path)
            A[r:, :] = Ao
            lba[r:] = lbo
            uba[r:] = cas.inf

        x_init = self._warm()
        sol = self.qp(h=self.H, g=g, a=A, lba=lba, uba=uba, lbx=self.lbx, ubx=self.ubx, x0=x_init)
        ok = self.qp.stats()['success']
        used = 'full'
        if not ok:
            sol = self.qp_box(h=self.H, g=g, lbx=self.lbx, ubx=self.ubx, x0=x_init)
            used = 'box' if self.qp_box.stats()['success'] else 'fail'
        if used == 'fail':
            self.reset()
            return None, None, {'used': used}
        z = np.array(sol['x']).ravel()
        self.z_prev = z

        acc = z[:self.na].reshape(3, N).T
        traj = np.zeros((N + 1, 6))
        traj[0] = np.concatenate([p0, v0])
        for j in range(3):
            traj[1:, j] = p0[j] + v0[j] * self.kdt + self.Gp @ acc[:, j]
            traj[1:, 3 + j] = v0[j] + self.Gv @ acc[:, j]
        # unghiul pe orizont la pasul urmator (decalat cu un pas)
        self.h_pred = np.concatenate([traj[2:, 2], traj[-1:, 2] + traj[-1, 5] * dt])
        self.p_pred = np.vstack([traj[2:, :2], traj[-1:, :2] + traj[-1, 3:5] * dt])
        rpm = max(np.max(np.abs(wheel_rpm(t[3], t[4], t[5], t[2]))) for t in traj)
        slack = float(np.max(z[self.na:self.na + N])) if self.n_obs > 0 else 0.0
        return traj, acc, {'used': used, 'rpm_max': rpm, 'slack': slack,
                           'n_obs_rows': len(self.obs_rows), 'blocked': self.blocked}

    def _warm(self):
        if self.z_prev is None:
            return np.zeros(self.n)
        z = self.z_prev[:self.na].reshape(3, self.N)
        z = np.concatenate([z[:, 1:], z[:, -1:]], axis=1).ravel()
        if self.n_obs > 0:
            z = np.concatenate([z, np.zeros(self.N + 1)])
        return z

    def reset(self):
        self.z_prev = None
        self.h_pred = None
        self.p_pred = None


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


class FileTrackRef(object):
    """Traseu inchis din fisier (x, y si curbura pe o polilinie deasa, de ex. un B-spline:
    trasee/suzuka_spline.npy), parcurs de `turns` ori cu VITEZA DUPA CURBURA:
        v(s) = min(v_max, sqrt(a_lat / |k(s)|)),
    apoi o trecere inainte si una inapoi ca acceleratia pe drum sa nu depaseasca a_long;
    pleaca si se opreste din repaus. Fata ramane fixa (along = False) sau urmeaza drumul.
    Coordonatele din fisier sunt fata de start, cu x = directia de plecare."""

    def __init__(self, path_file, turns=1.0, a_lat=0.5, v=50.0, acc=60.0, along=False, w_lim=1.5):
        D = np.load(path_file)
        xy, k = D[:, :2], D[:, 2]
        seg = np.hypot(*np.diff(xy, axis=0).T)
        lap = float(seg.sum() + math.hypot(*(xy[0] - xy[-1])))
        n_lap = len(xy)
        reps = int(math.ceil(turns)) + 1
        XY = np.vstack([xy] * reps)
        K = np.concatenate([k] * reps)
        S = np.r_[0.0, np.cumsum(np.hypot(*np.diff(XY, axis=0).T))]
        L = turns * lap
        m = S <= L + 1e-9
        self.S, self.XY, K = S[m], XY[m], K[m]
        vmax, alat, along_acc = v / 100.0, a_lat, acc / 100.0
        vl = np.minimum(vmax, np.sqrt(alat / np.maximum(np.abs(K), 1e-6)))
        if along:
            # cu fata pe directia de mers robotul se roteste cu w = v |k|: si viteza de
            # rotire e limitata (in acul de par, raza 3 cm, w = 33 rad/s la 1 m/s)
            vl = np.minimum(vl, w_lim / np.maximum(np.abs(K), 1e-6))
        vl[0] = vl[-1] = 0.0
        ds = np.diff(self.S)
        for i in range(1, len(vl)):                       # inainte: accelerarea
            vl[i] = min(vl[i], math.sqrt(vl[i - 1] ** 2 + 2 * along_acc * ds[i - 1]))
        for i in range(len(vl) - 2, -1, -1):              # inapoi: franarea
            vl[i] = min(vl[i], math.sqrt(vl[i + 1] ** 2 + 2 * along_acc * ds[i]))
        self.V = vl
        vm = np.maximum((vl[1:] + vl[:-1]) / 2, 1e-3)
        self.Tt = np.r_[0.0, np.cumsum(ds / vm)]
        self.T = float(self.Tt[-1])
        d = np.gradient(self.XY, axis=0)
        self.Tan = d / np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-9)[:, None]
        self.H = np.zeros(len(self.S))
        if along:
            ang = np.unwrap(np.arctan2(self.Tan[:, 1], self.Tan[:, 0]))
            self.H = ang - ang[0]
        self.lap, self.v_min = lap, float(np.min(vl[1:-1])) if len(vl) > 2 else 0.0

    def at(self, t):
        if t <= 0:
            return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        t = min(t, self.T)
        i = int(np.clip(np.searchsorted(self.Tt, t) - 1, 0, len(self.Tt) - 2))
        u = (t - self.Tt[i]) / max(self.Tt[i + 1] - self.Tt[i], 1e-9)
        x, y = self.XY[i] + u * (self.XY[i + 1] - self.XY[i])
        h = self.H[i] + u * (self.H[i + 1] - self.H[i])
        v = self.V[i] + u * (self.V[i + 1] - self.V[i])
        tx, ty = self.Tan[i]
        w = (self.H[i + 1] - self.H[i]) / max(self.Tt[i + 1] - self.Tt[i], 1e-9)
        if t >= self.T:
            v, w = 0.0, 0.0
        return (float(x), float(y), float(h), float(v * tx), float(v * ty), float(w))


def make_reference(kind, args, v, acc, path_file=''):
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
    if kind in ('traseu', 'track'):
        # args: [ture, a_lat (m/s^2), mod (0 fata fixa / 1 pe directia de mers), w_lim (rad/s)]
        turns = args[0] if len(args) > 0 else 1.0
        a_lat = args[1] if len(args) > 1 else 0.5
        along = bool(args[2]) if len(args) > 2 else False
        w_lim = args[3] if len(args) > 3 else 1.5
        return FileTrackRef(path_file, turns, a_lat, v, acc, along, w_lim)
    raise ValueError('traiectorie necunoscuta: %s' % kind)


def path_ahead(ref, tau, N, dt, ahead=1.2, step=0.05):
    """Traseul dorit de la capatul orizontului inca `ahead` m inainte (puncte la ~step m),
    pentru MpcQP.solve(path=...)."""
    pts = []
    t = tau + N * dt
    last = ref.at(t)
    dist = 0.0
    t_end = getattr(ref, 'T', 0.0) + 0.1
    while dist < ahead and t < t_end + 1e-9:
        p = ref.at(t)
        v = math.hypot(p[3], p[4])
        pts.append(p[:2])
        dist += math.hypot(p[0] - last[0], p[1] - last[1])
        last = p
        t += step / max(v, 0.05)
    return np.array(pts) if len(pts) > 1 else None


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


class TimeGovernor(object):
    """Timpul traseului (tau) merge mai incet cand robotul ramane in urma PE DIRECTIA DE
    MERS (de ex. ocoleste un obstacol sau e blocat): referinta il asteapta, in loc sa
    plece mai departe si sa-l traga peste colt. Abaterea laterala (ocolirea) nu
    incetineste timpul. Viteza timpului: 1 pana la lag0, scade liniar, 0 la lag0 + span."""

    def __init__(self, lag0=0.08, span=0.20):
        self.lag0, self.span = lag0, span
        self.tau = None

    def step(self, ref, tau_wall, dt, pos, hold=False):
        """ref: PlacedRef; tau_wall: timpul fara intarziere (din ceas); pos: (x, y) robot;
        hold: drumul e blocat, timpul sta pe loc. Intoarce tau de folosit acum."""
        if self.tau is None or tau_wall <= 0:
            self.tau = tau_wall
            return self.tau
        if hold:
            return self.tau
        r = ref.at(self.tau)
        v = math.hypot(r[3], r[4])
        rate = 1.0
        if v > 1e-3:
            lag = ((r[0] - pos[0]) * r[3] + (r[1] - pos[1]) * r[4]) / v
            rate = min(max(1.0 - (lag - self.lag0) / self.span, 0.0), 1.0)
        self.tau = min(self.tau + rate * dt, tau_wall)
        return self.tau
