"""Obstacolele din lidar, fara ROS: din scanare in puncte in cadrul terenului, plus
verificarea de siguranta. Folosit de obstacle_node.py; testabil pe scanari inregistrate.

Cadre:
  laser  - cum da RPLIDAR-ul unghiurile; trecut in cadrul robotului cu laser_yaw (rad) si,
           daca e montat cu susul in jos sau unghiurile cresc invers, cu laser_flip
  robot  - x inainte, y la stanga, originea in centrul robotului (lidarul e in centru)
  teren  - odom: ca la MPC
"""

import math

import numpy as np

# Strafer, dimensiunile maxime (cu roti): 440 x 451.7 mm
HALF_L = 0.220
HALF_W = 0.226


def scan_points(ranges, angle_min, angle_inc, laser_yaw=0.0, laser_flip=False,
                r_min=0.15, r_max=6.0):
    """Punctele valide ale unei scanari, in cadrul robotului. Intoarce (xy N x 2, index)."""
    r = np.asarray(ranges, float)
    i = np.arange(len(r))
    a = angle_min + i * angle_inc
    if laser_flip:
        a = -a
    a = a + laser_yaw
    ok = np.isfinite(r) & (r > r_min) & (r < r_max)
    return np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], i[ok]


def remove_self(xy, margin=0.03):
    """Scoate punctele care cad pe robot (fire, catarg, roti)."""
    inside = (np.abs(xy[:, 0]) < HALF_L + margin) & (np.abs(xy[:, 1]) < HALF_W + margin)
    return xy[~inside], ~inside


def to_field(xy, pose):
    """Puncte din cadrul robotului in cadrul terenului. pose: (x, y, h) sau N x 3 (cate o
    pozitie pe punct, pentru scanarea facuta in miscare)."""
    pose = np.asarray(pose, float)
    if pose.ndim == 1:
        pose = np.broadcast_to(pose, (len(xy), 3))
    c, s = np.cos(pose[:, 2]), np.sin(pose[:, 2])
    return np.c_[pose[:, 0] + c * xy[:, 0] - s * xy[:, 1], pose[:, 1] + s * xy[:, 0] + c * xy[:, 1]]


def voxel(xy, size=0.05):
    """Un punct pe celula de size x size (media), ca MPC-ul sa aiba putine puncte."""
    if len(xy) == 0:
        return xy
    key = np.floor(xy / size).astype(np.int64)
    _, inv = np.unique(key[:, 0] * 1000003 + key[:, 1], return_inverse=True)
    out = np.zeros((inv.max() + 1, 2))
    np.add.at(out, inv, xy)
    cnt = np.bincount(inv)
    return out / cnt[:, None]


class PoseHistory(object):
    """Pozitiile recente (t, x, y, h continuu), ca fiecare punct al scanarii sa fie pus
    in teren dupa pozitia robotului de la momentul lui (o scanare dureaza ~0.13 s)."""

    def __init__(self, keep=2.0):
        self.keep = keep
        self.t, self.p = [], []

    def add(self, t, x, y, h):
        if self.p:
            h = self.p[-1][2] + math.atan2(math.sin(h - self.p[-1][2]), math.cos(h - self.p[-1][2]))
        self.t.append(t)
        self.p.append((x, y, h))
        while self.t and t - self.t[0] > self.keep:
            self.t.pop(0)
            self.p.pop(0)

    def at(self, ts):
        if not self.t:
            return None
        T = np.array(self.t)
        P = np.array(self.p)
        ts = np.clip(np.asarray(ts, float), T[0], T[-1])
        return np.c_[np.interp(ts, T, P[:, 0]), np.interp(ts, T, P[:, 1]), np.interp(ts, T, P[:, 2])]


def swept_hit(xy_robot, v_robot, w, horizon=0.3, step=0.05, margin=0.03):
    """Siguranta: robotul (dreptunghiul lui, marit cu margin) mutat cu viteza de acum
    pe urmatoarele horizon secunde. Intoarce (lovit, distanta minima de la marginea
    robotului la un punct, in m). v_robot in cadrul robotului (m/s), w rad/s."""
    if len(xy_robot) == 0:
        return False, float('inf')
    hit = False
    for t in np.arange(0.0, horizon + 1e-9, step):
        th = w * t
        c, s = math.cos(th), math.sin(th)
        dx, dy = v_robot[0] * t, v_robot[1] * t
        # puncte in cadrul robotului mutat: rotit cu th si deplasat cu (dx, dy)
        px = xy_robot[:, 0] - dx
        py = xy_robot[:, 1] - dy
        qx = c * px + s * py
        qy = -s * px + c * py
        if np.any((np.abs(qx) < HALF_L + margin) & (np.abs(qy) < HALF_W + margin)):
            hit = True
            break
    gx = np.maximum(np.abs(xy_robot[:, 0]) - HALF_L, 0.0)
    gy = np.maximum(np.abs(xy_robot[:, 1]) - HALF_W, 0.0)
    return hit, float(np.min(np.hypot(gx, gy)))


def drop_behind(xy_robot, v_robot, keep=0.25, v_min=0.05):
    """Scoate punctele din SPATELE robotului (opus directiei de mers; cand robotul sta,
    opus fetei) aflate la peste `keep` m de marginea robotului. Pentru MPC: un perete din
    spatele startului nu trebuie ocolit. Siguranta (swept_hit) primeste toate punctele."""
    if len(xy_robot) == 0 or keep is None or keep < 0:
        return np.ones(len(xy_robot), bool)
    sp = math.hypot(v_robot[0], v_robot[1])
    d = (v_robot[0] / sp, v_robot[1] / sp) if sp > v_min else (1.0, 0.0)
    along = xy_robot[:, 0] * d[0] + xy_robot[:, 1] * d[1]
    # cat de departe e robotul (dreptunghiul) pe directia d, de la centru
    half = abs(d[0]) * HALF_L + abs(d[1]) * HALF_W
    behind = along < -(half + keep)
    return ~behind


def remove_isolated(xy, radius=0.05, min_neighbors=2):
    """Scoate punctele izolate (zgomot / reflexii ale lidarului): un obiect real da multe
    puncte apropiate (1080 de raze pe tura: ~2 mm intre puncte la 30 cm, ~1.7 cm la 3 m).
    2026-11-19: un singur punct fals la 3 cm de robot a declansat oprirea de siguranta."""
    if len(xy) == 0 or min_neighbors <= 0:
        return xy, np.ones(len(xy), bool)
    from scipy.spatial import cKDTree
    cnt = np.array([len(n) - 1 for n in cKDTree(xy).query_ball_point(xy, radius)])
    keep = cnt >= min_neighbors
    return xy[keep], keep
