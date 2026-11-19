"""Orientarea lidarului din doua miscari masurate cu Pinpoint (20 cm inainte, 90 grd stanga).
ICP punct-la-punct intre scanarile statice dinainte si de dupa fiecare miscare."""
import sys, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
from mpc_controller import obstacles as O
L = '/root/ros2_ws/loguri/lidar/'
d = np.load(L + 'cal1.npz', allow_pickle=True)
T0 = float(open(L + 'cal1_t0.txt').read().split()[1])
t = d['t'] - T0

def cloud(t0, t1):
    P = []
    for ti, a, r in zip(t, d['a'], d['r']):
        if t0 <= ti <= t1:
            xy, _ = O.scan_points(r, a[0], a[1] - a[0], r_max=5.0)
            P.append(xy)
    return np.vstack(P), len(P)

def nn(A, B):   # pentru fiecare punct din A, cel mai apropiat din B
    idx = np.empty(len(A), int); dist = np.empty(len(A))
    for i in range(0, len(A), 300):
        D = ((A[i:i+300, None, :] - B[None, :, :]) ** 2).sum(-1)
        idx[i:i+300] = D.argmin(1); dist[i:i+300] = np.sqrt(D.min(1))
    return idx, dist

def icp(src, dst, th0=0.0, it=60):
    """Gaseste R, t cu dst ~ R src + t."""
    th, tr = th0, np.zeros(2)
    for k in range(it):
        c, s = math.cos(th), math.sin(th)
        S = src @ np.array([[c, s], [-s, c]]) + tr
        idx, dist = nn(S, dst)
        lim = max(0.05, np.percentile(dist, 70)) if k > 5 else 0.5
        m = dist < lim
        a, b = src[m], dst[idx[m]]
        ma, mb = a.mean(0), b.mean(0)
        H = (a - ma).T @ (b - mb)
        th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        c, s = math.cos(th), math.sin(th)
        tr = mb - np.array([[c, -s], [s, c]]) @ ma
    return th, tr, float(np.median(dist[m])), m.mean()

A, na = cloud(0.5, 2.9); B, nb = cloud(5.5, 9.5); C, nc = cloud(13.0, 16.5)
A = O.voxel(A, 0.02); B = O.voxel(B, 0.02); C = O.voxel(C, 0.02)
print('scanari statice: %d / %d / %d, puncte %d / %d / %d' % (na, nb, nc, len(A), len(B), len(C)))
# 1) inainte: punctele din B duse in A
th1, t1, e1, f1 = icp(B, A)
phi = math.degrees(math.atan2(t1[1], t1[0]))
print('MISCAREA 1 (Pinpoint: 19.7 cm inainte, 0.1 grd): lidarul vede %.1f cm, directia %.1f grd in cadrul laserului, rotire %.2f grd (potrivire %.1f mm, %.0f%% puncte)'
      % (np.hypot(*t1) * 100, phi, math.degrees(th1), e1 * 1000, f1 * 100))
print('   -> laser_yaw = %.1f grd (fata robotului e la %.1f grd in cadrul laserului)' % (-phi, phi))
# 2) rotire: punctele din C duse in B (incercam ambele sensuri ca start)
best = None
for th0 in (math.radians(90), math.radians(-90)):
    r = icp(C, B, th0)
    if best is None or r[2] < best[2]:
        best = r
th2, t2, e2, f2 = best
print('MISCAREA 2 (Pinpoint: +89.8 grd, spre stanga): lidarul vede rotire %.2f grd, deplasare %.1f cm (potrivire %.1f mm, %.0f%% puncte)'
      % (math.degrees(th2), np.hypot(*t2) * 100, e2 * 1000, f2 * 100))
print('   -> laser_flip = %s' % ('false (acelasi sens)' if th2 > 0 else 'TRUE (sens invers)'))
