import json, math, numpy as np
from scipy.interpolate import splprep, splev
g = json.load(open('/root/ros2_ws/trasee/suzuka_jp-1962.geojson'))
c = np.array(g['features'][0]['geometry']['coordinates'], float)
lat0 = c[:, 1].mean()
X = (c[:, 0] - c[0, 0]) * 111320 * math.cos(math.radians(lat0)); Y = (c[:, 1] - c[0, 1]) * 110540
P = np.c_[X, Y]
closed = np.hypot(*(P[0] - P[-1])) < 50
seg = np.hypot(*np.diff(P, axis=0).T)
print('puncte %d, inchis %s (capete la %.0f m), lungime polilinie %.0f m, distanta intre puncte med %.0f max %.0f m' % (len(P), closed, np.hypot(*(P[0]-P[-1])), seg.sum(), np.median(seg), seg.max()))
# orientarea: axa principala
M = P - P.mean(0); w, V = np.linalg.eigh(M.T @ M); ang = math.atan2(V[1, 1], V[0, 1])
R = np.array([[math.cos(-ang), -math.sin(-ang)], [math.sin(-ang), math.cos(-ang)]]); Q = M @ R.T
ext = Q.max(0) - Q.min(0); print('dupa rotire: %.0f x %.0f m' % tuple(ext))
for L, W in ((4.5, 2.5),):
    s = min(L / ext[0], W / ext[1]); print('scara %.5f (1 m pe teren = %.0f m reali); traseul scalat %.2f x %.2f m, lungime %.2f m' % (s, 1 / s, ext[0] * s, ext[1] * s, seg.sum() * s))
    Qs = Q * s
    if np.hypot(*(Qs[0] - Qs[-1])) > 1e-6: Qs = np.vstack([Qs, Qs[:1]])
    tck, u = splprep([Qs[:, 0], Qs[:, 1]], s=0.0005 * len(Qs), per=True)
    uu = np.linspace(0, 1, 4000)
    x, y = splev(uu, tck); dx, dy = splev(uu, tck, der=1); ddx, ddy = splev(uu, tck, der=2)
    k = (dx * ddy - dy * ddx) / (dx * dx + dy * dy) ** 1.5
    ds = np.hypot(np.diff(x), np.diff(y)); Ltot = ds.sum()
    Rmin = 1 / np.abs(k).max()
    print('B-spline: lungime %.2f m, raza minima %.3f m; puncte cu raza < 0.15 m: %.0f%% din traseu' % (Ltot, Rmin, 100 * (np.abs(k) > 1 / 0.15).mean()))
    for a_lat in (0.3, 0.5):
        v = np.minimum(0.5, np.sqrt(a_lat / np.maximum(np.abs(k), 1e-6)))
        T = np.sum(ds / ((v[1:] + v[:-1]) / 2))
        print('  cu acceleratia laterala %.1f m/s2 si v max 0.5 m/s: viteza in cea mai stransa curba %.2f m/s, tura %.0f s' % (a_lat, v.min(), T))
    # autointersectia (podul)
    pts = np.c_[x, y][::10]
    best = 9
    for i in range(len(pts)):
        for j in range(i + 40, len(pts)):
            if j - i > len(pts) - 40: continue
            d = np.hypot(*(pts[i] - pts[j])); best = min(best, d)
    print('  doua portiuni ale traseului se apropie la %.3f m (incrucisarea)' % best)
    np.save('/root/ros2_ws/trasee/suzuka_scalat.npy', np.c_[x, y])
