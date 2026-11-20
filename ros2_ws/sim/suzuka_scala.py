import json, math, numpy as np
from scipy.interpolate import splprep, splev
g = json.load(open('/root/ros2_ws/trasee/suzuka_jp-1962.geojson'))
c = np.array(g['features'][0]['geometry']['coordinates'], float)
lat0 = c[:, 1].mean()
P = np.c_[(c[:, 0] - c[0, 0]) * 111320 * math.cos(math.radians(lat0)), (c[:, 1] - c[0, 1]) * 110540]
L, W = 4.5, 2.5
best = None
for deg in np.arange(0, 180, 0.5):
    a = math.radians(deg); Rm = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    Q = P @ Rm.T; ext = Q.max(0) - Q.min(0); s = min(L / ext[0], W / ext[1])
    if best is None or s > best[0]: best = (s, deg, ext)
s, deg, ext = best
print('cel mai bun unghi %.1f grd: %.0f x %.0f m reali, scara 1:%.0f, pe teren %.2f x %.2f m, lungime %.2f m' % (deg, ext[0], ext[1], 1 / s, ext[0] * s, ext[1] * s, 5800 * s))
a = math.radians(deg); Rm = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
Q = (P @ Rm.T) * s
Q = Q - Q[0]                                   # startul (linia de start / sosire) in origine
# directia de plecare = x robotului
d0 = Q[1] - Q[0]; h0 = math.atan2(d0[1], d0[0])
Rr = np.array([[math.cos(-h0), -math.sin(-h0)], [math.sin(-h0), math.cos(-h0)]]); Q = Q @ Rr.T
SM = float(__import__('sys').argv[1]) if len(__import__('sys').argv) > 1 else 0.00005
tck, u = splprep([Q[:, 0], Q[:, 1]], s=SM * len(Q), per=True)
uu = np.linspace(0, 1, 6000); x, y = splev(uu, tck)
dx, dy = splev(uu, tck, der=1); ddx, ddy = splev(uu, tck, der=2)
k = (dx * ddy - dy * ddx) / (dx * dx + dy * dy) ** 1.5
ds = np.hypot(np.diff(x), np.diff(y))
# startul spline-ului exact in origine, cu directia de plecare spre +x (netezirea il muta)
P0 = np.array([x[0], y[0]]); t0 = math.atan2(dy[0], dx[0])
cr, sr = math.cos(-t0), math.sin(-t0)
xr, yr = cr * (x - P0[0]) - sr * (y - P0[1]), sr * (x - P0[0]) + cr * (y - P0[1])
Qr = np.c_[cr * (Q[:, 0] - P0[0]) - sr * (Q[:, 1] - P0[1]), sr * (Q[:, 0] - P0[0]) + cr * (Q[:, 1] - P0[1])]
x, y, Q = xr, yr, Qr
dev = [np.min(np.hypot(x - q[0], y - q[1])) for q in Q]
print('netezire %g: spline fata de punctele originale med %.2f max %.2f cm; start mutat %.1f cm, rotit %.1f grd' % (SM, np.median(dev) * 100, max(dev) * 100, np.hypot(*P0) * 100, math.degrees(t0)))
print('B-spline: lungime %.2f m; raza minima %.3f m; dreptunghi x %.2f..%.2f y %.2f..%.2f m (fata de start, x = directia de plecare)' % (ds.sum(), 1 / np.abs(k).max(), x.min(), x.max(), y.min(), y.max()))
np.save('/root/ros2_ws/trasee/suzuka_spline.npy', np.c_[x, y, k])
np.save('/root/ros2_ws/trasee/suzuka_puncte.npy', Q)
