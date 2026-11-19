"""python3 analiza_obstacole.py loguri/NUME [xmax]: obstacolele de langa traseu si traseul robotului (NUME_harta.png)."""
import sys, csv, math, numpy as np
sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')
from mpc_controller.mpc_core import MpcQP
base = sys.argv[1]; XMAX = float(sys.argv[2]) if len(sys.argv) > 2 else 2.8
d = np.load(base + '_obs.npz', allow_pickle=True)
P = np.vstack([p for p in d['pts'] if len(p)])
cell = np.floor(P / 0.05).astype(int); key = cell[:, 0] * 100000 + cell[:, 1]
u, cnt = np.unique(key, return_counts=True)
stable = set(u[cnt >= 0.3 * len(d['pts'])])            # vazute in cel putin 30 % din scanari
S = P[np.isin(key, list(stable))]
S = np.unique(np.round(S, 2), axis=0)
corr = S[(S[:, 0] > -0.3) & (S[:, 0] < XMAX) & (np.abs(S[:, 1]) < 0.9)]
lab, nc = MpcQP.cluster(corr) if len(corr) else (np.array([]), 0)
print('obstacole stabile langa traseu (|y| < 0.9 m):')
for q in range(nc):
    c = corr[lab == q]
    print('  x %.2f..%.2f  y %.2f..%.2f m  (%d puncte)' % (c[:, 0].min(), c[:, 0].max(), c[:, 1].min(), c[:, 1].max(), len(c)))
t = [a for a in csv.DictReader(open(base + '_tele.csv'))]
X = np.array([[float(a['x']), float(a['y'])] for a in t])
dmin = min(np.min(np.hypot(corr[:, 0] - x, corr[:, 1] - y)) for x, y in X[::5]) if len(corr) else float('nan')
print('robotul: y max %.1f cm, y min %.1f cm; centrul la cel mult %.3f m de un obstacol stabil' % (X[:, 1].max() * 100, X[:, 1].min() * 100, dmin))
try:
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 4))
    ax.scatter(S[:, 0], S[:, 1], s=2, c='0.6', label='lidar (stabil)')
    if len(corr): ax.scatter(corr[:, 0], corr[:, 1], s=6, c='C3', label='langa traseu')
    ax.plot(X[:, 0], X[:, 1], 'C0', lw=2, label='robot (centru)')
    ax.plot([0, XMAX - 0.3], [0, 0], 'k--', lw=0.8, label='linia dorita')
    for x, y in X[::60]:
        ax.add_patch(plt.Rectangle((x - 0.22, y - 0.226), 0.44, 0.452, fill=False, ec='C0', lw=0.6))
    ax.set_xlim(-0.5, XMAX + 0.2); ax.set_ylim(-1.0, 1.0); ax.set_aspect('equal'); ax.grid(alpha=0.3)
    ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.legend(loc='upper right', fontsize=7)
    fig.tight_layout(); fig.savefig(base + '_harta.png', dpi=110); print('desen:', base + '_harta.png')
except ImportError:
    print('fara matplotlib')
