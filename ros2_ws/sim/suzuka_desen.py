import sys, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
S = np.load('trasee/suzuka_spline.npy'); Q = np.load('trasee/suzuka_puncte.npy')
x, y, k = S[:, 0], S[:, 1], S[:, 2]
fig, ax = plt.subplots(figsize=(10, 6.2))
R = 1 / np.maximum(np.abs(k), 1e-6)
sc = ax.scatter(x, y, c=np.clip(R, 0, 0.6), s=3, cmap='viridis_r')
cb = fig.colorbar(sc, ax=ax, fraction=0.03); cb.set_label('raza de curbura (m), plafonata la 0.6')
ax.plot(Q[:, 0], Q[:, 1], 'k.', ms=2, alpha=0.4, label='punctele originale (scalate)')
ax.add_patch(plt.Rectangle((-0.22, -0.226), 0.44, 0.452, fill=False, ec='C3', lw=1.5, label='robotul la start (44 x 45 cm)'))
ax.annotate('START, spre +x', (0, 0), (0.3, 0.35), arrowprops=dict(arrowstyle='->'))
x0, y0 = x.min() - 0.25, y.min() - 0.25
ax.add_patch(plt.Rectangle((x0, y0), 5.0, 3.0, fill=False, ec='0.5', ls='--', label='spatiul de 5 x 3 m'))
ax.set_aspect('equal'); ax.grid(alpha=0.3); ax.legend(loc='lower left', fontsize=8)
ax.set_xlabel('x (m), fata de start'); ax.set_ylabel('y (m)')
ax.set_title('Suzuka la scara 1:433: tur %.2f m' % np.hypot(np.diff(x), np.diff(y)).sum())
fig.tight_layout(); fig.savefig('trasee/suzuka_scalat.png', dpi=90)
