import sys, csv, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
name = sys.argv[1]
S = np.load('trasee/suzuka_spline.npy')
t = [a for a in csv.DictReader(open('loguri/%s_tele.csv' % name))]
X = np.array([[float(a['x']), float(a['y'])] for a in t])
fig, axs = plt.subplots(1, 2, figsize=(14, 5.2), gridspec_kw={'width_ratios': [3, 1.2]})
ax = axs[0]
ax.plot(S[:, 0], S[:, 1], color='0.75', lw=6, label='traseul dorit (Suzuka 1:433)')
ax.plot(X[:, 0], X[:, 1], 'C3', lw=1.2, label='robotul (Pinpoint)')
ax.set_aspect('equal'); ax.grid(alpha=0.3); ax.legend(loc='lower left', fontsize=9)
ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)'); ax.set_title('%s: tur complet' % name)
ax = axs[1]
ax.plot(S[:, 0], S[:, 1], color='0.75', lw=10); ax.plot(X[:, 0], X[:, 1], 'C3', lw=1.5)
ax.set_xlim(-1.45, -0.95); ax.set_ylim(-0.62, -0.25); ax.set_aspect('equal'); ax.grid(alpha=0.3)
ax.set_title('detaliu: sicana (abaterea maxima, 0.85 cm)')
fig.tight_layout(); fig.savefig('loguri/%s_harta.png' % name, dpi=85)
