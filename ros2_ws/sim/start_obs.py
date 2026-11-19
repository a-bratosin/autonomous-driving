import sys, numpy as np
d = np.load(sys.argv[1], allow_pickle=True)
t0 = d['t'][0]
print('scanari', len(d['t']), 'pose[0]', d['pose'][0])
for ts, pose, pts in list(zip(d['t'], d['pose'], d['pts']))[:40:2]:
    if pose is None or len(pts) == 0:
        print('t %.1f fara pozitie / puncte' % (ts - t0)); continue
    pose = np.asarray(pose, float)
    rel = pts - pose[:2]; dist = np.hypot(rel[:, 0], rel[:, 1])
    near = pts[(dist < 1.2) & (np.abs(pts[:, 1]) < 0.8) & (pts[:, 0] > -0.5)]
    sel = near[np.argsort(np.hypot(near[:, 0] - pose[0], near[:, 1] - pose[1]))][:4]
    print('t %4.1f s robot (%.2f, %.2f) | puncte <1.2 m, |y|<0.8: %d | cele mai apropiate: %s' % (ts - t0, pose[0], pose[1], len(near),
          ' '.join('(%.2f,%.2f)' % tuple(p) for p in sel)))
