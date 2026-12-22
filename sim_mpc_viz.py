#!/usr/bin/env python3
"""Interactive matplotlib visualizer for Strafer v2's actual MpcQP obstacle avoidance.

Run inside your jetson-ros-env Docker container (or any Python env with numpy, scipy,
casadi, matplotlib) on the `jetson-vibe` branch:

    python3 sim_mpc_viz.py --scenario slalom
    python3 sim_mpc_viz.py --scenario box
    python3 sim_mpc_viz.py --scenario blocked
    python3 sim_mpc_viz.py --scenario ellipse

Controls:
  - Time slider: scrub through every 0.1 s MPC solve
  - Horizon k slider: inspect the exact lateral safety (red), lateral prep ramp
    (orange dashed), and radial (blue) half-spaces active at horizon step k
  - Spacebar: Play / Pause
"""

import argparse
import math
import os
import sys

import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
from matplotlib.widgets import Slider
import numpy as np

# Locate mpc_core.py from ros2_ws
REPO_ROOT = os.path.dirname(os.path.abspath(__file__))
MPC_PKG = os.path.join(REPO_ROOT, 'ros2_ws', 'src', 'mpc_controller')
if os.path.isdir(MPC_PKG):
    sys.path.insert(0, MPC_PKG)
elif os.path.isdir('/root/ros2_ws/src/mpc_controller'):
    sys.path.insert(0, '/root/ros2_ws/src/mpc_controller')

from mpc_controller.mpc_core import (  # noqa: E402
    MpcQP,
    PlacedRef,
    TimeGovernor,
    make_reference,
    path_ahead,
)

HALF_L = 0.220
HALF_W = 0.226
D_SAFE = 0.42


def make_box(cx, cy, w, h, step=0.04):
    xs = np.arange(cx - w / 2, cx + w / 2 + 1e-9, step)
    ys = np.arange(cy - h / 2, cy + h / 2 + 1e-9, step)
    return np.vstack([
        np.c_[xs, np.full_like(xs, cy - h / 2)],
        np.c_[xs, np.full_like(xs, cy + h / 2)],
        np.c_[np.full_like(ys, cx - w / 2), ys],
        np.c_[np.full_like(ys, cx + w / 2), ys],
    ])


def scenario_setup(name):
    if name == 'box':
        ref = PlacedRef(make_reference('linie', [320.0, 0.0, 0.0], 50.0, 60.0), 0, 0, 0)
        obs = make_box(1.5, 0.04, 0.30, 0.28)
    elif name == 'slalom':
        ref = PlacedRef(make_reference('linie', [340.0, 0.0, 0.0], 50.0, 60.0), 0, 0, 0)
        obs = np.vstack([make_box(1.15, 0.10, 0.28, 0.28), make_box(2.25, -0.14, 0.28, 0.28)])
    elif name == 'blocked':
        ref = PlacedRef(make_reference('linie', [300.0, 0.0, 0.0], 50.0, 60.0), 0, 0, 0)
        obs = make_box(1.6, 0.0, 0.22, 1.45)
    elif name == 'ellipse':
        ref = PlacedRef(make_reference('elipsa', [90.0, 55.0, 1.0, 0.0], 35.0, 60.0), 0, 0, 0)
        obs = make_box(0.90, 0.55, 0.26, 0.26)
    else:
        raise ValueError(f'Unknown scenario: {name}')
    return ref, obs


def classify_obs_rows(mpc, p0, v0, ref_blk, obs, ahead):
    """Calls mpc._obstacle_rows and labels each active half-space as lateral/prep/radial."""
    A, lb = mpc._obstacle_rows(p0, v0, ref_blk, obs, ahead)
    N, n_obs = mpc.N, mpc.n_obs
    free = p0[None, :2] + v0[None, :2] * mpc.kdt[:, None]
    by_k = [[] for _ in range(N)]
    idx = 0
    for k in range(N):
        for slot in range(n_obs):
            r = k * n_obs + slot
            if not np.isfinite(lb[r]):
                continue
            _, c, nrm = mpc.obs_rows[idx]
            idx += 1
            is_prep = A[r, mpc.na + N] > 0.5
            bound = float(lb[r] + nrm @ free[k])
            vr = ref_blk[k + 1, 3:5]
            sp = math.hypot(vr[0], vr[1])
            if is_prep:
                kind = 'prep'
            elif sp > 1e-3 and abs(nrm[0] * vr[0] + nrm[1] * vr[1]) / sp < 0.05:
                kind = 'lateral'
            else:
                kind = 'radial'
            by_k[k].append((nrm.copy(), bound, c.copy(), kind))
    return by_k


def run_sim(scenario_name):
    ref, obs = scenario_setup(scenario_name)
    mpc = MpcQP(N=20, dt=0.1, a_max=1.0, v_lat_max=0.30, rpm_max=170.0, n_obs=3, d_safe=D_SAFE)
    gov = TimeGovernor()
    st = np.zeros(6)
    t, tau = 0.0, 0.0
    frames = []

    while tau < ref.T + 0.8 and t < ref.T + 10.0:
        tau = gov.step(ref, t, 0.1, st[:2], mpc.blocked)
        blk = ref.block(tau, mpc.N, mpc.dt)
        ahead = path_ahead(ref, tau, mpc.N, mpc.dt)
        # Snapshot constraints before solve advances p_pred
        rows_by_k = classify_obs_rows(mpc, st[:3], st[3:], blk, obs, ahead)
        traj, _, info = mpc.solve(st, blk, obs, ahead)
        if traj is None:
            print(f'QP failed at t={t:.1f}s')
            break
        frames.append({
            't': t,
            'tau': tau,
            'st': st.copy(),
            'traj': traj.copy(),
            'ref_pt': ref.at(tau),
            'rows_by_k': rows_by_k,
            'blocked': info['blocked'],
            'slack': info['slack'],
        })
        st = traj[1].copy()
        t += 0.1
    return ref, obs, frames


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scenario', default='box', choices=['box', 'slalom', 'blocked', 'ellipse'])
    args = parser.parse_args()

    ref, obs, frames = run_sim(args.scenario)
    ts = np.linspace(0, ref.T, 200)
    ref_xy = np.array([ref.at(ti)[:2] for ti in ts])

    fig, ax = plt.subplots(figsize=(10, 6))
    plt.subplots_adjust(bottom=0.22)

    ax_t = plt.axes([0.15, 0.10, 0.70, 0.03])
    ax_k = plt.axes([0.15, 0.04, 0.70, 0.03])
    s_t = Slider(ax_t, 'Step (t)', 0, len(frames) - 1, valinit=0, valstep=1)
    s_k = Slider(ax_k, 'Horizon k', 0, 19, valinit=4, valstep=1)

    state = {'playing': False}

    def draw(_=None):
        fi = int(s_t.val)
        ki = int(s_k.val)
        fr = frames[fi]
        ax.clear()
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.25)

        # Reference & obstacles
        ax.plot(ref_xy[:, 0], ref_xy[:, 1], '--', color='gray', lw=1.2, label='Reference')
        ax.scatter(obs[:, 0], obs[:, 1], s=14, color='#334155', label='LiDAR obs pts')

        # Executed path
        hist = np.array([f['st'][:2] for f in frames[:fi + 1]])
        ax.plot(hist[:, 0], hist[:, 1], 'k-', lw=2.0, label='Executed path')

        # Predicted horizon (1s sent to ESP32 + 2nd second)
        tr = fr['traj']
        ax.plot(tr[:11, 0], tr[:11, 1], '-', color='#10b981', lw=3.0, label='Sent plan (1 s)')
        ax.plot(tr[10:, 0], tr[10:, 1], '-', color='#10b981', lw=1.5, alpha=0.45, label='Horizon (1-2 s)')

        # Robot footprint & d_safe circle
        x, y = fr['st'][0], fr['st'][1]
        ax.add_patch(Rectangle((x - HALF_L, y - HALF_W), 2 * HALF_L, 2 * HALF_W,
                               fc='#10b98133', ec='#10b981', lw=2))
        ax.add_patch(Circle((x, y), D_SAFE, fill=False, ec='gray', ls=':', lw=1.2))

        # Inspected horizon point k + half-spaces
        pk = tr[ki + 1, :2]
        ax.plot(pk[0], pk[1], 'o', color='#10b981', ms=6)
        ax.add_patch(Circle(pk, D_SAFE, fill=False, ec='#10b981', ls='--', lw=1, alpha=0.5))

        colors = {'lateral': '#ef4444', 'prep': '#f59e0b', 'radial': '#0ea5e9'}
        styles = {'lateral': '-', 'prep': '--', 'radial': '-'}
        for nrm, bound, c, kind in fr['rows_by_k'][ki]:
            p0 = c + (bound - float(nrm @ c)) * nrm
            tang = np.array([-nrm[1], nrm[0]])
            p1, p2 = p0 - 2.5 * tang, p0 + 2.5 * tang
            ax.plot([p1[0], p2[0]], [p1[1], p2[1]], styles[kind], color=colors[kind], lw=2.0)
            ax.annotate('', xy=p0 + 0.25 * nrm, xytext=p0,
                        arrowprops=dict(arrowstyle='->', color=colors[kind], lw=2))

        ax.set_title(
            f"Scenario: {args.scenario} | t={fr['t']:.1f}s, tau={fr['tau']:.1f}s | "
            f"k={ki} ({len(fr['rows_by_k'][ki])} planes) | blocked={fr['blocked']} | slack={fr['slack']:.3f}m"
        )
        margin = 0.7
        all_x = np.r_[ref_xy[:, 0], obs[:, 0]]
        all_y = np.r_[ref_xy[:, 1], obs[:, 1]]
        ax.set_xlim(all_x.min() - margin, all_x.max() + margin)
        ax.set_ylim(all_y.min() - margin, all_y.max() + margin)
        ax.legend(loc='upper right', fontsize=8)
        fig.canvas.draw_idle()

    s_t.on_changed(draw)
    s_k.on_changed(draw)

    timer = fig.canvas.new_timer(interval=100)

    def tick():
        if state['playing']:
            nxt = int(s_t.val) + 1
            if nxt >= len(frames):
                state['playing'] = False
            else:
                s_t.set_val(nxt)

    timer.add_callback(tick)
    timer.start()

    def on_key(ev):
        if ev.key == ' ':
            state['playing'] = not state['playing']

    fig.canvas.mpl_connect('key_press_event', on_key)
    draw()
    plt.show()


if __name__ == '__main__':
    main()
