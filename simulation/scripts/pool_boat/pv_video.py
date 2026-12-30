#!/usr/bin/env python3
"""Відео прогону катера з логу: вигляд згори + мотори + відстань до дому.

    python3 scripts/pool_boat/pv_video.py results/pool_boat/log_rth.csv [--speed 10] [--fps 20] [--out файл.mp4|.gif]

Синій - де катер насправді, помаранчевий пунктир - де він себе вважає (EKF: гіро + компас + GPS), сірі точки - GPS.
mp4 потребує ffmpeg (системний або з пакета imageio-ffmpeg), інакше пише gif.
"""
import argparse
import os
import shutil
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib import animation  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pv_model import M, T_MAX  # noqa: E402

INK, GREY, BLUE, ORANGE, GREEN, RED = '#222222', '#9a9a9a', '#2a78d6', '#eb6834', '#2e9d5b', '#c23b3b'
PHASE = {0: 'очікування: EKF сходиться', 1: 'маршрут «туди»', 2: 'ПОВЕРНЕННЯ ДОДОМУ', 3: 'вдома, мотори стоп'}
PHASE_COL = {0: GREY, 1: BLUE, 2: RED, 3: GREEN}


def load(path):
    d = np.genfromtxt(path, delimiter=',', names=True)
    return {k: d[k] for k in d.dtype.names}


def boat_shape(x, y, psi, size):
    pts = np.array([[1.0, 0.0], [-0.7, 0.6], [-0.4, 0.0], [-0.7, -0.6]]) * size
    c, s = np.cos(psi), np.sin(psi)
    return np.c_[x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('log')
    ap.add_argument('--speed', type=float, default=10.0, help='прискорення відносно реального часу')
    ap.add_argument('--fps', type=int, default=20)
    ap.add_argument('--out', default=None)
    ap.add_argument('--retrace', action='store_true', help='підпис: повернення тим самим шляхом')
    a = ap.parse_args()
    d = load(a.log)
    if a.retrace:
        PHASE[2] = 'ДОДОМУ ТИМ САМИМ ШЛЯХОМ'
    t = d['t'] - d['t'][0]
    ph = np.nan_to_num(d['phase'], nan=0).astype(int)
    k0 = int(np.argmax(ph >= 1)) if (ph >= 1).any() else 0
    home = (d['gt_x'][k0], d['gt_y'][k0])
    dist = np.hypot(d['gt_x'] - home[0], d['gt_y'] - home[1])
    k_rth = int(np.argmax(ph == 2)) if (ph == 2).any() else None
    k_end = int(np.argmax(ph == 3)) if (ph == 3).any() else len(t) - 1
    last = min(len(t) - 1, int(np.searchsorted(t, t[k_end] + 8)))
    gps_k = np.where(~np.isnan(d['gps_x']))[0]
    # швидкість по землі
    vg = np.hypot(np.gradient(d['gt_x'], t), np.gradient(d['gt_y'], t))
    n = max(1, int(round(1.0 / np.median(np.diff(t)))))  # згладжування ~1 с
    vg = np.convolve(vg, np.ones(n) / n, mode='same')

    fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
    gs = fig.add_gridspec(3, 2, width_ratios=[1.55, 1], height_ratios=[1.0, 1.0, 1.0],
                          left=0.05, right=0.97, top=0.9, bottom=0.08, wspace=0.18, hspace=0.45)
    ax = fig.add_subplot(gs[:, 0])
    axm = fig.add_subplot(gs[0, 1])
    axd = fig.add_subplot(gs[1, 1])
    axv = fig.add_subplot(gs[2, 1])
    fig.suptitle('Басейновий катер: плаває по IMU + GPS і сам повертається додому (симуляція Gazebo)', fontsize=14, color=INK)
    fig.text(0.05, 0.925, f'маса {M:.2f} кг · тяга {T_MAX:.1f} Н/мотор при повному газі · правий мотор x0.85 · '
             f'течія 0.1 м/с · шум GPS σ 2.1 м, компас ±4°+10° від моторів',
             fontsize=9.5, color=GREY)

    xs = np.r_[d['gt_x'][:last], d['gps_x'][gps_k[gps_k < last]]]
    ys = np.r_[d['gt_y'][:last], d['gps_y'][gps_k[gps_k < last]]]
    pad = 6
    ax.set_xlim(np.nanmin(xs) - pad, np.nanmax(xs) + pad)
    ax.set_ylim(np.nanmin(ys) - pad, np.nanmax(ys) + pad)
    ax.set_aspect('equal')
    ax.grid(alpha=0.25)
    ax.set_xlabel('схід, м')
    ax.set_ylabel('північ, м')
    size = 0.035 * (ax.get_xlim()[1] - ax.get_xlim()[0])
    ax.plot(*home, marker='*', ms=20, color=GREEN, mec='white', zorder=5)
    ax.annotate('ДІМ (старт)', home, xytext=(8, 8), textcoords='offset points', color=GREEN, fontweight='bold')
    ax.add_patch(plt.Circle(home, 3.0, fill=False, ls=':', color=GREEN, alpha=0.7))
    gps_sc = ax.scatter([], [], s=10, color=GREY, alpha=0.6, label='GPS (1 Гц, з шумом)')
    l_out, = ax.plot([], [], color=BLUE, lw=2.2, label='справжній шлях')
    l_back, = ax.plot([], [], color=RED, lw=2.2, label='справжній шлях: повернення')
    l_kf, = ax.plot([], [], color=ORANGE, lw=1.3, ls='--', label='де катер себе вважає (EKF)')
    boat = Polygon(boat_shape(0, 0, 0, size), closed=True, color=INK, zorder=6)
    ax.add_patch(boat)
    cur = (ax.get_xlim()[0] + 4, ax.get_ylim()[0] + 4)
    ax.annotate('', xy=(cur[0] + 4 * np.cos(np.radians(120)), cur[1] + 4 * np.sin(np.radians(120))), xytext=cur,
                arrowprops=dict(arrowstyle='->', color='#5aa6c9', lw=2))
    ax.text(cur[0] + 0.5, cur[1] - 2, 'течія', color='#5aa6c9', fontsize=9)
    ax.legend(loc='lower right', fontsize=9, framealpha=0.9)
    txt = ax.text(0.02, 0.98, '', transform=ax.transAxes, va='top', fontsize=12, fontweight='bold',
                  bbox=dict(boxstyle='round', fc='white', ec=GREY, alpha=0.92))

    # мотори
    axm.set_title('газ моторів (ESC)', fontsize=11, loc='left')
    bars = axm.barh([1, 0], [0, 0], color=[BLUE, ORANGE], height=0.6)
    axm.set_yticks([1, 0], ['лівий', 'правий'])
    axm.set_xlim(0, 1)
    axm.set_xlabel('газ 0..1 (1 = 1500 мкс)')
    axm.grid(axis='x', alpha=0.25)
    mtxt = [axm.text(0.98, y, '', ha='right', va='center', fontsize=10) for y in (1, 0)]

    # відстань до дому
    axd.set_title('відстань до дому, м', fontsize=11, loc='left')
    axd.set_xlim(0, t[last])
    axd.set_ylim(0, np.nanmax(dist[:last]) * 1.1)
    axd.grid(alpha=0.25)
    if k_rth is not None:
        for axx in (axd, axv):
            axx.axvline(t[k_rth], color=RED, lw=1, ls=':')
        axd.text(t[k_rth], axd.get_ylim()[1] * 0.92, ' команда «додому»', color=RED, fontsize=9)
    l_dist, = axd.plot([], [], color=INK, lw=1.8)

    axv.set_title('швидкість, м/с', fontsize=11, loc='left')
    axv.set_xlim(0, t[last])
    axv.set_ylim(0, max(1.0, np.nanmax(vg[:last]) * 1.15))
    axv.set_xlabel('час, с')
    axv.grid(alpha=0.25)
    l_v, = axv.plot([], [], color=BLUE, lw=1.5)

    dt_frame = a.speed / a.fps
    frames = np.searchsorted(t, np.arange(0, t[last], dt_frame))
    frames = np.r_[frames, [last] * a.fps * 2]  # пауза в кінці

    def draw(k):
        k = max(int(k), 1)
        split = k_rth if (k_rth is not None and k > k_rth) else k
        l_out.set_data(d['gt_x'][:split + 1], d['gt_y'][:split + 1])
        l_back.set_data(d['gt_x'][split:k + 1] if split < k else [], d['gt_y'][split:k + 1] if split < k else [])
        l_kf.set_data(d['kf_x'][:k + 1], d['kf_y'][:k + 1])
        g = gps_k[gps_k <= k]
        gps_sc.set_offsets(np.c_[d['gps_x'][g], d['gps_y'][g]] if g.size else np.empty((0, 2)))
        boat.set_xy(boat_shape(d['gt_x'][k], d['gt_y'][k], d['gt_psi'][k], size))
        p = ph[k]
        txt.set_text(f't = {t[k]:5.0f} с   ({a.speed:.0f}x)\n{PHASE.get(p, p)}\nдо дому {dist[k]:5.1f} м')
        txt.set_color(PHASE_COL.get(p, INK))
        for i, key in enumerate(('thr_l', 'thr_r')):
            v = np.nan_to_num(d[key][k])
            bars[i].set_width(v)
            th = np.nan_to_num(d['thrust_' + key[-1]][k])
            mtxt[i].set_text(f'{v:.2f}  ({th:.2f} Н)')
        l_dist.set_data(t[:k + 1], dist[:k + 1])
        l_v.set_data(t[:k + 1], vg[:k + 1])
        return []

    out = a.out or os.path.splitext(a.log)[0].replace('log_', 'video_') + '.mp4'
    ff = shutil.which('ffmpeg')
    if not ff:
        try:
            import imageio_ffmpeg
            ff = imageio_ffmpeg.get_ffmpeg_exe()
        except ImportError:
            ff = None
    if out.endswith('.mp4') and ff:
        plt.rcParams['animation.ffmpeg_path'] = ff
        writer = animation.FFMpegWriter(fps=a.fps, bitrate=3000, codec='libx264',
                                        extra_args=['-pix_fmt', 'yuv420p'])
    else:
        out = os.path.splitext(out)[0] + '.gif'
        writer = animation.PillowWriter(fps=a.fps)
    anim = animation.FuncAnimation(fig, draw, frames=frames, blit=False)
    anim.save(out, writer=writer)
    print(f'{out}: {len(frames)} кадрів, {len(frames) / a.fps:.0f} с; дім {dist[last]:.1f} м від старту в кінці')


if __name__ == '__main__':
    main()
