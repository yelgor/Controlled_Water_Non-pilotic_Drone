#!/usr/bin/env python3
"""Графіки й метрики катера: results/pool_boat/log_<tag>.csv -> results/pool_boat/plot_<tag>.png

    python3 scripts/pool_boat/pv_plot.py                                  # найсвіжіший лог
    python3 scripts/pool_boat/pv_plot.py results/pool_boat/log_rth.csv      # конкретний
"""
import glob
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pv_model import THR_EXP, T_MAX  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
INK, GREY, BLUE, ORANGE, GREEN, RED = '#222222', '#9a9a9a', '#2a78d6', '#eb6834', '#2e9d5b', '#c23b3b'
STEP_PSI = np.radians(30)
STEP_U = 0.15
WINDOW = 12.0
DONE, TURN, REPLAY = 3, 5, 6


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def rms(a):
    a = np.asarray(a, float)
    a = a[~np.isnan(a)]
    return float(np.sqrt(np.mean(a ** 2))) if a.size else float('nan')


def step_responses(t, ref, meas, threshold, angle=False):
    diff = wrap if angle else (lambda a: a)
    jumps = np.where(np.abs(diff(np.diff(ref))) > threshold)[0] + 1
    out = []
    for n, k in enumerate(jumps):
        size = diff(ref[k] - ref[k - 1])
        if angle and abs(size) > np.radians(150):
            continue
        end = jumps[n + 1] if n + 1 < len(jumps) else len(t)
        end = min(end, np.searchsorted(t, t[k] + WINDOW))
        if t[end - 1] - t[k] < 4.0:
            continue
        tt = t[k:end] - t[k]
        y = 1 - diff(ref[k:end] - meas[k:end]) / size
        over = max(0.0, float(np.nanmax(y)) - 1) * 100
        outside = np.where(np.abs(1 - y) > 0.05)[0]
        settle = np.nan if outside.size and outside[-1] == len(y) - 1 else (tt[outside[-1]] if outside.size else 0.0)
        out.append((tt, y, over, settle))
    return out


def latest_log():
    logs = glob.glob(os.path.join(ROOT, 'results', 'pool_boat', 'log_*.csv'))
    if not logs:
        sys.exit('немає results/pool_boat/log_*.csv - спочатку запусти симуляцію')
    return max(logs, key=os.path.getmtime)


def spans(mask):
    e = np.diff(mask.astype(int), prepend=0, append=0)
    return list(zip(np.where(e == 1)[0], np.where(e == -1)[0] - 1))


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else latest_log()
    tag = os.path.basename(path)[4:-4] if os.path.basename(path).startswith('log_') else 'run'
    d = np.genfromtxt(path, delimiter=',', names=True)
    d = d[~np.isnan(d['kf_x'])]
    back = np.where(np.diff(d['t']) < 0)[0]
    if back.size:
        print('У лозі був Reset світу - малюю лише до нього')
        d = d[:back[0] + 1]
    t = d['t'] - d['t'][0]
    auto = np.any(~np.isnan(d['u_ref']))

    e_kf = np.hypot(d['kf_x'] - d['gt_x'], d['kf_y'] - d['gt_y'])
    g = ~np.isnan(d['gps_x'])
    e_gps = np.hypot(d['gps_x'][g] - d['gt_x'][g], d['gps_y'][g] - d['gt_y'][g])
    e_psi = np.degrees(wrap(d['kf_psi'] - d['gt_psi']))
    nis_ok = ~np.isnan(d['gps_nis'])
    nis = d['gps_nis'][nis_ok]
    gps_down = d['gps_ok'] < 0.5

    ex, ey = d['seg_bx'] - d['seg_ax'], d['seg_by'] - d['seg_ay']
    with np.errstate(invalid='ignore', divide='ignore'):
        xte = (-(d['gt_x'] - d['seg_ax']) * ey + (d['gt_y'] - d['seg_ay']) * ex) / np.hypot(ex, ey)
    e_track = np.degrees(wrap(d['psi_ref'] - d['gt_psi']))
    psi_steps = step_responses(t, d['psi_ref'], d['gt_psi'], STEP_PSI, angle=True) if auto else []
    u_steps = step_responses(t, d['u_ref'], d['gt_u'], STEP_U) if auto else []
    done = np.where(d['phase'] == DONE)[0]
    # "дім" - справжнє положення в момент, коли регулятор його запам'ятав (кінець очікування)
    start = np.where(d['phase'] > 0)[0]
    i_home = start[0] if start.size else 0
    hx, hy = d['gt_x'][i_home], d['gt_y'][i_home]
    home_err = float(np.hypot(d['gt_x'][done[0]] - hx, d['gt_y'][done[0]] - hy)) if done.size else np.nan
    home_err_kf = float(np.hypot(d['kf_x'][done[0]] - d['kf_x'][i_home], d['kf_y'][done[0]] - d['kf_y'][i_home])) \
        if done.size else np.nan

    # розвороти на 180: по гіро (turned) і справжній кут
    turns = []
    for a, b in spans(d['phase'] == TURN):
        if b >= len(t) - 1:
            continue                     # лог обірвався посеред розвороту
        turns.append((np.nanmax(d['turned'][a:b + 1]), np.degrees(wrap(d['gt_psi'][a] - d['gt_psi'][b])) % 360,
                      t[b] - t[a]))

    fig = plt.figure(figsize=(26, 13))
    gs = fig.add_gridspec(3, 5)
    ax_traj = fig.add_subplot(gs[0:2, 0])
    ax = {k: fig.add_subplot(gs[r, c]) for k, (r, c) in {
        'pos': (0, 1), 'psi_err': (0, 2), 'bias': (0, 3), 'drift': (0, 4),
        'u': (1, 1), 'psi': (1, 2), 'pid': (1, 3), 'motors': (1, 4),
        'xte': (2, 0), 'steps': (2, 1), 'nis': (2, 2), 'text': (2, 3), 'text2': (2, 4)}.items()}

    a = ax_traj
    if auto:
        segs = np.unique(np.column_stack([d['seg_ax'], d['seg_ay'], d['seg_bx'], d['seg_by']]), axis=0)
        segs = segs[~np.isnan(segs).any(axis=1)]
        for i, (x1, y1, x2, y2) in enumerate(segs):
            a.plot([x1, x2], [y1, y2], '--', color=INK, lw=1, alpha=0.5, label='маршрут' if i == 0 else None)
    a.plot(d['gps_x'][g], d['gps_y'][g], '.', ms=2, color=GREY, label='GPS (шум)')
    a.plot(d['gt_x'], d['gt_y'], color=INK, lw=2, label='truth')
    a.plot(d['kf_x'], d['kf_y'], color=BLUE, lw=1, label='EKF')
    rp = d['phase'] == REPLAY
    if rp.any():
        a.plot(np.where(rp, d['gt_x'], np.nan), np.where(rp, d['gt_y'], np.nan), color=ORANGE, lw=2,
               label='повтор запису (прошивка)')
    a.plot(hx, hy, 'o', color=INK, ms=9, label='старт ("дім")')
    if done.size:
        a.plot(d['gt_x'][done[0]], d['gt_y'][done[0]], 'X', color=RED, ms=11, label=f'зупинка: {home_err:.1f} м від дому')
    cx, cy = np.nanmedian(d['true_cx']), np.nanmedian(d['true_cy'])
    if np.hypot(cx, cy) > 1e-3:
        span = max(np.ptp(d['gt_x']), np.ptp(d['gt_y']), 5)
        k = 0.15 * span / np.hypot(cx, cy)
        a.annotate('', xy=(hx + k * cx, hy + k * cy), xytext=(hx, hy),
                   arrowprops=dict(arrowstyle='->', color=GREEN, lw=2))
        a.plot([], [], color=GREEN, lw=2, label=f'течія {np.hypot(cx, cy):.2f} м/с')
    a.set(title=f'Басейновий катер: траєкторія ({tag})', xlabel='x (схід), м', ylabel='y (північ), м')
    a.set_aspect('equal', adjustable='datalim')
    a.legend(loc='best', fontsize=8)

    a = ax['pos']
    a.plot(t[g], e_gps, '.', ms=2, color=GREY, label=f'GPS, RMS {rms(e_gps):.2f} м')
    a.plot(t, e_kf, color=BLUE, label=f'EKF, RMS {rms(e_kf):.2f} м')
    a.plot(t, 2 * np.hypot(d['kf_sx'], d['kf_sy']), '--', color=BLUE, lw=0.8, label='EKF 2σ (власна оцінка)')
    a.set(title='EKF: похибка положення', xlabel='t, с', ylabel='м')
    a.legend(fontsize=8)

    a = ax['psi_err']
    s2 = 2 * np.degrees(d['kf_spsi'])
    a.fill_between(t, -s2, s2, color=BLUE, alpha=0.15, lw=0, label='±2σ')
    a.plot(t, np.degrees(d['true_mag_err']), color=ORANGE, lw=1, label='похибка компаса без шуму (калібр. + мотори)')
    a.plot(t, e_psi, color=BLUE, lw=1, label=f'EKF - truth, RMS {rms(e_psi):.1f}°')
    rej = d['compass_rej'] > 0.5
    if rej.any():
        a.plot(t[rej], e_psi[rej], '.', ms=2, color=RED, label=f'компас відкинуто ({rej.mean() * 100:.0f}% часу)')
    a.set(title='EKF: похибка курсу', xlabel='t, с', ylabel='град')
    a.legend(fontsize=8)

    a = ax['bias']
    a.plot(t, np.degrees(d['true_bias']), '--', color=INK, lw=1, label='справжній зсув гіро (повзе)')
    a.plot(t, np.degrees(d['kf_bias']), color=BLUE, lw=1, label='оцінка EKF')
    a.set(title='EKF: зсув гіроскопа', xlabel='t, с', ylabel='°/с')
    a.legend(fontsize=8)

    a = ax['drift']
    a.plot(t, d['true_cx'], '--', color=INK, lw=1, label='течія x (справжня)')
    a.plot(t, d['true_cy'], ':', color=INK, lw=1, label='течія y (справжня)')
    a.plot(t, d['kf_cx'], color=BLUE, lw=1, label='дрейф x (EKF)')
    a.plot(t, d['kf_cy'], color=ORANGE, lw=1, label='дрейф y (EKF)')
    a.set(title='EKF: дрейф (течія + вітер + ковзання)', xlabel='t, с', ylabel='м/с')
    a.legend(fontsize=8)

    a = ax['u']
    if auto:
        a.plot(t, d['u_ref'], '--', color=INK, lw=1, label='u_ref')
    a.plot(t, d['gt_u'], color=INK, lw=1.5, label='u над дном (truth)')
    a.plot(t, d['kf_u'], color=BLUE, lw=0.8, label='u відносно води (EKF)')
    a.set(title='Швидкість', xlabel='t, с', ylabel='м/с')
    a.legend(fontsize=8)

    a = ax['psi']
    pg = np.unwrap(d['gt_psi'])
    if auto:
        a.plot(t, np.degrees(pg + wrap(d['psi_ref'] - pg)), '--', color=INK, lw=1, label='ψ_ref')
    a.plot(t, np.degrees(pg), color=INK, lw=1.5, label=f'ψ truth (помилка RMS {rms(e_track):.1f}°)')
    a.plot(t, np.degrees(pg + wrap(d['kf_psi'] - pg)), color=BLUE, lw=0.8, label='ψ EKF (по ньому кермує)')
    a.set(title='PID курсу', xlabel='t, с', ylabel='град')
    a.legend(fontsize=8)

    a = ax['pid']
    a.plot(t, d['pid_p'], color=BLUE, lw=0.8, label='P')
    a.plot(t, d['pid_i'], color=RED, lw=1.5, label='I (авто-трим моторів)')
    a.plot(t, d['pid_d'], color=GREEN, lw=0.8, label='D (гіро)')
    a.plot(t, d['steer'], color=INK, lw=0.8, alpha=0.6, label='кермо')
    a.axhline(0, color=INK, lw=0.5)
    a.set(title='Складові PID курсу (як у логу прошивки)', xlabel='t, с', ylabel='частка повного керма',
          ylim=(-1.1, 1.1))
    a.legend(fontsize=8, ncol=2)

    a = ax['motors']
    a.plot(t, d['cmd_l'], color=BLUE, lw=1, label='лівий (ESC)')
    a.plot(t, d['cmd_r'], color=ORANGE, lw=1, label='правий (ESC)')
    a.plot(t, d['thr'], ':', color=INK, lw=1, label='газ до змішувача')
    a2 = a.twinx()
    a2.plot(t, d['thrust_l'] - d['thrust_r'], color=GREY, lw=0.6, label='T_L - T_R, Н (справжня)')
    a2.set_ylabel('Н')
    h1, l1 = a.get_legend_handles_labels()
    h2, l2 = a2.get_legend_handles_labels()
    a.legend(h1 + h2, l1 + l2, fontsize=8, loc='upper right')
    a.set(title='Мотори', xlabel='t, с', ylabel='газ 0..1', ylim=(-0.05, 1.05))

    a = ax['xte']
    if auto and np.any(~np.isnan(xte)):
        a.plot(t, xte, color=INK, lw=1, label=f'RMS {rms(xte):.2f} м, макс {np.nanmax(np.abs(xte)):.2f} м')
        a.axhline(0, color=INK, lw=0.5)
        a.legend(fontsize=8)
    else:
        a.text(0.5, 0.5, 'маршруту немає', ha='center', transform=a.transAxes, color=GREY)
    a.set(title='Бокове відхилення від маршруту (truth)', xlabel='t, с', ylabel='м, >0 - зліва')

    a = ax['steps']
    a.axhspan(0.95, 1.05, color=INK, alpha=0.08, lw=0)
    a.axhline(1, color=INK, lw=0.8)
    for i, (tt, y, *_) in enumerate(psi_steps):
        a.plot(tt, y, color=BLUE, lw=1, alpha=0.7, label='курс' if i == 0 else None)
    for i, (tt, y, *_) in enumerate(u_steps):
        a.plot(tt, y, color=ORANGE, lw=1, alpha=0.7, label='швидкість' if i == 0 else None)
    a.set(title='Перехідні процеси (1 = досягнуто)', xlabel='t від стрибка, с', ylim=(-0.3, 1.6))
    if psi_steps or u_steps:
        a.legend(fontsize=8)

    a = ax['nis']
    a.plot(t[nis_ok], nis, '.', ms=2, color=GREY, label='NIS кожного GPS')
    if nis.size > 25:
        a.plot(t[nis_ok], np.convolve(nis, np.ones(25) / 25, mode='same'), color=BLUE, lw=1.5,
               label=f'ковзне середнє (усього {nis.mean():.2f})')
    a.axhline(2, color=INK, lw=1, label='норма 2')
    a.axhline(5.99, color=INK, ls=':', lw=1, label='межа 95%')
    a.set(title='EKF: NIS GPS (видно і без truth)', xlabel='t, с', ylim=(0, 12))
    a.legend(fontsize=8)

    for name, a in ax.items():
        if name.startswith('text') or name == 'steps':
            continue
        for i0, i1 in spans(gps_down):
            a.axvspan(t[i0], t[i1], color=ORANGE, alpha=0.12, lw=0)
        for i0, i1 in spans(d['phase'] == TURN):
            a.axvspan(t[i0], t[i1], color=GREEN, alpha=0.10, lw=0)
    for a in [ax_traj, *ax.values()]:
        a.grid(alpha=0.3)

    po = np.nanmean([s[2] for s in psi_steps]) if psi_steps else np.nan
    ps = np.nanmean([s[3] for s in psi_steps]) if psi_steps else np.nan
    imb = np.nanmedian(d['thrust_r'] / np.where(d['thr_r'] > 0.05, T_MAX * d['thr_r'] ** THR_EXP, np.nan))
    lines = [f'Прогін: {tag}, {t[-1]:.0f} с', '',
             'ФІЛЬТР КАЛМАНА',
             f'  положення RMS: GPS {rms(e_gps):.2f} м -> EKF {rms(e_kf):.2f} м',
             f'  курс RMS {rms(e_psi):.1f}° (компас бреше в середньому {np.degrees(np.nanmean(d["true_mag_err"])):.1f}°)',
             f'  швидкість RMS {rms(d["kf_u"] - d["gt_u"]):.2f} м/с (EKF - відн. води)',
             f'  NIS середнє {nis.mean():.2f} (норма 2), >5.99: {np.mean(nis > 5.99) * 100:.0f}%',
             f'  зсув гіро: кінець {np.degrees(d["kf_bias"][-1]):.2f} °/с (справжній {np.degrees(d["true_bias"][-1]):.2f})',
             f'  дрейф EKF: ({np.nanmedian(d["kf_cx"][len(t)//2:]):+.2f}, {np.nanmedian(d["kf_cy"][len(t)//2:]):+.2f}) м/с,',
             f'    течія ({cx:+.2f}, {cy:+.2f}) м/с']
    if gps_down.any():
        lines.append(f'  GPS не було {gps_down.mean() * t[-1]:.0f} с (помаранчеве)')
    lines2 = ['РЕГУЛЯТОРИ (PID курсу як у прошивці)']
    if auto:
        lines2 += [f'  курс RMS {rms(e_track):.1f}°, швидкість RMS {rms(d["u_ref"] - d["gt_u"]):.2f} м/с',
                   f'  бокове відхилення RMS {rms(xte):.2f} м' if np.any(~np.isnan(xte)) else '',
                   f'  курс, {len(psi_steps)} стрибків: перерегулювання {po:.0f}%, встановлення {ps:.1f} с']
    lines2 += [f'  I наприкінці {d["pid_i"][-1]:+.2f} (вивчена різниця моторів;',
               f'    правий мотор x{imb:.2f})']
    if turns:
        lines2 += ['', 'РОЗВОРОТИ 180° (по гіро / справжній / час)']
        lines2 += [f'  {a:.0f}° / {b:.0f}° / {c:.1f} с' for a, b, c in turns]
    if done.size:
        lines2 += ['', 'ПОВЕРНЕННЯ ДОДОМУ',
                   f'  справжня відстань до старту: {home_err:.1f} м',
                   f'  EKF думав: {home_err_kf:.1f} м']
    for key, ls in (('text', lines), ('text2', lines2)):
        ax[key].axis('off')
        ax[key].text(0, 1, '\n'.join(ls), va='top', family='monospace', fontsize=9.5, transform=ax[key].transAxes)

    fig.tight_layout()
    out = os.path.join(os.path.dirname(path), f'plot_{tag}.png')
    fig.savefig(out, dpi=90)
    print(out)
    print('\n'.join(x for x in lines + [''] + lines2 if x))


if __name__ == '__main__':
    main()
