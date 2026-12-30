#!/usr/bin/env python3
"""Зведена таблиця всіх прогонів катера: results/pool_boat/log_*.csv -> консоль + results/pool_boat/summary.csv

    python3 scripts/pool_boat/pv_summary.py
"""
import csv
import glob
import os

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DONE, TURN = 3, 5


def rms(a):
    a = np.asarray(a, float)
    a = a[~np.isnan(a)]
    return float(np.sqrt(np.mean(a ** 2))) if a.size else float('nan')


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def metrics(path):
    d = np.genfromtxt(path, delimiter=',', names=True)
    d = d[~np.isnan(d['kf_x'])]
    t = d['t'] - d['t'][0]
    g = ~np.isnan(d['gps_x'])
    start = np.where(d['phase'] > 0)[0]
    i0 = start[0] if start.size else 0
    done = np.where(d['phase'] == DONE)[0]
    home = kf_home = np.nan
    if done.size:
        k = done[0]
        home = np.hypot(d['gt_x'][k] - d['gt_x'][i0], d['gt_y'][k] - d['gt_y'][i0])
        kf_home = np.hypot(d['kf_x'][k] - d['kf_x'][i0], d['kf_y'][k] - d['kf_y'][i0])
    ex, ey = d['seg_bx'] - d['seg_ax'], d['seg_by'] - d['seg_ay']
    with np.errstate(invalid='ignore', divide='ignore'):
        xte = (-(d['gt_x'] - d['seg_ax']) * ey + (d['gt_y'] - d['seg_ay']) * ex) / np.hypot(ex, ey)
    turns = []
    m = (d['phase'] == TURN).astype(int)
    e = np.diff(m, prepend=0, append=0)
    for a, b in zip(np.where(e == 1)[0], np.where(e == -1)[0] - 1):
        if b < len(t) - 1:
            turns.append(np.nanmax(d['turned'][a:b + 1]))
    return dict(
        run=os.path.basename(path)[4:-4], t_s=round(t[-1]),
        gps_rms=rms(np.hypot(d['gps_x'][g] - d['gt_x'][g], d['gps_y'][g] - d['gt_y'][g])),
        ekf_rms=rms(np.hypot(d['kf_x'] - d['gt_x'], d['kf_y'] - d['gt_y'])),
        psi_ekf_rms=rms(np.degrees(wrap(d['kf_psi'] - d['gt_psi']))),
        xte_rms=rms(xte), i_end=d['pid_i'][-1],
        turn_peak=max(turns) if turns else np.nan,
        home_true=home, home_ekf=kf_home)


def main():
    rows = [metrics(p) for p in sorted(glob.glob(os.path.join(ROOT, 'results', 'pool_boat', 'log_*.csv')))]
    if not rows:
        return
    keys = list(rows[0])
    head = {'run': 'прогін', 't_s': 't,с', 'gps_rms': 'GPS', 'ekf_rms': 'EKF', 'psi_ekf_rms': 'ψ EKF°',
            'xte_rms': 'бок.відх', 'i_end': 'I кінець', 'turn_peak': 'розв.пік°', 'home_true': 'до дому',
            'home_ekf': 'EKF думав'}
    print(f"{head['run']:24s}" + ''.join(f'{head[k]:>10s}' for k in keys[1:]))
    for r in rows:
        print(f"{r['run']:24s}" + ''.join(f'{r[k]:10.2f}' if isinstance(r[k], float) else f'{r[k]:10}'
                                          for k in keys[1:]))
    out = os.path.join(ROOT, 'results', 'pool_boat', 'summary.csv')
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows({k: (round(v, 2) if isinstance(v, float) else v) for k, v in r.items()} for r in rows)
    print(out)


if __name__ == '__main__':
    main()
