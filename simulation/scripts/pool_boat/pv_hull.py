#!/usr/bin/env python3
"""Гідростатика катера з pool_boat.stl: осадка, площа ватерлінії, KB, BM, KM, запас плавучості.

    python3 scripts/pool_boat/pv_hull.py         -> таблиця + results/pool_boat/hull_geometry.csv

Метод той самий, що в scripts/hull_geometry.py (растеризація дна на сітку 2x2 мм, закон Архімеда), але береться
ЛИШЕ оболонка корпусу (найбільша зв'язна частина STL): у файлі ще мотори, вали, гвинти, батарея, кришка - вони
не повинні потрапляти в "дно". STL у мм, ніс по +Y, верх по +Z; дно корпусу z ≈ -12.8 мм, палуба z ≈ 59 мм.
"""
import csv
import os
import sys

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
from hull_geometry import at_draft, bottom_map  # noqa: E402
from pv_model import M  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(HERE))
RHO = 1000.0
Z_DECK = 59.0     # мм, верх борту в STL
KG_MM = 30.0      # мм, висота центра мас над дном (оцінка, як у model.sdf)


def hull_shell(path):
    mesh = trimesh.load(path)
    labels = trimesh.graph.connected_component_labels(mesh.face_adjacency, node_count=len(mesh.faces))
    biggest = np.bincount(labels).argmax()
    return mesh.submesh([np.where(labels == biggest)[0]], append=True)


def main():
    shell = hull_shell(os.path.join(ROOT, 'models', 'pool_boat', 'meshes', 'pool_boat.stl'))
    gx, gy, zb = bottom_map(shell)
    finite = np.isfinite(zb)
    z_keel = float(zb[finite].min())
    print(f'оболонка: {np.ptp(gy[finite]):.0f} мм довжина x {np.ptp(gx[finite]):.0f} мм ширина, дно z = {z_keel:.1f} мм, '
          f'площа стінок {shell.area / 100:.0f} см^2 (PLA 1.5 мм ≈ {shell.area * 1.5 * 1.24e-3:.0f} г)')
    v_max = at_draft(gx, gy, zb, z_keel, Z_DECK - z_keel)[0]
    print(f'об\'єм до палуби {v_max / 1e6:.2f} л -> тоне при масі > {v_max / 1e6:.1f} кг\n')
    rows = [('m_kg', 'T_mm', 'V_cm3', 'A_wl_cm2', 'KB_mm', 'BM_mm', 'KM_mm', 'GM_mm', 'freeboard_mm', 'reserve_%')]
    print(f"{'m, кг':>6} {'T, мм':>6} {'Awl,см2':>8} {'KB':>5} {'BM':>6} {'GM':>6} {'борт':>5} {'запас':>6}")
    for m in (0.9, 1.1, 1.3, 1.5, 1.8, 2.2):
        v_need = m / RHO * 1e9
        lo, hi = 0.5, Z_DECK - z_keel
        for _ in range(50):
            T = (lo + hi) / 2
            lo, hi = (T, hi) if at_draft(gx, gy, zb, z_keel, T)[0] < v_need else (lo, T)
        V, I, KB, Awl, _, _ = at_draft(gx, gy, zb, z_keel, T)
        BM = I / V
        GM = KB + BM - KG_MM
        free = Z_DECK - z_keel - T
        reserve = (v_max - V) / V * 100
        rows.append((m, round(T, 1), round(V / 1e3), round(Awl / 100), round(KB, 1), round(BM), round(KB + BM),
                     round(GM), round(free), round(reserve)))
        mark = '  <- pv_model.M' if abs(m - M) < 1e-6 else ''
        print(f'{m:6.2f} {T:6.1f} {Awl / 100:8.0f} {KB:5.1f} {BM:6.0f} {GM:6.0f} {free:5.0f} {reserve:5.0f}%{mark}')
    print('\nGM у сотні мм: круглий плаский корпус дуже стійкий на крен - перекинути його поворотом нереально.')
    out = os.path.join(ROOT, 'results', 'pool_boat', 'hull_geometry.csv')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', newline='') as f:
        csv.writer(f).writerows(rows)
    print(out)


if __name__ == '__main__':
    main()
