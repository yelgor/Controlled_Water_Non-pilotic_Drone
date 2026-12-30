#!/usr/bin/env python3
"""Перевірка параметрів моделі катера на фактах із басейну (11.12), без Gazebo - та сама площинна модель
(pv_model.py) + інерція моторів + slew і змішувач + розворот на 180° з прошивки (turnStep).

    python3 scripts/pool_boat/pv_calibrate.py

Факти з басейну (README прошивки, 3-pool-boat):
  1. лише лівий мотор розвертає катер на ~60 °/с;
  2. розворот на 180° зі слабким правим мотором докручує за інерцією до ~230°.
Друкує, що дає модель, і гіпотези: газ 0.30 замість 0.22, без TURN_LEAD, правий гвинт крутиться НАЗАД.
Коли зміряєте тягу (T_MAX), масу й момент інерції - вставте в pv_model.py і перепідберіть N_R, N_UR, N_RR тут.
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pv_model import (B, IZ, KD_DEFAULT, KI_DEFAULT, KP_DEFAULT, M, MOTOR_SLEW_PER_S, N_R, N_RR, N_UR,  # noqa: E402
                      TAU_MOTOR, TURN_GAIN, T_MAX, X_U, X_UU, Y_V, Y_VV)


def mix_fw(thr, steer):
    """Змішувач прошивки (steer > 0 - праворуч, лівий сильніше)."""
    if thr <= 0:
        return 0.0, 0.0
    d = steer * TURN_GAIN
    left, right = thr + d, thr - d
    over = max(left, right) - 1
    if over > 0:
        left, right = left - over, right - over
    return min(max(left, 0), 1), min(max(right, 0), 1)


def simulate(right_gain=1.0, turn_thr=0.22, lead=40.0, single_left=None, t_end=15.0, dt=0.002):
    """-> (пік повороту, град; кінцевий поворот, град; макс. швидкість повороту, °/с)."""
    u = v = r = 0.0
    th = [0.0, 0.0]
    out = [0.0, 0.0]
    turned, i_term, settle, stop, peak, rmax, t = 0.0, 0.0, None, None, 0.0, 0.0, 0.0
    while t < t_end:
        rd = -math.degrees(r)                       # вправо - додатне, як у прошивці
        if single_left is not None:
            want = (single_left, 0.0)
        elif t > 2 and stop is None:                # 2 с прямо на газі розвороту, потім turnStep()
            turned += rd * dt
            if turned < 180 - lead:
                steer = 1.0
            else:
                e = 180 - turned
                cand = i_term + KI_DEFAULT * e * dt
                if abs(KP_DEFAULT * e + cand) < 1:      # anti-windup прошивки
                    i_term = cand
                i_term = max(-0.5, min(0.5, i_term))
                steer = max(-1, min(1, KP_DEFAULT * e + i_term - KD_DEFAULT * rd))
                if abs(e) < 10 and abs(rd) < 15:
                    settle = settle or t
                    if t - settle > 0.5:
                        stop = t
                else:
                    settle = None
            want = mix_fw(turn_thr, steer)
        elif stop is None:
            want = mix_fw(turn_thr, 0.0)
        else:
            turned += rd * dt                       # після "готово" мотори стоп, катер докручує сам
            want = (0.0, 0.0)
        for i in range(2):
            out[i] = want[i] if want[i] < out[i] else min(want[i], out[i] + MOTOR_SLEW_PER_S * dt)
            th[i] += (out[i] - th[i]) * (1 - math.exp(-dt / TAU_MOTOR))
        t_l = T_MAX * th[0] ** 2
        t_r = right_gain * T_MAX * th[1] * abs(th[1])
        u += ((t_l + t_r + X_U * u + X_UU * u * abs(u)) / M + v * r) * dt
        v += ((Y_V * v + Y_VV * v * abs(v)) / M - u * r) * dt
        r += (B * (t_r - t_l) + (N_R + N_UR * abs(u)) * r + N_RR * r * abs(r)) / IZ * dt
        peak, rmax, t = max(peak, turned), max(rmax, abs(math.degrees(r))), t + dt
    return peak, turned, rmax


def main():
    print(f'модель: M {M} кг, IZ {IZ}, T_MAX {T_MAX} Н/мотор, N_R {N_R}, N_UR {N_UR}, N_RR {N_RR}\n')
    for thr in (0.5, 0.72, 0.8):
        print(f'лише лівий мотор, газ {thr:.2f}: {simulate(single_left=thr, t_end=8)[2]:.0f} °/с   (басейн: ~60)')
    print()
    cases = [
        ('прошивка зараз: газ 0.22, TURN_LEAD 40, правий x0.1', dict(right_gain=0.1)),
        ('те саме, мотори однакові', dict(right_gain=1.0)),
        ('газ 0.30, TURN_LEAD 40, правий x0.1', dict(right_gain=0.1, turn_thr=0.30)),
        ('газ 0.30, без TURN_LEAD, правий x0.1', dict(right_gain=0.1, turn_thr=0.30, lead=0)),
        ('гіпотеза: правий гвинт штовхає НАЗАД (x-0.3)', dict(right_gain=-0.3)),
    ]
    print('розворот на 180° (басейн: докручує до ~230°):')
    for name, kw in cases:
        peak, end, _ = simulate(**kw)
        print(f'  {name:48s} пік {peak:4.0f}°, кінець {end:4.0f}°')


if __name__ == '__main__':
    main()
