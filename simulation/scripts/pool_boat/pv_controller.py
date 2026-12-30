#!/usr/bin/env python3
"""Автопілот катера: два мотори, поворот різницею тяги. Логіка курсу - ТА САМА, що в прошивці (гілка pool_boat):

    PID курсу (у градусах, як у прошивці): steer = kp*e + I - kd*r,  I += ki*e*dt (лише якщо |P + I| < 1),
        |I| <= 0.5,  |steer| <= 1
        інтеграл не скидається між маневрами - працює як авто-трим різниці моторів;
        нижче газу 0.05 не накопичується; D - по швидкості повороту (гіро без зсуву з EKF)
    змішувач:  лівий = газ - 0.5*steer, правий = газ + 0.5*steer (>100 % - зсуваємо обидва), газ росте <= 1.5 / с
    швидкість: тяга = T_ff(u_ref) + PID(u_ref - u) -> газ (обидва мотори однаково)  [у прошивці газ зі стіка]
    наведення: LOS - курс на точку відрізка маршруту за lookahead м попереду; поправка на дрейф з EKF
               (катер іде "крабом" проти течії - crab:=false вимикає)
Знак: steer > 0 - поворот ЛІВОРУЧ (psi проти год. стрілки). У прошивці навпаки - там компасний курс.

Режими (mode):
    square circle figure8 zigzag random   маршрут по колу (routes.py, size, seed)
    steps        стрибки уставок курсу і швидкості - для налаштування PID
    rth          маршрут "туди", потім ПОВЕРНЕННЯ ПО GPS + EKF до точки старту
    rth_replay   маршрут "туди" з записом газу й курсу (20 Гц), розворот на 180°, потім ПОВЕРНЕННЯ ЯК У ПРОШИВЦІ:
                 запис програється задом наперед, курс + 180°, пауза, якщо помилка курсу > 45°. GPS не потрібен
    turn180      прямо 8 с - розворот на 180° (алгоритм прошивки: повне кермо, за 40° до кінця - PID) - і знову
    manual       пульт (pv_teleop.py): газ, кермо; кермо по центру на газі - утримання курсу (HOLD_ALWAYS);
                 кнопка h - повернення по GPS
Параметри: u_ref (0.5 м/с), size, seed, lookahead, start_delay, rth_time, crab, kp/ki/kd (курс, як у прошивці),
           speed_kp/ki, use_gt.
"""
import math
import os
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, Float64MultiArray

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(1, os.path.dirname(HERE))
from pv_model import (HOLD_I_LIMIT, HOLD_MIN_THR, KD_DEFAULT, KI_DEFAULT, KP_DEFAULT, MOTOR_SLEW_PER_S,  # noqa: E402
                      REC_PERIOD, RTH_WAIT_DEG, TURN_LEAD, TURN_THR, T_MAX, drag, mix, wrap, yaw_from_quat)
from routes import make_route  # noqa: E402

DT = 0.05
ACCEPT_RADIUS = 1.0
HOME_RADIUS = 1.5
NAN = float('nan')
WAIT, ROUTE, HOME, DONE, MANUAL, TURN, REPLAY, STRAIGHT = range(8)
PHASE_NAMES = ['очікування', 'маршрут', 'додому по GPS', 'готово', 'ручне', 'розворот 180', 'повтор запису', 'прямо']
# стрибки уставок: (тривалість с, курс град, частка u_ref)
STEPS = [(12, 0, 1.0), (12, 90, 1.0), (12, 0, 1.0), (12, -90, 1.0), (12, 180, 0.5), (12, 180, 1.5)]
STRAIGHT_S = 8.0
TURN_TIMEOUT = 15.0
THR_MIN_AUTO = 0.15   # мін. газ автопілота: змішувач прошивки при газі 0 глушить ОБИДВА мотори - без нього в повороті
                      # з малою швидкістю катер стоїть і не повертає. 0.15 + повне кермо = один мотор 0.65, інший 0
N_TURNS = 4
CRUMB_STEP = 2.0     # м: як часто на шляху "туди" запам'ятовуємо точку для повернення тим самим шляхом


class HeadingPid:
    """PID курсу прошивки (headingPid у soft/src/main.cpp): вхід - градуси, вихід - кермо -1..1."""

    def __init__(self, kp, ki, kd):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.i = 0.0
        self.p = self.d = 0.0

    def __call__(self, e_deg, r_dps, thr, dt):
        self.p = self.kp * e_deg
        if thr >= HOLD_MIN_THR:
            cand = self.i + self.ki * e_deg * dt
            if abs(self.p + cand) < 1.0:          # anti-windup прошивки: не копимо, коли кермо в упорі
                self.i = cand
        self.i = max(-HOLD_I_LIMIT, min(HOLD_I_LIMIT, self.i))
        self.d = -self.kd * r_dps
        return max(-1.0, min(1.0, self.p + self.i + self.d))


class Controller(Node):
    def __init__(self):
        super().__init__('pool_boat_controller')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.mode = p('mode', 'square')
        self.u_cruise = p('u_ref', 0.5)
        self.lookahead = p('lookahead', 2.5)
        size = p('size', 10.0)
        seed = p('seed', 1)
        self.start_delay = p('start_delay', 5.0)
        self.rth_time = p('rth_time', -1.0)
        self.crab = p('crab', True)
        self.rth_path = p('rth_path', True)   # повернення тим самим шляхом (true) чи по прямій (false)
        use_gt = p('use_gt', False)
        self.pid = HeadingPid(p('kp', KP_DEFAULT), p('ki', KI_DEFAULT), p('kd', KD_DEFAULT))
        self.s_kp, self.s_ki, self.s_i = p('speed_kp', 2.0), p('speed_ki', 0.8), 0.0

        self.wps, self.loop = [], True
        if self.mode in ('rth_replay',):
            self.wps, self.loop = make_route('rth', size, seed)
        elif self.mode not in ('steps', 'manual', 'turn180'):
            self.wps, self.loop = make_route(self.mode, size, seed)

        self.state = None
        self.gt = None
        self.drift = (0.0, 0.0)
        self.prev_wp = (0.0, 0.0)
        self.idx = 0
        self.t0 = None
        self.t_phase = 0.0
        self.phase = WAIT
        self.home = None
        self.home_gt = None       # справжнє положення в момент, коли запам'ятали дім - для підсумку
        self.rc = [0.0, 0.0]
        self.hold_locked = False
        self.psi_hold = 0.0
        self.out = [0.0, 0.0]
        self.rec = []
        self.next_rec = 0.0
        self.replay_cur = None
        self.turn = None          # [повернуто град, ціль рад, t старту, t "встало"]
        self.turn_log = []        # (повернуто по гіро, справжній кут) - перерегулювання розвороту
        self.turns_done = 0
        self.straight_psi = 0.0
        self.after_turn = None
        self.crumbs = []          # пройдені точки (за EKF) для повернення тим самим шляхом

        topic = '/pool_boat/odom_gt' if use_gt else '/pool_boat/odom_kf'
        self.create_subscription(Odometry, topic, self.on_odom, 10)
        self.create_subscription(Odometry, '/pool_boat/odom_gt', self.on_gt, 10)
        self.create_subscription(Float64MultiArray, '/pool_boat/kf/state',
                                 lambda m: setattr(self, 'drift', (m.data[1], m.data[2])), 10)
        self.create_subscription(Float64, '/pool_boat/rc/throttle', lambda m: self.rc.__setitem__(0, m.data), 10)
        self.create_subscription(Float64, '/pool_boat/rc/steer', lambda m: self.rc.__setitem__(1, m.data), 10)
        self.create_subscription(Bool, '/pool_boat/cmd/rth', self.on_rth, 10)
        self.pub_motors = self.create_publisher(Float64MultiArray, '/pool_boat/cmd/motors', 10)
        # [u_ref, u, psi_ref, psi, idx, xte, ax, ay, bx, by, phase, thr, steer, P, I, D, повернуто_град]
        self.pub_dbg = self.create_publisher(Float64MultiArray, '/pool_boat/ctrl/debug', 10)
        self.create_timer(DT, self.step)
        self.get_logger().info(f'режим {self.mode}, стан з {topic}, PID курсу kp {self.pid.kp} ki {self.pid.ki} '
                               f'kd {self.pid.kd} (як у прошивці), u_ref {self.u_cruise} м/с')

    # ---------- вхідні дані ----------
    def on_odom(self, msg):
        p = msg.pose.pose
        self.state = (p.position.x, p.position.y, yaw_from_quat(p.orientation),
                      msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def on_gt(self, msg):
        self.gt = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_from_quat(msg.pose.pose.orientation))

    def on_rth(self, msg):
        if msg.data and self.phase in (MANUAL, ROUTE):
            self.go_home('кнопка повернення')

    # ---------- фази ----------
    def set_phase(self, phase, t):
        self.phase, self.t_phase = phase, t
        self.get_logger().info(f'фаза: {PHASE_NAMES[phase]}')

    def go_home(self, why):
        x, y = self.state[0], self.state[1]
        self.get_logger().info(f'{why}: додому ({self.home[0]:.1f}, {self.home[1]:.1f}), '
                               f'зараз ({x:.1f}, {y:.1f}), {math.hypot(self.home[0] - x, self.home[1] - y):.0f} м')
        self.wps, self.loop = [(self.home[0], self.home[1], 1, 1.0)], False
        if self.rth_path and self.crumbs:
            # пройдений шлях задом наперед; точки ближчі за CRUMB_STEP до поточного місця відкидаємо
            back = [c for c in reversed(self.crumbs)]
            while back and math.hypot(back[0][0] - x, back[0][1] - y) < CRUMB_STEP:
                back.pop(0)
            self.wps = [(cx, cy, 1, 1.0) for cx, cy in back] + self.wps
            self.get_logger().info(f'повернення тим самим шляхом: {len(self.wps)} точок, '
                                   f'{len(self.crumbs) * CRUMB_STEP:.0f} м')
        self.prev_wp, self.idx = (x, y), 0
        self.s_i = 0.0
        self.set_phase(HOME, self.now())

    def start_turn(self, t, after):
        psi = self.state[2]
        # прошивка: TURN_DIR = +1 - вправо (за год. стрілкою) -> у нашій системі psi зменшується
        self.turn = [0.0, wrap(psi + math.pi), t, None, self.gt[2] if self.gt else NAN]
        self.after_turn = after
        self.set_phase(TURN, t)

    def finish(self, why):
        self.set_phase(DONE, self.now())
        msg = why
        if self.gt is not None and self.home_gt is not None:
            msg += (f'; справжня відстань до старту '
                    f'{math.hypot(self.gt[0] - self.home_gt[0], self.gt[1] - self.home_gt[1]):.2f} м')
        if self.turn_log:
            msg += '; розвороти (гіро / справжній кут): ' + ', '.join(f'{a:.0f}°/{b:.0f}°' for a, b in self.turn_log)
        self.get_logger().info(msg)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------- наведення ----------
    def guidance(self, x, y):
        tx, ty, _, speed = self.wps[self.idx]
        ax, ay = self.prev_wp
        seg = math.hypot(tx - ax, ty - ay)
        ex, ey = ((tx - ax) / seg, (ty - ay) / seg) if seg > 1e-6 else (1.0, 0.0)
        along = (x - ax) * ex + (y - ay) * ey
        last = self.idx == len(self.wps) - 1 and not self.loop
        radius = HOME_RADIUS if self.phase == HOME else ACCEPT_RADIUS
        if math.hypot(tx - x, ty - y) < radius or (along > seg and not (last and self.phase == HOME)):
            self.get_logger().info(f'точка {self.idx} ({tx:.1f}, {ty:.1f}) пройдена')
            self.prev_wp = (tx, ty)
            self.idx += 1
            if self.idx >= len(self.wps):
                if not self.loop:
                    return None
                self.idx = 0
            return self.guidance(x, y)
        xte = -(x - ax) * ey + (y - ay) * ex
        target = min(along + self.lookahead, seg)
        chi = math.atan2(ay + ey * target - y, ax + ex * target - x)   # потрібний напрям руху над дном
        return chi, speed, xte, (ax, ay, tx, ty), math.hypot(tx - x, ty - y) if last else None

    def crab_heading(self, chi, u_ref):
        """Курс, з яким катер іде над дном у напрямку chi при дрейфі (cx, cy) з EKF."""
        if not self.crab:
            return chi
        cx, cy = self.drift
        c_perp = -cx * math.sin(chi) + cy * math.cos(chi)
        return wrap(chi - math.asin(max(-0.6, min(0.6, c_perp / max(u_ref, 0.2)))))

    # ---------- регулятори ----------
    def speed_thr(self, u_ref, u):
        e = u_ref - u
        self.s_i = max(-1.0, min(1.0, self.s_i + e * DT))
        t_total = max(0.0, drag(u_ref)) + self.s_kp * e + self.s_ki * self.s_i
        return 0.0 if u_ref <= 0 else min(1.0, math.sqrt(max(t_total, 0.0) / (2 * T_MAX)))

    def heading_steer(self, psi_ref, psi, r, thr):
        return self.pid(math.degrees(wrap(psi_ref - psi)), math.degrees(r), thr, DT)

    def step(self):
        if self.state is None:
            return
        t = self.now()
        self.t0 = t if self.t0 is None else self.t0
        t_rel = t - self.t0
        x, y, psi, u, r = self.state
        dbg = dict(u_ref=NAN, psi_ref=NAN, idx=NAN, xte=NAN, seg=(NAN,) * 4, turned=NAN)
        thr = steer = 0.0

        if self.phase == WAIT:
            if t_rel >= self.start_delay:
                self.home = (x, y)
                self.home_gt = self.gt
                self.get_logger().info(f'дім (точка старту) за EKF: ({x:.1f}, {y:.1f})')
                if self.mode == 'manual':
                    self.set_phase(MANUAL, t)
                elif self.mode == 'turn180':
                    self.straight_psi = psi
                    self.set_phase(STRAIGHT, t)
                else:
                    self.set_phase(ROUTE, t)

        elif self.phase == MANUAL:
            thr, steer = max(0.0, min(1.0, self.rc[0])), max(-1.0, min(1.0, self.rc[1]))
            if thr > 0 and abs(steer) <= 0.05:            # HOLD_ALWAYS прошивки: відпустив кермо - тримає курс
                if not self.hold_locked:
                    self.hold_locked, self.psi_hold = True, psi
                steer = self.heading_steer(self.psi_hold, psi, r, thr)
                dbg['psi_ref'] = self.psi_hold
            else:
                self.hold_locked = False

        elif self.phase == STRAIGHT:
            dbg['u_ref'] = self.u_cruise
            thr = self.speed_thr(self.u_cruise, u)
            steer = self.heading_steer(self.straight_psi, psi, r, thr)
            dbg['psi_ref'] = self.straight_psi
            if t - self.t_phase > STRAIGHT_S:
                if self.turns_done >= N_TURNS:
                    self.finish(f'{N_TURNS} розвороти')
                else:
                    self.start_turn(t, STRAIGHT)

        elif self.phase == TURN:
            thr, steer, dbg['psi_ref'] = self.turn_step(t, psi, r)
            dbg['turned'] = self.turn[0]

        elif self.phase == REPLAY:
            thr, steer, dbg['psi_ref'] = self.replay_step(t, psi, r)

        elif self.phase in (ROUTE, HOME):
            if self.phase == ROUTE and self.mode == 'rth' and 0 <= self.rth_time <= t_rel - self.start_delay:
                self.go_home(f'rth_time {self.rth_time:.0f} с')
            if self.mode == 'steps':
                if t - self.t_phase > sum(s[0] for s in STEPS):
                    self.finish('стрибки уставок пройдено')
                    self.send(0.0, 0.0)
                    return
                t_cycle = t - self.t_phase
                for dur, psi_deg, k in STEPS:
                    if t_cycle < dur:
                        break
                    t_cycle -= dur
                psi_ref, u_ref = math.radians(psi_deg), k * self.u_cruise
            else:
                g = self.guidance(x, y)
                if g is None:
                    if self.phase == ROUTE and self.mode == 'rth':
                        self.go_home('маршрут "туди" пройдено')
                    elif self.phase == ROUTE and self.mode == 'rth_replay':
                        self.get_logger().info(f'маршрут "туди" пройдено, записано {len(self.rec)} точок '
                                               f'({len(self.rec) * REC_PERIOD:.0f} с) - розворот і повтор')
                        self.start_turn(t, REPLAY)
                    else:
                        self.finish('маршрут завершено' if self.phase == ROUTE else 'вдома (за EKF)')
                    self.send(0.0, 0.0)
                    return
                chi, speed, xte, seg, dist_end = g
                u_ref = self.u_cruise * speed
                psi_ref = self.crab_heading(chi, u_ref)
                e = wrap(psi_ref - psi)
                # великий кут - майже на місці (поворот різницею тяги працює і без ходу)
                u_ref = u_ref * max(0.25, math.cos(e)) if abs(e) < math.pi / 2 else 0.25 * u_ref
                if dist_end is not None:
                    u_ref = min(u_ref, 0.1 + 0.3 * dist_end)     # гальма немає - газ скидаємо заздалегідь
                dbg.update(idx=float(self.idx), xte=xte, seg=seg)
            thr = max(THR_MIN_AUTO, self.speed_thr(u_ref, u))
            steer = self.heading_steer(psi_ref, psi, r, thr)
            dbg.update(u_ref=u_ref, psi_ref=psi_ref)
            if self.mode == 'rth_replay' and self.phase == ROUTE and t >= self.next_rec and thr > 0:
                self.next_rec = t + REC_PERIOD
                self.rec.append((thr, psi))                      # як rec[] у прошивці: газ і курс

        if self.phase in (ROUTE, MANUAL) and self.home is not None:
            last = self.crumbs[-1] if self.crumbs else self.home
            if math.hypot(x - last[0], y - last[1]) >= CRUMB_STEP:
                self.crumbs.append((x, y))
        self.send(thr, steer)
        self.debug(dbg, u, psi, thr, steer)

    def turn_step(self, t, psi, r):
        """turnStep() прошивки: TURN_THR газу, повне кермо вправо, доки не повернули 180 - TURN_LEAD по гіро, далі PID."""
        tr = self.turn
        tr[0] += -math.degrees(r) * DT                        # повернуто вправо, град (по гіро)
        thr = TURN_THR
        end = None
        if t - tr[2] > TURN_TIMEOUT:
            end = 'не встиг за 15 с'
        if tr[0] < 180.0 - TURN_LEAD:
            steer = -1.0
        else:
            steer = self.heading_steer(tr[1], psi, r, thr)
            if abs(math.degrees(wrap(tr[1] - psi))) < 10.0 and abs(math.degrees(r)) < 15.0:
                tr[3] = tr[3] or t
                if t - tr[3] > 0.5:
                    end = 'готово'
            else:
                tr[3] = None
        if end:
            true_turn = math.degrees(wrap(tr[4] - self.gt[2])) % 360 if self.gt else NAN
            self.turn_log.append((tr[0], true_turn))
            self.turns_done += 1
            self.get_logger().info(f'розворот {end}: по гіро {tr[0]:.0f}°, справжній кут {true_turn:.0f}°')
            if self.after_turn == STRAIGHT:
                self.straight_psi = tr[1]
                self.set_phase(STRAIGHT, t)
            else:
                self.set_phase(REPLAY, t)
        return thr, steer, tr[1]

    def replay_step(self, t, psi, r):
        """Повернення прошивки: запис задом наперед, курс + 180°, пауза, доки помилка курсу > 45°."""
        cur = self.replay_cur
        wait = cur is not None and abs(math.degrees(wrap(cur[1] + math.pi - psi))) > RTH_WAIT_DEG
        if t >= self.next_rec and not wait:
            self.next_rec = t + REC_PERIOD
            if not self.rec:
                self.finish('запис програно до кінця')
                return 0.0, 0.0, NAN
            self.replay_cur = cur = self.rec.pop()
        thr = cur[0]
        psi_ref = wrap(cur[1] + math.pi)
        return thr, self.heading_steer(psi_ref, psi, r, thr), psi_ref

    # ---------- вихід ----------
    def send(self, thr, steer):
        want = mix(thr, steer)
        for i in range(2):   # slew прошивки: росте не швидше MOTOR_SLEW_PER_S, падає миттєво
            self.out[i] = want[i] if want[i] < self.out[i] else min(want[i], self.out[i] + MOTOR_SLEW_PER_S * DT)
        self.pub_motors.publish(Float64MultiArray(data=[float(self.out[0]), float(self.out[1]), thr, steer]))

    def debug(self, d, u, psi, thr, steer):
        self.pub_dbg.publish(Float64MultiArray(data=[
            d['u_ref'], u, d['psi_ref'], psi, d['idx'], d['xte'], *map(float, d['seg']), float(self.phase),
            thr, steer, self.pid.p, self.pid.i, self.pid.d, d['turned']]))


def main():
    rclpy.init()
    node = Controller()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.pub_motors.publish(Float64MultiArray(data=[0.0, 0.0, 0.0, 0.0]))
        except Exception:
            pass


if __name__ == '__main__':
    main()
