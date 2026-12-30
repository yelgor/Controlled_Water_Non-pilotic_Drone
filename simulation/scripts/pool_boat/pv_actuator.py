#!/usr/bin/env python3
"""Фізика рушіїв катера + збурення середовища -> сили на корпус у Gazebo.

    /pool_boat/cmd/motors  Float64MultiArray [thr_L, thr_R]  сигнал ESC 0..1 (після змішувача й slew прошивки)
    /pool_boat/act         Float64MultiArray [thr_L, thr_R, T_L, T_R, cx, cy, wind_fx, wind_fy]  - для логера

Моделюється (чого немає в корпусі Gazebo):
  * інерція мотора TAU_MOTOR, тяга ~ thr^2, РІЗНІ мотори: left_gain / right_gain (на стенді правий слабший на ~15 %,
    у басейні 11.12 - значно слабший). Регулятор і EKF цього не знають - як і прошивка;
  * гасіння обертання валами/дейдвудами на ходу: N_UR * |u| * r (див. pv_model.py);
  * тяга кожного гвинта вздовж осі катера в точці гвинта (LX_MOTOR, ±B, Z_MOTOR) -> сила + моменти;
  * ТЕЧІЯ current (м/с) у напрямку current_dir (град, 0 - схід, 90 - північ): Gazebo рахує опір відносно берега,
    тут додається різниця, щоб опір був відносно ВОДИ (катер зносить разом з водою);
  * ВІТЕР: стала сила wind (Н) у напрямку wind_dir + пориви (Орнштейн-Уленбек: σ wind_gust Н, τ wind_tau с).
Сила - через ApplyLinkWrench у координатах світу, 100 Гц. Персистентні сили в Gazebo додаються, тому шлемо різницю,
а раз на секунду - clear і повну силу (як у scripts/actuator.py).
"""
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Wrench
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity, EntityWrench
from std_msgs.msg import Float64MultiArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pv_model import B, LX_MOTOR, N_UR, TAU_MOTOR, X_U, X_UU, Y_V, Y_VV, Z_MOTOR, thrust  # noqa: E402

DT = 0.01
RESYNC_STEPS = 100
ENTITY = 'pool_boat::base_link'


def rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Actuator(Node):
    def __init__(self):
        super().__init__('pool_boat_actuator')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.gain = (p('left_gain', 1.0), p('right_gain', 0.85))
        cur, cdir = p('current', 0.10), math.radians(p('current_dir', 120.0))
        self.current = np.array([cur * math.cos(cdir), cur * math.sin(cdir), 0.0])
        wind, wdir = p('wind', 0.0), math.radians(p('wind_dir', 0.0))
        self.wind_mean = np.array([wind * math.cos(wdir), wind * math.sin(wdir)])
        self.gust_sigma, self.gust_tau = p('wind_gust', 0.05), p('wind_tau', 6.0)
        self.rng = np.random.default_rng(p('seed', 1) + 1000)
        self.gust = self.rng.standard_normal(2) * self.gust_sigma

        self.cmd = [0.0, 0.0]
        self.thr = [0.0, 0.0]
        self.odom = None
        self.sent = np.zeros(6)
        self.n = 0
        self.create_subscription(Float64MultiArray, '/pool_boat/cmd/motors', self.on_cmd, 10)
        self.create_subscription(Odometry, '/pool_boat/odom_gt', lambda m: setattr(self, 'odom', m), 10)
        self.pub = self.create_publisher(EntityWrench, '/pool_boat/wrench', 10)
        self.pub_clear = self.create_publisher(Entity, '/pool_boat/wrench_clear', 10)
        self.pub_act = self.create_publisher(Float64MultiArray, '/pool_boat/act', 10)
        self.create_timer(DT, self.step)
        self.get_logger().info(
            f'мотори: лівий x{self.gain[0]:.2f}, правий x{self.gain[1]:.2f}; течія {cur:.2f} м/с на '
            f'{math.degrees(cdir):.0f}°; вітер {wind:.2f} Н + пориви σ {self.gust_sigma:.2f} Н')

    def on_cmd(self, m):
        if len(m.data) >= 2:
            self.cmd = [float(m.data[0]), float(m.data[1])]

    def step(self):
        if self.odom is None:
            return
        k = 1 - math.exp(-DT / TAU_MOTOR)
        for i in range(2):
            self.thr[i] += (max(0.0, min(1.0, self.cmd[i])) - self.thr[i]) * k
        t_l, t_r = self.gain[0] * thrust(self.thr[0]), self.gain[1] * thrust(self.thr[1])

        R = rot(self.odom.pose.pose.orientation)
        tw = self.odom.twist.twist
        v_b = np.array([tw.linear.x, tw.linear.y, tw.linear.z])

        # гвинти (body): сила вперед у точці гвинта; лівий y = +B
        f_l, f_r = np.array([t_l, 0.0, 0.0]), np.array([t_r, 0.0, 0.0])
        p_l, p_r = np.array([LX_MOTOR, B, Z_MOTOR]), np.array([LX_MOTOR, -B, Z_MOTOR])
        force_b = f_l + f_r
        torque_b = np.cross(p_l, f_l) + np.cross(p_r, f_r)
        # вали й дейдвуди як кіль: гасять обертання пропорційно ходу (Hydrodynamics так не вміє)
        torque_b[2] += N_UR * abs(v_b[0]) * tw.angular.z

        # течія: опір відносно води мінус те, що Gazebo вже порахував відносно берега
        rel = v_b - R.T @ self.current
        force_b += np.array([
            X_U * (rel[0] - v_b[0]) + X_UU * (rel[0] * abs(rel[0]) - v_b[0] * abs(v_b[0])),
            Y_V * (rel[1] - v_b[1]) + Y_VV * (rel[1] * abs(rel[1]) - v_b[1] * abs(v_b[1])),
            0.0])

        # вітер: стала частина + пориви (координати світу)
        a = DT / self.gust_tau
        self.gust += -self.gust * a + self.gust_sigma * math.sqrt(2 * a) * self.rng.standard_normal(2)
        wind_w = np.array([*(self.wind_mean + self.gust), 0.0])

        force_w = R @ force_b + wind_w
        torque_w = R @ torque_b
        act = [*self.thr, t_l, t_r, *self.current[:2], *wind_w[:2]]

        target = np.concatenate([force_w, torque_w])
        self.n += 1
        if self.n % RESYNC_STEPS == 0:
            self.pub_clear.publish(Entity(name=ENTITY, type=Entity.LINK))
            self.sent = np.zeros(6)
            self.pub_act.publish(Float64MultiArray(data=act))
            return
        diff, self.sent = target - self.sent, target
        msg = EntityWrench()
        msg.entity = Entity(name=ENTITY, type=Entity.LINK)
        msg.wrench = Wrench()
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = map(float, diff[:3])
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = map(float, diff[3:])
        self.pub.publish(msg)
        self.pub_act.publish(Float64MultiArray(data=act))


def main():
    rclpy.init()
    try:
        rclpy.spin(Actuator())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
