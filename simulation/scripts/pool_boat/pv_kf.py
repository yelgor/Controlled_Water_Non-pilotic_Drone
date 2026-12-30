#!/usr/bin/env python3
"""EKF катера: GPS + гіро + компас + модель руху з двома моторами.

Стан  s = [x, y, psi, u, r, b, cx, cy]
      b - зсув гіроскопа, рад/с;  (cx, cy) - "дрейф": течія + усе, що зносить катер (вітер, бічне ковзання), м/с.
Прогноз (50 Гц): pv_model.accel з КОМАНД моторів /pool_boat/cmd/motors (власна модель інерції мотора - фільтр
      не знає справжньої тяги, як і прошивка; що правий мотор слабший, теж не знає).
      x_dot = u cos(psi) + cx,  y_dot = u sin(psi) + cy - дрейф входить у положення, тож GPS його й оцінює.
Корекція: GPS (x, y), компас (psi), гіро (r + b).
      Компас - з воротами 3σ, як у прошивці (KF_GATE): стрибок від струмів моторів відкидається; якщо компас
      відкидається довше 5 с поспіль - фільтр знову йому вірить (KF_REJECT_RESET_MS).
Без GPS фільтр іде по моделі + гіро + компас + ОСТАННЯ ОЦІНКА ДРЕЙФУ - це і є "рахунок по IMU".

Вихід: /pool_boat/odom_kf (twist.linear.x = u, angular.z = r; коваріація x, y, psi, u, r),
       /pool_boat/kf/state  [b, cx, cy, σcx, σcy, компас відкинуто 0/1]
       /pool_boat/kf/gps_innov [dx, dy, NIS]  (NIS у середньому ≈ 2 для узгодженого фільтра)
Параметри: gps_sigma, compass_sigma (град), gyro_sigma, thrust_scale (експеримент: помилка моделі тяги),
           estimate_current (false - фільтр без дрейфу, як у першій версії).
"""
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pv_model import TAU_MOTOR, accel, quat_from_yaw, thrust, wrap  # noqa: E402

DT = 0.02
N = 8
X, Y, PSI, U, R, B, CX, CY = range(N)
COMPASS_GATE = 9.0          # NIS 1 виміру: 3σ
COMPASS_RESET_S = 5.0


class Ekf(Node):
    def __init__(self):
        super().__init__('pool_boat_kf')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.k_thrust = p('thrust_scale', 1.0)
        self.r_gps = p('gps_sigma', 2.1) ** 2
        self.r_compass = math.radians(p('compass_sigma', 4.0)) ** 2
        self.r_gyro = p('gyro_sigma', 0.02) ** 2
        self.est_current = p('estimate_current', True)
        # шум процесу на секунду: модель неточна (маса, тяга, опір), бічне ковзання в поворотах, пориви
        q_c = 2e-5 if self.est_current else 0.0
        self.Q = np.diag([0.01, 0.01, 1e-4, 0.05, 0.5, 1e-7, q_c, q_c])

        self.s = np.zeros(N)
        sc = 0.15 ** 2 if self.est_current else 0.0
        self.P = np.diag([self.r_gps, self.r_gps, 0.3, 0.05, 0.05, 0.01 ** 2, sc, sc])
        self.initialized = False
        self.got_compass = False
        self.cmd = [0.0, 0.0]
        self.thr = [0.0, 0.0]
        self.compass_bad_since = None

        self.create_subscription(Float64MultiArray, '/pool_boat/cmd/motors',
                                 lambda m: setattr(self, 'cmd', [m.data[0], m.data[1]]), 10)
        self.create_subscription(PointStamped, '/pool_boat/meas/gps', self.on_gps, 10)
        self.create_subscription(Vector3Stamped, '/pool_boat/meas/compass', self.on_compass, 10)
        self.create_subscription(Imu, '/pool_boat/meas/gyro', self.on_gyro, 10)
        self.pub = self.create_publisher(Odometry, '/pool_boat/odom_kf', 10)
        self.pub_state = self.create_publisher(Float64MultiArray, '/pool_boat/kf/state', 10)
        self.pub_innov = self.create_publisher(Float64MultiArray, '/pool_boat/kf/gps_innov', 10)
        self.create_timer(DT, self.step)

    def deriv(self, s):
        t_l = self.k_thrust * thrust(self.thr[0])
        t_r = self.k_thrust * thrust(self.thr[1])
        u_dot, r_dot = accel(s[U], s[R], t_l, t_r)
        return np.array([s[U] * math.cos(s[PSI]) + s[CX], s[U] * math.sin(s[PSI]) + s[CY], s[R],
                         u_dot, r_dot, 0.0, 0.0, 0.0])

    def step(self):
        if not self.initialized:
            return
        k = 1 - math.exp(-DT / TAU_MOTOR)
        for i in range(2):
            self.thr[i] += (max(0.0, min(1.0, self.cmd[i])) - self.thr[i]) * k
        s = self.s
        s_dot = self.deriv(s)
        A = np.zeros((N, N))
        for j in range(N):
            ds = np.zeros(N)
            ds[j] = 1e-6
            A[:, j] = (self.deriv(s + ds) - s_dot) / 1e-6
        F = np.eye(N) + A * DT
        self.s = s + s_dot * DT
        self.s[PSI] = wrap(self.s[PSI])
        self.P = F @ self.P @ F.T + self.Q * DT
        self.publish()

    def update(self, z, h, H, R_meas, angle_idx=None, gate=None):
        innov = np.atleast_1d(z - h)
        if angle_idx is not None:
            innov[angle_idx] = wrap(innov[angle_idx])
        S = H @ self.P @ H.T + R_meas
        S_inv = np.linalg.inv(S)
        nis = float(innov @ S_inv @ innov)
        if gate is not None and nis > gate:
            return innov, nis, False
        K = self.P @ H.T @ S_inv
        self.s = self.s + K @ innov
        self.s[PSI] = wrap(self.s[PSI])
        I_KH = np.eye(N) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R_meas @ K.T
        return innov, nis, True

    def on_gps(self, msg):
        z = np.array([msg.point.x, msg.point.y])
        if not self.initialized:
            if self.got_compass:
                self.s[X], self.s[Y] = z
                self.initialized = True
                self.get_logger().info('EKF ініціалізовано')
            return
        H = np.zeros((2, N))
        H[0, X] = H[1, Y] = 1.0
        innov, nis, _ = self.update(z, self.s[[X, Y]], H, np.eye(2) * self.r_gps)
        self.pub_innov.publish(Float64MultiArray(data=[float(innov[0]), float(innov[1]), nis]))

    def on_compass(self, msg):
        if not self.got_compass:
            self.s[PSI] = msg.vector.z
            self.got_compass = True
            return
        if not self.initialized:
            return
        H = np.zeros((1, N))
        H[0, PSI] = 1.0
        t = self.get_clock().now().nanoseconds * 1e-9
        force = self.compass_bad_since is not None and t - self.compass_bad_since > COMPASS_RESET_S
        _, _, ok = self.update(np.array([msg.vector.z]), np.array([self.s[PSI]]), H,
                               np.array([[self.r_compass]]), angle_idx=0, gate=None if force else COMPASS_GATE)
        if ok:
            if force:
                self.get_logger().warn('компас відкидався 5 с поспіль - знову йому віримо')
            self.compass_bad_since = None
        elif self.compass_bad_since is None:
            self.compass_bad_since = t

    def on_gyro(self, msg):
        if not self.initialized:
            return
        H = np.zeros((1, N))
        H[0, R] = H[0, B] = 1.0
        self.update(np.array([msg.angular_velocity.z]), np.array([self.s[R] + self.s[B]]), H,
                    np.array([[self.r_gyro]]))

    def publish(self):
        o = Odometry()
        o.header.stamp = self.get_clock().now().to_msg()
        o.header.frame_id = 'odom'
        o.child_frame_id = 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y = float(self.s[X]), float(self.s[Y])
        q = o.pose.pose.orientation
        q.x, q.y, q.z, q.w = quat_from_yaw(self.s[PSI])
        o.twist.twist.linear.x = float(self.s[U])
        o.twist.twist.angular.z = float(self.s[R])
        P = self.P
        o.pose.covariance[0], o.pose.covariance[1] = P[X, X], P[X, Y]
        o.pose.covariance[6], o.pose.covariance[7] = P[Y, X], P[Y, Y]
        o.pose.covariance[35] = P[PSI, PSI]
        o.twist.covariance[0], o.twist.covariance[35] = P[U, U], P[R, R]
        self.pub.publish(o)
        self.pub_state.publish(Float64MultiArray(data=[
            float(self.s[B]), float(self.s[CX]), float(self.s[CY]),
            float(math.sqrt(P[CX, CX])), float(math.sqrt(P[CY, CY])),
            0.0 if self.compass_bad_since is None else 1.0]))


def main():
    rclpy.init()
    try:
        rclpy.spin(Ekf())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
