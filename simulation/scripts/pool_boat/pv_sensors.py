#!/usr/bin/env python3
"""Зашумлені сенсори катера з ground truth /pool_boat/odom_gt (GPS + ICM-20948: гіро і компас).

    /pool_boat/meas/gps      PointStamped    x, y, м; gps_rate Гц. Похибка = біла + повільна (марковська, τ 60 с)
    /pool_boat/meas/gps_ok   Float64         1 - є GPS, 0 - втрата
    /pool_boat/meas/compass  Vector3Stamped  z = курс, рад, 10 Гц
    /pool_boat/meas/gyro     Imu             angular_velocity.z, 50 Гц
    /pool_boat/meas/truth    Float64MultiArray [зсув гіро, рад/с; похибка компаса без шуму, рад] - лише для графіків

Шум і ЗСУВИ (усе випадкове залежить від seed):
  GPS       σ gps_sigma (2.1 м, як NEO-6M), gps_corr - частка повільної похибки, що "пливе" і не усереднюється
  гіро      біла σ gyro_sigma + зсув gyro_bias (0.014 рад/с = 0.8 °/с, стільки Калман прошивки знаходив у басейні),
            зсув ще й повзе: випадкове блукання gyro_bias_rw рад/с за √с
  компас    біла σ compass_sigma (4°) + стала похибка калібрування mag_offset (град)
            + ЗСУВ ВІД СТРУМІВ МОТОРІВ mag_motor (град при повному газі обох; у басейні було до 80°)
Втрата GPS: gps_outage_start, gps_outage_dur (с симуляції).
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
from std_msgs.msg import Float64, Float64MultiArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pv_model import wrap, yaw_from_quat  # noqa: E402

COMPASS_PERIOD = 0.1
GPS_TAU = 60.0
SUNK_Z = -0.3


class Sensors(Node):
    def __init__(self):
        super().__init__('pool_boat_sensors')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.gps_sigma = p('gps_sigma', 2.1)
        self.gps_corr = p('gps_corr', 0.6)
        self.gps_period = 1.0 / p('gps_rate', 1.0)
        start = p('gps_outage_start', 0.0)
        self.outage = (start, start + p('gps_outage_dur', 0.0))
        self.compass_sigma = math.radians(p('compass_sigma', 4.0))
        self.mag_offset = math.radians(p('mag_offset', 3.0))
        self.mag_motor = math.radians(p('mag_motor', 10.0))
        self.gyro_sigma = p('gyro_sigma', 0.02)
        self.gyro_bias = p('gyro_bias', 0.014)
        self.gyro_bias_rw = p('gyro_bias_rw', 0.0005)
        self.rng = np.random.default_rng(p('seed', 1))

        self.pub_gps = self.create_publisher(PointStamped, '/pool_boat/meas/gps', 10)
        self.pub_ok = self.create_publisher(Float64, '/pool_boat/meas/gps_ok', 10)
        self.pub_compass = self.create_publisher(Vector3Stamped, '/pool_boat/meas/compass', 10)
        self.pub_gyro = self.create_publisher(Imu, '/pool_boat/meas/gyro', 10)
        self.pub_truth = self.create_publisher(Float64MultiArray, '/pool_boat/meas/truth', 10)
        self.create_subscription(Odometry, '/pool_boat/odom_gt', self.on_gt, 10)
        self.create_subscription(Float64MultiArray, '/pool_boat/act',
                                 lambda m: setattr(self, 'thr', (m.data[0] + m.data[1]) / 2), 10)
        self.thr = 0.0
        self.next_gps = self.next_compass = 0.0
        self.last_t = None
        self.slow = self.rng.standard_normal(2) * self.gps_sigma * math.sqrt(self.gps_corr)

    def on_gt(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t
        pos = msg.pose.pose.position
        if pos.z < SUNK_Z:
            self.get_logger().error(f'Катер під водою (z = {pos.z:.1f} м). Не тисни Reset у Gazebo - перезапусти launch',
                                    throttle_duration_sec=5.0)
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        n = self.rng.standard_normal

        self.gyro_bias += self.gyro_bias_rw * math.sqrt(dt) * n()
        mag_err = self.mag_offset + self.mag_motor * self.thr
        self.pub_truth.publish(Float64MultiArray(data=[self.gyro_bias, mag_err]))

        gyro = Imu()
        gyro.header.stamp = msg.header.stamp
        gyro.header.frame_id = 'base_link'
        gyro.angular_velocity.z = msg.twist.twist.angular.z + self.gyro_bias + self.gyro_sigma * n()
        gyro.angular_velocity_covariance[8] = self.gyro_sigma ** 2
        self.pub_gyro.publish(gyro)

        if t >= self.next_compass:
            self.next_compass = t + COMPASS_PERIOD
            c = Vector3Stamped()
            c.header.stamp = msg.header.stamp
            c.header.frame_id = 'odom'
            c.vector.z = wrap(yaw + mag_err + self.compass_sigma * n())
            self.pub_compass.publish(c)

        if t >= self.next_gps:
            self.next_gps = t + self.gps_period
            k = math.exp(-self.gps_period / GPS_TAU)
            sig_slow = self.gps_sigma * math.sqrt(self.gps_corr)
            sig_white = self.gps_sigma * math.sqrt(1 - self.gps_corr)
            self.slow = k * self.slow + sig_slow * math.sqrt(1 - k * k) * self.rng.standard_normal(2)
            ok = not (self.outage[0] <= t < self.outage[1])
            self.pub_ok.publish(Float64(data=1.0 if ok else 0.0))
            if ok:
                g = PointStamped()
                g.header.stamp = msg.header.stamp
                g.header.frame_id = 'odom'
                g.point.x = pos.x + self.slow[0] + sig_white * n()
                g.point.y = pos.y + self.slow[1] + sig_white * n()
                self.pub_gps.publish(g)


def main():
    rclpy.init()
    try:
        rclpy.spin(Sensors())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
