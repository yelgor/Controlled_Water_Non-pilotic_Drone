#!/usr/bin/env python3
"""Пише results/pool_boat/log_<tag>.csv (20 Гц): truth, GPS, EKF, уставки, мотори, складові PID, дрейф, зсуви сенсорів.
Графіки: python3 scripts/pool_boat/pv_plot.py [results/pool_boat/log_<tag>.csv]
"""
import csv
import math
import os
import sys

import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pv_model import yaw_from_quat  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
COLUMNS = ['t', 'gt_x', 'gt_y', 'gt_psi', 'gt_u', 'gt_v', 'gt_r',
           'kf_x', 'kf_y', 'kf_psi', 'kf_u', 'kf_r', 'kf_sx', 'kf_sy', 'kf_spsi',
           'kf_bias', 'kf_cx', 'kf_cy', 'kf_scx', 'kf_scy', 'compass_rej',
           'true_bias', 'true_mag_err', 'true_cx', 'true_cy', 'wind_fx', 'wind_fy',
           'gps_x', 'gps_y', 'gps_nis', 'gps_ok',
           'u_ref', 'psi_ref', 'wp', 'xte', 'seg_ax', 'seg_ay', 'seg_bx', 'seg_by', 'phase',
           'thr', 'steer', 'pid_p', 'pid_i', 'pid_d', 'turned',
           'cmd_l', 'cmd_r', 'thr_l', 'thr_r', 'thrust_l', 'thrust_r']


def odom_fields(msg):
    p = msg.pose.pose
    tw = msg.twist.twist
    return [p.position.x, p.position.y, yaw_from_quat(p.orientation), tw.linear.x, tw.linear.y, tw.angular.z]


class Logger(Node):
    def __init__(self):
        super().__init__('pool_boat_logger')
        out_dir = os.path.join(ROOT, 'results', 'pool_boat')
        os.makedirs(out_dir, exist_ok=True)
        tag = self.declare_parameter('tag', 'run').value
        self.path = os.path.join(out_dir, f'log_{tag}.csv')
        self.f = open(self.path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(COLUMNS)
        self.d = dict.fromkeys(COLUMNS, math.nan)
        self.gps_new = self.nis_new = False

        sub = self.create_subscription
        sub(Odometry, '/pool_boat/odom_gt', lambda m: self.d.update(
            zip(['gt_x', 'gt_y', 'gt_psi', 'gt_u', 'gt_v', 'gt_r'], odom_fields(m))), 10)
        sub(Odometry, '/pool_boat/odom_kf', self.on_kf, 10)
        sub(Float64MultiArray, '/pool_boat/kf/state', lambda m: self.d.update(
            zip(['kf_bias', 'kf_cx', 'kf_cy', 'kf_scx', 'kf_scy', 'compass_rej'], m.data)), 10)
        sub(Float64MultiArray, '/pool_boat/meas/truth', lambda m: self.d.update(
            zip(['true_bias', 'true_mag_err'], m.data)), 10)
        sub(PointStamped, '/pool_boat/meas/gps', self.on_gps, 10)
        sub(Float64, '/pool_boat/meas/gps_ok', lambda m: self.d.update(gps_ok=m.data), 10)
        sub(Float64MultiArray, '/pool_boat/kf/gps_innov', self.on_innov, 10)
        sub(Float64MultiArray, '/pool_boat/ctrl/debug', lambda m: self.d.update(zip(
            ['u_ref', None, 'psi_ref', None, 'wp', 'xte', 'seg_ax', 'seg_ay', 'seg_bx', 'seg_by', 'phase',
             'thr', 'steer', 'pid_p', 'pid_i', 'pid_d', 'turned'], m.data)), 10)
        sub(Float64MultiArray, '/pool_boat/cmd/motors', lambda m: self.d.update(cmd_l=m.data[0], cmd_r=m.data[1]), 10)
        sub(Float64MultiArray, '/pool_boat/act', lambda m: self.d.update(zip(
            ['thr_l', 'thr_r', 'thrust_l', 'thrust_r', 'true_cx', 'true_cy', 'wind_fx', 'wind_fy'], m.data)), 10)
        self.create_timer(0.05, self.write)
        self.get_logger().info(f'лог -> {self.path}')

    def on_kf(self, m):
        self.d.update(zip(['kf_x', 'kf_y', 'kf_psi', 'kf_u', None, 'kf_r'], odom_fields(m)))
        c = m.pose.covariance
        self.d.update(kf_sx=math.sqrt(max(c[0], 0)), kf_sy=math.sqrt(max(c[7], 0)), kf_spsi=math.sqrt(max(c[35], 0)))

    def on_gps(self, m):
        self.d.update(gps_x=m.point.x, gps_y=m.point.y)
        self.gps_new = True

    def on_innov(self, m):
        self.d['gps_nis'] = m.data[2]
        self.nis_new = True

    def write(self):
        if math.isnan(self.d['gt_x']):
            return
        self.d['t'] = self.get_clock().now().nanoseconds * 1e-9
        row = dict(self.d)
        if not self.gps_new:
            row['gps_x'] = row['gps_y'] = math.nan
        if not self.nis_new:
            row['gps_nis'] = math.nan
        self.gps_new = self.nis_new = False
        self.w.writerow([row[c] for c in COLUMNS])
        self.f.flush()


def main():
    rclpy.init()
    node = Logger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.f.close()


if __name__ == '__main__':
    main()
