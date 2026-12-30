#!/usr/bin/env python3
"""Жива карта для RViz: що "бачить" катер (GPS, EKF) проти того, де він насправді.

    /pool_boat/viz/path_gt   Path         справжній шлях (з Gazebo)
    /pool_boat/viz/path_kf   Path         де катер себе вважає (EKF: IMU + GPS)
    /pool_boat/viz/markers   MarkerArray  точки GPS, маршрут, дім, корпус, 2σ EKF, табличка зі станом
Кадр - odom (x - схід, y - північ).
"""
import math
import os
import sys

import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import ColorRGBA, Float64, Float64MultiArray
from visualization_msgs.msg import Marker, MarkerArray

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from pv_model import yaw_from_quat  # noqa: E402

MESH = 'file://' + os.path.join(os.path.dirname(os.path.dirname(HERE)), 'models', 'pool_boat', 'meshes', 'pool_boat.stl')
PHASES = ['очікування (EKF сходиться)', 'маршрут "туди"', 'ПОВЕРНЕННЯ ДОДОМУ по GPS', 'вдома', 'ручне керування',
          'розворот 180°', 'повернення за записом', 'прямо']


def rgba(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


class Viz(Node):
    def __init__(self):
        super().__init__('pool_boat_viz')
        self.gt = self.kf = None
        self.path_gt, self.path_kf = Path(), Path()
        self.path_gt.header.frame_id = self.path_kf.header.frame_id = 'odom'
        self.gps = []
        self.segs = []
        self.phase = 0
        self.home = None
        self.gps_ok = 1.0
        self.motors = (0.0, 0.0)
        self.n = 0
        sub = self.create_subscription
        sub(Odometry, '/pool_boat/odom_gt', lambda m: setattr(self, 'gt', m), 10)
        sub(Odometry, '/pool_boat/odom_kf', lambda m: setattr(self, 'kf', m), 10)
        sub(PointStamped, '/pool_boat/meas/gps', lambda m: self.gps.append(Point(x=m.point.x, y=m.point.y, z=0.05)), 10)
        sub(Float64, '/pool_boat/meas/gps_ok', lambda m: setattr(self, 'gps_ok', m.data), 10)
        sub(Float64MultiArray, '/pool_boat/ctrl/debug', self.on_dbg, 10)
        sub(Float64MultiArray, '/pool_boat/cmd/motors', lambda m: setattr(self, 'motors', (m.data[0], m.data[1])), 10)
        self.pub_gt = self.create_publisher(Path, '/pool_boat/viz/path_gt', 10)
        self.pub_kf = self.create_publisher(Path, '/pool_boat/viz/path_kf', 10)
        self.pub_m = self.create_publisher(MarkerArray, '/pool_boat/viz/markers', 10)
        self.create_timer(0.1, self.step)

    def on_dbg(self, m):
        phase = int(m.data[10]) if not math.isnan(m.data[10]) else 0
        if self.phase == 0 and phase != 0 and self.kf is not None:
            p = self.kf.pose.pose.position
            self.home = (p.x, p.y)
        self.phase = phase
        seg = tuple(round(v, 2) for v in m.data[6:10])
        if not any(math.isnan(v) for v in seg) and seg not in self.segs:
            self.segs.append(seg)

    def pose(self, odom):
        ps = PoseStamped()
        ps.header.frame_id = 'odom'
        ps.pose = odom.pose.pose
        return ps

    def marker(self, mid, mtype, ns, color, scale=(0.1, 0.1, 0.1)):
        mk = Marker()
        mk.header.frame_id = 'odom'
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns, mk.id, mk.type, mk.action = ns, mid, mtype, Marker.ADD
        mk.color = color
        mk.scale.x, mk.scale.y, mk.scale.z = map(float, scale)
        mk.pose.orientation.w = 1.0
        return mk

    def step(self):
        if self.gt is None:
            return
        self.n += 1
        if self.n % 3 == 0:
            self.path_gt.poses.append(self.pose(self.gt))
            if self.kf is not None:
                self.path_kf.poses.append(self.pose(self.kf))
        self.pub_gt.publish(self.path_gt)
        self.pub_kf.publish(self.path_kf)

        ms = MarkerArray()
        gps = self.marker(0, Marker.SPHERE_LIST, 'gps', rgba(0.95, 0.75, 0.1, 0.8), (0.35, 0.35, 0.35))
        gps.points = self.gps
        ms.markers.append(gps)

        route = self.marker(1, Marker.LINE_LIST, 'route', rgba(0.6, 0.6, 0.6, 0.8), (0.08, 0, 0))
        for ax, ay, bx, by in self.segs:
            route.points += [Point(x=float(ax), y=float(ay), z=0.02), Point(x=float(bx), y=float(by), z=0.02)]
        ms.markers.append(route)

        if self.home:
            home = self.marker(2, Marker.CYLINDER, 'home', rgba(0.9, 0.15, 0.15, 0.6), (3.0, 3.0, 0.05))
            home.pose.position.x, home.pose.position.y = self.home
            ms.markers.append(home)

        g = self.gt.pose.pose
        boat = self.marker(3, Marker.MESH_RESOURCE, 'boat', rgba(0.95, 0.6, 0.15), (0.004, 0.004, 0.004))
        boat.mesh_resource = MESH
        # меш у мм, ніс по +Y STL: повертаємо на -90° і зсуваємо центр (550, 372.5) мм, збільшено x4 для карти
        yaw = yaw_from_quat(g.orientation) - math.pi / 2
        cx, cy = 0.550 * 4, 0.3725 * 4
        boat.pose.position.x = g.position.x - (math.cos(yaw) * cx - math.sin(yaw) * cy)
        boat.pose.position.y = g.position.y - (math.sin(yaw) * cx + math.cos(yaw) * cy)
        boat.pose.orientation.z, boat.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        ms.markers.append(boat)

        if self.kf is not None:
            k = self.kf.pose.pose
            arrow = self.marker(4, Marker.ARROW, 'ekf', rgba(0.15, 0.45, 0.95), (1.5, 0.25, 0.25))
            arrow.pose = k
            arrow.pose.position.z = 0.3
            ms.markers.append(arrow)
            c = self.kf.pose.covariance
            s2 = 2 * math.sqrt(max(c[0], 0) + max(c[7], 0))
            ell = self.marker(5, Marker.CYLINDER, 'ekf_2sigma', rgba(0.15, 0.45, 0.95, 0.15), (2 * s2, 2 * s2, 0.02))
            ell.pose.position = k.position
            ms.markers.append(ell)
            err = math.hypot(k.position.x - g.position.x, k.position.y - g.position.y)
        else:
            err = float('nan')

        txt = self.marker(6, Marker.TEXT_VIEW_FACING, 'status', rgba(1, 1, 1), (0, 0, 1.2))
        txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = g.position.x, g.position.y + 4, 2.0
        lines = [PHASES[self.phase] if 0 <= self.phase < len(PHASES) else '',
                 f'швидкість {self.gt.twist.twist.linear.x:.2f} м/с   мотори L {self.motors[0]:.2f} R {self.motors[1]:.2f}',
                 f'EKF помиляється на {err:.1f} м' + ('' if self.gps_ok > 0.5 else '   GPS НЕМАЄ')]
        if self.home:
            lines.append(f'до дому {math.hypot(g.position.x - self.home[0], g.position.y - self.home[1]):.1f} м')
        txt.text = '\n'.join(lines)
        ms.markers.append(txt)
        self.pub_m.publish(ms)


def main():
    rclpy.init()
    try:
        rclpy.spin(Viz())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
