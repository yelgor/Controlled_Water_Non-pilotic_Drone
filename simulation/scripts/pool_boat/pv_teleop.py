#!/usr/bin/env python3
"""Пульт катера з клавіатури - як стіки TX12: газ 0..1 (CH3) і кермо -1..1 (CH1, різниця тяги).

    w / s  (↑ / ↓)  - газ більше / менше, крок 0.05
    a / d  (← / →)  - кермо вліво / вправо, крок 0.1
    x               - кермо по центру -> на газі катер ТРИМАЄ КУРС (HOLD_ALWAYS, як у прошивці)
    space           - стоп (газ 0, кермо по центру)
    h               - кнопка повернення: катер сам їде до точки старту по GPS (mode:=manual)
    q               - вихід
Працює і в українській розкладці (ц/і/ф/в/ч/р/й). Публікує /pool_boat/rc/throttle, /pool_boat/rc/steer, /pool_boat/cmd/rth.
"""
import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64

KEYS = {
    'w': 'up', 'ц': 'up', '\x1b[A': 'up',
    's': 'down', 'і': 'down', 'ы': 'down', '\x1b[B': 'down',
    'a': 'left', 'ф': 'left', '\x1b[D': 'left',
    'd': 'right', 'в': 'right', '\x1b[C': 'right',
    'x': 'center', 'ч': 'center',
    ' ': 'stop',
    'h': 'home', 'р': 'home',
    'q': 'quit', 'й': 'quit',
}


class Teleop(Node):
    def __init__(self):
        super().__init__('pool_boat_teleop')
        self.pub_thr = self.create_publisher(Float64, '/pool_boat/rc/throttle', 10)
        self.pub_steer = self.create_publisher(Float64, '/pool_boat/rc/steer', 10)
        self.pub_rth = self.create_publisher(Bool, '/pool_boat/cmd/rth', 10)
        self.throttle = self.steer = 0.0

    def command(self, cmd):
        if cmd == 'up':
            self.throttle = min(1.0, self.throttle + 0.05)
        elif cmd == 'down':
            self.throttle = max(0.0, self.throttle - 0.05)
        elif cmd == 'left':
            self.steer = min(1.0, self.steer + 0.1)
        elif cmd == 'right':
            self.steer = max(-1.0, self.steer - 0.1)
        elif cmd == 'center':
            self.steer = 0.0
        elif cmd == 'stop':
            self.throttle = self.steer = 0.0
        elif cmd == 'home':
            self.pub_rth.publish(Bool(data=True))
            print('\nповернення додому - керування передано автопілоту')

    def publish(self):
        self.pub_thr.publish(Float64(data=self.throttle))
        self.pub_steer.publish(Float64(data=self.steer))
        hold = '  УТРИМАННЯ КУРСУ' if self.throttle > 0 and abs(self.steer) < 0.05 else '                 '
        print(f'\rгаз={self.throttle:.2f}  кермо={self.steer:+.1f}{hold}', end='', flush=True)


def read_key():
    key = sys.stdin.read(1)
    if key == '\x1b' and select.select([sys.stdin], [], [], 0.01)[0]:
        key += sys.stdin.read(2)
    return key


def main():
    rclpy.init()
    node = Teleop()
    settings = termios.tcgetattr(sys.stdin)
    print(__doc__)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            if select.select([sys.stdin], [], [], 0.1)[0]:
                cmd = KEYS.get(read_key())
                if cmd == 'quit':
                    break
                node.command(cmd)
            node.publish()
            rclpy.spin_once(node, timeout_sec=0)
    finally:
        node.throttle = node.steer = 0.0
        node.publish()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        print()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
