#!/usr/bin/env python3
"""Динамічна перешкода (сценарій Т4): з'являється під час польоту, попереду дрона.

Скрипт стежить за /odometry і, коли дрон опиняється біля точки-тригера,
додає в Gazebo стовп у заданій точці (через scripts/spawn_obstacle.sh).
За замовчуванням: тригер - верх коридору біля (-7,5; 7,6), де дрон розвертається
вниз до P3; перешкода - (-7,5; 3,0), тобто приблизно за 4,6 м попереду дрона,
на його шляху, не на стіні й не на дроні. Обхід існує для відступів 0,7-0,9 м.

Використання (симуляція має працювати, середовище підключене):
    python3 scripts/dynamic_obstacle.py
    python3 scripts/dynamic_obstacle.py --x -7.5 --y 3.0 --trigger-x -7.5 --trigger-y 7.6
"""
import argparse
import math
import os
import subprocess

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))


class DynamicObstacle(Node):
    def __init__(self, args):
        super().__init__('dynamic_obstacle')
        self.args = args
        self.done = False
        self.create_subscription(Odometry, '/odometry', self.on_odometry, 10)
        self.get_logger().info(
            f'Waiting for the drone near ({args.trigger_x}; {args.trigger_y}) to place '
            f'obstacle "{args.name}" at ({args.x}; {args.y})')

    def on_odometry(self, msg):
        if self.done:
            return
        p = msg.pose.pose.position
        if math.hypot(p.x - self.args.trigger_x, p.y - self.args.trigger_y) > self.args.radius:
            return
        distance = math.hypot(p.x - self.args.x, p.y - self.args.y)
        if distance < self.args.min_distance:
            self.get_logger().error(f'Drone is only {distance:.2f} m from the obstacle point, skipping')
            self.done = True
            return
        self.done = True
        self.get_logger().info(
            f'Drone at ({p.x:.2f}; {p.y:.2f}), {distance:.2f} m from the obstacle - spawning')
        subprocess.run([os.path.join(SCRIPT_DIR, 'spawn_obstacle.sh'), self.args.name,
                        str(self.args.x), str(self.args.y), str(self.args.size)], check=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--x', type=float, default=-7.5)
    parser.add_argument('--y', type=float, default=3.0)
    parser.add_argument('--size', type=float, default=0.4)
    parser.add_argument('--name', default='dynamic_obstacle')
    parser.add_argument('--trigger-x', type=float, default=-7.5)
    parser.add_argument('--trigger-y', type=float, default=7.6)
    parser.add_argument('--radius', type=float, default=0.6, help='радіус зони тригера, м')
    parser.add_argument('--min-distance', type=float, default=2.0,
                        help='мінімальна відстань від дрона до перешкоди в момент появи, м')
    args = parser.parse_args()

    rclpy.init()
    node = DynamicObstacle(args)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
