#!/usr/bin/env python3
"""Діагностика карти Cartographer: що навколо кожної контрольної точки.

Запуск (симуляція й Cartographer мають працювати):
    source setup.sh && python3 scripts/inspect_map.py
Зберігає карту в results/map_snapshot.npz і друкує для кожної точки
відстань до найближчої зайнятої клітини.
"""
import math
import os

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile
from tf2_ros import Buffer, TransformListener

DX = [5.1, 5.9, 8.2, 5.9, 5.1]
DY = [0.8, 1.4, 0.5, -0.4, -1.4]


class Inspector(Node):
    def __init__(self):
        super().__init__('map_inspector')
        self.map = None
        self.odom = None
        self.create_subscription(OccupancyGrid, '/map', self.on_map, QoSProfile(depth=1))
        self.create_subscription(Odometry, '/odometry', self.on_odom, 10)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def on_map(self, msg):
        self.map = msg

    def on_odom(self, msg):
        self.odom = msg


def main():
    rclpy.init()
    node = Inspector()
    for _ in range(300):
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.map is not None and node.odom is not None:
            break
    if node.map is None or node.odom is None:
        print(f'Немає даних: /map={node.map is not None}, /odometry={node.odom is not None}. '
              'Перевірте: ros2 topic list | grep -E "map|odometry"')
        return
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.1)

    info = node.map.info
    data = np.array(node.map.data, dtype=np.int16).reshape(info.height, info.width)
    res, ox, oy = info.resolution, info.origin.position.x, info.origin.position.y
    os.makedirs('results', exist_ok=True)
    np.savez_compressed('results/map_snapshot.npz', data=data, resolution=res, origin_x=ox, origin_y=oy)

    frame = node.odom.header.frame_id
    p = node.odom.pose.pose.position
    print(f'odometry frame_id: "{frame}", child: "{node.odom.child_frame_id}", position ({p.x:.2f}; {p.y:.2f})')
    print(f'map: {info.width}x{info.height}, res {res}, origin ({ox:.2f}; {oy:.2f}), '
          f'orientation w={info.origin.orientation.w:.3f} z={info.origin.orientation.z:.3f}')
    for target in [frame, 'odom', 'base_link']:
        try:
            t = node.buffer.lookup_transform('map', target, rclpy.time.Time())
            tr, q = t.transform.translation, t.transform.rotation
            yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
            print(f'TF map <- {target}: ({tr.x:.3f}; {tr.y:.3f}), yaw {yaw:.2f} deg')
        except Exception as error:
            print(f'TF map <- {target}: недоступна ({type(error).__name__})')

    values, counts = np.unique(data, return_counts=True)
    print('значення клітин (значення:кількість):',
          ', '.join(f'{v}:{c}' for v, c in zip(values, counts) if c > 50))

    occ_r, occ_c = np.nonzero(data >= 65)
    occ_x = ox + (occ_c + 0.5) * res
    occ_y = oy + (occ_r + 0.5) * res
    for i, (dx, dy) in enumerate(zip(DX, DY), 1):
        x, y = -dx, -dy
        col, row = int(math.floor((x - ox) / res)), int(math.floor((y - oy) / res))
        inside = 0 <= row < info.height and 0 <= col < info.width
        val = data[row, col] if inside else 'поза картою'
        d = np.hypot(occ_x - x, occ_y - y)
        k = int(np.argmin(d))
        print(f'P{i} ({x:.2f}; {y:.2f}): клітина={val}, найближча зайнята '
              f'{d[k]:.2f} м у ({occ_x[k]:.2f}; {occ_y[k]:.2f}), '
              f'зайнятих у радіусі 0,8 м: {int((d <= 0.8).sum())}')
    print('Карту збережено: results/map_snapshot.npz')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
