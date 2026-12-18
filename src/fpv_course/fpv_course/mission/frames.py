"""Перетворення координат між системою одометрії ArduPilot і картою Cartographer."""
from __future__ import annotations

from typing import List, Sequence

import rclpy
from tf2_ros import Buffer, TransformException, TransformListener

from ..core.grid import Point
from ..core.transforms import (IDENTITY, Transform2D, apply, apply_inverse,
                               odom_to_map_from_poses, yaw_from_quaternion)


class FrameConverter:
    def __init__(self, node, map_frame: str = 'map') -> None:
        self.node = node
        self.map_frame = map_frame
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        self._warned = False

    def odom_to_map(self, odometry) -> Transform2D:
        """Трансформація з одометрії ArduPilot у карту Cartographer (або тотожна)."""
        if odometry is None:
            return IDENTITY
        base_frame = odometry.child_frame_id or 'base_link'
        try:
            t = self.buffer.lookup_transform(self.map_frame, base_frame, rclpy.time.Time())
        except TransformException as error:
            if not self._warned:
                self.node.get_logger().warn(
                    f'TF {self.map_frame} <- {base_frame} unavailable ({error}); '
                    'using identity transform')
                self._warned = True
            return IDENTITY
        q = t.transform.rotation
        map_base = (t.transform.translation.x, t.transform.translation.y,
                    yaw_from_quaternion(q.x, q.y, q.z, q.w))
        p = odometry.pose.pose
        o = p.orientation
        odom_base = (p.position.x, p.position.y, yaw_from_quaternion(o.x, o.y, o.z, o.w))
        return odom_to_map_from_poses(map_base, odom_base)

    @staticmethod
    def to_map(tf: Transform2D, points: Sequence[Point]) -> List[Point]:
        return [apply(tf, p) for p in points]

    @staticmethod
    def to_odom(tf: Transform2D, points: Sequence[Point]) -> List[Point]:
        return [apply_inverse(tf, p) for p in points]
