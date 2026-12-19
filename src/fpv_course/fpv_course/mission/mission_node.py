"""Вузол місії: машина станів (каркас з лабораторної роботи 2) + планування й рух.

Логіка кожного стану - в окремому обробнику (handlers/), вузол зберігає
спільні дані, підписки, клієнти сервісів і допоміжні методи.
"""
from __future__ import annotations

import math
import time

import numpy as np
from typing import Optional, Tuple

from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import QoSProfile
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

from ..core.follower import FollowerConfig, PathFollower
from ..core.grid import GridMap
from ..core.metrics import MissionMetrics
from ..core.pipeline import PlannedPath, PlanningConfig, path_is_free, plan_to_goal
from ..core.planners import AStarPlanner
from ..core.route import RouteProgress, absolute_targets
from .frames import FrameConverter
from .handlers import HANDLERS
from .recorder import MissionRecorder
from .states import AIRBORNE_STATES, MissionState

PARAMETERS = {
    'route_dx': [5.1, 5.9, 8.2, 5.9, 5.1],
    'route_dy': [0.8, 1.4, 0.5, -0.4, -1.4],
    'goal_tolerance': 0.20,
    'arrival_radius': 0.08,
    'planner_heuristic': 'diagonal',
    'planner_connectivity': 8,
    'planner_weight': 1.0,
    'safety_margin': 0.8,
    'smoothing': 'until_stable',
    'occupied_threshold': 65,
    'unknown_as_obstacle': False,
    'unknown_penalty': 0.3,
    'start_release_radius': 0.5,
    'goal_release_radius': 0.3,
    'replan_check_tolerance': 0.15,
    'takeoff_altitude': 1.5,
    'max_speed': 0.8,
    'speed_gain': 0.5,
    'min_speed': 0.15,
    'switch_radius': 0.15,
    'hold_time': 2.0,
    'control_period': 0.1,
    'data_timeout': 2.0,
    'replan_timeout': 10.0,
    'takeoff_timeout': 60.0,
    'segment_timeout': 180.0,
    'mission_timeout': 900.0,
    'close_obstacle_grace': 3.0,
    'map_frame': 'map',
    'experiment_id': 'base_m0.8',
    'experiment_tag': '',
    'results_dir': 'results',
}


class MissionNode(Node):
    GUIDED_MODE = 4
    LAND_MODE = 9

    def __init__(self) -> None:
        super().__init__('mission')
        for name, default in PARAMETERS.items():
            self.declare_parameter(name, default)
        self.p = {name: self.get_parameter(name).value for name in PARAMETERS}
        p = self.p
        if p['experiment_tag']:        # напр. margin_0.8_static_dynamic
            p['experiment_id'] = f"{p['experiment_id']}_{p['experiment_tag']}"

        self.state = MissionState.WAITING_FOR_SYSTEM
        self.state_entered_at = time.monotonic()
        self.request_in_progress = False

        # дані з топіків
        self.status: Optional[Status] = None
        self.status_received_at: Optional[float] = None
        self.odometry: Optional[Odometry] = None
        self.grid: Optional[GridMap] = None
        self.map_version = 0
        self.checked_map_version = 0
        self.min_distance: Optional[float] = None
        self.obstacle_too_close = False
        self.data_ok = False
        self.data_ok_received_at: Optional[float] = None

        # місія
        self.armed_at: Optional[float] = None
        self.start_xy: Optional[Tuple[float, float]] = None
        self.start_z = 0.0
        self.route: Optional[RouteProgress] = None
        self.mission_started_at: Optional[float] = None
        self.segment_started_at: Optional[float] = None
        self.plan_attempt_started_at: Optional[float] = None
        self.last_plan_try = 0.0
        self.replanning = False
        self.last_close_replan = -1e9
        self.reached_altitude_at: Optional[float] = None
        self.hold_started_at: Optional[float] = None
        self.failsafe_started_at: Optional[float] = None
        self.path_tf = (0.0, 0.0, 0.0)
        self.plan_started_at = 0.0

        self.planner = AStarPlanner(p['planner_heuristic'], p['planner_connectivity'],
                                    p['planner_weight'])
        self.planning_cfg = PlanningConfig(
            safety_margin=p['safety_margin'], occupied_threshold=p['occupied_threshold'],
            unknown_as_obstacle=p['unknown_as_obstacle'], unknown_penalty=p['unknown_penalty'],
            start_release_radius=p['start_release_radius'],
            goal_release_radius=p['goal_release_radius'], smoothing=p['smoothing'])
        self.follower = PathFollower(FollowerConfig(
            max_speed=p['max_speed'], gain=p['speed_gain'], min_speed=p['min_speed'],
            switch_radius=p['switch_radius']))
        self.metrics = MissionMetrics(experiment_id=p['experiment_id'],
                                      safety_margin=p['safety_margin'])
        self.recorder = MissionRecorder(p['results_dir'], p['experiment_id'])
        self.frames = FrameConverter(self, p['map_frame'])

        self.create_subscription(Status, '/ap/v1/status', self.status_callback, 10)
        self.create_subscription(Odometry, '/odometry', self.odometry_callback, 10)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, QoSProfile(depth=1))
        self.create_subscription(Float32, '/fpv/min_obstacle_distance', self.distance_callback, 10)
        self.create_subscription(Bool, '/fpv/obstacle_too_close', self.too_close_callback, 10)
        self.create_subscription(Bool, '/fpv/data_ok', self.data_ok_callback, 10)

        self.prearm_client = self.create_client(Trigger, '/ap/v1/prearm_check')
        self.mode_client = self.create_client(ModeSwitch, '/ap/v1/mode_switch')
        self.arm_client = self.create_client(ArmMotors, '/ap/v1/arm_motors')
        self.takeoff_client = self.create_client(Takeoff, '/ap/v1/experimental/takeoff')

        self.cmd_publisher = self.create_publisher(TwistStamped, '/ap/v1/cmd_vel', 10)
        self.path_publisher = self.create_publisher(Path, '/fpv/path', 10)
        self.state_publisher = self.create_publisher(String, '/fpv/mission_state', 10)

        self._last_sample = 0.0
        self.timer = self.create_timer(p['control_period'], self.control_loop)
        self.get_logger().info(
            f"Mission node started: experiment {p['experiment_id']}, "
            f"safety margin {p['safety_margin']} m, max speed {p['max_speed']} m/s")

    # ------------------------------------------------------------ callbacks
    def status_callback(self, msg: Status) -> None:
        self.status = msg
        self.status_received_at = time.monotonic()

    def odometry_callback(self, msg: Odometry) -> None:
        self.odometry = msg
        if self.state in AIRBORNE_STATES:
            self.metrics.add_position(self.position_xy())

    def map_callback(self, msg: OccupancyGrid) -> None:
        info = msg.info
        self.grid = GridMap.from_flat(msg.data, info.width, info.height, info.resolution,
                                      info.origin.position.x, info.origin.position.y)
        self.map_version += 1

    def distance_callback(self, msg: Float32) -> None:
        self.min_distance = None if math.isnan(msg.data) else float(msg.data)
        if self.state in AIRBORNE_STATES:
            self.metrics.add_range(self.min_distance)

    def too_close_callback(self, msg: Bool) -> None:
        self.obstacle_too_close = msg.data

    def data_ok_callback(self, msg: Bool) -> None:
        self.data_ok = msg.data
        self.data_ok_received_at = time.monotonic()

    # ------------------------------------------------------------ main loop
    def control_loop(self) -> None:
        if self.state in (MissionState.FINISHED, MissionState.ERROR):
            return                  # NFR-4: після завершення нічого не надсилаємо
        now = time.monotonic()
        if self.state in AIRBORNE_STATES:
            problem = self.airborne_problem(now)
            if problem:
                self.failsafe(problem)
        handler = HANDLERS.get(self.state)
        if handler is not None:
            handler.handle(self)
        if self.odometry is not None and now - self._last_sample >= 0.5:
            self._last_sample = now
            x, y = self.position_xy()
            target = self.route.index if self.route else -1
            self.recorder.trajectory(x, y, self.position_z(), self.state.name,
                                     target, self.min_distance)

    def airborne_problem(self, now: float) -> Optional[str]:
        """Загальні перевірки безпеки в повітрі (FR-12, розділ 8.5)."""
        if (self.status is not None and self.armed_at is not None
                and self.status_received_at > self.armed_at + 1.0 and not self.status.armed):
            return 'drone disarmed unexpectedly'
        if self.data_ok_received_at is None or now - self.data_ok_received_at > self.p['data_timeout']:
            return 'safety monitor is silent'
        if not self.data_ok:
            return 'critical data (odometry / LiDAR / map) lost'
        if self.mission_started_at and now - self.mission_started_at > self.p['mission_timeout']:
            return 'mission timeout'
        return None

    # ------------------------------------------------------------ helpers
    def set_state(self, state: MissionState) -> None:
        if state != self.state:
            self.get_logger().info(f'State: {self.state.name} -> {state.name}')
            self.recorder.event('state', state.name)
        self.state = state
        self.state_entered_at = time.monotonic()
        self.state_publisher.publish(String(data=state.name))

    def position_xy(self) -> Tuple[float, float]:
        p = self.odometry.pose.pose.position
        return p.x, p.y

    def position_z(self) -> float:
        return self.odometry.pose.pose.position.z

    def services_ready(self) -> bool:
        return (self.prearm_client.service_is_ready() and self.mode_client.service_is_ready()
                and self.arm_client.service_is_ready() and self.takeoff_client.service_is_ready())

    def send_velocity(self, vx: float, vy: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'          # як у ЛР2: швидкість у локальній ENU системі
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        self.cmd_publisher.publish(msg)

    def stop(self) -> None:
        self.send_velocity(0.0, 0.0)

    def call_mode_switch(self, mode: int, callback) -> None:
        self.request_in_progress = True
        request = ModeSwitch.Request()
        request.mode = mode
        future = self.mode_client.call_async(request)
        future.add_done_callback(callback)
        self.get_logger().info(f'Requesting flight mode {mode}')

    def fail(self, message: str) -> None:
        """Помилка на землі: польоту не було, просто завершуємо."""
        self.get_logger().error(message)
        self.metrics.failure_reason = message
        self.recorder.event('error', message)
        self.set_state(MissionState.ERROR)
        self.finish()

    def failsafe(self, reason: str) -> None:
        """Помилка в повітрі: зупинка і посадка (FR-12)."""
        if self.state == MissionState.FAILSAFE:
            return
        self.get_logger().error(f'FAILSAFE: {reason}')
        self.metrics.failure_reason = reason
        self.recorder.event('failsafe', reason)
        self.stop()
        self.failsafe_started_at = time.monotonic()
        self.set_state(MissionState.FAILSAFE)

    # ------------------------------------------------------------ route & planning
    def init_route(self) -> None:
        """Цілі рахуються від фактичного положення перед зльотом (формули (3)-(4))."""
        self.start_xy = self.position_xy()
        self.start_z = self.position_z()
        targets = absolute_targets(self.start_xy, self.p['route_dx'], self.p['route_dy'])
        self.route = RouteProgress(targets, self.p['goal_tolerance'])
        for i, t in enumerate(targets, 1):
            self.get_logger().info(f'Waypoint P{i}: ({t[0]:.2f}; {t[1]:.2f})')
            self.recorder.event('waypoint', f'P{i} {t[0]:.3f} {t[1]:.3f}')

    def odom_frame(self) -> str:
        return self.odometry.header.frame_id if self.odometry else ''

    def plan_to_current_target(self) -> PlannedPath:
        # час планування (таблиця 7): від наявних карти й цілі до публікації шляху
        self.plan_started_at = time.perf_counter()
        tf = self.frames.odom_to_map(self.odometry)
        start_m, goal_m = self.frames.to_map(tf, [self.position_xy(), self.route.current])
        plan = plan_to_goal(self.grid, self.planner, start_m, goal_m, self.planning_cfg)
        self.path_tf = tf
        self.recorder.event('plan_frames', f'odom_frame={self.odom_frame()} tf=({tf[0]:.3f};'
                            f'{tf[1]:.3f};{math.degrees(tf[2]):.2f}deg) start_map=({start_m[0]:.2f};'
                            f'{start_m[1]:.2f}) goal_map=({goal_m[0]:.2f};{goal_m[1]:.2f}) '
                            f'result={plan.result.message}')
        return plan

    def accept_plan(self, plan: PlannedPath) -> None:
        reason = 'replan' if self.replanning else 'initial'
        waypoints_odom = self.frames.to_odom(self.path_tf, plan.waypoints)
        self.follower.set_path(waypoints_odom)
        self.checked_map_version = self.map_version
        r = plan.result
        if plan.goal_released:
            warn = (f'P{self.route.index + 1} is closer than the safety margin to an obstacle '
                    f'on the real map; approach zone {self.p["goal_release_radius"]} m opened')
            self.get_logger().warn(warn)
            self.recorder.event('goal_released', warn)
        self.recorder.path(reason, self.route.index, plan.waypoints)
        self.publish_path(plan.waypoints)
        planning_time = time.perf_counter() - self.plan_started_at
        if not self.replanning:          # метрики початкового маршруту планувальника
            self.metrics.planned_length += plan.length
            self.metrics.planning_time += planning_time
            self.metrics.expanded_cells += r.expanded
            self.metrics.straight_moves += plan.straight_moves
            self.metrics.diagonal_moves += plan.diagonal_moves
            self.metrics.turns += plan.turns
        self.get_logger().info(
            f'{reason} path to P{self.route.index + 1}: {plan.length:.2f} m, '
            f'{len(plan.waypoints)} vertices, expanded {r.expanded}, '
            f'{planning_time * 1000:.0f} ms (A* search {r.planning_time * 1000:.0f} ms)')
        self.replanning = False

    def publish_path(self, points_map) -> None:
        msg = Path()
        msg.header.frame_id = self.p['map_frame']
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in points_map:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = self.p['takeoff_altitude']
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.path_publisher.publish(msg)

    def current_path_free(self) -> bool:
        tf = self.frames.odom_to_map(self.odometry)
        pos_m, = self.frames.to_map(tf, [self.position_xy()])
        remaining = self.frames.to_map(tf, self.follower.remaining())
        return path_is_free(self.grid, self.planning_cfg, pos_m, remaining,
                            self.p['replan_check_tolerance'])

    def request_replan(self, reason: str) -> None:
        """Розділ 8.4: зупинка, скасування застарілого шляху, нове планування."""
        self.stop()
        self.metrics.replans += 1
        self.replanning = True
        self.plan_attempt_started_at = None
        self.get_logger().warn(f'Replanning: {reason}')
        self.recorder.event('replan', reason)
        self.set_state(MissionState.PLANNING)

    # ------------------------------------------------------------ finish
    def finish(self) -> None:
        """Підсумкові метрики й журнал (викликається один раз наприкінці)."""
        m = self.metrics
        if self.mission_started_at is not None:
            m.mission_time = time.monotonic() - self.mission_started_at
        self.save_map_snapshot()
        self.compute_offline_metrics()
        m.append_csv(f"{self.p['results_dir']}/experiments.csv")
        self.recorder.event('finished', f'success={m.success}')
        self.recorder.close()
        self.get_logger().info(
            f'RESULT: success={m.success}, planned {m.planned_length:.2f} m, '
            f'flown {m.flown_distance:.2f} m, replans {m.replans}, '
            f'time {m.mission_time:.1f} s, min distance {m.min_obstacle_distance}, '
            f'max point error {m.max_point_error}')
        self.get_logger().info(f'Logs: {self.recorder.prefix}_*.csv')

    def save_map_snapshot(self) -> None:
        """Фінальна карта + дані систем координат для аналізу й рисунків записки."""
        if self.grid is None:
            return
        try:
            frame = self.odom_frame()
            tf = self.frames.odom_to_map(self.odometry)
            targets = np.array(self.route.targets if self.route else [], dtype=float)
            np.savez_compressed(
                self.recorder.prefix + '_map.npz', data=self.grid.data,
                resolution=self.grid.resolution, origin_x=self.grid.origin_x,
                origin_y=self.grid.origin_y, odom_frame=frame,
                tf_odom_to_map=np.array(tf), targets_odom=targets,
                start_odom=np.array(self.start_xy or (0.0, 0.0)))
            self.get_logger().info(
                f'Map saved: {self.recorder.prefix}_map.npz (odometry frame "{frame}", '
                f'TF odom->map ({tf[0]:.3f}; {tf[1]:.3f}; yaw {math.degrees(tf[2]):.2f} deg))')
        except Exception as error:
            self.get_logger().warn(f'Map snapshot failed: {error}')

    def compute_offline_metrics(self) -> None:
        """Повний маршрут на фінальній карті: порівнянні дані для експериментів."""
        if self.grid is None or self.start_xy is None or self.route is None:
            return
        try:
            tf = self.frames.odom_to_map(self.odometry)
            pts = self.frames.to_map(tf, [self.start_xy] + list(self.route.targets))
            length = expanded = 0
            spent = 0.0
            for a, b in zip(pts, pts[1:]):
                t0 = time.perf_counter()
                plan = plan_to_goal(self.grid, self.planner, a, b, self.planning_cfg)
                spent += time.perf_counter() - t0
                if not plan.result.success:
                    self.get_logger().warn(f'Offline plan failed: {plan.result.message}')
                    return
                length += plan.length
                expanded += plan.result.expanded
            self.metrics.offline_length = length
            self.metrics.offline_expanded = expanded
            self.metrics.offline_planning_time = spent
        except Exception as error:      # метрика допоміжна, не повинна зривати завершення
            self.get_logger().warn(f'Offline metrics failed: {error}')
