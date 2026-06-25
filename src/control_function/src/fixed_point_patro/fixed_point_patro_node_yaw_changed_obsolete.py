#!/usr/bin/env python3
"""
fixed_point_patro_node_yaw_changed.py

基于 fixed_point_patro_node.py 派生,**到达巡检点后、调头 3 秒再发新点 goal 给 EGO**。

行为差异(相对原版):
- 原版: 到达 -> OBSERVE (dwell 3s) -> 切下一点 -> 直接发 EGO goal
- 本版: 到达 -> OBSERVE (dwell 3s) -> 切下一点 -> **调头对准下一点 3s** -> 再发 EGO goal
- 总等待: dwell(3s) + yaw_align(3s) = 6s/点
- yaw 对齐通过 /control_function/guided_hold_pose 推送,非阻塞 timer 实现
- 调头期间忽略 /planning/pos_cmd 缓存,避免 EGO 旧轨迹污染 planner_start 触发

行为差异(相对原版 v2):
- 原版: 到达 -> OBSERVE (dwell 3s) -> 切下一点 -> 直接发 EGO goal
- 本版: 到达 -> OBSERVE (dwell 3s) -> 切下一点 -> **分段调头对准下一点** -> 再发 EGO goal
- 调头: 冻结 hold 位置(x/y/z 不变),每次步进 yaw_align_step_deg 度(默认 5)
- 调头退出: |当前 yaw - 目标 yaw| < yaw_align_tolerance_deg 时退出,或 yaw_align_wait_sec 超时

新增参数:
- yaw_align_enabled (bool, default True): 启用 yaw 对齐
- yaw_align_wait_sec (float, default 8.0): 调头最大等待秒数(超时强制退出)
- yaw_align_step_deg (float, default 5.0): 每次 patrol_loop 步进的 yaw 角度(度),0.2s 一次
- yaw_align_tolerance_deg (float, default 8.0): 判定对准的容忍度(度),小于此值认为调头完成

启动(推荐调参):
  ros2 run control_function fixed_point_patro_node_yaw_changed --ros-args \
    -p inspection_altitude:=1.0 \
    -p goal_publish_before_planner_start_count:=1 \
    -p yaw_align_enabled:=true \
    -p yaw_align_wait_sec:=8.0 \
    -p yaw_align_step_deg:=3.0 \
    -p yaw_align_tolerance_deg:=10.0

注意: flight_control_node 必须 -p use_planner_yaw:=false,否则 EGO 的 cmd.yaw 会覆盖对齐结果
"""
import math
from dataclasses import dataclass
from enum import Enum, auto
from typing import List, Optional

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import String


class PatrolState(Enum):
    IDLE = auto()
    READY = auto()
    TAKEOFF = auto()
    TRANSIT = auto()
    OBSERVE = auto()
    PAUSED = auto()
    RETURNING = auto()
    COMPLETED = auto()
    ABORTED = auto()


@dataclass
class PatrolPoint:
    id: int
    x: float
    y: float
    z: float
    visited: bool = False
    skipped: bool = False
    observed: bool = False


class FixedPointPatroNode(Node):
    def __init__(self):
        super().__init__('fixed_point_patro_node')

        self.declare_parameter('inspection_altitude', 3.0)
        self.declare_parameter('dwell_time_sec', 6.0)
        self.declare_parameter('scan_yaw_step_deg', 90.0)
        self.declare_parameter('scan_hold_sec', 1.5)
        self.declare_parameter('arrival_tolerance', 0.8)
        self.declare_parameter('finish_action', 'hover')
        self.declare_parameter('auto_takeoff', True)
        self.declare_parameter('start_delay_sec', 0.0)
        self.declare_parameter('ego_goal_topic', '/move_base_simple/goal')
        self.declare_parameter('input_goal_topic', '/control_function/fixed_point_patro/add_point')
        self.declare_parameter('goal_publish_before_planner_start_count', 5)
        self.declare_parameter('debug_ground_mode', False)
        self.declare_parameter('ego_goal_frame', 'world')
        # R1: guided_hold_pose 单独参数化(flight_control 走 map 链路,不要绑 EGO world)
        self.declare_parameter('guided_hold_frame', 'map')
        self.declare_parameter('yaw_align_enabled', True)
        self.declare_parameter('yaw_align_wait_sec', 8.0)
        self.declare_parameter('yaw_align_step_deg', 5.0)
        self.declare_parameter('yaw_align_tolerance_deg', 8.0)

        self.inspection_altitude = float(self.get_parameter('inspection_altitude').value)
        self.dwell_time_sec = float(self.get_parameter('dwell_time_sec').value)
        self.scan_yaw_step_deg = float(self.get_parameter('scan_yaw_step_deg').value)
        self.scan_hold_sec = float(self.get_parameter('scan_hold_sec').value)
        self.arrival_tolerance = float(self.get_parameter('arrival_tolerance').value)
        self.finish_action = str(self.get_parameter('finish_action').value).lower()
        self.auto_takeoff = bool(self.get_parameter('auto_takeoff').value)
        self.start_delay_sec = float(self.get_parameter('start_delay_sec').value)
        self.ego_goal_topic = str(self.get_parameter('ego_goal_topic').value)
        self.input_goal_topic = str(self.get_parameter('input_goal_topic').value)
        self.goal_publish_before_planner_start_count = int(self.get_parameter('goal_publish_before_planner_start_count').value)
        self.debug_ground_mode = bool(self.get_parameter('debug_ground_mode').value)
        self.ego_goal_frame = str(self.get_parameter('ego_goal_frame').value)
        self.yaw_align_enabled = bool(self.get_parameter('yaw_align_enabled').value)
        self.yaw_align_wait_sec = float(self.get_parameter('yaw_align_wait_sec').value)
        self.yaw_align_step_rad = math.radians(float(self.get_parameter('yaw_align_step_deg').value))
        self.yaw_align_tolerance_rad = math.radians(float(self.get_parameter('yaw_align_tolerance_deg').value))

        self.points: List[PatrolPoint] = []
        self.state = PatrolState.IDLE
        self.current_index = 0
        self.current_position = None
        # V2-yaw-step: cache odom orientation for yaw alignment
        self.current_orientation = None
        self.current_flight_state = 'UNKNOWN'
        self.current_control_source = 'UNKNOWN'
        self.planner_flag = 'NO_PLANNER'

        self.scan_yaw_sequence = self._build_scan_sequence()
        self.current_scan_index = 0
        self.observe_stage_started_at = None
        self.scan_hold_started_at = None
        self.state_started_at = None
        self.last_pause_state: Optional[PatrolState] = None
        self.paused_started_at = None
        self.last_patrol_mission_state: PatrolState = PatrolState.IDLE
        self.planner_start_sent_for_current_point = False
        self.goal_publish_count_for_current_point = 0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.mission_cmd_pub = self.create_publisher(String, '/control_function/mission_command', 10)
        self.guided_hold_pose_pub = self.create_publisher(PoseStamped, '/control_function/guided_hold_pose', 10)
        self.status_pub = self.create_publisher(String, '/control_function/fixed_point_patro/status', 10)

        self.create_subscription(PoseStamped, self.input_goal_topic, self.add_point_callback, qos)
        self.create_subscription(String, '/control_function/fixed_point_patro/command', self.command_callback, qos)
        self.create_subscription(Odometry, '/Odometry', self.odom_callback, qos)
        # V2: subscribe to EGO pos_cmd to know when first valid cmd arrives
        self._latest_pos_cmd_received_at = None
        self._yaw_align_started_at = None
        self._yaw_align_target_yaw = None
        # V2-yaw-step: hold frozen x/y/z during yaw alignment
        self._yaw_align_hold_x = None
        self._yaw_align_hold_y = None
        self._yaw_align_hold_z = None
        self.create_subscription(
            PositionCommand, '/planning/pos_cmd', self._pos_cmd_seen_callback, qos)

        # V2: TRANSIT-phase goal-gate state
        # - 累计发 5 次 goal 后停止发送,避免持续重规划
        # - 等 EGO 至少出 1 帧 pos_cmd 再发 planner_start
        self._goal_publish_phase_active = False
        # V2-yaw: 接到 goal_publish_before_planner_start_count 参数,允许启动时覆盖
        self._goal_publish_target_count = self.goal_publish_before_planner_start_count
        self._planner_start_pending = False
        self._latest_pos_cmd_received_at = None
        self.create_subscription(String, '/control_function/flight_state', self.flight_state_callback, qos)

        self.create_timer(0.2, self.patrol_loop)
        self.create_timer(1.0, self.publish_status)

        self.get_logger().info('FixedPointPatroNode started')

    def _build_scan_sequence(self) -> List[float]:
        step = max(1.0, self.scan_yaw_step_deg)
        count = max(1, int(round(360.0 / step)))
        return [math.radians(i * step) for i in range(count)]

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _set_state(self, new_state: PatrolState):
        if self.state != new_state:
            old_state = self.state
            self.get_logger().info(f'Patrol state: {old_state.name} -> {new_state.name}')
            self.last_patrol_mission_state = old_state
            self.state = new_state
            self.state_started_at = self._now_sec()

            # V2: delegate goal-gate reset to _start_transit_phase()
            if new_state == PatrolState.TRANSIT:
                self._start_transit_phase()

    def add_point_callback(self, msg: PoseStamped):
        x = float(msg.pose.position.x)
        y = float(msg.pose.position.y)
        z = float(msg.pose.position.z)
        if not all(math.isfinite(v) for v in [x, y, z]):
            self.get_logger().warn('Ignored invalid patrol point')
            return

        point_z = z if abs(z) > 1e-6 else self.inspection_altitude
        point = PatrolPoint(id=len(self.points), x=x, y=y, z=point_z)
        self.points.append(point)

        if self.state == PatrolState.IDLE:
            self._set_state(PatrolState.READY)

        z_source = 'rviz' if abs(z) > 1e-6 else 'inspection_altitude'
        self.get_logger().warn(
            f'RX RVIZ GOAL | raw_z={z:.2f} | used_z={point_z:.2f} | z_source={z_source} | '
            f'p=({point.x:.2f},{point.y:.2f},{point.z:.2f}) | frame={msg.header.frame_id}')
        self.get_logger().info(
            f'Added patrol point #{point.id}: ({point.x:.2f}, {point.y:.2f}, {point.z:.2f})')

    def command_callback(self, msg: String):
        command = msg.data.strip().lower()
        self.get_logger().info(f'Received patrol command: {command}')

        if command == 'start':
            self.start_patrol()
        elif command == 'pause':
            self.pause_patrol()
        elif command == 'resume':
            self.resume_patrol()
        elif command == 'skip':
            self.skip_current_point()
        elif command == 'stop':
            self.stop_patrol('operator_stop')
        elif command == 'clear':
            self.clear_points()
        elif command == 'rtl':
            self.stop_patrol('operator_rtl', send_rtl=True)
        elif command == 'land':
            self.stop_patrol('operator_land', send_land=True)
        else:
            self.get_logger().warn(f'Unknown patrol command: {command}')

    def odom_callback(self, msg: Odometry):
        self.current_position = msg.pose.pose.position
        # V2-yaw-step: cache orientation for yaw alignment
        self.current_orientation = msg.pose.pose.orientation

    def _pos_cmd_seen_callback(self, msg: PositionCommand):
        # V2: only cache timestamp, do NOT process cmd here
        # (flight_control_node owns setpoint publishing; we only need 'is EGO alive')
        # V2-yaw: skip during yaw alignment to avoid stale EGO trajectory polluting planner_start
        if self._yaw_align_started_at is not None:
            return
        self._latest_pos_cmd_received_at = self.get_clock().now()

    def _pos_cmd_is_fresh(self) -> bool:
        if self._latest_pos_cmd_received_at is None:
            return False
        age = (self.get_clock().now() - self._latest_pos_cmd_received_at).nanoseconds / 1e9
        return age <= 0.5

    def _start_transit_phase(self):
        # V2: called when entering TRANSIT (new patrol point)
        # Reset goal-gate state and mark phase as active
        self._goal_publish_phase_active = True
        self.planner_start_sent_for_current_point = False
        self.goal_publish_count_for_current_point = 0
        self._planner_start_pending = False
        self._latest_pos_cmd_received_at = None
        self.get_logger().warn(
            f'TRANSIT PHASE START | target_count={self._goal_publish_target_count} | '
            f'idx={self.current_index}')

    def _yaw_align_toward_next_point(self):
        # V2-yaw-step: start yaw alignment toward the next patrol point.
        # Freezes hold x/y/z at start to prevent odom jitter from moving the
        # position setpoint while the vehicle is yawing. patrol_loop top gate
        # steps yaw by yaw_align_step_rad each tick until within tolerance or timeout.
        point = self._current_point()
        if point is None or self.current_position is None:
            self.get_logger().warn('YAW ALIGN | skip (no next point or no odom)')
            return
        dx = point.x - self.current_position.x
        dy = point.y - self.current_position.y
        horiz = math.hypot(dx, dy)
        if horiz < 0.05:
            self.get_logger().warn(f'YAW ALIGN | skip (already at next point, horiz={horiz:.3f})')
            return
        target_yaw = math.atan2(dy, dx)
        self._yaw_align_target_yaw = target_yaw
        self._yaw_align_started_at = self._now_sec()
        # 冻结 hold 点(避免 odom 抖动影响位置 setpoint)
        self._yaw_align_hold_x = float(self.current_position.x)
        self._yaw_align_hold_y = float(self.current_position.y)
        self._yaw_align_hold_z = float(self.current_position.z)
        self.get_logger().warn(
            f'YAW ALIGN START | next=({point.x:.2f},{point.y:.2f}) | '
            f'cur=({self.current_position.x:.2f},{self.current_position.y:.2f}) | '
            f'target_yaw_deg={math.degrees(target_yaw):.1f} | '
            f'step={math.degrees(self.yaw_align_step_rad):.1f}deg | '
            f'tol={math.degrees(self.yaw_align_tolerance_rad):.1f}deg | '
            f'wait={self.yaw_align_wait_sec:.1f}s')

    def _current_yaw(self) -> Optional[float]:
        # V2-yaw-step: read current yaw from cached orientation
        if not hasattr(self, 'current_orientation') or self.current_orientation is None:
            return None
        q = self.current_orientation
        if not all(math.isfinite(v) for v in [q.x, q.y, q.z, q.w]):
            return None
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _wrap_pi(self, a: float) -> float:
        # V2-yaw-step: wrap angle to [-pi, pi]
        return math.atan2(math.sin(a), math.cos(a))

    def flight_state_callback(self, msg: String):
        parts = msg.data.split('|')
        if len(parts) >= 1:
            self.current_flight_state = parts[0]
        if len(parts) >= 2:
            self.current_control_source = parts[1]
        if len(parts) >= 3:
            self.planner_flag = parts[2]

    def _publish_mission_command(self, text: str):
        msg = String()
        msg.data = text
        self.mission_cmd_pub.publish(msg)

    def _publish_guided_hold_pose(self, x: float, y: float, z: float, yaw_rad: float):
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        # V2-yaw: 跟 ego_goal_frame 保持一致 (默认 world)
        pose.header.frame_id = self.ego_goal_frame
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = float(z)
        pose.pose.orientation.z = math.sin(yaw_rad * 0.5)
        pose.pose.orientation.w = math.cos(yaw_rad * 0.5)
        self.guided_hold_pose_pub.publish(pose)

    def _current_point(self) -> Optional[PatrolPoint]:
        if self.current_index >= len(self.points):
            return None
        return self.points[self.current_index]

    def _all_points_finished(self) -> bool:
        return self.current_index >= len(self.points)

    def start_patrol(self):
        if len(self.points) == 0:
            self.get_logger().warn('Start rejected: no patrol points available')
            return

        self.current_index = 0
        for p in self.points:
            p.visited = False
            p.skipped = False
            p.observed = False
        self.current_scan_index = 0
        self.observe_stage_started_at = None
        self.scan_hold_started_at = None

        if self.debug_ground_mode:
            self.get_logger().warn(
                '[debug_ground_mode] SKIP takeoff; jumping IDLE/READY -> TRANSIT. '
                'DO NOT use this mode on real airborne vehicle.')
            self._set_state(PatrolState.TRANSIT)
        elif self.auto_takeoff and self.current_flight_state == 'DISARMED':
            self._publish_mission_command(f'takeoff:{self.inspection_altitude:.2f}')
            self._set_state(PatrolState.TAKEOFF)
            self.get_logger().info('Patrol requested takeoff before first point')
        else:
            self._set_state(PatrolState.TRANSIT)

    def pause_patrol(self):
        if self.state in [PatrolState.IDLE, PatrolState.READY, PatrolState.COMPLETED, PatrolState.ABORTED]:
            self.get_logger().warn('Pause ignored: patrol not active')
            return
        self.last_pause_state = self.state
        self.paused_started_at = self._now_sec()
        self._publish_mission_command('pause')
        self._set_state(PatrolState.PAUSED)

    def resume_patrol(self):
        if self.state != PatrolState.PAUSED:
            self.get_logger().warn('Resume ignored: patrol not paused')
            return

        paused_duration = 0.0
        if self.paused_started_at is not None:
            paused_duration = self._now_sec() - self.paused_started_at

        if self.observe_stage_started_at is not None:
            self.observe_stage_started_at += paused_duration
        if self.scan_hold_started_at is not None:
            self.scan_hold_started_at += paused_duration

        self._publish_mission_command('resume')
        resume_state = self.last_pause_state or PatrolState.TRANSIT
        self._set_state(resume_state)
        self.last_pause_state = None
        self.paused_started_at = None

    def skip_current_point(self):
        point = self._current_point()
        if point is None:
            self.get_logger().warn('Skip ignored: no active patrol point')
            return
        point.skipped = True
        point.visited = True
        point.observed = False
        self.current_index += 1
        self.current_scan_index = 0
        self.observe_stage_started_at = None
        self.scan_hold_started_at = None
        self._publish_mission_command('hover')
        if self._all_points_finished():
            self.finish_patrol()
        else:
            self._set_state(PatrolState.TRANSIT)
        self.get_logger().info(f'Skipped patrol point #{point.id}')

    def clear_points(self, force_reset_state: bool = True):
        self.points = []
        self.current_index = 0
        self.current_scan_index = 0
        self.observe_stage_started_at = None
        self.scan_hold_started_at = None
        self.last_pause_state = None
        self.paused_started_at = None
        if force_reset_state:
            if self.state not in [PatrolState.PAUSED, PatrolState.TRANSIT, PatrolState.OBSERVE, PatrolState.TAKEOFF]:
                self._set_state(PatrolState.IDLE)
        self.get_logger().info('Cleared all patrol points')

    def stop_patrol(self, reason: str, send_rtl: bool = False, send_land: bool = False):
        self.last_pause_state = None
        self.paused_started_at = None
        self._set_state(PatrolState.ABORTED)
        if send_land:
            self._publish_mission_command('land')
        elif send_rtl or self.finish_action == 'rtl':
            self._publish_mission_command('rtl')
        elif self.finish_action == 'hover':
            self._publish_mission_command('hover')
        self.get_logger().info(f'Patrol aborted: {reason}')

    def finish_patrol(self):
        self.last_pause_state = None
        self.paused_started_at = None
        self._set_state(PatrolState.COMPLETED)
        if self.finish_action == 'rtl':
            self._publish_mission_command('rtl')
        elif self.finish_action == 'land':
            self._publish_mission_command('land')
        elif self.finish_action == 'hover':
            self._publish_mission_command('hover')
        self.get_logger().info('All patrol points completed')
        self.clear_points(force_reset_state=False)

    def _distance_to_current_point(self) -> Optional[float]:
        point = self._current_point()
        if point is None or self.current_position is None:
            return None
        return math.sqrt(
            (self.current_position.x - point.x) ** 2 +
            (self.current_position.y - point.y) ** 2 +
            (self.current_position.z - point.z) ** 2)

    def _start_observation(self):
        self.current_scan_index = 0
        self.observe_stage_started_at = self._now_sec()
        self.scan_hold_started_at = None
        # Exit planner follow before starting yaw scan so we can change yaw via guided_hold_pose
        self._publish_mission_command('planner_stop')
        self._publish_mission_command('hover')
        self._set_state(PatrolState.OBSERVE)
        point = self._current_point()
        if point is not None:
            self.get_logger().warn(
                f'START OBSERVE | send planner_stop + hover | point_id={point.id} | '
                f'p=({point.x:.2f},{point.y:.2f},{point.z:.2f})')

    def _advance_to_next_point(self):
        point = self._current_point()
        if point is not None:
            point.visited = True
            point.observed = True
        self.current_index += 1
        self.current_scan_index = 0
        self.observe_stage_started_at = None
        self.scan_hold_started_at = None

        if self._all_points_finished():
            self.finish_patrol()
        else:
            # V2-yaw: align yaw toward the next point before entering TRANSIT.
            # patrol_loop top gate will hold for yaw_align_wait_sec before
            # PUBLISH EGO GOAL is allowed to run.
            if self.yaw_align_enabled:
                self._yaw_align_toward_next_point()
            self._set_state(PatrolState.TRANSIT)
            next_point = self._current_point()
            if next_point is not None:
                self.get_logger().info(
                    f'Proceeding to patrol point #{next_point.id}: '
                    f'({next_point.x:.2f}, {next_point.y:.2f}, {next_point.z:.2f})')

    def patrol_loop(self):
        # V2-yaw-step: yaw alignment gate (non-blocking, step-by-step).
        # Steps yaw by yaw_align_step_rad each tick toward target_yaw. Exits when
        # |err| < yaw_align_tolerance_rad (REACHED) or yaw_align_wait_sec elapses (TIMEOUT).
        # Hold x/y/z frozen at start to avoid odom jitter moving the position setpoint.
        if self.yaw_align_enabled and self._yaw_align_started_at is not None and self._yaw_align_target_yaw is not None:
            elapsed = self._now_sec() - self._yaw_align_started_at
            odom = self.current_position
            current_yaw = self._current_yaw()

            if odom is not None and current_yaw is not None:
                err = self._wrap_pi(self._yaw_align_target_yaw - current_yaw)
                if abs(err) < self.yaw_align_tolerance_rad:
                    self.get_logger().warn(
                        f'YAW ALIGN REACHED | err_deg={math.degrees(err):.1f} | elapsed={elapsed:.2f}s')
                    self._yaw_align_started_at = None
                    self._yaw_align_target_yaw = None
                    self._yaw_align_hold_x = None
                    self._yaw_align_hold_y = None
                    self._yaw_align_hold_z = None
                    # fall through to normal business logic
                elif elapsed >= self.yaw_align_wait_sec:
                    self.get_logger().warn(
                        f'YAW ALIGN TIMEOUT | err_deg={math.degrees(err):.1f} | elapsed={elapsed:.2f}s')
                    self._yaw_align_started_at = None
                    self._yaw_align_target_yaw = None
                    self._yaw_align_hold_x = None
                    self._yaw_align_hold_y = None
                    self._yaw_align_hold_z = None
                    # fall through to normal business logic
                else:
                    step = max(-self.yaw_align_step_rad, min(self.yaw_align_step_rad, err))
                    cmd_yaw = self._wrap_pi(current_yaw + step)
                    self._publish_guided_hold_pose(
                        self._yaw_align_hold_x, self._yaw_align_hold_y, self._yaw_align_hold_z,
                        cmd_yaw)
                    self.get_logger().warn(
                        f'YAW ALIGN STEP | cur={math.degrees(current_yaw):.1f} | '
                        f'target={math.degrees(self._yaw_align_target_yaw):.1f} | '
                        f'cmd={math.degrees(cmd_yaw):.1f} | '
                        f'err={math.degrees(err):.1f} | elapsed={elapsed:.2f}s')
                    return
            else:
                self.get_logger().warn('YAW ALIGN | waiting for odom/yaw')
                return

        if self.state in [PatrolState.IDLE, PatrolState.READY, PatrolState.COMPLETED, PatrolState.ABORTED, PatrolState.PAUSED]:
            return

        if self.state == PatrolState.TAKEOFF:
            if self.debug_ground_mode or self.current_flight_state == 'HOVER':
                if self.start_delay_sec > 0.0 and self.state_started_at is not None:
                    if self._now_sec() - self.state_started_at < self.start_delay_sec:
                        return
                self._set_state(PatrolState.TRANSIT)
            return

        point = self._current_point()
        if point is None:
            self.finish_patrol()
            return

        if self.state == PatrolState.TRANSIT:
            # V2: phase-gated goal publish
            # Phase 1: send up to N goals to 'wake up' EGO planner
            # Phase 2: STOP sending goals, wait for EGO pos_cmd
            # Phase 3: send planner_start ONCE
            # Phase 4: arrival check (unchanged)

            if self._goal_publish_phase_active:
                if self.goal_publish_count_for_current_point < self._goal_publish_target_count:
                    # Phase 1: publish goal
                    self.goal_publish_count_for_current_point += 1
                    goal = PoseStamped()
                    goal.header.stamp = self.get_clock().now().to_msg()
                    goal.header.frame_id = self.ego_goal_frame
                    goal.pose.position.x = point.x
                    goal.pose.position.y = point.y
                    goal.pose.position.z = point.z
                    goal.pose.orientation.w = 1.0
                    if not hasattr(self, 'goal_pub'):
                        self.goal_pub = self.create_publisher(PoseStamped, self.ego_goal_topic, 10)
                    self.goal_pub.publish(goal)
                    self.get_logger().warn(
                        f'PUBLISH EGO GOAL | used_z={float(point.z):.2f} | idx={self.current_index} | '
                        f'count={self.goal_publish_count_for_current_point}/{self._goal_publish_target_count} | '
                        f'topic={self.ego_goal_topic} | debug={self.debug_ground_mode}')
                else:
                    # Phase 2: STOP publishing goals, wait for EGO pos_cmd
                    self._goal_publish_phase_active = False
                    self.get_logger().warn(
                        f'GOAL PUBLISH STOPPED | count={self.goal_publish_count_for_current_point} | '
                        f'waiting for EGO pos_cmd before planner_start')

            # Phase 3: when goal publishing stopped AND EGO has produced at least 1 pos_cmd
            if (not self._goal_publish_phase_active
                    and not self.planner_start_sent_for_current_point
                    and self._pos_cmd_is_fresh()):
                self._publish_mission_command('planner_start')
                self.planner_start_sent_for_current_point = True
                self.get_logger().warn(
                    f'SEND PLANNER_START (one-shot) | '
                    f'ego_alive=True | goal_count={self.goal_publish_count_for_current_point} | '
                    f'target_count={self._goal_publish_target_count}')

            # Phase 4: arrival check (unchanged, throttled log)
            dist = self._distance_to_current_point()
            odom = self.current_position
            odom_str = f"({odom.x:.2f},{odom.y:.2f},{odom.z:.2f})" if odom is not None else "(none)"
            if not hasattr(self, '_last_arrival_log_time') or (self._now_sec() - self._last_arrival_log_time) > 1.0:
                self._last_arrival_log_time = self._now_sec()
                self.get_logger().warn(
                    f'ARRIVAL CHECK | dist={dist if dist is not None else "none"} | '
                    f'tolerance={self.arrival_tolerance:.2f} | current={odom_str} | '
                    f'target=({point.x:.2f},{point.y:.2f},{point.z:.2f})')
            if dist is not None and dist < self.arrival_tolerance:
                self._start_observation()
            return

        if self.state == PatrolState.OBSERVE:
            if self.current_position is None:
                return
            now_sec = self._now_sec()
            elapsed = 0.0 if self.observe_stage_started_at is None else now_sec - self.observe_stage_started_at
            point = self._current_point()
            if point is None:
                self.finish_patrol()
                return

            if self.current_scan_index < len(self.scan_yaw_sequence):
                yaw = self.scan_yaw_sequence[self.current_scan_index]
                self._publish_guided_hold_pose(point.x, point.y, point.z, yaw)
                if self.scan_hold_started_at is None:
                    self.scan_hold_started_at = now_sec
                elif now_sec - self.scan_hold_started_at >= self.scan_hold_sec:
                    self.current_scan_index += 1
                    self.scan_hold_started_at = None
                return

            if elapsed >= self.dwell_time_sec:
                self._advance_to_next_point()

    def publish_status(self):
        status = String()
        visited = len([p for p in self.points if p.visited])
        skipped = len([p for p in self.points if p.skipped])
        observed = len([p for p in self.points if p.observed])
        status.data = (
            f'fixed_point_patro|state={self.state.name}|current_index={self.current_index}|'
            f'total={len(self.points)}|visited={visited}|observed={observed}|skipped={skipped}|'
            f'flight_state={self.current_flight_state}|planner_flag={self.planner_flag}|'
            f'finish_action={self.finish_action}|debug_ground_mode={self.debug_ground_mode}|'
            f'goal_publish_count={self.goal_publish_count_for_current_point}|'
            f'planner_start_sent={self.planner_start_sent_for_current_point}'
        )
        self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = FixedPointPatroNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
