                      
















import math
from collections import deque
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Bool, String
from sensor_msgs.msg import BatteryState
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from mavros_msgs.msg import State, ExtendedState, HomePosition
from mavros_msgs.srv import CommandLong, CommandBool, SetMode
from quadrotor_msgs.msg import PositionCommand
from mavros_msgs.msg import PositionTarget

from common.core_types import FlightState, ControlSource, FlightMission


                                                 
MAV_CMD_NAV_WAYPOINT = 16
MAV_CMD_NAV_RETURN_TO_LAUNCH = 20
MAV_CMD_NAV_LAND = 21
MAV_CMD_NAV_TAKEOFF = 22
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_CMD_DO_SET_MODE = 176

                                                        
POSITION_TARGET_TYPEMASK_X_IGNORE = 1
POSITION_TARGET_TYPEMASK_Y_IGNORE = 2
POSITION_TARGET_TYPEMASK_Z_IGNORE = 4
POSITION_TARGET_TYPEMASK_VX_IGNORE = 8
POSITION_TARGET_TYPEMASK_VY_IGNORE = 16
POSITION_TARGET_TYPEMASK_VZ_IGNORE = 32
POSITION_TARGET_TYPEMASK_AX_IGNORE = 64
POSITION_TARGET_TYPEMASK_AY_IGNORE = 128
POSITION_TARGET_TYPEMASK_AZ_IGNORE = 256
POSITION_TARGET_TYPEMASK_YAW_IGNORE = 1024
POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE = 2048
PLANNER_SETPOINT_TYPE_MASK = (
    POSITION_TARGET_TYPEMASK_AX_IGNORE
    | POSITION_TARGET_TYPEMASK_AY_IGNORE
    | POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)


class FlightControlNode(Node):
    def __init__(self):
        super().__init__('flight_control_node')

            
        self.flight_state = FlightState.DISARMED
        self.control_source = ControlSource.RC
        self.last_control_time = None
        self.current_mission: Optional[FlightMission] = None
        self.current_waypoint_index = 0
        self.home_position = None
        self.can_takeoff = False
        self.health_status_text = 'health status unavailable'
        self.mavros_state: Optional[State] = None
        self.extended_state: Optional[ExtendedState] = None
        self.current_odom: Optional[Odometry] = None
        self.last_odom_time = None
        self.current_battery: Optional[BatteryState] = None

            
        self.HOVER_ALTITUDE = 3.0
        self.RTL_ALTITUDE = 20.0
        self.LOST_SIGNAL_TIMEOUT = 5.0
        self.LOW_BATTERY_THRESHOLD = 20.0
        self.CRITICAL_BATTERY_THRESHOLD = 10.0
        self.SETPOINT_RATE_HZ = 20.0
        self.SETPOINT_PERIOD = 1.0 / self.SETPOINT_RATE_HZ
        self.OFFBOARD_PREFILL_COUNT = 100
        self.ODOM_TIMEOUT = 5.0
        self.ANCHOR_STABILITY_SEC = 1.0
        self.TRAJECTORY_SAMPLE_PERIOD = 0.5
        self.TRAJECTORY_MAX_SAMPLES = 1200                 
        self.WAYPOINT_REACHED_TOL = 0.8
        self.RTL_HORIZONTAL_TOL = 0.2
        self.RTL_VERTICAL_TOL = 0.5
        self.TAKEOFF_ALT_TOL = 0.15
        self.PLANNER_CMD_TIMEOUT = 0.5
                                                                              
        # NWU (North-West-Up, Fast-LIO output) -> project-internal "map" (NED)
        self.PLANNER_INPUT_FRAMES = ("camera_init", "world")
                                                                                                      
        self.PLANNER_USE_VELOCITY_FEEDFORWARD = True

                 
        self.active_setpoint: Optional[dict] = None
        self.last_takeoff_target_altitude = self.HOVER_ALTITUDE
        self.pending_offboard_switch = False
        self.pending_takeoff_arm = False
        self.pending_land_disarm = False
        self.prefill_counter = 0

                              
        self.paused_context: Optional[str] = None

                      
        self.planner_follow_enabled = False
        self.latest_planner_cmd: Optional[PositionCommand] = None
        self.last_planner_cmd_time = None
        self.latest_planner_cmd_source_frame: str = ""
        self.latest_planner_cmd_velocity = (0.0, 0.0, 0.0)

               
        self.launch_anchor: Optional[dict] = None
        self.hold_anchor: Optional[dict] = None
        self.mission_resume_anchor: Optional[dict] = None
        self.trajectory_history = deque(maxlen=self.TRAJECTORY_MAX_SAMPLES)
        self.last_trajectory_record_time = None
        self.stable_odom_start_time = None

                                       
        self.state_pub = self.create_publisher(
            String, '/control_function/flight_state', 10)
        self.fault_report_pub = self.create_publisher(
            String, '/control_function/fault_report', 10)
        self.setpoint_pub = self.create_publisher(
            PoseStamped,
            '/mavros/setpoint_position/local',
            10)
        self.setpoint_raw_pub = self.create_publisher(
            PositionTarget,
            '/mavros/setpoint_raw/local',
            10)

                                         
        self.cmd_client = self.create_client(
            CommandLong, '/mavros/cmd/command')
        self.arming_client = self.create_client(
            CommandBool, '/mavros/cmd/arming')
        self.set_mode_client = self.create_client(
            SetMode, '/mavros/set_mode')

        self._wait_for_mavros_services()

                                       
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10)
        qos_best_effort = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10)

        self.create_subscription(
            State, '/mavros/state', self.state_callback, qos_reliable)
        self.create_subscription(
            ExtendedState, '/mavros/extended_state',
            self.extended_state_callback, qos_reliable)
        self.create_subscription(
            HomePosition, '/mavros/home_position/home',
            self.home_position_callback, qos_reliable)
        self.create_subscription(
            Odometry, '/mavros/local_position/odom',
            self.odom_callback, qos_best_effort)
        self.create_subscription(
            BatteryState, '/mavros/battery',
            self.battery_callback, qos_best_effort)
        self.create_subscription(
            Bool, '/control_function/safety_override',
            self.safety_override_callback, qos_reliable)
        self.create_subscription(
            String, '/control_function/mission_command',
            self.mission_command_callback, qos_reliable)
        self.create_subscription(
            Bool, '/control_function/can_takeoff',
            self.can_takeoff_callback, qos_reliable)
        self.create_subscription(
            String, '/control_function/health_status',
            self.health_status_callback, qos_reliable)
        self.create_subscription(
            PositionCommand, '/planning/pos_cmd',
            self.planner_cmd_callback, qos_reliable)
        self.create_subscription(
            PoseStamped, '/control_function/guided_hold_pose',
            self.guided_hold_pose_callback, qos_reliable)

                                       
        self.create_timer(0.1, self.control_loop)
        self.create_timer(1.0, self.state_publish_loop)
        self.setpoint_timer = self.create_timer(
            self.SETPOINT_PERIOD, self.publish_active_setpoint)
        self.setpoint_timer.cancel()

        self.get_logger().info(
            'FlightControlNodeNew started (MAVROS-based, '
            f'{self.SETPOINT_RATE_HZ}Hz setpoint, engineering anchors enabled)')

                                                                  
          
                                                                  

    def _wait_for_mavros_services(self):
        for client, name in [
            (self.cmd_client, '/mavros/cmd/command'),
            (self.arming_client, '/mavros/cmd/arming'),
            (self.set_mode_client, '/mavros/set_mode'),
        ]:
            self.get_logger().info(f'Waiting for {name}...')
            if not client.wait_for_service(timeout_sec=10.0):
                self.get_logger().warn(
                    f'{name} not available after 10s, continuing anyway')
            else:
                self.get_logger().info(f'{name} available')

                                                                  
          
                                                                  

    def state_callback(self, msg: State):
        self.mavros_state = msg

    def extended_state_callback(self, msg: ExtendedState):
        self.extended_state = msg

    def home_position_callback(self, msg: HomePosition):
        self.home_position = msg

    def odom_callback(self, msg: Odometry):
        self.current_odom = msg
        self.last_odom_time = self.get_clock().now()
        self._update_launch_anchor_candidate()
        self._record_trajectory_sample()

    def battery_callback(self, msg: BatteryState):
        self.current_battery = msg

    def safety_override_callback(self, msg: Bool):
        if msg.data:
            self.trigger_emergency_stop()

    def can_takeoff_callback(self, msg: Bool):
        self.can_takeoff = msg.data

    def health_status_callback(self, msg: String):
        self.health_status_text = msg.data

    def planner_cmd_callback(self, msg: PositionCommand):
        self.latest_planner_cmd = msg
        self.last_planner_cmd_time = self.get_clock().now()
        self.latest_planner_cmd_source_frame = msg.header.frame_id or ""
        self.latest_planner_cmd_velocity = (
            float(msg.velocity.x),
            float(msg.velocity.y),
            float(msg.velocity.z),
        )

    def guided_hold_pose_callback(self, msg: PoseStamped):
        if self.flight_state in [FlightState.DISARMED, FlightState.LANDING, FlightState.EMERGENCY]:
            return
        x = float(msg.pose.position.x)
        y = float(msg.pose.position.y)
        z = float(msg.pose.position.z)
        if not all(math.isfinite(v) for v in [x, y, z]):
            self.get_logger().warn('Guided hold pose rejected: non-finite position')
            return
        q = msg.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._set_active_setpoint(x, y, z, yaw)
        if self._current_mode() != 'OFFBOARD':
            self.pending_offboard_switch = True
            self.prefill_counter = 0
        self.flight_state = FlightState.HOVER
        self.control_source = ControlSource.AUTO

    def mission_command_callback(self, msg: String):
        raw_command = msg.data.strip()
        command = raw_command.lower()
        self.last_control_time = self.get_clock().now()
        self.control_source = ControlSource.GCS
        self.get_logger().info(f'Received mission command: "{command}"')
        if command.startswith('takeoff'):
            target_altitude = None
            if ':' in command:
                _, altitude_text = command.split(':', 1)
                try:
                    target_altitude = float(altitude_text.strip())
                except ValueError:
                    self.get_logger().error(
                        f'Invalid takeoff altitude: "{raw_command}"')
                    return
            elif ' ' in command:
                _, altitude_text = command.split(None, 1)
                try:
                    target_altitude = float(altitude_text.strip())
                except ValueError:
                    self.get_logger().error(
                        f'Invalid takeoff altitude: "{raw_command}"')
                    return
            self.request_takeoff(target_altitude)
        elif command == 'land':
            self.request_land()
        elif command == 'rtl':
            self.request_return_home()
        elif command == 'hover':
            self.request_hover()
        elif command == 'pause':
            self.pause_mission()
        elif command == 'resume':
            self.resume_mission()
        elif command == 'planner_start':
            self.request_planner_start()
        elif command == 'planner_stop':
            self.request_planner_stop()
        elif command == 'backtrack':
            self.request_backtrack()
        elif command == 'emergency_stop':
            self.trigger_emergency_stop(reason='commanded_emergency_stop')
        elif command == 'manual_takeover':
            self.request_manual_takeover()
        elif command == 'test_offset_x_1':
            self.request_test_offset(dx=1.0)
        elif command == 'test_offset_x_minus_1':
            self.request_test_offset(dx=-1.0)
        elif command == 'test_offset_y_1':
            self.request_test_offset(dy=1.0)
        elif command == 'test_offset_y_minus_1':
            self.request_test_offset(dy=-1.0)
        elif command == 'test_hold_here':
            self.request_hover()
        else:
            self.get_logger().warn(f'Unknown command: "{command}"')

                                                                  
             
                                                                  

    def _odom_position(self) -> Optional[dict]:
        if self.current_odom is None:
            return None
        pos = self.current_odom.pose.pose.position
        if not all(math.isfinite(v) for v in [pos.x, pos.y, pos.z]):
            return None
        return {'x': pos.x, 'y': pos.y, 'z': pos.z}

    def _yaw_from_current_odom(self) -> float:
        if self.current_odom is None:
            return 0.0
        q = self.current_odom.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _is_odom_fresh(self) -> bool:
        if self.last_odom_time is None:
            return False
        age = (self.get_clock().now() - self.last_odom_time).nanoseconds / 1e9
        return age <= self.ODOM_TIMEOUT

    def _is_position_estimate_valid(self) -> bool:
        return self._odom_position() is not None and self._is_odom_fresh()

    def _make_anchor(self, name: str, x: float, y: float, z: float,
                     yaw: float, source: str) -> dict:
        return {
            'name': name,
            'frame': 'map',
            'x': float(x),
            'y': float(y),
            'z': float(z),
            'yaw': float(yaw),
            'source': source,
            'stamp': self.get_clock().now().nanoseconds / 1e9,
        }

    def _update_launch_anchor_candidate(self):




        if self.launch_anchor is not None:
            return
        if not self._is_position_estimate_valid():
            self.stable_odom_start_time = None
            return
        if self.mavros_state is not None and self.mavros_state.armed:
            return

        now_sec = self.get_clock().now().nanoseconds / 1e9
        if self.stable_odom_start_time is None:
            self.stable_odom_start_time = now_sec
            return

        if now_sec - self.stable_odom_start_time < self.ANCHOR_STABILITY_SEC:
            return

        pos = self._odom_position()
        if pos is None:
            return
        yaw = self._yaw_from_current_odom()
        self.launch_anchor = self._make_anchor(
            'launch_anchor', pos['x'], pos['y'], pos['z'], yaw,
            'pre_arm_stable_odometry')
        self.get_logger().info(
            'Launch anchor locked at '
            f'({pos["x"]:.2f}, {pos["y"]:.2f}, {pos["z"]:.2f})')

    def _record_trajectory_sample(self):
        if not self._is_position_estimate_valid():
            return
        now_sec = self.get_clock().now().nanoseconds / 1e9
        if (self.last_trajectory_record_time is not None and
                now_sec - self.last_trajectory_record_time <
                self.TRAJECTORY_SAMPLE_PERIOD):
            return
        pos = self._odom_position()
        if pos is None:
            return
        self.trajectory_history.append(self._make_anchor(
            'trajectory_sample', pos['x'], pos['y'], pos['z'],
            self._yaw_from_current_odom(), 'trajectory_history'))
        self.last_trajectory_record_time = now_sec

    def _freeze_hold_anchor(self) -> Optional[dict]:
        """???????

        ?????
        1. ?? TAKEOFF ?? HOLD??????????????????????
        2. ?? MISSION/HOVER ?? HOLD????????
        3. ??????????????? HOLD?
        """
        if not self._is_position_estimate_valid():
            self.get_logger().error(
                'Cannot freeze hold anchor: position estimate unavailable')
            return None

        pos = self._odom_position()
        yaw = self._yaw_from_current_odom()
        target_z = pos['z']
        source = 'current_position_hold'

        if self.flight_state == FlightState.TAKEOFF:
            target_z = self.last_takeoff_target_altitude
            source = 'takeoff_target_altitude'

        self.hold_anchor = self._make_anchor(
            'hold_anchor', pos['x'], pos['y'], target_z, yaw, source)
        self.mission_resume_anchor = dict(self.hold_anchor)
        return self.hold_anchor

    def _request_offboard_setpoint(self, x: float, y: float,
                                   z: float, yaw: float):
        self._set_active_setpoint(x, y, z, yaw)
        self.pending_offboard_switch = True
        self.prefill_counter = 0
        self.control_source = ControlSource.AUTO

    def _publish_fault_report(self, text: str):
        msg = String()
        msg.data = text
        self.fault_report_pub.publish(msg)
        self.get_logger().warn(text)

    def _planner_cmd_is_fresh(self) -> bool:
        if self.last_planner_cmd_time is None or self.latest_planner_cmd is None:
            return False
        age = (self.get_clock().now() - self.last_planner_cmd_time).nanoseconds / 1e9
        return age <= self.PLANNER_CMD_TIMEOUT

    def _set_active_setpoint_from_planner_cmd(self, cmd: PositionCommand) -> bool:
        x = float(cmd.position.x)
        y = float(cmd.position.y)
        z = float(cmd.position.z)
        if not all(math.isfinite(v) for v in [x, y, z]):
            self.get_logger().error('Planner cmd rejected: non-finite position')
            return False

        yaw = float(cmd.yaw)
        if not math.isfinite(yaw):
            yaw = self._yaw_from_current_odom()

        source_frame = (cmd.header.frame_id or self.latest_planner_cmd_source_frame or "").strip()
        if source_frame in self.PLANNER_INPUT_FRAMES:
                                                                          
            x, y, z = x, -y, -z
            yaw = -yaw
            yaw = math.atan2(math.sin(yaw), math.cos(yaw))

        self._set_active_setpoint(x, y, z, yaw)
        return True

    def _nwu_to_ned_velocity(self, vx: float, vy: float, vz: float):
        return (vx, -vy, -vz)

    def _exit_planner_follow(self, reason: str = ''):
        if not self.planner_follow_enabled:
            return
        self.planner_follow_enabled = False
        self.latest_planner_cmd = None
        self.last_planner_cmd_time = None
        if reason:
            self.get_logger().info(f'Planner follow exited: {reason}')

    def _current_mode(self) -> str:
        if self.mavros_state is None:
            return ''
        return self.mavros_state.mode

    def _is_vehicle_armed(self) -> bool:
        return self.mavros_state is not None and self.mavros_state.armed

    def _is_vehicle_on_ground(self) -> bool:
        if self.extended_state is None:
            return False
        return self.extended_state.landed_state == ExtendedState.LANDED_STATE_ON_GROUND

    def _reset_after_landing(self, reason: str = 'landing_completed'):
        self.pending_takeoff_arm = False
        self.pending_land_disarm = False
        self.pending_offboard_switch = False
        self.prefill_counter = 0
        self.paused_context = None
        self._deactivate_setpoint()
        self.flight_state = FlightState.DISARMED
        self.control_source = ControlSource.RC
        self.planner_follow_enabled = False
        self.latest_planner_cmd = None
        self.last_planner_cmd_time = None
        self.get_logger().info(f'Flight state reset after landing: {reason}')

                                                                  
            
                                                                  

    def request_takeoff(self, target_altitude: float = None):
        self.paused_context = None
        self._exit_planner_follow('takeoff_requested')
        if self.flight_state == FlightState.LANDING or self._current_mode() == 'AUTO.LAND':
            self.get_logger().error(
                'Takeoff rejected: landing sequence still active, wait for full landing reset')
            return False
        if not self.can_takeoff:
            self.get_logger().error(
                f'Takeoff blocked by preflight check: {self.health_status_text}')
            return False
        if not self._is_position_estimate_valid():
            self.get_logger().error(
                'Takeoff blocked: position estimate unavailable')
            return False
        if self.mavros_state is not None and self.mavros_state.armed:
            self.get_logger().warn('Takeoff ignored: vehicle already armed')
            return False

        if target_altitude is None:
            target_altitude = self.HOVER_ALTITUDE
        target_altitude = float(target_altitude)
        if not math.isfinite(target_altitude) or target_altitude <= 0.0:
            self.get_logger().error(
                f'Takeoff blocked: invalid target altitude {target_altitude}')
            return False

        pos = self._odom_position()
        if pos is None:
            self.get_logger().error('Takeoff blocked: odom position unavailable')
            return False
        yaw = self._yaw_from_current_odom()

        if self.launch_anchor is None:
            self.launch_anchor = self._make_anchor(
                'launch_anchor', pos['x'], pos['y'], pos['z'], yaw,
                'takeoff_request_snapshot')
            self.get_logger().info(
                'Launch anchor snapshotted at takeoff request: '
                f'({pos["x"]:.2f}, {pos["y"]:.2f}, {pos["z"]:.2f})')

        self.last_takeoff_target_altitude = pos['z'] + target_altitude
        self.hold_anchor = self._make_anchor(
            'hold_anchor', pos['x'], pos['y'], self.last_takeoff_target_altitude,
            yaw, 'takeoff_target_altitude')
        self.mission_resume_anchor = dict(self.hold_anchor)
        self.pending_takeoff_arm = True
        self._request_offboard_setpoint(
            pos['x'], pos['y'], self.last_takeoff_target_altitude, yaw)
        self.flight_state = FlightState.TAKEOFF
        self.get_logger().info(
            'Engineering takeoff requested: '
            f'rel_alt={target_altitude:.2f} m, target_z={self.last_takeoff_target_altitude:.2f} m')
        return True

    def request_land(self):
        self.paused_context = None
        self._exit_planner_follow('land_requested')
        self.pending_takeoff_arm = False
        self.pending_land_disarm = True
        self._send_command_long(MAV_CMD_NAV_LAND)
        self.flight_state = FlightState.LANDING
        self.pending_offboard_switch = False
        self._deactivate_setpoint()
        self.get_logger().info('Land requested')

    def request_return_home(self):
        """????????? launch_anchor???????? PX4 RTL?"""
        self.paused_context = None
        if self.flight_state == FlightState.LANDING or self._current_mode() == 'AUTO.LAND':
            self.get_logger().warn(
                'RTL ignored: landing sequence still active')
            return
        self._exit_planner_follow('rtl_requested')
        if self.launch_anchor is None:
            self.get_logger().warn(
                'Launch anchor unavailable, falling back to PX4 RTL')
            self.pending_takeoff_arm = False
            self._send_command_long(MAV_CMD_NAV_RETURN_TO_LAUNCH)
            self.flight_state = FlightState.RETURN_HOME
            self.pending_offboard_switch = False
            self._deactivate_setpoint()
            return

        anchor = self.launch_anchor
        return_z = max(anchor['z'], self.last_takeoff_target_altitude)
        self._request_offboard_setpoint(
            anchor['x'], anchor['y'], return_z, anchor['yaw'])
        self.flight_state = FlightState.RETURN_HOME
        self.get_logger().info(
            'Return-home requested via launch_anchor '
            f'({anchor["x"]:.2f}, {anchor["y"]:.2f}, {return_z:.2f})')

    def request_backtrack(self):
        """??????????????? mission?"""
        if len(self.trajectory_history) < 3:
            self.get_logger().warn(
                'Backtrack unavailable: insufficient trajectory history')
            return False

        samples = list(self.trajectory_history)
        reversed_waypoints = []
        step = max(1, len(samples) // 30)                       
        for sample in reversed(samples[::step]):
            reversed_waypoints.append(
                (sample['x'], sample['y'], sample['z'], sample['yaw']))
        if self.launch_anchor is not None:
            reversed_waypoints.append(
                (self.launch_anchor['x'], self.launch_anchor['y'],
                 self.launch_anchor['z'], self.launch_anchor['yaw']))
        self.load_mission(reversed_waypoints)
        self.get_logger().info(
            f'Backtrack requested with {len(reversed_waypoints)} waypoints')
        return True

    def request_hover(self):
        self._exit_planner_follow('hover_requested')
        anchor = self._freeze_hold_anchor()
        if anchor is None:
            return False
        self._request_offboard_setpoint(
            anchor['x'], anchor['y'], anchor['z'], anchor['yaw'])
        self.flight_state = FlightState.HOVER
        self.get_logger().info(
            'Hover requested using hold_anchor at '
            f'({anchor["x"]:.2f}, {anchor["y"]:.2f}, {anchor["z"]:.2f})')
        return True

    def pause_mission(self):
        context = None
        if self.planner_follow_enabled:
            context = 'planner'
        elif self.current_mission is not None and self.flight_state == FlightState.MISSION:
            context = 'mission'
        elif self.flight_state in [FlightState.TAKEOFF, FlightState.HOVER, FlightState.RETURN_HOME]:
            context = 'hold'

        if context is None:
            self.get_logger().warn('Pause ignored: no active resumable task')
            return False

        if self.request_hover():
            self.paused_context = context
            self.control_source = ControlSource.GCS
            self.get_logger().info(
                f'Task paused (context={context}, hold anchor frozen)')
            return True
        return False

    def resume_mission(self):
        if self.flight_state != FlightState.HOVER:
            self.get_logger().warn('Resume rejected: vehicle not in hover state')
            return False
        if self.paused_context == 'mission' and self.current_mission is not None:
            self.flight_state = FlightState.MISSION
            self.pending_offboard_switch = True
            self.prefill_counter = 0
            self.control_source = ControlSource.AUTO
            self.paused_context = None
            self.get_logger().info('Mission resumed from paused state')
            return True
        if self.paused_context == 'planner':
            if not self._planner_cmd_is_fresh():
                self.get_logger().error(
                    'Planner resume rejected: no fresh /planning/pos_cmd available')
                return False
            if not self._set_active_setpoint_from_planner_cmd(self.latest_planner_cmd):
                return False
            self.planner_follow_enabled = True
            self.flight_state = FlightState.MISSION
            self.pending_offboard_switch = True
            self.prefill_counter = 0
            self.control_source = ControlSource.AUTO
            self.paused_context = None
            self.get_logger().info('Planner follow resumed from paused state')
            return True
        if self.paused_context == 'hold':
            self.control_source = ControlSource.AUTO
            self.paused_context = None
            self.get_logger().info('Hold state resumed as hover')
            return True

        self.get_logger().warn('Resume ignored: no paused mission/planner context')
        return False

    def request_planner_start(self):
        self.paused_context = None
        if self.flight_state not in [FlightState.TAKEOFF, FlightState.HOVER, FlightState.MISSION, FlightState.RETURN_HOME]:
            self.get_logger().error(
                f'Planner follow rejected: vehicle not airborne (current state: {self.flight_state.name})')
            return False
        if not self._is_position_estimate_valid():
            self.get_logger().error(
                'Planner follow rejected: position estimate unavailable')
            return False
        if not self._planner_cmd_is_fresh():
            self.get_logger().error(
                'Planner follow rejected: no fresh /planning/pos_cmd available')
            return False
        if not self._set_active_setpoint_from_planner_cmd(self.latest_planner_cmd):
            return False

        self.current_mission = None
        self.current_waypoint_index = 0
        self.planner_follow_enabled = True
        self.flight_state = FlightState.MISSION
        self.pending_offboard_switch = True
        self.prefill_counter = 0
        self.control_source = ControlSource.AUTO
        self.get_logger().info('Planner follow enabled')
        return True

    def request_planner_stop(self):
        self.paused_context = None
        if not self.planner_follow_enabled:
            self.get_logger().info('Planner follow already inactive')
            return True
        if self.request_hover():
            self.get_logger().info('Planner follow stopped, switched to hover')
            return True
        return False

    def request_manual_takeover(self):
        """??????? setpoint????????"""
        self.paused_context = None
        self._exit_planner_follow('manual_takeover_requested')
        self.pending_takeoff_arm = False
        self.pending_offboard_switch = False
        self._deactivate_setpoint()
        self.control_source = ControlSource.RC
        if self._current_mode() == 'OFFBOARD':
            self._set_mode('POSCTL')
        self._publish_fault_report('manual_takeover_requested')
        self.get_logger().info('Manual takeover requested')

    def request_test_offset(self, dx: float = 0.0, dy: float = 0.0,
                            dz: float = 0.0):
        """???????????????????????? OFFBOARD ???"""
        if not self._is_position_estimate_valid():
            self.get_logger().error(
                'Test offset rejected: position estimate unavailable')
            return False

        pos = self._odom_position()
        if pos is None:
            self.get_logger().error(
                'Test offset rejected: odom position unavailable')
            return False

        target_x = pos['x'] + float(dx)
        target_y = pos['y'] + float(dy)
        target_z = pos['z'] + float(dz)
        yaw = self._yaw_from_current_odom()

        self._request_offboard_setpoint(target_x, target_y, target_z, yaw)
        self.flight_state = FlightState.HOVER
        self.hold_anchor = self._make_anchor(
            'hold_anchor', target_x, target_y, target_z, yaw,
            f'test_offset(dx={dx},dy={dy},dz={dz})')
        self.get_logger().info(
            'Test offset requested -> hold_anchor '
            f'({target_x:.2f}, {target_y:.2f}, {target_z:.2f}), '
            f'offset=({dx:.2f}, {dy:.2f}, {dz:.2f})')
        return True

    def load_mission(self, waypoints: list):
        self.paused_context = None
        self._exit_planner_follow('mission_loaded')
        self.current_mission = FlightMission(
            waypoints=waypoints, return_home_altitude=self.RTL_ALTITUDE)
        self.current_waypoint_index = 0
        self.flight_state = FlightState.MISSION
        self.pending_offboard_switch = True
        self.prefill_counter = 0
        self.get_logger().info(f'Mission loaded with {len(waypoints)} waypoints')

    def execute_mission(self):
        if self.current_mission is None:
            return
        if self.current_waypoint_index >= len(self.current_mission.waypoints):
            self.request_return_home()
            return
        x, y, z, yaw = self.current_mission.waypoints[self.current_waypoint_index]
        self._set_active_setpoint(x, y, z, yaw)
        if self.current_odom is not None:
            pos = self.current_odom.pose.pose.position
            dist = math.sqrt(
                (pos.x - x) ** 2 + (pos.y - y) ** 2 + (pos.z - z) ** 2)
            if dist < self.WAYPOINT_REACHED_TOL:
                self.current_waypoint_index += 1
                self.get_logger().info(
                    f'Reached waypoint {self.current_waypoint_index}'
                    f'/{len(self.current_mission.waypoints)}')

                                                                  
                 
                                                                  

    def _send_command_long(self, command: int,
                           param1: float = 0.0, param2: float = 0.0,
                           param3: float = 0.0, param4: float = 0.0,
                           param5: float = 0.0, param6: float = 0.0,
                           param7: float = 0.0):
        if not self.cmd_client.wait_for_service(timeout_sec=0.5):
            self.get_logger().error('/mavros/cmd/command unavailable')
            return
        req = CommandLong.Request()
        req.command = int(command)
        req.param1 = float(param1)
        req.param2 = float(param2)
        req.param3 = float(param3)
        req.param4 = float(param4)
        req.param5 = float(param5)
        req.param6 = float(param6)
        req.param7 = float(param7)
        self.cmd_client.call_async(req)
        self.get_logger().info(
            f'CommandLong: cmd={command} p1={param1} p7={param7}')

    def _arm(self):
        if not self.arming_client.wait_for_service(timeout_sec=0.5):
            self.get_logger().error('/mavros/cmd/arming unavailable')
            return
        req = CommandBool.Request()
        req.value = True
        self.arming_client.call_async(req)
        self.get_logger().info('Arm requested')

    def _disarm(self):
        if not self.arming_client.wait_for_service(timeout_sec=0.5):
            return
        req = CommandBool.Request()
        req.value = False
        self.arming_client.call_async(req)
        self.get_logger().warn('Disarm requested')

    def _set_mode(self, mode: str):
        if not self.set_mode_client.wait_for_service(timeout_sec=0.5):
            self.get_logger().error('/mavros/set_mode unavailable')
            return
        req = SetMode.Request()
        req.base_mode = 0
        req.custom_mode = mode
        self.set_mode_client.call_async(req)
        self.get_logger().info(f'Mode change requested: {mode}')

                                                                  
                 
                                                                  

    def _set_active_setpoint(self, x: float, y: float, z: float, yaw: float):
        self.active_setpoint = {'x': x, 'y': y, 'z': z, 'yaw': yaw}
        self.setpoint_timer.reset()

    def _deactivate_setpoint(self):
        self.active_setpoint = None
        self.setpoint_timer.cancel()

    def publish_active_setpoint(self):
        if self.active_setpoint is None:
            return
        now = self.get_clock().now().to_msg()
        cy = math.cos(self.active_setpoint['yaw'] * 0.5)
        sy = math.sin(self.active_setpoint['yaw'] * 0.5)
        px = float(self.active_setpoint['x'])
        py = float(self.active_setpoint['y'])
        pz = float(self.active_setpoint['z'])

        if self.planner_follow_enabled and self.PLANNER_USE_VELOCITY_FEEDFORWARD:
            vx, vy, vz = self.latest_planner_cmd_velocity
            if self.latest_planner_cmd_source_frame in self.PLANNER_INPUT_FRAMES:
                vx, vy, vz = self._nwu_to_ned_velocity(vx, vy, vz)
            if not all(math.isfinite(v) for v in (vx, vy, vz)):
                vx = vy = vz = 0.0
            raw = PositionTarget()
            raw.header.stamp = now
            raw.header.frame_id = 'map'
            raw.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
            raw.type_mask = PLANNER_SETPOINT_TYPE_MASK
            raw.position.x = px
            raw.position.y = py
            raw.position.z = pz
            raw.velocity.x = float(vx)
            raw.velocity.y = float(vy)
            raw.velocity.z = float(vz)
            raw.orientation.x = 0.0
            raw.orientation.y = 0.0
            raw.orientation.z = sy
            raw.orientation.w = cy
            self.setpoint_raw_pub.publish(raw)
            pose = PoseStamped()
            pose.header.stamp = now
            pose.header.frame_id = 'map'
            pose.pose.position.x = px
            pose.pose.position.y = py
            pose.pose.position.z = pz
            pose.pose.orientation = raw.orientation
            self.setpoint_pub.publish(pose)
        else:
            pose = PoseStamped()
            pose.header.stamp = now
            pose.header.frame_id = 'map'
            pose.pose.position.x = px
            pose.pose.position.y = py
            pose.pose.position.z = pz
            pose.pose.orientation.x = 0.0
            pose.pose.orientation.y = 0.0
            pose.pose.orientation.z = sy
            pose.pose.orientation.w = cy
            self.setpoint_pub.publish(pose)

        if self.pending_offboard_switch:
            self.prefill_counter += 1
            if self.prefill_counter >= self.OFFBOARD_PREFILL_COUNT:
                if self._current_mode() != 'OFFBOARD':
                    self._set_mode('OFFBOARD')
                if self.pending_takeoff_arm and not (self.mavros_state is not None and self.mavros_state.armed):
                    self._arm()
                self.pending_offboard_switch = False
                self.get_logger().info(
                    f'OFFBOARD prefill done ({self.prefill_counter} setpoints)')

                                                                  
               
                                                                  

    def check_lost_signal(self) -> bool:
        if self.last_control_time is None:
            return False
        elapsed = (self.get_clock().now() - self.last_control_time).nanoseconds / 1e9
        return elapsed > self.LOST_SIGNAL_TIMEOUT

    def _battery_percentage(self) -> Optional[float]:
        if self.current_battery is None:
            return None
        if self.current_battery.percentage is None:
            return None
        pct = float(self.current_battery.percentage)
        if pct <= 1.0:
            pct *= 100.0
        return pct

    def trigger_emergency_stop(self, reason: str = 'emergency_stop'):
        self.paused_context = None
        self._exit_planner_follow(reason)
        self.pending_takeoff_arm = False
        self.flight_state = FlightState.EMERGENCY
        self._send_command_long(MAV_CMD_COMPONENT_ARM_DISARM, 0.0)
        self.pending_offboard_switch = False
        self._deactivate_setpoint()
        self.control_source = ControlSource.SAFETY
        self._publish_fault_report(f'emergency_stop_triggered|reason={reason}')

    def control_loop(self):
        battery_pct = self._battery_percentage()

        if self.flight_state == FlightState.LANDING:
            if not self._is_vehicle_armed():
                self._reset_after_landing('vehicle_disarmed')
                return
            if self._is_vehicle_on_ground():
                if self.pending_land_disarm:
                    self.get_logger().info(
                        'Landing detected on ground, requesting disarm')
                    self._disarm()
                    self.pending_land_disarm = False
                elif self._current_mode() != 'OFFBOARD':
                    self.get_logger().info(
                        'Landing detected on ground, waiting for disarm')

        if (battery_pct is not None and
                battery_pct <= self.CRITICAL_BATTERY_THRESHOLD and
                self.flight_state not in [FlightState.LANDING, FlightState.EMERGENCY, FlightState.DISARMED]):
            self._publish_fault_report(
                f'critical_battery|percentage={battery_pct:.1f}|action=land')
            self.request_land()
            return

        if (battery_pct is not None and
                battery_pct <= self.LOW_BATTERY_THRESHOLD and
                self.flight_state not in [FlightState.RETURN_HOME, FlightState.LANDING, FlightState.EMERGENCY, FlightState.DISARMED]):
            self._publish_fault_report(
                f'low_battery|percentage={battery_pct:.1f}|action=return_home')
            self.request_return_home()

                                                                                               
                                                                                                               
                                                                                         
                                        

        if self.flight_state == FlightState.TAKEOFF:
            if self._current_mode() == 'AUTO.LAND':
                self.get_logger().warn(
                    'Takeoff aborted by PX4 AUTO.LAND mode, switching node state to LANDING')
                self.flight_state = FlightState.LANDING
                self.pending_takeoff_arm = False
                return
            if self.pending_takeoff_arm and self._is_vehicle_armed():
                self.pending_takeoff_arm = False
                self.get_logger().info('Takeoff arming confirmed')

            pos = self._odom_position()
            if pos is not None:
                altitude_error = abs(pos['z'] - self.last_takeoff_target_altitude)
                if altitude_error < self.TAKEOFF_ALT_TOL:
                    self.get_logger().info(
                        'Takeoff target altitude reached, switching to hover')
                    self.request_hover()
                    return

        if self.planner_follow_enabled:
            if self._planner_cmd_is_fresh():
                if self.latest_planner_cmd is not None:
                    self._set_active_setpoint_from_planner_cmd(
                        self.latest_planner_cmd)
            else:
                self._publish_fault_report(
                    'planner_cmd_timeout|action=hover')
                self.request_hover()
                return
        elif self.flight_state == FlightState.MISSION:
            self.execute_mission()

        if self.flight_state == FlightState.RETURN_HOME and self.launch_anchor is not None:
            pos = self._odom_position()
            anchor = self.launch_anchor
            if pos is not None:
                horizontal_dist = math.sqrt(
                    (pos['x'] - anchor['x']) ** 2 +
                    (pos['y'] - anchor['y']) ** 2)
                return_z = max(anchor['z'], self.last_takeoff_target_altitude)
                vertical_error = abs(pos['z'] - return_z)
                if (horizontal_dist < self.RTL_HORIZONTAL_TOL and
                        vertical_error < self.RTL_VERTICAL_TOL):
                    self.get_logger().info(
                        'Return-home anchor reached, switching to land')
                    self.request_land()

    def state_publish_loop(self):
        state_msg = String()
        planner_flag = 'PLANNER_FOLLOW' if self.planner_follow_enabled else 'NO_PLANNER'
        state_msg.data = f'{self.flight_state.name}|{self.control_source.name}|{planner_flag}'
        self.state_pub.publish(state_msg)


def main(args=None):
    rclpy.init(args=args)
    node = FlightControlNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
