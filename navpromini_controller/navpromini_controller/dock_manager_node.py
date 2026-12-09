#!/usr/bin/env python3

from __future__ import annotations

import json
import math
import os
import time
from typing import Optional

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped, Quaternion, Twist
from nav2_msgs.action import DockRobot, NavigateToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.task import Future
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, Float32MultiArray, String
from std_srvs.srv import Empty, SetBool
from visualization_msgs.msg import Marker, MarkerArray
from rcl_interfaces.msg import ParameterDescriptor

DOCK_POSE_FILE = os.path.expanduser('~/.navpromini_dock_pose.json')
_TICK = 0.1

_LATCHED_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)
_SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=10,
)
_VOLATILE_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.VOLATILE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)


class DockManagerNode(Node):
    def __init__(self) -> None:
        super().__init__('navpromini_dock_manager')

        p = self.declare_parameter
        p('angular_rate', 0.045)
        p('wheel_separation_m', 0.23)
        p('wheel_breakaway_mps', 0.02)
        p('wheel_floor_max_scale', 1.8)
        p('linear_rate', 0.058)
        p('turn_radians', 0.3491)
        p('min_turn_period', 0.18)
        p('sign', -1)
        p('k_lat', 1.0)
        p('k_yaw', 0.40)
        p('k_rho', 0.015)
        p('max_linear_speed', 0.0165)
        p('min_servo_speed', 0.008)
        p('max_omega', 0.08)
        p('omega_slew', 1.0)
        p('servo_filter_weight', 0.65)
        p('blind_min_r', 0.28)
        p('blind_fallback_r', 0.35)
        p('blind_creep_m', 0.25)
        p('blind_creep_speed', 0.023)
        p('blind_push_max_scale', 3.5)
        p('stall_speed_mps', 0.003)
        p('stall_confirm_sec', 1.2)
        p('stall_charge_wait_sec', 10.0)
        p('stall_min_travel_m', 0.08)
        # Load persisted motion settings from database if available
        undock_spd = 0.13
        dock_spd = 0.13
        try:
            from .motion_config import get_motion_settings
            ms = get_motion_settings()
            undock_spd = float(ms.get('undock_speed', 0.13))
            dock_spd = float(ms.get('dock_speed', 0.13))
        except Exception:
            pass

        p('straight_kp', 1.5)
        p('straight_max_omega', 0.1)
        p('retreat_on_fail_m', 0.25)
        p('undock_distance', 0.85)
        p('undock_speed', undock_spd)
        p('dock_speed', dock_spd)
        p('dock_origin_offset_m', 0.13)
        p('standoff_m', 0.85)
        p('staging_timeout_sec', 300.0)
        p('marker_wait_timeout', 0.6)
        p('max_run_timeout', 600.0)
        p('settle_sec', 0.4)
        p('require_charge_sense', True)
        p('start_docked', False)
        _dyn = ParameterDescriptor(dynamic_typing=True)
        p('dock_x', '', _dyn)
        p('dock_y', '', _dyn)
        p('dock_yaw', '', _dyn)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self._w_rate = float(g('angular_rate'))
        self._wheel_sep = float(g('wheel_separation_m'))
        self._wheel_break_mps = float(g('wheel_breakaway_mps'))
        self._wheel_floor_max_scale = float(g('wheel_floor_max_scale'))
        self._v_rate = float(g('linear_rate'))
        self._turn_radians = float(g('turn_radians'))
        self._min_turn_period = float(g('min_turn_period'))
        self._sign = 1.0 if int(g('sign')) >= 0 else -1.0
        self._k_lat = float(g('k_lat'))
        self._k_yaw = float(g('k_yaw'))
        self._k_rho = float(g('k_rho'))
        self._max_linear_speed = float(g('max_linear_speed'))
        self._min_servo_speed = float(g('min_servo_speed'))
        self._max_omega = float(g('max_omega'))
        self._omega_slew = float(g('omega_slew'))
        self._servo_filter_weight = float(g('servo_filter_weight'))
        self._blind_min_r = float(g('blind_min_r'))
        self._blind_fallback_r = float(g('blind_fallback_r'))
        self._blind_creep_m = float(g('blind_creep_m'))
        self._blind_creep_speed = float(g('blind_creep_speed'))
        self._blind_push_max_scale = float(g('blind_push_max_scale'))
        self._stall_speed = float(g('stall_speed_mps'))
        self._stall_confirm = float(g('stall_confirm_sec'))
        self._stall_charge_wait = float(g('stall_charge_wait_sec'))
        self._stall_min_travel = float(g('stall_min_travel_m'))
        self._straight_kp = float(g('straight_kp'))
        self._straight_max_omega = float(g('straight_max_omega'))
        self._retreat_on_fail = float(g('retreat_on_fail_m'))
        self._undock_distance = float(g('undock_distance'))
        self._undock_speed = float(g('undock_speed'))
        self._dock_speed = float(g('dock_speed'))
        self._dock_origin_offset = float(g('dock_origin_offset_m'))
        self._standoff = float(g('standoff_m'))
        self._staging_timeout = float(g('staging_timeout_sec'))
        self._marker_timeout = float(g('marker_wait_timeout'))
        self._max_run = float(g('max_run_timeout'))
        self._settle = float(g('settle_sec'))
        self._require_charge = bool(g('require_charge_sense'))

        self.add_on_set_parameters_callback(self._on_set_parameters)

        cb = ReentrantCallbackGroup()
        start_docked = bool(g('start_docked'))
        self._busy = False
        self._docked = start_docked
        self._docked_state_known = start_docked
        self._status = 'docked' if start_docked else 'undocked'
        self._in_dock_zone: bool = False
        self._robot_mode: str = 'idle'
        self._last_teleop_warn_time: float = 0.0
        self._tag: Optional[list] = None
        self._tag_stamp = 0.0
        self._power: Optional[int] = (BatteryState.POWER_SUPPLY_STATUS_CHARGING
                                      if start_docked else None)
        self._batt_current: float = 0.0
        self._odom: Optional[Odometry] = None
        self._amcl_pose: Optional[PoseWithCovarianceStamped] = None

        self._cmd = self.create_publisher(Twist, 'cmd_vel_dock', 10)
        self._status_pub = self.create_publisher(String, 'dock_status', _LATCHED_QOS)
        if start_docked:
            self._status_pub.publish(String(data=self._status))
        self._dock_zone_lock_pub = self.create_publisher(Bool, 'navpro/dock_zone_lock', _LATCHED_QOS)
        self._in_dock_zone_pub = self.create_publisher(Bool, 'dock/in_dock_zone', _LATCHED_QOS)
        self._dock_pose_pub = self.create_publisher(
            PoseStamped, 'dock_pose', _LATCHED_QOS)
        self._staging_pose_pub = self.create_publisher(
            PoseStamped, 'dock_staging_pose', _LATCHED_QOS)
        self._dock_visual_pub = self.create_publisher(
            MarkerArray, 'dock_visual', _LATCHED_QOS)
        self.create_subscription(PoseStamped, 'dock_pose',
                                 self._on_dock_pose_set, _LATCHED_QOS,
                                 callback_group=cb)
        self.create_subscription(Float32MultiArray, 'dock_tag',
                                 self._on_tag, 10, callback_group=cb)
        self.create_subscription(BatteryState, 'battery/state',
                                 self._on_batt, 10, callback_group=cb)
        self.create_subscription(Odometry, 'odom',
                                 self._on_odom, _SENSOR_QOS, callback_group=cb)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose',
                                 self._on_amcl_pose, _SENSOR_QOS, callback_group=cb)
        self.create_subscription(Twist, 'cmd_vel_teleop',
                                 self._on_teleop_cmd, 10, callback_group=cb)
        self.create_subscription(String, 'robot_mode',
                                 self._on_robot_mode, _LATCHED_QOS,
                                 callback_group=cb)

        self._camera_client = self.create_client(
            SetBool, 'camera/set_active', callback_group=cb)
        self._reinit_amcl_client = self.create_client(
            Empty, 'reinitialize_global_localization', callback_group=cb)
        self._nav_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose', callback_group=cb)

        raw_x = g('dock_x')
        raw_y = g('dock_y')
        raw_yaw = g('dock_yaw')

        has_x = raw_x is not None and str(raw_x).strip() != ''
        has_y = raw_y is not None and str(raw_y).strip() != ''

        if has_x and has_y:
            try:
                dx = float(raw_x)
                dy = float(raw_y)
                dyaw = float(raw_yaw) if (raw_yaw is not None and str(raw_yaw).strip() != '') else 0.0
                pose = PoseStamped()
                pose.header.frame_id = 'map'
                pose.header.stamp = self.get_clock().now().to_msg()
                pose.pose.position = Point(x=dx, y=dy, z=0.0)
                pose.pose.orientation = Quaternion(
                    x=0.0, y=0.0, z=math.sin(dyaw / 2.0), w=math.cos(dyaw / 2.0)
                )
                self._dock_pose = pose
                self.get_logger().info(f'Initialized dock pose from parameter: ({dx:.2f}, {dy:.2f}, yaw={dyaw:.2f})')
            except ValueError:
                self._dock_pose = self._load_dock_pose()
        else:
            self._dock_pose = self._load_dock_pose()

        if self._dock_pose is None:
            self._dock_pose = self._dock_pose_at_map_origin()
            self.get_logger().info(
                f'No saved dock pose — assuming dock at map origin ({-self._dock_origin_offset:+.2f}m x, yaw 0)')

        self._publish_dock_visual()
        self._visual_timer = self.create_timer(1.0, self._publish_dock_visual)

        ActionServer(self, DockRobot, 'dock',
                     execute_callback=self._execute_dock,
                     goal_callback=self._on_goal,
                     cancel_callback=lambda _g: CancelResponse.ACCEPT,
                     callback_group=cb)
        ActionServer(self, NavigateToPose, 'undock',
                     execute_callback=self._execute_undock,
                     goal_callback=self._on_goal,
                     cancel_callback=lambda _g: CancelResponse.ACCEPT,
                     callback_group=cb)

        self._tick_waiters: list = []
        self.create_timer(_TICK, self._on_tick, callback_group=cb)
        self.create_timer(1.0, self._publish_status, callback_group=cb)
        self.get_logger().info('dock_manager ready — actions dock / undock')

    def _on_set_parameters(self, params):
        for p in params:
            if p.name == 'undock_speed':
                self._undock_speed = float(p.value)
                self.get_logger().info(f'Dynamically updated undock_speed to {self._undock_speed:.3f} m/s')
            elif p.name == 'dock_speed':
                self._dock_speed = float(p.value)
                self.get_logger().info(f'Dynamically updated dock_speed to {self._dock_speed:.3f} m/s')
        return SetParametersResult(successful=True)

    def _on_goal(self, _request) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _on_tick(self) -> None:
        waiters, self._tick_waiters = self._tick_waiters, []
        for f in waiters:
            if not f.done():
                f.set_result(None)

        in_zone = self._is_in_dock_zone()
        if in_zone != self._in_dock_zone:
            self._in_dock_zone = in_zone
            self.get_logger().info(
                f'Dock zone safety lock changed: in_dock_zone={in_zone} '
                f'(teleop {"LOCKED" if in_zone else "UNLOCKED"})')
            self._dock_zone_lock_pub.publish(Bool(data=in_zone))
            self._in_dock_zone_pub.publish(Bool(data=in_zone))
        elif in_zone:
            # Refresh lock while in dock zone so twist_mux timeout: 1.0 does not expire
            self._dock_zone_lock_pub.publish(Bool(data=True))

    def _on_robot_mode(self, msg: String) -> None:
        self._robot_mode = msg.data
        if self._robot_mode == 'mapping' and self._in_dock_zone:
            self._in_dock_zone = False
            self._dock_zone_lock_pub.publish(Bool(data=False))
            self._in_dock_zone_pub.publish(Bool(data=False))
            self.get_logger().info('Mapping mode active: dock zone teleop lock released.')

    def _on_teleop_cmd(self, msg: Twist) -> None:
        if self._is_in_dock_zone():
            if abs(msg.linear.x) > 0.001 or abs(msg.angular.z) > 0.001:
                now = time.monotonic()
                if now - self._last_teleop_warn_time > 2.0:
                    self._last_teleop_warn_time = now
                    self.get_logger().warn(
                        'Manual teleop command blocked by dock zone safety interlock! '
                        'Robot is inside dock zone. Undock first before driving manually.')

    async def _tick(self) -> None:
        fut = Future()
        self._tick_waiters.append(fut)
        await fut

    async def _sleep(self, sec: float) -> None:
        end = time.monotonic() + sec
        while time.monotonic() < end:
            await self._tick()

    def _on_tag(self, msg: Float32MultiArray) -> None:
        if len(msg.data) >= 8 and msg.data[0] > 0.5:
            self._tag = list(msg.data)
            self._tag_stamp = time.monotonic()

    def _on_batt(self, msg: BatteryState) -> None:
        self._power = msg.power_supply_status
        self._batt_current = getattr(msg, 'current', 0.0)
        # ONLY stop wheels on charger contact when actively docking (reversing into charger)
        if self._charging() and self._busy and self._status in ('servo', 'blind_creep', 'searching'):
            # Immediate wheel stop the millisecond electrodes touch charger
            self._stop()

        is_charging = self._charging()
        if is_charging:
            if not self._docked:
                self._docked = True
                self.get_logger().info(
                    'Battery charging/dock contact detected — inferring robot is parked at dock.')
                if self._dock_pose is not None:
                    self._dock_pose_pub.publish(self._dock_pose)
            if self._status != 'undocking':
                self._set_status(
                    'full' if msg.power_supply_status in (BatteryState.POWER_SUPPLY_STATUS_FULL,
                                                          BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING)
                    else 'charging')
        elif self._status != 'undocking':
            # Not charging
            outside_slot = not self._is_spatially_in_dock_slot()
            if outside_slot:
                if self._docked:
                    self._docked = False
                    self.get_logger().info('Robot outside dock slot and not charging — cleared docked flag.')
                if self._status not in ('docking', 'staging', 'servo', 'blind_creep', 'searching', 'navigating'):
                    self._set_status('undocked')
        self._docked_state_known = True

    def _on_odom(self, msg: Odometry) -> None:
        self._odom = msg
        if not self._require_charge and self._docked and not self._busy:
            speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
            if speed > 0.05:
                self._docked = False
                self._power = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
                self._set_status('undocked')
                self.get_logger().info('Robot moved in simulation — marked undocked.')

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        self._amcl_pose = msg
        self._amcl_pose_stamp = time.monotonic()

    def _amcl_converged(self, target_cov: float = 0.15, target_cov_yaw: float = 0.15) -> bool:
        if self._amcl_pose is None:
            return False
        # Freshness check: must have received pose update recently
        if (time.monotonic() - getattr(self, '_amcl_pose_stamp', 0.0)) > 3.0:
            return False
        cov = self._amcl_pose.pose.covariance
        if len(cov) >= 36:
            cx = float(cov[0])
            cy = float(cov[7])
            cyaw = float(cov[35])
            return cx < target_cov and cy < target_cov and cyaw < target_cov_yaw
        return False

    def _charging(self) -> bool:
        if not self._require_charge:
            return self._docked

        # Never consider charging while actively executing undock roll-off
        if self._status == 'undocking':
            return False

        batt_current = getattr(self, '_batt_current', 0.0)
        power = getattr(self, '_power', None)

        # 1. Hardware current ground truth: positive current flowing into the pack (>50mA)
        # proves physical electrical contact with the energized charging dock.
        if batt_current > 0.05:
            return True

        # 2. Active BMS charging status:
        if power == BatteryState.POWER_SUPPLY_STATUS_CHARGING and batt_current > -0.05:
            return True

        # 3. Battery full float on charger:
        # BMS reports FULL, NOT_CHARGING, or brief standby DISCHARGING while
        # trickle-cutting at 100%. If already docked inside the slot with normal
        # standby draw (>-0.35A), keep docked/full state to prevent 100% flicker.
        if power in (BatteryState.POWER_SUPPLY_STATUS_FULL, BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING):
            if batt_current > -0.25 and self._is_spatially_in_dock_slot():
                return True
        if self._docked and power == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING:
            if batt_current > -0.35 and self._is_spatially_in_dock_slot():
                return True

        return False

    def _in_view(self) -> bool:
        return (self._tag is not None
                and time.monotonic() - self._tag_stamp < self._marker_timeout)

    def _fid2pos(self):
        x = float(self._tag[2])
        z = float(self._tag[4])
        yaw = float(self._tag[7])
        theta = math.atan2(x, z)
        r = math.hypot(x, z)
        beta = theta + yaw
        return theta, beta, r

    def _get_dock_relative_pose(self) -> tuple[Optional[float], Optional[float]]:
        """Returns (x_rel, y_rel) of robot position relative to dock pose in dock's local frame.
        x_rel: longitudinal distance in front of dock (positive is forward towards standoff).
        y_rel: lateral distance perpendicular to dock centerline (positive is left)."""
        if self._dock_pose is None:
            return None, None

        rx, ry = None, None
        if self._amcl_pose is not None:
            rx = float(self._amcl_pose.pose.pose.position.x)
            ry = float(self._amcl_pose.pose.pose.position.y)
        elif self._odom is not None:
            rx = float(self._odom.pose.pose.position.x)
            ry = float(self._odom.pose.pose.position.y)

        if rx is None or ry is None:
            return None, None

        dx = rx - float(self._dock_pose.pose.position.x)
        dy = ry - float(self._dock_pose.pose.position.y)

        q = self._dock_pose.pose.orientation
        dock_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        x_rel = dx * math.cos(dock_yaw) + dy * math.sin(dock_yaw)
        y_rel = -dx * math.sin(dock_yaw) + dy * math.cos(dock_yaw)
        return x_rel, y_rel

    def _is_in_dock_zone(self) -> bool:
        """Determines if the robot is inside the docking zone bounding box
        (extending from behind the dock charger up to the standoff mark in front,
        and spanning symmetrically left and right by the standoff distance).
        Any manual teleop is blocked within this zone to prevent disturbing the dock.
        Once undocked, manual teleop is unlocked so the operator can drive or relocalize."""
        # 0. Mapping/SLAM mode never locks teleop: operator must be able to drive
        # off the dock and around the site to scan a new map.
        if self._robot_mode == 'mapping':
            return False

        # 1. Ground truth electrical contact:
        if self._charging():
            return True

        # 2. Docking state machine states:
        if self._status in ('charging', 'full', 'docked', 'docking', 'undocking'):
            return True

        # 3. If undocked and not charging/not deep in dock slot, teleop MUST be unlocked!
        # This guarantees operator can drive the robot freely after pressing Undock.
        if self._status == 'undocked' and not self._is_spatially_in_dock_slot():
            return False

        if self._docked:
            return True

        # 4. Physical dock slot check: always locked if sitting deep inside charger slot
        if self._is_spatially_in_dock_slot():
            return True

        # 5. Fail-safe for delocalized AMR:
        # If AMCL is delocalized, map pose cannot be trusted to infer dock zone.
        # Locking teleop on a delocalized robot completely immobilizes the machine.
        if not self._amcl_converged():
            return False

        # 6. Camera tag detection (when facing or reversing near dock tag):
        # Standoff mark is the safe exit; dock zone boundary is strictly inside standoff.
        zone_longitudinal_limit = max(0.40, self._standoff - 0.10)
        lat_limit = max(0.60, self._standoff)

        if self._in_view() and self._tag:
            try:
                # Tag frame: z is longitudinal depth, x is lateral offset
                z = float(self._tag[4])
                x = float(self._tag[2])
                if z < zone_longitudinal_limit and abs(x) <= lat_limit:
                    return True
            except Exception:
                pass

        # 7. Map/odom bounding box check (relative to dock pose):
        x_rel, y_rel = self._get_dock_relative_pose()
        if x_rel is not None and y_rel is not None:
            # Box: from -0.35m behind dock up to just before standoff mark,
            # and left/right by the standoff distance (+/- standoff)
            if -0.35 <= x_rel < zone_longitudinal_limit and abs(y_rel) <= lat_limit:
                return True

        return False

    def _is_spatially_in_dock_slot(self) -> bool:
        """Determines if the robot is physically inside the dock slot / funnel
        based purely on tag depth and dock-relative coordinates (no charging status check)."""
        if self._in_view() and self._tag:
            try:
                z = float(self._tag[4])
                if z < 0.40:
                    return True
            except Exception:
                pass

        x_rel, y_rel = self._get_dock_relative_pose()
        if x_rel is not None and y_rel is not None:
            # Slot: from -0.30m behind dock to +0.38m in front (inside mechanical dock slot), and +/- 0.35m left/right
            if -0.30 <= x_rel <= 0.38 and abs(y_rel) <= 0.35:
                return True

        return False

    def _is_inside_dock_slot(self) -> bool:
        """Determines if the robot is deep inside the dock slot / funnel
        (near the charger contacts, where in-place rotation would strike the dock
        or Nav2 would abort with 'Start occupied')."""
        if self._charging():
            return True
        if self._docked and self._status in ('charging', 'full', 'docked'):
            return True
        return self._is_spatially_in_dock_slot()

    def _set_status(self, status: str) -> None:
        if self._status != status:
            self.get_logger().info(f'dock state -> {status}')
        self._status = status
        self._publish_status()

    def _publish_status(self) -> None:
        self._status_pub.publish(String(data=self._status))
        self._in_dock_zone = self._is_in_dock_zone()
        self._dock_zone_lock_pub.publish(Bool(data=self._in_dock_zone))
        self._in_dock_zone_pub.publish(Bool(data=self._in_dock_zone))

    def _drive(self, lin: float, ang: float, effort_boost: float = 1.0) -> None:
        lin = float(lin)
        ang = float(ang)
        if lin or ang:
            half = self._wheel_sep / 2.0
            slower = min(abs(lin - ang * half), abs(lin + ang * half))
            if 0.0 < slower < self._wheel_break_mps:
                max_scale = self._wheel_floor_max_scale * max(1.0, effort_boost)
                scale = min(max_scale, (self._wheel_break_mps / slower) * effort_boost)
                lin *= scale
                ang *= scale
            elif effort_boost > 1.0:
                lin *= effort_boost
                ang *= effort_boost
        t = Twist()
        t.linear.x = lin
        t.angular.z = ang
        self._cmd.publish(t)

    def _stop(self) -> None:
        for _ in range(3):
            self._cmd.publish(Twist())

    async def _turn(self, radians: float, speed: float | None = None, stop_when=None) -> bool:
        """Closed-loop encoder angle turn: uses odometry to rotate precisely
        by the requested angle with P-control. Stops immediately if stop_when() is True."""
        max_w = abs(speed) if speed is not None else self._max_omega
        start_yaw = self._odom_yaw()
        if start_yaw is None:
            # Fallback to timed if odometry is unavailable
            period = max(abs(radians) / max_w, self._min_turn_period)
            rate = max_w if radians > 0 else -max_w
            end = time.monotonic() + period
            while time.monotonic() < end:
                if stop_when is not None and stop_when():
                    break
                self._drive(0.0, rate)
                await self._tick()
            self._stop()
            await self._sleep(self._settle)
            return True

        # In robot frame: turning left/CCW is positive radians, turning right/CW is negative radians
        target_yaw = (start_yaw + radians + math.pi) % (2.0 * math.pi) - math.pi
        deadline = time.monotonic() + max(3.0, (abs(radians) / max(0.05, max_w)) * 2.5)

        while time.monotonic() < deadline:
            if stop_when is not None and stop_when():
                self._stop()
                await self._sleep(self._settle)
                return False

            current_yaw = self._odom_yaw()
            if current_yaw is None:
                break

            err = (target_yaw - current_yaw + math.pi) % (2.0 * math.pi) - math.pi
            if abs(err) < 0.025:  # ~1.4 degrees deadband
                break

            # Closed-loop P-controller on heading error
            kp = 1.0
            omega = max(-max_w, min(max_w, kp * err))
            if abs(omega) < 0.04:
                omega = 0.04 if err > 0 else -0.04

            self._drive(0.0, omega)
            await self._tick()

        self._stop()
        await self._sleep(self._settle)
        return True

    async def _settle_and_check_charging(self, maintain_push: bool = False, push_lin: float = 0.0) -> bool:
        """Give the battery controller's charging status time to catch up
        with real physical contact before reporting failure — contact can
        precede the status update by several seconds.
        If maintain_push is True, keeps gentle contact pressure so spring-loaded
        dock electrodes do not push the AMR away and break electrical connection."""
        if not self._require_charge:
            self._docked = True
            self._power = BatteryState.POWER_SUPPLY_STATUS_CHARGING
            return True
        end = time.monotonic() + self._settle + self._stall_charge_wait
        while time.monotonic() < end:
            if self._charging():
                self._stop()
                return True
            if maintain_push and push_lin:
                # Maintain minimal holding pressure against the contact springs
                self._drive(push_lin * 0.75, 0.0, effort_boost=1.0)
            await self._tick()
        self._stop()
        return self._charging()

    async def _jog(self, distance: float, speed: Optional[float] = None,
                    angular: float = 0.0, push_effort: bool = False) -> bool:
        rate = speed if speed is not None else self._v_rate
        period = abs(distance) / rate
        lin = -rate if distance > 0 else rate
        # When pushing against friction in a narrow funnel, allow extra time margin
        end = time.monotonic() + period * (1.8 if push_effort else 1.0)
        origin = None
        if self._odom is not None:
            p = self._odom.pose.pose.position
            origin = (p.x, p.y)
        stalled_since = None
        effort_boost = 1.0
        while time.monotonic() < end:
            if self._charging():
                self._stop()
                return True
            if self._odom is not None and origin is not None:
                p = self._odom.pose.pose.position
                travelled = math.hypot(p.x - origin[0], p.y - origin[1])
                speed_now = abs(self._odom.twist.twist.linear.x)

                if push_effort:
                    # If sidewall friction in the narrow funnel slows down the robot,
                    # incrementally increase effort/torque without raising nominal target speed
                    if speed_now < rate * 0.75:
                        effort_boost = min(self._blind_push_max_scale, effort_boost + 0.1)
                    elif speed_now >= rate * 0.95:
                        effort_boost = max(1.0, effort_boost - 0.05)

                if travelled > self._stall_min_travel and speed_now < self._stall_speed:
                    now = time.monotonic()
                    stalled_since = stalled_since or now
                    if now - stalled_since > self._stall_confirm:
                        if not push_effort:
                            self._stop()
                        self.get_logger().info(
                            'jog: stalled (odom speed near zero) — '
                            'settling and verifying charging contact')
                        return await self._settle_and_check_charging(maintain_push=push_effort, push_lin=lin)
                else:
                    stalled_since = None
            self._drive(lin, angular, effort_boost=effort_boost if push_effort else 1.0)
            await self._tick()
        if not push_effort:
            self._stop()
        return await self._settle_and_check_charging(maintain_push=push_effort, push_lin=lin)

    def _odom_yaw(self) -> Optional[float]:
        if self._odom is None:
            return None
        q = self._odom.pose.pose.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _amcl_yaw(self) -> Optional[float]:
        if self._amcl_pose is None:
            return None
        q = self._amcl_pose.pose.pose.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    async def _turn_to_map_heading(self, target_map_yaw: float) -> bool:
        current_map_yaw = self._amcl_yaw()
        if current_map_yaw is None:
            self.get_logger().warn('dock: amcl_pose unavailable — skipping map heading alignment')
            return False
        yaw_diff = (target_map_yaw - current_map_yaw + math.pi) % (2.0 * math.pi) - math.pi
        self.get_logger().info(
            f'dock: staging reached — aligning heading to dock: current {math.degrees(current_map_yaw):.1f} deg, '
            f'target {math.degrees(target_map_yaw):.1f} deg (turning {math.degrees(yaw_diff):+.1f} deg)')
        if abs(yaw_diff) < 0.05:
            return True
        return await self._turn(yaw_diff)

    async def _recover_localization(self, parent_goal_handle=None) -> bool:
        """Attempt autonomous recovery from AMCL delocalization or lost staging path:
        1. Calls /reinitialize_global_localization to disperse AMCL particles.
        2. Executes an active 360-degree rotation while rear camera searches for dock tag
           and AMCL resamples against laser scans.
        3. Stops immediately if AprilTag is locked or AMCL covariance converges.
        Returns True if tag is locked or AMCL converges, False otherwise."""
        self.get_logger().warn('Staging navigation failed — starting autonomous relocalization & visual tag search...')
        self._set_status('searching')
        await self._set_camera(True)

        if self._in_view():
            self.get_logger().info('AprilTag already visible before recovery turn!')
            return True

        # Disperse AMCL particles across map if service is available
        dispersed = False
        if self._reinit_amcl_client.wait_for_service(timeout_sec=2.0):
            try:
                await self._reinit_amcl_client.call_async(Empty.Request())
                dispersed = True
                self.get_logger().info('AMCL particles dispersed across map for relocalization')
            except Exception as e:
                self.get_logger().warn(f'Failed to call reinitialize_global_localization: {e}')

        await self._sleep(0.5)
        start_time = time.monotonic()

        def _check_stop() -> bool:
            if parent_goal_handle is not None and parent_goal_handle.is_cancel_requested:
                return True
            if self._in_view():
                return True
            # Require at least 2.0s of rotation after particle dispersal before accepting convergence
            if dispersed and (time.monotonic() - start_time) > 2.0 and self._amcl_converged():
                return True
            return False

        # First scan turn: 360 degrees CCW (2 * pi) at 0.35 rad/s
        await self._turn(2.0 * math.pi, speed=0.35, stop_when=_check_stop)

        if self._in_view():
            self.get_logger().info('Recovery turn succeeded: AprilTag acquired in camera!')
            return True
        if dispersed and self._amcl_converged():
            self.get_logger().info('Recovery turn succeeded: AMCL converged onto map!')
            return True

        if parent_goal_handle is not None and parent_goal_handle.is_cancel_requested:
            return False

        # Second scan turn: 360 degrees CW in reverse if first turn did not converge
        await self._sleep(0.4)
        start_time = time.monotonic()
        await self._turn(-2.0 * math.pi, speed=0.35, stop_when=_check_stop)

        if self._in_view():
            self.get_logger().info('Reverse recovery turn succeeded: AprilTag acquired in camera!')
            return True
        if dispersed and self._amcl_converged():
            self.get_logger().info('Reverse recovery turn succeeded: AMCL converged onto map!')
            return True

        self.get_logger().warn('Autonomous relocalization turn did not acquire tag or converge AMCL')
        return False

    async def _drive_straight(self, distance: float,
                              speed: Optional[float] = None,
                              is_canceled=None) -> bool:
        """Closed-loop straight line: distance comes from odometry (not a
        timer) and heading is actively held to the starting yaw, so drift
        is corrected as it happens. Positive distance drives forward.
        Returns False only on a genuine physical stall or user cancellation."""
        rate = speed if speed is not None else self._v_rate
        lin = rate if distance > 0 else -rate
        target = abs(distance)
        start_yaw = self._odom_yaw()
        origin = None
        if self._odom is not None:
            p = self._odom.pose.pose.position
            origin = (p.x, p.y)
        if origin is None or start_yaw is None:
            self.get_logger().warn(
                'straight drive: no odometry — falling back to timed jog')
            return await self._jog_plain(distance, speed=speed)
        deadline = time.monotonic() + (target / rate) * 3.0 + 5.0
        stalled_since = None
        while time.monotonic() < deadline:
            if is_canceled is not None and is_canceled():
                self._stop()
                self.get_logger().info('straight drive canceled by request')
                await self._sleep(self._settle)
                return False
            p = self._odom.pose.pose.position
            travelled = math.hypot(p.x - origin[0], p.y - origin[1])
            if travelled >= target:
                break
            speed_now = abs(self._odom.twist.twist.linear.x)
            if travelled > self._stall_min_travel and speed_now < self._stall_speed:
                now = time.monotonic()
                stalled_since = stalled_since or now
                if now - stalled_since > self._stall_confirm:
                    self._stop()
                    self.get_logger().info(
                        f'straight drive: stalled (travelled={travelled:.3f}m, speed={speed_now:.4f}m/s) — stopping')
                    await self._sleep(self._settle)
                    return False
            else:
                stalled_since = None
            err = (self._odom_yaw() - start_yaw + math.pi) % (2.0 * math.pi) - math.pi
            omega = max(-self._straight_max_omega,
                        min(self._straight_max_omega, -self._straight_kp * err))
            self._drive(lin, omega)
            await self._tick()
        self._stop()
        await self._sleep(self._settle)
        return True

    async def _clear_dock(self) -> None:
        """Drive forward off the dock before reporting failure. The dock is
        behind the robot (rear camera), so forward is away from it — this
        keeps the next attempt's staging rotation from grinding against the
        dock while the robot is still pressed into it."""
        if self._retreat_on_fail <= 0.0:
            return
        self.get_logger().info(
            f'clearing dock: driving forward {self._retreat_on_fail:.2f}m '
            'before reporting failure')
        await self._drive_straight(self._retreat_on_fail, speed=self._undock_speed)

    async def _jog_plain(self, distance: float, speed: Optional[float] = None) -> bool:
        """Drive straight for  (positive = forward). Returns False
        only on a genuine physical stall (odometry shows no real motion) —
        no charging check, used outside the dock-approach context."""
        rate = speed if speed is not None else self._v_rate
        period = abs(distance) / rate
        lin = rate if distance > 0 else -rate
        end = time.monotonic() + period
        origin = None
        if self._odom is not None:
            p = self._odom.pose.pose.position
            origin = (p.x, p.y)
        stalled_since = None
        while time.monotonic() < end:
            if self._odom is not None and origin is not None:
                p = self._odom.pose.pose.position
                travelled = math.hypot(p.x - origin[0], p.y - origin[1])
                speed_now = abs(self._odom.twist.twist.linear.x)
                if travelled > self._stall_min_travel and speed_now < self._stall_speed:
                    now = time.monotonic()
                    stalled_since = stalled_since or now
                    if now - stalled_since > self._stall_confirm:
                        self._stop()
                        self.get_logger().info(
                            'undock jog: stalled (odom speed near zero) — stopping')
                        await self._sleep(self._settle)
                        return False
                else:
                    stalled_since = None
            self._drive(lin, 0.0)
            await self._tick()
        self._stop()
        await self._sleep(self._settle)
        return True

    async def _set_camera(self, active: bool) -> None:
        timeout = 0.5 if not self._require_charge else 3.0
        if not self._camera_client.wait_for_service(timeout_sec=timeout):
            self.get_logger().warn('camera/set_active unavailable')
            return
        req = SetBool.Request()
        req.data = active
        try:
            await self._camera_client.call_async(req)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'camera/set_active({active}) failed: {exc}')

    def _dock_pose_at_map_origin(self) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position = Point(x=-self._dock_origin_offset, y=0.0, z=0.0)
        pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        return pose

    def _staging_pose_for(self, dock_pose: PoseStamped) -> PoseStamped:
        q = dock_pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        staging = PoseStamped()
        staging.header.frame_id = dock_pose.header.frame_id or 'map'
        staging.header.stamp = self.get_clock().now().to_msg()
        staging.pose.position = Point(
            x=dock_pose.pose.position.x + math.cos(yaw) * self._standoff,
            y=dock_pose.pose.position.y + math.sin(yaw) * self._standoff,
            z=0.0,
        )
        staging.pose.orientation = Quaternion(
            x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))
        self._saved_standoff_pose = staging
        return staging

    async def _navigate_to_staging(self, dock_pose: PoseStamped,
                                    parent_goal_handle=None) -> bool:
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            if self._nav_client.server_is_ready():
                break
            if parent_goal_handle is not None and parent_goal_handle.is_cancel_requested:
                return False
            await self._tick()
        else:
            self.get_logger().error('navigate_to_pose action server not available after 30s')
            return False
        staging = self._staging_pose_for(dock_pose)
        self.get_logger().info(
            f'navigating to staging pose ({staging.pose.position.x:.2f}, '
            f'{staging.pose.position.y:.2f}) — {self._standoff:.2f}m from dock')
        deadline = time.monotonic() + self._staging_timeout
        goal_handle = None
        while time.monotonic() < deadline:
            if parent_goal_handle is not None and parent_goal_handle.is_cancel_requested:
                return False
            staging.header.stamp = self.get_clock().now().to_msg()
            nav_goal = NavigateToPose.Goal()
            nav_goal.pose = staging
            send_fut = self._nav_client.send_goal_async(nav_goal)
            while not send_fut.done():
                if parent_goal_handle is not None and parent_goal_handle.is_cancel_requested:
                    return False
                if time.monotonic() > deadline:
                    return False
                await self._tick()
            candidate = send_fut.result()
            if candidate.accepted:
                goal_handle = candidate
                break
            self.get_logger().warn(
                'navigate_to_pose rejected the staging goal (server not '
                'active yet?) — retrying')
            await self._sleep(1.0)
        if goal_handle is None:
            return False
        result_fut = goal_handle.get_result_async()
        while not result_fut.done():
            if parent_goal_handle is not None and parent_goal_handle.is_cancel_requested:
                self.get_logger().info('staging navigation: dock canceled by user — canceling Nav2 staging goal')
                try:
                    await goal_handle.cancel_goal_async()
                except Exception:
                    pass
                return False
            if self._charging() and self._is_spatially_in_dock_slot():
                self.get_logger().info('staging navigation: robot already on charger — skipping staging')
                try:
                    await goal_handle.cancel_goal_async()
                except Exception:
                    pass
                return True
            # Early visual lock: if AprilTag is clearly visible in the camera and the robot
            # has arrived near the standoff zone, hand off to visual servoing immediately
            # without waiting for Nav2 to fight obstacle inflation on the staging waypoint.
            if self._in_view() and self._tag is not None:
                try:
                    tag_z = float(self._tag[4])
                    x_rel, y_rel = self._get_dock_relative_pose()
                    if tag_z <= (self._standoff + 0.60) and (y_rel is None or abs(y_rel) <= 0.50):
                        self.get_logger().info(
                            f'staging navigation: AprilTag locked (z={tag_z*100:.1f}cm) in standoff zone — '
                            'canceling Nav2 staging and engaging visual servoing directly')
                        try:
                            await goal_handle.cancel_goal_async()
                        except Exception:
                            pass
                        return True
                except Exception:
                    pass
            if time.monotonic() > deadline:
                self.get_logger().warn('staging navigation exceeded staging_timeout — canceling')
                await goal_handle.cancel_goal_async()
                return False
            await self._tick()
        res = result_fut.result()
        if res.status != GoalStatus.STATUS_SUCCEEDED:
            # Fallback when robot is already close to or in front of the dock
            x_rel, y_rel = self._get_dock_relative_pose()
            if x_rel is not None and y_rel is not None and -0.20 <= x_rel < self._standoff and abs(y_rel) <= 0.45:
                dist = self._standoff - x_rel
                self.get_logger().warn(
                    f'Nav2 staging reported status {res.status}, but robot is on dock axis (x_rel={x_rel:.2f}m) — '
                    f'driving straight forward {dist:.2f}m to reach standoff')
                await self._drive_straight(
                    dist, speed=self._undock_speed,
                    is_canceled=lambda: (parent_goal_handle is not None and parent_goal_handle.is_cancel_requested))
            else:
                return False

        # RPP with use_rotate_to_heading: false reaches XY tolerance without rotating
        # to the goal orientation. Explicitly align robot heading to standoff orientation
        # so the rear camera directly faces the dock marker.
        q = staging.pose.orientation
        target_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        await self._turn_to_map_heading(target_yaw)
        return True

    async def _execute_dock(self, goal_handle):
        self._busy = True
        try:
            goal: DockRobot.Goal = goal_handle.request
            if not goal.use_dock_id:
                self._on_dock_pose_set(goal.dock_pose)
            dock_pose = self._dock_pose

            self._set_status('docking')

            # If the robot is physically inside the dock slot (charging or uncharged),
            # gently roll forward off the dock into the standoff area so it can see the marker
            # and achieve clean alignment without colliding with dock funnel or failing with 'Start occupied':
            if self._is_inside_dock_slot():
                self.get_logger().info('dock: robot is inside dock slot — rolling forward to standoff before alignment')
                self._set_status('undocking')
                await self._drive_straight(
                    self._undock_distance,
                    speed=self._undock_speed,
                    is_canceled=lambda: goal_handle.is_cancel_requested)
                self._docked = False
                self._power = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
                self._set_status('undocked')
                if goal_handle.is_cancel_requested:
                    self._stop()
                    goal_handle.canceled()
                    return DockRobot.Result(success=False, error_msg='cancelled')
            else:
                self._docked = False
                self._power = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING

            deadline = time.monotonic() + self._max_run
            await self._set_camera(True)

            # Check if tag is already visible in rear camera (e.g. manually placed or right after undock)
            # If so, proceed directly to servo without staging nav or in-place sweep!
            tag_already_visible = False
            for _ in range(12):
                if self._in_view():
                    tag_already_visible = True
                    break
                await self._sleep(0.1)

            if tag_already_visible:
                self.get_logger().info('dock: tag already in camera view — skipping staging nav, starting visual servoing directly')
            elif dock_pose is not None:
                self._set_status('staging')
                staging_ok = await self._navigate_to_staging(dock_pose, parent_goal_handle=goal_handle)
                if not staging_ok and not self._in_view():
                    if goal_handle.is_cancel_requested:
                        self._stop()
                        goal_handle.canceled()
                        self._set_status('undocked')
                        return DockRobot.Result(success=False, error_msg='cancelled')
                    self.get_logger().warn('Staging navigation failed — attempting autonomous relocalization & visual recovery...')
                    recovered = await self._recover_localization(parent_goal_handle=goal_handle)
                    if not self._in_view() and recovered and self._amcl_converged():
                        self.get_logger().info('AMCL re-localized successfully; retrying navigation to staging pose...')
                        self._set_status('staging')
                        staging_ok = await self._navigate_to_staging(dock_pose, parent_goal_handle=goal_handle)

                if not staging_ok and not self._in_view():
                    self._stop()
                    if goal_handle.is_cancel_requested:
                        goal_handle.canceled()
                        self._set_status('undocked')
                        return DockRobot.Result(success=False, error_msg='cancelled')
                    self.get_logger().error('failed to reach staging pose and tag not visible after recovery')
                    self._set_status('docking_failed')
                    goal_handle.abort()
                    return DockRobot.Result(
                        success=False, error_msg='failed to reach staging pose')
            else:
                self.get_logger().warn(
                    'no dock pose configured — attempting visual servoing directly')

            if self._in_view():
                self.get_logger().info('dock: tag in camera view — skipping search sweep, starting visual servoing')
                self._set_status('servo')
            else:
                self.get_logger().info('dock: tag not yet in view — entering search sweep')
                self._set_status('searching')
            omega_cmd = 0.0
            blind_yaw = 0.0
            approach = 1
            last_log = 0.0
            last_seen_tag_x: Optional[float] = None
            last_seen_z: Optional[float] = None
            filt_alpha = filt_beta = filt_r = None
            servo_loss_count = 0
            sweep_step = 0

            while True:
                if goal_handle.is_cancel_requested:
                    self._stop()
                    goal_handle.canceled()
                    self._set_status('undocked')
                    return DockRobot.Result(success=False, error_msg='cancelled')
                if self._charging():
                    self._stop()
                    self._docked = True
                    self._power = BatteryState.POWER_SUPPLY_STATUS_CHARGING
                    self._set_status(
                        'full' if self._power == BatteryState.POWER_SUPPLY_STATUS_FULL
                        else 'charging')
                    goal_handle.succeed()
                    return DockRobot.Result(success=True)
                if time.monotonic() > deadline:
                    self._stop()
                    await self._clear_dock()
                    self._set_status('docking_failed')
                    goal_handle.abort()
                    return DockRobot.Result(
                        success=False,
                        error_msg=f'docking timed out after {approach} '
                                  f'approach(es)')

                if self._status == 'searching':
                    if self._in_view():
                        self._stop()
                        omega_cmd = 0.0
                        filt_alpha = filt_beta = filt_r = None
                        sweep_step = 0
                        self._set_status('servo')
                    else:
                        # Close to dock: never execute in-place rotational sweep; creep straight into funnel
                        if (last_seen_z is not None and last_seen_z < self._blind_fallback_r) or (filt_r is not None and filt_r < self._blind_fallback_r):
                            self._stop()
                            self.get_logger().info(
                                f'searching: close to dock (z={last_seen_z*100 if last_seen_z else 0:.1f}cm < {self._blind_fallback_r*100:.0f}cm) — creeping straight without sweeping')
                            self._set_status('blind_creep')
                            continue

                        # Alternating oscillating sweep (+ - + -) with bounded angles
                        sweep_step += 1
                        sign = -1.0 if (last_seen_tag_x is None or last_seen_tag_x < 0) else 1.0
                        step_sign = sign if (sweep_step % 2 == 1) else -sign
                        sweep_mag = min(0.35, 0.18 * ((sweep_step + 1) // 2))
                        turn_angle = step_sign * sweep_mag
                        self.get_logger().info(
                            f'searching: sweep step {sweep_step} -> turning {math.degrees(turn_angle):+.1f} deg (alternating)')
                        await self._turn(turn_angle, stop_when=self._in_view)
                    continue

                if self._status == 'servo':
                    if not self._in_view():
                        servo_loss_count += 1
                        if servo_loss_count < 14:
                            # Transient frame drop or detection jitter: hold heading and crawl gently
                            self._drive(-0.010, 0.0)
                            await self._tick()
                            continue

                        # Confirmed tag loss after 14 consecutive ticks (~1.4s)
                        servo_loss_count = 0
                        # If we were already close to the dock / entering the funnel,
                        # do NOT rotate in place (sweep)! Creep straight back instead.
                        if (filt_r is not None and filt_r < self._blind_fallback_r) or (last_seen_z is not None and last_seen_z < self._blind_fallback_r):
                            self._stop()
                            blind_yaw = (filt_beta - filt_alpha) if (filt_beta is not None and filt_alpha is not None) else 0.0
                            self.get_logger().info(
                                f'servo: tag lost at close range (r={filt_r if filt_r else last_seen_z:.3f}m < {self._blind_fallback_r:.2f}m) '
                                'inside funnel — creeping blind directly without in-place sweep')
                            self._set_status('blind_creep')
                            continue
                        self._stop()
                        sweep_step = 0
                        self._set_status('searching')
                        continue

                    # Reset debounce counter and sweep counter when tag is visible
                    servo_loss_count = 0
                    sweep_step = 0

                    raw_alpha, raw_beta, raw_r = self._fid2pos()
                    if filt_alpha is None:
                        filt_alpha, filt_beta, filt_r = raw_alpha, raw_beta, raw_r
                    else:
                        w = self._servo_filter_weight
                        filt_alpha += w * (raw_alpha - filt_alpha)
                        filt_beta += w * (raw_beta - filt_beta)
                        filt_r += w * (raw_r - filt_r)
                    alpha, beta, r = filt_alpha, filt_beta, filt_r

                    tag_x = float(self._tag[2])
                    tag_z = float(self._tag[4])
                    tag_yaw = float(self._tag[7])
                    last_seen_tag_x = tag_x
                    last_seen_z = tag_z

                    # Continuously visual servo as long as tag is visible in frame!
                    # Only transition to blind_creep if the tag exceeds the frame boundaries and is lost.

                    # Pure Bearing Centering with Close-Range Rate Tapering (> 28cm distance):
                    # Bearing theta = atan2(x, z) points directly at the dock tag center
                    theta = math.atan2(tag_x, tag_z)

                    # Tight deadband of 0.008 rad (~0.45 deg, ~3mm at 40cm) ensures continuous centering
                    if abs(theta) > 0.008:
                        # Taper max turn rate close to dock to prevent edge-trimming and blur:
                        # Far (>45cm): up to max_omega (0.08 rad/s = 4.6 deg/s) for quick capture
                        # Near (<=45cm): capped at 0.035 rad/s (2.0 deg/s) for ultra-gentle micro-alignment
                        if tag_z > 0.45:
                            max_ang = self._max_omega
                        elif tag_z > 0.25:
                            max_ang = 0.035
                        else:
                            max_ang = 0.020
                        cmd = -0.65 * theta
                        target = max(-max_ang, min(max_ang, cmd))
                    else:
                        target = 0.0

                    step = self._omega_slew * _TICK
                    omega_cmd += max(-step, min(step, target - omega_cmd))

                    # Staged Approach Velocity (smooth deceleration as robot nears dock):
                    # Far (>0.60m): self._dock_speed (doubled to ~0.13 m/s)
                    # Medium (0.35m - 0.60m): ~62% of dock_speed (0.080 m/s)
                    # Close (0.20m - 0.35m): ~35% of dock_speed (0.045 m/s)
                    # Final (<=0.20m): 0.022 m/s (enough momentum for trailing alignment into charging contacts)
                    max_dock_v = self._dock_speed
                    if tag_z > 0.60:
                        v_stage = max_dock_v
                    elif tag_z > 0.35:
                        v_stage = max(0.040, max_dock_v * 0.62)
                    elif tag_z > 0.20:
                        v_stage = max(0.030, max_dock_v * 0.35)
                    else:
                        v_stage = 0.022

                    # Slow down to gentle crawl during active angular turns to avoid compound motion blur
                    turn_fraction = abs(target) / max(1e-3, self._max_omega)
                    v = v_stage * max(0.25, 1.0 - 0.75 * turn_fraction)

                    now_log = time.monotonic()
                    if now_log - last_log > 1.0:
                        last_log = now_log
                        self.get_logger().info(
                            f'servo: x={tag_x * 100:+.1f}cm '
                            f'z={tag_z * 100:.1f}cm '
                            f'yaw={math.degrees(tag_yaw):+.1f}deg '
                            f'v={v:+.3f} omega={omega_cmd:+.3f}')

                    self._drive(-v, omega_cmd)
                    await self._tick()
                    continue

                if self._status == 'blind_creep':
                    if self._charging():
                        self._stop()
                        continue
                    # Remaining distance to contacts: tag was lost entering dock funnel / mouth,
                    # travel full remaining distance plus 3cm contact compression margin.
                    z_target = last_seen_z if last_seen_z is not None else 0.18
                    creep_dist = min(0.30, max(0.06, z_target + 0.03))
                    self.get_logger().info(
                        f'blind_creep: last seen at {last_seen_z*100 if last_seen_z else 18:.1f}cm '
                        f'— creeping {creep_dist*100:.1f}cm gently at 22mm/s into contacts with push_effort')
                    if await self._jog(creep_dist,
                                       speed=0.022,
                                       angular=0.0,
                                       push_effort=True):
                        continue
                    self._stop()
                    approach += 1
                    self.get_logger().info(
                        f'contact without charge — backing off for '
                        f'approach {approach}')
                    await self._clear_dock()
                    self._set_status('searching')
                    continue

                await self._tick()
        except Exception as exc:
            self.get_logger().error(f'Error executing dock: {exc}', exc_info=True)
            self._set_status('dock_failed')
            goal_handle.abort()
            return DockRobot.Result(success=False, error_msg=str(exc))
        finally:
            self._stop()
            await self._set_camera(False)
            self._busy = False

    @staticmethod
    def _has_nav_goal(goal: NavigateToPose.Goal) -> bool:
        """Does this request actually ask to go somewhere?
         is NavigateToPose so one action can mean both 'undock' and
        'undock, then drive there'. But the UI's Undock button sends no pose at all,
        and an unset pose is (0,0) with a zero quaternion. Real goal carries a frame_id
        and a unit quaternion.
        """
        if not goal.pose.header.frame_id:
            return False
        q = goal.pose.pose.orientation
        return (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 0.5

    async def _execute_undock(self, goal_handle):
        self._busy = True
        try:
            goal: NavigateToPose.Goal = goal_handle.request
            if self._is_inside_dock_slot() or self._is_in_dock_zone():
                # Execute physical undock roll-off when inside dock slot or dock zone:
                self._set_status('undocking')
                self._docked = False

                # Drive forward to reach the standoff mark and completely clear the dock zone
                roll_dist = max(self._undock_distance, self._standoff + 0.05)
                x_rel, _ = self._get_dock_relative_pose()
                if x_rel is not None:
                    needed = (self._standoff + 0.05) - max(0.0, x_rel)
                    roll_dist = max(0.35, needed)

                self.get_logger().info(
                    f'undock: driving straight forward {roll_dist:.2f}m at {self._undock_speed:.2f}m/s to reach standoff mark')
                ok = False
                for attempt in range(3):
                    if goal_handle.is_cancel_requested:
                        break
                    ok = await self._drive_straight(
                        roll_dist,
                        speed=self._undock_speed,
                        is_canceled=lambda: goal_handle.is_cancel_requested)
                    if ok or goal_handle.is_cancel_requested:
                        break
                    self.get_logger().info(
                        f'undock: stalled on attempt {attempt + 1} — pushing forward again')

                if goal_handle.is_cancel_requested:
                    self._stop()
                    goal_handle.canceled()
                    return NavigateToPose.Result()
                if not ok:
                    self._set_status('undock_failed')
                    goal_handle.abort()
                    return NavigateToPose.Result()

                self._docked = False
                self._power = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
                self._set_status('undocked')
                # Successfully rolled out to standoff — release dock zone lock immediately!
                self._in_dock_zone = False
                self._dock_zone_lock_pub.publish(Bool(data=False))
                self._in_dock_zone_pub.publish(Bool(data=False))
            else:
                self.get_logger().info(
                    'undock: robot is outside dock slot & zone — skipping physical roll-off')
                self._docked = False
                self._set_status('undocked')
                self._in_dock_zone = False
                self._dock_zone_lock_pub.publish(Bool(data=False))
                self._in_dock_zone_pub.publish(Bool(data=False))

            # If no destination pose was provided (pure 'Undock' button press), finish here
            if not self._has_nav_goal(goal):
                self.get_logger().info('undock: no navigation goal supplied — staying put')
                goal_handle.succeed()
                return NavigateToPose.Result()

            # Otherwise, forward the destination pose to Nav2 bt_navigator's navigate_to_pose action
            self._set_status('navigating')
            # Wait up to 90s for bt_navigator to be ACTIVE (not just present).
            # On boot, Nav2 lifecycle startup takes ~60-90s after AMCL publishes
            # the initial pose — goals sent before that are rejected with ACTION_SERVER_INACTIVE.
            nav_activate_deadline = time.monotonic() + 90.0
            while time.monotonic() < nav_activate_deadline:
                if self._nav_client.server_is_ready():
                    break
                if goal_handle.is_cancel_requested:
                    self._stop()
                    goal_handle.canceled()
                    self._set_status('undocked')
                    return NavigateToPose.Result()
                await self._tick()
            else:
                self.get_logger().error('navigate_to_pose action server not available after 90s')
                goal_handle.abort()
                self._set_status('error')
                return NavigateToPose.Result()

            self.get_logger().info(
                f'forwarding nav goal ({goal.pose.pose.position.x:.2f}, '
                f'{goal.pose.pose.position.y:.2f}) to Nav2 navigate_to_pose '
                f'(will retry up to 90s if bt_navigator still inactive)')

            def on_feedback(fb_msg):
                goal_handle.publish_feedback(fb_msg.feedback)

            child_goal_handle = None
            while time.monotonic() < nav_activate_deadline:
                if goal_handle.is_cancel_requested:
                    self._stop()
                    goal_handle.canceled()
                    self._set_status('undocked')
                    return NavigateToPose.Result()
                child_nav_fut = self._nav_client.send_goal_async(goal, feedback_callback=on_feedback)
                while not child_nav_fut.done():
                    if goal_handle.is_cancel_requested:
                        self._stop()
                        goal_handle.canceled()
                        self._set_status('undocked')
                        return NavigateToPose.Result()
                    await self._tick()
                candidate = child_nav_fut.result()
                if candidate.accepted:
                    child_goal_handle = candidate
                    break
                remaining = nav_activate_deadline - time.monotonic()
                if goal_handle.is_cancel_requested:
                    self._stop()
                    goal_handle.canceled()
                    self._set_status('undocked')
                    return NavigateToPose.Result()
                self.get_logger().warn(
                    f'bt_navigator rejected goal (still inactive?) — retrying in 3s '
                    f'({remaining:.0f}s remaining)')
                await self._sleep(3.0)

            if child_goal_handle is None:
                self.get_logger().error('bt_navigator remained inactive — aborting nav goal')
                goal_handle.abort()
                self._set_status('undocked')
                return NavigateToPose.Result()

            result_fut = child_goal_handle.get_result_async()
            while not result_fut.done():
                if goal_handle.is_cancel_requested:
                    self._stop()
                    await child_goal_handle.cancel_goal_async()
                    goal_handle.canceled()
                    self._set_status('undocked')
                    return NavigateToPose.Result()
                await self._tick()

            nav_result = result_fut.result()
            if nav_result.status == GoalStatus.STATUS_SUCCEEDED:
                self._set_status('undocked')
                goal_handle.succeed()
                return nav_result.result
            elif nav_result.status == GoalStatus.STATUS_CANCELED:
                self._set_status('undocked')
                goal_handle.canceled()
                return nav_result.result
            else:
                self._set_status('undocked')
                goal_handle.abort()
                return nav_result.result

        except Exception as exc:
            self.get_logger().error(f'Error executing undock: {exc}', exc_info=True)
            self._set_status('undock_failed')
            goal_handle.abort()
            return NavigateToPose.Result()
        finally:
            self._stop()
            self._busy = False

    def _load_dock_pose(self) -> Optional[PoseStamped]:
        # 1. Check shared SQLite storage for active map dock pose
        db_candidates = [
            os.path.expanduser('~/.navpromini_sdk.db'),
            '/home/navpromini/.navpromini_sdk.db',
            '/root/.navpromini_sdk.db',
        ]
        for db_path in set(db_candidates):
            if not os.path.isfile(db_path):
                continue
            try:
                import sqlite3
                con = sqlite3.connect(db_path)
                cur = con.cursor()
                cur.execute("SELECT value FROM kv WHERE key = 'current_map'")
                row = cur.fetchone()
                current_map = row[0] if row else None
                if current_map:
                    self._current_map = current_map
                    cur.execute("SELECT data FROM waypoints WHERE map = ? AND name = 'Charging Dock'", (current_map,))
                    wp_row = cur.fetchone()
                    if not wp_row:
                        cur.execute("SELECT data FROM waypoints WHERE map = ? AND json_extract(data, '$.type') = 'dock'", (current_map,))
                        wp_row = cur.fetchone()
                    if wp_row:
                        d = json.loads(wp_row[0])
                        x = float(d['x'])
                        y = float(d['y'])
                        theta = float(d.get('theta', 0.0))
                        pose = PoseStamped()
                        pose.header.frame_id = 'map'
                        pose.pose.position = Point(x=x, y=y, z=0.0)
                        pose.pose.orientation = Quaternion(
                            x=0.0,
                            y=0.0,
                            z=math.sin(theta / 2.0),
                            w=math.cos(theta / 2.0),
                        )
                        self._saved_standoff_pose = self._staging_pose_for(pose)
                        self.get_logger().info(
                            f'Loaded dock pose ({x:.3f}, {y:.3f}) from shared SQLite store ({db_path}) for map {current_map}')
                        con.close()
                        return pose
                con.close()
            except Exception as exc:
                self.get_logger().debug(f'SQLite dock lookup: {exc}')

        # 2. Check persistent dock pose JSON files
        candidate_files = []
        cur_map = getattr(self, '_current_map', None)
        if cur_map:
            candidate_files.extend([
                f'/home/navpromini/.navpromini_dock_pose_{cur_map}.json',
                f'/root/.navpromini_dock_pose_{cur_map}.json',
                os.path.expanduser(f'~/.navpromini_dock_pose_{cur_map}.json'),
            ])
        candidate_files.extend([
            DOCK_POSE_FILE,
            '/home/navpromini/.navpromini_dock_pose.json',
            '/root/.navpromini_dock_pose.json',
        ])
        existing = [p for p in candidate_files if os.path.isfile(p)]
        if not existing:
            return None
        # Sort by mtime descending to load the freshest saved dock pose
        existing.sort(key=lambda p: os.path.getmtime(p), reverse=True)
        for file_path in existing:
            try:
                with open(file_path, 'r') as f:
                    d = json.load(f)
                if cur_map and d.get('map') and d.get('map') != cur_map:
                    continue
                pose = PoseStamped()
                pose.header.frame_id = d.get('frame_id', 'map') or 'map'
                pose.pose.position = Point(x=float(d['x']), y=float(d['y']), z=float(d.get('z', 0.0)))
                pose.pose.orientation = Quaternion(
                    x=float(d.get('qx', 0.0)),
                    y=float(d.get('qy', 0.0)),
                    z=float(d.get('qz', 0.0)),
                    w=float(d.get('qw', 1.0)),
                )
                self._saved_standoff_pose = self._staging_pose_for(pose)
                self.get_logger().info(
                    f'Loaded dock pose ({d["x"]:.3f}, {d["y"]:.3f}) and auto standoff '
                    f'({self._saved_standoff_pose.pose.position.x:.3f}, {self._saved_standoff_pose.pose.position.y:.3f}) '
                    f'from {file_path}')
                return pose
            except (OSError, ValueError, KeyError) as exc:
                self.get_logger().warn(f'Failed to load {file_path}: {exc}')
        return None

    def _persist_dock_pose(self, pose: PoseStamped) -> None:
        # Never overwrite the physical robot's saved dock pose when running in simulation
        if bool(self.get_parameter('use_sim_time').value):
            return
        q = pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        st_x = pose.pose.position.x + math.cos(yaw) * self._standoff
        st_y = pose.pose.position.y + math.sin(yaw) * self._standoff
        d = {
            'frame_id': pose.header.frame_id or 'map',
            'x': pose.pose.position.x,
            'y': pose.pose.position.y,
            'z': pose.pose.position.z,
            'qx': pose.pose.orientation.x,
            'qy': pose.pose.orientation.y,
            'qz': pose.pose.orientation.z,
            'qw': pose.pose.orientation.w,
            'theta': yaw,
            'standoff_x': st_x,
            'standoff_y': st_y,
            'standoff_theta': yaw,
        }
        cur_map = getattr(self, '_current_map', None)
        if cur_map:
            d['map'] = cur_map
        pid = os.getpid()
        target_files = [
            DOCK_POSE_FILE,
            '/home/navpromini/.navpromini_dock_pose.json',
            '/root/.navpromini_dock_pose.json',
        ]
        if cur_map:
            target_files.extend([
                f'/home/navpromini/.navpromini_dock_pose_{cur_map}.json',
                f'/root/.navpromini_dock_pose_{cur_map}.json',
                os.path.expanduser(f'~/.navpromini_dock_pose_{cur_map}.json'),
            ])
        for file_path in target_files:
            dir_name = os.path.dirname(file_path)
            if not os.path.isdir(dir_name):
                continue
            try:
                tmp_path = f"{file_path}.tmp.{pid}"
                with open(tmp_path, 'w') as f:
                    json.dump(d, f, indent=2)
                try:
                    os.chmod(tmp_path, 0o666)
                except OSError:
                    pass
                os.replace(tmp_path, file_path)
            except OSError as exc:
                self.get_logger().warn(
                    f'Failed to persist dock pose to {file_path}: {exc}')

    def _on_dock_pose_set(self, msg: PoseStamped) -> None:
        if (self._dock_pose is not None and
            abs(self._dock_pose.pose.position.x - msg.pose.position.x) < 1e-4 and
            abs(self._dock_pose.pose.position.y - msg.pose.position.y) < 1e-4 and
            abs(self._dock_pose.pose.orientation.z - msg.pose.orientation.z) < 1e-4 and
            abs(self._dock_pose.pose.orientation.w - msg.pose.orientation.w) < 1e-4):
            return
        self.get_logger().info(
            f'Received updated dock pose: ({msg.pose.position.x:.3f}, {msg.pose.position.y:.3f}) '
            f'frame={msg.header.frame_id}')
        self._dock_pose = msg
        self._saved_standoff_pose = self._staging_pose_for(msg)
        self._persist_dock_pose(msg)
        self._publish_dock_visual()

    def _publish_dock_visual(self) -> None:
        if self._dock_pose is None:
            return
        self._dock_pose_pub.publish(self._dock_pose)
        staging = self._staging_pose_for(self._dock_pose)
        staging.header.stamp = self.get_clock().now().to_msg()
        self._staging_pose_pub.publish(staging)

        # 3D visualization markers for RViz
        arr = MarkerArray()
        frame_id = self._dock_pose.header.frame_id or 'map'
        now = self.get_clock().now().to_msg()
        dx = self._dock_pose.pose.position.x
        dy = self._dock_pose.pose.position.y
        dz = self._dock_pose.pose.position.z
        q = self._dock_pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)

        # 1. Dock STL 3D Mesh
        m_mesh = Marker()
        m_mesh.header.frame_id = frame_id
        m_mesh.header.stamp = now
        m_mesh.ns = 'dock'
        m_mesh.id = 0
        m_mesh.type = Marker.MESH_RESOURCE
        m_mesh.action = Marker.ADD
        m_mesh.mesh_resource = 'package://navpromini_description/meshes/dock.stl'
        m_mesh.mesh_use_embedded_materials = False
        ox, oy = 0.136675, 0.0
        m_mesh.pose.position.x = dx + ox * cos_yaw - oy * sin_yaw
        m_mesh.pose.position.y = dy + ox * sin_yaw + oy * cos_yaw
        m_mesh.pose.position.z = dz
        m_mesh.pose.orientation = q
        m_mesh.scale.x = 0.001
        m_mesh.scale.y = 0.001
        m_mesh.scale.z = 0.001
        m_mesh.color.r = 0.95
        m_mesh.color.g = 0.95
        m_mesh.color.b = 0.95
        m_mesh.color.a = 1.0
        arr.markers.append(m_mesh)

        # 2. AprilTag marker (10cm x 10cm) on dock front face
        m_tag = Marker()
        m_tag.header.frame_id = frame_id
        m_tag.header.stamp = now
        m_tag.ns = 'dock'
        m_tag.id = 1
        m_tag.type = Marker.CUBE
        m_tag.action = Marker.ADD
        tx = -0.012
        ty = -0.0122
        m_tag.pose.position.x = dx + tx * cos_yaw - ty * sin_yaw
        m_tag.pose.position.y = dy + tx * sin_yaw + ty * cos_yaw
        m_tag.pose.position.z = dz + 0.14
        m_tag.pose.orientation = q
        m_tag.scale.x = 0.005
        m_tag.scale.y = 0.10
        m_tag.scale.z = 0.10
        m_tag.color.r = 0.12
        m_tag.color.g = 0.12
        m_tag.color.b = 0.12
        m_tag.color.a = 0.95
        arr.markers.append(m_tag)

        # 3. Dock Text Label
        m_text = Marker()
        m_text.header.frame_id = frame_id
        m_text.header.stamp = now
        m_text.ns = 'dock'
        m_text.id = 2
        m_text.type = Marker.TEXT_VIEW_FACING
        m_text.action = Marker.ADD
        m_text.pose.position.x = dx
        m_text.pose.position.y = dy
        m_text.pose.position.z = dz + 0.35
        m_text.scale.z = 0.12
        m_text.color.r = 0.2
        m_text.color.g = 0.9
        m_text.color.b = 1.0
        m_text.color.a = 1.0
        m_text.text = 'CHARGING DOCK (ID 0)'
        arr.markers.append(m_text)

        # 4. Staging Standoff Arrow
        m_arrow = Marker()
        m_arrow.header.frame_id = frame_id
        m_arrow.header.stamp = now
        m_arrow.ns = 'dock'
        m_arrow.id = 3
        m_arrow.type = Marker.ARROW
        m_arrow.action = Marker.ADD
        sx = dx + self._standoff * cos_yaw
        sy = dy + self._standoff * sin_yaw
        m_arrow.pose.position.x = sx
        m_arrow.pose.position.y = sy
        m_arrow.pose.position.z = dz + 0.05
        m_arrow.pose.orientation = q
        m_arrow.scale.x = 0.35
        m_arrow.scale.y = 0.06
        m_arrow.scale.z = 0.06
        m_arrow.color.r = 1.0
        m_arrow.color.g = 0.7
        m_arrow.color.b = 0.0
        m_arrow.color.a = 0.9
        arr.markers.append(m_arrow)

        # 5. Staging Text Label
        m_st_text = Marker()
        m_st_text.header.frame_id = frame_id
        m_st_text.header.stamp = now
        m_st_text.ns = 'dock'
        m_st_text.id = 4
        m_st_text.type = Marker.TEXT_VIEW_FACING
        m_st_text.action = Marker.ADD
        m_st_text.pose.position.x = sx
        m_st_text.pose.position.y = sy
        m_st_text.pose.position.z = dz + 0.25
        m_st_text.scale.z = 0.10
        m_st_text.color.r = 1.0
        m_st_text.color.g = 0.8
        m_st_text.color.b = 0.0
        m_st_text.color.a = 1.0
        m_st_text.text = f'STANDOFF ({self._standoff:.2f}m)'
        arr.markers.append(m_st_text)

        self._dock_visual_pub.publish(arr)

    def destroy_node(self) -> bool:
        try:
            self._dock_zone_lock_pub.publish(Bool(data=False))
            self._in_dock_zone_pub.publish(Bool(data=False))
        except Exception:
            pass
        return super().destroy_node()


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = DockManagerNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
