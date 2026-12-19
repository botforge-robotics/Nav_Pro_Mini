#!/usr/bin/env python3
"""The single rclpy node behind the SDK's HTTP layer.

Everything ROS lives here: subscriptions, service clients, action clients. HTTP
handlers never touch rclpy directly — they read a snapshot dict or await a
future this class hands back.

WHY A SNAPSHOT CACHE
--------------------
HTTP requests arrive on tornado's event loop; ROS callbacks run on the
executor's threads. A handler that tried to spin ROS to answer a GET would
either block tornado (stalling every other client, including the event stream)
or re-enter the executor. So subscriptions write into a cache under a lock and
handlers read it. A GET is then a dict lookup: bounded, non-blocking, and
impossible to deadlock.

The cost is that reads are as fresh as the publisher, not fresher — each entry
carries its own timestamp so a caller can tell stale data from live data rather
than guessing. Topics that do not publish at all report `null` with an age of
`null`, which is honest about "no data" instead of inventing zeros.
"""

from __future__ import annotations

import json
import math
import pathlib
import threading
import time
from typing import Any, Callable, Optional

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from nav2_msgs.action import (
    ComputeAndTrackRoute,
    ComputePathToPose,
    ComputeRoute,
    DockRobot,
    DriveOnHeading,
    FollowPath,
    NavigateThroughPoses,
    NavigateToPose,
    Spin,
)
from nav2_msgs.msg import SpeedLimit
from nav2_msgs.srv import DynamicEdges, LoadMap, SetRouteGraph
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import BatteryState, CompressedImage, Imu, LaserScan
from std_msgs.msg import Bool, Float32, Float32MultiArray, Float64, String
from std_srvs.srv import Empty, Trigger

from navpromini_imu_interfaces.action import CalibrateImu
from navpromini_launch_manager_interfaces.srv import (
    DeleteMap,
    GetMapList,
    LaunchWithArgs,
    StopLaunch,
)
from rcl_interfaces.srv import GetParameters, SetParameters

# battery.low fires once on crossing below this, not on every reading below
# it — see _on_battery. A pack sitting right at the line would otherwise emit
# on every ~1Hz BatteryState message.
BATTERY_LOW_PERCENT = 15.0
# ...and only after the reading has *held* below the line this long, same
# reasoning as status_display_node.py's CHARGE_DEBOUNCE_SEC: a noisy percentage
# estimate bouncing across 15% must not spam the event stream.
BATTERY_LOW_DEBOUNCE_SEC = 5.0
# Pogo-pin contact bounces on arrival at the dock (status_display_node.py
# observed CHARGING/DISCHARGING 1.2s apart on a real dock) — same debounce
# value reused here for charging.started/charging.completed.
CHARGING_DEBOUNCE_SEC = 0.6

SENSOR_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)
LATCHED_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
)


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_of(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class RosBridge(Node):
    """Owns every ROS interaction the SDK needs."""

    def __init__(self) -> None:
        super().__init__('navpromini_sdk')
        self._lock = threading.Lock()
        self._cache: dict[str, tuple[Any, float]] = {}
        self._listeners: list[Callable[[str, Any], None]] = []
        cb = ReentrantCallbackGroup()
        self._cb = cb

        # battery.low debounce state — see BATTERY_LOW_DEBOUNCE_SEC.
        self._batt_low_raw = False
        self._batt_low_since = 0.0
        self._batt_low_shown = False
        # charging.started / charging.completed debounce state.
        self._charging_raw: Optional[bool] = None
        self._charging_since = 0.0
        self._charging_shown: Optional[bool] = None
        self._event_sink: Optional[Callable[[str, Optional[dict]], None]] = None
        self._start_mono = time.monotonic()
        self._loc_dislocated = False
        self._sensor_timed_out: set[str] = set()

        # --- telemetry subscriptions -------------------------------------
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(Odometry, 'odom', self._on_odom, sensor_qos, callback_group=cb)
        self.create_subscription(BatteryState, 'battery/state', self._on_battery, 10,
                                 callback_group=cb)
        self.create_subscription(String, 'battery/info', self._on_battery_info, 10,
                                 callback_group=cb)
        self.create_subscription(Imu, 'imu', self._on_imu, SENSOR_QOS, callback_group=cb)
        self.create_subscription(Float64, 'imu/heading', self._on_compass_heading,
                                 SENSOR_QOS, callback_group=cb)
        self._mapping_compass_yaw: Optional[float] = None
        self.create_subscription(LaserScan, 'scan', self._on_scan, SENSOR_QOS,
                                 callback_group=cb)
        self.create_subscription(Float32, 'system/cpu_temperature', self._on_cpu_temp, 10,
                                 callback_group=cb)
        self.create_subscription(String, 'dock_status', self._on_dock_status, LATCHED_QOS,
                                 callback_group=cb)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._on_amcl, 10,
                                 callback_group=cb)
        self.create_subscription(Path, 'plan', self._on_plan, 10, callback_group=cb)
        # dock_manager latches dock_pose (TRANSIENT_LOCAL), so subscribing
        # with matching durability gets the current value immediately rather
        # than waiting for the next publish — which may never come, since it
        # is only published when the pose changes.
        self.create_subscription(PoseStamped, 'dock_pose', self._on_dock_pose,
                                 LATCHED_QOS, callback_group=cb)
        self.create_subscription(OccupancyGrid, 'map', self._on_map,
                                 LATCHED_QOS, callback_group=cb)
        self.create_subscription(Float32MultiArray, 'dock_tag', self._on_dock_tag, 10,
                                 callback_group=cb)
        self.create_subscription(Bool, 'dock/in_dock_zone', self._on_in_dock_zone,
                                 LATCHED_QOS, callback_group=cb)

        # Video streams (camera & dock_debug) are subscribed on-demand when active
        # clients connect to avoid continuous 15/30 FPS JPEG processing when idle.
        self._video_stream_refcount = 0
        self._last_video_read_time = 0.0
        self._sub_camera_img: Optional[Any] = None
        self._sub_dock_debug_img: Optional[Any] = None
        self._video_sub_lock = threading.Lock()

        # --- outbound -----------------------------------------------------
        self._pub_cmd_vel = self.create_publisher(Twist, 'cmd_vel_teleop', 10)
        self._pub_initial = self.create_publisher(
            PoseWithCovarianceStamped, 'initialpose', 10)
        self._pub_display = self.create_publisher(String, 'display_text', 10)
        self._pub_led = self.create_publisher(String, 'led_command', 10)
        self._pub_mode = self.create_publisher(String, 'robot_mode', LATCHED_QOS)
        self._pub_display_state = self.create_publisher(String, 'navpro/display_state', 10)
        self._pub_plan = self.create_publisher(Path, 'plan', 10)
        self._pub_speed_limit = self.create_publisher(SpeedLimit, '/speed_limit', 10)
        self._pub_dock_zone_lock = self.create_publisher(Bool, 'navpro/dock_zone_lock', LATCHED_QOS)
        self._pub_in_dock_zone = self.create_publisher(Bool, 'dock/in_dock_zone', LATCHED_QOS)

        # --- service clients (launch_manager) ------------------------------
        self.cli_launch = self.create_client(LaunchWithArgs, 'launch_with_args',
                                             callback_group=cb)
        self.cli_stop = self.create_client(StopLaunch, 'stop_launch', callback_group=cb)
        self.cli_maplist = self.create_client(GetMapList, 'get_map_list', callback_group=cb)
        self.cli_delmap = self.create_client(DeleteMap, 'delete_map', callback_group=cb)
        self.cli_map_server_load = self.create_client(
            LoadMap, '/map_server/load_map', callback_group=cb)
        # Reads the real running map name straight off map_server's own
        # yaml_filename parameter — see mode.py's reconcile_mode(), which
        # otherwise has no way to know what map a navigation session it
        # didn't start itself is using.
        self.cli_map_server_param = self.create_client(
            GetParameters, '/map_server/get_parameters', callback_group=cb)
        self.cli_global_loc = self.create_client(Empty, '/reinitialize_global_localization', callback_group=cb)
        self.cli_set_route_graph = self.create_client(
            SetRouteGraph, '/route_server/set_route_graph', callback_group=cb)
        self.cli_reroute = self.create_client(
            Trigger, '/route_server/ReroutingService/reroute', callback_group=cb)
        self.cli_dynamic_edges = self.create_client(
            DynamicEdges, '/route_server/DynamicEdgesScorer/adjust_edges', callback_group=cb)
        self.cli_dynamic_edges_alt = self.create_client(
            DynamicEdges, '/route_server/dynamic_edges', callback_group=cb)
        self.cli_route_server_param = self.create_client(
            SetParameters, '/route_server/set_parameters', callback_group=cb)

        # --- action clients -------------------------------------------------
        # Navigation goes through dock_manager's `undock`, never bt_navigator
        # directly: it undocks first when docked, so a docked robot cannot be
        # told to drive off while still on the connector.
        self.act_navigate = ActionClient(self, NavigateToPose, 'undock', callback_group=cb)
        self.act_nav_through_poses = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses', callback_group=cb)
        self.act_follow_path = ActionClient(self, FollowPath, 'follow_path', callback_group=cb)
        self.act_compute_path_to_pose = ActionClient(self, ComputePathToPose, 'compute_path_to_pose', callback_group=cb)
        self.act_route = ActionClient(self, ComputeAndTrackRoute, '/compute_and_track_route', callback_group=cb)
        self.act_compute_route = ActionClient(self, ComputeRoute, '/compute_route', callback_group=cb)
        self.act_dock = ActionClient(self, DockRobot, 'dock', callback_group=cb)
        self.act_drive = ActionClient(self, DriveOnHeading, 'drive_on_heading',
                                      callback_group=cb)
        self.act_spin = ActionClient(self, Spin, 'spin', callback_group=cb)
        self.act_imu_calibrate = ActionClient(
            self, CalibrateImu, 'imu/calibrate', callback_group=cb)

        self.get_logger().info('SDK ROS bridge up')

    # -- cache plumbing -----------------------------------------------------

    def _put(self, key: str, value: Any) -> None:
        with self._lock:
            self._cache[key] = (value, time.time())
        if self._listeners:
            for fn in list(self._listeners):
                try:
                    fn(key, value)
                except Exception:  # noqa: BLE001 — a bad listener must not kill ROS
                    self.get_logger().warn(f'event listener raised on {key}', once=True)

    def _put_many(self, items: dict[str, Any]) -> None:
        now = time.time()
        with self._lock:
            for k, v in items.items():
                self._cache[k] = (v, now)
        if self._listeners:
            listeners = list(self._listeners)
            for k, v in items.items():
                for fn in listeners:
                    try:
                        fn(k, v)
                    except Exception:
                        self.get_logger().warn(f'event listener raised on {k}', once=True)

    def get(self, key: str) -> Optional[Any]:
        with self._lock:
            entry = self._cache.get(key)
        return entry[0] if entry else None

    def get_with_age(self, key: str) -> tuple[Optional[Any], Optional[float]]:
        """Value plus seconds since it arrived, so callers can judge staleness."""
        if key in ('camera_image', 'dock_debug_image'):
            self._last_video_read_time = time.monotonic()
        with self._lock:
            entry = self._cache.get(key)
        if entry is None:
            return None, None
        return entry[0], round(time.time() - entry[1], 3)

    def invalidate(self, *keys: str) -> None:
        """Drop cached values that belong to a specific launch instance
        rather than the robot as a whole — 'pose_map' (`/amcl_pose`) and
        'dock_status' in particular, which switch_mode() clears whenever it
        stops the running launch. Without this, a value from the *previous*
        AMCL/dock_manager process instance sits in the cache looking
        perfectly fresh (get_with_age has nothing to compare against but
        wall-clock time) for as long as it takes the new instance to
        publish its own first message — during which every consumer
        (GET /api/v1/state's 'localization.status', dock/status) reports a
        confident, wrong answer instead of 'unknown'. Confirmed live: the
        app read LOCALIZED for two minutes straight while AMCL genuinely
        had no pose at all, off a pose_map entry left over from before this
        navigation_launch instance even started.
        """
        with self._lock:
            for key in keys:
                self._cache.pop(key, None)

    def add_listener(self, fn: Callable[[str, Any], None]) -> None:
        self._listeners.append(fn)

    def remove_listener(self, fn: Callable[[str, Any], None]) -> None:
        if fn in self._listeners:
            self._listeners.remove(fn)

    def set_route_reroute_on_collision(self, enabled: bool):
        """Dynamically toggle RouteServer's CollisionMonitor reroute behavior."""
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParameters
        req = SetParameters.Request()
        p = Parameter()
        p.name = 'CollisionMonitor.reroute_on_collision'
        p.value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=bool(enabled))
        req.parameters.append(p)
        return self.cli_route_server_param.call_async(req)

    def set_speed_limit(self, speed_mps: float | None = None) -> None:
        """Publish speed limit to /speed_limit topic. Set 0.0 or None to reset / unlimit."""
        try:
            msg = SpeedLimit()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'map'
            msg.percentage = False
            msg.speed_limit = float(speed_mps) if (speed_mps is not None and speed_mps > 0.0) else 0.0
            self._pub_speed_limit.publish(msg)
        except Exception as exc:
            self.get_logger().warn(f'Failed to publish speed limit: {exc}')

    def reset_speed_limit(self) -> None:
        self.set_speed_limit(0.0)

    async def set_dynamic_edges(self, closed_edges: list[int] | None = None, opened_edges: list[int] | None = None) -> bool:
        """Request RouteServer to dynamically close or reopen edges."""
        from .handlers.roscall import ros_future
        req = DynamicEdges.Request()
        req.closed_edges = [int(e) for e in (closed_edges or [])]
        req.opened_edges = [int(e) for e in (opened_edges or [])]
        for cli, name in [(self.cli_dynamic_edges, 'DynamicEdgesScorer/adjust_edges'),
                          (self.cli_dynamic_edges_alt, 'dynamic_edges')]:
            try:
                if cli.service_is_ready():
                    fut = cli.call_async(req)
                    resp = await ros_future(fut, timeout=5.0)
                    return bool(resp and resp.success)
            except Exception as exc:
                self.get_logger().warn(f'Call to {name} failed: {exc}')
        return False

    # -- semantic events ------------------------------------------------------
    #
    # The rest of this class answers "what is true now" (telemetry, cached and
    # re-readable). An event answers "something just happened" — discrete, not
    # a value with a shelf life. Modeled on the Mini AMR architecture doc's
    # event taxonomy (navigation.completed, battery.low, ...): reuses the same
    # cache+listener plumbing above under an `event:`-prefixed key rather than
    # adding a second notification path. handlers/events.py is the only reader
    # that treats these specially; everyone else that walks the cache would see
    # a write-only, meaningless "current value" for one, which is expected.

    EVENT_KEY_PREFIX = 'event:'

    def set_event_sink(self, sink: Optional[Callable[[str, Optional[dict]], None]]) -> None:
        self._event_sink = sink

    def emit_event(self, name: str, data: Optional[dict] = None) -> None:
        ts = time.time()
        self._put(f'{self.EVENT_KEY_PREFIX}{name}', {
            'event': name,
            'timestamp': ts,
            'data': data or {},
        })
        if self._event_sink is not None:
            try:
                sink_data = dict(data or {})
                sink_data.setdefault('timestamp', ts)
                self._event_sink(name, sink_data)
            except Exception as exc:
                self.get_logger().debug(f"Event sink error: {exc}")
        try:
            from .audio import handle_event_audio
            handle_event_audio(name, data)
        except Exception as exc:
            self.get_logger().debug(f"Event audio dispatcher error: {exc}")

    def watch_sensors(self) -> None:
        """Detect odom/scan stalls during autonomous operation and log recovery."""
        if (time.monotonic() - self._start_mono) < 25.0:
            return
        for key, sensor_name in (('pose_odom', 'odometry'), ('scan', 'lidar')):
            val, age = self.get_with_age(key)
            if val is not None and age is not None and age > 5.0:
                if sensor_name not in self._sensor_timed_out:
                    self._sensor_timed_out.add(sensor_name)
                    self.emit_event('sensor.timeout', {
                        'sensor': sensor_name,
                        'age_sec': round(age, 1),
                    })
            elif val is not None and age is not None and age < 2.0:
                if sensor_name in self._sensor_timed_out:
                    self._sensor_timed_out.discard(sensor_name)
                    self.emit_event('sensor.recovered', {'sensor': sensor_name})


    def publish_mode(self, mode_name: str, map_name: str | None = None) -> None:
        self._put('mode', mode_name)
        try:
            msg = String()
            msg.data = mode_name
            self._pub_mode.publish(msg)
        except Exception as e:
            self.get_logger().warn(f"Failed to publish robot mode '{mode_name}': {e}")

        # Update OLED / LED status display node only when network is online
        # (never clobber boot/setup/joining display states during provisioning).
        try:
            from navpromini_sdk.handlers.system import _wifi_site_online
            net_online = _wifi_site_online()
        except Exception:
            net_online = False

        if net_online or mode_name == 'mapping':
            display_val = 'mapping' if mode_name == 'mapping' else 'ready'
            try:
                ds_msg = String()
                ds_msg.data = display_val
                self._pub_display_state.publish(ds_msg)
            except Exception as e:
                self.get_logger().debug(f"Failed to publish display_state: {e}")

            try:
                import pathlib
                hint_path = pathlib.Path('/run/navpro/display_state')
                hint_path.parent.mkdir(parents=True, exist_ok=True)
                if mode_name == 'mapping':
                    hint_path.write_text('mapping\nMapping...\n\n', encoding='utf-8')
                else:
                    hint_path.write_text('ready\n\n\n', encoding='utf-8')
            except OSError:
                pass

        # Emit websocket event for real-time subscribers
        try:
            self.emit_event('mode.changed', {'mode': mode_name, 'map': map_name})
        except Exception:
            pass

    # -- subscription callbacks --------------------------------------------

    def _on_odom(self, m: Odometry) -> None:
        p = m.pose.pose.position
        self._put_many({
            'pose_odom': {
                'x': round(p.x, 4), 'y': round(p.y, 4),
                'theta': round(yaw_of(m.pose.pose.orientation), 4),
                'frame': m.header.frame_id or 'odom',
            },
            'velocity': {
                'linear': round(m.twist.twist.linear.x, 4),
                'angular': round(m.twist.twist.angular.z, 4),
            },
        })

    def _on_amcl(self, m: PoseWithCovarianceStamped) -> None:
        p = m.pose.pose.position
        cov = m.pose.covariance
        cov_x = round(float(cov[0]), 4) if len(cov) > 0 else 0.0
        cov_y = round(float(cov[7]), 4) if len(cov) > 7 else 0.0
        cov_yaw = round(float(cov[35]), 4) if len(cov) > 35 else 0.0
        self._put('pose_map', {
            'x': round(p.x, 4), 'y': round(p.y, 4),
            'theta': round(yaw_of(m.pose.pose.orientation), 4),
            'frame': m.header.frame_id or 'map',
            'cov_x': cov_x,
            'cov_y': cov_y,
            'cov_yaw': cov_yaw,
        })
        if cov_x > 0.45 or cov_y > 0.45 or cov_yaw > 0.30:
            if not self._loc_dislocated:
                self._loc_dislocated = True
                self.emit_event('localization.lost', {
                    'message': (
                        f'High localization uncertainty detected '
                        f'(cov_x={cov_x:.3f}, cov_y={cov_y:.3f}, cov_yaw={cov_yaw:.3f}).'
                    ),
                    'cov_x': cov_x, 'cov_y': cov_y, 'cov_yaw': cov_yaw,
                    'x': round(p.x, 4), 'y': round(p.y, 4),
                })
        elif cov_x < 0.15 and cov_y < 0.15 and cov_yaw < 0.12:
            self._loc_dislocated = False

    _CHARGE = {0: 'unknown', 1: 'charging', 2: 'discharging',
               3: 'not_charging', 4: 'full'}

    def _on_battery(self, m: BatteryState) -> None:
        pct = m.percentage
        if pct == pct and pct <= 1.0:      # some stacks report 0-1, others 0-100
            pct *= 100.0
        info = self.get('battery_info') or {}
        charger_conn = bool(info.get('charger_connected'))
        charging = (m.power_supply_status == 1) or (charger_conn and m.power_supply_status in (1, 4))
        self._put('battery', {
            'percentage': round(float(pct), 2) if pct == pct else None,
            'voltage': round(float(m.voltage), 2) if m.voltage == m.voltage else None,
            'current': round(float(m.current), 2) if m.current == m.current else None,
            'temperature': (round(float(m.temperature), 1)
                            if m.temperature == m.temperature and m.temperature != 0.0
                            else None),
            'status': self._CHARGE.get(m.power_supply_status, 'unknown'),
            'charging': charging,
        })
        self._check_battery_low(pct, charging)
        self._check_charging_edge(charging)

    def _check_charging_edge(self, charging: bool) -> None:
        now = time.time()
        if charging != self._charging_raw:
            self._charging_raw = charging
            self._charging_since = now
            return
        if charging == self._charging_shown or now - self._charging_since < CHARGING_DEBOUNCE_SEC:
            return
        if self._charging_shown is not None:  # skip the very first observation
            self.emit_event('charging.started' if charging else 'charging.completed')
        self._charging_shown = charging

    def _check_battery_low(self, pct: float, charging: bool) -> None:
        # NaN-safe: pct != pct is true only for NaN.
        raw = pct == pct and pct < BATTERY_LOW_PERCENT and not charging
        now = time.time()
        if raw != self._batt_low_raw:
            self._batt_low_raw = raw
            self._batt_low_since = now
            return
        if raw == self._batt_low_shown or now - self._batt_low_since < BATTERY_LOW_DEBOUNCE_SEC:
            return
        self._batt_low_shown = raw
        if raw:
            self.emit_event('battery.low', {'percentage': round(float(pct), 1)})

    def _on_battery_info(self, m: String) -> None:
        try:
            self._put('battery_info', json.loads(m.data))
        except (ValueError, TypeError):
            pass

    def _on_compass_heading(self, m: Float64) -> None:
        self._put('compass_heading', float(m.data))

    def get_compass_heading(self, max_age_sec: float = 5.0) -> Optional[float]:
        val, age = self.get_with_age('compass_heading')
        if val is not None and age is not None and age <= max_age_sec:
            return float(val)
        return None

    def set_mapping_compass_yaw(self, yaw: Optional[float]) -> None:
        self._mapping_compass_yaw = yaw

    def get_mapping_compass_yaw(self) -> Optional[float]:
        return self._mapping_compass_yaw

    def _on_imu(self, m: Imu) -> None:
        self._put('imu', {
            'orientation': {'x': m.orientation.x, 'y': m.orientation.y,
                            'z': m.orientation.z, 'w': m.orientation.w},
            'angular_velocity': {'x': m.angular_velocity.x, 'y': m.angular_velocity.y,
                                 'z': m.angular_velocity.z},
            'linear_acceleration': {'x': m.linear_acceleration.x,
                                    'y': m.linear_acceleration.y,
                                    'z': m.linear_acceleration.z},
        })

    def _on_scan(self, m: LaserScan) -> None:
        now = time.monotonic()
        # Rate limit scan deserialization to ~2.5 Hz (WebSocket throttles to 2.0 Hz anyway,
        # and lifecycle freshness check only requires age < 3.0s).
        if hasattr(self, '_last_scan_time') and (now - self._last_scan_time < 0.40):
            # Touch cache timestamp so get_with_age('scan') stays fresh (<0.4s)
            with self._lock:
                entry = self._cache.get('scan')
                if entry is not None:
                    self._cache['scan'] = (entry[0], time.time())
            return
        self._last_scan_time = now

        # Full scans are large; most callers want a shape, not every beam.
        self._put('scan', {
            'angle_min': round(m.angle_min, 5),
            'angle_max': round(m.angle_max, 5),
            'angle_increment': round(m.angle_increment, 6),
            'range_min': round(m.range_min, 3),
            'range_max': round(m.range_max, 3),
            'count': len(m.ranges),
            'ranges': [round(r, 3) if math.isfinite(r) else None
                       for r in m.ranges],
        })

    def _on_cpu_temp(self, m: Float32) -> None:
        self._put('cpu_temperature', round(float(m.data), 1))

    def _on_dock_status(self, m: String) -> None:
        self._put('dock_status', m.data)

    def _on_in_dock_zone(self, m: Bool) -> None:
        self._put('in_dock_zone', bool(m.data))

    @property
    def is_in_dock_zone(self) -> bool:
        """True if the robot is inside the dock zone or parked at the dock."""
        # Mapping mode never has a dock zone safety lock (robot must be driven to map).
        if self.get('mode') == 'mapping':
            return False
        if self.get('in_dock_zone') is True:
            return True
        st = self.get('dock_status')
        if st in ('docked', 'charging', 'full', 'docking', 'undocking'):
            return True
        return False

    def clear_dock_zone_lock(self) -> None:
        """Clear dock zone safety lock in twist_mux and SDK state."""
        b = Bool()
        b.data = False
        self._pub_dock_zone_lock.publish(b)
        self._pub_in_dock_zone.publish(b)
        self._put('in_dock_zone', False)

    def _on_dock_pose(self, m: PoseStamped) -> None:
        p = m.pose.position
        self._put('dock_pose', {
            'x': round(p.x, 4), 'y': round(p.y, 4),
            'theta': round(yaw_of(m.pose.orientation), 4),
            'frame': m.header.frame_id or 'map',
        })

    
    def _on_map(self, m: OccupancyGrid) -> None:
        self._put('map_msg', m)

    def touch_video_stream(self) -> None:
        """Keep video subscription lease alive when a frame is read."""
        self._last_video_read_time = time.monotonic()

    def check_video_lease(self, is_docking_active: bool = False) -> None:
        """Auto-release subscriptions if no client has read frames recently and docking is not active."""
        with self._video_sub_lock:
            if self._sub_camera_img is not None or self._sub_dock_debug_img is not None:
                idle = (time.monotonic() - getattr(self, '_last_video_read_time', 0.0)) > 6.0
                if idle and not is_docking_active:
                    self._video_stream_refcount = 0
                    if self._sub_dock_debug_img is not None:
                        try:
                            self.destroy_subscription(self._sub_dock_debug_img)
                        except Exception:
                            pass
                        self._sub_dock_debug_img = None
                    if self._sub_camera_img is not None:
                        try:
                            self.destroy_subscription(self._sub_camera_img)
                        except Exception:
                            pass
                        self._sub_camera_img = None
                    self.get_logger().info('RosBridge: Auto-unsubscribed idle video streams (lease expired)')

    def acquire_video_stream(self) -> None:
        """Subscribe to camera/dock video streams on demand when an active streaming client connects."""
        with self._video_sub_lock:
            self._video_stream_refcount += 1
            self._last_video_read_time = time.monotonic()
            if self._video_stream_refcount == 1:
                cb = self._cb
                if self._sub_dock_debug_img is None:
                    self._sub_dock_debug_img = self.create_subscription(
                        CompressedImage, 'dock_debug/compressed', self._on_dock_debug,
                        SENSOR_QOS, callback_group=cb
                    )
                if self._sub_camera_img is None:
                    self._sub_camera_img = self.create_subscription(
                        CompressedImage, 'camera/image_raw/compressed', self._on_camera_image,
                        SENSOR_QOS, callback_group=cb
                    )
                self.get_logger().info('RosBridge: Subscribed to camera/dock video streams on demand')

    def release_video_stream(self) -> None:
        """Unsubscribe/deactivate video streams when no clients are viewing video streams."""
        with self._video_sub_lock:
            prev = self._video_stream_refcount
            self._video_stream_refcount = max(0, self._video_stream_refcount - 1)
            if prev > 0 and self._video_stream_refcount == 0:
                self.get_logger().info('RosBridge: Deactivated video stream processing (no active clients)')

    def _on_dock_debug(self, m: CompressedImage) -> None:
        if self._video_stream_refcount > 0:
            self._put('dock_debug_image', bytes(m.data))

    def _on_camera_image(self, m: CompressedImage) -> None:
        if self._video_stream_refcount > 0:
            self._put('camera_image', bytes(m.data))

    def _on_dock_tag(self, m: Float32MultiArray) -> None:
        d = list(m.data)
        if len(d) < 7:
            return
        self._put('dock_tag', {
            'visible': d[0] > 0.5,
            'id': int(d[1]),
            'offset_px': round(d[2], 1),
            'size_px': round(d[4], 1),
            'bearing_rad': round(d[5], 4),
            'skew': round(d[6], 4),
        })

    def _on_plan(self, m: Path) -> None:
        self._put('plan', [{'x': round(p.pose.position.x, 3),
                            'y': round(p.pose.position.y, 3)} for p in m.poses])

    # -- outbound helpers ---------------------------------------------------

    def publish_cmd_vel(self, linear: float, angular: float) -> None:
        if self.is_in_dock_zone and (abs(linear) > 0.001 or abs(angular) > 0.001):
            self.get_logger().warn(
                'SDK teleop blocked: Robot is in dock zone. Undock first before driving.',
                throttle_duration_sec=2.0)
            return
        t = Twist()
        t.linear.x = float(linear)
        t.angular.z = float(angular)
        self._pub_cmd_vel.publish(t)

    def publish_display_text(self, text: str) -> None:
        msg = String()
        msg.data = str(text)
        self._pub_display.publish(msg)

    def publish_led_command(self, cmd: str) -> None:
        msg = String()
        msg.data = str(cmd)
        self._pub_led.publish(msg)

    def publish_display_state(self, state: str) -> None:
        if state in ('ready', 'nav'):
            try:
                from navpromini_sdk.handlers.system import _wifi_site_online
                if not _wifi_site_online():
                    return
            except Exception:
                pass
        msg = String()
        msg.data = str(state)
        try:
            self._pub_display_state.publish(msg)
        except Exception as exc:
            self.get_logger().debug(f'Failed to publish display_state: {exc}')

        try:
            hint_path = pathlib.Path('/run/navpro/display_state')
            hint_path.parent.mkdir(parents=True, exist_ok=True)
            name = ''
            if hint_path.is_file():
                lines = hint_path.read_text().splitlines()
                if len(lines) > 1:
                    name = lines[1]
            hint_path.write_text(f"{state}\n{name}\n")
        except Exception:
            pass

    @property
    def pub_plan(self):
        return self._pub_plan

    def publish_plan(self, path: Path) -> None:
        """Publish a Path message to /plan and update cached plan."""
        try:
            self._pub_plan.publish(path)
        except Exception as exc:
            self.get_logger().warn(f'Failed to publish plan: {exc}')
        self._put('plan', [{'x': round(p.pose.position.x, 3),
                            'y': round(p.pose.position.y, 3)}
                           for p in path.poses])

    def publish_empty_plan(self) -> None:
        """Publish an empty Path to /plan and clear the cache when navigation stops."""
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.poses = []
        try:
            self._pub_plan.publish(msg)
        except Exception as exc:
            self.get_logger().warn(f'Failed to publish empty plan: {exc}')
        self._put('plan', [])

    def reinitialize_global_localization(self, timeout_sec: float = 2.0) -> bool:
        """Call AMCL's /reinitialize_global_localization service to disperse particles."""
        if not self.cli_global_loc.wait_for_service(timeout_sec=timeout_sec):
            self.get_logger().warn('/reinitialize_global_localization service unavailable')
            return False
        req = Empty.Request()
        self.cli_global_loc.call_async(req)
        self.get_logger().info('Triggered AMCL /reinitialize_global_localization')
        return True

    def publish_initial_pose(self, x: float, y: float, theta: float,
                             frame: str = 'map') -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        qx, qy, qz, qw = quat_of(float(theta))
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        # Same covariance RViz's 2D Pose Estimate uses — AMCL expects a
        # meaningful spread here, and zeros make it over-trust the guess.
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.06853
        self._pub_initial.publish(msg)
