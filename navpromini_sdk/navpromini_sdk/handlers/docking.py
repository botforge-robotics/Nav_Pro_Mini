#!/usr/bin/env python3
"""Docking and undocking, via dock_manager's two action servers."""

from __future__ import annotations

import asyncio
import tornado.iostream

import json
import math
import os
import time

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import DockRobot, NavigateToPose

from .base import ApiError, BaseHandler
from .roscall import ros_future, send_goal


class _DockTracker:
    def __init__(self) -> None:
        self.handle = None
        self.state = 'idle'
        self.message = ''
        self.started_at: float | None = None

    def begin(self, handle, what: str) -> None:
        self.handle = handle
        self.state = what
        self.message = ''
        self.started_at = time.time()

    def finish(self, state: str, message: str = '') -> None:
        self.state = state
        self.message = message
        self.handle = None


TRACKER = _DockTracker()


async def send_dock_goal(bridge, navigate_to_staging: bool = True):
    """Build and send the dock goal, returning the accepted handle.

    Raises ApiError synchronously (action unavailable / goal rejected) — see
    navigation.py's send_navigate_goal for why that's kept separate from the
    awaited-result half.
    """
    TRACKER.begin(None, 'docking')
    if hasattr(bridge, 'acquire_video_stream'):
        bridge.acquire_video_stream()
    if hasattr(bridge, 'publish_led_command'):
        bridge.publish_led_command('solid,255,255,255')
    if hasattr(bridge, 'publish_display_state'):
        bridge.publish_display_state('docking')
    bridge.emit_event('dock.started')

    goal = DockRobot.Goal()
    goal.dock_type = 'simple_charging_dock'
    # navigate_to_staging_pose drives to the standoff first. Skipping it only
    # makes sense when the robot is already parked in front of the dock;
    # default to the safe behaviour.
    goal.navigate_to_staging_pose = bool(navigate_to_staging)
    goal.use_dock_id = True     # use the robot's own saved dock pose

    try:
        handle = await send_goal(goal=goal, action_client=bridge.act_dock, name='dock')
        TRACKER.handle = handle
        return handle
    except Exception as exc:
        TRACKER.finish('failed', str(exc))
        if hasattr(bridge, 'release_video_stream'):
            bridge.release_video_stream()
        if hasattr(bridge, 'publish_display_state'):
            bridge.publish_display_state('ready')
        if hasattr(bridge, 'publish_empty_plan'):
            bridge.publish_empty_plan()
        raise


async def await_dock_result(bridge, handle, timeout: float = 600.0) -> dict:
    """Await an already-sent dock goal's outcome. Never raises."""
    try:
        wrapped = await ros_future(handle.get_result_async(), timeout=timeout)
        result = getattr(wrapped, 'result', None)
        ok = bool(getattr(result, 'success', False))
        message = getattr(result, 'error_msg', '') or ''
        is_current = (TRACKER.handle is handle)
        if is_current:
            TRACKER.finish('docked' if ok else 'failed', message)
            bridge.emit_event('dock.completed' if ok else 'dock.failed',
                              {'message': message} if not ok else {})
            if ok:
                if hasattr(bridge, 'publish_led_command'):
                    bridge.publish_led_command('breathe,0,255,0,1500')
                try:
                    from .navigation import relocalize_at_dock
                    await relocalize_at_dock(bridge)
                except Exception as e:
                    bridge.get_logger().warn(f'Post-dock relocalize note: {e}')
        else:
            bridge.get_logger().info('Superseded dock goal ended; ignoring result.')
        return {'ok': ok, 'message': message}
    except Exception as exc:  # noqa: BLE001
        if TRACKER.handle is handle:
            TRACKER.finish('failed', str(exc))
            bridge.emit_event('dock.failed', {'message': str(exc)})
        return {'ok': False, 'message': str(exc)}
    finally:
        if TRACKER.handle is handle:
            if hasattr(bridge, 'release_video_stream'):
                bridge.release_video_stream()
            if hasattr(bridge, 'publish_display_state'):
                bridge.publish_display_state('ready')
            if hasattr(bridge, 'publish_led_command'):
                bridge.publish_led_command('breathe,0,255,0,1500' if TRACKER.state == 'docked' else 'solid,0,200,40')


async def dock_robot(bridge, navigate_to_staging: bool = True, timeout: float = 600.0) -> dict:
    """send_dock_goal + await_dock_result, fully awaited — for the mission
    runner's `dock` step (missions.py)."""
    if TRACKER.state in ('docking', 'undocking'):
        return {'ok': False, 'message': f'A {TRACKER.state} operation is already running'}
    try:
        handle = await send_dock_goal(bridge, navigate_to_staging)
    except ApiError as exc:
        bridge.emit_event('dock.failed', {'message': exc.message})
        return {'ok': False, 'message': exc.message}
    return await await_dock_result(bridge, handle, timeout)


async def send_undock_goal(bridge):
    """Build and send the undock goal, returning the accepted handle.

    Split from await_undock_result the same way send_dock_goal/
    await_dock_result are — the FIRST version of this (undock_robot alone,
    entirely spawned by UndockHandler) was a real regression: it meant a
    rejected goal — action server down, robot already busy — never reached
    the HTTP response at all, which just came back `{"accepted": true}`
    regardless. A client (the app or a raw API caller) had no way to tell
    "your undock request failed outright" from "it's in progress", which
    read as the whole endpoint simply not responding. Raises ApiError
    synchronously on rejection, same as send_dock_goal.
    """
    TRACKER.begin(None, 'undocking')
    bridge.emit_event('dock.started', {'operation': 'undock'})

    # If physically sitting on the charger contacts, seed exact dock pose BEFORE rolling off,
    # but ONLY IF AMCL is not already converged near the dock (to avoid resetting existing particles).
    battery = bridge.get('battery')
    is_charging = bool(battery and battery.get('charging'))
    dock_status = str(bridge.get('dock_status') or '').lower()
    if is_charging or dock_status in ('docked', 'charging', 'full'):
        dock = bridge.get('dock_pose')
        if dock and 'x' in dock and 'y' in dock:
            pose_map = bridge.get('pose_map')
            rx = float(pose_map['x']) if pose_map and 'x' in pose_map else None
            ry = float(pose_map['y']) if pose_map and 'y' in pose_map else None
            amcl_needs_seed = True
            if rx is not None and ry is not None:
                if math.hypot(rx - float(dock['x']), ry - float(dock['y'])) < 0.30:
                    amcl_needs_seed = False
            if amcl_needs_seed:
                bridge.get_logger().info('send_undock_goal: robot docked on contacts; seeding dock pose before undocking...')
                bridge.publish_initial_pose(dock['x'], dock['y'], dock.get('theta', 0.0), dock.get('frame', 'map'))
                await asyncio.sleep(0.3)

    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()   # empty frame_id + zero quaternion = undock only

    try:
        handle = await send_goal(goal=goal, action_client=bridge.act_navigate, name='undock')
        TRACKER.handle = handle
        return handle
    except Exception as exc:
        TRACKER.finish('failed', str(exc))
        raise


async def await_undock_result(bridge, handle, timeout: float = 180.0) -> dict:
    """Await an already-sent undock goal's outcome. Never raises."""
    try:
        wrapped = await ros_future(handle.get_result_async(), timeout=timeout)
        status = getattr(wrapped, 'status', None)
        ok = status == 4
        message = '' if ok else f'ended with status {status}'
        is_current = (TRACKER.handle is handle)
        if is_current:
            TRACKER.finish('undocked' if ok else 'failed', message)
            bridge.emit_event('dock.completed' if ok else 'dock.failed',
                              {'operation': 'undock',
                               **({'message': message} if not ok else {})})
            # Note: Do NOT re-seed pose or relocalize after undocking; AMCL odometry smoothly tracks the roll-off!
        else:
            bridge.get_logger().info('Superseded undock goal ended; ignoring result.')
        return {'ok': ok, 'message': message}
    except Exception as exc:  # noqa: BLE001
        if TRACKER.handle is handle:
            TRACKER.finish('failed', str(exc))
            bridge.emit_event('dock.failed', {'operation': 'undock', 'message': str(exc)})
        return {'ok': False, 'message': str(exc)}
    finally:
        if TRACKER.handle is handle:
            if hasattr(bridge, 'publish_display_state'):
                bridge.publish_display_state('ready')
            if hasattr(bridge, 'publish_led_command'):
                bridge.publish_led_command('solid,0,200,40')


async def undock_robot(bridge, timeout: float = 180.0) -> dict:
    """send_undock_goal + await_undock_result, fully awaited — for the
    mission runner's `undock` step (missions.py)."""
    if TRACKER.state in ('docking', 'undocking'):
        return {'ok': False, 'message': f'A {TRACKER.state} operation is already running'}
    try:
        handle = await send_undock_goal(bridge)
    except ApiError as exc:
        bridge.emit_event('dock.failed', {'operation': 'undock', 'message': exc.message})
        return {'ok': False, 'message': exc.message}
    return await await_undock_result(bridge, handle, timeout)


class DockHandler(BaseHandler):
    """Start an autonomous dock.

    Returns as soon as dock_manager accepts, not when the robot is charging —
    a dock takes tens of seconds. Watch /dock/status or the event stream.
    """

    async def post(self) -> None:
        data = self.body()
        if TRACKER.state in ('docking', 'undocking'):
            raise ApiError(409, 'dock_busy',
                           f'A {TRACKER.state} operation is already running')

        navigate_to_staging = bool(data.get('navigate_to_staging', True))
        handle = await send_dock_goal(self.bridge, navigate_to_staging)
        self.opts['spawn'](await_dock_result(self.bridge, handle))
        self.send({'accepted': True,
                   'navigate_to_staging': navigate_to_staging}, status=202)


class UndockHandler(BaseHandler):
    """Undock and stop.

    Sends the undock action with no goal pose. dock_manager treats an absent
    pose as "undock only" and does not navigate afterwards — deliberately, so
    an empty request cannot be read as "drive to the map origin", which is the
    dock itself once the map was made while docked.
    """

    async def post(self) -> None:
        if TRACKER.state in ('docking', 'undocking'):
            raise ApiError(409, 'dock_busy',
                           f'A {TRACKER.state} operation is already running')
        handle = await send_undock_goal(self.bridge)
        self.opts['spawn'](await_undock_result(self.bridge, handle))
        self.send({'accepted': True}, status=202)


async def cancel_active_dock(bridge, reason: str = 'canceled') -> bool:
    if TRACKER.state not in ('docking', 'undocking'):
        return False
    if TRACKER.handle is not None:
        try:
            await ros_future(TRACKER.handle.cancel_goal_async(), timeout=5.0)
        except Exception:
            pass
    TRACKER.finish('canceled', reason)
    if hasattr(bridge, 'release_video_stream'):
        bridge.release_video_stream()
    if hasattr(bridge, 'publish_display_state'):
        bridge.publish_display_state('ready')
    bridge.emit_event('dock.cancelled', {'reason': reason})
    return True


class DockCancelHandler(BaseHandler):
    """Cancel an in-progress dock/undock goal. Mirrors navigation.py's own
    CancelHandler exactly, against this module's own TRACKER — dock/undock
    goals are tracked separately from plain navigation goals (see
    _DockTracker above), so navigation's cancel route can't reach these."""

    async def delete(self) -> None:
        canceled = await cancel_active_dock(self.bridge, 'Canceled by API request')
        if not canceled:
            self.send({'canceled': False, 'reason': 'no active dock operation'})
            return
        self.send({'canceled': True})


class DockStatusHandler(BaseHandler):
    """Combined view: what dock_manager reports and what the battery proves.

    Both are included because they can legitimately disagree — a robot pushed
    onto the dock by hand is charging while dock_manager still says 'undocked',
    and charging current is the ground truth for physical connection.
    """

    def get(self) -> None:
        battery_data, bat_age = self.bridge.get_with_age('battery')
        battery = battery_data or {}
        tag = self.bridge.get('dock_tag')
        dock_status, age = self.bridge.get_with_age('dock_status')
        battery_fresh = (battery_data is not None) and (bat_age < 5.0)
        is_charging = bool(battery.get('charging')) and battery_fresh
        effective_state = dock_status or 'unknown'
        if is_charging and TRACKER.state == 'docking':
            TRACKER.finish('docked', 'Charging connection established')
            if hasattr(self.bridge, 'publish_display_state'):
                self.bridge.publish_display_state('ready')
            if hasattr(self.bridge, 'publish_led_command'):
                self.bridge.publish_led_command('breathe,0,255,0,1500')
        if not is_charging and effective_state in ('charging', 'full'):
            effective_state = 'undocked'
        elif is_charging and effective_state in ('undocked', 'unknown'):
            effective_state = 'full' if battery.get('status') == 'full' else 'charging'
        self.send({
            'state': effective_state,
            'age_sec': age,
            'operation': TRACKER.state,
            'message': TRACKER.message,
            'charging': is_charging,
            'battery_status': battery.get('status'),
            'tag_visible': bool(tag.get('visible')) if tag else False,
        })


class DockPoseHandler(BaseHandler):
    """Read or set where the robot believes its dock is."""

    def _dock_files(self, map_name: str | None = None) -> list[str]:
        files = []
        if map_name:
            for candidate in (
                os.path.expanduser(f'~/.navpromini_dock_pose_{map_name}.json'),
                f'/home/navpromini/.navpromini_dock_pose_{map_name}.json',
                f'/root/.navpromini_dock_pose_{map_name}.json',
            ):
                if candidate not in files and os.path.isdir(os.path.dirname(candidate)):
                    files.append(candidate)
        for candidate in (
            os.path.expanduser('~/.navpromini_dock_pose.json'),
            '/home/navpromini/.navpromini_dock_pose.json',
            '/root/.navpromini_dock_pose.json',
        ):
            if candidate not in files and os.path.isdir(os.path.dirname(candidate)):
                files.append(candidate)
        return files

    def get(self) -> None:
        value = None
        age = 0.0

        # If currently creating a new map in mapping mode, old map dock poses are invalid!
        mode_state = self.opts.get('mode_state')
        if mode_state and mode_state.mode == 'mapping':
            cached, topic_age = self.bridge.get_with_age('dock_pose')
            if cached is not None and cached.get('frame') == 'map':
                self.send(cached)
                return
            raise ApiError(404, 'no_dock_pose', 'No dock pose in active mapping session')

        store = self.opts.get('store')
        requested_map = self.get_argument('map', None)
        target_map = requested_map or (store.current_map() if store else None)

        # 1. Authoritative check: target map's 'Charging Dock' waypoint from SQLite store
        if store and target_map:
            dock_wp = store.get_waypoint('Charging Dock', target_map)
            if not dock_wp:
                for wp in store.list_waypoints(target_map):
                    if wp.get('type') == 'dock' and 'standoff' not in wp.get('name', '').lower():
                        dock_wp = wp
                        break
            if dock_wp and 'x' in dock_wp and 'y' in dock_wp:
                x = float(dock_wp['x'])
                y = float(dock_wp['y'])
                theta = float(dock_wp.get('theta', 0.0))
                value = {
                    'x': x,
                    'y': y,
                    'theta': theta,
                    'standoff_x': x + 0.70 * math.cos(theta),
                    'standoff_y': y + 0.70 * math.sin(theta),
                    'standoff_theta': theta,
                    'frame': 'map',
                }
                age = 0.0

        # 2. Check per-map persistent files
        if value is None and target_map:
            existing = [p for p in self._dock_files(target_map) if os.path.isfile(p)]
            for dock_file in existing:
                try:
                    with open(dock_file, 'r') as f:
                        d = json.load(f)
                    if d.get('map') and d.get('map') != target_map:
                        continue
                    theta = d.get('theta')
                    if theta is None:
                        qz = d.get('qz', 0.0)
                        qw = d.get('qw', 1.0)
                        theta = 2.0 * math.atan2(qz, qw)
                    x = float(d['x'])
                    y = float(d['y'])
                    st_x = float(d.get('standoff_x', x + 0.70 * math.cos(theta)))
                    st_y = float(d.get('standoff_y', y + 0.70 * math.sin(theta)))
                    st_th = float(d.get('standoff_theta', theta))
                    value = {
                        'x': x,
                        'y': y,
                        'theta': theta,
                        'standoff_x': st_x,
                        'standoff_y': st_y,
                        'standoff_theta': st_th,
                        'frame': d.get('frame_id', 'map') or 'map',
                    }
                    age = 0.0
                    break
                except Exception:
                    pass

        # 3. Fall back to ROS topic cache (only if querying current active map)
        if value is None and (not requested_map or requested_map == (store.current_map() if store else None)):
            cached, topic_age = self.bridge.get_with_age('dock_pose')
            if cached is not None:
                x = float(cached['x'])
                y = float(cached['y'])
                theta = float(cached.get('theta', 0.0))
                value = {
                    'x': x,
                    'y': y,
                    'theta': theta,
                    'standoff_x': float(cached.get('standoff_x', x + 0.70 * math.cos(theta))),
                    'standoff_y': float(cached.get('standoff_y', y + 0.70 * math.sin(theta))),
                    'standoff_theta': float(cached.get('standoff_theta', theta)),
                    'frame': cached.get('frame', 'map'),
                }
                age = topic_age

        if value is None:
            raise ApiError(404, 'no_dock_pose',
                           f'No dock pose is known for map {target_map!r}. Set one, or map the area with '
                           'the robot docked so the map origin defines it.')
        self.send({'data': value, 'age_sec': age})

    def put(self) -> None:
        data = self.body(('x', 'y'))
        x, y = float(data['x']), float(data['y'])
        if bool(data.get('use_compass', False)) or 'compass_deg' in data:
            from .navigation import compass_deg_to_enu_rad
            c_deg = float(data.get('compass_deg', data.get('theta', 0.0))) % 360.0
            theta = compass_deg_to_enu_rad(c_deg)
        else:
            theta = float(data.get('theta', 0.0))
            c_deg = (90.0 - math.degrees(theta)) % 360.0
        standoff_dist = 0.70
        standoff_x = x + standoff_dist * math.cos(theta)
        standoff_y = y + standoff_dist * math.sin(theta)
        standoff_theta = theta

        store = self.opts.get('store')
        target_map = data.get('map') or (store.current_map() if store else None)
        is_active_map = (not target_map) or (store and target_map == store.current_map())

        dock_data = {
            'x': x,
            'y': y,
            'theta': theta,
            'compass_deg': round(c_deg, 2),
            'frame_id': 'map',
            'standoff_x': standoff_x,
            'standoff_y': standoff_y,
            'standoff_theta': standoff_theta,
        }

        if is_active_map:
            msg = PoseStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = self.bridge.get_clock().now().to_msg()
            msg.pose.position.x = x
            msg.pose.position.y = y
            msg.pose.orientation.z = math.sin(theta / 2.0)
            msg.pose.orientation.w = math.cos(theta / 2.0)
            if 'dock_pose_pub' in self.opts:
                self.opts['dock_pose_pub'].publish(msg)

            with self.bridge._lock:
                self.bridge._cache['dock_pose'] = (
                    dock_data,
                    self.bridge.get_clock().now().nanoseconds / 1e9,
                )

        dock_dict = {
            'frame_id': 'map',
            'x': x,
            'y': y,
            'z': 0.0,
            'qx': 0.0,
            'qy': 0.0,
            'qz': math.sin(theta / 2.0),
            'qw': math.cos(theta / 2.0),
            'theta': theta,
            'standoff_x': standoff_x,
            'standoff_y': standoff_y,
            'standoff_theta': standoff_theta,
            'map': target_map,
        }
        pid = os.getpid()
        target_files = self._dock_files(target_map)
        # If not active map, only save per-map files, don't overwrite generic active ~/.navpromini_dock_pose.json
        if not is_active_map:
            target_files = [f for f in target_files if target_map and target_map in f]

        for dock_file in target_files:
            dir_name = os.path.dirname(dock_file)
            if not os.path.isdir(dir_name):
                continue
            try:
                tmp_path = f"{dock_file}.tmp.{pid}"
                with open(tmp_path, 'w') as f:
                    json.dump(dock_dict, f, indent=2)
                try:
                    os.chmod(tmp_path, 0o666)
                except OSError:
                    pass
                os.replace(tmp_path, dock_file)
            except Exception as exc:
                self.bridge.get_logger().warn(
                    f"Failed to persist dock pose to {dock_file}: {exc}")

        # Sync to SQLite store for target_map
        if store and target_map:
            try:
                store.put_waypoint({
                    'name': 'Charging Dock',
                    'type': 'dock',
                    'x': x,
                    'y': y,
                    'theta': theta,
                }, target_map)
                store.put_waypoint({
                    'name': 'Dock Standoff',
                    'type': 'dock',
                    'x': standoff_x,
                    'y': standoff_y,
                    'theta': standoff_theta,
                }, target_map)
            except Exception as exc:
                self.bridge.get_logger().warn(f"Failed to sync dock to waypoints store: {exc}")

        self.send(dock_data)

    def delete(self) -> None:
        self.bridge.invalidate('dock_pose')
        for dock_file in self._dock_files():
            if os.path.isfile(dock_file):
                try:
                    os.remove(dock_file)
                except Exception:
                    pass
        store = self.opts.get('store')
        if store:
            current_map = store.current_map()
            if current_map:
                try:
                    store.delete_waypoint('Charging Dock', current_map)
                    store.delete_waypoint('Dock Standoff', current_map)
                except Exception:
                    pass
        self.send({'deleted': True})


_TINY_JPEG = (
    b'\xff\xd8\xff\xe0\x00\x10JFIF\x00\x01\x01\x01\x00H\x00H\x00\x00'
    b'\xff\xdb\x00C\x00\x08\x06\x06\x07\x06\x05\x08\x07\x07\x07\t\t'
    b'\x08\n\x0c\x14\r\x0c\x0b\x0b\x0c\x19\x12\x13\x0f\x14\x1d\x1a'
    b'\x1f\x1e\x1d\x1a\x1c\x1c $.\' ",#\x1c\x1c(7),01444\x1f\'9=82<.342'
    b'\xff\xc0\x00\x0b\x08\x00\x01\x00\x01\x01\x01\x11\x00'
    b'\xff\xc4\x00\x1f\x00\x00\x01\x05\x01\x01\x01\x01\x01\x01\x00'
    b'\x00\x00\x00\x00\x00\x00\x00\x01\x02\x03\x04\x05\x06\x07\x08'
    b'\t\n\x0b\xff\xda\x00\x08\x01\x01\x00\x00?\x00\xbf\x00\xff\xd9'
)

_IMAGE_LEASE_TASK: asyncio.Task | None = None

async def _hold_video_lease(bridge, duration: float = 6.0):
    global _IMAGE_LEASE_TASK
    try:
        await asyncio.sleep(duration)
    except asyncio.CancelledError:
        return
    finally:
        if bridge and hasattr(bridge, 'release_video_stream'):
            bridge.release_video_stream()
        _IMAGE_LEASE_TASK = None


class DockDebugImageHandler(BaseHandler):
    """Serve the latest dock alignment debug frame or raw camera frame as JPEG."""

    async def get(self) -> None:
        global _IMAGE_LEASE_TASK
        if self.bridge and hasattr(self.bridge, 'acquire_video_stream'):
            if _IMAGE_LEASE_TASK is None:
                self.bridge.acquire_video_stream()
            else:
                _IMAGE_LEASE_TASK.cancel()
            _IMAGE_LEASE_TASK = asyncio.create_task(_hold_video_lease(self.bridge, 6.0))

        img_data = None
        if self.bridge:
            dbg_data, dbg_age = self.bridge.get_with_age('dock_debug_image')
            if dbg_data is not None and dbg_age < 2.5:
                img_data = dbg_data
            else:
                cam_data, cam_age = self.bridge.get_with_age('camera_image')
                if cam_data is not None and cam_age < 2.5:
                    img_data = cam_data

        if img_data is None and self.bridge:
            for _ in range(12):
                await asyncio.sleep(0.05)
                dbg_data, dbg_age = self.bridge.get_with_age('dock_debug_image')
                if dbg_data is not None and dbg_age < 2.0:
                    img_data = dbg_data
                    break
                cam_data, cam_age = self.bridge.get_with_age('camera_image')
                if cam_data is not None and cam_age < 2.0:
                    img_data = cam_data
                    break

        if img_data is None:
            img_data = _TINY_JPEG

        self.set_header('Content-Type', 'image/jpeg')
        self.set_header('Cache-Control', 'no-cache, no-store, must-revalidate')
        self.set_header('Pragma', 'no-cache')
        self.set_header('Expires', '0')
        self.write(img_data)


class DockDebugStreamHandler(BaseHandler):
    """Multipart MJPEG stream of dock debug / camera feed."""

    async def get(self) -> None:
        if self.bridge and hasattr(self.bridge, 'acquire_video_stream'):
            self.bridge.acquire_video_stream()
        try:
            self.set_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.set_header('Cache-Control', 'no-cache, no-store, must-revalidate')
            self.set_header('Pragma', 'no-cache')
            self.set_header('Connection', 'close')

            last_sent = None
            while not self._finished:
                img_data = None
                if self.bridge:
                    dbg_data, dbg_age = self.bridge.get_with_age('dock_debug_image')
                    if dbg_data is not None and dbg_age < 2.5:
                        img_data = dbg_data
                    else:
                        cam_data, cam_age = self.bridge.get_with_age('camera_image')
                        if cam_data is not None and cam_age < 2.5:
                            img_data = cam_data

                if img_data and img_data != last_sent:
                    header = (
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(img_data)}\r\n\r\n".encode()
                    )
                    self.write(header + img_data + b"\r\n")
                    await self.flush()
                    last_sent = img_data
                await asyncio.sleep(0.06)
        except (tornado.iostream.StreamClosedError, asyncio.CancelledError):
            pass
        finally:
            if self.bridge and hasattr(self.bridge, 'release_video_stream'):
                self.bridge.release_video_stream()


def resolve_dock_pose_for_map(bridge, store, map_name: str | None = None) -> dict | None:
    """Resolve active dock pose dict {'x', 'y', 'theta'} from store, disk, or bridge cache."""
    target_map = map_name or (store.current_map() if store else None)
    if store and target_map:
        dock_wp = store.get_waypoint('Charging Dock', target_map)
        if not dock_wp:
            for wp in store.list_waypoints(target_map):
                if wp.get('type') == 'dock' and 'standoff' not in wp.get('name', '').lower():
                    dock_wp = wp
                    break
        if dock_wp and 'x' in dock_wp and 'y' in dock_wp:
            return {
                'x': float(dock_wp['x']),
                'y': float(dock_wp['y']),
                'theta': float(dock_wp.get('theta', 0.0)),
            }

    candidates = []
    if target_map:
        candidates.extend([
            os.path.expanduser(f'~/.navpromini_dock_pose_{target_map}.json'),
            f'/home/navpromini/.navpromini_dock_pose_{target_map}.json',
            f'/root/.navpromini_dock_pose_{target_map}.json',
        ])
    if not map_name or (store and map_name == store.current_map()):
        candidates.extend([
            os.path.expanduser('~/.navpromini_dock_pose.json'),
            '/home/navpromini/.navpromini_dock_pose.json',
            '/root/.navpromini_dock_pose.json',
        ])
    for fp in candidates:
        if os.path.isfile(fp):
            try:
                with open(fp, 'r') as f:
                    d = json.load(f)
                if target_map and d.get('map') and d.get('map') != target_map:
                    continue
                if 'x' in d and 'y' in d:
                    th = d.get('theta')
                    if th is None:
                        th = 2.0 * math.atan2(float(d.get('qz', 0.0)), float(d.get('qw', 1.0)))
                    return {'x': float(d['x']), 'y': float(d['y']), 'theta': float(th)}
            except Exception:
                pass

    if bridge is not None:
        cached = bridge.get('dock_pose')
        if isinstance(cached, dict) and 'x' in cached and 'y' in cached:
            return {
                'x': float(cached['x']),
                'y': float(cached['y']),
                'theta': float(cached.get('theta', 0.0)),
            }
    return None


def is_in_dock_lock_zone(
    bridge,
    store,
    x: float,
    y: float,
    map_name: str | None = None,
    standoff: float = 0.70,
) -> bool:
    """Match dock_manager_node._is_in_dock_zone bounding box:
    x_rel in [-0.35, max(0.40, standoff - 0.10)) and |y_rel| <= max(0.60, standoff).
    """
    dock = resolve_dock_pose_for_map(bridge, store, map_name)
    if dock is None:
        return False
    dx = float(x) - dock['x']
    dy = float(y) - dock['y']
    th = dock['theta']
    x_rel = dx * math.cos(th) + dy * math.sin(th)
    y_rel = -dx * math.sin(th) + dy * math.cos(th)
    longitudinal_limit = max(0.40, standoff - 0.10)
    lat_limit = max(0.60, standoff)
    return (-0.35 <= x_rel < longitudinal_limit) and (abs(y_rel) <= lat_limit)
