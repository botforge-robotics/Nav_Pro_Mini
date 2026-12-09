#!/usr/bin/env python3
"""Map listing, saving, deleting and activation."""

from __future__ import annotations

import base64
import json
import math
import os
import numpy as np
import yaml
from navpromini_launch_manager_interfaces.srv import DeleteMap, GetMapList, LaunchWithArgs

from ..map_postprocess import find_map_yaml_and_pgm, postprocess_occupancy_grid
from .base import ApiError, BaseHandler
from .roscall import call_service

# Maps live in navpromini_mapping's share directory. Note this is inside the
# colcon INSTALL tree, not a stable data path — a clean rebuild can remove
# saved maps. Documented rather than silently worked around, because the fix
# belongs in the workspace layout, not in this API.
MAP_PACKAGE = 'navpromini_mapping'
MAP_RELPATH = 'maps'
MAP_PATH = f'{MAP_PACKAGE}/{MAP_RELPATH}'


FILTER_TOKENS = ('_keepout', '_mask', '_filter', '_speed', '_zone', '_restricted', '_costmap')


def is_valid_base_map(name: str) -> bool:
    """Return True if name is a valid base map and not an internal costmap filter mask."""
    if not name or name.startswith('.'):
        return False
    lower = name.lower()
    return not any(tok in lower for tok in FILTER_TOKENS)


def list_maps_from_disk() -> list[str]:
    """Scan known map directories directly on disk for .yaml map files."""
    dirs = []
    try:
        from ament_index_python.packages import get_package_share_directory
        share = os.path.join(get_package_share_directory('navpromini_mapping'), 'maps')
        if os.path.isdir(share):
            dirs.append(share)
    except Exception:
        pass
    dirs.extend([
        '/home/navpromini/NavProMini_ws/install/navpromini_mapping/share/navpromini_mapping/maps',
        '/home/navpromini/NavProMini_ws/src/navpromini_mapping/maps',
    ])
    found = set()
    for d in dirs:
        if not os.path.isdir(d):
            continue
        try:
            for fname in os.listdir(d):
                if fname.endswith('.yaml'):
                    stem = fname[:-5]
                    if is_valid_base_map(stem):
                        found.add(stem)
        except Exception:
            pass
    return sorted(list(found))


def _read_pgm(path: str) -> tuple[int, int, int, np.ndarray]:
    with open(path, 'rb') as f:
        data = f.read()

    idx = 0
    tokens: list[bytes] = []
    n = len(data)
    while len(tokens) < 4 and idx < n:
        ch = data[idx:idx + 1]
        if ch in b' \t\r\n':
            idx += 1
        elif ch == b'#':
            nl = data.find(b'\n', idx)
            idx = n if nl < 0 else nl + 1
        else:
            end = idx
            while end < n and data[end:end + 1] not in b' \t\r\n#':
                end += 1
            tokens.append(data[idx:end])
            idx = end

    magic = tokens[0]
    w, h, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    # Skip single whitespace byte after maxval in P5
    if magic == b'P5':
        if idx < n and data[idx:idx + 1] in b' \t\r\n':
            idx += 1
        arr = np.frombuffer(data[idx:idx + w * h], dtype=np.uint8).reshape((h, w)).copy()
    elif magic == b'P2':
        vals = [int(x) for x in data[idx:].split()[: w * h]]
        arr = np.array(vals, dtype=np.uint8).reshape((h, w))
    else:
        raise ValueError(f'Unsupported PGM magic: {magic!r}')
    return w, h, maxval, arr


def _write_pgm(path: str, arr: np.ndarray, maxval: int = 255) -> None:
    h, w = arr.shape
    header = f'P5\n{w} {h}\n{maxval}\n'.encode('ascii')
    with open(path, 'wb') as f:
        f.write(header)
        f.write(arr.astype(np.uint8).tobytes())


def _rotate_pgm_and_yaml(
    yaml_path: str,
    pgm_path: str,
    angle_rad: float,
    *,
    north_yaw: float | None = None,
) -> tuple[int, int, float]:
    """Rotate a map's .pgm grid and .yaml origin around world (0, 0) by angle_rad (CCW)."""
    with open(yaml_path, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f) or {}

    res = float(meta.get('resolution', 0.05))
    origin = meta.get('origin', [0.0, 0.0, 0.0])
    ox, oy = float(origin[0]), float(origin[1])

    w, h, maxval, grid = _read_pgm(pgm_path)
    c_th = math.cos(angle_rad)
    s_th = math.sin(angle_rad)

    corners_x = [ox, ox + w * res, ox, ox + w * res]
    corners_y = [oy, oy, oy + h * res, oy + h * res]
    rot_x = [c_th * x - s_th * y for x, y in zip(corners_x, corners_y)]
    rot_y = [s_th * x + c_th * y for x, y in zip(corners_x, corners_y)]

    min_x, max_x = min(rot_x), max(rot_x)
    min_y, max_y = min(rot_y), max(rot_y)
    new_w = max(1, int(math.ceil((max_x - min_x) / res - 1e-9)))
    new_h = max(1, int(math.ceil((max_y - min_y) / res - 1e-9)))

    r_out, c_out = np.indices((new_h, new_w), dtype=np.float64)
    wx_p = min_x + (c_out + 0.5) * res
    wy_p = min_y + (new_h - 1 - r_out + 0.5) * res

    wx = c_th * wx_p + s_th * wy_p
    wy = -s_th * wx_p + c_th * wy_p

    c_in = np.floor((wx - ox) / res).astype(np.int32)
    r_in = (h - 1 - np.floor((wy - oy) / res)).astype(np.int32)

    out_grid = np.full((new_h, new_w), 205, dtype=np.uint8)
    valid = (c_in >= 0) & (c_in < w) & (r_in >= 0) & (r_in < h)
    out_grid[valid] = grid[r_in[valid], c_in[valid]]

    _write_pgm(pgm_path, out_grid, maxval=maxval)
    meta['origin'] = [round(min_x, 4), round(min_y, 4), 0.0]
    if north_yaw is None:
        prev_north = float(meta.get('north_yaw', math.pi / 2.0))
        new_north = math.atan2(math.sin(prev_north + angle_rad), math.cos(prev_north + angle_rad))
    else:
        new_north = math.atan2(math.sin(north_yaw), math.cos(north_yaw))
    meta['north_yaw'] = round(new_north, 6)
    with open(yaml_path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(meta, f, sort_keys=False)
    return new_w, new_h, new_north


def _align_map_to_compass(name: str, anchor_yaw: float) -> None:
    """Rotate saved .pgm and update .yaml origin so every floor shares compass orientation."""
    if abs(anchor_yaw) <= 0.01:
        return
    yaml_path, pgm_path = find_map_yaml_and_pgm(name)
    if not yaml_path or not pgm_path:
        return
    _rotate_pgm_and_yaml(yaml_path, pgm_path, anchor_yaw, north_yaw=math.pi / 2.0)


def _rotate_saved_dock_pose(name: str, anchor_yaw: float, store=None) -> None:
    """Rotate saved dock pose & recompute standoff directly wrt rotated dock pose."""
    if abs(anchor_yaw) <= 0.01:
        return
    src_candidates = [
        os.path.expanduser(f'~/.navpromini_dock_pose_{name}.json'),
        f'/home/navpromini/.navpromini_dock_pose_{name}.json',
        os.path.expanduser('~/.navpromini_dock_pose.json'),
        '/home/navpromini/.navpromini_dock_pose.json',
        '/root/.navpromini_dock_pose.json',
    ]
    dock = None
    for p in src_candidates:
        if os.path.isfile(p):
            try:
                with open(p, 'r', encoding='utf-8') as f:
                    dock = json.load(f)
                break
            except Exception:
                pass
    if not isinstance(dock, dict) or 'x' not in dock or 'y' not in dock:
        return
    if dock.get('compass_aligned_map') == name:
        return

    c, s = math.cos(anchor_yaw), math.sin(anchor_yaw)
    x0, y0 = float(dock['x']), float(dock['y'])
    th0 = float(dock.get('theta', 0.0))
    rx = c * x0 - s * y0
    ry = s * x0 + c * y0
    rth = math.atan2(math.sin(th0 + anchor_yaw), math.cos(th0 + anchor_yaw))

    standoff = 0.70
    dock['x'] = rx
    dock['y'] = ry
    dock['theta'] = rth
    dock['qx'] = 0.0
    dock['qy'] = 0.0
    dock['qz'] = math.sin(rth * 0.5)
    dock['qw'] = math.cos(rth * 0.5)
    st_x = rx + standoff * math.cos(rth)
    st_y = ry + standoff * math.sin(rth)
    dock['standoff_x'] = st_x
    dock['standoff_y'] = st_y
    dock['standoff_theta'] = rth
    dock['map'] = name
    dock['compass_aligned_map'] = name
    dock['compass_yaw'] = anchor_yaw

    if store is not None:
        try:
            store.put_waypoint(
                {'name': 'Charging Dock', 'type': 'dock', 'x': rx, 'y': ry, 'theta': rth},
                name,
            )
            store.put_waypoint(
                {
                    'name': 'Dock Standoff',
                    'type': 'dock',
                    'x': st_x,
                    'y': st_y,
                    'theta': math.atan2(ry - st_y, rx - st_x),
                },
                name,
            )
        except Exception:
            pass

    out_files = [
        f'/home/navpromini/.navpromini_dock_pose_{name}.json',
        os.path.expanduser(f'~/.navpromini_dock_pose_{name}.json'),
        '/home/navpromini/.navpromini_dock_pose.json',
        os.path.expanduser('~/.navpromini_dock_pose.json'),
    ]
    for fp in dict.fromkeys(out_files):
        d = os.path.dirname(fp)
        if not os.path.isdir(d):
            continue
        try:
            with open(fp, 'w', encoding='utf-8') as f:
                json.dump(dock, f, indent=2)
        except OSError:
            pass


def _postprocess_map(name: str) -> dict:
    """Run vacuum-style LiDAR noise removal and wall smoothing on saved map."""
    yaml_path, pgm_path = find_map_yaml_and_pgm(name)
    if not pgm_path:
        return {'speckles_removed': 0, 'gaps_closed': 0, 'walls_smoothed': 0}
    _, _, maxval, grid = _read_pgm(pgm_path)
    cleaned, stats = postprocess_occupancy_grid(grid)
    _write_pgm(pgm_path, cleaned, maxval=maxval)
    return stats


def _sync_map_files(name: str) -> None:
    """Ensure map files exist in both src and install share directories."""
    import shutil
    dirs = []
    try:
        from ament_index_python.packages import get_package_share_directory
        share = os.path.join(get_package_share_directory('navpromini_mapping'), 'maps')
        if os.path.isdir(share):
            dirs.append(share)
    except Exception:
        pass
    dirs.extend([
        os.path.join(os.path.expanduser('~'), 'NavProMini_ws', 'install', 'navpromini_mapping', 'share', 'navpromini_mapping', 'maps'),
        os.path.join(os.path.expanduser('~'), 'NavProMini_ws', 'src', 'navpromini_mapping', 'maps'),
        '/home/navpromini/NavProMini_ws/install/navpromini_mapping/share/navpromini_mapping/maps',
        '/home/navpromini/NavProMini_ws/src/navpromini_mapping/maps',
    ])
    unique_dirs = []
    for d in dirs:
        ad = os.path.abspath(d)
        if os.path.isdir(ad) and ad not in unique_dirs:
            unique_dirs.append(ad)

    for ext in ('.yaml', '.pgm', '.posegraph', '.data'):
        source_file = None
        for d in unique_dirs:
            candidate = os.path.join(d, f'{name}{ext}')
            if os.path.isfile(candidate):
                if source_file is None or os.path.getmtime(candidate) > os.path.getmtime(source_file):
                    source_file = candidate
        if source_file:
            for d in unique_dirs:
                dest = os.path.join(d, f'{name}{ext}')
                if os.path.abspath(dest) != os.path.abspath(source_file):
                    try:
                        shutil.copy2(source_file, dest)
                    except Exception:
                        pass


async def save_map(bridge, store, name: str, overwrite: bool) -> dict:
    """Save the current map under a name. Shared by MapsHandler.post and
    mode.FinishMappingHandler (doc §12's atomic FINISH_MAPPING).

    launch_manager verifies a save by diffing the map list, and returns
    success=False with "already exist" when the name was already present —
    even though the save itself ran. That is ambiguous for an API, so an
    existing name is a 409 unless the caller passes overwrite=True.
    """
    name = str(name).strip()
    if not name or '/' in name or name.startswith('.'):
        raise ApiError(400, 'invalid_name',
                       'name must be a simple file name without "/"')

    req = LaunchWithArgs.Request()
    req.package = MAP_PACKAGE
    req.launch_file = 'map_saver.launch.py'
    req.arguments = f'map_name:={name}'
    resp = await call_service(bridge.cli_launch, req, 'save_map', timeout=120.0)

    already = 'already exist' in (resp.message or '').lower()
    if resp.success:
        _sync_map_files(name)
        anchor_yaw = bridge.get_mapping_compass_yaw()
        if anchor_yaw is not None:
            try:
                _align_map_to_compass(name, anchor_yaw)
                _rotate_saved_dock_pose(name, anchor_yaw, store=store)
            except Exception as exc:
                bridge.get_logger().warn(f'Compass map alignment skipped: {exc}')
        try:
            _postprocess_map(name)
        except Exception as exc:
            bridge.get_logger().warn(f'Map postprocess skipped: {exc}')
        _sync_map_files(name)
        bridge.emit_event('map.saved', {'name': name})
        return {'saved': True, 'name': name}
    if already and overwrite:
        # The save ran; only the "is this new?" check failed.
        _sync_map_files(name)
        anchor_yaw = bridge.get_mapping_compass_yaw()
        if anchor_yaw is not None:
            try:
                _align_map_to_compass(name, anchor_yaw)
                _rotate_saved_dock_pose(name, anchor_yaw, store=store)
            except Exception as exc:
                bridge.get_logger().warn(f'Compass map alignment skipped: {exc}')
        try:
            _postprocess_map(name)
        except Exception as exc:
            bridge.get_logger().warn(f'Map postprocess skipped: {exc}')
        _sync_map_files(name)
        bridge.emit_event('map.saved', {'name': name, 'overwritten': True})
        return {'saved': True, 'name': name, 'overwritten': True}
    if already:
        raise ApiError(409, 'map_exists',
                       f'A map named {name!r} already exists. Resend with '
                       '{"overwrite": true} to replace it.', {'name': name})
    raise ApiError(500, 'save_failed', resp.message or 'map save failed')


class MapsHandler(BaseHandler):
    async def get(self) -> None:
        maps = []
        try:
            req = GetMapList.Request()
            req.path = MAP_PATH
            resp = await call_service(self.bridge.cli_maplist, req, 'get_map_list', timeout=3.0)
            if resp.success:
                maps = [m for m in list(resp.maplist) if is_valid_base_map(m)]
        except Exception:
            # Fallback to direct disk inspection if ROS service call times out or is slow
            maps = list_maps_from_disk()

        if not maps:
            # Double check disk if ROS service returned empty list
            disk_maps = list_maps_from_disk()
            if disk_maps:
                maps = disk_maps

        self.send({'maps': maps, 'count': len(maps),
                   'current': self.opts['store'].current_map()})

    async def post(self) -> None:
        data = self.body(('name',))
        result = await save_map(self.bridge, self.opts['store'],
                                data['name'], bool(data.get('overwrite')))
        self.send(result, status=201 if not result.get('overwritten') else 200)


class CurrentMapHandler(BaseHandler):
    def get(self) -> None:
        state = self.opts['mode_state']
        self.send({'current': self.opts['store'].current_map(),
                   'mode': state.mode})


class MapHandler(BaseHandler):
    async def delete(self, name: str) -> None:
        if not is_valid_base_map(name):
            raise ApiError(400, 'invalid_map_name',
                           f'{name!r} is an internal costmap filter mask and cannot be deleted as a map. '
                           'To modify or remove zones, use the /zones API.', {'map': name})
        state = self.opts['mode_state']
        if state.mode == 'navigation' and state.map_name == name:
            raise ApiError(409, 'map_in_use',
                           f'{name!r} is the map navigation is currently using. '
                           'Switch mode before deleting it.', {'map': name})
        req = DeleteMap.Request()
        req.map_name = name
        req.map_path = MAP_PATH
        resp = await call_service(self.bridge.cli_delmap, req, 'delete_map')
        if not resp.success:
            raise ApiError(404, 'map_not_found', resp.message or f'no map {name!r}')

        # Clean up database records (zones, waypoints, missions, road_networks) associated with the deleted map
        store = self.opts['store']
        try:
            for z in store.list_zones(name):
                store.delete_zone(z['id'], name)
            for wp in store.list_waypoints(name):
                store.delete_waypoint(wp['name'], name)
            for m in store.list_missions(name):
                store.delete_mission(m['id'], name)
            store.delete_road_network(name)
            if store.current_map() == name:
                store.set_current_map('default')
        except Exception:
            pass

        try:
            from .road_network import delete_roadnet_files
            delete_roadnet_files(name)
        except Exception:
            pass

        # Also remove all matching files (base and all filters/masks) from disk
        candidate_dirs = [
            '/home/navpromini/NavProMini_ws/install/navpromini_mapping/share/navpromini_mapping/maps',
            '/home/navpromini/NavProMini_ws/src/navpromini_mapping/maps',
        ]
        try:
            from ament_index_python.packages import get_package_share_directory
            share = os.path.join(get_package_share_directory('navpromini_mapping'), 'maps')
            if share not in candidate_dirs:
                candidate_dirs.append(share)
        except Exception:
            pass

        for d in candidate_dirs:
            if not os.path.isdir(d):
                continue
            try:
                for fname in os.listdir(d):
                    if fname.startswith(f"{name}_") or fname.startswith(f"{name}."):
                        target = os.path.join(d, fname)
                        if os.path.isfile(target):
                            try:
                                os.remove(target)
                            except Exception:
                                pass
            except Exception:
                pass

        self.bridge.emit_event('map.deleted', {'name': name})
        self.send({'deleted': True, 'name': name, 'detail': resp.message})


class ActivateMapHandler(BaseHandler):
    """Switch navigation to a different map (restarts the navigation stack)."""

    async def post(self, name: str) -> None:
        if not is_valid_base_map(name):
            raise ApiError(400, 'invalid_map',
                           f"'{name}' is an internal costmap filter mask, not a navigable map.")
        # Verify map exists on disk before trying to activate
        available = list_maps_from_disk()
        try:
            req = GetMapList.Request()
            req.path = MAP_PATH
            resp = await call_service(self.bridge.cli_maplist, req, 'get_map_list', timeout=3.0)
            if resp.success:
                available = [m for m in list(resp.maplist) if is_valid_base_map(m)]
        except Exception:
            pass
        if name not in available:
            raise ApiError(404, 'map_not_found',
                           f"No saved map named '{name}'. "
                           f"Available maps: {available}",
                           {'available': available})
        from .mode import switch_mode
        result = await switch_mode(self.opts, self.bridge, 'navigation', name)
        self.send(result, status=202)

import io
import numpy as np
from PIL import Image

class CurrentMapInfoHandler(BaseHandler):
    def get(self) -> None:
        state = self.opts.get('mode_state')
        m = self.bridge.get('map_msg')
        if not m or (state and state.mode == 'mapping' and not m):
            self.send({'loaded': False, 'current': self.opts['store'].current_map(), 'mode': state.mode if state else 'unknown'})
            return
        cur_name = self.opts['store'].current_map()
        north_yaw = math.pi / 2.0
        if cur_name:
            yp, _ = find_map_yaml_and_pgm(cur_name)
            if yp:
                try:
                    with open(yp, 'r', encoding='utf-8') as f:
                        ym = yaml.safe_load(f) or {}
                    if 'north_yaw' in ym:
                        north_yaw = float(ym['north_yaw'])
                except Exception:
                    pass
        resp = {
            'loaded': True,
            'current': cur_name,
            'mode': state.mode if state else 'unknown',
            'width': m.info.width,
            'height': m.info.height,
            'resolution': float(m.info.resolution),
            'north_yaw': north_yaw,
            'origin': {
                'x': float(m.info.origin.position.x),
                'y': float(m.info.origin.position.y)
            }
        }
        if self.get_argument('include_data', '0') in ('1', 'true', 'True'):
            resp['data'] = [int(v) for v in m.data]
        self.send(resp)

class CurrentMapRawHandler(BaseHandler):
    def get(self) -> None:
        m = self.bridge.get('map_msg')
        if not m:
            raise ApiError(404, 'no_map', 'No active occupancy grid map loaded')
        rotate = int(self.get_argument('rotate', 90))

        data = np.array(m.data, dtype=np.int8).reshape((m.info.height, m.info.width))
        data = np.flipud(data)
        if rotate == 90:
            data = np.rot90(data, -1)
        elif rotate == 180:
            data = np.rot90(data, 2)
        elif rotate == 270:
            data = np.rot90(data, 1)

        h, w = data.shape
        # RGB565 native:
        # 0x0863 (#0B0F19 unknown), 0x1926 (#1B2333 free), 0x3DFE (#38BDF8 wall)
        rgb565 = np.full((h, w), 0x0863, dtype=np.uint16)
        rgb565[data == 0] = 0x1926
        rgb565[data > 50] = 0x3DFE

        raw_bytes = rgb565.tobytes()
        self.set_header('Content-Type', 'application/octet-stream')
        self.set_header('X-Map-Width', str(w))
        self.set_header('X-Map-Height', str(h))
        self.set_header('X-Map-Resolution', str(m.info.resolution))
        self.set_header('X-Map-Origin-X', str(m.info.origin.position.x))
        self.set_header('X-Map-Origin-Y', str(m.info.origin.position.y))
        self.set_header('X-Map-Rotated', str(rotate))
        self.write(raw_bytes)

class CurrentMapImageHandler(BaseHandler):
    def get(self) -> None:
        m = self.bridge.get('map_msg')
        if not m:
            raise ApiError(404, 'no_map', 'No active occupancy grid map loaded')
        rotate = int(self.get_argument('rotate', 90))

        data = np.array(m.data, dtype=np.int8).reshape((m.info.height, m.info.width))
        data = np.flipud(data)
        if rotate == 90:
            data = np.rot90(data, -1)
        elif rotate == 180:
            data = np.rot90(data, 2)
        elif rotate == 270:
            data = np.rot90(data, 1)

        h, w = data.shape
        rgb = np.zeros((h, w, 3), dtype=np.uint8)
        rgb[data == -1] = [11, 15, 25]     # Unknown
        rgb[data == 0] = [30, 41, 59]      # Free space
        rgb[data > 50] = [56, 189, 248]    # Obstacle / wall

        im = Image.fromarray(rgb)
        buf = io.BytesIO()
        im.save(buf, format='PNG')
        self.set_header('Content-Type', 'image/png')
        self.write(buf.getvalue())


VALID_ZONE_TYPES = ('restricted', 'speed_limit', 'preferred_lane', 'work_zone')


def _validate_zone_payload(data: dict) -> dict:
    zone_id = str(data.get('id') or '').strip()
    if not zone_id:
        raise ApiError(400, 'invalid_field', "Zone 'id' is required")
    name = str(data.get('name') or zone_id).strip()
    zone_type = str(data.get('type') or 'restricted').strip()
    if zone_type not in VALID_ZONE_TYPES:
        raise ApiError(400, 'invalid_field',
                       f'type must be one of: {", ".join(VALID_ZONE_TYPES)}')
    points_raw = data.get('points')
    if not isinstance(points_raw, list) or len(points_raw) < 3:
        raise ApiError(400, 'invalid_field', 'points must be a list of at least 3 coordinates')
    cleaned_points = []
    for pt in points_raw:
        if not isinstance(pt, dict) or 'x' not in pt or 'y' not in pt:
            raise ApiError(400, 'invalid_field', 'each point must have x and y')
        try:
            cleaned_points.append({'x': float(pt['x']), 'y': float(pt['y'])})
        except (ValueError, TypeError) as e:
            raise ApiError(400, 'invalid_field', f'point coordinates must be numeric: {e}')

    zone = {
        'id': zone_id,
        'name': name,
        'type': zone_type,
        'points': cleaned_points,
    }
    if 'speed_limit_mps' in data and data['speed_limit_mps'] is not None:
        try:
            zone['speed_limit_mps'] = float(data['speed_limit_mps'])
        except (ValueError, TypeError):
            pass
    if 'color' in data and data['color']:
        zone['color'] = str(data['color'])
    return zone


class MapZonesHandler(BaseHandler):
    def get(self, map_name: str) -> None:
        store = self.opts['store']
        self.send({'map': map_name, 'zones': store.list_zones(map_name)})

    def post(self, map_name: str) -> None:
        store = self.opts['store']
        data = self.body()
        zone = _validate_zone_payload(data)
        zone['map'] = map_name
        store.put_zone(zone, map_name)
        self.bridge.emit_event('zone.saved', {'map': map_name, 'zone': zone})
        zone_mgr = self.opts.get('zone_mgr')
        if zone_mgr:
            zone_mgr.update_zones(map_name)
        self.send({'status': 'ok', 'map': map_name, 'zone': zone})


class MapZoneHandler(BaseHandler):
    def get(self, map_name: str, zone_id: str) -> None:
        store = self.opts['store']
        z = store.get_zone(zone_id, map_name)
        if not z:
            raise ApiError(404, 'not_found', f'Zone {zone_id!r} not found on map {map_name!r}')
        self.send(z)

    def delete(self, map_name: str, zone_id: str) -> None:
        store = self.opts['store']
        deleted = store.delete_zone(zone_id, map_name)
        if not deleted:
            raise ApiError(404, 'not_found', f'Zone {zone_id!r} not found on map {map_name!r}')
        self.bridge.emit_event('zone.deleted', {'map': map_name, 'id': zone_id})
        zone_mgr = self.opts.get('zone_mgr')
        if zone_mgr:
            zone_mgr.update_zones(map_name)
        self.send({'status': 'ok', 'map': map_name, 'id': zone_id})


class ZonesHandler(BaseHandler):
    def get(self) -> None:
        store = self.opts['store']
        map_name = self.get_argument('map', None) or store.current_map()
        self.send({'map': map_name, 'zones': store.list_zones(map_name)})

    def post(self) -> None:
        store = self.opts['store']
        data = self.body()
        map_name = str(data.get('map') or self.get_argument('map', None) or store.current_map())
        zone = _validate_zone_payload(data)
        zone['map'] = map_name
        store.put_zone(zone, map_name)
        self.bridge.emit_event('zone.saved', {'map': map_name, 'zone': zone})
        zone_mgr = self.opts.get('zone_mgr')
        if zone_mgr:
            zone_mgr.update_zones(map_name)
        self.send({'status': 'ok', 'map': map_name, 'zone': zone})


class ZoneHandler(BaseHandler):
    def get(self, zone_id: str) -> None:
        store = self.opts['store']
        map_name = self.get_argument('map', None) or store.current_map()
        z = store.get_zone(zone_id, map_name)
        if not z:
            raise ApiError(404, 'not_found', f'Zone {zone_id!r} not found')
        self.send(z)

    def delete(self, zone_id: str) -> None:
        store = self.opts['store']
        map_name = self.get_argument('map', None) or store.current_map()
        deleted = store.delete_zone(zone_id, map_name)
        if not deleted:
            raise ApiError(404, 'not_found', f'Zone {zone_id!r} not found')
        self.bridge.emit_event('zone.deleted', {'map': map_name, 'id': zone_id})
        zone_mgr = self.opts.get('zone_mgr')
        if zone_mgr:
            zone_mgr.update_zones(map_name)
        self.send({'status': 'ok', 'map': map_name, 'id': zone_id})


class MapRoadNetworkHandler(BaseHandler):
    """GET /maps/<name>/road_network
       POST /maps/<name>/road_network
       DELETE /maps/<name>/road_network
    """
    async def get(self, name: str) -> None:
        store = self.opts['store']
        from .road_network import read_roadnet_file
        geojson = store.get_road_network(name) or read_roadnet_file(name)
        if not geojson:
            geojson = {
                'type': 'FeatureCollection',
                'name': 'graph',
                'crs': {'type': 'name', 'properties': {'name': 'urn:ogc:def:crs:EPSG::3857'}},
                'features': [],
            }
        self.send({'map': name, 'geojson': geojson, 'features_count': len(geojson.get('features', []))})

    async def post(self, name: str) -> None:
        store = self.opts['store']
        from .road_network import save_roadnet_files, load_route_graph_into_route_server
        data = self.body()
        geojson = data.get('geojson') or data
        if not isinstance(geojson, dict) or geojson.get('type') != 'FeatureCollection':
            raise ApiError(400, 'invalid_geojson', 'Expected GeoJSON FeatureCollection')
        features = geojson.get('features', [])
        store.put_road_network(geojson, name)
        path = save_roadnet_files(name, geojson)
        loaded = False
        mode_state = self.opts.get('mode_state')
        if mode_state and mode_state.mode == 'navigation' and (mode_state.map_name == name or store.current_map() == name):
            try:
                loaded = await load_route_graph_into_route_server(self.bridge, name, store)
            except Exception:
                pass
        self.send({'saved': True, 'map': name, 'path': path, 'features_count': len(features), 'loaded_live': loaded})

    async def delete(self, name: str) -> None:
        store = self.opts['store']
        from .road_network import delete_roadnet_files
        store.delete_road_network(name)
        delete_roadnet_files(name)
        self.send({'deleted': True, 'map': name})


async def _reload_live_map_server(bridge, opts: dict, name: str, yaml_path: str) -> bool:
    """Ask Nav2 map_server to reload an edited/postprocessed map into /map."""
    mode_state = opts.get('mode_state')
    store = opts.get('store')
    is_active = (
        mode_state is not None
        and mode_state.mode == 'navigation'
        and (mode_state.map_name == name or (store and store.current_map() == name))
    )
    if not is_active:
        return False
    cli = getattr(bridge, 'cli_map_server_load', None)
    if cli is None or not cli.service_is_ready():
        return False
    try:
        from nav2_msgs.srv import LoadMap
        req = LoadMap.Request()
        req.map_url = yaml_path
        resp = await call_service(cli, req, 'map_server_load_map', timeout=10.0)
        bridge.invalidate('map_msg')
        return getattr(resp, 'result', 1) == 0
    except Exception as exc:
        bridge.get_logger().warn(f'map_server reload failed for {name}: {exc}')
        return False


class MapPostprocessHandler(BaseHandler):
    """POST /api/v1/maps/<name>/postprocess — run vacuum-style noise & wall smoothing."""

    async def post(self, name: str) -> None:
        if not is_valid_base_map(name):
            raise ApiError(400, 'invalid_map_name', f'Invalid map name {name!r}')
        yaml_path, pgm_path = find_map_yaml_and_pgm(name)
        if not yaml_path or not pgm_path:
            raise ApiError(404, 'map_not_found', f'Map {name!r} not found')
        stats = _postprocess_map(name)
        _sync_map_files(name)
        reloaded = await _reload_live_map_server(self.bridge, self.opts, name, yaml_path)
        self.bridge.emit_event('map.updated', {'name': name, 'postprocess': stats, 'reloaded_live': reloaded})
        self.send({'postprocessed': True, 'name': name, 'stats': stats, 'reloaded_live': reloaded})


class MapGridHandler(BaseHandler):
    """GET / PUT /api/v1/maps/<name>/grid — raw uint8 PGM grid for Map Editor."""

    def get(self, name: str) -> None:
        yaml_path, pgm_path = find_map_yaml_and_pgm(name)
        if not yaml_path or not pgm_path:
            raise ApiError(404, 'map_not_found', f'Map {name!r} not found')
        with open(yaml_path, 'r', encoding='utf-8') as f:
            meta = yaml.safe_load(f) or {}
        w, h, _, arr = _read_pgm(pgm_path)
        self.send({
            'name': name,
            'width': w,
            'height': h,
            'resolution': float(meta.get('resolution', 0.05)),
            'north_yaw': float(meta.get('north_yaw', math.pi / 2.0)),
            'origin': meta.get('origin', [0.0, 0.0, 0.0]),
            'data_b64': base64.b64encode(arr.tobytes()).decode('ascii'),
        })

    async def put(self, name: str) -> None:
        yaml_path, pgm_path = find_map_yaml_and_pgm(name)
        if not yaml_path or not pgm_path:
            raise ApiError(404, 'map_not_found', f'Map {name!r} not found')
        data = self.body()
        w, h, maxval, arr = _read_pgm(pgm_path)

        if 'data_b64' in data:
            raw = base64.b64decode(str(data['data_b64']))
            if len(raw) != w * h:
                raise ApiError(400, 'size_mismatch', f'Expected {w * h} bytes, got {len(raw)}')
            arr = np.frombuffer(raw, dtype=np.uint8).reshape((h, w)).copy()
        elif 'strokes' in data and isinstance(data['strokes'], list):
            yy, xx = np.ogrid[:h, :w]
            for st in data['strokes']:
                cx = float(st.get('cx', 0))
                cy = float(st.get('cy', 0))
                rad = max(0.5, float(st.get('radius', 2.0)))
                val = 0 if st.get('occupied', True) else 254
                mask = (xx - cx) ** 2 + (yy - cy) ** 2 <= rad ** 2
                arr[mask] = val
        else:
            raise ApiError(400, 'invalid_body', 'Provide data_b64 or strokes')

        _write_pgm(pgm_path, arr, maxval=maxval)
        _sync_map_files(name)
        reloaded = await _reload_live_map_server(self.bridge, self.opts, name, yaml_path)
        self.bridge.emit_event('map.updated', {'name': name, 'edited': True, 'reloaded_live': reloaded})
        self.send({'saved': True, 'name': name, 'width': w, 'height': h, 'reloaded_live': reloaded})


def _rotate_xy(x: float, y: float, c: float, s: float) -> tuple[float, float]:
    return (c * x - s * y, s * x + c * y)


def _rotate_geojson_coords(coords, c: float, s: float):
    if not isinstance(coords, list):
        return coords
    if coords and isinstance(coords[0], (int, float)) and len(coords) >= 2:
        rx, ry = _rotate_xy(float(coords[0]), float(coords[1]), c, s)
        return [rx, ry, *coords[2:]]
    return [_rotate_geojson_coords(item, c, s) for item in coords]


def rotate_map_in_place(
    name: str,
    angle_rad: float,
    store,
    bridge,
    opts: dict,
) -> dict:
    """Rotate a saved map in-place along with its waypoints, dock, zones, and road network."""
    yaml_path, pgm_path = find_map_yaml_and_pgm(name)
    if not yaml_path or not pgm_path:
        raise ApiError(404, 'map_not_found', f'Map {name!r} not found')

    new_w, new_h, new_north = _rotate_pgm_and_yaml(yaml_path, pgm_path, angle_rad)
    c, s = math.cos(angle_rad), math.sin(angle_rad)

    # 1. Rotate waypoints
    for wp in store.list_waypoints(name):
        rx, ry = _rotate_xy(float(wp['x']), float(wp['y']), c, s)
        th = float(wp.get('theta', 0.0))
        rth = math.atan2(math.sin(th + angle_rad), math.cos(th + angle_rad))
        store.put_waypoint({**wp, 'x': rx, 'y': ry, 'theta': rth}, name)

    # 2. Rotate dock JSON pose
    dock_files = [
        f'/home/navpromini/.navpromini_dock_pose_{name}.json',
        os.path.expanduser(f'~/.navpromini_dock_pose_{name}.json'),
    ]
    is_active_map = (store.current_map() == name)
    if is_active_map:
        dock_files.extend([
            '/home/navpromini/.navpromini_dock_pose.json',
            os.path.expanduser('~/.navpromini_dock_pose.json'),
        ])
    dock_data = None
    for fp in dock_files:
        if os.path.isfile(fp):
            try:
                with open(fp, 'r', encoding='utf-8') as f:
                    dock_data = json.load(f)
                break
            except Exception:
                pass
    if isinstance(dock_data, dict) and 'x' in dock_data and 'y' in dock_data:
        dx, dy = _rotate_xy(float(dock_data['x']), float(dock_data['y']), c, s)
        dth = float(dock_data.get('theta', 0.0))
        rdth = math.atan2(math.sin(dth + angle_rad), math.cos(dth + angle_rad))
        sx0 = float(dock_data.get('standoff_x', float(dock_data['x']) + 0.70 * math.cos(dth)))
        sy0 = float(dock_data.get('standoff_y', float(dock_data['y']) + 0.70 * math.sin(dth)))
        sx, sy = _rotate_xy(sx0, sy0, c, s)
        dock_data.update({
            'x': dx, 'y': dy, 'theta': rdth,
            'qx': 0.0, 'qy': 0.0,
            'qz': math.sin(rdth * 0.5), 'qw': math.cos(rdth * 0.5),
            'standoff_x': sx, 'standoff_y': sy, 'standoff_theta': rdth,
            'map': name,
        })
        for fp in dict.fromkeys(dock_files):
            if os.path.isdir(os.path.dirname(fp)):
                try:
                    with open(fp, 'w', encoding='utf-8') as f:
                        json.dump(dock_data, f, indent=2)
                except Exception:
                    pass
        if is_active_map and bridge is not None:
            with bridge._lock:
                bridge._cache['dock_pose'] = (
                    {
                        'x': dx, 'y': dy, 'theta': rdth, 'frame_id': 'map',
                        'standoff_x': sx, 'standoff_y': sy, 'standoff_theta': rdth,
                    },
                    bridge.get_clock().now().nanoseconds / 1e9,
                )

    # 3. Rotate zones and regenerate costmap masks
    for z in store.list_zones(name):
        pts = z.get('points', [])
        new_pts = []
        for pt in pts:
            rx, ry = _rotate_xy(float(pt['x']), float(pt['y']), c, s)
            new_pts.append({'x': rx, 'y': ry})
        store.put_zone({**z, 'points': new_pts}, name)
    zone_mgr = opts.get('zone_mgr')
    if zone_mgr:
        zone_mgr.update_zones(name)

    # 4. Rotate road network GeoJSON
    from .road_network import read_roadnet_file, save_roadnet_files
    geojson = store.get_road_network(name) or read_roadnet_file(name)
    if isinstance(geojson, dict) and geojson.get('features'):
        for feat in geojson['features']:
            geom = feat.get('geometry') if isinstance(feat, dict) else None
            if isinstance(geom, dict) and 'coordinates' in geom:
                geom['coordinates'] = _rotate_geojson_coords(geom['coordinates'], c, s)
        store.put_road_network(geojson, name)
        save_roadnet_files(name, geojson)

    _sync_map_files(name)
    return {
        'rotated': True,
        'name': name,
        'angle_deg': round(math.degrees(angle_rad), 3),
        'width': new_w,
        'height': new_h,
        'north_yaw': new_north,
    }


class MapRotateHandler(BaseHandler):
    """POST /api/v1/maps/<name>/rotate — rotate a saved map and all its features in place."""

    async def post(self, name: str) -> None:
        if not is_valid_base_map(name):
            raise ApiError(400, 'invalid_map_name', f'Invalid map name {name!r}')
        data = self.body()
        if 'angle_deg' in data:
            try:
                angle_deg = float(data['angle_deg'])
            except (TypeError, ValueError):
                raise ApiError(400, 'invalid_field', 'angle_deg must be numeric')
        elif 'direction' in data:
            d = str(data['direction']).strip().lower()
            dir_map = {'left': 90.0, 'ccw': 90.0, 'right': -90.0, 'cw': -90.0, 'flip': 180.0, '180': 180.0}
            if d not in dir_map:
                raise ApiError(400, 'invalid_field', 'direction must be left, right, or flip')
            angle_deg = dir_map[d]
        else:
            raise ApiError(400, 'missing_field', 'Provide angle_deg or direction')

        angle_rad = math.radians(angle_deg)
        res = rotate_map_in_place(name, angle_rad, self.opts['store'], self.bridge, self.opts)
        yaml_path, _ = find_map_yaml_and_pgm(name)
        reloaded = False
        if yaml_path:
            reloaded = await _reload_live_map_server(self.bridge, self.opts, name, yaml_path)
            if reloaded:
                try:
                    from .road_network import load_route_graph_into_route_server
                    await load_route_graph_into_route_server(self.bridge, name, self.opts['store'])
                except Exception:
                    pass
        res['reloaded_live'] = reloaded
        self.bridge.emit_event('map.updated', {'name': name, 'rotated': True, 'angle_deg': res['angle_deg'], 'reloaded_live': reloaded})
        self.send(res)



