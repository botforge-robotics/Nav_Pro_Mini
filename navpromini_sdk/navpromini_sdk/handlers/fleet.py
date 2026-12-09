#!/usr/bin/env python3
"""Fleet backup, ZIP export/import, and Peer-to-Peer 4-digit Master/Clone endpoints."""

from __future__ import annotations

import asyncio
import base64
import hashlib
import io
import json
import os
import secrets
import shutil
import socket
import tempfile
import threading
import time
import urllib.error
import urllib.request
import zipfile
from pathlib import Path
from typing import Any, Optional

from . import mode as mode_handlers
from .base import ApiError, BaseHandler

MASTER_TTL_SEC = 600.0
MAX_PIN_FAILURES = 10
_MAP_EXTS = ('.yaml', '.pgm', '.posegraph', '.data', '.geojson', '.json')


def _map_dirs() -> list[str]:
    dirs = []
    try:
        from ament_index_python.packages import get_package_share_directory
        dirs.append(os.path.join(get_package_share_directory('navpromini_mapping'), 'maps'))
    except Exception:
        pass
    dirs.extend([
        os.path.join(os.path.expanduser('~'), 'NavProMini_ws', 'install', 'navpromini_mapping', 'share', 'navpromini_mapping', 'maps'),
        os.path.join(os.path.expanduser('~'), 'NavProMini_ws', 'src', 'navpromini_mapping', 'maps'),
        '/home/navpromini/NavProMini_ws/install/navpromini_mapping/share/navpromini_mapping/maps',
        '/home/navpromini/NavProMini_ws/src/navpromini_mapping/maps',
    ])
    unique = []
    for d in dirs:
        ad = os.path.abspath(d)
        if os.path.isdir(ad) and ad not in unique:
            unique.append(ad)
    return unique


def _dock_pose_files() -> dict[str, str]:
    """Return {basename: newest_full_path} for all saved dock pose JSONs."""
    dirs = list(dict.fromkeys([
        '/home/navpromini',
        os.path.expanduser('~'),
        '/root',
    ]))
    found: dict[str, str] = {}
    for d in dirs:
        if not os.path.isdir(d):
            continue
        try:
            for fn in os.listdir(d):
                if fn.startswith('.navpromini_dock_pose') and fn.endswith('.json'):
                    p = os.path.join(d, fn)
                    if os.path.isfile(p):
                        if fn not in found or os.path.getmtime(p) > os.path.getmtime(found[fn]):
                            found[fn] = p
        except OSError:
            pass
    return found


def build_fleet_bundle_zip(store, *, map_dirs: Optional[list[str]] = None) -> tuple[bytes, dict]:
    """Build a verified fleet-cloning ZIP bundle excluding robot-unique identity/logs."""
    m_dirs = map_dirs if map_dirs is not None else _map_dirs()
    # Authoritative directory: only export maps that exist in the primary live map dir
    # (so orphaned/deleted files in secondary src/ or root/ overlays aren't resurrected).
    primary_dir = m_dirs[0] if m_dirs else None
    active_stems: set[str] = set()
    if primary_dir and os.path.isdir(primary_dir):
        try:
            for fn in os.listdir(primary_dir):
                if fn.endswith('.yaml') and '_' not in fn:
                    active_stems.add(fn[:-5])
        except OSError:
            pass

    map_files: dict[str, str] = {}
    scan_dirs = [primary_dir] if (primary_dir and map_dirs is None) else m_dirs
    for d in scan_dirs:
        if not d:
            continue
        try:
            for fn in os.listdir(d):
                if any(fn.endswith(ext) for ext in _MAP_EXTS):
                    fp = os.path.join(d, fn)
                    if os.path.isfile(fp):
                        if fn not in map_files or os.path.getmtime(fp) > os.path.getmtime(map_files[fn]):
                            map_files[fn] = fp
        except OSError:
            pass

    dock_files = {
        fn: fp
        for fn, fp in _dock_pose_files().items()
        if fn == '.navpromini_dock_pose.json'
        or not active_stems
        or any(fn == f'.navpromini_dock_pose_{s}.json' for s in active_stems)
    }
    fleet_db = store.export_fleet_data()

    motion_data: dict[str, Any] = {}
    try:
        from navpromini_controller.motion_config import (
            get_default_motion_settings,
            load_motion_settings,
        )
        motion_data = {
            'settings': load_motion_settings(),
            'defaults': get_default_motion_settings(),
        }
    except Exception:
        pass

    aliases_path = '/home/navpromini/.navpromini_map_aliases.json'
    if not os.path.isfile(aliases_path):
        aliases_path = os.path.expanduser('~/.navpromini_map_aliases.json')
    aliases_bytes: Optional[bytes] = None
    if os.path.isfile(aliases_path):
        try:
            aliases_bytes = Path(aliases_path).read_bytes()
        except OSError:
            pass

    checksums: dict[str, str] = {}
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, 'w', compression=zipfile.ZIP_DEFLATED) as zf:
        def _write_entry(arcname: str, raw: bytes) -> None:
            checksums[arcname] = hashlib.sha256(raw).hexdigest()
            zf.writestr(arcname, raw)

        _write_entry('fleet_db.json', json.dumps(fleet_db, indent=2).encode('utf-8'))
        _write_entry('motion_settings.json', json.dumps(motion_data, indent=2).encode('utf-8'))
        if aliases_bytes is not None:
            _write_entry('map_aliases.json', aliases_bytes)

        for fn, fp in sorted(map_files.items()):
            _write_entry(f'maps/{fn}', Path(fp).read_bytes())

        for fn, fp in sorted(dock_files.items()):
            _write_entry(f'dock_poses/{fn}', Path(fp).read_bytes())

        base_maps_count = sum(1 for fn in map_files if fn.endswith('.yaml') and '_keepout' not in fn and '_mask' not in fn and '_speed' not in fn)
        counts = {
            'maps': base_maps_count,
            'map_files': len(map_files),
            'dock_poses': len(dock_files),
            'waypoints': len(fleet_db['waypoints']),
            'zones': len(fleet_db['zones']),
            'road_networks': len(fleet_db['road_networks']),
            'missions': len(fleet_db['missions']),
            'schedules': len(fleet_db['schedules']),
        }
        manifest = {
            'format_version': 1,
            'created_ts': time.time(),
            'source_hostname': socket.gethostname(),
            'counts': counts,
            'sha256': checksums,
        }
        zf.writestr('manifest.json', json.dumps(manifest, indent=2).encode('utf-8'))

    return buf.getvalue(), manifest


def validate_fleet_bundle_zip(zip_bytes: bytes) -> tuple[dict, dict[str, bytes]]:
    """Verify ZIP integrity, ZipSlip safety, manifest version, and SHA-256 checksums."""
    try:
        zf = zipfile.ZipFile(io.BytesIO(zip_bytes), 'r')
    except zipfile.BadZipFile as exc:
        raise ApiError(400, 'invalid_zip', f'Not a valid ZIP archive: {exc}')

    with zf:
        names = zf.namelist()
        for nm in names:
            if nm.startswith('/') or '..' in Path(nm).parts:
                raise ApiError(400, 'unsafe_zip_path', f'Unsafe archive path: {nm}')
        if 'manifest.json' not in names or 'fleet_db.json' not in names:
            raise ApiError(400, 'invalid_bundle', 'Missing manifest.json or fleet_db.json in bundle')

        manifest = json.loads(zf.read('manifest.json').decode('utf-8'))
        if int(manifest.get('format_version', 0)) != 1:
            raise ApiError(400, 'unsupported_version', f"Unsupported bundle version: {manifest.get('format_version')}")

        checksums = manifest.get('sha256') or {}
        contents: dict[str, bytes] = {}
        for arcname, expected_hash in checksums.items():
            if arcname not in names:
                raise ApiError(400, 'corrupt_bundle', f'Missing entry listed in manifest: {arcname}')
            raw = zf.read(arcname)
            actual = hashlib.sha256(raw).hexdigest()
            if actual != expected_hash:
                raise ApiError(400, 'checksum_mismatch', f'SHA-256 mismatch for {arcname}')
            contents[arcname] = raw

    return manifest, contents


async def apply_fleet_bundle_zip(opts: dict, bridge, store, zip_bytes: bytes, *, map_dirs: Optional[list[str]] = None) -> dict:
    """Fail-safe atomic clean-replace import with automatic rollback on failure."""
    manifest, contents = validate_fleet_bundle_zip(zip_bytes)
    fleet_db = json.loads(contents['fleet_db.json'].decode('utf-8'))

    # Stop any running Nav2/SLAM processes before replacing map files cleanly
    state = opts.get('mode_state')
    if state is not None and state.mode != 'idle' and bridge is not None:
        try:
            await mode_handlers.switch_mode(opts, bridge, 'idle', None)
        except Exception as exc:
            raise ApiError(500, 'mode_stop_failed', f'Could not stop active robot mode before import: {exc}')

    m_dirs = map_dirs if map_dirs is not None else _map_dirs()
    backup_root = tempfile.mkdtemp(prefix='navpro_fleet_backup_')
    dock_dirs = [d for d in dict.fromkeys(['/home/navpromini', os.path.expanduser('~')]) if os.path.isdir(d)]

    try:
        # 1. Snapshot backups for fail-safe rollback
        shutil.copy2(store.path, os.path.join(backup_root, 'store.db'))
        map_backups: list[tuple[str, str]] = []
        for idx, d in enumerate(m_dirs):
            bdir = os.path.join(backup_root, f'maps_{idx}')
            shutil.copytree(d, bdir, dirs_exist_ok=True)
            map_backups.append((d, bdir))

        dock_backup = os.path.join(backup_root, 'dock_poses')
        os.makedirs(dock_backup, exist_ok=True)
        for fn, fp in _dock_pose_files().items():
            shutil.copy2(fp, os.path.join(dock_backup, fn))

        # 2. Clean old shared map files & install new ones
        for d in m_dirs:
            for fn in os.listdir(d):
                if any(fn.endswith(ext) for ext in _MAP_EXTS):
                    try:
                        os.remove(os.path.join(d, fn))
                    except OSError:
                        pass

        map_entries = {k[5:]: v for k, v in contents.items() if k.startswith('maps/') and len(k) > 5}
        for d in m_dirs:
            for fn, raw in map_entries.items():
                Path(os.path.join(d, fn)).write_bytes(raw)

        # Clean old dock pose files & write imported ones
        for d in dock_dirs:
            for fn in os.listdir(d):
                if fn.startswith('.navpromini_dock_pose') and fn.endswith('.json'):
                    try:
                        os.remove(os.path.join(d, fn))
                    except OSError:
                        pass
        dock_entries = {k[11:]: v for k, v in contents.items() if k.startswith('dock_poses/') and len(k) > 11}
        for d in dock_dirs:
            for fn, raw in dock_entries.items():
                outp = os.path.join(d, fn)
                Path(outp).write_bytes(raw)
                try:
                    os.chmod(outp, 0o666)
                except OSError:
                    pass

        # Map aliases
        if 'map_aliases.json' in contents:
            for ad in dict.fromkeys(['/home/navpromini', os.path.expanduser('~')]):
                if os.path.isdir(ad):
                    try:
                        Path(os.path.join(ad, '.navpromini_map_aliases.json')).write_bytes(contents['map_aliases.json'])
                    except OSError:
                        pass

        # Motion settings (speeds/accels only)
        if 'motion_settings.json' in contents:
            try:
                m_obj = json.loads(contents['motion_settings.json'].decode('utf-8'))
                from navpromini_controller.motion_config import save_motion_settings
                from .motion import apply_live_motion_parameters
                if isinstance(m_obj.get('settings'), dict):
                    saved_m = save_motion_settings(m_obj['settings'])
                    if bridge is not None:
                        apply_live_motion_parameters(bridge, saved_m)
            except Exception:
                pass

        # 3. Atomically clean & replace SQLite fleet tables (keeps error_logs intact)
        db_counts = store.replace_fleet_data(fleet_db)

        # Regenerate costmap filter masks for new active map
        zone_mgr = opts.get('zone_mgr')
        if zone_mgr is not None:
            try:
                zone_mgr.update_zones(store.current_map())
            except Exception:
                pass

        if bridge is not None:
            bridge.emit_event('fleet.imported', {'counts': db_counts, 'maps': len(map_entries)})

        return {
            'imported': True,
            'source_hostname': manifest.get('source_hostname'),
            'counts': {**db_counts, 'maps': manifest.get('counts', {}).get('maps', 0), 'dock_poses': len(dock_entries)},
        }

    except Exception as exc:
        # Fail-safe automatic rollback
        try:
            shutil.copy2(os.path.join(backup_root, 'store.db'), store.path)
            for orig_d, bdir in map_backups:
                for fn in os.listdir(orig_d):
                    try:
                        os.remove(os.path.join(orig_d, fn))
                    except OSError:
                        pass
                shutil.copytree(bdir, orig_d, dirs_exist_ok=True)
        except Exception:
            pass
        if isinstance(exc, ApiError):
            raise
        raise ApiError(500, 'import_failed', f'Clean import failed (rolled back): {exc}')
    finally:
        shutil.rmtree(backup_root, ignore_errors=True)


class _MasterCloneSession:
    """In-memory peer-to-peer 4-digit PIN Master cloning coordinator."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.active = False
        self.code = ''
        self.expires_at = 0.0
        self.bundle_bytes: Optional[bytes] = None
        self.manifest: Optional[dict] = None
        self.clone_count = 0
        self.failed_attempts = 0

    def start(self, bundle_bytes: bytes, manifest: dict) -> dict:
        code = f'{secrets.randbelow(9000) + 1000}'
        with self._lock:
            self.active = True
            self.code = code
            self.expires_at = time.time() + MASTER_TTL_SEC
            self.bundle_bytes = bundle_bytes
            self.manifest = manifest
            self.clone_count = 0
            self.failed_attempts = 0
        return self.status(include_code=True)

    def stop(self) -> dict:
        with self._lock:
            self.active = False
            self.code = ''
            self.bundle_bytes = None
            self.manifest = None
            self.expires_at = 0.0
        return {'active': False}

    def status(self, include_code: bool = True) -> dict:
        with self._lock:
            now = time.time()
            if self.active and now > self.expires_at:
                self.active = False
                self.code = ''
                self.bundle_bytes = None
            rem = max(0, int(self.expires_at - now)) if self.active else 0
            out: dict[str, Any] = {
                'active': self.active,
                'expires_in_sec': rem,
                'clone_count': self.clone_count,
                'counts': (self.manifest or {}).get('counts', {}) if self.active else {},
                'hostname': socket.gethostname(),
            }
            if include_code and self.active:
                out['code'] = self.code
            return out

    def get_bundle_for_code(self, code: str) -> bytes:
        with self._lock:
            now = time.time()
            if not self.active or now > self.expires_at or self.bundle_bytes is None:
                self.active = False
                raise ApiError(404, 'master_not_active', 'Master cloning session is not active or has expired')
            if self.failed_attempts >= MAX_PIN_FAILURES:
                self.active = False
                self.bundle_bytes = None
                raise ApiError(429, 'too_many_attempts', 'Master session locked after too many invalid PIN attempts')
            if str(code).strip() != self.code:
                self.failed_attempts += 1
                raise ApiError(403, 'invalid_code', 'Invalid 4-digit cloning code')
            self.clone_count += 1
            return self.bundle_bytes


MASTER_SESSION = _MasterCloneSession()


def _discover_master_candidates() -> list[str]:
    """Collect candidate Master IPs across all local /24 subnets + direct LAN/AP IPs."""
    candidates = ['10.42.1.1', '10.42.0.1']
    prefixes: set[str] = set()
    try:
        out = os.popen("ip -4 -o addr show | awk '{print $4}'").read()
        for cidr in out.splitlines():
            ip = cidr.split('/')[0].strip()
            if not ip or ip.startswith('127.'):
                continue
            parts = ip.split('.')
            if len(parts) == 4:
                prefixes.add(f'{parts[0]}.{parts[1]}.{parts[2]}')
    except Exception:
        pass
    for p in sorted(prefixes):
        for i in range(1, 255):
            candidates.append(f'{p}.{i}')
    return list(dict.fromkeys(candidates))


def _http_get_json(url: str, timeout: float = 0.6) -> Optional[dict]:
    try:
        req = urllib.request.Request(url, method='GET')
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            if resp.status == 200:
                return json.loads(resp.read().decode('utf-8'))
    except Exception:
        return None
    return None


def _http_get_bytes(url: str, timeout: float = 20.0) -> bytes:
    req = urllib.request.Request(url, method='GET')
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return resp.read()
    except urllib.error.HTTPError as exc:
        body = exc.read().decode('utf-8', errors='replace')
        raise ApiError(exc.code, 'master_download_failed', body or str(exc))
    except Exception as exc:
        raise ApiError(502, 'master_unreachable', f'Failed to download bundle from master: {exc}')


class FleetExportHandler(BaseHandler):
    """GET /api/v1/fleet/export — download portable fleet bundle ZIP."""

    def get(self) -> None:
        zip_bytes, _ = build_fleet_bundle_zip(self.opts['store'])
        host = socket.gethostname().replace(' ', '_')
        self.set_header('Content-Type', 'application/zip')
        self.set_header('Content-Disposition', f'attachment; filename="navpro_fleet_{host}.zip"')
        self.set_status(200)
        self.finish(zip_bytes)


class FleetImportHandler(BaseHandler):
    """POST /api/v1/fleet/import — clean-replace import from raw ZIP or {"zip_b64": ...}."""

    async def post(self) -> None:
        ctype = (self.request.headers.get('Content-Type') or '').lower()
        if 'application/zip' in ctype or 'application/octet-stream' in ctype:
            zip_bytes = bytes(self.request.body or b'')
        else:
            data = self.body(('zip_b64',))
            try:
                zip_bytes = base64.b64decode(str(data['zip_b64']))
            except Exception as exc:
                raise ApiError(400, 'invalid_base64', f'Invalid zip_b64: {exc}')

        res = await apply_fleet_bundle_zip(self.opts, self.bridge, self.opts['store'], zip_bytes)
        self.send(res)


class FleetMasterStartHandler(BaseHandler):
    """POST /api/v1/fleet/master/start — open 4-digit P2P Master cloning session."""

    def post(self) -> None:
        zip_bytes, manifest = build_fleet_bundle_zip(self.opts['store'])
        status = MASTER_SESSION.start(zip_bytes, manifest)
        self.send(status)


class FleetMasterStopHandler(BaseHandler):
    """POST /api/v1/fleet/master/stop"""

    def post(self) -> None:
        self.send(MASTER_SESSION.stop())


class FleetMasterStatusHandler(BaseHandler):
    """GET /api/v1/fleet/master/status"""

    def get(self) -> None:
        # Expose code only when caller did not ask for redacted discovery check
        redact = self.get_argument('discover', '0') == '1'
        self.send(MASTER_SESSION.status(include_code=not redact))


class FleetMasterBundleHandler(BaseHandler):
    """GET /api/v1/fleet/master/bundle?code=XXXX"""

    def get(self) -> None:
        code = self.get_argument('code', '').strip()
        bundle = MASTER_SESSION.get_bundle_for_code(code)
        self.set_header('Content-Type', 'application/zip')
        self.set_status(200)
        self.finish(bundle)


class FleetCloneApplyHandler(BaseHandler):
    """POST /api/v1/fleet/clone/apply — pull from Master using 4-digit code & clean-replace."""

    async def post(self) -> None:
        data = self.body(('code',))
        code = str(data['code']).strip()
        if len(code) != 4 or not code.isdigit():
            raise ApiError(400, 'invalid_code', 'Cloning code must be a 4-digit number')

        master_ip = str(data.get('master_ip') or '').strip()
        loop = asyncio.get_running_loop()

        if not master_ip:
            # Discover active Master robot across local subnets
            candidates = _discover_master_candidates()
            sem = asyncio.Semaphore(32)

            async def _probe(ip: str) -> Optional[str]:
                async with sem:
                    st = await loop.run_in_executor(
                        None,
                        _http_get_json,
                        f'http://{ip}:8090/api/v1/fleet/master/status?discover=1',
                        0.55,
                    )
                    if st and st.get('active') is True:
                        return ip
                    return None

            results = await asyncio.gather(*(_probe(ip) for ip in candidates))
            for r in results:
                if r:
                    master_ip = r
                    break

        if not master_ip:
            raise ApiError(
                404,
                'master_not_found',
                'No active Master robot found on network. Ensure the Master robot started cloning or enter Master IP.',
            )

        bundle_url = f'http://{master_ip}:8090/api/v1/fleet/master/bundle?code={code}'
        zip_bytes = await loop.run_in_executor(None, _http_get_bytes, bundle_url, 25.0)
        res = await apply_fleet_bundle_zip(self.opts, self.bridge, self.opts['store'], zip_bytes)
        res['master_ip'] = master_ip
        self.send(res)
