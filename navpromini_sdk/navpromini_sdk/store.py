#!/usr/bin/env python3
"""Robot-side persistence for SDK-owned data (waypoints, missions, schedules,
current map).

SQLite instead of a single JSON file: the JSON store rewrote its *entire*
file on every single put/delete, however small — fine at a few dozen
waypoints, wasteful as missions/waypoints grow or mission-run history gets
added later. SQLite writes touch only the changed row, and WAL mode means a
read (GET /api/v1/waypoints) never blocks behind a concurrent write.

Each row stores its record as a JSON blob rather than one column per field:
what's actually queried is "waypoints for this map" and "mission by id" —
real primary-key lookups — while the record shape itself (a waypoint's
fields, a mission's nested step list) stays exactly as flexible as it was as
plain JSON, with no schema migration needed the next time a field is added.

Durability: synchronous=FULL, matching the old JSON store's own
fsync-before-replace guarantee — robots lose power without warning, same
reasoning as before, just enforced by SQLite's transaction commit instead of
a manual tempfile dance.

On first run, if the pre-SQLite `<path>.json` file this SDK used to write
exists and this database is otherwise empty, its contents are imported once.
The JSON file is left in place afterward — this is a copy-in, not a cutover,
so it stays recoverable if the import ever needs re-checking.
"""

from __future__ import annotations

import json
import os
import sqlite3
import threading
import time
from pathlib import Path
from typing import Optional

DEFAULT_PATH = Path(os.environ.get(
    'NAVPRO_SDK_DATA', os.path.expanduser('~/.navpromini_sdk.db')))
LOG_RETENTION_DAYS = 15.0

_SCHEMA = """
CREATE TABLE IF NOT EXISTS kv (
    key   TEXT PRIMARY KEY,
    value TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS waypoints (
    map   TEXT NOT NULL,
    name  TEXT NOT NULL,
    data  TEXT NOT NULL,
    PRIMARY KEY (map, name)
);
CREATE TABLE IF NOT EXISTS missions (
    id    TEXT PRIMARY KEY,
    data  TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS schedules (
    id    TEXT PRIMARY KEY,
    data  TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS zones (
    map   TEXT NOT NULL,
    id    TEXT NOT NULL,
    data  TEXT NOT NULL,
    PRIMARY KEY (map, id)
);
CREATE TABLE IF NOT EXISTS road_networks (
    map   TEXT PRIMARY KEY,
    data  TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS error_logs (
    id          INTEGER PRIMARY KEY AUTOINCREMENT,
    ts          REAL NOT NULL,
    severity    TEXT NOT NULL,
    event       TEXT NOT NULL,
    title       TEXT NOT NULL,
    description TEXT NOT NULL,
    backend_log TEXT NOT NULL,
    data        TEXT NOT NULL
);
CREATE INDEX IF NOT EXISTS idx_error_logs_ts ON error_logs(ts DESC);
"""


class Store:
    def __init__(self, path: Path = DEFAULT_PATH) -> None:
        self.path = Path(path)
        self._lock = threading.RLock()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        # navpromini_sdk runs its own dedicated event loop thread + ROS
        # executor threads (see server.py); check_same_thread=False plus
        # self._lock below covers a Store call ever landing on a thread other
        # than the one that opened the connection, same defensive stance the
        # old JSON Store took with its own threading.Lock.
        self._conn = sqlite3.connect(str(self.path), check_same_thread=False)
        self._conn.execute('PRAGMA journal_mode=WAL')
        self._conn.execute('PRAGMA synchronous=FULL')
        self._conn.executescript(_SCHEMA)
        self._conn.commit()
        self._last_prune_ts = 0.0
        self._migrate_from_json()
        self.clear_error_logs(older_than_days=LOG_RETENTION_DAYS)

    def _migrate_from_json(self) -> None:
        """One-time import of the pre-SQLite JSON store, if present and this
        database is otherwise empty. Never overwrites existing rows, never
        touches the JSON file itself."""
        legacy = self.path.with_suffix('.json')
        if not legacy.is_file():
            return
        counts = (
            self._conn.execute('SELECT COUNT(*) FROM kv').fetchone()[0]
            + self._conn.execute('SELECT COUNT(*) FROM waypoints').fetchone()[0]
            + self._conn.execute('SELECT COUNT(*) FROM missions').fetchone()[0]
        )
        if counts > 0:
            return
        try:
            with legacy.open() as f:
                data = json.load(f)
        except (OSError, ValueError):
            return
        if not isinstance(data, dict):
            return

        with self._lock, self._conn:
            current_map = data.get('current_map')
            if current_map:
                self._conn.execute(
                    'INSERT OR REPLACE INTO kv (key, value) VALUES (?, ?)',
                    ('current_map', str(current_map)))
            for map_name, wps in (data.get('waypoints') or {}).items():
                for wp_name, wp in (wps or {}).items():
                    self._conn.execute(
                        'INSERT OR REPLACE INTO waypoints (map, name, data) VALUES (?, ?, ?)',
                        (map_name, wp_name, json.dumps(wp)))
            for mission_id, mission in (data.get('missions') or {}).items():
                self._conn.execute(
                    'INSERT OR REPLACE INTO missions (id, data) VALUES (?, ?)',
                    (mission_id, json.dumps(mission)))

    # -- current map -----------------------------------------------------------

    def current_map(self) -> str:
        with self._lock:
            row = self._conn.execute(
                'SELECT value FROM kv WHERE key = ?', ('current_map',)).fetchone()
        return row[0] if row else 'default'

    def set_current_map(self, name: str) -> None:
        with self._lock, self._conn:
            self._conn.execute(
                'INSERT OR REPLACE INTO kv (key, value) VALUES (?, ?)',
                ('current_map', name))

    # -- kv store -------------------------------------------------------------

    def get_kv(self, key: str, default: Optional[str] = None) -> Optional[str]:
        with self._lock:
            row = self._conn.execute(
                'SELECT value FROM kv WHERE key = ?', (key,)).fetchone()
        return row[0] if row else default

    def set_kv(self, key: str, value: str) -> None:
        with self._lock, self._conn:
            self._conn.execute(
                'INSERT OR REPLACE INTO kv (key, value) VALUES (?, ?)',
                (key, str(value)))

    # -- waypoints ---------------------------------------------------------

    def list_waypoints(self, map_name: Optional[str] = None) -> list[dict]:
        m = map_name or self.current_map()
        with self._lock:
            rows = self._conn.execute(
                'SELECT data FROM waypoints WHERE map = ? ORDER BY name', (m,)).fetchall()
        return [json.loads(r[0]) for r in rows]

    def get_waypoint(self, name: str, map_name: Optional[str] = None) -> Optional[dict]:
        m = map_name or self.current_map()
        name_clean = str(name).strip()
        with self._lock:
            # 1. Exact match
            row = self._conn.execute(
                'SELECT data FROM waypoints WHERE map = ? AND name = ?', (m, name_clean)).fetchone()
            # 2. Case-insensitive match
            if not row:
                row = self._conn.execute(
                    'SELECT data FROM waypoints WHERE map = ? AND LOWER(name) = LOWER(?)', (m, name_clean)).fetchone()
            # 3. Fuzzy substring match (e.g. "office" matching "Office Room")
            if not row and len(name_clean) >= 3:
                row = self._conn.execute(
                    'SELECT data FROM waypoints WHERE map = ? AND LOWER(name) LIKE LOWER(?)', (m, f"%{name_clean}%")).fetchone()
        return json.loads(row[0]) if row else None

    def put_waypoint(self, wp: dict, map_name: Optional[str] = None) -> dict:
        m = map_name or self.current_map()
        with self._lock, self._conn:
            self._conn.execute(
                'INSERT OR REPLACE INTO waypoints (map, name, data) VALUES (?, ?, ?)',
                (m, wp['name'], json.dumps(wp)))
        return wp

    def delete_waypoint(self, name: str, map_name: Optional[str] = None) -> bool:
        m = map_name or self.current_map()
        with self._lock, self._conn:
            cur = self._conn.execute(
                'DELETE FROM waypoints WHERE map = ? AND name = ?', (m, name))
        return cur.rowcount > 0

    # -- zones -------------------------------------------------------------

    def list_zones(self, map_name: Optional[str] = None) -> list[dict]:
        m = map_name or self.current_map()
        with self._lock:
            rows = self._conn.execute(
                'SELECT data FROM zones WHERE map = ? ORDER BY id', (m,)).fetchall()
        return [json.loads(r[0]) for r in rows]

    def get_zone(self, zone_id: str, map_name: Optional[str] = None) -> Optional[dict]:
        m = map_name or self.current_map()
        with self._lock:
            row = self._conn.execute(
                'SELECT data FROM zones WHERE map = ? AND id = ?', (m, zone_id)).fetchone()
        return json.loads(row[0]) if row else None

    def put_zone(self, zone: dict, map_name: Optional[str] = None) -> dict:
        m = map_name or self.current_map()
        zone_id = str(zone.get('id') or '').strip()
        if not zone_id:
            raise ValueError("Zone 'id' is required")
        with self._lock, self._conn:
            self._conn.execute(
                'INSERT OR REPLACE INTO zones (map, id, data) VALUES (?, ?, ?)',
                (m, zone_id, json.dumps(zone)))
        return zone

    def delete_zone(self, zone_id: str, map_name: Optional[str] = None) -> bool:
        m = map_name or self.current_map()
        with self._lock, self._conn:
            cur = self._conn.execute(
                'DELETE FROM zones WHERE map = ? AND id = ?', (m, zone_id))
        return cur.rowcount > 0

    # -- road networks -----------------------------------------------------

    def get_road_network(self, map_name: Optional[str] = None) -> Optional[dict]:
        m = map_name or self.current_map()
        with self._lock:
            row = self._conn.execute(
                'SELECT data FROM road_networks WHERE map = ?', (m,)).fetchone()
        return json.loads(row[0]) if row else None

    def put_road_network(self, data: dict, map_name: Optional[str] = None) -> dict:
        m = map_name or self.current_map()
        with self._lock, self._conn:
            self._conn.execute(
                'INSERT OR REPLACE INTO road_networks (map, data) VALUES (?, ?)',
                (m, json.dumps(data)))
        return data

    def delete_road_network(self, map_name: Optional[str] = None) -> bool:
        m = map_name or self.current_map()
        with self._lock, self._conn:
            cur = self._conn.execute(
                'DELETE FROM road_networks WHERE map = ?', (m,))
        return cur.rowcount > 0


    # -- missions ------------------------------------------------------------

    def list_missions(self, map_name: Optional[str] = None) -> list[dict]:
        with self._lock:
            rows = self._conn.execute('SELECT data FROM missions ORDER BY id').fetchall()
        missions = [json.loads(r[0]) for r in rows]
        if map_name:
            return [m for m in missions if m.get('map') == map_name]
        return missions

    def get_mission(self, mission_id: str) -> Optional[dict]:
        with self._lock:
            row = self._conn.execute(
                'SELECT data FROM missions WHERE id = ?', (mission_id,)).fetchone()
        return json.loads(row[0]) if row else None

    def put_mission(self, mission: dict) -> dict:
        with self._lock, self._conn:
            self._conn.execute(
                'INSERT OR REPLACE INTO missions (id, data) VALUES (?, ?)',
                (mission['id'], json.dumps(mission)))
        return mission

    def delete_mission(self, mission_id: str) -> bool:
        with self._lock, self._conn:
            cur = self._conn.execute('DELETE FROM missions WHERE id = ?', (mission_id,))
        return cur.rowcount > 0

    # -- schedules -------------------------------------------------------------

    def list_schedules(self, map_name: Optional[str] = None) -> list[dict]:
        with self._lock:
            rows = self._conn.execute('SELECT data FROM schedules ORDER BY id').fetchall()
        schedules = [json.loads(r[0]) for r in rows]
        if map_name:
            filtered = []
            for s in schedules:
                mission = self.get_mission(s.get('mission_id', ''))
                if mission and mission.get('map') == map_name:
                    filtered.append(s)
            return filtered
        return schedules

    def get_schedule(self, schedule_id: str) -> Optional[dict]:
        with self._lock:
            row = self._conn.execute(
                'SELECT data FROM schedules WHERE id = ?', (schedule_id,)).fetchone()
        return json.loads(row[0]) if row else None

    def put_schedule(self, schedule: dict) -> dict:
        with self._lock, self._conn:
            self._conn.execute(
                'INSERT OR REPLACE INTO schedules (id, data) VALUES (?, ?)',
                (schedule['id'], json.dumps(schedule)))
        return schedule

    def delete_schedule(self, schedule_id: str) -> bool:
        with self._lock, self._conn:
            cur = self._conn.execute('DELETE FROM schedules WHERE id = ?', (schedule_id,))
        return cur.rowcount > 0

    def wipe_all(self) -> None:
        """Clear all stored tables (kv, waypoints, missions, schedules, zones, road_networks, error_logs)."""
        with self._lock, self._conn:
            self._conn.execute('DELETE FROM kv')
            self._conn.execute('DELETE FROM waypoints')
            self._conn.execute('DELETE FROM missions')
            self._conn.execute('DELETE FROM schedules')
            self._conn.execute('DELETE FROM zones')
            self._conn.execute('DELETE FROM road_networks')
            self._conn.execute('DELETE FROM error_logs')

    # -- persistent error & fault logs (15-day retention) --------------------

    def _auto_prune_locked(self, now_ts: float) -> None:
        cutoff = now_ts - LOG_RETENTION_DAYS * 86400.0
        self._conn.execute('DELETE FROM error_logs WHERE ts < ?', (cutoff,))
        self._last_prune_ts = now_ts

    def add_error_log(
        self,
        *,
        ts: float,
        severity: str,
        event: str,
        title: str,
        description: str,
        backend_log: str,
        data: Optional[dict] = None,
    ) -> int:
        with self._lock, self._conn:
            if ts - self._last_prune_ts > 300.0:
                self._auto_prune_locked(ts)
            cur = self._conn.execute(
                'INSERT INTO error_logs (ts, severity, event, title, description, backend_log, data) '
                'VALUES (?, ?, ?, ?, ?, ?, ?)',
                (
                    float(ts),
                    str(severity),
                    str(event),
                    str(title),
                    str(description),
                    str(backend_log),
                    json.dumps(data or {}),
                ),
            )
            return int(cur.lastrowid or 0)

    def count_error_logs(
        self,
        *,
        days: float = LOG_RETENTION_DAYS,
        severity: Optional[str] = None,
    ) -> int:
        now_ts = time.time()
        with self._lock, self._conn:
            self._auto_prune_locked(now_ts)
            cutoff = now_ts - min(max(days, 0.01), LOG_RETENTION_DAYS) * 86400.0
            sql = 'SELECT COUNT(*) FROM error_logs WHERE ts >= ?'
            params: list = [cutoff]
            if severity and severity.lower() != 'all':
                sql += ' AND LOWER(severity) = ?'
                params.append(severity.lower())
            row = self._conn.execute(sql, params).fetchone()
            return int(row[0]) if row else 0

    def list_error_logs(
        self,
        *,
        days: float = LOG_RETENTION_DAYS,
        severity: Optional[str] = None,
        limit: int = 500,
        offset: int = 0,
    ) -> list[dict]:
        now_ts = time.time()
        with self._lock, self._conn:
            self._auto_prune_locked(now_ts)
            cutoff = now_ts - min(max(days, 0.01), LOG_RETENTION_DAYS) * 86400.0
            sql = (
                'SELECT id, ts, severity, event, title, description, backend_log, data '
                'FROM error_logs WHERE ts >= ?'
            )
            params: list = [cutoff]
            if severity and severity.lower() != 'all':
                sql += ' AND LOWER(severity) = ?'
                params.append(severity.lower())
            sql += ' ORDER BY ts DESC, id DESC LIMIT ? OFFSET ?'
            params.append(max(1, min(int(limit), 2000)))
            params.append(max(0, int(offset)))
            rows = self._conn.execute(sql, params).fetchall()

        out: list[dict] = []
        for r in rows:
            try:
                parsed = json.loads(r[7])
            except Exception:
                parsed = {}
            out.append({
                'id': r[0],
                'ts': r[1],
                'severity': r[2],
                'event': r[3],
                'title': r[4],
                'description': r[5],
                'backend_log': r[6],
                'data': parsed,
            })
        return out

    def clear_error_logs(self, older_than_days: Optional[float] = None) -> int:
        with self._lock, self._conn:
            if older_than_days is None:
                cur = self._conn.execute('DELETE FROM error_logs')
            else:
                cutoff = time.time() - max(float(older_than_days), 0.0) * 86400.0
                cur = self._conn.execute('DELETE FROM error_logs WHERE ts < ?', (cutoff,))
            return int(cur.rowcount or 0)

    # -- fleet cloning export / atomic clean-replace import ------------------

    def export_fleet_data(self) -> dict:
        """Export shared fleet configuration (maps/waypoints/zones/lanes/missions/schedules).
        Excludes robot-unique logs and hardware identity.
        """
        with self._lock:
            wp_rows = self._conn.execute('SELECT map, name, data FROM waypoints').fetchall()
            zn_rows = self._conn.execute('SELECT map, id, data FROM zones').fetchall()
            rn_rows = self._conn.execute('SELECT map, data FROM road_networks').fetchall()
            ms_rows = self._conn.execute('SELECT id, data FROM missions').fetchall()
            sc_rows = self._conn.execute('SELECT id, data FROM schedules').fetchall()
            cur_map = self.current_map()
            ms = self.get_kv('motion_settings')
            md = self.get_kv('motion_defaults')
        return {
            'current_map': cur_map,
            'motion_settings': ms,
            'motion_defaults': md,
            'waypoints': [{'map': r[0], 'name': r[1], 'data': json.loads(r[2])} for r in wp_rows],
            'zones': [{'map': r[0], 'id': r[1], 'data': json.loads(r[2])} for r in zn_rows],
            'road_networks': [{'map': r[0], 'data': json.loads(r[1])} for r in rn_rows],
            'missions': [{'id': r[0], 'data': json.loads(r[1])} for r in ms_rows],
            'schedules': [{'id': r[0], 'data': json.loads(r[1])} for r in sc_rows],
        }

    def replace_fleet_data(self, payload: dict) -> dict:
        """Atomically wipe old shared fleet tables and import new fleet data."""
        wps = payload.get('waypoints', [])
        zones = payload.get('zones', [])
        roads = payload.get('road_networks', [])
        missions = payload.get('missions', [])
        schedules = payload.get('schedules', [])
        cur_map = str(payload.get('current_map') or 'default')

        with self._lock, self._conn:
            self._conn.execute('DELETE FROM waypoints')
            self._conn.execute('DELETE FROM zones')
            self._conn.execute('DELETE FROM road_networks')
            self._conn.execute('DELETE FROM missions')
            self._conn.execute('DELETE FROM schedules')

            for w in wps:
                self._conn.execute(
                    'INSERT OR REPLACE INTO waypoints (map, name, data) VALUES (?, ?, ?)',
                    (w['map'], w['name'], json.dumps(w['data'])),
                )
            for z in zones:
                self._conn.execute(
                    'INSERT OR REPLACE INTO zones (map, id, data) VALUES (?, ?, ?)',
                    (z['map'], z['id'], json.dumps(z['data'])),
                )
            for r in roads:
                self._conn.execute(
                    'INSERT OR REPLACE INTO road_networks (map, data) VALUES (?, ?)',
                    (r['map'], json.dumps(r['data'])),
                )
            for m in missions:
                self._conn.execute(
                    'INSERT OR REPLACE INTO missions (id, data) VALUES (?, ?)',
                    (m['id'], json.dumps(m['data'])),
                )
            for s in schedules:
                self._conn.execute(
                    'INSERT OR REPLACE INTO schedules (id, data) VALUES (?, ?)',
                    (s['id'], json.dumps(s['data'])),
                )
            self._conn.execute(
                'INSERT OR REPLACE INTO kv (key, value) VALUES (?, ?)',
                ('current_map', cur_map),
            )
            if payload.get('motion_settings') is not None:
                self._conn.execute(
                    'INSERT OR REPLACE INTO kv (key, value) VALUES (?, ?)',
                    ('motion_settings', str(payload['motion_settings'])),
                )
            if payload.get('motion_defaults') is not None:
                self._conn.execute(
                    'INSERT OR REPLACE INTO kv (key, value) VALUES (?, ?)',
                    ('motion_defaults', str(payload['motion_defaults'])),
                )
        return {
            'waypoints': len(wps),
            'zones': len(zones),
            'road_networks': len(roads),
            'missions': len(missions),
            'schedules': len(schedules),
            'current_map': cur_map,
        }

