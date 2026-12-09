#!/usr/bin/env python3
"""Human-readable error descriptions & backend diagnostic logs for 15-day persistence."""

from __future__ import annotations

import datetime
import json
import subprocess
import time
from typing import Any, Optional

_PERSISTED_EVENTS_ALWAYS = {
    'localization.lost',
    'localization.recovered',
    'navigation.failed',
    'dock.failed',
    'undock.failed',
    'mission.failed',
    'mission.paused',
    'battery.low',
    'battery.critical',
    'sensor.timeout',
    'sensor.recovered',
    'mapping.failed',
    'mode.failed',
    'safety.estop',
}


def classify_event(name: str, data: Optional[dict] = None) -> str:
    d = data or {}
    if (
        name.endswith('.failed')
        or name.endswith('.error')
        or name in ('localization.lost', 'battery.critical', 'sensor.timeout', 'safety.estop')
    ):
        return 'critical'
    if (
        name.endswith('.low')
        or name.endswith('.lost')
        or 'slip' in name
        or (name == 'mission.paused' and d.get('reason') == 'low_battery')
        or name == 'localization.degraded'
    ):
        return 'warning'
    return 'info'


def _should_persist(name: str, severity: str, data: Optional[dict]) -> bool:
    if severity in ('critical', 'warning'):
        return True
    if name in _PERSISTED_EVENTS_ALWAYS:
        return True
    if name == 'imu.calibration_completed' and isinstance(data, dict) and data.get('error'):
        return True
    return False


def _tail_robot_journal(lines: int = 10) -> str:
    try:
        proc = subprocess.run(
            ['journalctl', '-u', 'navpro-robot.service', '-n', str(lines), '--no-pager', '-o', 'short-iso'],
            capture_output=True,
            text=True,
            timeout=0.5,
            check=False,
        )
        out = (proc.stdout or '').strip()
        return out if out else '(no recent robot service logs)'
    except Exception as exc:
        return f'(journal unavailable: {exc})'


def format_event_entry(name: str, data: Optional[dict], bridge: Any = None) -> dict:
    d = dict(data or {})
    sev = classify_event(name, d)
    if name == 'imu.calibration_completed' and d.get('error'):
        sev = 'critical'

    title = name
    desc = str(d.get('message') or '')

    if name == 'localization.lost':
        title = 'Robot Position Lost (Dislocation)'
        desc = (
            str(d.get('message') or '')
            or 'The robot lost its position on the map (high localization uncertainty or missing scan match). '
               'Stop nearby movement and relocalize on the map or at the charging dock.'
        )
    elif name == 'localization.degraded':
        title = 'Localization Accuracy Degraded'
        desc = (
            'Position uncertainty is higher than normal — wheel slip or sparse LiDAR features detected.'
        )
    elif name == 'navigation.failed':
        target = d.get('waypoint') or (f"({d['x']:.2f}, {d['y']:.2f})" if 'x' in d and 'y' in d else 'target')
        title = f'Navigation Failed ({target})'
        desc = (
            f"The robot could not reach {target}: {d.get('reason') or d.get('message') or 'path blocked or controller aborted'}. "
            'Check for obstacles in the aisle or re-verify robot localization.'
        )
    elif name == 'dock.failed':
        title = 'Auto-Docking Failed'
        desc = (
            f"Docking did not complete: {d.get('reason') or d.get('message') or 'dock marker or charger contact not confirmed'}. "
            'Ensure the charging dock is powered on, visible, and unobstructed.'
        )
    elif name == 'undock.failed':
        title = 'Undocking Failed'
        desc = (
            f"Could not roll off the charging dock cleanly: {d.get('reason') or d.get('message') or 'exit path blocked'}."
        )
    elif name == 'mission.failed':
        title = 'Autonomous Mission Failed'
        desc = (
            f"Mission stopped unexpectedly: {d.get('reason') or d.get('message') or 'navigation or task error'}."
        )
    elif name == 'mission.paused':
        reason = d.get('reason', '')
        if reason == 'low_battery':
            title = 'Mission Paused — Low Battery'
            desc = 'Battery dropped below safe threshold; robot paused the mission to return and recharge.'
        else:
            title = 'Mission Paused'
            desc = f'Mission was paused ({reason or "operator or safety hold"}).'
    elif name in ('battery.low', 'battery.critical'):
        pct = d.get('percentage')
        pct_s = f'{pct:.0f}%' if isinstance(pct, (int, float)) else 'low'
        title = f'Battery {"Critical" if name.endswith("critical") else "Low"} ({pct_s})'
        desc = (
            f'Battery level reached {pct_s}. Send the robot to the charging dock immediately '
            'to avoid unexpected power loss.'
        )
    elif name == 'sensor.timeout':
        sensor = d.get('sensor', 'sensor')
        title = f'Sensor Timeout ({sensor})'
        desc = (
            f'No fresh telemetry received from {sensor} for {d.get("age_sec", ">5")}s. '
            'Check USB/UART cables and hardware power.'
        )
    elif name == 'safety.estop':
        title = 'Emergency Stop Engaged'
        desc = 'Hardware or software E-stop was triggered; motors are locked until released.'
    elif name.endswith('.failed'):
        title = f'{name.split(".")[0].capitalize()} Failed'
        desc = str(d.get('message') or d.get('reason') or 'Operation failed on robot backend.')
    else:
        title = name.replace('.', ' · ').replace('_', ' ').title()
        if not desc:
            desc = f'Event "{name}" reported by robot backend.'

    lines = [
        f'time_utc: {datetime.datetime.now(datetime.timezone.utc).isoformat()}',
        f'event: {name} | severity: {sev.upper()}',
    ]
    if d:
        lines.append(f'payload: {json.dumps(d, default=str)}')
    if bridge is not None:
        try:
            pose = bridge.get('pose_map')
            batt = bridge.get('battery')
            vel = bridge.get('velocity')
            dock = bridge.get('dock_status')
            if pose:
                lines.append(
                    f"pose_map: x={pose.get('x')}, y={pose.get('y')}, theta={pose.get('theta')}, "
                    f"cov=({pose.get('cov_x')}, {pose.get('cov_y')}, {pose.get('cov_yaw')})"
                )
            if vel:
                lines.append(f"velocity: v={vel.get('linear')} m/s, w={vel.get('angular')} rad/s")
            if batt:
                lines.append(
                    f"battery: {batt.get('percentage')}% ({batt.get('status')}), "
                    f"{batt.get('voltage')}V, {batt.get('current')}A"
                )
            if dock is not None:
                lines.append(f'dock_status: {dock}')
        except Exception:
            pass

    if sev == 'critical':
        lines.append('--- navpro-robot.service recent logs ---')
        lines.append(_tail_robot_journal(10))

    return {
        'ts': float(d.get('timestamp') or time.time()),
        'severity': sev,
        'event': name,
        'title': title,
        'description': desc,
        'backend_log': '\n'.join(lines),
        'data': d,
    }


def record_event_log(store: Any, bridge: Any, name: str, data: Optional[dict]) -> None:
    if store is None:
        return
    sev = classify_event(name, data)
    if not _should_persist(name, sev, data):
        return
    entry = format_event_entry(name, data, bridge=bridge)
    try:
        store.add_error_log(
            ts=entry['ts'],
            severity=entry['severity'],
            event=entry['event'],
            title=entry['title'],
            description=entry['description'],
            backend_log=entry['backend_log'],
            data=entry['data'],
        )
    except Exception:
        pass
