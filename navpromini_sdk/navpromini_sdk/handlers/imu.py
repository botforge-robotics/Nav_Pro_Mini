#!/usr/bin/env python3
"""IMU & Compass calibration endpoints (/api/v1/imu/calibrate)."""

from __future__ import annotations

import asyncio
import json
import os
import threading
import time
from pathlib import Path
from typing import Any, Optional

from navpromini_imu_interfaces.action import CalibrateImu

from .base import ApiError, BaseHandler
from .roscall import ros_future

VALID_MODES = ('gyro', 'accel_level', 'accel_6pos', 'mag', 'full')


class _CalibrationManager:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.active = False
        self.mode = ''
        self.stage = 'idle'
        self.instruction = ''
        self.progress_pct = 0.0
        self.samples_collected = 0
        self.residual_error = 0.0
        self.result: Optional[dict[str, Any]] = None
        self.error: Optional[str] = None
        self.goal_handle = None
        self.updated_at = time.time()

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            saved = _load_saved_calibration()
            step_map = {
                'idle': 0,
                'starting': 1,
                'gyro_bias': 1,
                'accel_level': 2,
                'mag_ellipsoid': 3,
                'complete': 3,
                'failed': 0,
            }
            return {
                'active': self.active,
                'mode': self.mode,
                'step_index': step_map.get(self.stage, 0),
                'total_steps': 3,
                'stage': self.stage,
                'instruction': self.instruction,
                'progress_pct': round(self.progress_pct, 1),
                'samples_collected': self.samples_collected,
                'residual_error': round(self.residual_error, 5),
                'result': self.result,
                'error': self.error,
                'saved_calibration': saved,
                'updated_at': self.updated_at,
            }

    def start(self, mode: str) -> None:
        with self._lock:
            self.active = True
            self.mode = mode
            self.stage = 'starting'
            self.instruction = f'Starting {mode} IMU calibration...'
            self.progress_pct = 0.0
            self.samples_collected = 0
            self.residual_error = 0.0
            self.result = None
            self.error = None
            self.goal_handle = None
            self.updated_at = time.time()

    def set_goal_handle(self, gh) -> None:
        with self._lock:
            self.goal_handle = gh

    def on_feedback(self, fb) -> dict[str, Any]:
        with self._lock:
            self.stage = str(fb.stage)
            self.instruction = str(fb.instruction)
            self.progress_pct = float(fb.progress_pct)
            self.samples_collected = int(fb.samples_collected)
            self.residual_error = float(fb.residual_error)
            self.updated_at = time.time()
            return {
                'mode': self.mode,
                'stage': self.stage,
                'instruction': self.instruction,
                'progress_pct': round(self.progress_pct, 1),
                'samples_collected': self.samples_collected,
            }

    def finish(self, res=None, error: Optional[str] = None) -> dict[str, Any]:
        with self._lock:
            self.active = False
            self.goal_handle = None
            self.updated_at = time.time()
            if error:
                self.stage = 'failed'
                self.error = error
                self.instruction = error
                return {'success': False, 'message': error}
            if res is not None:
                self.error = None if res.success else res.message
                self.stage = 'complete' if res.success else 'failed'
                self.instruction = str(res.message)
                self.progress_pct = 100.0 if res.success else self.progress_pct
                self.result = {
                    'success': bool(res.success),
                    'message': str(res.message),
                    'gyro_bias': [float(x) for x in res.gyro_bias],
                    'accel_bias': [float(x) for x in res.accel_bias],
                    'accel_scale': [float(x) for x in res.accel_scale],
                    'mag_hard_iron': [float(x) for x in res.mag_hard_iron],
                    'mag_soft_iron': [float(x) for x in res.mag_soft_iron],
                    'quality_score': round(float(res.quality_score), 3),
                    'saved_path': str(res.saved_path),
                }
                return dict(self.result)
            return {'success': False, 'message': 'Unknown calibration termination'}

    def get_goal_handle(self):
        with self._lock:
            return self.goal_handle


_CALIB = _CalibrationManager()


def _load_saved_calibration() -> Optional[dict[str, Any]]:
    env_p = os.environ.get('NAVPRO_IMU_CALIB_PATH')
    candidates = [Path(env_p)] if env_p else [
        Path('/etc/navpro/imu_calibration.json'),
        Path('/home/navpromini/.navpromini_imu_calib.json'),
        Path('/root/.navpromini_imu_calib.json'),
        Path(os.path.expanduser('~/.navpromini_imu_calib.json')),
    ]
    for p in candidates:
        if p.is_file():
            try:
                with open(p, 'r', encoding='utf-8') as f:
                    data = json.load(f)
                data['path'] = str(p)
                return data
            except Exception:
                pass
    return None


class ImuCalibrateHandler(BaseHandler):
    """GET / POST /api/v1/imu/calibrate."""

    def get(self) -> None:
        self.send(_CALIB.snapshot())

    async def post(self) -> None:
        # Standardized closed-loop calibration: no options required from caller.
        mode = 'full'
        duration_sec = 35.0
        auto_rotate = True

        if _CALIB.snapshot()['active']:
            raise ApiError(409, 'calibration_in_progress', 'IMU calibration is already running')

        client = self.bridge.act_imu_calibrate
        if not client.server_is_ready():
            for _ in range(15):
                if client.server_is_ready():
                    break
                await asyncio.sleep(0.1)
        if not client.server_is_ready():
            raise ApiError(
                503,
                'imu_calibration_unavailable',
                'IMU calibration action server (/imu/calibrate) is not running',
            )

        goal = CalibrateImu.Goal()
        goal.mode = mode
        goal.duration_sec = duration_sec
        goal.auto_rotate_robot = auto_rotate

        _CALIB.start(mode)
        self.bridge.emit_event('imu.calibration_started', {'mode': mode, 'duration_sec': duration_sec})

        def _on_feedback(fb_msg) -> None:
            payload = _CALIB.on_feedback(fb_msg.feedback)
            self.bridge.emit_event('imu.calibration_progress', payload)

        send_future = client.send_goal_async(goal, feedback_callback=_on_feedback)
        try:
            gh = await ros_future(send_future, timeout=5.0)
        except Exception as exc:
            _CALIB.finish(error=f'Failed to send calibration goal: {exc}')
            raise ApiError(500, 'calibration_send_failed', str(exc))

        if not gh.accepted:
            _CALIB.finish(error='Calibration goal was rejected by imu_fusion_node')
            raise ApiError(400, 'calibration_rejected', 'Calibration goal rejected')

        _CALIB.set_goal_handle(gh)

        def _on_done(res_future) -> None:
            try:
                wrapped = res_future.result()
                summary = _CALIB.finish(res=wrapped.result)
                self.bridge.emit_event('imu.calibration_completed', summary)
            except Exception as exc:
                summary = _CALIB.finish(error=str(exc))
                self.bridge.emit_event('imu.calibration_completed', summary)

        gh.get_result_async().add_done_callback(_on_done)
        self.send(_CALIB.snapshot(), status=202)


class ImuCalibrateCancelHandler(BaseHandler):
    """POST /api/v1/imu/calibrate/cancel."""

    async def post(self) -> None:
        gh = _CALIB.get_goal_handle()
        if gh is None:
            self.send({'canceled': False, 'message': 'No active IMU calibration'})
            return
        try:
            cancel_fut = gh.cancel_goal_async()
            await ros_future(cancel_fut, timeout=3.0)
            _CALIB.finish(error='Calibration canceled by user')
            self.send({'canceled': True, 'message': 'IMU calibration canceled'})
        except Exception as exc:
            raise ApiError(500, 'cancel_failed', f'Failed to cancel calibration: {exc}')
