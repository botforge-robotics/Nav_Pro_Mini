#!/usr/bin/env python3
"""15-day persistent error & fault log endpoints (/api/v1/logs)."""

from __future__ import annotations

from ..error_logs import format_event_entry
from ..store import LOG_RETENTION_DAYS
from .base import ApiError, BaseHandler


class LogsHandler(BaseHandler):
    """GET / DELETE /api/v1/logs"""

    def get(self) -> None:
        store = self.opts['store']
        try:
            days = float(self.get_argument('days', str(LOG_RETENTION_DAYS)))
            limit = max(1, min(int(self.get_argument('limit', '500')), 2000))
            page_arg = self.get_argument('page', None)
            offset_arg = self.get_argument('offset', None)
            if page_arg is not None:
                page = max(1, int(page_arg))
                offset = (page - 1) * limit
            elif offset_arg is not None:
                offset = max(0, int(offset_arg))
                page = (offset // limit) + 1
            else:
                offset = 0
                page = 1
        except ValueError:
            raise ApiError(400, 'invalid_query', 'days, limit, page, and offset must be numeric')
        severity = self.get_argument('severity', 'all')
        total = store.count_error_logs(days=days, severity=severity)
        logs = store.list_error_logs(days=days, severity=severity, limit=limit, offset=offset)
        total_pages = max(1, (total + limit - 1) // limit)
        self.send({
            'logs': logs,
            'count': len(logs),
            'total': total,
            'limit': limit,
            'offset': offset,
            'page': page,
            'total_pages': total_pages,
            'has_more': (offset + len(logs)) < total,
            'retention_days': int(LOG_RETENTION_DAYS),
        })

    def post(self) -> None:
        """Allow explicit client/internal logging of critical faults if needed."""
        data = self.body(('event',))
        entry = format_event_entry(str(data['event']), data.get('data') or data, bridge=self.bridge)
        log_id = self.opts['store'].add_error_log(
            ts=entry['ts'],
            severity=str(data.get('severity') or entry['severity']),
            event=entry['event'],
            title=str(data.get('title') or entry['title']),
            description=str(data.get('description') or entry['description']),
            backend_log=str(data.get('backend_log') or entry['backend_log']),
            data=entry['data'],
        )
        self.send({'logged': True, 'id': log_id, 'entry': entry}, status=201)

    def delete(self) -> None:
        older = self.get_argument('older_than_days', None)
        days = float(older) if older is not None else None
        deleted = self.opts['store'].clear_error_logs(older_than_days=days)
        self.send({'cleaned': True, 'deleted': deleted})


class LogsCleanHandler(BaseHandler):
    """POST /api/v1/logs/clean — clean all logs or logs older than N days."""

    def post(self) -> None:
        body = self.body()
        older = body.get('older_than_days') if isinstance(body, dict) else None
        days = float(older) if older is not None else None
        deleted = self.opts['store'].clear_error_logs(older_than_days=days)
        self.send({'cleaned': True, 'deleted': deleted})
