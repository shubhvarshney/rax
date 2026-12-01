"""Read-only Wuji Hand 2 telemetry for the operator dashboard.

It opens no connection to the hand (one SDK client at a time is the safe assumption): it
reads the newest session's recording, `<session>/stream/robot/<minute>.jsonl`, which the
robot service writes at `robot_log_hz`. So it shows the hand only while a session runs.
"""
from __future__ import annotations

import json
import time

from services import arming
from services.storage_root import artifact_root
from services.stream import minute_name

FINGERS = ('thumb', 'index', 'middle', 'ring', 'pinky')
FRESH_S = 2.0


class Telemetry:
    def __init__(self, root=None):
        self.root = root

    def _session(self):
        sessions = (self.root or artifact_root())/'sessions'
        candidates = [p.parent.parent for p in sessions.glob('*/stream/robot')]
        return max(candidates, key=lambda p: p.stat().st_mtime, default=None)

    def snapshot(self):
        session = self._session()
        if session is None:
            return {'kind': 'wuji', 'ok': False, 'error': 'no session has recorded the hand yet'}
        now = time.time()
        record = None
        for minute in (minute_name(now), minute_name(now - 60)):
            path = session/'stream'/'robot'/f'{minute}.jsonl'
            if path.is_file():
                lines = path.read_text().splitlines()
                for line in reversed(lines):
                    try:
                        record = json.loads(line)
                    except ValueError:
                        continue
                    break
            if record is not None:
                break
        value = {'kind': 'wuji', 'session': session.name, 'motion': arming.read(session)}
        if record is None:
            return {**value, 'ok': False, 'error': 'no recent hand state in the session recording'}
        age = now - record['t_ms'] / 1000
        value['age_s'] = round(age, 2)
        if 'error' in record:
            return {**value, 'ok': False, 'error': record['error']}

        def by_finger(values):
            return None if values is None else {f: values[4 * i:4 * i + 4] for i, f in enumerate(FINGERS)}
        value.update(joints=by_finger(record.get('joints')), effort_a=by_finger(record.get('effort_a')),
                     setpoint=by_finger(record.get('setpoint')), enabled=record.get('setpoint') is not None,
                     ok=age <= FRESH_S)
        if age > FRESH_S:
            value['error'] = f'the newest hand state is {age:.0f} s old (is the session running?)'
        return value