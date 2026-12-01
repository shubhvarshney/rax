"""A simulated Wuji Hand 2 and camera with the same surface as SdkHand and V4l2Camera.

For unit tests and for hardware-free dry runs of a whole session (backend option
`simulate: true`). Joints follow their setpoint like a soft position controller: the
measured angle moves towards the setpoint at a capped speed, and the effort (A) grows
with the remaining error up to the effort limit. An obstacle at a joint angle stops that
joint there, so a finger closing on it lags its setpoint and its effort rises, the way a
finger closing on an object does.
"""
from __future__ import annotations

import threading
import time

import numpy as np

from .hand import N_JOINTS, Snapshot


class SimHand:
    def __init__(self, *, q0=None, tracking_radps=2.0, stiffness_a_per_rad=4.0, effort_limit_a=0.5,
                 obstacles=None, clock=time.time):
        self.q = np.zeros(N_JOINTS) if q0 is None else np.asarray(q0, dtype=np.float64).copy()
        self.tracking, self.stiffness = float(tracking_radps), float(stiffness_a_per_rad)
        self.effort_limit = float(effort_limit_a)
        self.obstacles = dict(obstacles or {})   # joint index -> angle it cannot pass while closing
        self.clock = clock
        self.t = clock()
        self.lock = threading.Lock()
        self.enabled = False
        self._setpoint = None
        self.errors = {}
        self.commands = 0
        self.disabled_calls = 0
        self.stopped = False

    def _advance(self):
        now = self.clock()
        dt = max(0.0, now - self.t)
        self.t = now
        if not self.enabled or self._setpoint is None or dt == 0:
            return
        step = self.tracking * dt
        target = self._setpoint.copy()
        for k, stop in self.obstacles.items():
            if self.q[k] <= stop <= target[k]:
                target[k] = stop
        self.q += np.clip(target - self.q, -step, step)

    def state(self):
        with self.lock:
            self._advance()
            if self.enabled and self._setpoint is not None:
                effort = np.clip(self.stiffness * (self._setpoint - self.q), -self.effort_limit, self.effort_limit)
            else:
                effort = np.zeros(N_JOINTS)
            enabled = np.full(N_JOINTS, self.enabled)
            return Snapshot(self.t, self.q.copy(), np.zeros(N_JOINTS), effort, dict(self.errors), enabled, self.t)

    def online_joints(self):
        return N_JOINTS

    def enable(self, effort_limit_a, kp, kd, timeout_s=5.0):
        with self.lock:
            if self.enabled:
                return []
            self._advance()
            self.effort_limit = float(effort_limit_a)
            self.enabled = True
            self._setpoint = self.q.copy()
        return ['enable', f'effort_limit {effort_limit_a:g} A', f'mit_params kp {kp:g} kd {kd:g}',
                'holding the measured position']

    def command(self, q):
        q = np.asarray(q, dtype=np.float64)
        if q.shape != (N_JOINTS,) or not np.all(np.isfinite(q)):
            raise ValueError('a setpoint is 20 finite joint angles')
        with self.lock:
            if not self.enabled:
                raise RuntimeError('the hand is not enabled')
            self._advance()
            self._setpoint = q.copy()
            self.commands += 1

    def setpoint(self):
        with self.lock:
            return None if self._setpoint is None else self._setpoint.copy()

    def disable(self):
        with self.lock:
            self._advance()
            if self.enabled:
                self.disabled_calls += 1
            self.enabled = False
            self._setpoint = None

    def emergency_stop(self):
        self.stopped = True
        self.disable()
        return 'emergency_stop'

    def close(self):
        self.disable()


class SimCamera:
    """A camera that renders the simulated finger angles as bars, with a capture time."""

    def __init__(self, hand=None, width=640, height=480, clock=time.time):
        self.hand, self.width, self.height, self.clock = hand, width, height, clock
        self.error = None
        self.frozen = False

    def read(self):
        rgb = np.full((self.height, self.width, 3), 40, dtype=np.uint8)
        if self.hand is not None:
            q = self.hand.state().q
            for k in range(N_JOINTS):
                h = int(np.clip((q[k] + 1.5) / 3.0, 0, 1) * (self.height - 20))
                x = 10 + k * (self.width - 20) // N_JOINTS
                rgb[self.height - 10 - h:self.height - 10, x:x + 20] = (200, 160 + 4 * k, 60)
        t = self.clock() - (10.0 if self.frozen else 0.0)
        return t, rgb, None

    def close(self):
        pass