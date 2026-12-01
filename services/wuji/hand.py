"""The Wuji Hand 2 through wuji_sdk: the only module in this repository that commands the hand.

The calls are the vendor's (Wuji Hand 2 Quick Start / Control Guide): connect, subscribe to
`joint_states` and `joint_diagnostics`, `enable()`, `effort_limit().set`, `mit_params().set`,
then joint position targets on the `joint_command` publisher. The SDK is used as shipped;
nothing here patches it or writes a persistent parameter (effort limit and gains last for
the session only and the hand restores its defaults on restart).

Connecting moves nothing: it opens the connection and starts reading state. `enable()`
brings the joints up and immediately commands the measured position, so the fingers hold
where they are. From then on a command thread re-sends the current setpoint at
`command_hz`; the backend changes that setpoint, never the stream.

Joint order (vendor): thumb 0-3, index 4-7, middle 8-11, ring 12-15, pinky 16-19. The SDK
numbers joints by node id; index = 4 * bus + node with (bus, node) = divmod(nid - 1, 5).
Effort is motor current in amperes.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import threading
import time

import numpy as np

N_JOINTS = 20
ENABLED_STATE = 2   # status_word.ext_state of an enabled joint


@dataclass
class Snapshot:
    t: float                                  # time.time() of the newest joint_states frame
    q: np.ndarray                             # rad
    dq: np.ndarray                            # rad/s
    effort: np.ndarray                        # A (motor current)
    errors: dict = field(default_factory=dict)  # joint index -> vendor error description
    enabled: np.ndarray | None = None         # per joint: ext_state == enabled
    diag_t: float | None = None               # time of the newest joint_diagnostics frame


def joint_index(nid):
    bus, node = divmod(int(nid) - 1, 5)
    return bus * 4 + node if bus < 5 and node < 4 else None


class SdkHand:
    def __init__(self, serial=None, device_name='wuji_hand_2', command_hz=200.0):
        from wuji_sdk import JointCommand, SdkManager, WujiHand2
        self._JointCommand, self._describe = JointCommand, WujiHand2.describe_error
        self.manager = SdkManager.instance()
        self.hand = (self.manager.connect(sn=str(serial), device_name=device_name) if serial
                     else self.manager.auto_connect(device_name=device_name))
        self.command_hz = float(command_hz)
        self.lock = threading.Lock()
        self.latest = None
        self.enabled = False
        self._setpoint = None
        self._publisher = None
        self._stop = threading.Event()
        self._command_stop = threading.Event()
        self._command_thread = None
        self._states = self.hand.joint_states().subscribe()
        self._diagnostics = self.hand.joint_diagnostics().subscribe()
        self._errors, self._enabled_mask, self._diag_t = {}, None, None
        self._reader = threading.Thread(target=self._read_loop, name='wuji-state', daemon=True)
        self._reader.start()

    # ----- state ------------------------------------------------------------------------
    def _read_loop(self):
        """Drain both subscriptions continuously (a slow reader makes the SDK drop frames)."""
        while not self._stop.is_set():
            got = False
            frame = None
            for _ in range(200):
                f = self._states.recv()
                if f is None:
                    break
                frame, got = f, True
            diag = None
            for _ in range(200):
                d = self._diagnostics.recv()
                if d is None:
                    break
                diag, got = d, True
            now = time.time()
            if diag is not None:
                errors, enabled = {}, np.zeros(N_JOINTS, dtype=bool)
                for j in diag.joints:
                    k = joint_index(j.nid)
                    if k is None:
                        continue
                    if j.error_code_current:
                        errors[k] = str(self._describe(j.error_code_current))
                    enabled[k] = getattr(j.status_word, 'ext_state', None) == ENABLED_STATE
                with self.lock:
                    self._errors, self._enabled_mask, self._diag_t = errors, enabled, now
            if frame is not None:
                q, dq, effort = np.zeros(N_JOINTS), np.zeros(N_JOINTS), np.zeros(N_JOINTS)
                for j in frame.joints:
                    k = joint_index(j.nid)
                    if k is None:
                        continue
                    q[k] = float(j.position)
                    dq[k] = float(getattr(j, 'velocity', 0.0))
                    effort[k] = float(getattr(j, 'effort', 0.0))
                with self.lock:
                    self.latest = (now, q, dq, effort)
            if not got:
                time.sleep(0.0005)

    def state(self):
        """The newest Snapshot; raises until the first joint_states frame arrives."""
        with self.lock:
            latest, errors, enabled, diag_t = self.latest, dict(self._errors), self._enabled_mask, self._diag_t
        if latest is None:
            raise RuntimeError('no joint state from the hand yet')
        t, q, dq, effort = latest
        return Snapshot(t, q.copy(), dq.copy(), effort.copy(), errors,
                        None if enabled is None else enabled.copy(), diag_t)

    def online_joints(self):
        return int(self.hand.online_joints_count().get())

    # ----- commands -----------------------------------------------------------------------
    def enable(self, effort_limit_a, kp, kd, timeout_s=5.0):
        """Joints on, holding where they are. Idempotent; returns the steps it took."""
        if self.enabled:
            return []
        steps = []
        self.hand.enable()
        steps.append('enable')
        deadline = time.monotonic() + timeout_s
        while True:
            with self.lock:
                mask = self._enabled_mask
            if mask is not None and bool(np.all(mask)):
                break
            if time.monotonic() > deadline:
                raise TimeoutError('the hand did not report every joint enabled within '
                                   f'{timeout_s:g} s')
            time.sleep(0.01)
        self.hand.effort_limit().set(float(effort_limit_a))
        steps.append(f'effort_limit {effort_limit_a:g} A')
        self.hand.mit_params().set((float(kp), float(kd)))
        steps.append(f'mit_params kp {kp:g} kd {kd:g}')
        with self.lock:
            self._setpoint = self.latest[1].copy()   # hold where the fingers are now
        self._publisher = self.hand.joint_command().publish()
        self._command_stop.clear()
        self._command_thread = threading.Thread(target=self._command_loop, name='wuji-command', daemon=True)
        self._command_thread.start()
        self.enabled = True
        steps.append('holding the measured position')
        return steps

    def _command_loop(self):
        period = 1.0 / self.command_hz
        while not self._command_stop.is_set():
            started = time.monotonic()
            with self.lock:
                target = None if self._setpoint is None else self._setpoint.copy()
            if target is not None:
                self._publisher.send([self._JointCommand(float(p), 0.0, 0.0) for p in target])
            time.sleep(max(0.0, period - (time.monotonic() - started)))

    def command(self, q):
        """New joint position setpoint (20 values, rad); the command thread sends it."""
        q = np.asarray(q, dtype=np.float64)
        if q.shape != (N_JOINTS,) or not np.all(np.isfinite(q)):
            raise ValueError('a setpoint is 20 finite joint angles')
        if not self.enabled:
            raise RuntimeError('the hand is not enabled')
        with self.lock:
            self._setpoint = q.copy()

    def setpoint(self):
        with self.lock:
            return None if self._setpoint is None else self._setpoint.copy()

    def disable(self):
        """Stop commanding and switch the joints off (the fingers go limp)."""
        self._command_stop.set()
        if self._command_thread is not None:
            self._command_thread.join(timeout=1.0)
            self._command_thread = None
        if self._publisher is not None:
            try:
                self._publisher.close()
            except Exception:
                pass
            self._publisher = None
        with self.lock:
            self._setpoint = None
        if self.enabled:
            self.hand.disable()
        self.enabled = False

    def emergency_stop(self):
        stop = getattr(self.hand, 'emergency_stop', None)
        if stop is None:
            self.disable()
            return 'disable (the SDK has no emergency_stop)'
        stop()
        self._command_stop.set()
        self.enabled = False
        return 'emergency_stop'

    def close(self):
        try:
            self.disable()
        finally:
            self._stop.set()
            self._reader.join(timeout=1.0)
            for sub in (self._states, self._diagnostics):
                try:
                    sub.close()
                except Exception:
                    pass
            try:
                self.manager.disconnect_all()
            except Exception:
                pass