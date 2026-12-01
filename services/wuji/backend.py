"""MCP backend for the real Wuji Hand 2 (20 joints) through wuji_sdk, with V4L2 colour cameras.

The hand is reached over Ethernet (factory address 192.168.1.110 for a left hand,
.111 for a right hand) by `services.wuji.hand.SdkHand`, the only module that commands
it. Cameras are colour-only V4L2 devices (`services.wuji.camera`), e.g. the RGB node of
an Intel RealSense; this branch has no depth and no camera calibration, so sessions use
the `rgb-only` observation profile.

Safety layering, outermost first:
  1. The person beside the hand, who can cut its power, and Ctrl-C on the session.
  2. Operator arming (services.arming): motion tools refuse unless armed, and a running
     motion stops and holds within one control period once the operator disarms.
  3. This backend: joint targets inside the vendor's joint ranges minus a margin, a
     per-call step cap, a joint speed cap, fresh joint state on every control tick,
     joint error codes (a fault disarms the session and switches the joints off, as the
     vendor's Control Guide says to do on a fault), and an effort (motor current) limit
     set once when the joints come up.
  4. The hand's own current limit and protections.

Connecting moves nothing and changes no hand setting: the joints come up (enable,
effort limit, gains, then holding the measured position) at the first armed motion.
Gains and the effort limit are operator settings in DEFAULTS, never tool arguments.
"""
from __future__ import annotations

import base64
import json
from pathlib import Path
import threading
import time
import uuid

import cv2 as cv
import numpy as np

from services import arming

from .hand import N_JOINTS

WORKSPACE_NAME = 'agent-workspace'
FINGERS = ('thumb', 'index', 'middle', 'ring', 'pinky')
JOINT_NAMES = tuple(f'{finger}_S{k}' for finger in FINGERS for k in range(1, 5))
FINGER_JOINTS = {finger: tuple(range(4 * i, 4 * i + 4)) for i, finger in enumerate(FINGERS)}
# Vendor joint ranges in degrees (Wuji Hand 2 Control Guide, "Joint order").
# Thumb: S1 base abduction/adduction, S2 base lateral swing, S3 MCP flex, S4 IP flex.
# Index..pinky: S1 MCP flex, S2 lateral swing, S3 PIP flex, S4 DIP flex.
_THUMB_DEG = ((-68, 74), (-85, 40), (-60, 90), (-60, 90))
_FINGER_DEG = ((-60, 90), (-40, 40), (-60, 120), (-60, 90))
RANGE_DEG = np.array([*_THUMB_DEG, *_FINGER_DEG * 4], dtype=np.float64)
LOWER, UPPER = np.radians(RANGE_DEG[:, 0]), np.radians(RANGE_DEG[:, 1])
PRESETS = {'open': [0.0, 0.0, 0.0, 0.0]}   # every finger straight: zero is inside every range

DEFAULTS = {
    'address': '192.168.1.110',          # the hand's IP; the launcher denies it to the agent's sandbox
    'serial': None,                      # connect to this serial number; None: the first hand found
    'device_name': 'wuji_hand_2',
    'simulate': False,                   # True: services.wuji.sim instead of the hardware (dry runs)
    'command_hz': 200.0,                 # how often the setpoint is re-sent (vendor Quick Start rate)
    'control_hz': 50.0,                  # how often a running motion re-checks arming, state and contact
    # Set when the joints come up. 0.5 A is the vendor's first-run value (Control Guide; ceiling 2.0 A).
    # kp / kd: this hand's own power-on gains, read back on WH2JA01260814020 on 2026-11-30.
    'effort_limit_a': 0.5,
    'kp': 3.0,
    'kd': 0.05,
    'joint_limit_margin_rad': 0.087,     # 5 degrees inside the vendor ranges
    'joint_speed_radps': 0.5,            # cap for every joint (to be characterized)
    'max_joint_step_rad': 1.6,           # per call, any joint
    'joint_tolerance_rad': 0.05,         # settled when every moved joint without contact is this close
    'settle_timeout_s': 1.5,
    'contact_lag_rad': 0.15,             # a joint this far behind its setpoint is touching something
    'contact_effort_fraction': 0.7,      # or drawing this fraction of the effort limit
    'contact_ticks': 3,                  # control ticks in a row before contact counts
    'state_max_age_s': 0.2,              # joint state older than this is stale: no motion on it
    'watchdog_hz': 10.0,                 # between calls: joint errors and stale state (0: off)
    'cameras': [],                       # [{"name": "front", "device": "/dev/video4"}, ...]
    'camera_width': 640,
    'camera_height': 480,
    'camera_fps': 15,
    'camera_max_age_s': 1.0,             # an observation needs a frame at most this old
    'agent_image_width': 640,
    # Sliding-window recording of the cameras and joint state (read-only to the agent: runtime/stream).
    'stream_enabled': True,
    'stream_fps': 10.0,
    'stream_window_s': 600.0,
    'stream_archive': True,              # whole-session MP4 per camera per minute (<session>/archive)
    'stream_jpeg_quality': 80,
    'robot_log_hz': 10.0,
}


def _schema(properties=None, required=()):
    return {'type': 'object', 'properties': properties or {}, 'required': list(required),
            'additionalProperties': False}


NUMBER = {'type': 'number'}


class MotionStopped(RuntimeError):
    pass


class WujiBackend:
    mutating = frozenset({'wuji_move_joints'})

    def __init__(self, config, *, hand=None, cameras=None):
        self.config = config
        unknown = set(config.backend_options) - set(DEFAULTS)
        if unknown:
            raise ValueError(f'unknown wuji backend options: {sorted(unknown)}')
        self.options = o = {**DEFAULTS, **config.backend_options}
        if config.observation_profile != 'rgb-only':
            raise ValueError('the wuji backend has colour cameras without depth or calibration: use the '
                             'rgb-only observation profile')
        if not 0 < float(o['effort_limit_a']) <= 2.0:
            raise ValueError('effort_limit_a must be in (0, 2.0] A (the hand\'s ceiling)')
        self.lower = LOWER + o['joint_limit_margin_rad']
        self.upper = UPPER - o['joint_limit_margin_rad']
        if hand is None:
            if o['simulate']:
                from .sim import SimHand
                hand = SimHand(effort_limit_a=o['effort_limit_a'])
            else:
                from .hand import SdkHand
                hand = SdkHand(o['serial'], o['device_name'], o['command_hz'])
        self.hand = hand
        self.camera_errors = {}
        if cameras is None:
            cameras = self._open_cameras()
        self.cameras = dict(cameras)
        self.camera_names = tuple(self.cameras) or tuple(spec['name'] for spec in o['cameras'])
        self.workspace = config.root/WORKSPACE_NAME
        self.frames_root = self.workspace/'runtime'/'frames'
        self.enable_steps = []
        self.last_motion = None
        self.fault = None                # the last joint fault or lost state, with when
        self.fault_disarmed_at = None    # set when the backend disarmed for a fault; cleared by a re-arm
        self.events = []
        self.lock = threading.Lock()     # one motion at a time
        self.stream = config.root/'stream' if o['stream_enabled'] else None
        self.recorder = None
        if self.stream is not None:      # record from the start of the session
            from services.recorder import Recorder
            self.recorder = Recorder(self.cameras, self._robot_record, self.stream, fps=o['stream_fps'],
                                     depth_hz=0, robot_hz=o['robot_log_hz'], window_s=o['stream_window_s'],
                                     jpeg_quality=o['stream_jpeg_quality'], depth=False,
                                     archive=config.root/'archive' if o['stream_archive'] else None).start()
        self._watch_stop = threading.Event()
        self.watchdog = None
        if o['watchdog_hz'] > 0:
            self.watchdog = threading.Thread(target=self._watch, name='wuji-watchdog', daemon=True)
            self.watchdog.start()

    def _open_cameras(self):
        o, cameras = self.options, {}
        specs = list(o['cameras'])
        names = [spec.get('name') for spec in specs]
        if len(set(names)) != len(names) or not all(isinstance(n, str) and n.isidentifier() for n in names):
            raise ValueError('every camera needs a unique name made of letters, digits and _')
        if o['simulate']:
            from .sim import SimCamera
            for name in names or ['sim']:
                cameras[name] = SimCamera(self.hand, o['camera_width'], o['camera_height'])
            return cameras
        from .camera import V4l2Camera
        for spec in specs:
            unknown = set(spec) - {'name', 'device'}
            if unknown or 'device' not in spec:
                raise ValueError(f"camera {spec.get('name')}: give name and device only (got {sorted(spec)})")
            try:
                cameras[spec['name']] = V4l2Camera(spec['device'], width=o['camera_width'],
                                                   height=o['camera_height'], fps=o['camera_fps'])
            except Exception as exc:   # the session still runs; observe reports why there is no image
                self.camera_errors[spec['name']] = str(exc)[:300]
        return cameras

    # ----- tool definitions ---------------------------------------------------------------
    def tools(self):
        o = self.options
        cams = list(self.camera_names) or ['none']
        finger_target = _schema({'positions': {'type': 'array', 'items': NUMBER, 'minItems': 4, 'maxItems': 4,
                                               'description': 'S1..S4 in rad'},
                                 'preset': {'type': 'string', 'enum': sorted(PRESETS)},
                                 'relative': {'type': 'boolean'}})
        move_args = {
            'fingers': {'type': 'object', 'additionalProperties': False,
                        'properties': {finger: finger_target for finger in FINGERS},
                        'description': 'Targets for whole fingers: positions (S1..S4) or a preset; relative adds '
                                       'positions to the current setpoint.'},
            'joints': {'type': 'object', 'additionalProperties': False,
                       'properties': {name: NUMBER for name in JOINT_NAMES},
                       'description': 'Targets for single joints by name, e.g. {"index_S1": 0.6} (rad).'},
            'relative': {'type': 'boolean', 'description': 'joints values are offsets from the current setpoint'},
            'speed_radps': {'type': 'number', 'minimum': 0.05, 'maximum': o['joint_speed_radps']},
            'stop_on_contact': {'type': 'boolean',
                                'description': 'a finger that meets resistance stops there and keeps pressing '
                                               'lightly (grasping); the reply lists it under contact'},
        }
        limits = ', '.join(f'{f} S1..S4 ' + ' / '.join(f'{int(a) + 5}..{int(b) - 5}' for a, b in RANGE_DEG[i * 4:i * 4 + 4])
                           for i, f in enumerate(FINGERS[:2]))
        return [
            {'name': 'wuji_status', 'inputSchema': _schema(),
             'description': 'Hand state without moving: measured joint angles, setpoints and effort (motor current, '
                            'A) per finger, which fingers are in contact, whether the operator has armed motion, '
                            'whether the joints are enabled, joint limits, faults, cameras and the recording.'},
            {'name': 'wuji_observe',
             'description': f'Capture the cameras ({", ".join(cams)}) now. Returns downscaled colour images plus the '
                            'hand state; full-resolution images and meta.json are saved under '
                            'runtime/frames/<frame_id>/. No depth and no camera calibration.',
             'inputSchema': _schema({'cameras': {'type': 'array', 'items': {'type': 'string', 'enum': cams}}})},
            {'name': 'wuji_move_joints',
             'description': 'Move fingers and joints together to joint-angle targets (rad), finishing together on a '
                            f"smooth profile at most {o['joint_speed_radps']:g} rad/s. Joints not named keep their "
                            f"setpoint. At most {o['max_joint_step_rad']:g} rad per joint per call; targets stay "
                            f"{np.degrees(o['joint_limit_margin_rad']):.0f} deg inside the vendor ranges ({limits}; "
                            'middle, ring and pinky as index). The joints hold at the end. Every control period '
                            'checks arming and fresh state; disarming stops and holds. Requires operator arming. '
                            'Returns timing, errors, contact and the new state.',
             'inputSchema': _schema(move_args)},
            {'name': 'wuji_check',
             'description': 'Validate a wuji_move_joints request without moving or arming: the resolved targets, '
                            'the largest step and the planned duration, or the refusal it would get.',
             'inputSchema': _schema(move_args)},
            {'name': 'wuji_stream',
             'description': f"Look back in the continuous recording (cameras at {o['stream_fps']:g} Hz and the joints "
                            f"at {o['robot_log_hz']:g} Hz, last {o['stream_window_s'] / 60:g} minutes) without moving "
                            'anything. seconds_ago: frames from that many seconds ago (0 = newest), labelled with '
                            'their age, plus the joint state then. sheet: one contact sheet per camera of count '
                            'evenly spaced frames over the last seconds. Files: runtime/stream/.',
             'inputSchema': _schema({'cameras': {'type': 'array', 'items': {'type': 'string', 'enum': cams}},
                                     'seconds_ago': {'type': 'array', 'items': {'type': 'number', 'minimum': 0},
                                                     'maxItems': 8},
                                     'sheet': _schema({'seconds': {'type': 'number', 'minimum': 1},
                                                       'count': {'type': 'integer', 'minimum': 2, 'maximum': 16}},
                                                      ['seconds'])})},
            {'name': 'wuji_hold',
             'description': 'Always allowed. Keep every joint at its current setpoint. release=true sets each '
                            'setpoint to the measured angle instead, so fingers stop pressing (this loosens a grip '
                            'and can drop a held object).',
             'inputSchema': _schema({'release': {'type': 'boolean'}})},
        ]

    # ----- arguments, targets, arming -----------------------------------------------------
    def _check_arguments(self, name, arguments):
        """Refuse argument keys a tool does not define (top level and nested), instead of ignoring them."""
        tools = {tool['name']: tool for tool in self.tools()}
        if name not in tools:
            raise ValueError(f'unknown tool {name}')

        def walk(schema, value, where):
            if isinstance(value, dict) and schema.get('type') == 'object' and schema.get('additionalProperties') is False:
                unknown = set(value) - set(schema.get('properties', {}))
                if unknown:
                    raise ValueError(f'{name}: unknown argument(s) {sorted(unknown)} in {where}')
                for key, sub in value.items():
                    walk(schema['properties'][key], sub, f'{where}.{key}')
            elif isinstance(value, list) and isinstance(schema.get('items'), dict):
                for k, sub in enumerate(value):
                    walk(schema['items'], sub, f'{where}[{k}]')
        walk(tools[name]['inputSchema'], arguments, 'arguments')

    def _snapshot(self):
        return self.hand.state()

    def _fresh(self, snap):
        age = time.time() - snap.t
        if not age <= self.options['state_max_age_s']:
            raise MotionStopped(f'no fresh joint state from the hand ({age:.2f} s old); not moving on stale data')

    def _base(self, snap):
        """Where targets are measured from: the setpoint while enabled, else the measured angles."""
        setpoint = self.hand.setpoint()
        return snap.q.copy() if setpoint is None else setpoint

    def _goal(self, base, fingers=None, joints=None, relative=False, speed_radps=None, stop_on_contact=False):
        if not fingers and not joints:
            raise ValueError('give fingers and/or joints')
        goal = base.copy()
        named = set()
        for finger, target in (fingers or {}).items():
            idx = list(FINGER_JOINTS[finger])
            if ('positions' in target) == ('preset' in target):
                raise ValueError(f'{finger}: give exactly one of positions or preset')
            if 'preset' in target:
                if target.get('relative'):
                    raise ValueError(f'{finger}: relative applies to positions, not presets')
                values = np.asarray(PRESETS[target['preset']], dtype=np.float64)
            else:
                values = np.asarray(target['positions'], dtype=np.float64)
                if target.get('relative'):
                    values = base[idx] + values
            goal[idx] = values
            named.update(idx)
        for name, value in (joints or {}).items():
            k = JOINT_NAMES.index(name)
            if k in named:
                raise ValueError(f'{name} is given in both fingers and joints')
            goal[k] = base[k] + float(value) if relative else float(value)
            named.add(k)
        if not np.all(np.isfinite(goal)):
            raise ValueError('targets must be finite numbers')
        outside = [f'{JOINT_NAMES[k]} {goal[k]:.3f} (allowed {self.lower[k]:.3f}..{self.upper[k]:.3f})'
                   for k in sorted(named) if not self.lower[k] <= goal[k] <= self.upper[k]]
        if outside:
            raise ValueError('targets outside the joint limits minus the margin: ' + '; '.join(outside))
        moving = np.zeros(N_JOINTS, dtype=bool)
        moving[sorted(named)] = True
        step = float(np.max(np.abs(goal - base)[moving]))
        if step > self.options['max_joint_step_rad']:
            worst = JOINT_NAMES[int(np.argmax(np.where(moving, np.abs(goal - base), 0)))]
            raise ValueError(f"{worst} would move {step:.3f} rad; at most {self.options['max_joint_step_rad']:g} rad "
                             'per call: split the move')
        speed = float(speed_radps or self.options['joint_speed_radps'])
        if not 0 < speed <= self.options['joint_speed_radps']:
            raise ValueError(f"speed_radps must be in (0, {self.options['joint_speed_radps']:g}]")
        return goal, moving, step, speed

    def _require_armed(self):
        """Arming, no unacknowledged fault, no joint errors, fresh state; then the joints come up."""
        state = arming.read(self.config.root)
        if not state['armed']:
            raise PermissionError(f"motion is not armed ({state['reason']}); the operator arms motion")
        acknowledged = self.fault_disarmed_at is not None and (state.get('since') or 0) > self.fault_disarmed_at
        if self.fault_disarmed_at is not None and not acknowledged:
            raise PermissionError(f"the hand faulted ({self.fault['what']}); the operator inspects it and arms again")
        snap = self._snapshot()
        if snap.errors:
            text = self._errors_text(snap.errors)
            self._fault(f'joint errors: {text}')
            raise PermissionError(f'joint errors: {text}; the session is disarmed and the joints are off; the '
                                  'operator checks the hand and arms again')
        try:
            self._fresh(snap)
        except MotionStopped as exc:
            raise PermissionError(str(exc)) from None
        steps = self.hand.enable(self.options['effort_limit_a'], self.options['kp'], self.options['kd'])
        if steps:
            self.enable_steps = steps
            self._event('joints enabled', steps=steps)
        self.fault_disarmed_at = None
        return self._snapshot()

    @staticmethod
    def _errors_text(errors):
        return ', '.join(f'{JOINT_NAMES[k]}: {text}' for k, text in sorted(errors.items()))

    def _event(self, what, **details):
        self.events = (self.events + [{'at': round(time.time(), 2), 'what': what, **details}])[-20:]

    def _fault(self, reason):
        """A joint fault or lost state: disarm the session and switch the joints off (vendor guidance)."""
        now = time.time()
        self.fault = {'at': round(now, 2), 'what': reason}
        self.fault_disarmed_at = now
        self._event('fault: ' + reason)
        if arming.read(self.config.root)['armed']:
            arming.write(self.config.root, False, by='wuji-backend', reason=reason)
        try:
            self.hand.disable()
            self._event('joints disabled after the fault')
        except Exception as exc:
            self._event('disabling after the fault failed', error=str(exc)[:200])

    def validate(self, name, arguments):
        self._check_arguments(name, arguments)
        if name == 'wuji_move_joints':
            snap = self._require_armed()
            self._goal(self._base(snap), **arguments)

    # ----- calls --------------------------------------------------------------------------
    def call(self, name, arguments):
        self._check_arguments(name, arguments)
        return getattr(self, '_' + name.removeprefix('wuji_'))(**arguments)

    def _status(self):
        return self.status(), []

    def _check(self, **arguments):
        snap = self._snapshot()
        base = self._base(snap)
        try:
            goal, moving, step, speed = self._goal(base, **arguments)
        except ValueError as exc:
            return {'accepted': False, 'reason': str(exc)}, []
        return {'accepted': True, 'armed': arming.read(self.config.root)['armed'],
                'targets': self._by_finger(goal), 'largest_step_rad': round(step, 4),
                'planned_s': round(max(step / speed, 0.2), 2),
                'moving': [JOINT_NAMES[k] for k in np.flatnonzero(moving)]}, []

    def _hold(self, release=False):
        if not self.hand.enabled:
            return {'held': True, 'note': 'the joints are not enabled; nothing is commanded',
                    **self._state_report()}, []
        if release:
            snap = self._snapshot()
            self.hand.command(snap.q)
            self._event('released: setpoints set to the measured angles')
        return {'held': True, 'released': bool(release), **self._state_report()}, []

    def _guard(self):
        """Every control period of a motion: arming, fresh state, joint errors; the snapshot."""
        if not arming.read(self.config.root)['armed']:
            raise MotionStopped('the operator disarmed motion; the hand holds')
        snap = self._snapshot()
        if snap.errors:
            text = self._errors_text(snap.errors)
            self._fault(f'joint errors: {text}')
            raise MotionStopped(f'joint errors: {text}; the session is disarmed and the joints are off')
        self._fresh(snap)
        return snap

    def _contact(self, snap, sent, fingers):
        """{finger: (lag rad, effort A)} of fingers lagging their setpoint or near the effort limit."""
        o, result = self.options, {}
        threshold = o['contact_effort_fraction'] * o['effort_limit_a']
        for finger in fingers:
            idx = list(FINGER_JOINTS[finger])
            lag = float(np.max(np.abs(sent[idx] - snap.q[idx])))
            effort = float(np.max(np.abs(snap.effort[idx])))
            if lag > o['contact_lag_rad'] or effort >= threshold:
                result[finger] = (lag, effort)
        return result

    def _move_joints(self, fingers=None, joints=None, relative=False, speed_radps=None, stop_on_contact=False):
        with self.lock:
            snap = self._snapshot()
            goal, moving, step, speed = self._goal(self._base(snap), fingers, joints, relative, speed_radps)
            self._require_armed()
            result = self._run(goal, moving, step, speed, stop_on_contact)
            self.last_motion = {'tool': 'wuji_move_joints', 'at': round(time.time(), 2),
                                **{k: v for k, v in result.items() if k in ('seconds', 'settled', 'contact')}}
            return result, []

    def _run(self, goal, moving, step, speed, stop_on_contact):
        o = self.options
        period = 1.0 / o['control_hz']
        start = self.hand.setpoint()
        duration = max(step / speed, 0.2)
        moving_fingers = [f for f in FINGERS if moving[list(FINGER_JOINTS[f])].any()]
        frozen, contact, hits = {}, {}, {f: 0 for f in moving_fingers}
        sent = start.copy()
        started = time.monotonic()

        def detect(snap):
            if not stop_on_contact:
                return
            touching = self._contact(snap, sent, [f for f in moving_fingers if f not in frozen])
            for finger in moving_fingers:
                if finger in frozen:
                    continue
                hits[finger] = hits[finger] + 1 if finger in touching else 0
                if hits[finger] >= o['contact_ticks']:
                    idx = list(FINGER_JOINTS[finger])
                    frozen[finger] = sent[idx].copy()   # keep pressing where it touched
                    lag, effort = touching[finger]
                    contact[finger] = {'after_s': round(time.monotonic() - started, 2), 'lag_rad': round(lag, 3),
                                       'effort_a': round(effort, 3)}
        try:
            while True:
                snap = self._guard()
                detect(snap)
                elapsed = time.monotonic() - started
                a = 0.5 - 0.5 * np.cos(np.pi * min(1.0, elapsed / duration))
                setpoint = start + a * (goal - start)
                for finger, values in frozen.items():
                    setpoint[list(FINGER_JOINTS[finger])] = values
                self.hand.command(setpoint)
                sent = setpoint
                if elapsed >= duration:
                    break
                time.sleep(period)
            free = moving.copy()
            settle = time.monotonic() + o['settle_timeout_s']
            while True:
                time.sleep(period)
                snap = self._guard()
                detect(snap)
                for finger in frozen:
                    free[list(FINGER_JOINTS[finger])] = False
                errors = np.abs(goal - snap.q)
                if not free.any() or float(np.max(errors[free])) <= o['joint_tolerance_rad']:
                    break
                if time.monotonic() > settle:
                    break
        except MotionStopped as exc:
            raise self._held(exc)
        except Exception as exc:
            raise self._failed(exc)
        errors = np.abs(goal - snap.q)
        blocked = {JOINT_NAMES[k]: round(float(goal[k] - snap.q[k]), 3)
                   for k in np.flatnonzero(free) if errors[k] > o['joint_tolerance_rad']}
        result = {'seconds': round(time.monotonic() - started, 2), 'planned_s': round(duration, 2),
                  'max_joint_error_rad': round(float(np.max(errors[free])), 4) if free.any() else 0.0,
                  'settled': not blocked, 'contact': contact}
        if blocked:
            result['blocked_rad'] = blocked
            if stop_on_contact:
                result['warning'] = ('these joints stopped short of the target without crossing the contact '
                                     'thresholds; they keep their setpoint. Check with wuji_observe')
            else:
                setpoint = self.hand.setpoint()
                for name in blocked:
                    k = JOINT_NAMES.index(name)
                    setpoint[k] = snap.q[k]
                self.hand.command(setpoint)
                result['warning'] = ('these joints stopped short of the target (a contact or an obstacle) and were '
                                     're-targeted where they are, so they stop pressing; do not retry the same '
                                     'target: check with wuji_observe, or use stop_on_contact to grasp')
        result.update(self._state_report())
        return result

    def _held(self, exc):
        """A handled stop: the setpoints stay where they were last sent, nothing else is pending."""
        exc.handled_stop = True
        try:
            exc.robot_state = self._state_report()
        except Exception as state_error:
            exc.robot_state = {'state_unavailable': str(state_error)[:300]}
        return exc

    def _failed(self, exc):
        """An unexpected error during a motion: keep the original exception and attach the state."""
        try:
            exc.robot_state = self._state_report()
        except Exception as state_error:
            exc.robot_state = {'state_unavailable': str(state_error)[:300]}
        return exc

    # ----- observation --------------------------------------------------------------------
    def _observe(self, cameras=None):
        names = list(cameras or self.camera_names)
        if not names:
            raise RuntimeError('no cameras are configured for this session; the operator adds them (backend '
                               'option cameras)')
        frame_id = time.strftime('%Y%m%d%H%M%S') + uuid.uuid4().hex[:6]
        out_dir = self.frames_root/frame_id
        snap = self._snapshot()
        images, report, meta_cams = [], {}, {}
        for name in names:
            camera = self.cameras.get(name)
            latest = None if camera is None else camera.read()
            if latest is None or time.time() - latest[0] > self.options['camera_max_age_s']:
                why = self.camera_errors.get(name) or getattr(camera, 'error', None) or 'no recent image'
                report[name] = {'error': f'{why}; the operator checks the camera'}
                continue
            stamp, rgb, _ = latest
            out_dir.mkdir(parents=True, exist_ok=True)
            bgr = cv.cvtColor(np.asarray(rgb), cv.COLOR_RGB2BGR)
            cv.imwrite(str(out_dir/f'{name}.jpg'), bgr, [cv.IMWRITE_JPEG_QUALITY, 95])
            scale = self.options['agent_image_width'] / bgr.shape[1]
            small = cv.resize(bgr, None, fx=scale, fy=scale, interpolation=cv.INTER_AREA) if scale < 1 else bgr
            ok, jpeg = cv.imencode('.jpg', small, [cv.IMWRITE_JPEG_QUALITY, 85])
            images.append({'type': 'image', 'mimeType': 'image/jpeg', 'data': base64.b64encode(jpeg).decode()})
            meta_cams[name] = {'rgb': f'{name}.jpg', 'depth': None, 'width': bgr.shape[1], 'height': bgr.shape[0],
                               'captured_at': stamp}
            report[name] = {'preview_scale': round(min(scale, 1.0), 4), 'width': bgr.shape[1],
                            'height': bgr.shape[0], 'age_s': round(time.time() - stamp, 3)}
        if not images:
            raise RuntimeError('no camera delivered a recent image: ' +
                               '; '.join(f"{n}: {r['error']}" for n, r in report.items()))
        meta = {'frame_id': frame_id, 'time': time.time(), 'joints_time': snap.t,
                'joints': {n: round(float(v), 5) for n, v in zip(JOINT_NAMES, snap.q)}, 'cameras': meta_cams}
        (out_dir/'meta.json').write_text(json.dumps(meta, indent=1))
        return {'frame_id': frame_id, 'directory': f'runtime/frames/{frame_id}',
                'images_in_order': list(meta_cams), 'cameras': report, **self._state_report(snap)}, images

    def _stream(self, cameras=None, seconds_ago=None, sheet=None):
        from services import stream as recording
        if self.stream is None:
            raise ValueError('the continuous recording is disabled in this session')
        if seconds_ago is not None and sheet is not None:
            raise ValueError('give seconds_ago or sheet, not both')
        names = list(cameras or self.camera_names)
        window_ms = int(self.options['stream_window_s'] * 1000)
        now_ms = int(time.time() * 1000)
        images, report = [], {'now_ms': now_ms, 'cameras': names}

        def encode(image, width):
            scale = width / image.shape[1]
            small = cv.resize(image, None, fx=scale, fy=scale, interpolation=cv.INTER_AREA) if scale < 1 else image
            ok, jpeg = cv.imencode('.jpg', small, [cv.IMWRITE_JPEG_QUALITY, 85])
            images.append({'type': 'image', 'mimeType': 'image/jpeg', 'data': base64.b64encode(jpeg).decode()})

        if sheet is not None:
            seconds = min(float(sheet['seconds']), window_ms / 1000)
            report['sheets'] = []
            for name in names:
                grid, times = recording.contact_sheet(self.stream, name, now_ms - int(seconds * 1000), now_ms,
                                                      int(sheet.get('count', 12)), now_ms)
                if grid is None:
                    report['sheets'].append({'camera': name, 'error': 'no frames in that span'})
                    continue
                encode(grid, 1280)
                report['sheets'].append({'camera': name, 'frame_ages_s': [round((now_ms - t) / 1000, 1) for t in times]})
            report['robot'] = {'start': recording.robot_at(self.stream, now_ms - int(seconds * 1000)),
                               'end': recording.robot_at(self.stream, now_ms)}
            return report, images
        ages = list(seconds_ago if seconds_ago is not None else [0])
        if len(ages) * max(1, len(names)) > 12:
            raise ValueError('at most 12 images per call (seconds_ago x cameras)')
        report['frames'] = []
        for age in ages:
            if age * 1000 > window_ms:
                raise ValueError(f"only the last {self.options['stream_window_s']:g} s are kept")
            target = now_ms - int(float(age) * 1000)
            entry = {'seconds_ago': age, 'robot': recording.robot_at(self.stream, target), 'images': []}
            for name in names:
                found = recording.nearest(self.stream, name, target)
                if found is None:
                    entry['images'].append({'camera': name, 'error': 'no frame near that time'})
                    continue
                t, path = found
                image = recording.label(cv.imread(str(path)), f'{name} -{(now_ms - t) / 1000:.1f}s')
                encode(image, self.options['agent_image_width'])
                entry['images'].append({'camera': name, 't_ms': t, 'age_s': round((now_ms - t) / 1000, 2),
                                        'file': str(Path('runtime/stream')/path.relative_to(self.stream))})
            report['frames'].append(entry)
        return report, images

    # ----- watchdog (between calls) -------------------------------------------------------
    def _watch(self):
        period = 1.0 / self.options['watchdog_hz']
        while not self._watch_stop.wait(period):
            try:
                self._watch_once()
            except Exception:
                pass   # a failed read is retried next period; motions check the hand themselves

    def _watch_once(self):
        """Joint errors, or lost state while the joints are enabled, disarm the session and switch them off."""
        if self.fault_disarmed_at is not None:
            return
        try:
            snap = self._snapshot()
        except RuntimeError:
            return     # no state yet after connecting
        if snap.errors:
            self._fault(f'joint errors: {self._errors_text(snap.errors)}')
        elif self.hand.enabled and time.time() - snap.t > 1.0:
            self._fault(f'joint state lost for {time.time() - snap.t:.1f} s while enabled')

    # ----- harness hooks ------------------------------------------------------------------
    @staticmethod
    def _by_finger(values, digits=4):
        return {finger: [round(float(values[k]), digits) for k in FINGER_JOINTS[finger]] for finger in FINGERS}

    def _state_report(self, snap=None):
        snap = snap or self._snapshot()
        setpoint = self.hand.setpoint()
        report = {'joints': self._by_finger(snap.q), 'effort_a': self._by_finger(snap.effort, 3),
                  'enabled': bool(self.hand.enabled)}
        if setpoint is not None:
            report['setpoint'] = self._by_finger(setpoint)
            report['in_contact'] = {f: {'lag_rad': round(lag, 3), 'effort_a': round(effort, 3)}
                                    for f, (lag, effort) in self._contact(snap, setpoint, FINGERS).items()}
        return report

    def _robot_record(self):
        """The recorder's state record: measured joints, setpoints and effort."""
        snap = self._snapshot()
        setpoint = self.hand.setpoint()
        return {'joints': np.round(snap.q, 4).tolist(), 'effort_a': np.round(snap.effort, 3).tolist(),
                'setpoint': None if setpoint is None else np.round(setpoint, 4).tolist()}

    def status(self):
        o = self.options
        snap = self._snapshot()
        return {'robot': 'wuji_hand_2', 'motion': arming.read(self.config.root),
                **self._state_report(snap), 'joint_names': list(JOINT_NAMES),
                'state_age_s': round(time.time() - snap.t, 3),
                'joint_errors': {JOINT_NAMES[k]: text for k, text in snap.errors.items()},
                'limits': {finger: {'lower': [round(float(self.lower[k]), 3) for k in FINGER_JOINTS[finger]],
                                    'upper': [round(float(self.upper[k]), 3) for k in FINGER_JOINTS[finger]]}
                           for finger in FINGERS},
                'presets': PRESETS, 'enable_steps': self.enable_steps,
                'settings': {'effort_limit_a': o['effort_limit_a'], 'kp': o['kp'], 'kd': o['kd'],
                             'joint_speed_radps': o['joint_speed_radps'], 'max_joint_step_rad': o['max_joint_step_rad'],
                             'contact_lag_rad': o['contact_lag_rad'],
                             'contact_effort_a': round(o['contact_effort_fraction'] * o['effort_limit_a'], 3),
                             'simulated': bool(o['simulate'])},
                'safety': {'fault': self.fault, 'events': self.events[-5:]},
                'cameras': list(self.camera_names), 'sensors': self._sensor_status(),
                'last_motion': self.last_motion,
                'stream': None if self.stream is None else {
                    'directory': 'runtime/stream', 'window_s': o['stream_window_s'], 'fps': o['stream_fps'],
                    'robot_hz': o['robot_log_hz'], 'now_ms': int(time.time() * 1000)}}

    def _sensor_status(self):
        report = {}
        for name in self.camera_names:
            camera = self.cameras.get(name)
            if camera is None:
                report[name] = f"unavailable ({self.camera_errors.get(name, 'not opened')})"
                continue
            latest = camera.read()
            age = None if latest is None else time.time() - latest[0]
            report[name] = 'ok' if age is not None and age <= self.options['camera_max_age_s'] else (
                'no recent images' + (f' ({camera.error})' if getattr(camera, 'error', None) else ''))
        return report

    def close(self):
        self._watch_stop.set()
        if self.watchdog is not None:
            self.watchdog.join(timeout=2.0)
            self.watchdog = None
        if self.recorder is not None:
            self.recorder.close()
            self.recorder = None
        if self.hand is None:
            return
        try:
            self.hand.close()   # switches the joints off: the fingers go limp
        finally:
            for camera in self.cameras.values():
                try:
                    camera.close()
                except Exception:
                    pass
            self.hand = None