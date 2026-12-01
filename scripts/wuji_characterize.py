"""Operator-supervised characterization through the real WujiBackend (the same guards the agent gets).

    $RAX_PYTHON scripts/configure_session.py --task characterize --task-text "characterization" \\
        --backend-options examples/wuji.json
    $RAX_PYTHON scripts/wuji_characterize.py <session_root> <step>

It connects, waits up to 5 minutes for the operator to arm the session (`wuji-rax arm`, a
person beside the hand who can cut its power), runs one step and closes. Every move is
small and returns to where the step started. Nothing moves before the operator arms; the
first armed move brings the joints up, holding where they are. Closing switches the
joints off again (the fingers go limp). Record the printed numbers in WUJI.md
("Characterization") and in the robot-interface skill ("Measured on this hand"); re-run
after any firmware or wuji-sdk upgrade.

Steps:
  status       connect and print the status (no arming, nothing moves, joints stay off)
  disarmed     a move is refused while disarmed (moves nothing)
  joints       every joint +0.15 rad and back (towards the middle of its range), one at a
               time: time, final error, effort, and the largest lag behind the setpoint
               while moving freely (the no-contact baseline for contact_lag_rad)
  repeat       index_S1 to 0.5 rad and back, 5 times: spread of the final angle
  speed        index_S1 0 -> 0.8 rad at 0.1, 0.25 and the cap: duration and free-motion lag
  contact      the operator holds a block in the palm; index and middle close slowly with
               stop_on_contact, hold 3 s (effort while holding), then open
  disarm_test  index_S1 towards 0.8 rad at 0.3 rad/s; this script disarms after 0.5 s.
               PASS = stopped short, then held within 0.02 rad from 0.5 s to 3 s
"""
import json
import sys
import threading
import time
from pathlib import Path

import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT))
from services import arming  # noqa: E402
from services.controller.config import Configuration  # noqa: E402
from services.wuji.backend import FINGER_JOINTS, JOINT_NAMES, WujiBackend  # noqa: E402

STEPS = ('status', 'disarmed', 'joints', 'repeat', 'speed', 'contact', 'disarm_test')


class LagSampler:
    """Largest |setpoint - measured| per joint while a call runs (a reader: commands nothing)."""

    def __init__(self, backend, period=0.01):
        self.backend, self.period = backend, period
        self.worst = np.zeros(len(JOINT_NAMES))
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        while not self.stop.wait(self.period):
            setpoint = self.backend.hand.setpoint()
            if setpoint is not None:
                q = self.backend._snapshot().q
                self.worst = np.maximum(self.worst, np.abs(setpoint - q))

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.stop.set()
        self.thread.join(timeout=1)


def wait_armed(root, minutes=5.0):
    deadline = time.time() + 60 * minutes
    if not arming.read(root)['armed']:
        print('waiting for the operator to arm this session (wuji-rax arm) ...', flush=True)
    while not arming.read(root)['armed']:
        if time.time() > deadline:
            sys.exit('not armed within 5 minutes')
        time.sleep(0.5)


def move(backend, label, **arguments):
    backend.validate('wuji_move_joints', arguments)
    with LagSampler(backend) as lag:
        value, _ = backend.call('wuji_move_joints', arguments)
    keep = {k: value[k] for k in ('seconds', 'planned_s', 'max_joint_error_rad', 'settled', 'contact', 'blocked_rad')
            if k in value}
    print(label, json.dumps(keep), flush=True)
    time.sleep(0.3)
    return value, lag.worst


def measured(backend):
    return backend._snapshot().q


def step_joints(backend):
    start = backend.hand.setpoint() if backend.hand.setpoint() is not None else measured(backend)
    rows = []
    for k, name in enumerate(JOINT_NAMES):
        middle = (backend.lower[k] + backend.upper[k]) / 2
        delta = 0.15 if start[k] <= middle else -0.15
        out, lag = move(backend, f'{name} {delta:+.2f}', joints={name: float(start[k] + delta)})
        effort = abs(backend._snapshot().effort[k])
        move(backend, f'{name} back', joints={name: float(start[k])})
        rows.append((name, out['seconds'], out['max_joint_error_rad'], round(float(effort), 3), round(float(lag[k]), 3)))
    print('\njoint        seconds  final_error_rad  effort_a_at_end  max_free_lag_rad')
    for row in rows:
        print(f'{row[0]:12s} {row[1]:7.2f}  {row[2]:15.4f}  {row[3]:15.3f}  {row[4]:16.3f}')
    print(f'\nlargest free-motion lag over all joints: {max(r[4] for r in rows):.3f} rad '
          f"(contact_lag_rad is {backend.options['contact_lag_rad']}: it must stay well above this)")


def step_repeat(backend):
    start = float(measured(backend)[4])
    finals = []
    for k in range(5):
        move(backend, f'out {k + 1}', joints={'index_S1': 0.5})
        finals.append(float(measured(backend)[4]))
        move(backend, f'back {k + 1}', joints={'index_S1': start})
    print(f'index_S1 at 0.5: mean {np.mean(finals):.4f}, spread {np.ptp(finals):.4f} rad over 5 runs')


def step_speed(backend):
    start = float(measured(backend)[4])
    cap = backend.options['joint_speed_radps']
    for speed in sorted({0.1, 0.25, cap}):
        out, lag = move(backend, f'speed {speed:g}', joints={'index_S1': 0.8}, speed_radps=speed)
        print(f'  {speed:g} rad/s: {out["seconds"]:.2f} s (planned {out["planned_s"]:.2f}), largest lag '
              f'{lag[4]:.3f} rad, final error {out["max_joint_error_rad"]:.4f}')
        move(backend, 'back', joints={'index_S1': start}, speed_radps=speed)


def step_contact(backend):
    input('Hold a block in the palm under the index and middle fingers, then press Enter ... ')
    setpoint = backend.hand.setpoint()
    start = measured(backend) if setpoint is None else setpoint.copy()
    close = {'positions': [1.2, 0.0, 1.2, 1.0]}
    out, _ = move(backend, 'close with stop_on_contact', fingers={'index': close, 'middle': close},
                  speed_radps=0.2, stop_on_contact=True)
    efforts = []
    for _ in range(30):
        snap = backend._snapshot()
        efforts.append([float(np.max(np.abs(snap.effort[list(FINGER_JOINTS[f])]))) for f in ('index', 'middle')])
        time.sleep(0.1)
    efforts = np.array(efforts)
    print(f"holding 3 s: index effort {efforts[:, 0].mean():.3f} A (max {efforts[:, 0].max():.3f}), "
          f"middle {efforts[:, 1].mean():.3f} A (max {efforts[:, 1].max():.3f}); "
          f"effort limit {backend.options['effort_limit_a']} A")
    print('contact report:', json.dumps(out.get('contact')))
    input('Take the block (opening drops it), then press Enter ... ')
    back = {f: {'positions': [round(float(start[k]), 4) for k in FINGER_JOINTS[f]]} for f in ('index', 'middle')}
    move(backend, 'open', fingers=back, speed_radps=0.3)


def step_disarm(backend, root):
    start = float(measured(backend)[4])

    def disarm():
        time.sleep(0.5)
        arming.write(root, False, by='wuji_characterize', reason='disarm test')
        print(f'disarmed at index_S1 = {measured(backend)[4]:.3f}', flush=True)
    threading.Thread(target=disarm, daemon=True).start()
    began = time.monotonic()
    try:
        backend.validate('wuji_move_joints', {'joints': {'index_S1': 0.8}, 'speed_radps': 0.3})
        backend.call('wuji_move_joints', {'joints': {'index_S1': 0.8}, 'speed_radps': 0.3})
        print('FAIL: the move finished although the session was disarmed')
        return
    except Exception as exc:
        stopped = time.monotonic() - began
        print(f'stopped after {stopped:.2f} s: {type(exc).__name__}: {exc}')
    time.sleep(0.5)
    a = float(measured(backend)[4])
    time.sleep(2.5)
    b = float(measured(backend)[4])
    verdict = 'PASS' if abs(b - a) <= 0.02 and a < 0.78 else 'FAIL'
    print(f'{verdict}: held at {a:.3f} rad after 0.5 s, {b:.3f} rad after 3 s (drift {abs(b - a):.4f}); '
          f'target was 0.8')
    print('re-arm (wuji-rax arm) to put index_S1 back ...')
    wait_armed(root)
    move(backend, 'back', joints={'index_S1': start})


def main():
    if len(sys.argv) != 3 or sys.argv[2] not in STEPS:
        sys.exit(__doc__)
    root = Path(sys.argv[1]).resolve()
    config = Configuration.load(root/'operator-input.json')
    if config.robot != 'wuji':
        sys.exit(f'that session is for {config.robot!r}, not wuji')
    step = sys.argv[2]
    backend = WujiBackend(config)
    try:
        time.sleep(1.0)
        if step == 'status':
            print(json.dumps(backend.status(), indent=1, default=str))
            return
        if step == 'disarmed':
            arming.write(root, False, by='wuji_characterize', reason='disarmed check')
            try:
                backend.validate('wuji_move_joints', {'joints': {'index_S1': 0.1}})
                print('FAIL: a move was accepted while disarmed')
            except PermissionError as exc:
                print(f'PASS: refused ({exc}); joints enabled: {backend.hand.enabled}')
            return
        wait_armed(root)
        {'joints': step_joints, 'repeat': step_repeat, 'speed': step_speed, 'contact': step_contact}.get(
            step, lambda b: step_disarm(b, root))(backend)
    finally:
        backend.close()
        print('closed: the joints are off', flush=True)


if __name__ == '__main__':
    main()