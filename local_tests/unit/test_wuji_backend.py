"""WujiBackend against the simulated hand (services/wuji/sim.py): no hardware, no cameras, no wuji-sdk."""
import json
import threading
import time

import numpy as np
import pytest

from conftest import configuration
from services import arming
from services.wuji.backend import JOINT_NAMES, MotionStopped, WujiBackend
from services.wuji.sim import SimCamera, SimHand

# index_S1, S3, S4 and middle_S1, S3, S4 meet a "block" part-way through closing.
BLOCK = {4: 0.6, 6: 0.6, 7: 0.5, 8: 0.6, 10: 0.6, 11: 0.5}


@pytest.fixture
def rig(tmp_path):
    root = tmp_path/'sessions'/'s'
    config = configuration(tmp_path/'sessions', observation_profile='rgb-only',
                           backend_options={'joint_speed_radps': 2.0, 'watchdog_hz': 0, 'stream_enabled': False})
    hand = SimHand(tracking_radps=4.0, obstacles=dict(BLOCK))
    backend = WujiBackend(config, hand=hand, cameras={'front': SimCamera(hand), 'side': SimCamera(hand)})
    yield backend, hand, config.root
    backend.close()


def call(backend, name, **arguments):
    backend.validate(name, arguments)
    return backend.call(name, arguments)


def test_connecting_moves_nothing_and_motion_needs_arming(rig):
    backend, hand, root = rig
    assert hand.enabled is False and hand.commands == 0
    status = backend.status()
    assert status['enabled'] is False and status['motion']['armed'] is False and 'setpoint' not in status
    with pytest.raises(PermissionError, match='not armed'):
        call(backend, 'wuji_move_joints', joints={'index_S1': 0.2})
    assert hand.enabled is False and hand.commands == 0


def test_the_first_armed_motion_enables_and_settles(rig):
    backend, hand, root = rig
    arming.write(root, True)
    value, images = call(backend, 'wuji_move_joints', joints={'ring_S1': 0.5})
    assert value['settled'] is True and images == []
    assert value['joints']['ring'][0] == pytest.approx(0.5, abs=0.05)
    assert backend.enable_steps[0] == 'enable' and any('effort_limit 0.5' in step for step in backend.enable_steps)


def test_refusals_happen_before_any_motion(rig):
    backend, hand, root = rig
    arming.write(root, True)
    with pytest.raises(ValueError, match='outside the joint limits'):
        call(backend, 'wuji_move_joints', joints={'index_S2': 1.0})       # spread is +-40 deg minus 5
    with pytest.raises(ValueError, match='unknown argument'):
        call(backend, 'wuji_move_joints', joints={'index_S1': 0.1}, kp=5.0)   # gains are not arguments
    with pytest.raises(ValueError, match='per call'):
        call(backend, 'wuji_move_joints', joints={'index_S3': 1.9})
    with pytest.raises(ValueError, match='both fingers and joints'):
        call(backend, 'wuji_move_joints', fingers={'index': {'preset': 'open'}}, joints={'index_S1': 0.1})
    assert hand.commands == 0


def test_check_resolves_targets_without_arming_or_moving(rig):
    backend, hand, root = rig
    value, _ = call(backend, 'wuji_check', fingers={'thumb': {'positions': [0.5, 0, 0.3, 0.3]}})
    assert value['accepted'] is True and value['armed'] is False
    assert value['targets']['thumb'] == [0.5, 0.0, 0.3, 0.3] and value['largest_step_rad'] == pytest.approx(0.5)
    refused, _ = call(backend, 'wuji_check', joints={'thumb_S1': 3.0})
    assert refused['accepted'] is False and 'thumb_S1' in refused['reason']
    assert hand.enabled is False


def test_stop_on_contact_grasps_and_keeps_pressing(rig):
    backend, hand, root = rig
    arming.write(root, True)
    close = {'positions': [1.2, 0.0, 1.2, 1.0]}
    value, _ = call(backend, 'wuji_move_joints', fingers={'index': close, 'middle': close}, stop_on_contact=True)
    assert set(value['contact']) == {'index', 'middle'}
    assert value['joints']['index'][0] == pytest.approx(0.6, abs=0.02)
    assert set(value['in_contact']) == {'index', 'middle'}             # still pressing after the call
    assert value['in_contact']['index']['effort_a'] == pytest.approx(0.5)


def test_an_unexpected_block_is_retargeted_where_it_stopped(rig):
    backend, hand, root = rig
    arming.write(root, True)
    value, _ = call(backend, 'wuji_move_joints', joints={'index_S1': 1.0})
    assert value['settled'] is False and 'index_S1' in value['blocked_rad'] and 'warning' in value
    assert value['setpoint']['index'][0] == pytest.approx(0.6, abs=0.02)   # no longer pushing towards 1.0
    assert 'index' not in value['in_contact']


def test_disarming_mid_motion_stops_and_holds(rig):
    backend, hand, root = rig
    arming.write(root, True)
    call(backend, 'wuji_move_joints', joints={'ring_S1': 0.0})

    def disarm():
        time.sleep(0.3)
        arming.write(root, False)
    threading.Thread(target=disarm).start()
    with pytest.raises(MotionStopped, match='disarmed') as stopped:
        call(backend, 'wuji_move_joints', joints={'ring_S1': 1.4}, speed_radps=1.0)
    assert stopped.value.handled_stop is True and 'joints' in stopped.value.robot_state
    held = hand.setpoint()[12]
    time.sleep(0.3)
    assert 0.0 < held < 1.0 and hand.setpoint()[12] == held and hand.enabled


def test_a_joint_fault_disarms_and_switches_the_joints_off_until_the_operator_rearms(rig):
    backend, hand, root = rig
    arming.write(root, True)
    call(backend, 'wuji_move_joints', joints={'ring_S1': 0.3})
    hand.errors = {9: 'overcurrent'}
    with pytest.raises(PermissionError, match='middle_S2: overcurrent'):
        call(backend, 'wuji_move_joints', joints={'ring_S1': 0.0})
    assert hand.enabled is False and arming.read(root)['armed'] is False
    assert backend.status()['safety']['fault']['what'].startswith('joint errors')
    hand.errors = {}
    with pytest.raises(PermissionError):
        call(backend, 'wuji_move_joints', joints={'ring_S1': 0.0})      # still disarmed
    time.sleep(0.01)
    arming.write(root, True)                                              # the operator arms again
    value, _ = call(backend, 'wuji_move_joints', joints={'ring_S1': 0.0})
    assert value['settled'] is True and hand.enabled is True


def test_a_fault_during_motion_is_a_handled_stop(rig):
    backend, hand, root = rig
    arming.write(root, True)
    call(backend, 'wuji_move_joints', joints={'pinky_S1': 0.0})

    def fault():
        time.sleep(0.2)
        hand.errors = {17: 'encoder'}
    threading.Thread(target=fault).start()
    with pytest.raises(MotionStopped, match='pinky_S2: encoder') as stopped:
        call(backend, 'wuji_move_joints', joints={'pinky_S1': 1.2}, speed_radps=1.0)
    assert stopped.value.handled_stop is True and hand.enabled is False


def test_hold_is_always_allowed_and_release_stops_pressing(rig):
    backend, hand, root = rig
    value, _ = call(backend, 'wuji_hold')
    assert value['held'] is True and value['enabled'] is False
    arming.write(root, True)
    call(backend, 'wuji_move_joints', fingers={'index': {'positions': [1.2, 0, 1.2, 1.0]}}, stop_on_contact=True)
    arming.write(root, False)
    value, _ = call(backend, 'wuji_hold', release=True)                  # allowed while disarmed
    assert value['released'] is True and 'index' not in value['in_contact']


def test_observe_saves_both_cameras_and_reports_a_stale_one(rig):
    backend, hand, root = rig
    value, images = call(backend, 'wuji_observe')
    assert value['images_in_order'] == ['front', 'side'] and len(images) == 2
    meta = json.loads((backend.frames_root/value['frame_id']/'meta.json').read_text())
    assert set(meta['cameras']) == {'front', 'side'} and set(meta['joints']) == set(JOINT_NAMES)
    backend.cameras['side'].frozen = True
    value, images = call(backend, 'wuji_observe')
    assert len(images) == 1 and 'error' in value['cameras']['side']


def test_rgbd_and_unknown_options_are_refused(tmp_path):
    with pytest.raises(ValueError, match='rgb-only'):
        WujiBackend(configuration(tmp_path/'sessions', observation_profile='rgbd'), hand=SimHand(), cameras={})
    with pytest.raises(ValueError, match='unknown wuji backend options'):
        WujiBackend(configuration(tmp_path/'sessions', observation_profile='rgb-only',
                                  backend_options={'kp_override': 9}), hand=SimHand(), cameras={})


def test_the_watchdog_catches_a_fault_between_calls(tmp_path):
    config = configuration(tmp_path/'sessions', observation_profile='rgb-only',
                           backend_options={'watchdog_hz': 50, 'stream_enabled': False})
    hand = SimHand()
    backend = WujiBackend(config, hand=hand, cameras={})
    try:
        arming.write(config.root, True)
        call(backend, 'wuji_move_joints', joints={'index_S1': 0.1})
        hand.errors = {0: 'encoder'}
        deadline = time.time() + 2
        while hand.enabled and time.time() < deadline:
            time.sleep(0.02)
        assert hand.enabled is False and arming.read(config.root)['armed'] is False
    finally:
        backend.close()


def test_the_registry_builds_a_simulated_wuji_session(tmp_path):
    from services.backends import make_backend
    config = configuration(tmp_path/'sessions', robot='wuji', observation_profile='rgb-only',
                           backend_options={'simulate': True, 'stream_enabled': False, 'watchdog_hz': 0,
                                            'cameras': [{'name': 'front', 'device': 'sim'}]})
    backend = make_backend(config)
    try:
        assert {t['name'] for t in backend.tools()} == {'wuji_status', 'wuji_observe', 'wuji_move_joints',
                                                        'wuji_check', 'wuji_stream', 'wuji_hold'}
        assert np.allclose(backend._snapshot().q, 0.0)
    finally:
        backend.close()