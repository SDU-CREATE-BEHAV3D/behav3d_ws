"""Continuous extrusion follows polyline execution, never approach or planning."""
from contextlib import contextmanager
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import pytest
from geometry_msgs.msg import PoseStamped
from rclpy.task import Future

from behav3d_orchestrator.polyline_motion_sequence import PolylineMotionSequenceNode, SRC_CONFIG_PATH


def run_print(*, execute=True, enabled=True, failure=None, pause=False, stop_during_wait=False, **overrides):
    cfg = PolylineMotionSequenceNode._load_source_config(SRC_CONFIG_PATH)
    cfg.update(print_polyline=enabled, extruder_speed=2000, execute_motion=execute,
               home_before=True, home_after=True, publish_markers=False,
               orientation_mode='fixed', speed_control_mode='pilz_native',
               target_speed_mm_s=10.0, preview_start_mode='planned',
               retime_constant_tcp_speed=False, z_hop_mm=0.0,
               retract_steps=0, wait_before_print=0.0)
    cfg.update(overrides)
    events = []
    depth = [0]
    def command(kind):
        return lambda *a, **k: (kind, k)
    motion = NS(**{kind: command(kind) for kind in ('home','goto','plan','exec','setLIN','setSpd','setAcc','setEef')})
    motion._planned_jt = NS(joint_names=['joint'], points=[NS(positions=[0.0])])
    extruder = NS(setExtruder=lambda on, **kwargs: ('on' if on else 'queued_off', kwargs),
                  print_steps=lambda **kwargs: ('retract' if kwargs['reverse'] else 'compensate', kwargs))
    def run_sync(item, **kwargs):
        kind, payload = item
        if kind in ('on','exec') and enabled and execute:
            assert depth[0] == 1
        events.append((kind, payload))
        if kind == 'get_pose':
            return {'ok': True, 'pose': PoseStamped()}
        if failure == 'timeout' and kind == 'exec':
            raise TimeoutError('motion queue remains busy')
        if failure == kind:
            return {'ok': False, 'error': f'{kind} failed'}
        if kind in ('compensate','retract'):
            accepted = payload['steps'] - (1 if failure == 'short_steps' else 0)
            return {'ok': True, 'metrics': {'accepted_steps': accepted}}
        return {'ok': True}
    @contextmanager
    def defer_pause():
        depth[0] += 1
        try:
            yield
        finally:
            depth[0] -= 1
    node = object.__new__(PolylineMotionSequenceNode)
    poses = [PoseStamped(),PoseStamped()]
    node.session = NS(motion=motion, extruder=extruder, run_sync=run_sync,
                      parse_yaml_polylines=lambda **kw: [NS(index=i,poses=poses) for i in range(2)],
                      wait_if_paused=lambda *a: not pause, defer_pause=defer_pause)
    def wait(seconds):
        assert not node._extrusion_requested
        events.append(('wait', seconds))
        return stop_during_wait
    node.session.wait_for_stop = wait
    node.session.camera = NS(get_pose=command('get_pose'))
    logger = Mock()
    node.get_parameter = lambda name: NS(value=cfg[name])
    node.get_logger = lambda: logger
    node._plan_virtual_polyline = Mock(return_value={'ok': True})
    def stop():
        events.append(('off',{}))
        if failure == 'off' and any(kind=='on' for kind,_ in events):
            raise RuntimeError('OFF not acknowledged')
        node._extrusion_requested = False
    node._stop_extruder = stop
    with patch('behav3d_orchestrator.polyline_motion_sequence.rclpy.shutdown'):
        node._run()
    return events,logger


def test_extruder_wraps_each_polyline_and_is_off_during_travel_and_home():
    events,logger = run_print()
    kinds = [kind for kind,_ in events]
    assert [kind for kind in kinds if kind in ('home','goto','on','exec','off')] == [
        'off','home','goto','on','exec','off','goto','on','exec','off','home']
    for kind,payload in events:
        if kind=='on':
            assert payload['speed']==2000 and payload['reverse'] is False
    logger.error.assert_not_called()


@pytest.mark.parametrize('failure',['on','exec','timeout'])
def test_off_follows_failed_start_execution_or_timeout(failure):
    events,_ = run_print(failure=failure)
    kinds = [kind for kind,_ in events]
    for i,kind in enumerate(kinds):
        if kind=='on':
            if failure=='on':
                assert kinds[i+1]=='off'
            else:
                assert kinds[i+1:i+3]==['exec','off']
    if failure=='on':
        assert 'exec' not in kinds
    if failure=='timeout':
        assert kinds.count('goto')==1


def test_unconfirmed_off_aborts_before_next_travel_or_home():
    events,logger = run_print(failure='off')
    kinds=[kind for kind,_ in events]
    assert kinds.count('goto')==1 and kinds.count('home')==1
    assert kinds[-2:]==['off','off']  # Finally retries shutdown, never starts another polyline.
    assert 'OFF' in logger.error.call_args.args[0]


def test_failed_planning_never_turns_on_extruder():
    events,_=run_print(failure='plan')
    assert not any(kind in ('on','exec') for kind,_ in events)


def test_hop_travels_are_off_and_descent_is_vertical_lin():
    events,logger=run_print(z_hop_mm=20.0, start_motion='PTP')
    kinds=[kind for kind,_ in events]
    assert [kind for kind in kinds if kind in ('goto','on','exec','off')] == [
        'off','goto','on','exec','off','goto','goto','goto','on','exec','off']
    travels=[data for kind,data in events if kind=='goto']
    assert [p['pose'].pose.position.z for p in travels]==[0.0,0.02,0.02,0.0]
    assert [p['motion'] for p in travels]==['PTP','LIN','LIN','LIN']
    logger.error.assert_not_called()


def test_preview_does_not_execute_hop():
    events,logger=run_print(execute=False,z_hop_mm=20.0)
    assert not any(kind in ('goto','on','off','exec','get_pose') for kind,_ in events)
    logger.error.assert_not_called()


@pytest.mark.parametrize('execute,enabled',[(False,True),(True,False)])
def test_preview_and_motion_only_do_not_touch_extruder(execute,enabled):
    events,logger=run_print(execute=execute,enabled=enabled)
    assert not any(kind in ('on','off','queued_off','compensate','retract') for kind,_ in events)
    logger.error.assert_not_called()


def test_pause_before_print_does_not_turn_on_extruder():
    events,_=run_print(pause=True)
    assert not any(kind in ('on','exec') for kind,_ in events)


@pytest.mark.parametrize('overrides',[
    {'move_to_polyline_start':False},{'extruder_speed':0},{'extruder_speed':65536},
    {'retract_steps':-1},{'retract_steps':4294967296},
    {'retract_steps':4000,'retract_speed':0},{'retract_steps':4000,'retract_speed':65536},
    {'wait_before_print':-0.1},{'wait_before_print':float('nan')}])
def test_invalid_print_settings_fail_before_motion(overrides):
    events,logger=run_print(**overrides)
    assert events==[]
    logger.error.assert_called_once()


@pytest.mark.parametrize('success',[True,False])
def test_stop_uses_direct_service_without_waiting_for_motion_queue(success):
    node=object.__new__(PolylineMotionSequenceNode)
    node._extrusion_requested=True
    node.session=NS(run_sync=Mock(side_effect=AssertionError('motion queue is busy')))
    reply=Future();reply.set_result(NS(success=success,message='OFF failed'))
    node._extruder_stop_client=Mock()
    node._extruder_stop_client.wait_for_service.return_value=True
    node._extruder_stop_client.call_async.return_value=reply
    if success:
        node._stop_extruder()
        assert not node._extrusion_requested
    else:
        with pytest.raises(RuntimeError,match='OFF failed'):
            node._stop_extruder()
        assert node._extrusion_requested
    req=node._extruder_stop_client.call_async.call_args.args[0]
    assert req.set_extrude and not req.extrude_on
    assert not req.set_speed and not req.set_reverse
    node.session.run_sync.assert_not_called()


def test_compensation_dwell_print_and_retract_order_for_every_polyline():
    events,logger=run_print(extruder_speed=1600,retract_steps=4000,retract_speed=7000,wait_before_print=0.3)
    selected=[kind for kind,_ in events if kind in ('home','goto','compensate','retract','wait','on','exec','off')]
    assert selected == ['off','home'] + [
        'goto','compensate','off','wait','on','exec','off','retract','off']*2 + ['home']
    for kind,payload in events:
        if kind in ('compensate','retract'):
            assert payload['steps']==4000 and payload['speed']==7000
            assert payload['reverse'] is (kind=='retract')
        elif kind=='on':
            assert payload['speed']==1600 and payload['reverse'] is False
        elif kind=='wait':
            assert payload==0.3
    logger.error.assert_not_called()


@pytest.mark.parametrize('execute,enabled',[(False,True),(True,False)])
def test_retract_and_compensation_are_disabled_in_preview_and_motion_only(execute,enabled):
    events,logger=run_print(execute=execute,enabled=enabled,retract_steps=4000,wait_before_print=0.3)
    assert not any(kind in ('compensate','retract','on','off','wait') for kind,_ in events)
    logger.error.assert_not_called()


@pytest.mark.parametrize('failure',['compensate','short_steps','retract','exec','timeout'])
def test_failed_finite_extrusion_or_motion_aborts_before_travel(failure):
    events,logger=run_print(failure=failure,retract_steps=4000,wait_before_print=0.3)
    kinds=[kind for kind,_ in events]
    assert kinds.count('goto')==1 and kinds.count('home')==1
    assert kinds[-1]=='off'
    if failure in ('compensate','short_steps'):
        assert not any(k in kinds for k in ('wait','on','exec','retract'))
    if failure in ('exec','timeout'):
        assert 'retract' not in kinds
    logger.error.assert_called()


def test_stop_during_dwell_never_starts_printing_or_retract():
    events,logger=run_print(retract_steps=4000,wait_before_print=0.3,stop_during_wait=True)
    kinds=[kind for kind,_ in events]
    assert kinds[-2:]==['off','wait']
    assert not any(kind in kinds for kind in ('on','exec','retract'))
    assert kinds.count('goto')==1
    logger.error.assert_not_called()
