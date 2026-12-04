"""Stop acceptance races, command gating and Z-hop geometry without hardware."""
import threading
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import pytest
from geometry_msgs.msg import PoseStamped
from trajectory_msgs.msg import JointTrajectory
from rclpy.task import Future
from behav3d_commands.command import Command
from behav3d_commands.queue import QueueItem
from behav3d_commands.motion_commands.motion_commands import MotionCommands
from behav3d_commands.print_commands.extruder_commands import ExtruderCommands
from behav3d_orchestrator.src.polyline_session import PolylineSession
from behav3d_orchestrator.polyline_motion_sequence import PolylineMotionSequenceNode, _shutdown_polyline


def motion_fixture():
    motion=object.__new__(MotionCommands)
    motion._exec_lock=threading.RLock()
    motion._exec_stopping=False
    motion._exec_state_unknown=False
    motion._pending_exec=set()
    motion._active_exec={}
    motion._node=NS(get_logger=lambda:Mock())
    sent=Future();result=Future();canceled=Future()
    canceled.set_result(NS(goals_canceling=[object()]))
    handle=NS(accepted=True,get_result_async=Mock(return_value=result),cancel_goal_async=Mock(return_value=canceled))
    motion._ctrl=Mock()
    motion._ctrl.wait_for_server.return_value=True
    motion._ctrl.send_goal_async.return_value=sent
    return motion,sent,result,handle


@pytest.mark.parametrize('late_accept',[False,True])
def test_stop_cancels_owned_goal_even_if_acceptance_arrives_late(late_accept):
    motion,sent,result,handle=motion_fixture()
    motion.exec_follow_traj(JointTrajectory(),cmd=Mock())
    if not late_accept:
        sent.set_result(handle)
    motion.request_stop()
    assert not motion.motion_stopped
    if late_accept:
        sent.set_result(handle)
    handle.cancel_goal_async.assert_called_once()
    assert not motion.motion_stopped  # Acceptance of cancellation is not completion.
    result.set_result(NS(result=NS(error_code=-1)))
    assert motion.motion_stopped
    motion.exec_follow_traj(JointTrajectory(),cmd=Mock())
    assert motion._ctrl.send_goal_async.call_count==1


@pytest.mark.parametrize('kind,payload',[
    ('goto',{}),('exec_motion',{}),('set_extruder',{'on':True}),('print_steps',{'steps':4000})])
def test_stopped_session_rejects_new_motion_and_extrusion(kind,payload):
    session=object.__new__(PolylineSession)
    session._stop=threading.Event()
    session._dispatch_lock=threading.RLock()
    session.motion=Mock();session.extruder=Mock();session._router=Mock()
    session.request_stop()
    done=Mock();finish=Mock()
    session._execute_item(QueueItem(kind,payload,on_done=done),finish)
    assert done.call_args.args[0]['ok'] is False
    finish.assert_called_once()
    session._router.dispatch.assert_not_called()
    with pytest.raises(InterruptedError):
        session.run_sync(QueueItem(kind,payload))


def test_stopped_session_still_allows_off():
    session=object.__new__(PolylineSession)
    session._stop=threading.Event();session._stop.set()
    session._dispatch_lock=threading.RLock();session._router=Mock()
    session._execute_item(QueueItem('set_extruder',{'on':False}),Mock())
    session._router.dispatch.assert_called_once()


def test_shutdown_spins_until_extruder_and_goal_results_arrive():
    off=Future();finished=threading.Event();logger=Mock()
    motion=NS(motion_stopped=False)
    steps=NS(steps_stopped=False)
    node=NS(session=NS(request_stop=Mock(),motion=motion,extruder=steps),get_parameter=lambda k:NS(value=True),
            _extruder_stop_client=Mock(),_request_extruder_off=Mock(return_value=off),
            _finished=finished,_extrusion_requested=True,get_logger=lambda:logger)
    ticks=[]
    def spin(**kwargs):
        ticks.append(1)
        if len(ticks)==1:
            off.set_result(NS(success=True));motion.motion_stopped=True;finished.set()
        if len(ticks)==2:
            steps.steps_stopped=True
    with patch('behav3d_orchestrator.polyline_motion_sequence.rclpy.ok',return_value=True):
        _shutdown_polyline(node,NS(spin_once=spin))
    assert len(ticks)==2 and not node._extrusion_requested
    node.session.request_stop.assert_called_once()
    logger.error.assert_not_called()


def test_hop_uses_clearance_above_both_endpoints_without_changing_them():
    current=PoseStamped();current.pose.position.x=.1;current.pose.position.z=.2
    target=PoseStamped();target.pose.position.x=.3;target.pose.position.z=.23
    node=object.__new__(PolylineMotionSequenceNode);node._extrusion_requested=False
    travels=[]
    def run(item,**kwargs):
        if item=='pose':return {'ok':True,'pose':current}
        travels.append(item);return {'ok':True}
    node.session=NS(camera=NS(get_pose=lambda **k:'pose'),motion=NS(goto=lambda **k:k),run_sync=run)
    node._z_hop(target,eef_link='tcp',frame_id='world',z_hop_mm=20,vel_scale=.1,accel_scale=.1,timeout_s=None)
    assert [p['pose'].pose.position.z for p in travels]==[.25,.25]
    assert [p['pose'].pose.position.x for p in travels]==[.1,.3]
    assert current.pose.position.z==.2 and target.pose.position.z==.23


@pytest.mark.parametrize('late_accept',[False,True])
def test_stop_cancels_step_goal_and_waits_for_completion(late_accept):
    extruder=object.__new__(ExtruderCommands)
    extruder._steps_lock=threading.RLock()
    extruder._steps_stopping=False;extruder._steps_unknown=False
    extruder._pending_steps=set();extruder._active_steps={}
    extruder._node=NS(get_logger=lambda:Mock())
    sent=Future();result=Future();canceled=Future()
    canceled.set_result(NS(goals_canceling=[object()]))
    handle=NS(accepted=True,get_result_async=Mock(return_value=result),cancel_goal_async=Mock(return_value=canceled))
    extruder._print_steps_ac=Mock()
    extruder._print_steps_ac.wait_for_server.return_value=True
    extruder._print_steps_ac.send_goal_async.return_value=sent
    payload={'steps':4000,'speed':7000,'reverse':True}
    extruder._handle_print_steps(payload,Mock())
    if not late_accept:
        sent.set_result(handle)
    extruder.request_steps_stop()
    assert not extruder.steps_stopped
    if late_accept:
        sent.set_result(handle)
    handle.cancel_goal_async.assert_called_once()
    assert not extruder.steps_stopped
    result.set_result(NS(status=5,result=NS(success=False,accepted_steps=0,reason='canceled')))
    assert extruder.steps_stopped
    extruder._handle_print_steps(payload,Mock())
    assert extruder._print_steps_ac.send_goal_async.call_count==1


def test_stop_interrupts_the_preprint_dwell():
    session=object.__new__(PolylineSession)
    session._stop=threading.Event()
    session._dispatch_lock=threading.RLock()
    session.motion=Mock();session.extruder=Mock()
    session.request_stop()
    assert session.wait_for_stop(60)
    session.extruder.request_steps_stop.assert_called_once()
