"""Exercise real ROS timers in a private domain, without hardware clients."""
import time
from unittest.mock import Mock

import pytest
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from behav3d_commands.command import Command
from behav3d_commands.timers import call_later
from behav3d_commands.util_commands.util_commands import UtilCommands
from behav3d_commands.print_commands.extruder_commands import ExtruderCommands


@pytest.fixture
def runtime():
    context = Context()
    context.init(args=[], domain_id=97)
    node = Node('timer_lifetime_test', context=context, enable_rosout=False,
                start_parameter_services=False)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    def drain(done):
        deadline = time.monotonic() + 2
        while not done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
        assert done()
    yield node, executor, drain
    executor.shutdown()
    node.destroy_node()
    context.shutdown()


def command():
    return Command('wait', Mock(), Mock())


def test_many_waits_release_timers_and_complete_once(runtime):
    node, _, drain = runtime
    util = object.__new__(UtilCommands)
    util._node = node
    for _ in range(150):
        cmd = command()
        util._handle_wait({'secs': 0.0001}, cmd)
        drain(lambda: cmd.on_done.called)
        assert list(node.timers) == []
        cmd.on_done.assert_called_once()
        cmd.queue_finish_callback.assert_called_once()
        result = cmd.on_done.call_args.args[0]
        assert result['ok'] and result['metrics'] == {'secs': 0.0001}


def test_zero_wait_is_immediate_without_a_timer(runtime):
    node, _, _ = runtime
    util = object.__new__(UtilCommands); util._node = node
    cmd = command()
    util._handle_wait({'secs': 0.0}, cmd)
    cmd.on_done.assert_called_once()
    assert list(node.timers) == []


@pytest.mark.parametrize('outcome', ['success', 'timeout', 'exception'])
def test_wait_until_cleans_up_every_completion_path(runtime, outcome):
    node, _, drain = runtime
    util = object.__new__(UtilCommands); util._node = node
    predicate = Mock(return_value=outcome == 'success')
    if outcome == 'exception':
        predicate.side_effect = ValueError('bad predicate')
    cmd = command()
    util._handle_wait_until({'predicate': predicate, 'period_s': 0.0001,
                             'timeout_s': 0.0 if outcome == 'timeout' else None}, cmd)
    drain(lambda: cmd.on_done.called)
    assert list(node.timers) == []
    cmd.on_done.assert_called_once()
    cmd.queue_finish_callback.assert_called_once()
    assert cmd.on_done.call_args.args[0]['ok'] is (outcome == 'success')


@pytest.mark.parametrize('kind', ['time', 'steps'])
def test_delayed_extrusion_releases_timer_before_dispatch(runtime, kind):
    node, _, drain = runtime
    extruder = object.__new__(ExtruderCommands); extruder._node = node
    def dispatch(payload, cmd):
        assert list(node.timers) == []
        cmd.finish_flag(ok=True, phase='exec', metrics={'accepted_steps': 4000})
    handler = Mock(side_effect=dispatch)
    setattr(extruder, '_handle_print_' + kind, handler)
    payload = {'offset_s': 0.0001, 'steps': 4000, 'speed': 6000, 'reverse': True}
    cmd = command()
    getattr(extruder, '_handle_print_' + kind + '_delayed')(payload, cmd)
    drain(lambda: handler.called)
    handler.assert_called_once_with(payload, cmd)
    cmd.on_done.assert_called_once()
    assert list(node.timers) == []


def test_callback_error_does_not_retain_timer(runtime):
    node, executor, _ = runtime
    callback = Mock(side_effect=ValueError('callback failure'))
    call_later(node, 0.0001, callback)
    with pytest.raises(ValueError, match='callback failure'):
        while not callback.called:
            executor.spin_once(timeout_sec=0.01)
    assert list(node.timers) == []
