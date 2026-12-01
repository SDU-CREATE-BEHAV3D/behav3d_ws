"""Read source config at startup without starting motion or connecting to a robot."""
from unittest.mock import Mock

import pytest
from rclpy.context import Context
from rclpy.node import Node
from rclpy.parameter import Parameter
import yaml

from behav3d_orchestrator import polyline_motion_sequence as sequence


@pytest.fixture
def make_node(monkeypatch):
    context = Context()
    context.init(args=[], domain_id=97)
    nodes = []
    overrides = []
    original_init = Node.__init__

    def initialize(node, name):
        original_init(node, name, context=context, parameter_overrides=overrides,
                      use_global_arguments=False, enable_rosout=False,
                      start_parameter_services=False)
        nodes.append(node)

    monkeypatch.setattr(Node, '__init__', initialize)
    monkeypatch.setattr(sequence, 'PolylineSession', Mock())
    monkeypatch.setattr(sequence.threading.Thread, 'start', Mock())

    def create(path=None, **values):
        overrides.clear()
        if path is not None:
            overrides.append(Parameter('config_path', value=str(path)))
        overrides.extend(Parameter(name, value=value) for name, value in values.items())
        return sequence.PolylineMotionSequenceNode()

    yield create
    for node in nodes:
        node.destroy_node()
    context.shutdown()


def write_config(path, **values):
    path.write_text(yaml.safe_dump({'polyline_motion_sequence': {'ros__parameters': values}}))


def test_default_config_is_the_current_src_file(make_node):
    node = make_node()
    expected = sequence.PolylineMotionSequenceNode._load_source_config(sequence.SRC_CONFIG_PATH)
    assert node.get_parameter('config_path').value == sequence.SRC_CONFIG_PATH
    assert node.get_parameter('yaml_path').value == expected['yaml_path']
    assert node.get_parameter('target_speed_mm_s').value == expected['target_speed_mm_s']


def test_source_edits_are_read_on_next_launch_without_affecting_current_run(make_node, tmp_path):
    config = tmp_path / 'runtime.yaml'
    write_config(config, target_speed_mm_s=5.0, yaml_path='/first.yaml')
    first = make_node(config)
    write_config(config, target_speed_mm_s=9.0, yaml_path='/second.yaml')
    second = make_node(config)
    assert first.get_parameter('target_speed_mm_s').value == 5.0
    assert second.get_parameter('target_speed_mm_s').value == 9.0
    assert second.get_parameter('yaml_path').value == '/second.yaml'


def test_explicit_ros_overrides_win_and_integer_yaml_speed_remains_double(make_node, tmp_path):
    config = tmp_path / 'runtime.yaml'
    write_config(config, execute_motion=True, target_speed_mm_s=10)
    node = make_node(config, execute_motion=False, target_speed_mm_s=7.5)
    assert node.get_parameter('execute_motion').value is False
    assert node.get_parameter('target_speed_mm_s').value == 7.5


def test_invalid_boolean_aborts_before_creating_motion_session(make_node, tmp_path):
    config = tmp_path / 'runtime.yaml'
    write_config(config, execute_motion='false')
    with pytest.raises(ValueError, match="execute_motion.*bool"):
        make_node(config)
    sequence.PolylineSession.assert_not_called()


@pytest.mark.parametrize('content', ['[]', 'polyline_motion_sequence: {}', 'ros__parameters: {}'])
def test_empty_or_invalid_config_is_rejected(tmp_path, content):
    config = tmp_path / 'bad.yaml'
    config.write_text(content)
    with pytest.raises(ValueError, match='ros__parameters'):
        sequence.PolylineMotionSequenceNode._load_source_config(config)
