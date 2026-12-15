"""Periodic faults through real print loops with fake command replies."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest
import rclpy
import yaml

from behav3d_orchestrator.print_yaml_periodic_fault_and_scan_sequence import PrintYamlPeriodicFaultAndScanSequenceNode
from behav3d_orchestrator.src.control_session import ControlAwareSession
from behav3d_orchestrator.src.periodic_fault_session import PeriodicFaultSession
from behav3d_orchestrator.src.print_session import PrintSession
from behav3d_orchestrator.src.yaml_session import TargetSegment
from test_bead_execution import FakePrintSession, pose


@pytest.fixture
def session(tmp_path, monkeypatch):
    monkeypatch.setattr(ControlAwareSession, 'run_sync',
                        lambda obj, item, timeout_s=None: obj.execute(item, timeout_s))
    result = FakePrintSession(tmp_path)
    result.fault_session = PeriodicFaultSession()
    return result


def configure(session, n=5, pct=25):
    session.fault_session.configure(dict(fault_every_n_beads=n, extrusion_reduction_pct=pct),
                                    config_path='unused.yaml', frame_id='world')


def print_beads(session, count, mode='dots', before_target=None, nominal=100):
    common = dict(steps_per_mm3=2, before_target=before_target)
    if mode == 'dots':
        return session.run_print_dots_targets(targets=[pose() for _ in range(count)],
            dot_steps=nominal, post_dot_retract_steps=20, post_dot_retract_speed=100,
            dwell_s=0, **common)
    return session.run_print_segments(segments=[TargetSegment(i, pose(z=.48), pose()) for i in range(count)],
        segment_steps=nominal, steps_per_second=60, post_segment_retract_steps=20,
        post_segment_retract_speed=100, post_segment_wait_s=0, **common)


def attempts(session):
    return PrintSession.load_print_manifest(session._print_manifest_root)['cycles'][session.bead_cycle]['attempted_beads']


@pytest.mark.parametrize('mode', ['dots', 'segments'])
@pytest.mark.parametrize('n,pct', [(5, 25), (1, 25), (0, 25), (5, 0), (5, 100)])
def test_schedule_and_net_accounting_span_batches(session, tmp_path, mode, n, pct):
    configure(session, n, pct)
    rows = []
    for cycle, count in enumerate([7, 5]):
        session.configure_bead_logging(tmp_path, f'periodic/cycle_{cycle:04d}')
        result = print_beads(session, count, mode)
        assert result['ok']
        rows.extend(attempts(session))
        configure(session, n, pct)  # Runtime refresh must not reset the counter.
    assert [r['fault_bead_number'] for r in rows] == list(range(1, 13))
    for number, row in enumerate(rows, 1):
        selected = bool(n and number % n == 0)
        net = 100 - pct if selected else 100
        retract = 20 if net else 0
        assert row['fault_selected'] == selected
        assert row['fault_reduction_pct'] == (pct if selected else 0)
        assert row['nominal_net_steps'] == 100
        assert row['requested_net_steps'] == row['accepted_net_steps'] == net
        assert row['commanded_forward_steps'] == row['accepted_forward_steps'] == net + retract
        assert row['commanded_retract_steps'] == row['accepted_retract_steps'] == retract
        assert row['volume_mm3'] == net / 2
        assert row['status'] == ('success' if net else 'not_extruded')
    # Zero-step suppression is completed locally and never sent to hardware.
    assert all(c.payload['steps'] > 0 for c in session.commands if c.kind == 'print_steps')


@pytest.mark.parametrize('mode', ['dots', 'segments'])
def test_canceled_prompts_do_not_consume_prepared_beads(session, mode):
    configure(session, 3)
    result = print_beads(session, 5, mode, before_target=lambda i: i < 2)
    assert result['stopped_by_user']
    assert session.fault_session.bead_count == 2
    print_beads(session, 3, mode, before_target=lambda i: False)
    assert session.fault_session.bead_count == 2
    print_beads(session, 1, mode)
    assert attempts(session)[-1]['fault_bead_number'] == 3
    assert attempts(session)[-1]['accepted_net_steps'] == 75


def test_reloaded_interval_percentage_and_rounding_keep_global_ordinal(session):
    configure(session, 5)
    print_beads(session, 2)
    configure(session, 3, 25)
    print_beads(session, 1, nominal=19002)
    assert attempts(session)[-1]['requested_net_steps'] == 14252
    configure(session, 1, 50)
    print_beads(session, 1)
    assert attempts(session)[-1]['fault_bead_number'] == 4
    assert attempts(session)[-1]['accepted_net_steps'] == 50


def test_failed_motion_counts_as_an_attempt_without_shifting_schedule(session):
    configure(session, 2)
    session.failure = lambda item: dict(ok=False, error='unreachable') if item.kind == 'goto' else None
    print_beads(session, 1)
    assert attempts(session)[0]['status'] == 'not_extruded'
    session.failure = None
    print_beads(session, 1)
    assert attempts(session)[1]['fault_bead_number'] == 2
    assert attempts(session)[1]['accepted_net_steps'] == 75


def test_missing_extrusion_reply_keeps_actual_net_unknown(session):
    configure(session, 1)
    session.failure = lambda item: dict(ok=False, error='lost reply') if item.kind == 'print_steps' else None
    print_beads(session, 1)
    row = attempts(session)[0]
    assert row['fault_selected'] and row['requested_net_steps'] == 75
    assert row['accepted_net_steps'] is None and row['volume_mm3'] is None


@pytest.mark.parametrize('mode', ['dots', 'segments'])
def test_continuation_keeps_original_fault_positions_and_manifest_numbers(session, tmp_path, mode):
    cfg = dict(fault_every_n_beads=5, extrusion_reduction_pct=100,
               fault_initial_bead_count=162)
    session.fault_session.configure(cfg, config_path='', frame_id='world')
    rows = []
    for cycle, count in enumerate([10, 3]):
        session.configure_bead_logging(tmp_path, f'resume/cycle_{cycle:04d}')
        assert print_beads(session, count, mode)['ok']
        rows.extend(attempts(session))
        session.fault_session.configure(cfg, config_path='', frame_id='world')
    assert [r['fault_bead_number'] for r in rows] == list(range(163, 176))
    assert [r['fault_bead_number'] for r in rows if r['fault_selected']] == [165, 170, 175]
    for row in rows:
        net = 0 if row['fault_selected'] else 100
        assert row['requested_net_steps'] == row['accepted_net_steps'] == net
        assert row['accepted_retract_steps'] == (20 if net else 0)
    assert session.fault_session.bead_count == 175


@pytest.mark.parametrize('value', [-1, True, 2.5, None, float('inf'), 'bad'])
def test_invalid_continuation_offset_preserves_running_state(session, value):
    configure(session)
    print_beads(session, 1)
    with pytest.raises(ValueError, match='fault_initial_bead_count'):
        session.fault_session.configure(dict(fault_every_n_beads=2, extrusion_reduction_pct=100,
            fault_initial_bead_count=value), config_path='', frame_id='world')
    assert (session.fault_session.bead_count, session.fault_session.every_n,
            session.fault_session.reduction_pct) == (1, 5, 25)


@pytest.mark.parametrize('key,value', [
    ('fault_every_n_beads', -1), ('fault_every_n_beads', 2.5),
    ('fault_every_n_beads', True), ('fault_every_n_beads', None),
    ('fault_every_n_beads', float('inf')), ('fault_every_n_beads', float('nan')),
    ('fault_every_n_beads', 'abc'), ('extrusion_reduction_pct', -1),
    ('extrusion_reduction_pct', 101), ('extrusion_reduction_pct', float('nan')),
])
def test_invalid_configuration_is_rejected_without_losing_schedule(session, key, value):
    configure(session)
    print_beads(session, 1)
    cfg = dict(fault_every_n_beads=5, extrusion_reduction_pct=25)
    cfg[key] = value
    with pytest.raises(ValueError):
        session.fault_session.configure(cfg, config_path='', frame_id='world')
    assert (session.fault_session.bead_count, session.fault_session.every_n,
            session.fault_session.reduction_pct) == (1, 5, 25)


@pytest.mark.parametrize('mode', ['dots', 'segments'])
@pytest.mark.parametrize('volume_override', [False, True])
def test_offline_sequence_scans_and_reloads_periodic_settings_without_editing_targets(
        session, tmp_path, monkeypatch, mode, volume_override):
    cls = PrintYamlPeriodicFaultAndScanSequenceNode
    name = cls.sequence_name
    cfg = yaml.safe_load((Path(__file__).parents[1] / 'config' / cls.config_filename).read_text())[name]['ros__parameters']
    source = tmp_path / 'targets.yaml'
    targets = []
    for i in range(8):
        endpoint = dict(plane='O(500,500,500) Z(0,0,1)')
        row = dict(index=100 + i, plane_type='E' if i % 2 else 'N')
        row.update(start=dict(plane='O(500,500,480) Z(0,0,1)'), end=endpoint) if mode == 'segments' else row.update(endpoint)
        if volume_override:
            row['volume_mm3'] = 60
        targets.append(row)
    source.write_text(yaml.safe_dump({'segments' if mode == 'segments' else 'targets': targets}))
    original = source.read_bytes()
    cfg.update(yaml_path=str(source), points_per_cycle=3, fault_every_n_beads=5,
               extrusion_reduction_pct=25, home_before=False, home_after=False,
               prompt_before_print=False, print_mode=mode, extrusion_steps_per_mm3=2,
               dot_steps_n=100, dot_steps_e=80, segment_steps=100,
               post_dot_retract_steps=20, post_segment_retract_steps=20,
               segment_steps_per_second=60, dwell_s=0, post_segment_wait_s=0)
    config = tmp_path / cls.config_filename

    def save():
        config.write_text(yaml.safe_dump({name: {'ros__parameters': cfg}}))

    save()
    node = object.__new__(cls)
    node.print_session = session
    node.fault_session = None
    node._loaded_segments = []
    node._default_config_path = lambda: str(config)
    node.get_name = lambda: name
    errors = []
    node.get_logger = lambda: SimpleNamespace(info=lambda *a: None, warn=lambda *a: None, error=errors.append)
    node._publish_yaml_targets = lambda *a, **k: None
    node.create_publisher = lambda *a, **k: pytest.fail('Periodic faults must not publish a region')
    scans = []

    def scan(**kwargs):
        scans.append(kwargs)
        if len(scans) == 1:
            cfg.update(fault_every_n_beads=4, extrusion_reduction_pct=50)
            save()
        return True

    node._run_scan_cycle = scan
    monkeypatch.setattr(PrintSession, 'active_session_path', lambda self: tmp_path)
    with patch.object(rclpy, 'ok', return_value=True), patch.object(rclpy, 'shutdown'):
        node._run()
    assert errors == []
    assert len(scans) == 3
    assert source.read_bytes() == original
    rows = [r for c in PrintSession.load_print_manifest(tmp_path)['cycles'].values() for r in c['attempted_beads']]
    assert [r['fault_bead_number'] for r in rows] == list(range(1, 9))
    assert [r['index'] for r in rows] == list(range(100, 108))
    for i, row in enumerate(rows, 1):
        nominal = 120 if volume_override else 100 if mode == 'segments' or i % 2 else 80
        expected = nominal // 2 if i in (4, 8) else nominal
        assert row['nominal_net_steps'] == nominal
        assert row['requested_net_steps'] == row['accepted_net_steps'] == expected
