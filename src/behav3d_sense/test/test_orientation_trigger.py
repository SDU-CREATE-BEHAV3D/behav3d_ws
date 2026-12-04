"""Same-scan insertion state, cache bounds and overwritten-scan handling."""
import json
from pathlib import Path
import os

import pytest

from behav3d_sense.orientation_trigger import OrientationUpdateTrigger


def state(scan, active=True):
    return dict(scan_mesh=str(scan), orientation_update_active=active,
                coordinate_units='m', frame_id='ur20_base_link')


def test_rejects_malformed_flags_and_nonmetric_states(tmp_path):
    scan = tmp_path / 'scan.ply'
    scan.write_text('mesh')
    trigger = OrientationUpdateTrigger()
    for bad in ('false', 1, None):
        with pytest.raises(ValueError):
            trigger.observe(state(scan, bad))
    with pytest.raises(ValueError):
        trigger.observe(dict(state(scan), coordinate_units='mm'))
    with pytest.raises(ValueError):
        trigger.observe('invalid JSON')
    assert not trigger.decision([scan])['refresh']


def test_overwritten_scan_does_not_inherit_cached_true_state(tmp_path):
    scan = tmp_path / 'scan.ply'
    scan.write_text('first mesh')
    trigger = OrientationUpdateTrigger()
    trigger.observe(state(scan))
    assert trigger.decision([scan])['refresh']
    old = scan.stat().st_mtime_ns
    scan.write_text('different mesh')
    os.utime(scan, ns=(old + 1_000_000, old + 1_000_000))
    assert not trigger.decision([scan])['matched']
    trigger.observe(state(scan))
    decision = trigger.decision([scan])
    assert decision['refresh']
    trigger.consume(decision)
    assert not trigger.decision([scan])['refresh']
    trigger.reset()
    assert trigger.decision([scan])['refresh']


def test_report_must_match_scan_and_cannot_precede_overwritten_mesh(tmp_path):
    scan, other = tmp_path / 'scan.ply', tmp_path / 'other.ply'
    scan.write_text('mesh')
    other.write_text('another mesh')
    report = tmp_path / 'insertion/insertion.json'
    report.parent.mkdir()
    trigger = OrientationUpdateTrigger()
    report.write_text(json.dumps(state(other)), encoding='utf-8')
    assert not trigger.decision([scan])['matched']
    report.write_text(json.dumps(state(scan)), encoding='utf-8')
    assert trigger.decision([scan])['refresh']
    fresh = report.stat().st_mtime_ns + 1_000_000
    os.utime(scan, ns=(fresh, fresh))
    assert not trigger.decision([scan])['matched']


def test_same_scan_report_overrides_an_older_topic_flag_and_cache_is_bounded(tmp_path):
    trigger = OrientationUpdateTrigger()
    for index in range(20):
        scan = tmp_path / f'scan{index}.ply'
        scan.write_text('mesh')
        trigger.observe(state(scan))
    assert len(trigger._states) == 16
    report = tmp_path / 'insertion/insertion.json'
    report.parent.mkdir()
    report.write_text(json.dumps(state(scan, False)), encoding='utf-8')
    decision = trigger.decision([scan])
    assert decision['matched'] and not decision['active'] and not decision['refresh']
    assert decision['source'] == 'same_scan_report'
