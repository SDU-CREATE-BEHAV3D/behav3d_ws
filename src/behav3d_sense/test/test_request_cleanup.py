"""Large cyclic temporaries go away while reachable pipeline caches survive."""
import gc
import weakref
from unittest.mock import Mock

import numpy as np
import pytest

from behav3d_sense.request_cleanup import collect_after_request


def test_collects_after_request_locals_unwind_preserving_results_and_logs():
    references = []
    held_orientation = np.arange(12.0)
    orientation_ref = weakref.ref(held_orientation)
    logger = Mock()
    @collect_after_request
    def generate():
        temporary = np.ones(1024)
        references.append(weakref.ref(temporary))
        cycle = [temporary]
        cycle.append(cycle)
        logger.info('Generation complete')
        return {'targets': [1, 2], 'orientation': held_orientation}
    result = generate()
    assert references[0]() is None
    assert orientation_ref() is result['orientation']
    assert result['targets'] == [1, 2]
    logger.info.assert_called_once_with('Generation complete')


def test_cleanup_runs_on_error_without_changing_exception(monkeypatch):
    collector = Mock(wraps=gc.collect)
    monkeypatch.setattr('behav3d_sense.request_cleanup.gc.collect', collector)
    @collect_after_request
    def fail():
        raise ValueError('original failure')
    with pytest.raises(ValueError, match='original failure'):
        fail()
    collector.assert_called_once()
