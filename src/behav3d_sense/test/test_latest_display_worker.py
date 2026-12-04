"""Display overload, cancellation and recovery without a ROS graph."""
import threading

from behav3d_sense.latest_display_worker import LatestDisplayWorker


def test_slow_render_keeps_only_latest_scan_and_field():
    started, release, finished = (threading.Event() for _ in range(3))
    published, errors = [], []

    def render(slot, request, current):
        if request == 'old scan':
            started.set()
            assert release.wait(3)
        if current():
            published.append((slot, request))
        if request == 'field 19':
            finished.set()

    worker = LatestDisplayWorker(render, errors.append)
    try:
        worker.submit('scan', 'old scan')
        assert started.wait(3)
        for number in range(20):
            worker.submit('scan', f'scan {number}')
            worker.submit('field', f'field {number}')
        assert published == []  # Submissions returned while the render remained blocked.
        release.set()
        assert finished.wait(3)
        assert published == [('scan', 'scan 19'), ('field', 'field 19')]
        assert errors == []
    finally:
        release.set()
        worker.close()


def test_render_error_does_not_kill_worker():
    failed, finished = threading.Event(), threading.Event()
    errors = []

    def render(slot, request, current):
        if request == 'bad file':
            raise ValueError('invalid PLY')
        finished.set()

    def error(exc):
        errors.append(str(exc))
        failed.set()

    worker = LatestDisplayWorker(render, error)
    try:
        worker.submit('scan', 'bad file')
        assert failed.wait(3)
        worker.submit('scan', 'good file')
        assert finished.wait(3)
        assert errors == ['invalid PLY']
    finally:
        worker.close()


def test_shutdown_cancels_pending_and_inflight_publication():
    started, release = threading.Event(), threading.Event()
    published = []

    def render(slot, request, current):
        started.set()
        assert release.wait(3)
        if current():
            published.append(request)

    worker = LatestDisplayWorker(render, lambda exc: None)
    worker.submit('scan', 'inflight')
    assert started.wait(3)
    worker.submit('field', 'pending')
    closer = threading.Thread(target=worker.close)
    closer.start()
    # close marks the worker canceled before waiting for the current render.
    with worker._condition:
        worker._condition.wait_for(lambda: worker._closed, timeout=3)
        assert worker._closed
    release.set()
    closer.join(3)
    assert not closer.is_alive()
    assert published == []
