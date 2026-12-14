"""Collect unreachable mesh object cycles after a field request has unwound."""
from functools import wraps
import gc


def collect_after_request(callback):
    @wraps(callback)
    def wrapped(*args, **kwargs):
        try:
            return callback(*args, **kwargs)
        finally:
            # Trimesh temporaries contain mesh <-> visual reference cycles with
            # large NumPy caches. Waiting for Python's allocation-count trigger
            # can retain hundreds of MiB per scan. Collect after local arrays
            # leave scope, keeping reachable pipeline/orientation caches intact.
            gc.collect()

    return wrapped
