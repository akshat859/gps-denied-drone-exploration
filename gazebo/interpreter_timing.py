"""Measure pauses in the Python process that owns live Gazebo supervision."""
import gc
import json
import resource
import sys
import threading
from contextlib import contextmanager

from gazebo.simulator_clock_sync import host_ns


def deferred_full_collection_thresholds():
    if sys.implementation.name != 'cpython' or sys.version_info[:2] != (3, 12) or not gc.isenabled():
        raise RuntimeError('The collection experiment requires CPython 3.12 with garbage collection enabled')
    young, middle, _ = gc.get_threshold()
    return young, middle, 2**31 - 1


@contextmanager
def defer_full_collection(thresholds):
    original = gc.get_threshold()
    gc.set_threshold(*thresholds)
    try:
        yield
    finally:
        gc.set_threshold(*original)


class InterpreterTiming:
    def __init__(self, output):
        self.output = output
        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self.sample, name='interpreter-timing')
        self.collections = []
        self.wake_gaps = []
        self.collection_start = None
        self.wakes = 0

    def on_gc(self, phase, info):
        now = host_ns()
        if phase == 'start':
            self.collection_start = now
        elif self.collection_start is not None:
            if info['generation'] == 2 or now - self.collection_start >= 5_000_000:
                self.collections.append(dict(start_ns=self.collection_start, end_ns=now,
                    generation=info['generation'], collected=info['collected'],
                    thread_id=threading.get_native_id()))
            self.collection_start = None

    def sample(self):
        previous = host_ns()
        while not self.stopping.wait(.020):
            now = host_ns()
            self.wakes += 1
            if now - previous >= 30_000_000:
                self.wake_gaps.append(dict(start_ns=previous, end_ns=now))
            previous = now

    def start(self):
        gc.callbacks.append(self.on_gc)
        try:
            self.thread.start()
        except BaseException:
            gc.callbacks.remove(self.on_gc)
            raise

    def finish(self):
        gc.callbacks.remove(self.on_gc)
        self.stopping.set()
        self.thread.join(timeout=5)
        if self.thread.is_alive():
            raise RuntimeError('Interpreter timing thread failed to stop')
        report = dict(probe_interval_wall_ms=20, wake_gap_threshold_wall_ms=30, observed_wakes=self.wakes,
                      peak_resident_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                      probe_thread_id=self.thread.native_id, collections=self.collections, wake_gaps=self.wake_gaps)
        with (self.output / 'interpreter-timing.json').open('x') as stream:
            json.dump(report, stream, indent=2)
            stream.write('\n')
