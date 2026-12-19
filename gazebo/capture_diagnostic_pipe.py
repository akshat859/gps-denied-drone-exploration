"""Observe the PX4 stdout pipe ahead of the existing unarmed supervisor."""
import json
import os
from pathlib import Path
import sys
import threading

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.capture_measured_lidar_clock import PROTOCOL as LIDAR_PROTOCOL
from gazebo.capture_supervised_lifecycle import main
from gazebo.lidar_clock_lifecycle import LidarClockObserver, LidarClockTransport, UnarmedLidarController
from gazebo.live_supervisor_observer import host_ns


SAMPLE_PERIOD_S = 0.005
MAX_TRACE_ROWS = 100_000
PROTOCOL = dict(LIDAR_PROTOCOL, diagnostic_pipe_observation=True, pipe_sample_wall_ms=5,
    pipe_trace_capacity=MAX_TRACE_ROWS, pipe_observation_scope='owned PX4 stdout; no bytes consumed by sampler')


def queued_bytes(fd):
    import array
    import fcntl
    import termios

    value = array.array('i', [0])
    fcntl.ioctl(fd, termios.FIONREAD, value, True)
    return value[0]


class ObservedPipe:
    """Timestamp iterator entry/return without changing the inherited reader's line handling."""

    def __init__(self, pipe):
        import fcntl

        self.pipe = pipe
        self.capacity_bytes = fcntl.fcntl(pipe.fileno(), fcntl.F_GETPIPE_SZ)
        self.rows = []
        self.samples = []
        self.limit_reached = False
        self.sample_error = None
        self.sampler = None
        self.finished = threading.Event()

    def sample(self):
        try:
            fd = self.pipe.fileno()
            # An open duplicate of the reader would alter the pipe lifetime at shutdown.
            # Stop sampling before the inherited reader closes the original descriptor.
            while not self.finished.is_set():
                if len(self.samples) >= MAX_TRACE_ROWS:
                    self.limit_reached = True
                    return
                call_start = host_ns()
                pending = queued_bytes(fd)
                self.samples.append((call_start, host_ns(), pending))
                self.finished.wait(SAMPLE_PERIOD_S)
        except Exception as error:
            self.sample_error = repr(error)

    def __iter__(self):
        source = iter(self.pipe)
        self.reader_tid = threading.get_native_id()
        self.sampler = threading.Thread(target=self.sample, name='px4-pipe-occupancy')
        self.sampler.start()
        returned_at = None
        line_number = 0
        try:
            while True:
                requested_at = host_ns()
                line = next(source, None)
                read_at = host_ns()
                if line is None:
                    break
                line_number += 1
                if len(self.rows) < MAX_TRACE_ROWS:
                    # Record every line's boundary, including older non-diagnostic lines.
                    # Keep the native timestamp for streams used in the freshness checks.
                    diagnostic = None
                    for prefix in ('SUPERVISOR,', 'CLOCKSYNC,'):
                        if prefix in line:
                            diagnostic = [prefix[:-1], *line.split(prefix, 1)[1].split(',', 2)[:2]]
                            break
                    self.rows.append((line_number, returned_at, requested_at, read_at, diagnostic))
                else:
                    self.limit_reached = True
                returned_at = read_at
                yield line
        finally:
            self.finished.set()

    def close(self):
        self.finished.set()
        if self.sampler is not None:
            self.sampler.join(timeout=1)
            if self.sampler.is_alive():
                self.sample_error = 'Pipe sampler did not exit before reader closed'
        self.pipe.close()

    def write_report(self, output):
        report = dict(capacity_bytes=self.capacity_bytes, reader_tid=self.reader_tid,
            limit_reached=self.limit_reached, sample_error=self.sample_error,
            line_columns=['line', 'previous_return_ns', 'request_ns', 'return_ns', 'diagnostic'],
            sample_columns=['query_start_ns', 'query_end_ns', 'pending_bytes'],
            lines=self.rows, samples=self.samples)
        output.write_text(json.dumps(report, separators=(',', ':')) + '\n')


class PipeTimingObserver(LidarClockObserver):
    def start(self, pipe, log_stream):
        self.observed_pipe = ObservedPipe(pipe)
        super().start(self.observed_pipe, log_stream)

    def finish(self):
        try:
            super().finish()
        finally:
            if hasattr(self, 'observed_pipe'):
                self.observed_pipe.write_report(self.output / 'diagnostic-pipe.json')


if __name__ == '__main__':
    main(protocol=PROTOCOL, controller_type=UnarmedLidarController, observer_factory=PipeTimingObserver,
        transport_factory=LidarClockTransport, cases=('clean',), additional_logger_topics=('timesync_status',),
        additional_sources=tuple('gazebo/' + name for name in (
            'capture_diagnostic_pipe.py', 'capture_measured_lidar_clock.py', 'lidar_clock_lifecycle.py',
            'native_clock_transport.py', 'native_clock_gate.py', 'simulator_clock_sync.py')))
