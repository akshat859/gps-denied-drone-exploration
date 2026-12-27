"""Opt-in SITL motion trials with owner thread timing for TIMESYNC replies."""
import time

from gazebo.capture_owner_clocked_motion import (
    EXCHANGE_PROTOCOL, OVERRIDES, PROTOCOL, SOURCES, OwnerClockMotionHover,
    OwnerClockMotionObserver, OwnerClockTransport, main,
)
from gazebo.simulator_clock_sync import host_ns


def stamp():
    return host_ns(), time.thread_time_ns()


class TimedTransport(OwnerClockTransport):
    """Observe only this capture's connection. Leave the owner and guard logic intact."""

    def __init__(self, raw, output, observer):
        self.install_timing(raw)
        super().__init__(raw, output, observer)

    def install_timing(self, raw):
        if raw.mav.file is not raw:
            raise ValueError('Expected the owned MAVLink connection as the writer')
        send, write = raw.mav.timesync_send, raw.write
        self.in_reply = False

        def timed_write(data):
            if not self.in_reply:
                return write(data)
            self.phases['write_start'] = stamp()
            result = write(data)
            self.phases['write_end'] = stamp()
            return result

        def timed_send(*args, **kwargs):
            self.in_reply = True
            try:
                self.phases['send_start'] = stamp()
                result = send(*args, **kwargs)
                self.phases['send_end'] = stamp()
                return result
            finally:
                self.in_reply = False

        raw.write = timed_write
        raw.mav.timesync_send = timed_send

    def service_io(self):
        if self.pending_timesync is not None:
            self.phases = dict(service_start=stamp())
        return super().service_io()

    def record_exchange(self, outcome, pending, now, **details):
        if outcome == 'eligible':
            self.phases['record_start'] = stamp()
            details['reply_timing_ns'] = self.phases
        super().record_exchange(outcome, pending, now, **details)


if __name__ == '__main__':
    main(protocol=dict(PROTOCOL, **EXCHANGE_PROTOCOL, timesync_phase_timing=True),
         controller_type=OwnerClockMotionHover, observer_factory=OwnerClockMotionObserver,
         transport_factory=TimedTransport, movement=True, parameter_overrides=OVERRIDES,
         cases=('clean', 'diagnostic_silence'), additional_logger_topics=('timesync_status',),
         additional_sources=(*SOURCES, 'gazebo/capture_owner_clocked_motion.py',
                             'gazebo/capture_timesync_motion.py', 'gazebo/clocked_timesync_exchange.py',
                             'gazebo/interpreter_timing.py', 'gazebo/native_clock_reader.cpp',
                             'gazebo/coverage_cpu_partition.py'))
