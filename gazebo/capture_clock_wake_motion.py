"""Measure clock publication and owner service timing in isolated motion trials."""
import argparse
from contextlib import contextmanager
import sys

from gazebo.capture_timesync_motion import (
    EXCHANGE_PROTOCOL, OVERRIDES, PROTOCOL, SOURCES, OwnerClockMotionHover,
    OwnerClockMotionObserver, TimedTransport, host_ns, main,
)


class WakeTransport(TimedTransport):
    notification = None
    servicing = None

    def observation_ready(self, stamp):
        # Only the reader writes notification. The owner checks tuple identity
        # so that a delayed notification cannot be attributed to a newer request.
        pending = self.pending_timesync
        if pending is not None and stamp >= pending[0]:
            if self.notification is None or self.notification[0] is not pending:
                self.notification = pending, stamp, host_ns()
        super().observation_ready(stamp)

    def service_io(self):
        pending = self.pending_timesync
        if pending is not None:
            now = host_ns()
            if self.servicing is not pending:
                self.servicing = pending
                self.first_service = now
                self.attempts = 0
            self.last_service = now
            self.attempts += 1
        return super().service_io()

    def record_exchange(self, outcome, pending, now, **details):
        if self.servicing is pending:
            details.update(first_service_ns=self.first_service, last_service_ns=self.last_service,
                           service_attempts=self.attempts)
        notice = self.notification
        if notice is not None and notice[0] is pending:
            details.update(notify_sim_ns=notice[1], notify_start_ns=notice[2])
        super().record_exchange(outcome, pending, now, **details)


@contextmanager
def switching(short):
    original = sys.getswitchinterval()
    try:
        if short:
            sys.setswitchinterval(.001)
        yield round(sys.getswitchinterval() * 1e6)
    finally:
        sys.setswitchinterval(original)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--short-switch', action='store_true')
    args, rest = parser.parse_known_args()
    sys.argv[1:] = rest
    with switching(args.short_switch) as interval:
        main(protocol=dict(PROTOCOL, **EXCHANGE_PROTOCOL, timesync_phase_timing=True,
                           clock_wake_timing=True, switch_interval_us=interval),
             controller_type=OwnerClockMotionHover, observer_factory=OwnerClockMotionObserver,
             transport_factory=WakeTransport, movement=True, parameter_overrides=OVERRIDES,
             cases=('clean', 'diagnostic_silence'), additional_logger_topics=('timesync_status',),
             additional_sources=(*SOURCES, 'gazebo/capture_owner_clocked_motion.py',
                                 'gazebo/capture_timesync_motion.py', 'gazebo/capture_clock_wake_motion.py',
                                 'gazebo/clocked_timesync_exchange.py', 'gazebo/interpreter_timing.py',
                                 'gazebo/native_clock_reader.cpp', 'gazebo/coverage_cpu_partition.py'))
