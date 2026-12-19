"""Requalify the local motion pair with owner-thread clock exchanges."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.capture_clocked_hover_fault import FaultFlightObserver
from gazebo.capture_clocked_motion import ClockedMotionHover, OVERRIDES, PROTOCOL, SOURCES
from gazebo.capture_supervised_lifecycle import main
from gazebo.clocked_timesync_exchange import EXCHANGE_PROTOCOL, OwnerClockObserver, OwnerClockTransport
from gazebo.coverage_cpu_partition import place_mapper


class OwnerClockMotionHover(ClockedMotionHover):
    mapper_cpus = None

    def wait_for_registered_map(self, worker, target, started):
        if self.mapper_cpus is not None:
            place_mapper(worker, self.mapper_cpus)
        return super().wait_for_registered_map(worker, target, started)


class OwnerClockMotionObserver(OwnerClockObserver, FaultFlightObserver):
    async_console = True


if __name__ == '__main__':
    main(protocol=dict(PROTOCOL, **EXCHANGE_PROTOCOL), controller_type=OwnerClockMotionHover,
         observer_factory=OwnerClockMotionObserver, transport_factory=OwnerClockTransport,
         movement=True, parameter_overrides=OVERRIDES, cases=('clean', 'diagnostic_silence'),
         additional_logger_topics=('timesync_status',), additional_sources=(*SOURCES,
             'gazebo/capture_owner_clocked_motion.py', 'gazebo/clocked_timesync_exchange.py',
             'gazebo/interpreter_timing.py', 'gazebo/native_clock_reader.cpp', 'gazebo/coverage_cpu_partition.py'))
