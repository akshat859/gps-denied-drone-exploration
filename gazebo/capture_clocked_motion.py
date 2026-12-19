"""Clock-aware repeat of the bounded, map-authorized moving fault probe."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.capture_clocked_hover import ClockedHover, FlightTransport
from gazebo.capture_clocked_hover_fault import FaultFlightObserver, PROTOCOL as CLOCKED_HOVER_PROTOCOL
from gazebo.capture_supervised_lifecycle import main
from gazebo.capture_supervised_motion_slow import OVERRIDES, SLOW_PROTOCOL, SlowMotionHover


PROTOCOL = dict(CLOCKED_HOVER_PROTOCOL, **SLOW_PROTOCOL, clocked_motion_probe=True)
SOURCES = tuple('gazebo/' + name for name in (
    'capture_clocked_motion.py', 'capture_clocked_hover_fault.py', 'capture_clocked_hover.py',
    'capture_supervised_motion.py', 'capture_supervised_motion_response.py', 'capture_supervised_motion_slow.py',
    'supervised_motion.py', 'capture_quiesced_lidar_drain.py', 'capture_logger_planned_drain.py',
    'admitted_lidar_transport.py', 'lidar_clock_lifecycle.py', 'native_clock_transport.py',
    'native_clock_gate.py', 'simulator_clock_sync.py'))


class ClockedMotionHover(SlowMotionHover, ClockedHover):
    """Use the existing map/motion lifecycle with clocked warmup and recovery."""


if __name__ == '__main__':
    main(protocol=PROTOCOL, controller_type=ClockedMotionHover, observer_factory=FaultFlightObserver,
        transport_factory=FlightTransport, movement=True, parameter_overrides=OVERRIDES,
        cases=('clean', 'diagnostic_silence'), additional_logger_topics=('timesync_status',),
        additional_sources=SOURCES)
