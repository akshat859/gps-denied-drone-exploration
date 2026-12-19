"""Matched clock-aware hover with a diagnostic-only interruption in SITL."""
from pathlib import Path
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.capture_clocked_hover import ClockedHover, FlightObserver, FlightTransport, PROTOCOL as CLEAN_PROTOCOL
from gazebo.capture_supervised_lifecycle import main
from gazebo.live_supervisor_observer import host_ns


PROTOCOL = dict(CLEAN_PROTOCOL, healthy_pose_during_injected_silence=True, logger_stop_wall_timeout_s=10)


class FaultFlightObserver(FlightObserver):
    def drain_logger(self):
        if self.case == 'clean':
            return super().drain_logger()
        process = self.owned_processes[1]
        if (not self.closed or self.core.state != 'LATCHED' or self.transport.stop_request is None
                or self.controller.armed() or process.poll() is not None):
            raise RuntimeError('Logger shutdown requires the completed fault landing and a live owned PX4')
        client = Path(self.native_command[0]).with_name('px4-logger')
        self.logger_stop.update(requested=True, requested_host_ns=host_ns(), owned_px4_pid=process.pid)
        try:
            result = subprocess.run([str(client), 'stop'], cwd=self.native_cwd, env=self.native_environment,
                text=True, capture_output=True, timeout=PROTOCOL['logger_stop_wall_timeout_s'])
        except (OSError, subprocess.TimeoutExpired) as error:
            self.logger_stop.update(error=repr(error), completed_host_ns=host_ns())
            raise
        self.logger_stop.update(returncode=result.returncode, stdout=result.stdout, stderr=result.stderr,
            completed_host_ns=host_ns(), owned_px4_still_alive=process.poll() is None)
        if result.returncode or process.poll() is not None:
            raise RuntimeError('The owned PX4 logger did not complete a planned stop')


if __name__ == '__main__':
    main(protocol=PROTOCOL, controller_type=ClockedHover, observer_factory=FaultFlightObserver,
        transport_factory=FlightTransport, cases=('clean', 'diagnostic_silence'),
        additional_logger_topics=('timesync_status',), additional_sources=tuple('gazebo/' + name for name in (
            'capture_clocked_hover_fault.py', 'capture_clocked_hover.py', 'capture_quiesced_lidar_drain.py',
            'capture_logger_planned_drain.py', 'admitted_lidar_transport.py', 'lidar_clock_lifecycle.py',
            'native_clock_transport.py', 'native_clock_gate.py', 'simulator_clock_sync.py')))
