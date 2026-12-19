"""Run the unarmed measured-LiDAR study with an explicit planned logger stop."""
import json
from pathlib import Path
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.capture_measured_lidar_clock import PROTOCOL as LIDAR_PROTOCOL
from gazebo.capture_supervised_lifecycle import main
from gazebo.lidar_clock_lifecycle import LidarClockObserver, LidarClockTransport, UnarmedLidarController
from gazebo.live_supervisor_observer import host_ns


PROTOCOL = dict(LIDAR_PROTOCOL, planned_logger_stop=True, logger_stop_wall_timeout_s=10,
    logger_stop_phase='after clean unarmed study and telemetry tail, before owned PX4 process stop')


class PlannedDrainObserver(LidarClockObserver):
    def __init__(self, output, case):
        super().__init__(output, case)
        self.logger_stop = {'requested': False}

    def drain_logger(self):
        process = self.owned_processes[1]
        if (not self.closed or self.core.state != 'OPEN' or self.transport.stop_request is not None
                or self.controller.armed() or process.poll() is not None):
            raise RuntimeError('Planned logger stop requires a completed clean unarmed study and a live owned PX4')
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

    def finish(self):
        try:
            super().finish()
        finally:
            (self.output / 'planned-logger-stop.json').write_text(json.dumps(self.logger_stop, indent=2) + '\n')


class PlannedDrainTransport(LidarClockTransport):
    def close(self):
        super().close()
        self.observer.drain_logger()


if __name__ == '__main__':
    main(protocol=PROTOCOL, controller_type=UnarmedLidarController, observer_factory=PlannedDrainObserver,
        transport_factory=PlannedDrainTransport, cases=('clean',), additional_logger_topics=('timesync_status',),
        additional_sources=tuple('gazebo/' + name for name in (
            'capture_logger_planned_drain.py', 'capture_measured_lidar_clock.py', 'lidar_clock_lifecycle.py',
            'native_clock_transport.py', 'native_clock_gate.py', 'simulator_clock_sync.py')))
