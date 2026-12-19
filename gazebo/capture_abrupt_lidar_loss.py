"""Unarmed SITL loss of an owned PX4 process with no logger stop before loss."""
import json
from pathlib import Path
import signal
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.admitted_lidar_transport import AdmittedLidarTransport
from gazebo.capture_admitted_lidar import PROTOCOL as ADMISSION_PROTOCOL
from gazebo.capture_supervised_lifecycle import main
from gazebo.lidar_clock_lifecycle import LidarClockObserver, UnarmedLidarController
from gazebo.live_supervisor_observer import host_ns


PROTOCOL = dict(ADMISSION_PROTOCOL, abrupt_owned_px4_loss=True,
    loss_signal='SIGKILL to the owned unarmed PX4 process', loss_wait_wall_s=5,
    planned_intervention_before_loss=False, replacement_resumes_mission=False,
    latch_observation_timeout_wall_s=2)


class AbruptLossObserver(LidarClockObserver):
    loss = None

    def restart_native(self):
        old = self.owned_processes[1]
        verified = self.transport.last_heartbeat
        if (self.transport.allow_arming or self.controller.armed() or old.poll() is not None
                or verified is None or verified['armed'] or host_ns() - verified['host_ns'] > 2_000_000_000):
            raise RuntimeError('Abrupt-loss study requires a live owned PX4 and a fresh unarmed heartbeat')

        # Keep the fault unexpected to the adapter. It must detect the lost transport.
        self.loss = dict(old_pid=old.pid, requested_host_ns=host_ns())
        old.kill()
        self.loss['signal_returned_host_ns'] = host_ns()
        exit_code = old.wait(timeout=PROTOCOL['loss_wait_wall_s'])
        self.loss.update(exit_code=exit_code, confirmed_exit_host_ns=host_ns())
        if exit_code != -signal.SIGKILL:
            raise RuntimeError('The owned simulator controller did not exit from the declared signal')

        if not self.transport.stop_finished.wait(PROTOCOL['latch_observation_timeout_wall_s']):
            raise RuntimeError('The adapter did not finish its stop attempt following controller loss')
        self.loss['replacement_requested_host_ns'] = host_ns()
        # The inherited helper sees an exited process and only starts the replacement.
        super().restart_native()
        self.loss['replacement'] = dict(self.restart_info)

    def finish(self):
        try:
            super().finish()
        finally:
            path = self.output / 'abrupt-controller-loss.json'
            path.write_text(json.dumps(self.loss, indent=2) + '\n')


if __name__ == '__main__':
    main(protocol=PROTOCOL, controller_type=UnarmedLidarController, observer_factory=AbruptLossObserver,
        transport_factory=AdmittedLidarTransport, cases=('native_restart',), additional_logger_topics=('timesync_status',),
        additional_sources=tuple('gazebo/' + name for name in (
            'capture_abrupt_lidar_loss.py', 'capture_admitted_lidar.py', 'capture_measured_lidar_clock.py',
            'admitted_lidar_transport.py', 'lidar_clock_lifecycle.py', 'native_clock_transport.py',
            'native_clock_gate.py', 'simulator_clock_sync.py')))
