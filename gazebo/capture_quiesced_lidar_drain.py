"""Unarmed LiDAR capture with guarded sends closed before explicit logger stop."""
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.admitted_lidar_transport import AdmittedLidarTransport
from gazebo.capture_logger_planned_drain import PROTOCOL as DRAIN_PROTOCOL, PlannedDrainObserver
from gazebo.capture_supervised_lifecycle import main
from gazebo.lidar_clock_lifecycle import UnarmedLidarController
from gazebo.live_supervisor_observer import host_ns
from gazebo.supervised_offboard import mission_message


PROTOCOL = dict(DRAIN_PROTOCOL, final_admission_snapshot=True, bounded_topic_drain=True,
    planned_send_inhibition='under the single I/O owner lock before closing the transport and stopping the logger')


class QuiescedDrainTransport(AdmittedLidarTransport):
    planned_inhibition_ns = None

    def admit(self, name, args):
        if self.planned_inhibition_ns is not None and (name == 'odometry_send' or mission_message(name, args)):
            return False
        return super().admit(name, args)

    def close(self):
        with self.lock:
            self.planned_inhibition_ns = host_ns()
            guarded_pending = sum(name == 'odometry_send' or mission_message(name, args)
                for name, args, _ in self.pending)
        receipt = dict(host_ns=self.planned_inhibition_ns, guarded_pending=guarded_pending)
        try:
            super().close()
            receipt['transport_closed_host_ns'] = host_ns()
            self.observer.drain_logger()
        finally:
            (self.output / 'planned-send-inhibition.json').write_text(json.dumps(receipt, indent=2) + '\n')


if __name__ == '__main__':
    main(protocol=PROTOCOL, controller_type=UnarmedLidarController, observer_factory=PlannedDrainObserver,
        transport_factory=QuiescedDrainTransport, cases=('clean',), additional_logger_topics=('timesync_status',),
        additional_sources=tuple('gazebo/' + name for name in (
            'capture_quiesced_lidar_drain.py', 'capture_logger_planned_drain.py', 'capture_measured_lidar_clock.py',
            'admitted_lidar_transport.py', 'lidar_clock_lifecycle.py', 'native_clock_transport.py',
            'native_clock_gate.py', 'simulator_clock_sync.py')))
