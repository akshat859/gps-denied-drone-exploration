"""First clock-aware armed hover in the owned PX4/Gazebo simulator."""
import json
import os
from pathlib import Path
import sys
import threading

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gazebo.admitted_lidar_transport import AdmissionWire
from gazebo.capture_logger_planned_drain import PlannedDrainObserver
from gazebo.capture_quiesced_lidar_drain import QuiescedDrainTransport
from gazebo.capture_supervised_lifecycle import PROTOCOL as LIFECYCLE, main
from gazebo.lidar_clock_lifecycle import LidarClockObserver
from gazebo.live_supervisor_observer import LiveSupervisorObserver, host_ns
from gazebo.native_clock_transport import NativeClockObserver
from gazebo.simulator_clock_sync import ClockGuard, GazeboClockPeer, SILENCE_NS
from gazebo.supervised_lifecycle import LifecycleHover, LifecycleObserver, RecordedRaw
from gazebo.supervised_offboard import SupervisedTransport, SupervisionAbort


PROTOCOL = dict(LIFECYCLE, planned_logger_stop=True, final_admission_snapshot=True,
    clock_aware_flight=True, pose_measurement_age_limit_sim_ms=180, pose_conversion_error_limit_us=8000)


def reset_ready(view, now):
    return bool(view['streams_ready'] and view['native'] is not None and view['native'] == view['mavlink']
        and view['received_ns'] is not None and 0 <= now - view['received_ns'] <= SILENCE_NS)


class FlightObserver(LifecycleObserver, NativeClockObserver):
    def __init__(self, output, case):
        NativeClockObserver.__init__(self, output, case, duration=150, synthetic_pose_feed=False)
        self.first_sim_ms = None
        self.latest_sim_ms = None
        self.arming_observed = False
        self.streams_seen = set()
        self.last_stream_request_ns = 0
        self.last_odometry_host_ns = None
        self.reported_odometry_reset = None
        self.reset_view = dict(streams_ready=False, native=None, mavlink=None, received_ns=None)
        self.logger_stop = {'requested': False}

    bind_owned_capture = LidarClockObserver.bind_owned_capture
    drain_logger = PlannedDrainObserver.drain_logger

    def publish_state(self):
        self.reset_view = dict(streams_ready=self.streams_seen == {'ATTITUDE_QUATERNION', 'LOCAL_POSITION_NED', 'ODOMETRY'},
            native=self.core.last_reset, mavlink=self.core.last_odometry_reset, received_ns=self.last_odometry_host_ns)
        if self.core.active and not self.closed:
            last = self.last_odometry_host_ns if self.last_odometry_host_ns is not None else self.core.started_ns
            now = host_ns()
            if now - last > SILENCE_NS:
                self.core.fault('mavlink_odometry_silence', now, silence_ns=now - last)
        NativeClockObserver.publish_state(self)

    def on_sim_time(self, start_ms, current_ms):
        LiveSupervisorObserver.on_sim_time(self, start_ms, current_ms)
        if self.first_open_ms is None and self.transport is not None and self.transport.qualification == 'OPEN':
            self.first_open_ms = current_ms
            self.event('measured_clock_gate_open', simulation_ms=current_ms, native=self.native_gate.view)

    def close_study(self, reason):
        if self.controller is not None and not self.controller.armed():
            self.controller.feed = False
        super().close_study(reason)

    def finish(self):
        super().finish()
        path = self.output / 'clock-command-gate.json'
        if path.is_file():
            gate = json.loads(path.read_text())
            gate['arming_allowed'] = self.transport.allow_arming
            path.write_text(json.dumps(gate, indent=2) + '\n')
        (self.output / 'planned-logger-stop.json').write_text(json.dumps(self.logger_stop, indent=2) + '\n')


class FlightTransport(QuiescedDrainTransport):
    def __init__(self, raw, output, observer):
        self.observer = observer
        self.pose_attempts = []
        self._owner_admission = None
        self.clock_guard = ClockGuard()
        self.clock_peer = GazeboClockPeer(self.clock_guard, f'inspection_supervised_lifecycle_{os.getpid()}',
                                          native_reader=getattr(observer, 'native_clock_reader', None))
        self.old_peers = []
        wire = RecordedRaw(raw, observer)
        wire.mav = AdmissionWire(wire.mav, self)
        SupervisedTransport.__init__(self, wire, output, message_listener=observer.on_message,
            allow_arming=True, admission_check=self.admit)

    def admit(self, name, args):
        if not super().admit(name, args):
            return False
        if name == 'command_long_send' and args[2] == 400 and args[4] > 0:
            view = self.observer.reset_view
            now = host_ns()
            if not reset_ready(view, now):
                return False
            if threading.current_thread() is self.thread:
                self._owner_admission['arm'] = dict(reset=view, checked_host_ns=now)
        return True

    def _receive(self, message):
        received = host_ns()
        super()._receive(message)
        probe = getattr(self.observer, 'udp_arrival_probe', None)
        kind = message.get_type()
        if probe is not None and kind in ('TIMESYNC', 'ODOMETRY'):
            stamp = probe.sample(message.get_msgbuf())
            self.observer.event('mavlink_socket_arrival', mavlink_type=kind,
                native_origin_ns=int(message.ts1) if kind == 'TIMESYNC' else int(message.time_usec)*1000,
                owner_receive_host_ns=received, socket_timestamp=stamp)
        if (message.get_srcSystem(), message.get_srcComponent()) != (1, 1):
            return
        if message.get_type() == 'COMMAND_ACK':
            self.observer.event('command_ack_received', command=int(message.command), result=int(message.result),
                received_host_ns=received, target_system=int(getattr(message, 'target_system', 0)))
        elif message.get_type() == 'HEARTBEAT':
            self.observer.event('vehicle_heartbeat', received_host_ns=received, armed=bool(message.base_mode & 128),
                main_mode=(message.custom_mode >> 16) & 255, sub_mode=(message.custom_mode >> 24) & 255)


class ClockedHover(LifecycleHover):
    def pump(self, target=None, yaw=None):
        try:
            super().pump(target, yaw)
        except SupervisionAbort:
            # During boot the time gate can withhold an odometry sample. Once
            # mission work begins, a rejected target must interrupt the lifecycle.
            if target is not None or self.supervision.qualification == 'OPEN':
                raise


if __name__ == '__main__':
    main(protocol=PROTOCOL, controller_type=ClockedHover, observer_factory=FlightObserver,
        transport_factory=FlightTransport, cases=('clean',), additional_logger_topics=('timesync_status',),
        additional_sources=tuple('gazebo/' + name for name in (
            'capture_clocked_hover.py', 'capture_quiesced_lidar_drain.py', 'capture_logger_planned_drain.py',
            'admitted_lidar_transport.py', 'lidar_clock_lifecycle.py', 'native_clock_transport.py',
            'native_clock_gate.py', 'simulator_clock_sync.py')))
