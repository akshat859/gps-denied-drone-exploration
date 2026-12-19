"""Opt-in measured LiDAR transport with evidence from the final send admission."""
import os
import threading

from gazebo.lidar_clock_lifecycle import LidarClockTransport
from gazebo.live_supervisor_observer import host_ns
from gazebo.native_clock_transport import ClockCommandTransport, WireRaw
from gazebo.simulator_clock_sync import EPOCH_NS, MAX_CLOCK_AGE_NS, MAX_MEASUREMENT_AGE_NS, SILENCE_NS
from gazebo.supervised_offboard import mission_message


def clock_snapshot_ready(native, source, now, *, mission):
    sent = native['sent_ns']
    received = native['received_ns']
    advance = source['advance_host_ns']
    peer = source['peer_host_ns']
    return bool(native['confirmed'] and not native['fault'] and not source['first_fault']
        and sent is not None and received is not None and 0 <= now - sent <= MAX_CLOCK_AGE_NS
        and 0 <= now - received <= SILENCE_NS and source['sim_ns'] is not None
        and advance is not None and 0 <= now - advance <= MAX_CLOCK_AGE_NS
        and peer is not None and 0 <= now - peer <= MAX_CLOCK_AGE_NS
        and (not mission or source['probe_phase']))


class AdmissionWire:
    def __init__(self, raw, transport):
        self.raw = raw
        self.transport = transport

    def __getattr__(self, name):
        method = getattr(self.raw, name)
        if not name.endswith('_send'):
            return method

        def send(*args, **kwargs):
            pose = name == 'odometry_send'
            if not pose and not mission_message(name, args):
                return method(*args, **kwargs)
            admission = self.transport.take_admission(name)
            observer = self.transport.observer
            now = host_ns()
            result = method(*args, **kwargs)
            completed = host_ns()
            native = admission['native']
            proof = dict(admission=admission, send_completed_host_ns=completed)
            if pose:
                observer.wire_poses.append(dict(send_host_ns=now, input_sample_us=int(args[0]), x=float(args[3]),
                    position_ned_m=list(args[3:6]), native_sequence=native['sequence'],
                    native_session=native['session'], native_confirmed=native['confirmed'], **proof))
            else:
                observer.wire_mission.append(dict(name=name, host_ns=now, native=native,
                    qualification=admission['qualification'], **proof))
            return result

        return send


class AdmittedLidarTransport(LidarClockTransport):
    def __init__(self, raw, output, observer):
        self.pose_attempts = []
        self._owner_admission = None
        wire = WireRaw(raw, observer)
        wire.mav = AdmissionWire(raw.mav, self)
        ClockCommandTransport.__init__(self, wire, output, observer,
            partition=f'inspection_supervised_lifecycle_{os.getpid()}', guard_clock_transform=observer.transform_clock)

    def admit(self, name, args):
        if name in ('heartbeat_send', 'timesync_send'):
            return True
        if name == 'command_long_send' and (args[2] in (21, 511) or args[2] == 400 and args[4] == 0):
            return True

        owner = threading.current_thread() is self.thread
        if owner:
            self._owner_admission = None

        # The clock observers replace their views wholesale. Evaluate and retain those
        # same values under the inherited transport lock, without blocking the readers.
        native = self.observer.native_gate.view
        source = self.clock_guard.view
        now = host_ns()
        fault = native['fault'] or source['first_fault']
        if fault is not None:
            self.request_stop(dict(action='LAND_AND_INHIBIT', reason=fault['reason'], detected_host_ns=fault['host_ns']))
        mission = mission_message(name, args)
        if not clock_snapshot_ready(native, source, now, mission=mission):
            rejected = getattr(self.observer, 'clock_admission_rejected', None)
            if rejected is not None:
                rejected(name=name, owner=owner, checked_host_ns=now, native=native, source=source,
                         qualification=self.qualification)
            return False
        if name == 'odometry_send':
            age = source['sim_ns'] + EPOCH_NS - int(args[0]) * 1000
            if not 0 <= age <= MAX_MEASUREMENT_AGE_NS:
                reason = 'future_measurement' if age < 0 else 'stale_measurement'
                self.request_stop(dict(action='LAND_AND_INHIBIT', reason=reason, detected_host_ns=now))
                return False
        # The owner's last successful check immediately precedes invocation of
        # AdmissionWire. Controller-thread enqueue and route entry cannot replace it.
        if owner:
            self._owner_admission = dict(name=name, host_ns=now, native=native, source=source,
                qualification=self.qualification)
        return True

    def take_admission(self, name):
        admission = self._owner_admission
        self._owner_admission = None
        if threading.current_thread() is not self.thread or admission is None or admission['name'] != name:
            raise RuntimeError('Guarded send requires its own admission from the I/O owner')
        return admission
