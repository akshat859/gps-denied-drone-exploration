"""Owner-thread TIMESYNC retry for a pending independent Gazebo observation."""
from gazebo.admitted_lidar_transport import clock_snapshot_ready
from gazebo.capture_clocked_hover import FlightTransport
from gazebo.simulator_clock_sync import ClockUnavailable, host_ns
from gazebo.supervised_offboard import SupervisedTransport


OBSERVATION_WAIT_NS = 10_000_000
EXCHANGE_PROTOCOL = dict(timesync_exchange='owner_observed_clock', timesync_observation_wait_wall_ms=10,
                         wake_owner_on_observation=True)


def select_reply(guard, request, received, now):
    """Return a measured remote stamp, or the reason the exchange cannot proceed."""
    if now - received > OBSERVATION_WAIT_NS:
        return None, 'observation_wait_expired'
    try:
        return guard.reply_stamp(request, now), 'eligible'
    except ClockUnavailable:
        if guard.first_fault is None and (guard.sim_ns is None or guard.sim_ns < request):
            return None, 'awaiting_clock_observation'
        return None, 'observation_outside_guard'


class OwnerClockObserver:
    def reply_to_timesync(self, request_ns):
        self.transport.accept_timesync(request_ns)


class OwnerClockTransport(FlightTransport):
    pending_timesync = None

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.clock_peer.on_observation = self.observation_ready

    def observation_ready(self, stamp):
        # Reader thread only signals. The single owner still checks the
        # latest clock, fault state and original deadline under the guard.
        pending = self.pending_timesync
        if pending is not None and stamp >= pending[0]:
            self.wake.set()

    def _receive(self, message):
        if self.pending_timesync is not None:
            self.service_io()
        super()._receive(message)

    def accept_timesync(self, request_ns):
        now = host_ns()
        if self.pending_timesync is not None:
            self.record_exchange('superseded', self.pending_timesync, now)
        with self.clock_guard.lock:
            self.clock_guard.peer(request_ns, now)
        self.pending_timesync = (request_ns, now)
        self.service_io()

    def service_io(self):
        pending = self.pending_timesync
        if pending is None:
            return
        request, received = pending
        guard = self.clock_guard
        with guard.lock:
            now = host_ns()
            remote, outcome = select_reply(guard, request, received, now)
            if outcome == 'awaiting_clock_observation':
                return
            self.pending_timesync = None
            advance = guard.advance_host_ns
            if remote is not None:
                self.raw.mav.timesync_send(remote, request)
                self.sent['timesync_send'] += 1
                guard.replied(now)
        if remote is not None:
            self.observer.reply_rows.append(dict(native_origin_ns=request, remote_response_ns=remote, host_ns=now))
        self.record_exchange(outcome, pending, now, remote_response_ns=remote, advance_host_ns=advance)

    def record_exchange(self, outcome, pending, now, **details):
        request, received = pending
        self.observer.event('owner_timesync_exchange', outcome=outcome, native_origin_ns=request,
            request_host_ns=received, decision_host_ns=now, **details)

    def set_qualification(self, state):
        with self.lock:
            native = self.observer.native_gate.view
            source = self.clock_guard.view
            now = host_ns()
            ready = state == 'OPEN' and clock_snapshot_ready(native, source, now, mission=True)
            previous = self.qualification
            SupervisedTransport.set_qualification(self, 'OPEN' if ready else 'LATCHED' if state == 'LATCHED' else 'WARMUP')
            if self.qualification != previous:
                self.observer.event('clock_transport_qualification_changed', previous=previous, current=self.qualification,
                    supervisor_state=state, checked_host_ns=now, native=native, source=source)
