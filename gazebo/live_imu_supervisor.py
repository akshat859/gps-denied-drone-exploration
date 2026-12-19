"""Live diagnostic supervisor for a private SITL pipe, not a flight controller.

Native and Python timestamps use the same Linux CLOCK_MONOTONIC_RAW. Simulation
sample times are used only for sample continuity and the declared study window.
"""
import math
import re
from gazebo.imu_integrity_monitor import ImuIntegrityMonitor


def parse_line(line):
    match=re.search(r"SUPERVISOR,([BPV]),([-0-9,]+)",line)
    if not match:
        if "SUPERVISOR," in line: raise ValueError("malformed diagnostic record")
        return None
    kind=match[1]
    values=list(map(int,match[2].rstrip(",").split(",")))
    assert len(values)=={"B":2,"P":5,"V":6}[kind]
    return kind,values


class LiveImuSupervisor:
    def __init__(self,session_id,*,silence_ns=250_000_000,max_delivery_ns=100_000_000):
        self.session_id=session_id
        self.silence_ns=silence_ns
        self.max_delivery_ns=max_delivery_ns
        self.monitor=ImuIntegrityMonitor()
        self.faults={}
        self.begin_count=0
        self.active=False
        self.started_ns=None
        self.minimum_sample_us=0
        self.last_packet_ns=None
        self.last_voter_ns=None
        self.last_reset=None
        self.last_odometry_reset=None
        self.last_odometry_time=None
        self.packet_count=0
        self.voter_count=0
        self.odometry_count=0
        self.latencies=[]
        self.actions=[]
        self.first_fault=None
        self.transport_ended=False

    @property
    def state(self):
        if not self.active: return "WARMUP"
        if self.faults: return "LATCHED"
        if self.packet_count<2 or self.last_voter_ns is None: return "PRIMING"
        return "OPEN"

    def fault(self,reason,now_ns,**details):
        if not self.active: return
        self.faults.setdefault(reason,dict(observed_host_ns=now_ns,**details))
        if self.first_fault is None:
            self.first_fault=dict(reason=reason,observed_host_ns=now_ns,**details)
            self.actions.append(dict(action="STOP_DIAGNOSTIC",session_id=self.session_id,
                                     reason=reason,detected_host_ns=now_ns))

    def activate(self,now_ns,minimum_sample_us):
        if self.active: raise RuntimeError("new study requires a new supervisor instance")
        self.active=True
        self.started_ns=now_ns
        self.minimum_sample_us=minimum_sample_us
        if self.begin_count!=1:
            self.fault("native_session_handshake",now_ns,begin_count=self.begin_count)
        if self.transport_ended:
            self.fault("diagnostic_transport_closed",now_ns)

    def transport_closed(self,now_ns):
        self.transport_ended=True
        self.fault("diagnostic_transport_closed",now_ns)

    def feed(self,line,now_ns):
        try:
            parsed=parse_line(line)
            if parsed is None: return
            kind,values=parsed
        except (ValueError,AssertionError):
            self.fault("malformed_diagnostic",now_ns)
            return
        sent_ns=values[0]
        if sent_ns<=0 or now_ns<sent_ns:
            self.fault("invalid_host_clock",now_ns,sent_host_ns=sent_ns)
            return
        age=now_ns-sent_ns
        self.latencies.append(age)
        if self.active and age>self.max_delivery_ns:
            self.fault("diagnostic_delivery_stale",now_ns,delivery_ns=age)
            return
        if kind=="B":
            self.begin_count+=1
            if self.active: self.fault("native_session_restart",now_ns)
            return
        if kind=="P":
            _,sample,gyro,accel,reset=values
            if not self.active:
                self.last_reset=reset
                return
            if sample<self.minimum_sample_us: return
            if self.last_reset is not None and reset!=self.last_reset:
                self.fault("estimator_reset",now_ns,previous=self.last_reset,current=reset)
            self.last_reset=reset
            self.monitor.packet(sample,gyro,accel)
            for reason,details in self.monitor.faults.items():
                self.fault(reason,now_ns,packet_details=details)
            self.last_packet_ns=now_ns
            self.packet_count+=1
        elif kind=="V":
            _,sample,a,g,af,gf=values
            if not self.active or sample<self.minimum_sample_us: return
            self.monitor.voter(sample,a,g,af,gf)
            if a<0 or g<0:
                self.fault("native_sensor_invalid",now_ns,source_host_ns=sent_ns,
                           selected=[a,g],flags=[af,gf],simulation_us=sample)
            self.last_voter_ns=now_ns
            self.voter_count+=1

    def odometry(self,sample_us,reset,now_ns):
        self.odometry_count+=1
        if self.active:
            if self.last_odometry_reset is not None and reset!=self.last_odometry_reset:
                self.fault("mavlink_estimator_reset",now_ns,previous=self.last_odometry_reset,current=reset)
            if self.last_odometry_time is not None and sample_us<self.last_odometry_time:
                self.fault("mavlink_time_rewind",now_ns)
        self.last_odometry_reset=reset
        self.last_odometry_time=sample_us

    def tick(self,now_ns):
        if not self.active: return
        for name,last in (("input_silence",self.last_packet_ns),("voter_silence",self.last_voter_ns)):
            if now_ns-(last if last is not None else self.started_ns)>self.silence_ns:
                self.fault(name,now_ns,silence_ns=now_ns-(last if last is not None else self.started_ns))

    def report(self):
        ordered=sorted(self.latencies)
        latency=(dict(samples=len(ordered),median_ns=ordered[len(ordered)//2],
            p95_ns=ordered[max(0,math.ceil(.95*len(ordered))-1)],maximum_ns=ordered[-1]) if ordered else None)
        return dict(session_id=self.session_id,state=self.state,active=self.active,faults=self.faults,
            first_fault=self.first_fault,stop_actions=self.actions,packet_records=self.packet_count,
            voter_records=self.voter_count,odometry_records=self.odometry_count,begin_count=self.begin_count,
            last_native_reset=self.last_reset,last_mavlink_reset=self.last_odometry_reset,
            silence_threshold_ns=self.silence_ns,max_delivery_ns=self.max_delivery_ns,
            transport_ended=self.transport_ended,
            diagnostic_delivery_latency=latency,transport="owned SITL stdout pipe; no production flight connection")
