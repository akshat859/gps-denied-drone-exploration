"""Experimental clock peer for an owned unarmed simulator; no MAVLink writes here.

The peer clock is Gazebo /clock plus a declared epoch. PROBING means sufficient
replies were sent to attempt ground probes, not that native convergence is proven.
Native convergence and age preservation require the independent ULog audit.
"""
import json
import os
from pathlib import Path
import subprocess
import threading
import time

from gazebo.check_imu_ground import stop


EPOCH_NS=5_000_000_000
MAX_CLOCK_AGE_NS=100_000_000
SILENCE_NS=250_000_000
MAX_REQUEST_LEAD_NS=8_000_000
MAX_MEASUREMENT_AGE_NS=180_000_000


def host_ns(): return time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)


class ClockUnavailable(RuntimeError): pass


class ClockGuard:
    def __init__(self,epoch_ns=EPOCH_NS):
        self.lock=threading.RLock()
        self.epoch_ns=epoch_ns
        self.first_sim_ns=None
        self.sim_ns=None
        self.advance_host_ns=None
        self.peer_ns=None
        self.peer_host_ns=None
        self.reply_count=0
        self.first_fault=None
        self.probe_phase=False
        self.view={}
        self._publish()

    def _publish(self):
        self.view=dict(sim_ns=self.sim_ns,advance_host_ns=self.advance_host_ns,
            peer_host_ns=self.peer_host_ns,first_fault=self.first_fault,probe_phase=self.probe_phase)

    @property
    def state(self):
        return "LATCHED" if self.first_fault else "PROBING" if self.probe_phase else "PRIMING"

    def fault(self,reason,now,**details):
        with self.lock:
            if self.first_fault is None: self.first_fault=dict(reason=reason,host_ns=now,**details)
            self._publish()

    def clock(self,stamp,now):
        with self.lock:
            if stamp<0 or self.sim_ns is not None and stamp<self.sim_ns:
                self.fault("clock_rewind",now,previous=self.sim_ns,current=stamp)
                return
            if self.first_sim_ns is None: self.first_sim_ns=stamp
            if self.sim_ns is None or stamp>self.sim_ns:
                self.sim_ns=stamp
                self.advance_host_ns=now
            self._publish()

    def check(self,now):
        with self.lock:
            if self.probe_phase:
                if now-self.advance_host_ns>SILENCE_NS: self.fault("clock_silence",now)
                elif self.peer_host_ns is None or now-self.peer_host_ns>SILENCE_NS:
                    self.fault("peer_silence",now)
            return self.state

    def peer(self,request_ns,now):
        with self.lock:
            if request_ns<=0 or self.peer_ns is not None and request_ns<self.peer_ns:
                self.fault("peer_clock_rewind_or_restart",now,previous=self.peer_ns,current=request_ns)
            self.peer_ns=request_ns
            self.peer_host_ns=now
            self._publish()

    def reply_stamp(self,request_ns,now):
        with self.lock:
            self.check(now)
            if self.first_fault or self.sim_ns is None or now-self.advance_host_ns>MAX_CLOCK_AGE_NS:
                raise ClockUnavailable("no fresh clock for synchronization")
            # Do not echo request time as remote time or extrapolate a stale clock.
            lead=self.sim_ns-request_ns
            if not 0<=lead<=MAX_REQUEST_LEAD_NS:
                raise ClockUnavailable("clock observation does not cover this request")
            return self.sim_ns+self.epoch_ns

    def replied(self,now):
        with self.lock:
            self.reply_count+=1
            if (not self.first_fault and self.reply_count>=600 and self.first_sim_ns is not None
                    and self.sim_ns-self.first_sim_ns>=20_000_000_000):
                self.probe_phase=True
            self._publish()

    def require_probe(self,now):
        with self.lock:
            self.check(now)
            if (self.state!="PROBING" or now-self.advance_host_ns>MAX_CLOCK_AGE_NS
                    or now-self.peer_host_ns>MAX_CLOCK_AGE_NS):
                raise ClockUnavailable("ground probes inhibited")

    def require_sample(self,sample_us,now):
        with self.lock:
            self.require_probe(now)
            age=self.sim_ns+self.epoch_ns-int(sample_us)*1000
            if age<0:
                self.fault("future_measurement",now,age_ns=age)
                raise ClockUnavailable("future acquisition timestamp")
            if age>MAX_MEASUREMENT_AGE_NS:
                self.fault("stale_measurement",now,age_ns=age)
                raise ClockUnavailable("stale acquisition timestamp")
            return sample_us


class GazeboClockPeer:
    on_observation = None
    def __init__(self,guard,partition,*,suppress_until=lambda:0,guard_clock_transform=None,native_reader=None):
        if not partition.startswith(("inspection_imu_delivery_","inspection_supervised_lifecycle_")):
            raise ValueError("clock reader requires an owned simulator-test partition")
        self.guard=guard
        self.suppress_until=suppress_until
        self.guard_clock_transform=guard_clock_transform
        self.stop_event=threading.Event()
        self.records=[]
        self.errors=[]
        self.native_reader=native_reader
        env=dict(os.environ,GZ_PARTITION=partition)
        command=[str(native_reader)] if native_reader is not None else ["gz","topic","-e","-t","/clock","--json-output"]
        self.process=subprocess.Popen(command,
            env=env,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,bufsize=1,start_new_session=True)
        self.reader=threading.Thread(target=self._read,name="owned-gazebo-clock-reader")
        self.watchdog=threading.Thread(target=self._watch,name="owned-clock-watchdog")
        self.reader.start(); self.watchdog.start()

    def _read(self):
        try:
            for line in self.process.stdout:
                now=host_ns()
                native_fields={}
                if self.native_reader is not None:
                    stamp,observed=map(int,line.split())
                    if not 0 <= stamp or not 0 < observed <= now:
                        raise ValueError("Invalid native clock observation")
                    native_fields["native_received_host_ns"]=observed
                else:
                    clock=json.loads(line)["sim"]
                    stamp=int(clock.get("sec",0))*1_000_000_000+int(clock.get("nsec",0))
                suppressed=now<self.suppress_until()
                guarded=self.guard_clock_transform(stamp,now) if self.guard_clock_transform is not None else stamp
                self.records.append(dict(host_ns=now,simulation_ns=stamp,suppressed=suppressed,
                                         guard_simulation_ns=guarded,**native_fields))
                if not suppressed:
                    self.guard.clock(guarded,now)
                    notify = self.on_observation
                    if notify is not None:
                        notify(guarded)
            if not self.stop_event.is_set(): self.guard.fault("clock_transport_closed",host_ns())
        except BaseException as error:
            self.errors.append(repr(error))
            self.guard.fault("clock_reader_error",host_ns())

    def _watch(self):
        while not self.stop_event.wait(.005): self.guard.check(host_ns())

    def close(self,output):
        self.stop_event.set()
        stop(self.process)
        self.reader.join(timeout=5); self.watchdog.join(timeout=5)
        if self.reader.is_alive() or self.watchdog.is_alive(): raise RuntimeError("owned clock workers failed to stop")
        with (Path(output)/"peer-clock.jsonl").open("w") as stream:
            for record in self.records: stream.write(json.dumps(record)+"\n")
        (Path(output)/"peer-clock-stderr.log").write_text(self.process.stderr.read())
