"""Opt-in local SITL command adapter; the historical flight runner is unchanged.

One I/O thread owns pymavlink receive, encoding and UDP writes. Controller calls
enqueue ordinary messages; a latched stop inhibits mission messages atomically
and wakes the owner directly. This is not an airborne-qualified controller.
"""
import json
import math
import queue
import threading
import time
from collections import Counter,deque
from pathlib import Path

from drone_inspection.gps_denied_hover import Hover


def host_ns():
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)


class SupervisionAbort(RuntimeError):
    pass


def mission_message(name,args):
    if name in ("heartbeat_send","odometry_send","timesync_send"): return False
    if name=="command_long_send":
        command=args[2]
        return command not in (21,511) and not (command==400 and args[4]==0)
    return True


class QueuedMav:
    def __init__(self,owner): self.owner=owner

    def __getattr__(self,name):
        if not name.endswith("_send"): raise AttributeError(name)
        return lambda *args,**kwargs:self.owner.enqueue(name,args,kwargs)


class SupervisedTransport:
    def __init__(self,raw,output,*,message_listener=None,allow_arming=False,admission_check=None):
        self.raw=raw
        self.output=Path(output)
        self.listener=message_listener
        self.allow_arming=allow_arming
        self.admission_check=admission_check
        self.mav=QueuedMav(self)
        self.lock=threading.RLock()
        self.wake=threading.Event()
        self.stopping=threading.Event()
        self.stop_finished=threading.Event()
        self.incoming=queue.Queue(maxsize=10000)
        self.pending=deque()
        self.qualification="WARMUP"
        self.stop_request=None
        self.stop_attempt=None
        self.ack=None
        self.last_heartbeat=None
        self.sent=Counter()
        self.rejected=Counter()
        self.discarded=Counter()
        self.events=[]
        self.errors=[]
        self.last_mission_send_ns=None
        self.thread=threading.Thread(target=self._work,name="supervised-mavlink-owner")
        self.thread.start()

    def set_qualification(self,state):
        with self.lock:
            if self.stop_request is None: self.qualification=state

    def require_open(self):
        with self.lock:
            if self.stopping.is_set() or self.qualification!="OPEN" or self.stop_request is not None:
                raise SupervisionAbort(f"supervision inhibits route work: {self.qualification}")
            if self.admission_check is not None and not self.admission_check("route_entry",()):
                raise SupervisionAbort("additional route admission gate is closed")

    def enqueue(self,name,args,kwargs):
        with self.lock:
            if self.stopping.is_set(): raise SupervisionAbort("supervised transport is closed")
            if name=="command_long_send" and args[2]==400 and args[4]>0 and not self.allow_arming:
                self.rejected["arming_disabled"]+=1
                raise SupervisionAbort("this simulator command-path study cannot arm")
            if name=="command_long_send" and args[2]==21 and self.stop_request is not None:
                self.rejected["duplicate_landing_request"]+=1
                return
            if mission_message(name,args) and (self.qualification!="OPEN" or self.stop_request is not None):
                self.rejected[name]+=1
                raise SupervisionAbort("supervision inhibits mission command")
            if self.admission_check is not None and not self.admission_check(name,args):
                self.rejected[name]+=1
                raise SupervisionAbort("additional command admission gate is closed")
            if len(self.pending)>=2000:
                self.request_stop(dict(action="LAND_AND_INHIBIT",reason="command_queue_overflow",detected_host_ns=host_ns()))
                raise SupervisionAbort("supervised command queue overflow")
            self.pending.append((name,args,kwargs))
            self.wake.set()

    def request_stop(self,request):
        with self.lock:
            if self.stop_request is not None: return
            self.stop_request=dict(request)
            self.stop_request["enqueued_host_ns"]=host_ns()
            self.qualification="LATCHED"
            retained=deque()
            for item in self.pending:
                if mission_message(item[0],item[1]) or item[0]=="command_long_send" and item[1][2]==21:
                    self.discarded[item[0]]+=1
                else: retained.append(item)
            self.pending=retained
            self.events.append(dict(kind="routes_inhibited",host_ns=host_ns()))
            self.wake.set()

    def _send_stop(self):
        now=host_ns()
        self.stop_attempt=dict(started_host_ns=now,qualified_as="local SITL command API call; ACK required to establish acceptance")
        heartbeat=self.last_heartbeat
        if not self.allow_arming and (heartbeat is None or heartbeat["armed"] or now-heartbeat["host_ns"]>2_000_000_000):
            self.stop_attempt["error"]="fresh unarmed PX4 heartbeat required"
            self.errors.append(self.stop_attempt["error"])
            return
        self.raw.mav.command_long_send(1,1,21,0,0,0,0,math.nan,math.nan,math.nan,math.nan)
        self.stop_attempt["api_completed_host_ns"]=host_ns()
        self.sent["supervisor_land"]+=1
        self.events.append(dict(kind="land_api_completed",host_ns=self.stop_attempt["api_completed_host_ns"]))

    def _receive(self,message):
        now=host_ns()
        if (message.get_srcSystem(),message.get_srcComponent())!=(1,1): return
        with self.lock:
            if message.get_type()=="HEARTBEAT" and message.autopilot==12:
                self.last_heartbeat=dict(host_ns=now,armed=bool(message.base_mode & 128),custom_mode=int(message.custom_mode))
                if self.last_heartbeat["armed"] and not self.allow_arming:
                    self.errors.append("unexpected armed heartbeat")
                    self.request_stop(dict(action="LAND_AND_INHIBIT",reason="unexpected_armed_state",detected_host_ns=now))
            elif message.get_type()=="COMMAND_ACK" and message.command==21 and self.stop_attempt is not None:
                self.ack=dict(received_host_ns=now,result=int(message.result),command=21,
                    target_system=int(getattr(message,"target_system",0)))
                self.events.append(dict(kind="land_ack_received",host_ns=now,result=int(message.result)))
        if self.listener is not None: self.listener(message)
        try: self.incoming.put_nowait(message)
        except queue.Full:
            with self.lock:
                self.errors.append("controller receive queue overflow")
                self.request_stop(dict(action="LAND_AND_INHIBIT",reason="controller_receive_overflow",detected_host_ns=now))

    def _work(self):
        try:
            while not self.stopping.is_set():
                self.wake.clear()
                with self.lock:
                    if self.stop_request is not None and self.stop_attempt is None:
                        try: self._send_stop()
                        finally: self.stop_finished.set()
                    if self.pending:
                        name,args,kwargs=self.pending.popleft()
                        # Check again at transmission: queued work is not permission.
                        if mission_message(name,args) and (self.stop_request is not None or self.qualification!="OPEN"):
                            self.discarded[name]+=1
                        elif self.admission_check is not None and not self.admission_check(name,args):
                            self.discarded[name]+=1
                        else:
                            getattr(self.raw.mav,name)(*args,**kwargs)
                            self.sent[name]+=1
                            if mission_message(name,args): self.last_mission_send_ns=host_ns()
                    more=bool(self.pending)
                self.service_io()
                for _ in range(200):
                    message=self.raw.recv_match()
                    if message is None: break
                    self._receive(message)
                if not more: self.wake.wait(.005)
        except BaseException as error:
            with self.lock:
                self.errors.append(repr(error))
                self.request_stop(dict(action="LAND_AND_INHIBIT",reason="mavlink_owner_failure",detected_host_ns=host_ns()))
        finally:
            self.raw.close()

    def service_io(self):
        """Service optional time-sensitive work on the existing MAVLink owner thread."""

    def recv_match(self,*,blocking=False,timeout=None):
        try:
            return self.incoming.get(timeout=timeout) if blocking else self.incoming.get_nowait()
        except queue.Empty: return None

    def report(self):
        with self.lock:
            result=dict(qualification=self.qualification,stop_request=self.stop_request,
                stop_attempt=self.stop_attempt,land_ack=self.ack,last_heartbeat=self.last_heartbeat,
                messages_sent=dict(self.sent),messages_rejected=dict(self.rejected),queued_messages_discarded=dict(self.discarded),
                last_mission_send_host_ns=self.last_mission_send_ns,events=self.events,errors=self.errors,
                single_io_owner=True,simulation_only=True,arming_allowed=self.allow_arming,
                physical_landing_proven=False)
            if self.stop_attempt and "api_completed_host_ns" in self.stop_attempt:
                result["detection_to_land_api_ms"]=(self.stop_attempt["api_completed_host_ns"]-self.stop_request["detected_host_ns"])/1e6
                if self.ack:
                    result["land_api_to_ack_ms"]=(self.ack["received_host_ns"]-self.stop_attempt["api_completed_host_ns"])/1e6
            return result

    def close(self):
        self.stopping.set()
        self.wake.set()
        self.thread.join(timeout=5)
        if self.thread.is_alive(): raise RuntimeError("MAVLink owner did not stop")
        (self.output/"offboard-transport.json").write_text(json.dumps(self.report(),indent=2)+"\n")


class BoundMavutil:
    def __init__(self,mavutil,transport):
        self.mavlink=mavutil.mavlink
        self.transport=transport

    def mavlink_connection(self,endpoint,**kwargs):
        if endpoint!="udpin:127.0.0.1:14550": raise ValueError("adapter is restricted to the owned local SITL endpoint")
        return self.transport


class SupervisedHover(Hover):
    """Use the existing Hover implementation through an opt-in guarded transport."""
    def __init__(self,mavutil,transport,run,**kwargs):
        self.supervision=transport
        super().__init__(BoundMavutil(mavutil,transport),run,**kwargs)

    def pump(self,target=None,yaw=None):
        if target is not None: self.supervision.require_open()
        return super().pump(target,yaw)

    def can_track(self):
        return self.supervision.qualification=="OPEN" and super().can_track()

    def fly_registered_leg(self,*args,**kwargs):
        self.supervision.require_open()
        return super().fly_registered_leg(*args,**kwargs)

    def move_leg(self,*args,**kwargs):
        self.supervision.require_open()
        return super().move_leg(*args,**kwargs)

    def run_hover(self,*args,**kwargs):
        deadline=time.monotonic()+90
        while self.supervision.qualification!="OPEN":
            if self.supervision.stop_request is not None or time.monotonic()>=deadline:
                raise SupervisionAbort("supervision did not qualify before the mission")
            self.pump()
            time.sleep(.02)
        return super().run_hover(*args,**kwargs)
