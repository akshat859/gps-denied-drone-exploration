"""Pipe reader and live diagnostic worker for owned unarmed SITL trials."""
import json
import queue
import threading
import time
import uuid
from pathlib import Path
from gazebo.async_audit_writer import AsyncAuditWriter
from gazebo.live_imu_supervisor import LiveImuSupervisor


def host_ns():
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)


class LiveSupervisorObserver:
    async_console = False

    def __init__(self,output,duration,*,suppress_at_s=None):
        self.output=Path(output)
        self.duration=duration
        self.suppress_at_s=suppress_at_s
        self.session_id=str(uuid.uuid4())
        self.core=LiveImuSupervisor(self.session_id)
        self.lock=threading.RLock()
        self.messages=queue.Queue(maxsize=50000)
        self.stop_requests=queue.Queue()
        self.reader_done=threading.Event()
        self.reader=None
        self.worker=None
        self.started=False
        self.closed=False
        self.overflow=False
        self.suppress_until_ns=0
        self.suppression=None
        self.suppressed_records=0
        self.issued_actions=0
        self.land_request=None
        self.land_ack=None
        self.work_ticks=0
        self.closed_work_ticks=0
        self.transitions=[]
        self.last_state="WARMUP"
        self.errors=[]

    def event(self,kind,**details):
        record=dict(kind=kind,observed_host_ns=host_ns(),**details)
        self.audit.append("events",json.dumps(record)+"\n")

    def start(self,pipe,log_stream):
        self.audit=AsyncAuditWriter(self.output,console_stream=log_stream if self.async_console else None)
        self.started=True
        self.event("observer_started",session_id=self.session_id)
        def read():
            try:
                for line in pipe:
                    received=host_ns()
                    if self.async_console:
                        self.audit.append("console",line)
                    else:
                        log_stream.write(line)
                        log_stream.flush()
                    if "SUPERVISOR," not in line: continue
                    logged=host_ns()
                    with self.lock:
                        suppressed=received<self.suppress_until_ns
                    queued=host_ns()
                    try: self.messages.put_nowait((line,received,suppressed,logged,queued))
                    except queue.Full: self.overflow=True
            except BaseException as error:
                self.errors.append(repr(error))
            finally:
                self.reader_done.set()
                pipe.close()
        def work():
            try:
                while not self.reader_done.is_set() or not self.messages.empty():
                    try: item=self.messages.get(timeout=.005)
                    except queue.Empty: item=None
                    dequeued=host_ns() if item else None
                    with self.lock:
                        now=host_ns()
                        if item:
                            line,received,suppressed,logged,queued=item
                            if suppressed: self.suppressed_records+=1
                            elif not self.closed: self.core.feed(line,now)
                            console_stage={"console_queued_host_ns" if self.async_console
                                           else "log_flushed_host_ns":logged}
                            self.audit.append("telemetry",json.dumps(dict(received_host_ns=received,
                                **console_stage,before_enqueue_host_ns=queued,
                                dequeued_host_ns=dequeued,processed_host_ns=now,
                                suppressed=suppressed,record=line.strip()))+"\n")
                        if not self.closed:
                            if self.overflow: self.core.fault("observer_queue_overflow",now)
                            if self.audit.failed.is_set(): self.core.fault("observer_audit_failure",now)
                            self.core.tick(now)
                        self.publish_state()
                with self.lock:
                    if not self.closed:
                        self.core.transport_closed(host_ns())
                        self.publish_state()
            except BaseException as error:
                with self.lock:
                    self.errors.append(repr(error))
                    self.core.fault("observer_worker_failure",host_ns())
                    self.publish_state()
        self.reader=threading.Thread(target=read,name="px4-diagnostic-reader")
        self.worker=threading.Thread(target=work,name="imu-live-supervisor")
        self.reader.start()
        self.worker.start()

    def publish_state(self):
        if self.core.state!=self.last_state:
            self.last_state=self.core.state
            row=dict(state=self.last_state,observed_host_ns=host_ns())
            self.transitions.append(row)
            self.event("supervisor_state",state=self.last_state)
        while self.issued_actions<len(self.core.actions):
            action=self.core.actions[self.issued_actions]
            self.issued_actions+=1
            self.stop_requests.put(action)
            self.event("stop_requested",request=action)

    def on_sim_time(self,start_ms,current_ms):
        now=host_ns()
        elapsed=(current_ms-start_ms)/1000
        with self.lock:
            if not self.core.active and elapsed>=20:
                self.core.activate(now,current_ms*1000)
                self.event("study_activated",simulation_ms=current_ms)
            if self.suppress_at_s is not None and self.suppression is None and elapsed>=self.suppress_at_s:
                self.suppress_until_ns=now+450_000_000
                self.suppression=dict(start_host_ns=now,end_host_ns=self.suppress_until_ns,
                    simulation_ms=current_ms,scope="diagnostic feed only; original PX4 log retained")
                self.event("diagnostic_feed_suppressed",**self.suppression)
            if self.core.state=="OPEN": self.work_ticks+=1
            elif self.core.state=="LATCHED": self.closed_work_ticks+=1
            if not self.closed and elapsed>=self.duration:
                self.closed=True
                self.event("study_window_closed",simulation_ms=current_ms,state=self.core.state)
            self.publish_state()

    def on_message(self,message):
        now=host_ns()
        with self.lock:
            if message.get_type()=="ODOMETRY" and not self.closed:
                self.core.odometry(int(message.time_usec),int(message.reset_counter),now)
            elif message.get_type()=="COMMAND_ACK" and message.command==21 and self.land_request is not None:
                self.land_ack=dict(result=int(message.result),received_host_ns=now,
                    command=int(message.command),target_system=int(getattr(message,"target_system",0)))
                self.event("land_command_ack",ack=self.land_ack)
            self.publish_state()

    def request_odometry(self,link,mav):
        link.mav.command_long_send(1,1,mav.MAV_CMD_SET_MESSAGE_INTERVAL,0,
            mav.MAVLINK_MSG_ID_ODOMETRY,50000,0,0,0,0,0)

    def process_stop_requests(self,link,mav,*,unarmed_heartbeat_verified):
        while True:
            try: request=self.stop_requests.get_nowait()
            except queue.Empty: break
            if not unarmed_heartbeat_verified:
                raise RuntimeError("unarmed supervisor command-path test lacks an unarmed heartbeat")
            with self.lock:
                assert self.land_request is None
                self.land_request=dict(command=21,sent_host_ns=host_ns(),request=request,
                    qualified_as="unarmed command-path test; does not demonstrate airborne landing")
                link.mav.command_long_send(1,1,mav.MAV_CMD_NAV_LAND,0,0,0,0,
                    float("nan"),float("nan"),float("nan"),float("nan"))
                self.event("land_command_sent_unarmed",request=self.land_request)

    def finish(self):
        if not self.started: return
        self.reader.join(timeout=5)
        self.worker.join(timeout=5)
        if self.reader.is_alive() or self.worker.is_alive():
            raise RuntimeError("diagnostic observer did not stop after PX4 log closure")
        self.audit.close()
        with self.lock:
            report=self.core.report()
            report.update(case_duration_sim_s=self.duration,study_window_closed=self.closed,
                state_transitions=self.transitions,diagnostic_work_ticks=self.work_ticks,
                work_ticks_inhibited_after_latch=self.closed_work_ticks,
                land_request=self.land_request,land_ack=self.land_ack,suppression=self.suppression,
                suppressed_diagnostic_records=self.suppressed_records,reader_or_worker_errors=self.errors,
                queue_overflow=self.overflow,simulator_armed_by_supervisor=False,audit_writer=self.audit.report())
            (self.output/"live-supervisor.json").write_text(json.dumps(report,indent=2)+"\n")
