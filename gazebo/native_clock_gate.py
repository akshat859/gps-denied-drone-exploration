"""Live native confirmation gate. Native-reported convergence is mandatory."""
import re


class NativeClockGate:
    def __init__(self,epoch_us=5_000_000):
        self.epoch_us=epoch_us
        self.active=False
        self.activation_host_ns=None
        self.session=None
        self.sequence=None
        self.last_received_ns=None
        self.last_sent_ns=None
        self.confirmed=False
        self.first_fault=None
        self.view={}
        self._publish()

    def _publish(self):
        self.view=dict(confirmed=self.confirmed,fault=self.first_fault,session=self.session,
            received_ns=self.last_received_ns,sent_ns=self.last_sent_ns,sequence=self.sequence)

    def fault(self,reason,now,**details):
        if self.first_fault is None: self.first_fault=dict(reason=reason,host_ns=now,**details)
        self._publish()

    def activate(self,now):
        if not self.active: self.active=True; self.activation_host_ns=now

    def feed(self,line,now):
        match=re.search(r"CLOCKSYNC,S,([-0-9,]+)",line)
        try:
            values=list(map(int,match[1].rstrip(",").split(","))) if match else []
            if len(values)!=8: raise ValueError()
            sent,session,native,remote,sequence,converged,offset,rtt=values
            if min(sent,session,native,remote)<=0 or sequence<0 or converged not in (0,1) or rtt<0 or now<sent:
                raise ValueError()
        except (ValueError,TypeError):
            self.fault("malformed_native_clock_confirmation",now)
            return
        if self.session is not None and session!=self.session:
            self.fault("native_clock_session_changed",now,previous=self.session,current=session)
        if self.sequence is not None and sequence<self.sequence:
            self.fault("native_clock_sequence_rewind",now)
        if self.confirmed and not converged:
            self.fault("native_synchronization_lost",now)
        if converged and (sequence<500 or abs(offset+self.epoch_us)>8000
                or rtt<10000 and abs(remote-native-self.epoch_us)>10000):
            self.fault("invalid_native_clock_conversion",now)
        if self.active and now-sent>100_000_000:
            self.fault("native_clock_delivery_stale",now)
        accepted=rtt<10000 and (self.sequence is None or sequence>self.sequence)
        self.session=session; self.sequence=sequence
        if accepted:
            self.last_received_ns=now; self.last_sent_ns=sent
        self.confirmed=bool(converged and sequence>=500)
        self._publish()

    def tick(self,now):
        if self.active and not self.first_fault:
            last=self.last_received_ns if self.last_received_ns is not None else self.activation_host_ns
            if now-last>250_000_000: self.fault("native_clock_silence",now)

    def ready(self,now):
        view=self.view
        return bool(view["confirmed"] and not view["fault"] and view["sent_ns"] is not None
            and 0<=now-view["sent_ns"]<=100_000_000 and 0<=now-view["received_ns"]<=250_000_000)
