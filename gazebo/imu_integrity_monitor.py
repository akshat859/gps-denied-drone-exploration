"""Offline prototype of a latched IMU input gate; not wired to flight control.

The timestamp is the gyro sample time, so continuity is checked against the
gyro integral. Acceleration may have a separate sampling interval. This does
not replace sensor-age, pose-quality or actual-clearance checks.
"""


class ImuIntegrityMonitor:
    def __init__(self):
        self.previous_sample_us=None
        self.faults={}

    @property
    def continue_allowed(self):
        return not self.faults

    def latch(self,reason,time_us,**details):
        self.faults.setdefault(reason,dict(time_us=time_us,**details))

    def packet(self,sample_us,gyro_dt_us,accel_dt_us):
        if any(type(v) is not int or v<=0 for v in (sample_us,gyro_dt_us,accel_dt_us)):
            self.latch("invalid_packet_fields",sample_us)
            return
        if max(gyro_dt_us,accel_dt_us)>20_000:
            self.latch("oversized_integral",sample_us,gyro_dt_us=gyro_dt_us,accel_dt_us=accel_dt_us)
        if self.previous_sample_us is not None:
            interval=sample_us-self.previous_sample_us
            if interval<=0:
                self.latch("nonmonotonic_sample",sample_us,interval_us=interval)
            elif abs(interval-gyro_dt_us)>1:
                self.latch("uncovered_or_overlapping_gyro_time",sample_us,
                           timestamp_interval_us=interval,gyro_dt_us=gyro_dt_us)
        self.previous_sample_us=sample_us

    def voter(self,time_us,accel_selected,gyro_selected,accel_flags,gyro_flags):
        if accel_selected<0 or gyro_selected<0:
            self.latch("invalid_sensor_selection",time_us,accel_selected=accel_selected,
                gyro_selected=gyro_selected,accel_flags=accel_flags,gyro_flags=gyro_flags)
