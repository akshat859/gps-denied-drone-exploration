import unittest

from gazebo.analyze_crash_imu_evidence import RECORD, audit_streams, audit_ulog, read_samples
from gazebo.analyze_imu_delivery import float_key


def record(stamp, seq, status=3, dt=0, host=50):
    return RECORD.pack(stamp, stamp, host, 1., 2., 3., -1., -2., -3., seq, status, dt, dt)


class CrashImuEvidenceTests(unittest.TestCase):
    def setUp(self):
        self.source = {stamp: (float_key(1, 2, 3), float_key(-1, -2, -3)) for stamp in (100, 4100)}

    def test_complete_raw_and_integrated_evidence(self):
        raw = read_samples(record(100, 1) + record(4100, 2))
        integrated = read_samples(record(100, 1, 1, 4000) + record(4100, 2, 1, 4000))
        scores = audit_streams(dict(raw=raw, integrator=integrated, estimator=integrated), self.source, 100, 4100, 51)
        self.assertTrue(all(row['complete'] for row in scores.values()))

    def test_truncated_duplicate_and_missing_sequence_fail(self):
        for broken in (record(100, 1)[:-1], record(100, 1) + record(100, 2),
                       record(100, 1) + record(4100, 3)):
            with self.subTest(broken=broken), self.assertRaises(ValueError):
                read_samples(broken)

    def test_missing_final_sample_wrong_value_and_late_record_fail(self):
        raw = read_samples(record(100, 1))
        result = audit_streams(dict(raw=raw), self.source, 100, 4100, 60)
        self.assertEqual(result['raw']['missing_us'], [4100])
        self.source[100] = (float_key(7, 2, 3), float_key(-1, -2, -3))
        raw = read_samples(record(100, 1) + record(4100, 2, host=60))
        result = audit_streams(dict(raw=raw), self.source, 100, 4100, 60)
        self.assertEqual(result['raw']['invalid_us'], [100, 4100])

    def test_bad_publication_status_and_integration_interval_fail(self):
        raw = read_samples(record(100, 1, status=1) + record(4100, 2))
        estimator = read_samples(record(100, 1, 1, 4000) + record(4100, 2, 1, 8000))
        result = audit_streams(dict(raw=raw, estimator=estimator), self.source, 100, 4100, None)
        self.assertEqual(result['raw']['invalid_us'], [100])
        self.assertEqual(result['estimator']['invalid_us'], [4100])

    def test_ulog_overlap_detects_corruption_and_reports_omission(self):
        raw = read_samples(record(100, 1) + record(4100, 2))
        integrated = read_samples(record(100, 1, 1, 4000) + record(4100, 2, 1, 4000))
        raw_fields = dict(timestamp_sample=[100], timestamp=[100])
        raw_accel = dict(raw_fields, x=[1.], y=[2.], z=[3.])
        raw_gyro = dict(raw_fields, x=[-1.], y=[-2.], z=[-3.])
        integrator = dict(raw_fields, delta_velocity_dt=[4000], delta_angle_dt=[4000])
        estimator = dict(timestamp=[100], accelerometer_integral_dt=[4000], gyro_integral_dt=[4000])
        for target, names in ((integrator, ('delta_velocity', 'delta_angle')),
                              (estimator, ('accelerometer_m_s2', 'gyro_rad'))):
            for field, vector in zip(names, ((1., 2., 3.), (-1., -2., -3.)), strict=True):
                target.update({f'{field}[{axis}]': [value] for axis, value in enumerate(vector)})
        estimator['gyro_rad[0]'] = [9.]
        datasets = dict(sensor_accel=raw_accel, sensor_gyro=raw_gyro, vehicle_imu=integrator, sensor_combined=estimator)

        class Log:
            def get_dataset(self, name):
                return type('Dataset', (), {'data': datasets[name]})()

        result = audit_ulog(Log(), dict(raw=raw, integrator=integrated, estimator=integrated), self.source)
        self.assertEqual(result['sensor_combined']['disagreements_us'], [100])
        self.assertEqual(result['sensor_accel']['disagreements_us'], [])
        self.assertTrue(all(row['missing_from_original_ulog_us'] == [4100] for row in result.values()))
