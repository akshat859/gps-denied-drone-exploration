import unittest
from types import SimpleNamespace
from gazebo.capture_odometry_timestamp_contract import GroundMav,probe_sample_us


class OdometryTimestampContractTests(unittest.TestCase):
    def test_probe_retains_declared_measurement_age(self):
        self.assertEqual([probe_sample_us(1000,i) for i in range(3)],[1000000,960000,920000])
        with self.assertRaises(ValueError): probe_sample_us(20,2)

    def test_ground_adapter_rejects_arm_mode_and_landing_commands(self):
        mav=GroundMav(SimpleNamespace(command_long_send=lambda *args:None))
        for command in (400,176,21):
            with self.assertRaises(RuntimeError): mav.command_long_send(1,1,command,0,1,0,0,0,0,0,0)

    def test_ground_adapter_passes_only_message_interval_request(self):
        calls=[]
        mav=GroundMav(SimpleNamespace(command_long_send=lambda *args:calls.append(args)))
        mav.command_long_send(1,1,511,0,31,100000,0,0,0,0,0)
        self.assertEqual(len(calls),1)


if __name__=="__main__": unittest.main()
