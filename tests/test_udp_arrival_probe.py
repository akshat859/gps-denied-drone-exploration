import socket
import sys
import unittest

from gazebo.udp_arrival_probe import UdpArrivalProbe


@unittest.skipUnless(sys.platform == 'linux', 'Linux UDP timestamp ancillary data')
class UdpArrivalProbeTests(unittest.TestCase):
    def test_attributes_kernel_time_to_the_matching_received_frame(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            receiver.bind(('127.0.0.1', 0))
            receiver.settimeout(1)
            probe = UdpArrivalProbe(receiver)
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                sender.sendto(b'first-frame', receiver.getsockname())
                payload, _ = probe.recvfrom(256)
                first = probe.sample(payload)
                self.assertIsNotNone(first)
                self.assertGreaterEqual(first['read_realtime_ns'], first['kernel_realtime_ns'])

                sender.sendto(b'second-frame', receiver.getsockname())
                probe.recvfrom(256)
                self.assertIsNone(probe.sample(payload))
                self.assertIsNotNone(probe.sample(b'second-frame'))
