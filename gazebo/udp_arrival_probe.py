"""Observe Linux kernel arrival times on the owned simulator's MAVLink socket."""
import socket
import struct
import time

from gazebo.simulator_clock_sync import host_ns


# Linux SO_TIMESTAMPNS_NEW uses a pair of signed 64-bit values on every ABI.
TIMESTAMP_NS_NEW = 64
TIMESTAMP = struct.Struct('=qq')


class UdpArrivalProbe:
    def __init__(self, port):
        self.port = port
        self.packet = b''
        self.receipt = None
        port.setsockopt(socket.SOL_SOCKET, TIMESTAMP_NS_NEW, 1)

    def __getattr__(self, name):
        return getattr(self.port, name)

    def recvfrom(self, size):
        packet, ancillary, flags, address = self.port.recvmsg(size, socket.CMSG_SPACE(TIMESTAMP.size))
        before = host_ns()
        realtime = time.time_ns()
        after = host_ns()
        self.packet = packet
        self.receipt = None
        if not flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
            for level, kind, data in ancillary:
                if level == socket.SOL_SOCKET and kind == TIMESTAMP_NS_NEW and len(data) == TIMESTAMP.size:
                    sec, nsec = TIMESTAMP.unpack(data)
                    self.receipt = dict(kernel_realtime_ns=sec * 1_000_000_000 + nsec,
                                        read_realtime_ns=realtime, read_host_ns=(before+after)//2,
                                        clock_pair_span_ns=after-before)
                    break
        return packet, address

    def sample(self, frame):
        # A parser can emit a buffered frame after the next recvfrom call.
        # Attribute timing only when the complete decoded frame is in this datagram.
        return self.receipt if frame and frame in self.packet else None
