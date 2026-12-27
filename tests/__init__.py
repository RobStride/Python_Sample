"""Offline fixtures. No SocketCAN interface is opened."""
from collections import deque
from types import SimpleNamespace
from unittest import TestCase

from robstride_dynamics import Motor, RobstrideBus


class Wire:
    def __init__(self):
        self.sent = []
        self.replies = deque()
        self.timeouts = []
        self.closed = False

    def send(self, message):
        self.sent.append(message)

    def queue(self, identifier, data=bytes(8), **flags):
        self.replies.append(SimpleNamespace(
            arbitration_id=identifier, data=data, is_extended_id=True, **flags,
        ))

    def recv(self, timeout=None):
        self.timeouts.append(timeout)
        return self.replies.popleft() if self.replies else None

    def shutdown(self):
        self.closed = True


class BusTest(TestCase):
    def setUp(self):
        self.wire = Wire()
        self.bus = RobstrideBus("unused", {"A": Motor(1, "rs-00"), "B": Motor(2, "rs-00")})
        self.bus.channel_handler = self.wire
        self.addCleanup(setattr, self.bus, "channel_handler", None)
