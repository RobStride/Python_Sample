import struct

from robstride_dynamics import ParameterType
from tests import BusTest


class UnsignedRead(BusTest):
    def test_high_bit(self):
        for value in (0x7FFF, 0x8000, 0xFFFF):
            self.wire.queue(0x110001FF, struct.pack("<HHHH", 0x7026, 0, value, 0))
            self.assertEqual(self.bus.read("A", ParameterType.EPSCAN_TIME), value)
