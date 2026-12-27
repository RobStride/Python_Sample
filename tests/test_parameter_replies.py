import struct
from robstride_dynamics import ParameterType as P
from tests import BusTest


class Reads(BusTest):
    def test_require_matching_fields(self):
        for address, register in [(0x110002FF, 0x7019), (0x110001FD, 0x7019), (0x110001FF, 0x701C)]:
            self.wire.queue(address, struct.pack("<HHf", register, 0, 48))
        self.wire.queue(0x110001FF, struct.pack("<HHf", 0x7019, 0, 1.25))
        self.assertEqual(self.bus.read("A", P.MECHANICAL_POSITION), 1.25)

    def test_failures(self):
        self.wire.queue(0x110101FF, struct.pack("<HHf", 0x7019, 0, 48))
        with self.assertRaises(RuntimeError):
            self.bus.read("A", P.MECHANICAL_POSITION)
        self.wire.queue(0x110001FF, bytes(5))
        with self.assertRaises(TimeoutError):
            self.bus.read("A", P.MECHANICAL_POSITION)
