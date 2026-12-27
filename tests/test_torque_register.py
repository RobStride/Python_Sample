import struct

from robstride_dynamics import ParameterType
from tests import BusTest


class TorqueRegister(BusTest):
    def test_model_specific_index(self):
        for model in range(7):
            with self.subTest(model=model):
                self.bus.motors["A"].model = f"rs-{model:02d}"
                register = 0x302D if model in (1, 6) else 0x302C
                self.wire.queue(0x110001FF, struct.pack("<HHf", register, 0, -1.5))
                self.assertEqual(self.bus.read("A", ParameterType.MEASURED_TORQUE), -1.5)
                self.assertEqual(self.wire.sent[-1].data[:2], struct.pack("<H", register))
