import math
import struct

import numpy as np

from tests import BusTest


class FullScale(BusTest):
    def test_numpy_inputs_do_not_overflow(self):
        self.bus.motors["A"].model = "rs-01"
        self.bus.write_operation_frame("A", np.float16(13), 0, 0, np.float16(44), np.float16(17))
        frame = self.wire.sent[-1]
        self.assertEqual((frame.arbitration_id >> 8) & 0xFFFF, 65535)
        self.assertEqual(struct.unpack(">HHHH", frame.data), (65535, 65535, 0, 0))

    def test_rs01_endpoints(self):
        self.bus.motors["A"].model = "rs-01"
        for sign, word in [(-1, 0), (0, 32767), (1, 65535)]:
            self.bus.write_operation_frame("A", sign * 4 * math.pi, 0, 0, sign * 44, sign * 17)
            frame = self.wire.sent[-1]
            self.assertEqual((frame.arbitration_id >> 8) & 0xFFFF, word)
            self.assertEqual(struct.unpack(">HHHH", frame.data), (word, word, 0, 0))
            self.wire.queue(0x020001FF, struct.pack(">HHHH", word, word, word, 0))
            feedback = self.bus.read_operation_frame("A")
            for value, scale in zip(feedback, [4 * math.pi, 44, 17]):
                self.assertAlmostEqual(value, scale * (2 * word / 65535 - 1))
