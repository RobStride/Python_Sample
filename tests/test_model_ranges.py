import struct

from tests import BusTest


class ModelRanges(BusTest):
    def test_command_and_feedback_scales(self):
        # CAN 2.0 model manuals, Type 1 and Type 2.
        limits = [(33, 14), (44, 17), (44, 17), (20, 60), (15, 120), (50, 5.5), (50, 36)]
        for model, (speed, torque) in enumerate(limits):
            with self.subTest(model=model):
                self.bus.motors["A"].model = f"rs-{model:02d}"
                self.bus.write_operation_frame("A", 0, 0, 0, speed / 2, torque / 2)
                frame = self.wire.sent[-1]
                self.assertAlmostEqual(struct.unpack_from(">H", frame.data, 2)[0], 0xBFFF, delta=1)
                self.assertAlmostEqual((int(frame.arbitration_id) >> 8) & 0xFFFF, 0xBFFF, delta=1)
                self.wire.queue(0x020001FF, bytes(8))
                _, velocity, measured, _ = self.bus.read_operation_frame("A")
                self.assertEqual((velocity, measured), (-speed, -torque))
