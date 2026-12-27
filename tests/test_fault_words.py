from contextlib import redirect_stdout
from io import StringIO
import struct

from tests import BusTest


class FaultWords(BusTest):
    def test_stall_belongs_to_fault_word(self):
        for fault, warning in [(0x4000, 0), (0, 0x4000)]:
            self.wire.queue(0x150001FF, struct.pack("<II", fault, warning))
            output = StringIO()
            with redirect_stdout(output), self.assertRaises(RuntimeError) as error:
                self.bus.receive_status_frame("A")
            self.assertEqual("stalled" in output.getvalue(), bool(fault))
            self.assertIn(f"fault=0x{fault:08X}, warning=0x{warning:08X}", str(error.exception))
