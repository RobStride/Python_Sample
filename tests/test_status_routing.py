from tests import BusTest


class StatusRouting(BusTest):
    def test_interleaved_motors(self):
        self.wire.queue(0x020002FF, bytes(6) + bytes([1, 124]))
        self.wire.queue(0x020001FD)
        self.wire.queue(0x020001FF, bytes(6) + bytes([0, 250]))
        self.assertEqual(self.bus.read_operation_frame("A")[3], 25)
        self.assertEqual(self.bus.read_operation_frame("B")[3], 38)

    def test_reject_incomplete_and_unrelated_data(self):
        self.wire.queue(0x020001FF, bytes(7))
        self.wire.queue(0x020001FF, is_remote_frame=True)
        self.wire.queue(0x020001FF, is_error_frame=True)
        self.wire.queue(0x020001FE)
        self.wire.queue(0x020002FF)
        with self.assertRaises(RuntimeError):
            self.bus.receive_status_frame("A")

    def test_old_status_cannot_confirm_a_new_command(self):
        self.wire.queue(0x020002FF)
        self.wire.queue(0x020001FF)
        self.bus.receive_status_frame("A")
        with self.assertRaises(RuntimeError):
            self.bus.disable("B")
