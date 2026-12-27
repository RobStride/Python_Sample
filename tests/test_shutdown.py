from tests import BusTest


class Shutdown(BusTest):
    def test_stop_all_motors_on_first_timeout(self):
        self.wire.replies.append(None)
        self.wire.queue(0x020002FF)
        with self.assertRaisesRegex(RuntimeError, r"A \(ID 1\)") as result:
            self.bus.disconnect()
        self.assertNotIn("ID 2", str(result.exception))
        self.assertEqual([f.arbitration_id for f in self.wire.sent], [0x0400FF01, 0x0400FF02])
        self.assertTrue(self.wire.closed)
        self.assertFalse(self.bus.is_connected)

    def test_report_all_unconfirmed_stops(self):
        with self.assertRaisesRegex(RuntimeError, "ID 1.*ID 2"):
            self.bus.disconnect()
        self.assertTrue(self.wire.closed)

    def test_close_without_commands(self):
        self.bus.disconnect(disable_torque=False)
        self.assertTrue(self.wire.closed)
        self.assertFalse(self.wire.sent)
