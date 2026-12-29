from tests import BusTest


class ChangeID(BusTest):
    def test_confirm_new_address(self):
        self.assertEqual(self.bus.ids, [1, 2])
        self.wire.queue(0x000003FE, b"12345678")
        self.assertEqual(self.bus.write_id("A", 3), (3, b"12345678"))
        self.assertEqual(self.wire.sent[-1].arbitration_id, 0x0703FF01)
        self.assertEqual(self.bus.ids, [3, 2])
        self.assertEqual(self.bus.motors["A"].id, 3)

    def test_reject_unrelated_ack(self):
        for address in (0x020003FF, 0x000003FF, 0x000001FE):
            self.wire.queue(address)
        self.assertIsNone(self.bus.write_id("A", 3))
        self.assertEqual(self.bus.ids, [1, 2])

    def test_mismatched_uuid_preserves_address(self):
        self.wire.queue(0x000001FE, b"12345678")
        self.bus.read_id("A")
        self.wire.queue(0x000003FE, b"87654321")
        with self.assertRaisesRegex(RuntimeError, "different motor"):
            self.bus.write_id("A", 3)
        self.assertEqual(self.bus.ids, [1, 2])

    def test_invalid_or_occupied(self):
        for value in (0, 2, 256):
            with self.assertRaises(ValueError):
                self.bus.write_id("A", value)
        self.assertFalse(self.wire.sent)
