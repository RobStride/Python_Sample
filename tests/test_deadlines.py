from unittest.mock import patch
from robstride_dynamics import ParameterType
from tests import BusTest


class Deadlines(BusTest):
    def test_zero_timeout_polls(self):
        self.assertIsNone(self.bus.receive(0))
        self.assertEqual(self.wire.timeouts, [0])
        self.wire.queue(0x020001FF)
        self.assertEqual(self.bus.receive(0)[0], 2)

    def test_finite_read_and_id_change(self):
        with self.assertRaises(TimeoutError):
            self.bus.read("A", ParameterType.VBUS)
        self.assertIsNone(self.bus.write_id("A", 3))
        self.assertTrue(all(0 < t <= 0.1 for t in self.wire.timeouts))

    def test_deadline_survives_unrelated_traffic(self):
        self.wire.queue(0x020001FF, is_remote_frame=True)
        with patch("robstride_dynamics.bus.time.monotonic", side_effect=[0, 0.01, 0.11]):
            self.assertIsNone(self.bus.receive(0.1))
        self.assertAlmostEqual(self.wire.timeouts[0], 0.09)
