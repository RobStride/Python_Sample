from unittest.mock import patch

from examples import change_motor_id
from tests import BusTest


class Discovery(BusTest):
    def test_type_zero_identity(self):
        for address in (0x020002FF, 0x000002FE, 0x000001FF):
            self.wire.queue(address)
        self.wire.queue(0x000001FE, bytes(7))
        self.wire.queue(0x000001FE, b"12345678")
        self.assertEqual(self.bus.ping_by_id(1), (1, b"12345678"))
        self.wire.queue(0x020001FF)
        self.assertIsNone(self.bus.ping_by_id(1))

    def test_example_checks_identity(self):
        with patch.object(change_motor_id, "RobstrideBus") as constructor:
            bus = constructor.return_value
            bus.read_id.side_effect = [(1, b"12345678"), (2, b"87654321")]
            bus.write_id.return_value = (2, b"12345678")
            with self.assertRaisesRegex(RuntimeError, "same motor"):
                change_motor_id.main()
            bus.disconnect.assert_called_once_with(disable_torque=False)
