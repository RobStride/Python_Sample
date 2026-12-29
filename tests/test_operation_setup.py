from unittest import TestCase
from unittest.mock import call, patch

from examples import operation_control as example
from robstride_dynamics import ParameterType


class Setup(TestCase):
    def test_order(self):
        with patch.object(example, "RobstrideBus") as constructor, patch.object(example, "DURATION_SECONDS", 0):
            bus = constructor.return_value
            bus.read.return_value = 0
            bus.read_operation_frame.return_value = (0, 0, 0, 0)
            example.main()
            motor = example.MOTOR_NAME
            self.assertEqual(bus.method_calls[:5], [
                call.connect(), call.disable(motor), call.write(motor, ParameterType.MODE, 0),
                call.read(motor, ParameterType.MODE), call.enable(motor),
            ])

    def test_wrong_mode_prevents_enable(self):
        with patch.object(example, "RobstrideBus") as constructor:
            bus = constructor.return_value
            bus.read.return_value = 2
            with self.assertRaises(RuntimeError):
                example.main()
            bus.enable.assert_not_called()
            bus.disconnect.assert_called_once_with(disable_torque=False)
