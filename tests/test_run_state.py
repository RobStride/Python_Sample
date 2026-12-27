from tests import BusTest


class RunState(BusTest):
    def test_disable_requires_reset(self):
        self.wire.queue(0x028001FF)
        with self.assertRaisesRegex(RuntimeError, "confirm state 0"):
            self.bus.disable("A")

    def test_transition_and_fault(self):
        self.wire.queue(0x028001FF)
        self.wire.queue(0x020001FF)
        self.bus.disable("A")
        self.wire.queue(0x150001FF)
        with self.assertRaises(RuntimeError):
            self.bus.enable("A")

    def test_fault_flags_abort_transitions(self):
        for command, identifier in [(self.bus.enable, 0x028201FF), (self.bus.disable, 0x020201FF)]:
            self.wire.queue(identifier)
            with self.assertRaisesRegex(RuntimeError, "faults 0x02"):
                command("A")

    def test_enable_requires_run(self):
        self.wire.queue(0x020001FF)
        with self.assertRaises(RuntimeError):
            self.bus.enable("A")
        self.wire.queue(0x028001FF)
        self.bus.enable("A")
