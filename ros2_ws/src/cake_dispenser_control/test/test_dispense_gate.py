"""No extrusion without an active forward motor command."""
import math
import unittest
from cake_dispenser_control.dispense_gate import ForwardCommandGate
from cake_dispenser_control.deposition_model import FlowEstimator
from cake_dispenser_control.stamped_volume import StampedVolumeHistory


class DispenseGateTests(unittest.TestCase):
    def test_no_command_during_approach(self):
        gate = ForwardCommandGate()
        flow = FlowEstimator(.0001, .057, .005, .5)
        history = StampedVolumeHistory(.0001, .057)
        for i in range(101):
            stamp = i/1000
            position = i*1e-6  # Simulate positive plate disturbance, not just noise.
            enabled = gate.allows(max(0, stamp-.001), stamp, stamp)
            flow.update(position, stamp, enabled=enabled)
            history.append(stamp, position, enabled=enabled)
        self.assertEqual(flow.total, 0)
        self.assertEqual(history.total, 0)

    def test_no_backfill_on_enable(self):
        gate = ForwardCommandGate()
        flow = FlowEstimator(.0001, .057, .005, .5)
        flow.update(.01, 1, enabled=False)
        flow.update(.0101, 1.1, enabled=False)
        gate.update(2, 1.15)
        allowed = gate.allows(1.1, 1.2, 1.2)
        self.assertFalse(allowed)
        flow.update(.0102, 1.2, enabled=allowed)
        self.assertEqual(flow.total, 0)
        allowed = gate.allows(1.2, 1.3, 1.3)
        self.assertTrue(allowed)
        volume, _ = flow.update(.0103, 1.3, enabled=allowed)
        self.assertAlmostEqual(volume, 1e-8, delta=1e-15)

    def test_forward_heartbeat_does_not_rearm_each_time(self):
        gate = ForwardCommandGate()
        gate.update(2, 1)
        gate.update(3, 1.05)
        self.assertEqual(gate.since, 1)
        self.assertTrue(gate.allows(1.04, 1.06, 1.06))

    def test_zero_and_reverse_disable(self):
        for rpm in (0, -2):
            with self.subTest(rpm=rpm):
                gate = ForwardCommandGate()
                gate.update(2, 1)
                gate.update(rpm, 1.05)
                self.assertFalse(gate.allows(1.05, 1.1, 1.1))

    def test_stale_and_restart(self):
        gate = ForwardCommandGate()
        gate.update(2, 1)
        self.assertFalse(gate.allows(1.5, 1.6, 1.6))
        gate.update(2, 1.7)
        self.assertFalse(gate.allows(1.6, 1.8, 1.8))
        self.assertTrue(gate.allows(1.8, 1.9, 1.9))

    def test_clock_reset(self):
        gate = ForwardCommandGate()
        gate.update(2, 10)
        self.assertFalse(gate.allows(1, 1.1, 1.1))
        gate.update(2, 1.2)
        self.assertEqual(gate.since, 1.2)
        self.assertTrue(gate.allows(1.2, 1.3, 1.3))

    def test_invalid_command_disables(self):
        gate = ForwardCommandGate()
        gate.update(2, 1)
        gate.update(math.nan, 1.1)
        self.assertFalse(gate.allows(1.1, 1.2, 1.2))

    def test_zero_command_updates_baseline_without_volume(self):
        history = StampedVolumeHistory(.0001, .057)
        history.append(1, .01, enabled=False)
        history.append(1.1, .0102, enabled=False)
        history.append(1.2, .0103, enabled=True)
        self.assertAlmostEqual(history.total, 1e-8, delta=1e-15)


if __name__ == '__main__':
    unittest.main()
