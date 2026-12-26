import unittest

from watchdog_sweep import measure_cutoff, slider, sweep


class WatchdogTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.slow = sweep(1000)
        cls.fast = sweep(250)

    def test_fault_at_and_just_after_a_poll(self):
        self.assertEqual(self.slow[0].detected_us, 1000)
        self.assertEqual(self.slow[1].detected_us, 2000)
        self.assertEqual(self.fast[250].detected_us, 1250)
        self.assertEqual(self.fast[251].detected_us, 1500)

    def test_strict_deadline(self):
        boundaries = [(39, 1001, True), (40, 1000, True), (41, 999, False)]
        for phase, latency, missed in boundaries:
            with self.subTest(phase=phase):
                case = self.slow[phase]
                self.assertEqual(case.latency_us, latency)
                self.assertEqual(case.missed, missed)

    def test_all_fault_offsets(self):
        expected = [(1000, self.slow, 1039, 40), (250, self.fast, 289, 0)]
        for poll, cases, worst, misses in expected:
            with self.subTest(poll_us=poll):
                self.assertEqual(len(cases), 1000)
                for fault, case in enumerate(cases, start=1000):
                    wait = (-fault) % poll
                    self.assertEqual(case.fault_us, fault)
                    self.assertEqual(case.latency_us, wait + 40, fault)
                self.assertEqual(max(c.latency_us for c in cases), worst)
                self.assertEqual(sum(c.missed for c in cases), misses)

    def test_poll_clock_is_anchored_to_startup(self):
        # A 300 us clock polls at 900 and 1200 us across the cycle boundary.
        cases = sweep(300)
        self.assertEqual(cases[0].detected_us, 1200)
        self.assertEqual(cases[201].detected_us, 1500)

    def test_force_tracks_the_delayed_command(self):
        for delay in (0, 1, 40, 1000):
            with self.subTest(delay_us=delay):
                cutoff, _, _ = measure_cutoff(slider(delay), detected_us=1250)
                self.assertEqual(cutoff, 1250 + delay)

    def test_command_delay_can_exhaust_the_margin(self):
        self.assertFalse(sweep(250, delay_us=750)[1].missed)
        self.assertTrue(sweep(250, delay_us=751)[1].missed)

    def test_removing_force_leaves_the_slider_coasting(self):
        # 1 N accelerates 1 kg from rest for 2040 us.
        case = self.slow[1]
        self.assertAlmostEqual(case.speed_at_cutoff, 0.002040, places=12)
        self.assertAlmostEqual(case.speed_after_100_us, 0.002040, places=12)

    def test_invalid_times(self):
        for args in [(0, 40), (1001, 40), (250, -1), (250, 1001)]:
            with self.assertRaises(ValueError):
                sweep(*args)
        for args in [(0.5, 40), (250, 0.5), (True, 40)]:
            with self.assertRaises(TypeError):
                sweep(*args)


if __name__ == "__main__":
    unittest.main()
