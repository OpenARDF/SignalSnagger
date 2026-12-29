"""Analytic limits for the coupled antenna study, independent of ngspice."""

import cmath
from math import radians
import unittest

import sense_null as model


class NullDepth(unittest.TestCase):
    def test_equal_amplitudes_with_phase_error(self):
        ratio = cmath.exp(1j * radians(16))
        self.assertAlmostEqual(model.depth(1, ratio), 17.04394943, places=6)
        self.assertAlmostEqual(model.depth(-2j, -2j * ratio), 17.04394943, places=6)

    def test_wrong_direction_is_not_a_good_null(self):
        self.assertLess(model.depth(1, -0.99), -40)
        self.assertEqual(model.depth(1, 0), 0)
        self.assertGreater(model.depth(1, 1), 100)
        with self.assertRaises(ValueError):
            model.depth(0, 0)

    def test_one_polarity_for_the_entire_band(self):
        aligned = [(1, 0.98), (1, 0.8), (1, 0.99)]
        score, polarity = model.best_direction(aligned)
        self.assertEqual(polarity, 1)
        self.assertAlmostEqual(score, model.depth(1, 0.8))
        self.assertEqual(model.best_direction([(h, -e) for h, e in aligned]), (score, -1))
        self.assertLess(model.best_direction([(1, 0.9), (1, -0.9)])[0], 0)

    def test_coupled_windings_and_opposite_dots(self):
        deck = model.windings(model.Antenna(), "+VSW")
        self.assertEqual(sum(line.startswith("K") for line in deck), 6)
        self.assertIn("Lfront Net-_JP104-A_ front_r 1u", deck)
        self.assertIn("Lback back_r Net-_JP106-A_ 1u", deck)
        self.assertIn("Lpick Net-_J105-Pin_1_ pick_r 0.5u", deck)
        self.assertTrue(any(line.startswith("Cstray ") for line in deck))

    def test_optimizer_rejects_invalid_bias_and_uses_band_minimum(self):
        def trial(trim):
            if trim == 20:
                return model.Sweep([(1, 1)], 2, -1)
            if trim == 30:
                return model.Sweep([(1, 1), (1, 0.4)], 2, 1)
            return model.Sweep([(1, 0.9), (1, 0.8)], 1, 2)

        score, trim, polarity = model.rank([20, 30, 40], trial)
        self.assertEqual((trim, polarity), (40, 1))
        self.assertAlmostEqual(score, model.depth(1, 0.8))
        self.assertIsNone(model.rank([20], trial))

    def test_supply_screen_keeps_one_polarity_and_requires_active_bias(self):
        nominal = model.Sweep([(1, 0.98)], 1, 1)
        weak = model.Sweep([(1, 0.8)], 1, 1)
        reversed_path = model.Sweep([(1, -0.9)], 1, 1)
        inactive = model.Sweep([(1, 0.98)], 1, 0.2)
        self.assertAlmostEqual(model.supply_score([nominal, weak], 1), model.depth(1, 0.8))
        self.assertLess(model.supply_score([nominal, reversed_path], 1), 0)
        self.assertIsNone(model.supply_score([nominal, inactive], 1))

    def test_impossible_windings(self):
        for config in ({"tank_uh": 0}, {"pickup_k": 1.1}, {"antenna_pf": -1},
                       {"extra_k": 0.99}):
            with self.assertRaises(ValueError):
                model.Antenna(**config)


if __name__ == "__main__":
    unittest.main()
