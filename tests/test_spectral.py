import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ws/src/estimator_health"))
from estimator_health.spectral import SpectralHealth, band_powers


class SpectralTests(unittest.TestCase):
    def test_frequency_separation(self):
        t = np.arange(200) / 200.0
        low = np.zeros((200, 3))
        low[:, 0] = np.sin(2 * np.pi * 2 * t)
        high = np.zeros_like(low)
        high[:, 0] = np.sin(2 * np.pi * 30 * t)
        p = band_powers(t, low, (10.,))
        q = band_powers(t, high, (10.,))
        self.assertLess(p['spec_p10'], 0.001 * p['spec_ptot'])
        self.assertGreater(q['spec_p10'], 0.95 * q['spec_ptot'])

    def test_invalid_window_is_unavailable(self):
        t = np.arange(20) / 200.0
        v = np.zeros((20, 3))
        t[1] = t[0]
        self.assertTrue(np.isnan(band_powers(t, v, (10.,))['spec_ptot']))
        v[0, 0] = np.nan
        self.assertTrue(np.isnan(band_powers(np.arange(20), v, (10.,))['spec_ptot']))

    def test_replay_reset_and_duplicate(self):
        monitor = SpectralHealth(every_s=.001)
        for t in np.arange(30) / 200.0:
            monitor.update(t, [0., 0., 0.])
        self.assertTrue(np.isfinite(monitor.last['spec_ptot']))
        n = len(monitor.buf)
        monitor.update(t, [1., 0., 0.])
        self.assertEqual(len(monitor.buf), n)
        self.assertTrue(np.isnan(monitor.update(0., [0., 0., 0.])['spec_ptot']))
        self.assertEqual(len(monitor.buf), 1)
        self.assertTrue(np.isnan(monitor.update(.01, [np.nan, 0., 0.])['spec_ptot']))
        self.assertEqual(len(monitor.buf), 0)

    def test_input_is_copied(self):
        monitor = SpectralHealth()
        sample = np.zeros(3)
        monitor.update(0., sample)
        sample[:] = 1.
        np.testing.assert_array_equal(monitor.buf[0][1], np.zeros(3))


if __name__ == "__main__":
    unittest.main()
