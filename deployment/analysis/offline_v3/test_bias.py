"""Pure NumPy, synthetic tests. Run with python3 -B -m unittest test_bias."""

import json
import unittest

import numpy as np

if __package__:
    from .bias import calibrate, MAX_UPDATE
else:
    from bias import calibrate, MAX_UPDATE


def quiet(seconds=15, offset=0.0082, seed=71):
    rng = np.random.default_rng(seed)
    t = np.arange(0, seconds, 1 / 200)
    g = rng.normal([0, 0.007, offset], [0.001, 0.001, 0.00055], (len(t), 3))
    a = rng.normal([0.25, 0, 9.82], 0.015, (len(t), 3))
    l = t[::20].copy()
    pose = rng.normal(0, [0.0002, 0.0002, np.radians(0.025)], (len(l), 3))
    return t, g, a, l, pose


def slow_start_sweep(use_prior=False):
    """Unlabeled in practice, known constant startup rates in simulation."""
    results = {}
    for rate in (0, 0.02, 0.04, 0.08, 0.10, 0.12, 0.15, 0.20):
        errors = []
        for seed in range(40):
            t, g, a, l, p = quiet(6, seed=seed)
            drift = np.random.default_rng(seed + 1000).uniform(-0.04, 0.04)
            g[:, 2] += np.radians(rate)
            p[:, 2] += np.radians(rate + drift) * l
            prior = None
            if use_prior:
                prior = 0.0082 + np.random.default_rng(seed + 2000).uniform(-0.0002, 0.0002)
            b = calibrate(t, g, a, l, p, prior_rad_s=prior)["bias"][-1]
            if np.isfinite(b):
                errors.append(abs(np.degrees(b - 0.0082)) * 60)
        results[rate] = (len(errors), round(float(np.median(errors)), 3) if errors else None)
    return results


class BiasTests(unittest.TestCase):
    def assert_no_lock(self, *data):
        out = calibrate(*data)
        self.assertTrue(np.isnan(out["bias"]).all())
        self.assertFalse(out["stationary"].any())
        self.assertTrue(all(d["type"] == "reject" for d in out["events"]))

    def test_rest_outliers_and_causality(self):
        t, g, a, l, p = quiet(offset=-0.005)
        g[::103, 2] += 0.0028
        out = calibrate(t, g, a, l, p)
        self.assertTrue(np.isnan(out["bias"][t < 5]).all())
        self.assertTrue(out["stationary"][t >= 5].all())
        np.testing.assert_allclose(out["bias"][t >= 5], -0.005, atol=0.00008)
        json.dumps(out["events"], allow_nan=False)
        for stop in (4.9, 5.005, 7.157, 10.1, 13.3):
            i, j = t <= stop, l <= stop
            prefix = calibrate(t[i], g[i], a[i], l[j], p[j])
            for key in ("bias", "stationary"):
                np.testing.assert_equal(out[key][i], prefix[key])
            self.assertEqual([e for e in out["events"] if e["t"] <= stop],
                             prefix["events"])

    def test_unknown_start_then_rest(self):
        t, g, a, l, p = quiet()
        # Slow, steady 0.12 deg/s is plausible as bias. Only RF2O sees motion.
        g[t < 7, 2] += np.radians(0.12)
        p[:, 2] += np.radians(0.12) * np.minimum(l, 7)
        out = calibrate(t, g, a, l, p)
        self.assertTrue(np.isnan(out["bias"][t < 7]).all())
        self.assertTrue(out["stationary"][-1])
        self.assertAlmostEqual(out["bias"][-1], 0.0082, delta=0.00008)

    def test_translation_vibration_and_tilt(self):
        t, g, a, l, p = quiet(8)
        moving = p.copy()
        moving[:, 0] += 0.005 * l
        self.assert_no_lock(t, g, a, l, moving)
        a[::2, 0] += 0.3
        self.assert_no_lock(t, g, a, l, p)
        a[:, 0] = 1.5
        self.assert_no_lock(t, g, a, l, p)

    def test_only_laser_spin_is_excused(self):
        def shaken(rate, size, seconds=15, laser=10.0):
            t, g, a, _, _ = quiet(seconds)
            l = np.arange(0, seconds, 1 / laser)
            p = np.random.default_rng(5).normal(0, [0.0002, 0.0002, np.radians(0.025)], (len(l), 3))
            wave = np.sin(2 * np.pi * rate * t + 0.7)
            g[:, 1] += size * wave
            a[:, 0] += 25 * size * wave
            return t, g, a, l, p
        for laser in (9.7, 10.0, 10.0095):  # 0.0047 rad/s is what Control02 measured
            out = calibrate(*shaken(laser, 0.0047, laser=laser))
            self.assertTrue(out["stationary"][-1])
            self.assertAlmostEqual(out["bias"][-1], 0.0082, delta=0.00008)
        for rate in (2, 7, 9, 11, 13, 20, 60):
            self.assert_no_lock(*shaken(rate, 0.0047))
        self.assert_no_lock(*shaken(10, 0.015))  # Too strong, even at the laser's rate
        t, g, a, l, p = shaken(10, 0.0047, 8)
        for slope in (0.12, 1, 20):  # Turning while the laser shakes the robot
            turn = p.copy()
            turn[:, 2] += np.radians(slope) * l
            gt = g.copy()
            gt[:, 2] += np.radians(slope)
            self.assert_no_lock(t, gt, a, l, turn)

    def test_unobservable(self):
        t, g, a, l, p = quiet(8)
        self.assert_no_lock(*quiet(4))
        self.assert_no_lock(t, g, a, l[:0], p[:0])
        self.assert_no_lock(t, g, a, l + 30, p)
        self.assert_no_lock(t, g, a * 0, l, p)
        g[:, 2] = 0.008
        self.assert_no_lock(t, g, a, l, p)

    def test_separate_sensor_gaps_require_fresh_window(self):
        t, g, a, l, p = quiet()
        for dropout in ("gyro", "lidar"):
            i = (t < 7) | (t >= 8) if dropout == "gyro" else t >= 0
            j = (l < 7) | (l >= 8) if dropout == "lidar" else l >= 0
            out = calibrate(t[i], g[i], a[i], l[j], p[j])
            hold = (t[i] > 7.25) & (t[i] < 12.7)
            self.assertFalse(out["stationary"][hold].any())
            self.assertTrue(out["stationary"][-1])
            self.assertEqual(np.ptp(out["bias"][hold]), 0)

    def test_turn_veto_between_scans_and_bias_jump(self):
        t, g, a, l, p = quiet(23)
        g[(t >= 7.025) & (t < 8), 2] += 0.35
        g[t >= 14, 2] += 0.0015
        out = calibrate(t, g, a, l, p)
        self.assertFalse(out["stationary"][(t >= 7.025) & (t < 13)].any())
        self.assertIn("bias_jump", [e.get("reason") for e in out["events"]])
        self.assertFalse(out["stationary"][-1])
        self.assertEqual(np.ptp(out["bias"][t >= 14]), 0)

    def test_bounded_tracking(self):
        t, g, a, l, p = quiet(46)
        g[:, 2] += 1e-5 * t
        out = calibrate(t, g, a, l, p)
        accept = [e for e in out["events"] if e["type"] in ("lock", "update")]
        self.assertGreater(len(accept), 5)
        self.assertTrue((np.diff([e["t"] for e in accept]) >= 5).all())
        self.assertLessEqual(np.max(np.abs(np.diff(out["bias"][t >= 5]))),
                             MAX_UPDATE + 1e-12)
        self.assertGreater(out["bias"][-1], out["bias"][1000] + 0.0002)

    def test_held_out_and_incomplete_lidar(self):
        t, g, a, l, p = quiet()
        for phase in range(5):
            keep = np.arange(len(l)) % 5 != phase
            out = calibrate(t, g, a, l[keep], p[keep])
            self.assertTrue(out["stationary"][t >= 5.25].all())
            self.assertAlmostEqual(out["bias"][-1], 0.0082, delta=0.00008)
        # Sparse data at 5 Hz pass a max gap test alone. Reject on count.
        self.assert_no_lock(t, g, a, l[::2], p[::2])
        self.assert_no_lock(t, g, a, l[:44], p[:44])
        keep = np.arange(len(l)) % 10 >= 2
        self.assert_no_lock(t, g, a, l[keep], p[keep])
        out = calibrate(t, g, a, l[:81], p[:81])
        self.assertTrue(out["stationary"][1600])
        self.assertFalse(out["stationary"][t > 8.225].any())
        self.assertIn("lidar_stale", [e.get("reason") for e in out["events"]])

    def test_optional_prior_rejects_ultraslow_motion(self):
        t, g, a, l, p = quiet()
        g[t < 7, 2] += np.radians(0.05)
        p[:, 2] += np.radians(0.05) * np.minimum(l, 7)
        # Blind initialization is ambiguous. A qualified independent prior
        # vetoes the first lock and lets a later clean window through.
        self.assertTrue(np.isfinite(calibrate(t, g, a, l, p)["bias"][1100]))
        out = calibrate(t, g, a, l, p, prior_rad_s=0.0082)
        self.assertTrue(np.isnan(out["bias"][t < 7]).all())
        self.assertIn("prior_disagreement", [e.get("reason") for e in out["events"]])
        self.assertAlmostEqual(out["bias"][-1], 0.0082, delta=0.00008)
        wrong = calibrate(*quiet(), prior_rad_s=-0.01)
        self.assertTrue(np.isnan(wrong["bias"]).all())
        with self.assertRaises(ValueError):
            calibrate(*quiet(), prior_rad_s=np.nan)

    def test_fail_closed(self):
        t, g, a, l, p = quiet()
        for bad in (t[::-1], t * np.nan, t * 0):
            with self.assertRaises(ValueError):
                calibrate(bad, g, a, l, p)
        for bad in (p[:, :2], p * np.inf, p[1:]):
            with self.assertRaises(ValueError):
                calibrate(t, g, a, l, bad)
        with self.assertRaises(ValueError):
            calibrate(t, g, a, l[::-1], p)


if __name__ == "__main__":
    unittest.main()

