"""Independent kinematic, fault-injection and reproducibility checks."""
import importlib.util
from pathlib import Path
import unittest
import numpy as np

path = Path(__file__).resolve().parents[1]/'scripts/run_simulation_suite.py'
spec = importlib.util.spec_from_file_location('suite', path)
suite = importlib.util.module_from_spec(spec)
spec.loader.exec_module(suite)


class SimulationTest(unittest.TestCase):
    def test_analytic_derivatives(self):
        h = 1.e-4
        for straight in (True, False):
            for t in (37., 48., 59.):
                p, v, a, _, _ = suite.truth(t, straight)
                pm, vm, *_ = suite.truth(t-h, straight)
                pp, vp, *_ = suite.truth(t+h, straight)
                np.testing.assert_allclose((pp-pm)/(2*h), v, atol=1.e-8)
                np.testing.assert_allclose((vp-vm)/(2*h), a, atol=1.e-8)

    def test_noise_free_midpoint_integration(self):
        # Independent world-frame integration versus analytic truth; tests that
        # rotations and gravity produce consistent ideal inertial inputs.
        dt = suite.DT
        for straight in (True, False):
            p, v = np.zeros(3), np.zeros(3)
            for i in range(round((suite.END-suite.MOTION)/dt)):
                t = suite.MOTION+(i+.5)*dt
                _, _, a, yaw, _ = suite.truth(t, straight)
                r = suite.rotation_matrix(suite.quaternion_exp(np.array([0.,0.,yaw])))
                body = r.T@(a+np.array([0.,0.,suite.GRAVITY]))
                recovered = r@body-np.array([0.,0.,suite.GRAVITY])
                p += v*dt+.5*recovered*dt**2
                v += recovered*dt
            pt, vt, *_ = suite.truth(suite.END, straight)
            np.testing.assert_allclose(p, pt, atol=2.e-5)
            np.testing.assert_allclose(v, vt, atol=1.e-6)

    def test_faults_reuse_identical_imu_and_position_noise(self):
        nominal = suite.generate(suite.SEED_START, 'turn')
        spikes = suite.generate(suite.SEED_START, 'spikes')
        changed = []
        for a, b in zip(nominal, spikes):
            if a[1] == 'imu':
                for x, y in zip(a[2:], b[2:]):
                    np.testing.assert_array_equal(x, y)
            elif not np.array_equal(a[2], b[2]):
                changed.append(a[0])
                np.testing.assert_allclose(b[2]-a[2], [.24,0.,0.], atol=1.e-14)
        self.assertEqual(changed, [50.,51.,52.,53.,54.])
        dropout = suite.generate(suite.SEED_START, 'dropout_2s')
        positions = [e[0] for e in dropout if e[1]=='position']
        self.assertFalse(any(50. <= t < 52. for t in positions))
        self.assertIn(52., positions)

    def test_repeat_is_identical(self):
        events = suite.generate(suite.SEED_START, 'turn')
        for method in ('legacy_kf', 'eskf'):
            a, _ = suite.simulate(events, method)
            b, _ = suite.simulate(events, method)
            np.testing.assert_array_equal(a, b)


if __name__ == '__main__':
    unittest.main()
