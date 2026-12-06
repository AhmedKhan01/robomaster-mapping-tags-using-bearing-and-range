import math
import unittest
import numpy as np
from phase5 import initialise, scalar_update, model, result


class TestPhase5(unittest.TestCase):
    def setUp(self):
        self.z = [math.atan(.6/2.4), math.atan(-.45/2.4),
                  math.atan(.6/1.14), math.atan(-.45/1.14)]
        self.x, self.P = initialise(2.52, 1.26, .126, .0252, *self.z[2:])

    def test_first_update(self):
        x, P, d = scalar_update(self.x, self.P, self.z[0], 2, 'start', 4e-6)
        self.assertAlmostEqual(d['h'], .25732371497108864, places=12)
        self.assertAlmostEqual(d['e'], -.01234505184422449, places=12)
        self.assertAlmostEqual(d['S'], .01255142038608959, places=12)
        np.testing.assert_allclose(d['H'], [-.09766428, 0, .37112427, 0], atol=5e-9)
        np.testing.assert_allclose(d['g'], [-.00155052, 0, .03340118, 0], atol=5e-9)
        np.testing.assert_allclose(d['K'], [-.12353328, 0, 2.66114776, 0], atol=5e-9)
        np.testing.assert_allclose(x, [2.521525024751755, 1.26, .630305887612871, -.497368421052632], atol=1e-10)
        self.assertAlmostEqual(math.sqrt(P[2, 2]), .0334, delta=.00005)
        h, _ = model(x, 2, 'start')
        self.assertAlmostEqual(self.z[0]-h, .000028, delta=.000001)

    def test_example_passes(self):
        # Repetition ONLY reproduces the assignment's artificial worked example.
        # Never replay an experimental CSV as if the rows were new measurements.
        targets = {1: [2.40994890, 1.27002471, .60238909, -.45012900],
                   10: [2.42352841, 1.27265257, .60590747, -.45430013],
                   100: [2.42429963, 1.27278639, .60607762, -.45454536]}
        uncertainty_targets = {
            1: [.05059933, .01486782, .01180691, .02643192],
            10: [.04416175, .01127040, .00849344, .01973271],
            100: [.04372635, .01095491, .00821962, .01917133]}
        x, P = self.x, self.P
        for k in range(1, 101):
            ds = []
            for z, tag, loc in zip(self.z, [2, 3, 2, 3], ['start','start','halfway','halfway']):
                x, P, d = scalar_update(x, P, z, tag, loc, 4e-6); ds.append(d)
            if k in targets:
                np.testing.assert_allclose(x, targets[k], atol=1e-8, rtol=0)
                r = result(x, P, 2.52, 1.26, ds)
                np.testing.assert_allclose(
                    [r['std_m'][0]]+[r['distance_std_m'][p] for p in ['12','13','23']],
                    uncertainty_targets[k], atol=1e-8, rtol=0)
                self.assertGreater(r['distance_std_m']['23'], r['distance_std_m']['12'])

    def test_jacobian(self):
        for loc in ['start', 'halfway']:
            for tag in [2, 3]:
                _, H = model(self.x, tag, loc)
                fd = []
                for j in range(4):
                    eps = np.eye(4)[j]*1e-6
                    fd.append((model(self.x+eps,tag,loc)[0]-model(self.x-eps,tag,loc)[0])/2e-6)
                np.testing.assert_allclose(H, fd, atol=1e-9)

    def test_gate_preserves_prior(self):
        x, P, d = scalar_update(self.x, self.P, 2.0, 2, 'start', 4e-6)
        self.assertFalse(d['accepted'])
        np.testing.assert_array_equal(x, self.x); np.testing.assert_array_equal(P, self.P)


if __name__ == '__main__':
    unittest.main()
