"""A physical collision margin must not promote floor returns to obstacles."""
import importlib.util
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/walker_navigation'))
from test_navigation_core import profile
from walker_navigation.geometry import validate_profile
from walker_navigation.pipeline import prior_grid


def floor_profile():
    p = profile()
    p['geometry'].update(z_min=0., z_max=2.5, margin=.1)
    p['ground'].update(local_z=0., prior_z=0., obstacle_min_height=.1)
    return p


class FloorProjectionTest(unittest.TestCase):
    def test_floor_is_not_an_obstacle_but_low_obstacle_and_unknown_survive(self):
        grid = dict(width=4, height=1, resolution=.5, origin=[0., 0., 0.],
                    cells=bytes([0, 0, 0, 255]))
        result = prior_grid(grid, grid['cells'],
                            [(.1, .1, 0.), (.6, .1, .09), (1.1, .1, .11), (1.6, .1, 0.)],
                            validate_profile(floor_profile())['config'])
        self.assertEqual(list(result['cells']), [0, 0, 100, 255])

    def test_invalid_floor_cutoff_is_rejected(self):
        for value in (-.01, .26, float('nan'), True):
            with self.subTest(value=value):
                p = floor_profile(); p['ground']['obstacle_min_height'] = value
                with self.assertRaises(ValueError): validate_profile(p)

    @unittest.skipUnless(importlib.util.find_spec('numpy'), 'NumPy integration runs on robot')
    def test_live_floor_suppression_creates_no_free_coverage(self):
        import numpy as np
        from walker_navigation.live_observation import LiveVolume
        v = LiveVolume(validate_profile(floor_profile())['config'])
        pose = dict(position=[0., 0., 0.], rotation=[0., 0., 0., 1.], yaw=0.)
        v.update(np.array([[.5, .5, 0.], [1., .5, .09], [1.5, .5, .11]]), pose, 10., 1)
        occupied, coverage = v.projected(10., pose)
        def cell(x):
            cx, cy, _ = v.grid.cell([x, .5, .11])
            return cy*v.grid.shape[0]+cx
        self.assertEqual(occupied[cell(.5)], 0)
        self.assertEqual(occupied[cell(1.)], 0)
        self.assertEqual(occupied[cell(1.5)], 100)
        self.assertFalse(any(coverage))

    @unittest.skipUnless(importlib.util.find_spec('numpy'), 'NumPy integration runs on robot')
    def test_odom_z_drift_and_far_pitch_do_not_paint_floor_but_real_obstacles_survive(self):
        import numpy as np
        from walker_navigation.live_observation import DirectObstacleGrid, LiveVolume
        cfg = validate_profile(floor_profile())['config']
        cfg['observation']['window_m'] = 12.
        grid = dict(width=200, height=200, resolution=.05, origin=[-5., -5., 0.])
        g = DirectObstacleGrid(cfg, grid)
        drift = .20  # FAST-LIO odom.z drift: base and floor both lifted
        base = dict(position=[0., 0., drift], rotation=[0., 0., 0., 1.])
        ident = dict(position=[0., 0., 0.], rotation=[0., 0., 0., 1.])
        pts = np.array([
            [1.0, 0., drift + .00],    # near floor
            [2.0, .5, drift + .05],    # near floor ripple below cutoff
            [4.6, 0., drift + .15],    # far floor lifted by ~1.9 deg pitch
            [1.0, 1., drift + .12],    # near low obstacle
            [3.0, -1., drift + .50],   # real obstacle
        ])
        g.update(pts, base, ident, ident, 10.)
        def hit(x, y):
            ix = int((x + 5.) / .05); iy = int((y + 5.) / .05)
            return np.isfinite(g.last_seen[iy, ix])
        self.assertFalse(hit(1.0, 0.)); self.assertFalse(hit(2.0, .5)); self.assertFalse(hit(4.6, 0.))
        self.assertTrue(hit(1.0, 1.)); self.assertTrue(hit(3.0, -1.))
        v = LiveVolume(cfg)
        v.update(np.array([[1., .5, drift], [1.5, .5, drift + .5]]), base, 10., 1)
        occupied, _ = v.projected(10., base)
        def cell(x, z):
            cx, cy, _ = v.grid.cell([x, .5, z]); return cy*v.grid.shape[0]+cx
        self.assertEqual(occupied[cell(1., drift + .5)], 0)
        self.assertEqual(occupied[cell(1.5, drift + .5)], 100)


if __name__ == '__main__': unittest.main()
