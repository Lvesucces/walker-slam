import importlib.util
import pathlib
import sys
import unittest
import numpy as np

ROOT=pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/walker_mapping'))

class MappingTests(unittest.TestCase):
    def core(self):
        self.assertIsNotNone(importlib.util.find_spec('walker_mapping.core'), 'map core missing')
        from walker_mapping import core
        return core

    def test_wall_free_unknown_negative_coordinates_and_self_mask(self):
        c=self.core()
        g=c.Grid(resolution=.05,size=100,ground_z=-1.,min_height=.2,max_height=2.,self_radius=.15)
        g.update(np.array([[1.01,0.,0.,10],[-1.01,0.,0.,10],[0.01,0.,0.,10]]),np.array([0.,0.,0.]),1.)
        a=g.occupancy()
        self.assertEqual(a[50,70],100)
        self.assertEqual(a[50,29],100)
        self.assertEqual(a[50,60],0)
        self.assertEqual(a[60,60],-1)
        self.assertNotEqual(a[50,50],100)
        self.assertEqual(a[50,80],-1,'space behind a wall must remain unknown')

    def test_ground_height_mask_and_nearest_obstruction(self):
        c=self.core();g=c.Grid(resolution=.05,size=100,ground_z=-1.,min_height=.2,max_height=2.)
        g.update(np.array([[1.,0.,0.,1],[2.,0.,-1.,1],[0.,1.,-1.,1],[0.,-1.,3.,1]]),np.zeros(3),1.)
        a=g.occupancy()
        self.assertEqual(a[50,70],100)
        self.assertEqual(a[50,80],-1,'far ground ray must not clear through nearest wall')
        self.assertEqual(a[65,50],0)
        self.assertEqual(a[30,50],-1)

    def test_adjacent_bin_rays_stop_at_current_obstacle_cells(self):
        c=self.core()
        points=np.array([[1.,0.,0.,1],[2.,.01,-1.,1]])
        for ordered in (points,points[::-1]):
            with self.subTest(reversed=ordered is not points):
                g=c.Grid(resolution=.05,size=100,ground_z=-1.,min_height=.2,max_height=2.)
                g.update(ordered,np.zeros(3),1.)
                a=g.occupancy()
                self.assertEqual(a[50,70],100)
                self.assertEqual(a[50,60],0)
                self.assertEqual(a[50,80],-1,'adjacent-bin ray must stop at wall cell')
                self.assertEqual(a[50,85],-1)

    def test_rays_stop_at_obstacle_cells_from_previous_scans(self):
        c=self.core()
        g=c.Grid(resolution=.05,size=100,ground_z=-1.,min_height=.2,max_height=2.)
        g.update(np.array([[1.,0.,0.,1]]),np.zeros(3),1.)
        g.update(np.array([[2.,.01,-1.,1],[0.,1.,-1.,1]]),np.zeros(3),2.)
        a=g.occupancy()
        self.assertEqual(a[50,70],100)
        self.assertEqual(a[50,60],0)
        self.assertEqual(a[50,80],-1,'retained obstacle must block later floor ray')
        self.assertEqual(a[65,50],0,'unobstructed ground ray must still clear cells')

    def test_ray_cannot_skip_a_thin_crossing_of_an_occupied_cell(self):
        c=self.core()
        g=c.Grid(resolution=.05,size=100,ground_z=-1.,min_height=.2,max_height=2.)
        g.update(np.array([[1.02,.48,0.,1],[2.003,1.000499,-1.,1]]),np.zeros(3),1.)
        a=g.occupancy()
        self.assertEqual(a[59,70],100)
        self.assertEqual(a[65,80],-1,'ray grazes occupied cell between half-cell samples')

    def test_stale_drop_reset_clears_map_and_resource_bound(self):
        c=self.core();g=c.Grid(size=100,max_points=3,display_voxel=.01)
        p=np.array([[1,0,0,1],[2,0,0,2],[3,0,0,3],[4,0,0,4]],dtype=float)
        self.assertTrue(g.update(p,np.zeros(3),10.))
        self.assertEqual(len(g.cloud()),3)
        self.assertFalse(g.update(p,np.zeros(3),9.9))
        g.reset()
        self.assertEqual(len(g.cloud()),0)
        self.assertTrue(np.all(g.occupancy()==-1))
        self.assertTrue(g.update(p[:1],np.zeros(3),1.))

    def test_extrinsic_direction_and_reject_invalid_rotation(self):
        c=self.core()
        r=np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
        np.testing.assert_allclose(c.transform(np.array([[1.,0.,0.]]),r,np.array([.1,.2,.3])),[[.1,1.2,.3]])
        with self.assertRaises(ValueError): c.transform(np.ones((1,3)),r*2,np.zeros(3))

if __name__=='__main__':unittest.main()
