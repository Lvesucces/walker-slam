import copy
import math
import unittest
from test_navigation_core import profile,grid
from walker_navigation.geometry import check_sweep
from walker_navigation.state import PreviewState


class CollisionDiagnosticsTest(unittest.TestCase):
    def test_first_rejected_pose_reports_occupied_and_unknown_cells(self):
        g=grid();g['cells'][20*40+21]=100;g['cells'][20*40+22]=255
        result=check_sweep([[0,0,0]],g,profile())
        self.assertFalse(result['valid'])
        self.assertIn('diagnostic',result)
        d=result['diagnostic'];self.assertEqual(d['kind'],'mixed');self.assertEqual(d['pose'],[0,0,0])
        self.assertEqual({tuple(c['index']):c['value'] for c in d['cells']},{(21,20):100,(22,20):255})
        self.assertAlmostEqual(d['cells'][0]['center'][0],.15)
        self.assertAlmostEqual(d['cells'][0]['center'][1],.05)

    def test_rotating_tail_reports_intermediate_failure_and_bounds_payload(self):
        g=grid();g['cells'][13*40+13]=100
        r=check_sweep([[0,0,0],[0,0,math.pi/2]],g,profile())
        self.assertIn('diagnostic',r);self.assertGreater(r['diagnostic']['pose'][2],0);self.assertLess(r['diagnostic']['pose'][2],math.pi/2)
        g['cells']=bytes([100])*1600
        r=check_sweep([[0,0,0]],g,profile());self.assertLessEqual(len(r['diagnostic']['cells']),128)
        self.assertGreaterEqual(r['diagnostic']['cell_count'],len(r['diagnostic']['cells']))

    def test_diagnostic_rotates_into_prior_frame_and_distinguishes_sources(self):
        from walker_navigation import diagnostics
        g=dict(width=2,height=1,resolution=.1,origin=[0,0,0],cells=bytes([100,255]),prior_cells=bytes([0,255]),live_cells=bytes([100,0]))
        d=dict(kind='mixed',stage='start',pose=[0,0,0],polygon=[[0,0],[.1,0],[0,.1]],resolution=.1,
            cells=[dict(index=[0,0],center=[.05,.05],value=100),dict(index=[1,0],center=[.15,.05],value=255)],cell_count=2,truncated=False)
        out=diagnostics.enrich(d,g,[1,2,math.pi/2],10.)
        self.assertAlmostEqual(out['cells'][0]['center'][0],.95);self.assertAlmostEqual(out['cells'][0]['center'][1],2.05)
        self.assertEqual(out['cells'][0]['source'],'live');self.assertEqual(out['cells'][1]['source'],'historical_unknown')
        self.assertEqual(out['frame_id'],'walker_prior_map');self.assertEqual(out['observed_at'],10.)
        self.assertEqual(d['cells'][0]['center'],[.05,.05])

    def test_old_diagnostic_disappears_without_reviving_on_new_input(self):
        s=PreviewState(profile());s.bind(dict(goal_id='g'));s.observe(10,10,10,True)
        token=s.begin('local',10)
        s.finish(token,10.01,dict(state='preview_blocked',diagnostic={'observed_at':10.,'kind':'occupied'}))
        self.assertIn('diagnostic',s.snapshot(10.1))
        s.observe(10.4,10.4,10.4,True);s.observe(10.6,10.6,10.6,True)
        self.assertNotIn('diagnostic',s.snapshot(10.6))
        s.bind(dict(goal_id='next'));self.assertNotIn('diagnostic',s.snapshot(10.6))

    def test_live_hit_age_uses_evidence_coordinates_after_grid_frame_change(self):
        from walker_navigation.diagnostics import enrich
        seen=[float('-inf')]*400;seen[9*20+10]=9.8
        g=dict(width=1,height=1,resolution=.1,origin=[1.,2.,0.],cells=bytes([100]),prior_cells=bytes([0]),live_cells=bytes([100]),
            observation_evidence=dict(width=20,height=20,resolution=.1,origin=[-1.,-1.,0.],last_seen=seen),evidence_transform=[-2.,1.,-math.pi/2])
        d=dict(kind='occupied',stage='start',pose=[1.,2.,0.],polygon=[[1,2],[1.1,2],[1,2.1]],cell_count=1,truncated=False,cells=[dict(index=[0,0])])
        cell=enrich(d,g,[0.,0.,0.],10.)['cells'][0]
        self.assertEqual(cell['source'],'live');self.assertAlmostEqual(cell['latest_hit_age_s'],.2)


if __name__=='__main__':unittest.main()
