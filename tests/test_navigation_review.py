"""Regression cases reproduced during the independent whole-change review."""
import sys
from pathlib import Path
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/walker_navigation'))
sys.path.insert(0,str(ROOT/'scripts'))
from walker_navigation.observations import ObservationGrid


class RayEvidenceReviewTests(unittest.TestCase):
    def test_queued_old_scan_ids_cannot_clear_a_new_obstacle(self):
        grid=ObservationGrid([0,0,0],[5,1,1],1)
        grid.mark([(1.5,.5,.5)],10.,200)
        ray=((-1,.5,.5),(4.5,.5,.5))
        for scan in (100,101):grid.rays([ray],10.,scan,validated=True)
        self.assertEqual(grid.value((1,0,0),10.),100)

    def test_old_acquisition_times_preserve_new_occupancy_and_require_two_later_scans(self):
        grid=ObservationGrid([0,0,0],[5,1,1],1)
        grid.mark([(1.5,.5,.5)],10.,200)
        ray=((-1,.5,.5),(4.5,.5,.5))
        for when,scan in ((9.8,100),(9.9,101)):
            grid.rays([ray],when,scan,validated=True)
            self.assertEqual(grid.value((1,0,0),10.),100)
        grid.rays([ray],10.1,201,validated=True)
        grid.rays([ray],9.99,199,validated=True)
        self.assertEqual(grid.value((1,0,0),10.1),100)
        grid.rays([ray],10.2,202,validated=True)
        self.assertEqual(grid.value((1,0,0),10.2),0)

    def test_endpoint_uncertainty_protects_neighbor_voxel(self):
        grid=ObservationGrid([0,0,0],[3,1,1],.1)
        ray=((-.1,.05,.05),(.101,.05,.05))
        for scan in (1,2):grid.rays([ray],10+scan*.1,scan,validated=True,uncertainty=.01)
        self.assertEqual(grid.value((0,0,0),10.2),100)
        self.assertEqual(grid.value((1,0,0),10.2),100)

    def test_corner_endpoint_protects_every_intersecting_voxel(self):
        grid=ObservationGrid([0,0,0],[3,3,3],.1)
        ray=([-.1]*3,[.101]*3)
        for scan in (1,2):grid.rays([ray],10+scan*.1,scan,validated=True,uncertainty=.01)
        for x in (0,1):
            for y in (0,1):
                for z in (0,1):self.assertEqual(grid.value((x,y,z),10.2),100,(x,y,z))


class VerificationReviewTests(unittest.TestCase):
    def test_readonly_report_accepts_an_intentionally_stopped_preview(self):
        import verify_navigation
        class EmptyGraph:
            def get_node_names_and_namespaces(self):return [('localizer','/walker_slam/localization')]
            def get_publisher_names_and_types_by_node(self,*_):raise AssertionError('No navigation node is present')
        self.assertEqual(verify_navigation.preview_publishers(EmptyGraph()),[])


if __name__=='__main__':unittest.main()
