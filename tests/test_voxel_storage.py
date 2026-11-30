import pathlib,sys,unittest
import numpy as np
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'src/walker_mapping'))
from walker_mapping.core import Grid

def ordered(points):
    p=np.asarray(points,dtype=np.float32).reshape(-1,4)
    return p[np.lexsort((p[:,3],p[:,2],p[:,1],p[:,0]))]

class VoxelStorageTests(unittest.TestCase):
    def test_updates_eviction_and_old_snapshot_remain_exact(self):
        g=Grid(size=100,max_points=3,display_voxel=.1,max_range=100,raytrace=False)
        g.update(np.array([[1,0,0,1],[2,0,0,2],[3,0,0,3]],np.float32),np.zeros(3),1.)
        g.update(np.array([[1.01,0,0,11],[4,0,0,4]],np.float32),np.zeros(3),2.)
        snapshot=g.cloud()
        np.testing.assert_array_equal(ordered(snapshot),ordered([[1.01,0,0,11],[3,0,0,3],[4,0,0,4]]))
        g.update(np.array([[1.02,0,0,111],[5,0,0,5]],np.float32),np.zeros(3),3.)
        np.testing.assert_array_equal(ordered(g.cloud()),ordered([[1.02,0,0,111],[4,0,0,4],[5,0,0,5]]))
        np.testing.assert_array_equal(ordered(snapshot),ordered([[1.01,0,0,11],[3,0,0,3],[4,0,0,4]]))
    def test_more_new_voxels_than_capacity_in_one_scan_and_reset(self):
        g=Grid(size=100,max_points=3,display_voxel=.1,max_range=100,raytrace=False)
        g.update(np.array([[6,0,0,6],[7,0,0,7],[8,0,0,8],[9,0,0,9]],np.float32),np.zeros(3),1.)
        np.testing.assert_array_equal(ordered(g.cloud()),ordered([[7,0,0,7],[8,0,0,8],[9,0,0,9]]))
        self.assertEqual(len(g.voxels),3)
        g.reset();self.assertEqual(g.cloud().shape,(0,4));self.assertTrue(np.all(g.occupancy()==-1))
        g.update(np.array([[1,0,0,1]],np.float32),np.zeros(3),2.)
        np.testing.assert_array_equal(g.cloud(),np.array([[1,0,0,1]],np.float32))
if __name__=='__main__':unittest.main()
