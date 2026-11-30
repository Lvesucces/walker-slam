import pathlib,sys,unittest
import numpy as np
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'src/walker_mapping'))
from walker_mapping.core import Grid
class CropTests(unittest.TestCase):
    def test_crop_preserves_cells_and_world_coordinates(self):
        g=Grid(size=100,resolution=.05)
        g.cells[20,30]=100;g.cells[25,40]=0
        cells,origin=g.cropped_occupancy()
        self.assertEqual(cells.shape,(6,11))
        np.testing.assert_allclose(origin,[-1.,-1.5])
        self.assertEqual(cells[0,0],100);self.assertEqual(cells[5,10],0)
        restored=np.full((100,100),-1,np.int8);restored[20:26,30:41]=cells
        np.testing.assert_array_equal(restored,g.occupancy())
        g.cells[20,30]=0
        self.assertEqual(cells[0,0],100,'published snapshot must not mutate')
    def test_empty_and_expanding_grid_keep_world_coordinates(self):
        g=Grid(size=100,resolution=.05)
        cells,origin=g.cropped_occupancy()
        self.assertEqual(cells.shape,(1,1));self.assertEqual(int(cells[0,0]),-1)
        g.cells[20,30]=100
        _,first=g.cropped_occupancy()
        g.cells[10,10]=0;g.cells[99,99]=100
        cells,origin=g.cropped_occupancy()
        self.assertEqual(cells.shape,(90,90))
        np.testing.assert_allclose(origin,[-2.,-2.])
        np.testing.assert_allclose(np.asarray(origin)+[20*.05,10*.05],first)
        self.assertEqual(cells[10,20],100);self.assertEqual(cells[-1,-1],100)
if __name__=='__main__':unittest.main()
