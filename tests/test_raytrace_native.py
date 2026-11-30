import pathlib,sys,unittest
import numpy as np
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'src/walker_mapping'))
from walker_mapping.native import trace_free

def reference(cells,origin,ends,resolution,lower):
    # Exact rational geometry, independent of the floating-point DDA.
    from fractions import Fraction as F
    to_f=lambda value:F(str(float(value)))
    out=cells.copy();res=to_f(resolution);lo=to_f(lower)
    origin=[to_f(v) for v in origin]
    bounds=[lo+k*res for k in range(len(out)+1)]
    for end in ends:
        delta=[to_f(end[a])-origin[a] for a in range(2)]
        if not any(delta):continue
        times={F(0),F(1)}
        for axis in range(2):
            if delta[axis]:
                times.update(t for boundary in bounds if 0<(t:=(boundary-origin[axis])/delta[axis])<1)
        times=sorted(times)
        for a,b in zip(times[:-1],times[1:]):
            mid=(a+b)/2
            x,y=[int((origin[axis]+delta[axis]*mid-lo)//res) for axis in range(2)]
            if 0<=x<len(out) and 0<=y<len(out):
                if out[y,x]==100:break
                out[y,x]=0
    return out

class NativeRayTests(unittest.TestCase):
    def test_wall_and_grazing_cell_stop_rays(self):
        cells=np.full((100,100),-1,np.int8);cells[59,70]=100;cells[50,70]=100
        trace_free(cells,np.array([0.,0.]),np.array([[2.003,1.000499],[2.,0.]]),.05,-2.5)
        self.assertEqual(cells[65,80],-1);self.assertEqual(cells[50,80],-1)
        self.assertEqual(cells[50,60],0);self.assertEqual(cells[59,70],100)
    def test_boundaries_external_endpoints_and_random_rays_match_geometry(self):
        rng=np.random.default_rng(421)
        for origin in ([0.,0.],[-1.,-.5],[1.,1.],[-3.,.2],[.3,3.]):
            initial=np.full((40,40),-1,np.int8)
            initial[rng.integers(0,40,35),rng.integers(0,40,35)]=100
            ends=np.vstack([rng.uniform(-3,3,(80,2)),[[0,0],[1,0],[-1,0],[0,1],[0,-1],[1,1],[-1,-1]]])
            expected=reference(initial,np.array(origin),ends,.05,-1.)
            actual=initial.copy();trace_free(actual,np.array(origin),ends,.05,-1.)
            np.testing.assert_array_equal(actual,expected)
    def test_invalid_shape_and_nonfinite_input_rejected(self):
        cells=np.full((40,40),-1,np.int8)
        with self.assertRaises(ValueError):trace_free(cells,[0,0],[[float('nan'),1]],.05,-1.)
        with self.assertRaises(ValueError):trace_free(cells,[0,0],[[1,1]],0,-1.)
        self.assertTrue(np.all(cells==-1))
if __name__=='__main__':unittest.main()
