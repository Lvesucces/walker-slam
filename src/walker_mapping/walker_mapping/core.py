"""Bounded display map and conservative 2D ray integration; no loop closure."""
from collections import OrderedDict
import numpy as np
from .native import trace_free

def transform(points, rotation, translation):
    r=np.asarray(rotation,dtype=float).reshape(3,3)
    t=np.asarray(translation,dtype=float).reshape(3)
    if not np.isfinite(r).all() or not np.isfinite(t).all() or not np.allclose(r.T@r,np.eye(3),atol=1e-6) or not np.isclose(np.linalg.det(r),1,atol=1e-6):
        raise ValueError('extrinsic must be finite rigid rotation with determinant +1')
    return np.asarray(points)@r.T+t

class Grid:
    def __init__(self,resolution=.05,size=800,ground_z=-1.,min_height=.15,max_height=2.,self_radius=.35,
                 display_voxel=.05,max_points=200000,max_range=18.,raytrace=True,ray_bins=1440):
        if not (.01<=resolution<=1 and 20<=size<=2000 and display_voxel>0 and 0<max_points<=1000000 and 0<max_range<=100 and 0<ray_bins<=4096 and min_height<max_height):
            raise ValueError('invalid map bounds')
        self.resolution=resolution;self.size=size;self.origin=-size*resolution/2
        self.ground_z=ground_z;self.min_height=min_height;self.max_height=max_height
        self.self_radius=self_radius;self.display_voxel=display_voxel;self.max_points=max_points
        self.max_range=max_range;self.raytrace=raytrace;self.ray_bins=ray_bins
        self.reset()

    def reset(self):
        self.cells=np.full((self.size,self.size),-1,dtype=np.int8)
        self.voxels=OrderedDict();self.stamp=None;self.scans=0
        # LRU metadata maps voxel keys to slots; point values remain contiguous.
        self._points=np.empty((self.max_points,4),dtype=np.float32)

    def _indices(self,xy):
        return np.floor((xy-self.origin)/self.resolution).astype(np.int64)

    def update(self,points,origin,stamp):
        if self.stamp is not None and stamp<=self.stamp:return False
        points=np.asarray(points,dtype=np.float32).reshape(-1,4)
        origin=np.asarray(origin,dtype=float).reshape(3)
        if not np.isfinite(origin).all() or not np.isfinite(stamp):raise ValueError('invalid pose/stamp')
        self.stamp=stamp;self.scans+=1
        valid=np.isfinite(points).all(axis=1)
        distance=np.linalg.norm(points[:,:3]-origin,axis=1)
        valid&=(distance>=self.self_radius)&(distance<=self.max_range)
        p=points[valid]
        if not len(p):return True
        keys=np.floor(p[:,:3]/self.display_voxel).astype(np.int32)
        _,indices=np.unique(keys,axis=0,return_index=True)
        for i in indices:
            key=tuple(keys[i])
            slot=self.voxels.pop(key,None)
            if slot is None:
                if len(self.voxels)<self.max_points:slot=len(self.voxels)
                else:_,slot=self.voxels.popitem(last=False)
            self.voxels[key]=slot
            self._points[slot]=p[i]
        height=p[:,2]-self.ground_z
        # Below-ground and overhead returns don't supply free-space evidence.
        relevant=(height>=-.15)&(height<=self.max_height)
        p=p[relevant];height=height[relevant]
        if not len(p):return True
        obstacle=height>=self.min_height
        xy=p[:,:2];delta=xy-origin[:2];ranges=np.linalg.norm(delta,axis=1)
        # Add current obstacles before tracing so every ray respects them.
        occupied=self._indices(xy[obstacle])
        inside=(occupied>=0).all(axis=1)&(occupied<self.size).all(axis=1)
        occupied=occupied[inside]
        self.cells[occupied[:,1],occupied[:,0]]=100
        if self.raytrace:
            # One nearest return per azimuth bin prevents far floor rays from cutting through walls.
            bins=np.floor((np.arctan2(delta[:,1],delta[:,0])+np.pi)/(2*np.pi)*self.ray_bins).astype(int)%self.ray_bins
            order=np.lexsort((ranges,bins));_,first=np.unique(bins[order],return_index=True)
            selected=order[first];ends=xy[selected]
            trace_free(self.cells,origin[:2],ends,self.resolution,self.origin)
        return True

    def cropped_occupancy(self):
        # Remove only unknown border cells; keep fixed internal coordinates.
        rows,cols=np.nonzero(self.cells>=0)
        if not len(rows):
            return self.cells[:1,:1].copy(),(self.origin,self.origin)
        x0,x1=int(cols.min()),int(cols.max())+1
        y0,y1=int(rows.min()),int(rows.max())+1
        return self.cells[y0:y1,x0:x1].copy(),(self.origin+x0*self.resolution,self.origin+y0*self.resolution)

    def occupancy(self):return self.cells.copy()
    def cloud(self):
        # Snapshot must own its bytes: later slot reuse must not mutate a save.
        # Point order is unspecified; all retained float32 field values are exact.
        return self._points[:len(self.voxels)].copy()
