"""Bounded rolling 3-D observation volume. No sensor configuration is changed."""
import itertools
import math
import numpy as np
from .geometry import rotate,obstacle_height_bounds
from .observations import ObservationGrid,verified_boxes


def rotation(q):
    return np.asarray([rotate(q,axis) for axis in ([1,0,0],[0,1,0],[0,0,1])]).T


class LiveVolume:
    def __init__(self,profile):
        self.profile=profile;self.grid=None;self.mode='mark_only';self.reason='逐点射线误差尚未验证，不推断自由空间'
    def recenter(self,pose):
        p=self.profile;o=p['observation'];g=p['geometry'];r=o['voxel_resolution'];margin=g['margin']+p['ground']['tolerance']
        width=math.ceil(o['window_m']/r);depth=math.ceil((g['z_max']-g['z_min']+2*margin)/r)
        raw_dz=float(pose['position'][2])-float(p['ground']['local_z'])
        # Hysteresis: gait bob (a few cm) must not flip the quantized z origin on
        # every scan, which would rebuild/copy the whole volume and starve the
        # local planner. Only follow drift once it moves a full voxel away.
        dz=getattr(self,'dz',None)
        if dz is None or abs(raw_dz-dz)>r:
            dz=round(raw_dz/r)*r;self.dz=dz
        origin=[math.floor(v/r+1e-9)*r-width//2*r for v in pose['position'][:2]]+[p['ground']['local_z']+dz+g['z_min']-margin]
        if self.grid is not None and all(abs(a-b)<1e-8 for a,b in zip(origin,self.grid.origin)):return
        new=ObservationGrid(origin,[width,width,depth],r,max_voxels=o['max_voxels']);old=self.grid
        if old is not None:
            shifts=[round((a-b)/r) for a,b in zip(old.origin,origin)]
            lo=[max(0,v) for v in shifts];hi=[min(n,n+s) for n,s in zip(new.shape,shifts)]
            if all(a<b for a,b in zip(lo,hi)):
                dest=tuple(slice(a,b) for a,b in zip(lo[::-1],hi[::-1]));source=tuple(slice(a-s,b-s) for a,b,s in zip(lo[::-1],hi[::-1],shifts[::-1]))
                for name,dtype in (('states',np.int8),('times',np.float64),('occupied_times',np.float64),('last_free_scan',np.int64),('last_occupied_scan',np.int64),('free_count',np.uint8)):
                    np.frombuffer(getattr(new,name),dtype).reshape(new.shape[::-1])[dest]=np.frombuffer(getattr(old,name),dtype).reshape(old.shape[::-1])[source]
                new.last_time=old.last_time
        self.grid=new
    def update(self,points,pose,stamp,scan_id):
        self.recenter(pose);grid=self.grid
        if not grid._begin(stamp,scan_id):return
        if len(points)>self.profile['observation']['max_points']:raise ValueError('Point budget exceeded')
        points=np.asarray(points,dtype=float).reshape(-1,3)
        valid=np.isfinite(points).all(axis=1)
        if 'obstacle_min_height' in self.profile['ground']:
            lo,hi=obstacle_height_bounds(self.profile,'local')
            dz=float(pose['position'][2])-float(self.profile['ground']['local_z'])
            valid&=(points[:,2]>=lo+dz)&(points[:,2]<=hi+dz)
        body=(points-np.asarray(pose['position']))@rotation(pose['rotation'])
        for box in verified_boxes(self.profile['geometry'].get('self_boxes',[])):
            valid&=~((body>=box['min']).all(axis=1)&(body<=box['max']).all(axis=1))
        points=points[valid]
        cells=np.floor((points-grid.origin)/grid.resolution+1e-9).astype(np.int64)
        cells=cells[((cells>=0)&(cells<grid.shape)).all(axis=1)]
        if not len(cells):return
        ids=np.unique((cells[:,2]*grid.shape[1]+cells[:,1])*grid.shape[0]+cells[:,0])
        np.frombuffer(grid.states,np.int8)[ids]=1;np.frombuffer(grid.times,np.float64)[ids]=stamp
        np.frombuffer(grid.occupied_times,np.float64)[ids]=stamp
        np.frombuffer(grid.free_count,np.uint8)[ids]=0;np.frombuffer(grid.last_occupied_scan,np.int64)[ids]=scan_id
        np.frombuffer(grid.last_free_scan,np.int64)[ids]=-1
    def timed_rays(self,rays,pose,stamp,scan_id,motion_margin=0.):
        g=self.grid;boxes=[];r=rotation(pose['rotation'])
        for box in verified_boxes(self.profile['geometry'].get('self_boxes',[])):
            vertices=np.array(list(itertools.product(*zip(box['min'],box['max']))))@r.T+pose['position']
            boxes.append(dict(min=(vertices.min(axis=0)-motion_margin).tolist(),max=(vertices.max(axis=0)+motion_margin).tolist(),verified=True))
        o=self.profile['observation'];eligible=[];uncertainty=0.
        for a,b in rays:
            error=o['position_error_bound']+math.dist(a,b)*o['max_rotation_residual']
            if error<g.resolution/2:eligible.append((a,b));uncertainty=max(uncertainty,error)
        if not eligible:
            self.mode='mark_only';self.reason='射线角度/位置误差超过体素预算，未推断自由空间';return
        g.rays(eligible,stamp,scan_id,validated=True,self_boxes=boxes,uncertainty=uncertainty)
        self.mode='timed_rays';self.reason='仅使用经过验证且有位姿/IMU括住的逐点射线'
    def projected(self,now,pose):
        g=self.grid;shape=g.shape[::-1]
        states=np.frombuffer(g.states,np.int8).reshape(shape);times=np.frombuffer(g.times,np.float64).reshape(shape)
        occupied=states==1;free=(states==0)&(times<=now)&(now-times<=g.ttl)
        boxes=verified_boxes(self.profile['geometry'].get('self_boxes',[]))
        if boxes:
            zz,yy,xx=np.indices(shape);centers=np.stack([g.origin[0]+(xx+.5)*g.resolution,g.origin[1]+(yy+.5)*g.resolution,g.origin[2]+(zz+.5)*g.resolution],axis=-1)
            r=rotation(pose['rotation']);body=(centers-pose['position'])@r;extent=np.abs(r).sum(axis=0)*g.resolution/2
            solid=np.zeros(shape,dtype=bool)
            for box in boxes:solid|=((body-extent>=box['min'])&(body+extent<=box['max'])).all(axis=-1)
            free=free|solid;occupied=occupied&~solid
        return np.where(occupied.any(axis=0),100,0).astype(np.uint8).tobytes(),free.all(axis=0).astype(np.uint8).tobytes()

    def evidence(self):
        """Immutable column timestamps for one diagnostic job, not free evidence."""
        g=self.grid;shape=g.shape[::-1]
        occupied=np.frombuffer(g.states,np.int8).reshape(shape)==1
        times=np.frombuffer(g.occupied_times,np.float64).reshape(shape)
        last=np.max(np.where(occupied,times,-math.inf),axis=0).reshape(-1).copy()
        return dict(origin=list(g.origin),resolution=g.resolution,width=g.shape[0],height=g.shape[1],last_seen=last)

    def preview_projected(self,now,pose):
        """One-second obstacle overlay; expiry means no overlay, never proven free.

        Strict occupancy/coverage remains in projected(). The caller must merge
        this transient layer with the unchanged static map and gate sensor age.
        """
        g=self.grid;shape=g.shape[::-1]
        states=np.frombuffer(g.states,np.int8).reshape(shape)
        times=np.frombuffer(g.occupied_times,np.float64).reshape(shape)
        recent=(states==1)&(times<=now)&(now-times<=1.)
        return np.where(recent.any(axis=0),100,0).astype(np.uint8).tobytes()


class DirectObstacleGrid:
    """Exact 0.05 m walker_prior_map live obstacle projection without rotated-box bloat.

    Projects each filtered obstacle point directly onto the saved map's exact grid
    cells (matching prior_grid precision), avoiding the ~8-10 cm false inflation
    caused by quantizing to rotated 0.10 m voxels and taking bounding-box unions.
    """
    def __init__(self,profile,grid):
        self.profile=profile
        self.width=int(grid['width']);self.height=int(grid['height'])
        self.resolution=float(grid['resolution'])
        self.origin=[float(grid['origin'][0]),float(grid['origin'][1])]
        self.last_seen=np.full((self.height,self.width),-math.inf,dtype=np.float64)
        self.has_updates=False

    def reset(self):
        self.last_seen.fill(-math.inf)
        self.has_updates=False

    @staticmethod
    def _is_non_identity(tf):
        if tf is None:
            return False
        pos = tf.get('position', (0., 0., 0.))
        rot = tf.get('rotation', (0., 0., 0., 1.))
        return (any(abs(float(v)) > 1e-9 for v in pos) or
                any(abs(float(v)) > 1e-9 for v in rot[:3]) or
                abs(abs(float(rot[3])) - 1.) > 1e-9)

    def update(self,points,base,transform,prior_pose,stamp,*,height_transform=None):
        if len(points)>self.profile['observation']['max_points']:raise ValueError('Point budget exceeded')
        pts=np.asarray(points,dtype=float).reshape(-1,3)
        if not len(pts):return
        valid=np.isfinite(pts).all(axis=1)
        ht = height_transform if height_transform is not None else transform
        use_prior_height = ('obstacle_min_height' in self.profile['ground']
                            and 'prior_z' in self.profile['ground']
                            and self._is_non_identity(ht))
        h_pts = None
        if 'obstacle_min_height' in self.profile['ground']:
            if use_prior_height:
                # Filter obstacle height in the level walker_prior_map frame so
                # FAST-LIO world-frame initialization tilt and odom_z drift cannot
                # lift flat floor into obstacle height.
                h_pts = pts @ rotation(ht['rotation']).T + np.asarray(ht['position'])
                lo, hi = obstacle_height_bounds(self.profile, 'prior')
                valid &= (h_pts[:, 2] >= lo) & (h_pts[:, 2] <= hi)
            else:
                lo,hi=obstacle_height_bounds(self.profile,'local')
                dz=float(base['position'][2])-float(self.profile['ground']['local_z'])
                dist_xy=np.hypot(pts[:,0]-float(base['position'][0]),pts[:,1]-float(base['position'][1]))
                slope_pad=np.maximum(0.,dist_xy-1.5)*0.03
                valid&=(pts[:,2]>=lo+dz+slope_pad)&(pts[:,2]<=hi+dz)
        body=(pts-np.asarray(base['position']))@rotation(base['rotation'])
        for box in verified_boxes(self.profile['geometry'].get('self_boxes',[])):
            valid&=~((body>=box['min']).all(axis=1)&(body<=box['max']).all(axis=1))
        pts=pts[valid]
        self.has_updates=True
        if not len(pts):return
        if h_pts is not None and ht is transform:
            prior_pts = h_pts[valid]
        else:
            prior_pts = pts@rotation(transform['rotation']).T+np.asarray(transform['position'])
        half=self.profile['observation']['window_m']/2.
        px,py=float(prior_pose['position'][0]),float(prior_pose['position'][1])
        in_win=(np.abs(prior_pts[:,0]-px)<=half)&(np.abs(prior_pts[:,1]-py)<=half)
        prior_pts=prior_pts[in_win]
        if not len(prior_pts):return
        ix=np.floor((prior_pts[:,0]-self.origin[0])/self.resolution).astype(np.int64)
        iy=np.floor((prior_pts[:,1]-self.origin[1])/self.resolution).astype(np.int64)
        inside=(ix>=0)&(ix<self.width)&(iy>=0)&(iy<self.height)
        if not inside.any():return
        self.last_seen[iy[inside],ix[inside]]=float(stamp)

    def evidence(self):
        return dict(origin=[self.origin[0],self.origin[1],0.],resolution=self.resolution,
                    width=self.width,height=self.height,last_seen=self.last_seen.reshape(-1).copy())

    def slice_local(self,origin,n,now,ttl=1.):
        sub=np.full((n,n),-math.inf,dtype=np.float64)
        x0=round((origin[0]-self.origin[0])/self.resolution)
        y0=round((origin[1]-self.origin[1])/self.resolution)
        sx0=max(0,x0);sy0=max(0,y0)
        sx1=min(self.width,x0+n);sy1=min(self.height,y0+n)
        if sx0<sx1 and sy0<sy1:
            sub[sy0-y0:sy1-y0,sx0-x0:sx1-x0]=self.last_seen[sy0:sy1,sx0:sx1]
        recent=(sub<=now)&(now-sub<=ttl)
        return np.where(recent,100,0).astype(np.uint8).tobytes()

    def overlay_global(self,static_grid,now,ttl=1.):
        recent=(self.last_seen<=now)&(now-self.last_seen<=ttl)
        base=np.frombuffer(static_grid['cells'],np.uint8).reshape(self.height,self.width)
        merged=np.where(recent,100,base).astype(np.uint8)
        live=np.where(recent,100,0).astype(np.uint8)
        return dict(static_grid,cells=merged.tobytes(),prior_cells=static_grid['cells'],
                    live_cells=live.tobytes(),observation_evidence=self.evidence(),
                    evidence_transform=[0.,0.,0.])
