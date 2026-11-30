"""Bounded 3-D evidence; unknown, stale and self-occluded never mean free."""
from array import array
from bisect import bisect_right
import itertools
import math
from .geometry import finite,normalize,multiply,conjugate,rotate,slerp


def interval(a,b,minimum,maximum):
    low,high=0.,1.
    for x,y,lo,hi in zip(a,b,minimum,maximum):
        delta=y-x
        if abs(delta)<1e-12:
            if x<lo or x>hi:return None
            continue
        enter,leave=(lo-x)/delta,(hi-x)/delta
        low=max(low,min(enter,leave));high=min(high,max(enter,leave))
        if low>high:return None
    return low,high


def verified_boxes(boxes):
    return [b for b in boxes if b.get('verified') is True and len(b.get('min',[]))==3 and len(b.get('max',[]))==3 and all(finite(a) and finite(c) and a<c for a,c in zip(b['min'],b['max']))]


class ObservationGrid:
    def __init__(self,origin,shape,resolution,ttl=.5,max_voxels=1000000):
        if len(origin)!=3 or not all(finite(x) for x in origin) or len(shape)!=3 or any(type(v) is not int or v<=0 for v in shape) or math.prod(shape)>max_voxels or not finite(resolution,.001,1) or not finite(ttl,.001,10):raise ValueError('Invalid observation volume')
        self.origin=list(origin);self.shape=list(shape);self.resolution=resolution;self.ttl=ttl
        self.maximum=[o+n*resolution for o,n in zip(origin,shape)];self.count=math.prod(shape)
        self.reset()

    def reset(self):
        self.states=array('b',[-1])*self.count
        self.times=array('d',[-math.inf])*self.count
        self.occupied_times=array('d',[-math.inf])*self.count
        self.last_free_scan=array('q',[-1])*self.count
        self.last_occupied_scan=array('q',[-1])*self.count
        self.free_count=bytearray(self.count);self.last_time=None

    def index(self,cell):
        if len(cell)!=3 or any(type(c) is not int or not 0<=c<n for c,n in zip(cell,self.shape)):return None
        x,y,z=cell;return (z*self.shape[1]+y)*self.shape[0]+x

    def cell(self,point):
        if len(point)!=3 or not all(finite(x) for x in point):return None
        value=tuple(math.floor((x-o)/self.resolution+1e-9) for x,o in zip(point,self.origin))
        return value if self.index(value) is not None else None

    def _begin(self,stamp,scan_id,queued=False):
        if not finite(stamp,0,1e12) or type(scan_id) is not int or not 0<=scan_id<2**63:raise ValueError('Invalid observation clock')
        if self.last_time is not None and stamp<self.last_time:
            # Reconstructed rays may arrive after a newer registered scan.
            # Their evidence keeps acquisition time and never resets newer data.
            if queued:return self.last_time-stamp<=self.ttl
            self.reset();self.last_time=stamp;return False
        self.last_time=stamp;return True

    def _mark_cell(self,cell,stamp,scan_id):
        i=self.index(cell)
        if stamp<self.occupied_times[i] or scan_id<self.last_occupied_scan[i]:return
        self.states[i]=1;self.times[i]=stamp;self.occupied_times[i]=stamp;self.free_count[i]=0;self.last_occupied_scan[i]=scan_id;self.last_free_scan[i]=-1

    def _mark(self,point,stamp,scan_id):
        cell=self.cell(point)
        if cell is not None:self._mark_cell(cell,stamp,scan_id)

    def endpoint_cells(self,point,uncertainty):
        if uncertainty==0:
            cell=self.cell(point)
            return [] if cell is None else [cell]
        low=[max(0,math.floor((x-uncertainty-o)/self.resolution-1e-9)) for x,o in zip(point,self.origin)]
        high=[min(n-1,math.floor((x+uncertainty-o)/self.resolution+1e-9)) for x,o,n in zip(point,self.origin,self.shape)]
        return list(itertools.product(*(range(a,b+1) for a,b in zip(low,high))))

    def mark(self,points,stamp,scan_id):
        if len(points)>200000:raise ValueError('Point budget exceeded')
        if not self._begin(stamp,scan_id):return
        for point in points:self._mark(point,stamp,scan_id)

    def ray_cells(self,a,b):
        clipped=interval(a,b,self.origin,self.maximum)
        if clipped is None:return
        lo,hi=clipped
        if hi-lo<=1e-12:return
        direction=[y-x for x,y in zip(a,b)];epsilon=1e-9
        start=[x+d*(lo+epsilon*(hi-lo)) for x,d in zip(a,direction)]
        cell=list(self.cell(start) or [])
        if not cell:return
        step=[1 if d>0 else -1 if d<0 else 0 for d in direction]
        crossing=[];delta=[]
        for axis,d in enumerate(direction):
            if step[axis]==0:crossing.append(math.inf);delta.append(math.inf)
            else:
                boundary=self.origin[axis]+(cell[axis]+(1 if step[axis]>0 else 0))*self.resolution
                crossing.append((boundary-a[axis])/d);delta.append(self.resolution/abs(d))
        for _ in range(sum(self.shape)+6):
            if self.index(tuple(cell)) is None:return
            yield tuple(cell)
            next_t=min(crossing)
            if next_t>=hi-1e-10:return
            for axis in range(3):
                if crossing[axis]<=next_t+1e-10:cell[axis]+=step[axis];crossing[axis]+=delta[axis]

    def _free(self,cell,stamp,scan_id):
        i=self.index(cell)
        if scan_id<=self.last_occupied_scan[i] or scan_id<=self.last_free_scan[i] or stamp<=self.occupied_times[i] or stamp<self.times[i]:return
        if stamp-self.times[i]>self.ttl:self.free_count[i]=0
        self.last_free_scan[i]=scan_id;self.free_count[i]=min(2,self.free_count[i]+1);self.times[i]=stamp
        if self.free_count[i]>=2:self.states[i]=0

    def rays(self,rays,stamp,scan_id,validated=False,self_boxes=(),uncertainty=0.):
        if len(rays)>10000 or not finite(uncertainty,0,self.resolution/2):raise ValueError('Ray budget/error bound invalid')
        if not self._begin(stamp,scan_id,queued=True):return
        boxes=verified_boxes(self_boxes);prepared=[]
        for a,b in rays:
            if len(a)!=3 or len(b)!=3 or not all(finite(x) for x in [*a,*b]):continue
            hit=1.
            for box in boxes:
                crossing=interval(a,b,box['min'],box['max'])
                if crossing is not None:hit=min(hit,max(0,crossing[0]))
            if hit<1:
                # Known entities stop the ray; points behind them are not evidence.
                end=[x+(y-x)*hit for x,y in zip(a,b)];prepared.append((a,end,set(self.endpoint_cells(end,uncertainty))))
            else:
                protected=set(self.endpoint_cells(b,uncertainty))
                for cell in protected:self._mark_cell(cell,stamp,scan_id)
                prepared.append((a,b,protected))
        if not validated:return
        for a,b,protected in prepared:
            end_cell=self.cell(b)
            for cell in self.ray_cells(a,b):
                if cell==end_cell:break
                if cell in protected:continue
                low=[o+c*self.resolution+uncertainty for o,c in zip(self.origin,cell)]
                high=[v+self.resolution-2*uncertainty for v in low]
                # Uncertain grazing rays do not count as reliable free evidence.
                if interval(a,b,low,high) is None:continue
                self._free(cell,stamp,scan_id)

    def value(self,cell,now):
        i=self.index(cell)
        if i is None:return 255
        if self.states[i]==1:return 100
        if self.states[i]==0 and 0<=now-self.times[i]<=self.ttl:return 0
        return 255

    def covered(self,cells,now,self_boxes=()):
        boxes=verified_boxes(self_boxes)
        for cell in cells:
            if self.index(cell) is None:return False
            low=[o+c*self.resolution for o,c in zip(self.origin,cell)];high=[x+self.resolution for x in low]
            if any(all(a<=lo and hi<=b for a,lo,hi,b in zip(box['min'],low,high,box['max'])) for box in boxes):continue
            if self.value(cell,now)!=0:return False
        return True

    def projected(self,now):
        w,h,d=self.shape;occupied=bytearray(w*h);covered=bytearray([1])*(w*h)
        for z in range(d):
            for y in range(h):
                for x in range(w):
                    v=self.value((x,y,z),now);i=y*w+x
                    if v==100:occupied[i]=100
                    if v!=0:covered[i]=0
        return occupied,covered


def _gyro_at(imu,t,max_gap):
    stamps=[v['stamp'] for v in imu];index=min(len(imu)-2,max(0,bisect_right(stamps,t)-1));a,b=imu[index:index+2]
    if not a['stamp']<=t<=b['stamp'] or not 0<b['stamp']-a['stamp']<=max_gap:raise ValueError('IMU samples do not bracket ray time')
    f=(t-a['stamp'])/(b['stamp']-a['stamp'])
    return [x+(y-x)*f for x,y in zip(a['gyro'],b['gyro'])]


def _attitudes(a,b,imu,max_imu_gap,max_rotation_residual):
    stamps=[a['stamp']]+[v['stamp'] for v in imu if a['stamp']<v['stamp']<b['stamp']]+[b['stamp']]
    values=[normalize(a['rotation'])]
    for left,right in zip(stamps,stamps[1:]):
        ga,gb=_gyro_at(imu,left,max_imu_gap),_gyro_at(imu,right,max_imu_gap)
        angle=[(x+y)*.5*(right-left) for x,y in zip(ga,gb)];norm=math.sqrt(sum(v*v for v in angle))
        dq=[v/norm*math.sin(norm/2) for v in angle]+[math.cos(norm/2)] if norm>1e-12 else [0,0,0,1]
        values.append(normalize(multiply(values[-1],dq)))
    residual=multiply(conjugate(values[-1]),normalize(b['rotation']))
    angle=2*math.acos(min(1,abs(residual[3])))
    if angle>max_rotation_residual:raise ValueError('IMU/odometry angular residual exceeds validated bound')
    return stamps,[normalize(multiply(q,slerp([0,0,0,1],residual,(t-a['stamp'])/(b['stamp']-a['stamp'])))) for t,q in zip(stamps,values)]


def reconstruct_rays(points,point_times,poses,imu,imu_to_lidar,max_gap=.15,max_imu_gap=None,max_rotation_residual=.01):
    """Requires independently validated translation error budget at the caller."""
    if len(points)!=len(point_times) or not 0<len(points)<=10000 or not 2<=len(poses)<=200 or not 2<=len(imu)<=2000:raise ValueError('Ray reconstruction input bounds')
    max_imu_gap=max_gap if max_imu_gap is None else max_imu_gap
    for values in (poses,imu):
        if any(not finite(v['stamp'],0,1e12) for v in values) or any(b['stamp']<=a['stamp'] for a,b in zip(values,values[1:])):raise ValueError('Nonmonotonic trajectory timestamps')
    if any(len(v['gyro'])!=3 or not all(finite(x,-100,100) for x in v['gyro']) for v in imu):raise ValueError('Invalid gyro')
    lidar_q=normalize(imu_to_lidar['rotation']);lidar_t=imu_to_lidar['translation']
    if len(lidar_t)!=3 or not all(finite(v,-20,20) for v in lidar_t):raise ValueError('Invalid lidar extrinsic')
    pose_times=[v['stamp'] for v in poses];cache={};result=[]
    for point,t in zip(points,point_times):
        if not finite(t,0,1e12) or len(point)!=3 or not all(finite(v) for v in point):raise ValueError('Invalid timed point')
        index=min(len(poses)-2,max(0,bisect_right(pose_times,t)-1));a,b=poses[index:index+2]
        if not a['stamp']<=t<=b['stamp'] or not 0<b['stamp']-a['stamp']<=max_gap:raise ValueError('Pose samples do not bracket ray time')
        if index not in cache:cache[index]=_attitudes(a,b,imu,max_imu_gap,max_rotation_residual)
        stamps,qs=cache[index];j=min(len(stamps)-2,max(0,bisect_right(stamps,t)-1));q=slerp(qs[j],qs[j+1],(t-stamps[j])/(stamps[j+1]-stamps[j]))
        f=(t-a['stamp'])/(b['stamp']-a['stamp']);position=[x+(y-x)*f for x,y in zip(a['position'],b['position'])]
        if len(position)!=3 or not all(finite(v) for v in position):raise ValueError('Invalid pose translation')
        origin=[x+y for x,y in zip(position,rotate(q,lidar_t))]
        endpoint=[x+y for x,y in zip(origin,rotate(multiply(q,lidar_q),point))]
        result.append((origin,endpoint))
    return result
