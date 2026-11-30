"""Software-only subset of the existing packed Livox PointCloud2 stream."""
import array
import copy
import math
import numpy as np
from sensor_msgs.msg import PointCloud2

FIELDS=(('x',0,7),('y',4,7),('z',8,7),('intensity',12,7),
        ('tag',16,2),('line',17,2),('timestamp',18,8))
DTYPE=np.dtype({'names':[f[0] for f in FIELDS],
                'formats':['<f4']*4+['u1','u1','<f8'],
                'offsets':[f[1] for f in FIELDS],'itemsize':26})

def validate_config(mode,min_range):
    if mode not in ('front180','off'):
        raise ValueError('mode must be front180 or off')
    if not math.isfinite(min_range) or min_range<0:
        raise ValueError('min_range must be finite and nonnegative')

def filter_cloud(message,mode='front180',min_range=.35):
    validate_config(mode,min_range)
    m=message;n=int(m.width)*int(m.height)
    fields=sorted((f.name,f.offset,f.datatype,f.count) for f in m.fields)
    expected=sorted((name,offset,kind,1) for name,offset,kind in FIELDS)
    if (fields!=expected or m.header.frame_id!='lidar' or m.is_bigendian or m.point_step!=26
            or m.height>128 or n>200000 or m.row_step<m.width*26
            or len(m.data)<m.row_step*m.height or (m.height==0 and m.width!=0)
            or m.header.stamp.sec<0 or not 0<=m.header.stamp.nanosec<10**9):
        raise ValueError('unexpected lidar schema, frame, dimensions or stamp')
    points=np.ndarray((m.height,m.width),dtype=DTYPE,buffer=m.data,
                      strides=(m.row_step,m.point_step)).reshape(-1)
    # Validate all original times, including records removed by the geometric mask.
    absolute=points['timestamp']
    if np.any(~np.isfinite(absolute)) or np.any((absolute<1e17)|(absolute>9e18)):
        raise ValueError('timestamp is not absolute nanoseconds')
    relative=absolute.astype(np.int64)-(int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec))
    if np.any((relative < -512)|(relative > 200000000)):
        raise ValueError('point time outside scan window')
    stats=dict(mode=mode,input_points=n,kept_points=n,invalid_points=0,rear_points=0,near_points=0)
    if mode=='off':
        return copy.deepcopy(m),stats
    xyz=np.column_stack([points[k] for k in ('x','y','z')]).astype(np.float64)
    finite=np.isfinite(xyz).all(axis=1)&np.isfinite(points['intensity'])
    rear=finite&(xyz[:,0]<0)
    near=finite&~rear&(np.einsum('ij,ij->i',xyz,xyz)<min_range*min_range)
    keep=finite&~rear&~near
    out=PointCloud2()
    out.header=copy.deepcopy(m.header);out.fields=copy.deepcopy(m.fields)
    out.height=1;out.width=int(keep.sum());out.is_bigendian=False
    out.point_step=m.point_step;out.row_step=out.width*out.point_step;out.is_dense=True
    out.data=array.array('B',points[keep].tobytes())
    stats.update(kept_points=out.width,invalid_points=int((~finite).sum()),
                 rear_points=int(rear.sum()),near_points=int(near.sum()))
    return out,stats
