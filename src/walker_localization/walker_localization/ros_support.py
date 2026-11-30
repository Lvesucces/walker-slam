"""Reference consistency and field-preserving ROS geometry conversions."""
from array import array
import copy
import json
from pathlib import Path
import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid
from localization_maps import read_pcd,validate_map


def xyz_view(msg,buffer=None):
    fields={f.name:f for f in msg.fields}
    if msg.height<1 or msg.width<1 or msg.height*msg.width>200000 or msg.point_step<12 or msg.row_step<msg.width*msg.point_step or len(msg.data)!=msg.height*msg.row_step:
        raise ValueError('Invalid PointCloud2 dimensions')
    for name in ('x','y','z'):
        f=fields.get(name)
        if f is None or f.datatype!=7 or f.count!=1 or not 0<=f.offset<=msg.point_step-4:raise ValueError('Invalid XYZ field')
    dtype=np.dtype(dict(names=['x','y','z'],formats=[('>' if msg.is_bigendian else '<')+'f4']*3,
        offsets=[fields[n].offset for n in ('x','y','z')],itemsize=msg.point_step))
    return np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data if buffer is None else buffer,strides=(msg.row_step,msg.point_step))


def xyz(msg):
    a=xyz_view(msg);points=np.column_stack([a[n].reshape(-1) for n in ('x','y','z')])
    if not np.isfinite(points).all():raise ValueError('Nonfinite points')
    return points


def transform_cloud(msg,t):
    out=copy.deepcopy(msg);buffer=bytearray(msg.data);a=xyz_view(msg,buffer);matrix=np.asarray(t).reshape(4,4)
    points=xyz(msg)@matrix[:3,:3].T+matrix[:3,3]
    for i,n in enumerate(('x','y','z')):a[n]=points[:,i].reshape(msg.height,msg.width)
    out.data=array('B',buffer);out.header.frame_id='walker_prior_map';return out


def pcd_bytes(points):
    points=np.asarray(points,dtype='<f4')
    if points.shape[1]==3:points=np.column_stack([points,np.zeros(len(points),dtype='<f4')])
    return (f'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA binary\n'.encode()+points.astype('<f4').tobytes())


def load_reference(root,map_id,fingerprint):
    entry=validate_map(root,map_id,fingerprint);directory=Path(root)/'data/maps'/map_id
    cloud=deserialize_message((directory/'cloud_map.cdr').read_bytes(),PointCloud2)
    grid=deserialize_message((directory/'grid_map.cdr').read_bytes(),OccupancyGrid)
    raw,n=read_pcd(directory/'map.pcd');saved=np.frombuffer(raw,dtype='<f4').reshape(-1,4)
    if cloud.header.frame_id!='walker_map' or grid.header.frame_id!='walker_map' or not np.array_equal(xyz(cloud),saved[:,:3]):raise ValueError('PCD and ROS cloud do not match')
    intensity=next((f for f in cloud.fields if f.name=='intensity'),None)
    if intensity is None or intensity.datatype!=7 or intensity.count!=1 or not 0<=intensity.offset<=cloud.point_step-4:raise ValueError('Invalid intensity field')
    values=np.ndarray((cloud.height,cloud.width),dtype=('>' if cloud.is_bigendian else '<')+'f4',buffer=cloud.data,offset=intensity.offset,strides=(cloud.row_step,cloud.point_step)).reshape(-1)
    if not np.array_equal(values,saved[:,3]):raise ValueError('PCD intensity mismatch')
    for msg in (cloud,grid):
        if msg.header.stamp.sec*10**9+msg.header.stamp.nanosec!=entry['stamp_ns']:raise ValueError('Reference timestamps differ')
    info=grid.info
    if not 0<info.width*info.height<=800*800 or len(grid.data)!=info.width*info.height:raise ValueError('Invalid saved grid dimensions')
    cells=np.asarray(grid.data,dtype=np.int8).reshape(info.height,info.width)
    if not np.isin(cells,[-1,0,100]).all():raise ValueError('Unsupported saved occupancy values')
    image=np.flipud(np.where(cells<0,205,np.where(cells>=50,0,254)).astype(np.uint8))
    expected=f'P5\n{info.width} {info.height}\n255\n'.encode()+image.tobytes()
    if (directory/'map.pgm').read_bytes()!=expected:raise ValueError('PGM and grid mismatch')
    config=yaml.safe_load((directory/'map.yaml').read_text())
    origin=info.origin;q=origin.orientation
    if not np.allclose(config['origin'],[origin.position.x,origin.position.y,0],atol=1e-6) or abs(config['resolution']-info.resolution)>1e-6 or (q.x,q.y,q.z,q.w)!=(0.,0.,0.,1.):raise ValueError('Grid origin/resolution mismatch')
    validate_map(root,map_id,fingerprint)
    cloud.header.frame_id=grid.header.frame_id='walker_prior_map'
    return entry,cloud,grid,pcd_bytes(saved)
