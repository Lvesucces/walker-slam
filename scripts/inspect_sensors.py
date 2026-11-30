#!/usr/bin/env python3
"""Ten-second read-only sensor/TF evidence; no point coordinates persisted."""
import json
import math
import struct
import time
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, Imu
from tf2_msgs.msg import TFMessage

rclpy.init()
n = rclpy.create_node('walker_sensor_inspection', enable_rosout=False)
stats = {'clouds':0, 'imu':0, 'acc_norm':[], 'gyro_norm':[], 'cloud':[], 'static_tf':[]}
def cloud(m):
    stats['clouds'] += 1
    if len(stats['cloud']) >= 3: return
    ts = np.ndarray((m.height,m.width), dtype='<f8', buffer=m.data, offset=18, strides=(m.row_step,m.point_step)).reshape(-1)
    stats['cloud'].append(dict(frame=m.header.frame_id, sec=m.header.stamp.sec, nanosec=m.header.stamp.nanosec,
        width=m.width, height=m.height, point_step=m.point_step,row_step=m.row_step,big_endian=m.is_bigendian,
        fields=[(f.name,f.offset,f.datatype,f.count) for f in m.fields], timestamp_min=float(ts.min()),timestamp_max=float(ts.max()),
        span_ms=float((ts.max()-ts.min())/1e6),first_delta_header_ns=float(ts[0]-int(m.header.stamp.sec*10**9+m.header.stamp.nanosec)),
        monotonic=bool(np.all(np.diff(ts)>=0)), unique_time_steps_ns=np.unique(np.diff(ts))[:12].tolist()))
def imu(m):
    stats['imu']+=1
    stats['imu_frame']=m.header.frame_id
    stats['acc_norm'].append(math.sqrt(sum(getattr(m.linear_acceleration,a)**2 for a in 'xyz')))
    stats['gyro_norm'].append(math.sqrt(sum(getattr(m.angular_velocity,a)**2 for a in 'xyz')))
def tf(m):
    for t in m.transforms:
        v=t.transform.translation;q=t.transform.rotation
        d=dict(parent=t.header.frame_id,child=t.child_frame_id,t=[v.x,v.y,v.z],q=[q.x,q.y,q.z,q.w])
        if d not in stats['static_tf']: stats['static_tf'].append(d)
qos=QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT)
n.create_subscription(PointCloud2,'/livox/lidar',cloud,qos)
n.create_subscription(Imu,'/livox/imu',imu,qos)
n.create_subscription(TFMessage,'/tf_static',tf,QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))
end=time.monotonic()+10
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
for k in ('acc_norm','gyro_norm'):
    a=stats[k];stats[k]={'min':min(a) if a else None,'max':max(a) if a else None,'mean':sum(a)/len(a) if a else None}
print(json.dumps(stats,indent=2))
n.destroy_node();rclpy.shutdown()
