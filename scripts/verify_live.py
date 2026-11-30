#!/usr/bin/env python3
"""Bounded actual DDS audit: rates, frames, finite pose, grid geometry, topic isolation."""
import json
import time
import pathlib
import numpy as np
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry,OccupancyGrid,Path
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String

def fresh_stream(arrivals,stamp,now,wall_ns,duration,min_hz):
    return bool(arrivals and now-arrivals[-1]<2. and 0<=wall_ns-stamp<2000000000 and len(arrivals)/duration>=min_hz)

def main():
    rclpy.init();n=rclpy.create_node('walker_verification',enable_rosout=False)
    received={};stamps={};poses=[];clouds=[];grids=[];diagnostics=[];tf_edges=set();failures=[]
    def callback(topic,msg):
        now=time.monotonic();received.setdefault(topic,[]).append(now)
        if hasattr(msg,'header'):stamps[topic]=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if hasattr(msg,'header') and msg.header.frame_id!='walker_map':failures.append('bad frame '+topic)
        if isinstance(msg,Odometry):
            p=msg.pose.pose;poses.append([p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])
            if msg.child_frame_id!='walker_imu':failures.append('bad child frame')
        if isinstance(msg,PointCloud2):
            if topic.endswith('cloud_registered'):
                d=np.dtype({'names':['x','y','z'],'formats':['<f4']*3,'offsets':[next(f.offset for f in msg.fields if f.name==k) for k in ('x','y','z')],'itemsize':msg.point_step})
                a=np.frombuffer(msg.data,dtype=d)
                if not np.isfinite(np.column_stack([a[k] for k in ('x','y','z')])).all():failures.append('nonfinite cloud')
                if len(clouds)<3:clouds.append({'width':msg.width,'step':msg.point_step,'z_quantiles':np.quantile(a['z'],[0,.01,.1,.5,.9,.99,1]).tolist()})
        if isinstance(msg,OccupancyGrid):
            a=np.array(msg.data)
            if len(a)!=msg.info.width*msg.info.height or not np.isclose(msg.info.resolution,.05):failures.append('grid geometry')
            if len(grids)<3:grids.append({'width':msg.info.width,'height':msg.info.height,'unknown':int((a==-1).sum()),'free':int((a==0).sum()),'occupied':int((a==100).sum())})
        if isinstance(msg,TFMessage):
            for t in msg.transforms:
                tf_edges.add(t.header.frame_id+' -> '+t.child_frame_id)
                if not t.header.frame_id.startswith('walker_') or not t.child_frame_id.startswith('walker_'):failures.append('foreign TF')
        if isinstance(msg,String):diagnostics.append(json.loads(msg.data))
    types={'cloud_registered':PointCloud2,'cloud_map':PointCloud2,'odom':Odometry,'path':Path,'grid_map':OccupancyGrid,'tf':TFMessage,'tf_static':TFMessage,'diagnostics':String}
    for name,kind in types.items():
        topic='/walker_slam/'+name
        qos=QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT)
        if name in ('cloud_map','grid_map','tf_static'):qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(kind,topic,lambda msg,t=topic:callback(t,msg),qos)
    start=time.monotonic();end=start+15
    while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
    forbidden={}
    for topic in ('/tf','/tf_static','/map','/livox/lidar','/livox/imu'):
        publishers=n.get_publishers_info_by_topic(topic)
        names=[p.node_namespace.rstrip('/')+'/'+p.node_name for p in publishers]
        forbidden[topic]=names
        if any('walker' in name or 'fastlio' in name for name in names):failures.append('project publisher on '+topic)
    missing=[x for x in types if '/walker_slam/'+x not in received]
    if missing:failures.append('missing '+str(missing))
    duration=time.monotonic()-start
    rates={topic:round(len(t)/duration,3) for topic,t in received.items()}
    for name,min_hz in [('cloud_registered',5.),('odom',5.),('cloud_map',1.),('grid_map',1.)]:
        topic='/walker_slam/'+name
        if not fresh_stream(received.get(topic,[]),stamps.get(topic,0),time.monotonic(),time.time_ns(),duration,min_hz):failures.append('stale or insufficient full-window rate '+topic)
    drift=None
    if poses:
        a=np.array(poses);drift=float(np.linalg.norm(a[-1,:3]-a[0,:3]))
        if not np.isfinite(a).all():failures.append('nonfinite pose')
    result=dict(duration_s=round(time.monotonic()-start,2),rates_hz=rates,counts={k:len(v) for k,v in received.items()},
                static_displacement_m=drift,cloud_samples=clouds,grid_samples=grids,tf_edges=sorted(tf_edges),diagnostics=diagnostics[-3:],vendor_topic_publishers=forbidden,failures=failures)
    print(json.dumps(result,indent=2));n.destroy_node();rclpy.shutdown()
    if failures:raise SystemExit(1)

if __name__=='__main__':main()
