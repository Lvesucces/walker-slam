#!/usr/bin/env python3
"""Bounded, independent live comparison of raw and filtered ROS point records."""
import argparse,json,time
from collections import OrderedDict
import numpy as np
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--expect-routing',action='store_true')
    parser.add_argument('--mode',choices=['front180','off'],default='front180')
    args=parser.parse_args()
    rclpy.init();node=rclpy.create_node('walker_filter_verification',enable_rosout=False)
    caches={'raw':OrderedDict(),'filtered':OrderedDict()};counts={'raw':0,'filtered':0}
    samples=[];failures=[];diagnostics=[];ages=[];stamps=[]
    def compare(raw,out):
        if raw.header!=out.header or raw.fields!=out.fields or raw.point_step!=out.point_step or raw.is_bigendian!=out.is_bigendian:
            failures.append('header/schema changed');return
        n=raw.width*raw.height
        values=np.ndarray((raw.height,raw.width,4),dtype='<f4',buffer=raw.data,
                          strides=(raw.row_step,raw.point_step,4)).reshape(n,4).astype(np.float64)
        record=np.ndarray((raw.height,raw.width,raw.point_step),dtype='u1',buffer=raw.data,
                          strides=(raw.row_step,raw.point_step,1)).reshape(n,raw.point_step)
        if args.mode=='off':
            if raw!=out:failures.append('off message differs')
            keep=np.ones(n,dtype=bool)
        else:
            keep=np.isfinite(values).all(axis=1)&(values[:,0]>=0)&(np.linalg.norm(values[:,:3],axis=1)>=.35)
            expected=record[keep].tobytes()
            if expected!=bytes(out.data):failures.append('retained point bytes/subset mismatch')
            if out.height!=1 or out.width!=int(keep.sum()) or out.row_step!=out.width*26:
                failures.append('output dimensions mismatch')
        samples.append((n,int(keep.sum())))
        if len(out.data):
            times=np.ndarray((out.width*out.height,),dtype='<f8',buffer=out.data,offset=18,strides=(26,))
            header=out.header.stamp.sec*10**9+out.header.stamp.nanosec
            if np.any(~np.isfinite(times)) or np.any(times.astype(np.int64)-header < -512) or np.any(times.astype(np.int64)-header>200000000):
                failures.append('invalid retained time')
    def receive(kind,message):
        counts[kind]+=1;key=message.header.stamp.sec*10**9+message.header.stamp.nanosec
        caches[kind][key]=message
        if kind=='filtered':ages.append((time.time_ns()-key)/1e9);stamps.append(key)
        if key in caches['raw'] and key in caches['filtered']:
            compare(caches['raw'].pop(key),caches['filtered'].pop(key))
        while len(caches[kind])>20:caches[kind].popitem(last=False)
    qos=QoSProfile(depth=2,reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(PointCloud2,'/livox/lidar',lambda m:receive('raw',m),qos)
    node.create_subscription(PointCloud2,'/walker_slam/lidar_filtered',lambda m:receive('filtered',m),qos)
    node.create_subscription(String,'/walker_slam/filter_diagnostics',lambda m:diagnostics.append(json.loads(m.data)),1)
    start=time.monotonic()
    while time.monotonic()-start<12:rclpy.spin_once(node,timeout_sec=.1)
    duration=time.monotonic()-start
    graph={}
    for topic in ['/livox/lidar','/livox/imu','/walker_slam/lidar_filtered']:
        graph[topic]={'publishers':[p.node_namespace.rstrip('/')+'/'+p.node_name for p in node.get_publishers_info_by_topic(topic)],
                      'subscribers':[p.node_namespace.rstrip('/')+'/'+p.node_name for p in node.get_subscriptions_info_by_topic(topic)]}
    for topic in ['/livox/lidar','/livox/imu']:
        if any('/walker_slam/' in name for name in graph[topic]['publishers']):failures.append('project publishes factory sensor topic')
    if args.expect_routing:
        fastlio='/walker_slam/walker_fastlio'
        if fastlio in graph['/livox/lidar']['subscribers'] or fastlio not in graph['/walker_slam/lidar_filtered']['subscribers']:
            failures.append('estimator input is not isolated filtered topic')
    if min(counts.values())/duration<8:failures.append('rate below8Hz')
    if len(samples)<.8*min(counts.values()):failures.append('insufficient same-stamp comparisons')
    if not ages or max(ages[-5:])>1:failures.append('stale filtered data')
    if not diagnostics or diagnostics[-1]['mode']!=args.mode:failures.append('mode diagnostic missing/mismatch')
    values=np.array(samples)
    result=dict(duration_s=round(duration,3),counts=counts,rates_hz={k:v/duration for k,v in counts.items()},
        exact_pairs=len(samples),median_input_points=None if not len(samples) else float(np.median(values[:,0])),
        median_kept_points=None if not len(samples) else float(np.median(values[:,1])),
        total_retained_fraction=None if not len(samples) else float(values[:,1].sum()/values[:,0].sum()),
        filtered_age_p50_p95_s=None if not ages else np.quantile(ages,[.5,.95]).tolist(),
        diagnostics=diagnostics[-2:],graph=graph,failures=sorted(set(failures)))
    print(json.dumps(result,indent=2));node.destroy_node();rclpy.shutdown()
    if failures:raise SystemExit(1)
if __name__=='__main__':main()
