#!/usr/bin/env python3
"""Bounded ROS integration with synthetic scans in a non-production DDS domain."""
import argparse
from array import array
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
import time
from types import SimpleNamespace
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import PointCloud2,PointField
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import MarkerArray,Marker
from localization_maps import inspect_map,read_pcd,FILES
from walker_localization.node import Localization


def main():
    parser=argparse.ArgumentParser();parser.add_argument('map_id');args=parser.parse_args()
    if int(os.environ.get('ROS_DOMAIN_ID','0'))==0:raise RuntimeError('Synthetic verification requires a separate ROS_DOMAIN_ID')
    root=Path('/mnt/walker-slam');source_dir=root/'data/maps'/args.map_id
    before={name:hashlib.sha256((source_dir/name).read_bytes()).hexdigest() for name in FILES}
    with tempfile.TemporaryDirectory(prefix='localization-ros-check-',dir=root/'.runtime') as directory:
        work=Path(directory);(work/'config').mkdir();(work/'.runtime').mkdir()
        for name in ('fastlio.yaml','localization.yaml'):shutil.copyfile(root/'config'/name,work/'config'/name)
        shutil.copytree(source_dir,work/'data/maps'/args.map_id)
        entry=inspect_map(work,args.map_id)
        (work/'.runtime/fastlio.json').write_text(json.dumps(dict(pid=os.getpid(),start=Path('/proc/self/stat').read_text().split(') ',1)[1].split()[19],token='isolated-synthetic-publisher')))
        raw,_=read_pcd(source_dir/'map.pcd');points=np.frombuffer(raw,dtype='<f4').reshape(-1,4)
        center=np.median(points[:,:2],axis=0)
        points=points[(abs(points[:,0]-center[0])<4)&(abs(points[:,1]-center[1])<5)].copy()
        c,s=np.cos(2.2),np.sin(2.2);rotation=np.array([[c,-s,0],[s,c,0],[0,0,1]]);translation=np.array([2.1,-1.7,.15])
        points[:,:3]=(points[:,:3]-translation)@rotation
        cloud=PointCloud2();cloud.header.frame_id='walker_map';cloud.height=1;cloud.width=len(points);cloud.point_step=16;cloud.row_step=len(points)*16
        cloud.fields=[PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z','intensity'))];cloud.data=array('B',points.astype('<f4').tobytes());cloud.is_dense=True
        rclpy.init();node=Localization(SimpleNamespace(root=str(work),map_id=args.map_id,map_fingerprint=entry['fingerprint'],session_id='isolated-verification'))
        source=Node('walker_localization_fixture',enable_rosout=False);executor=SingleThreadedExecutor();executor.add_node(node);executor.add_node(source)
        cloud_pub=source.create_publisher(PointCloud2,'/walker_slam/cloud_registered',2);odom_pub=source.create_publisher(Odometry,'/walker_slam/odom',20)
        poses=[];clears=[]
        source.create_subscription(PoseStamped,'/walker_slam/localization/pose',lambda m:poses.append(m),2)
        source.create_subscription(MarkerArray,'/walker_slam/localization/markers',lambda m:clears.append(any(x.action==Marker.DELETEALL for x in m.markers)),2)
        begin=time.monotonic();next_scan=begin;report={};history=[];previous=None;first_anchor=None
        try:
            while time.monotonic()-begin<60:
                now=time.monotonic()
                if now>=next_scan:
                    stamp=source.get_clock().now().to_msg();cloud.header.stamp=stamp
                    odom=Odometry();odom.header=cloud.header;odom.child_frame_id='walker_imu';odom.pose.pose.orientation.w=1.
                    odom_pub.publish(odom);cloud_pub.publish(cloud);next_scan=now+.1
                executor.spin_once(timeout_sec=.01)
                current=node.tracker.status(time.monotonic())
                transition=tuple(current[k] for k in ('valid','state','reason','confirmed','generation'))
                if transition!=previous:
                    history.append(dict(at=time.monotonic()-begin,**current));previous=transition
                if current['valid'] and poses:
                    if first_anchor is None:first_anchor=time.monotonic()
                    if time.monotonic()-first_anchor>=5 and current['correction_age']<2:break
            report['state']=node.tracker.status(time.monotonic());report['acquisition_seconds']=time.monotonic()-begin;report['history']=history
            if not report['state']['valid'] or not poses or first_anchor is None or time.monotonic()-first_anchor<5 or report['state']['correction_age']>=2:
                print(json.dumps(report,indent=2));raise AssertionError('Synthetic ROS stream did not localize')
            report['first_anchor_seconds']=first_anchor-begin;report['pose_messages']=len(poses)
            p=poses[-1].pose.position;expected=translation+rotation@np.array([-.011,-.02329,.04412])
            report['position_error_m']=float(np.linalg.norm(np.array([p.x,p.y,p.z])-expected))
            if report['position_error_m']>.2:raise AssertionError('Wrong composed lidar position')
            until=time.monotonic()+2.5
            while time.monotonic()<until:executor.spin_once(timeout_sec=.02)
            report['after_input_loss']=node.tracker.status(time.monotonic())
            if report['after_input_loss']['valid'] or not clears[-1]:raise AssertionError('Input loss failed to clear valid display')
            after={name:hashlib.sha256((source_dir/name).read_bytes()).hexdigest() for name in FILES}
            if before!=after:raise AssertionError('Original map changed')
            report.update(map_unchanged=True,domain=int(os.environ['ROS_DOMAIN_ID']),limitation='Synthetic replay of cropped reference geometry, not a field relocation test')
            print(json.dumps(report,ensure_ascii=False,indent=2));return 0
        finally:
            node.close();executor.remove_node(node);executor.remove_node(source);node.destroy_node();source.destroy_node();rclpy.shutdown()

if __name__=='__main__':raise SystemExit(main())
